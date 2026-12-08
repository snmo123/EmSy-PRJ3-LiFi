#!/usr/bin/env python3
"""캡처로 PL 퍼셉트론(32 x int8 가중치 + 바이어스)을 학습해 Zybo 명령으로 만든다.

    python pc/train_perceptron.py pc/logs/capture_*.txt [--noise 0.15] [--isi 0.3] [--out weights.txt]
    python pc/train_perceptron.py --synthetic          # 보드 없이 합성 신호로 시험

흐름
 1. 캡처(`cap` 명령, 1024 샘플, 비트당 32 샘플)에서 [14] bit 플래그 위치 = 중간 천이 시점을 찾는다.
 2. 각 비트 창 [i-16, i+16) 의 (x - 문턱)을 입력, 앞/뒤 반 평균 비교로 라벨을 만든다.
    SFD(0x55D5) 뒤 프레임의 CRC16이 맞는지 확인해 라벨이 옳다는 것을 검증한다 (맞지 않으면 경고).
 3. 잡음·ISI(앞 샘플 번짐)·진폭 변화를 덧씌워 데이터를 늘리고 로지스틱 회귀로 학습한다.
 4. 가중치 합을 0으로 맞춰(DC 영향 제거) int8로 양자화, `wt i v` 32줄 + `bias v` 를 출력한다.
    뷰어 입력창이나 시리얼 터미널에 붙여 넣은 뒤 `dec nn` 으로 바꿔 FER을 비교한다 (docs/EXPERIMENTS.md M6).

PL 쪽 계산: acc = bias + sum_i w[i] * (x[i] - thr),  비트 = (acc >= 0).  hist[0]이 가장 오래된 샘플.
"""
import argparse
import sys

import numpy as np

SPB = 32  # samples per bit


def crc16_ccitt_false(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def load_capture(path):
    words = []
    with open(path, encoding="utf-8") as fp:
        for line in fp:
            p = line.split()
            if len(p) >= 2 and p[0] == "C":
                words += [int(h, 16) for h in p[2:]]
    w = np.array(words, dtype=np.int64)
    if len(w) < 256:
        sys.exit(f"{path}: 캡처 샘플이 부족하다 ({len(w)})")
    return w & 0xFFF, (w >> 14) & 1, (w >> 12) & 1


def ema(x, k=5):
    thr = np.empty(len(x))
    t = float(x[0])
    for i, v in enumerate(x):
        thr[i] = t
        t += (v - t) / (1 << k)
    return thr


def windows(x, flags, thr):
    xs, idx = [], []
    for i in np.nonzero(flags)[0]:
        if i - 16 >= 0 and i + 16 <= len(x):
            xs.append(x[i - 16:i + 16] - thr[i - 16:i + 16])
            idx.append(i)
    return np.array(xs, dtype=float), idx


def labels_from_halves(win, invert):
    lab = (win[:, 16:].mean(1) > win[:, :16].mean(1)).astype(int)
    return 1 - lab if invert else lab


def check_frames(bits):
    """비트열에서 SFD를 찾아 CRC가 맞는 프레임 수를 센다."""
    s = "".join(map(str, bits))
    good = total = 0
    pos = s.find("0101010111010101")
    while pos >= 0:
        start = pos + 16
        by = [int(s[start + 8 * k:start + 8 * k + 8], 2) for k in range((len(s) - start) // 8)]
        if len(by) >= 2:
            ln = by[1]
            if ln <= 32 and len(by) >= 4 + ln:
                total += 1
                body, crc = by[:2 + ln], (by[2 + ln] << 8) | by[3 + ln]
                good += crc16_ccitt_false(body) == crc
        pos = s.find("0101010111010101", pos + 16)
    return good, total


def augment(win, lab, rng, noise, isi, copies=20):
    amp = np.abs(win).mean() + 1e-9
    xs, ys = [win], [lab]
    for _ in range(copies):
        w = win * rng.uniform(0.5, 1.5, size=(len(win), 1))
        if isi > 0:
            a = rng.uniform(0, isi)
            w = w.copy()
            for j in range(1, SPB):
                w[:, j] = (1 - a) * w[:, j] + a * w[:, j - 1]
        w = w + rng.normal(0, noise * amp * rng.uniform(0.3, 1.5), size=w.shape)
        w = w + rng.normal(0, 0.1 * amp, size=(len(w), 1))  # 문턱 어긋남(DC)
        xs.append(w)
        ys.append(lab)
    return np.vstack(xs), np.concatenate(ys)


def train_logistic(X, y, epochs=400, lr=0.5, l2=1e-3):
    Xn = X / (np.abs(X).max() + 1e-9)
    w = np.zeros(X.shape[1])
    b = 0.0
    for _ in range(epochs):
        z = Xn @ w + b
        p = 1 / (1 + np.exp(-np.clip(z, -30, 30)))
        g = p - y
        w -= lr * (Xn.T @ g / len(y) + l2 * w)
        b -= lr * g.mean()
    return w, b


def quantize(w):
    w = w - w.mean()  # 합 0: 문턱 어긋남에 둔감
    q = np.round(w / np.abs(w).max() * 127).astype(int)
    return np.clip(q, -128, 127)


def int_accuracy(q, X, y, bias=0):
    return float((((X @ q + bias) >= 0).astype(int) == y).mean())


def synthetic(rng, nbits=1000):
    bits = rng.integers(0, 2, nbits)
    chips = np.repeat(np.stack([1 - bits, bits], 1).reshape(-1), SPB // 2).astype(float)
    sig = 1800 + 900 * chips
    sig = np.convolve(sig, np.ones(6) / 6, mode="same")  # 대역 제한
    x = np.clip(sig + rng.normal(0, 120, len(sig)), 0, 4095)
    flags = np.zeros(len(x), int)
    flags[np.arange(nbits) * SPB + SPB // 2] = 1
    return x, flags, bits


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("captures", nargs="*")
    ap.add_argument("--synthetic", action="store_true")
    ap.add_argument("--invert", action="store_true", help="수신기 invert 1 로 쓰는 경우")
    ap.add_argument("--noise", type=float, default=0.25, help="증강 잡음 (평균 진폭 대비)")
    ap.add_argument("--isi", type=float, default=0.3, help="증강 ISI 계수 최대값")
    ap.add_argument("--out", help="명령을 파일로도 저장")
    a = ap.parse_args()
    rng = np.random.default_rng(1)

    wins, labs = [], []
    if a.synthetic:
        x, flags, truth = synthetic(rng)
        win, _ = windows(x, flags, ema(x))
        lab = labels_from_halves(win, False)
        print(f"synthetic: {len(win)} bits, half-label accuracy vs truth {np.mean(lab == truth[:len(lab)]):.4f}")
        wins.append(win)
        labs.append(lab)
    for path in a.captures:
        x, flags, _ = load_capture(path)
        win, _ = windows(x, flags, ema(x))
        lab = labels_from_halves(win, a.invert)
        good, total = check_frames(lab)
        print(f"{path}: {len(win)} bits, frames with CRC OK {good}/{total}")
        if total and good < total:
            print("  주의: CRC가 틀린 프레임이 있다. 깨끗한 조건(잡음 없이)에서 다시 캡처하는 것이 좋다")
        wins.append(win)
        labs.append(lab)
    if not wins:
        ap.error("캡처 파일 또는 --synthetic 이 필요하다")
    win, lab = np.vstack(wins), np.concatenate(labs)

    X, y = augment(win, lab, rng, a.noise, a.isi)
    w, _ = train_logistic(X, y)
    q = quantize(w)
    default = np.array([-16] * 16 + [16] * 16)
    Xt, yt = augment(win, lab, np.random.default_rng(7), a.noise * 1.5, a.isi, copies=10)
    print(f"held-out (noise x1.5) accuracy: matched filter {int_accuracy(default, Xt, yt):.4f}, "
          f"trained {int_accuracy(q, Xt, yt):.4f}")

    cmds = [f"wt {i} {int(v)}" for i, v in enumerate(q)] + ["bias 0", "dec nn"]
    print("\n# Zybo 콘솔에 붙여 넣기")
    print("\n".join(cmds))
    if a.out:
        with open(a.out, "w", encoding="utf-8") as fp:
            fp.write("\n".join(cmds) + "\n")


if __name__ == "__main__":
    main()
