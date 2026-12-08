#!/usr/bin/env python3
"""수중 바닥 거리 보정: 뷰어가 남긴 mon_*.csv 로 '깜빡임 폭 -> 거리' 식을 맞춘다.

원리: 레이저(깜빡임 모드 또는 데이터 송신)를 바닥에 비추면 돌아오는 빛은 거리 제곱에 반비례한다.
    swing = k / (d + d0)^2 + c          swing = max - min (주변광이 빠진 레이저 성분)
보정: 뷰어의 '기준 거리(cm)' 칸에 실제 거리를 넣고 거리마다 10초 이상 기록한다 (3, 5, 7, 10, 15 cm ...).

    python pc/depth_calib.py pc/logs/mon_*.csv            # 맞춤 -> pc/depth_calib.json (+ PNG)
    python pc/depth_calib.py --synthetic                   # 보드 없이 가짜 데이터로 시험

뷰어는 시작할 때 pc/depth_calib.json 이 있으면 불러와 '추정 거리'를 실시간으로 보여 준다
(뷰어의 '보정 다시 읽기' 버튼으로 다시 읽음).
"""
import argparse
import csv
import glob
import json
import math
import os
import random

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_PATH = os.path.join(HERE, "depth_calib.json")


# ------------------------------------------------------------ 식 (뷰어도 사용)
def model(d, k, d0, c):
    return k / (d + d0) ** 2 + c


def estimate(swing, cal):
    """깜빡임 폭 -> 거리 cm. 보정 범위 밖이면 범위 끝으로 자르고 out=True."""
    k, d0, c = cal["k"], cal["d0"], cal["c"]
    lo, hi = cal["d_min"], cal["d_max"]
    s = swing - c
    if s <= 0:
        return hi, True
    d = math.sqrt(k / s) - d0
    if d < lo:
        return lo, True
    if d > hi:
        return hi, True
    return d, False


def load(path=CALIB_PATH):
    try:
        with open(path, encoding="utf-8") as fp:
            return json.load(fp)
    except (OSError, ValueError):
        return None


# ------------------------------------------------------------ 맞춤
def fit(points):
    """points: [(d_cm, swing)] -> (k, d0, c, rms). d0 는 격자 탐색, k·c 는 선형 최소제곱."""
    best = None
    for i in range(0, 401):
        d0 = -0.9 * min(d for d, _ in points) + i * 0.05  # d + d0 > 0 유지
        xs = [1.0 / (d + d0) ** 2 for d, _ in points]
        ys = [s for _, s in points]
        n = len(xs)
        mx, my = sum(xs) / n, sum(ys) / n
        sxx = sum((x - mx) ** 2 for x in xs)
        if sxx <= 0:
            continue
        k = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
        if k <= 0:
            continue
        c = my - k * mx
        rms = math.sqrt(sum((k * x + c - y) ** 2 for x, y in zip(xs, ys)) / n)
        if best is None or rms < best[3]:
            best = (k, d0, c, rms)
    return best


def read_csv(paths):
    """mon_*.csv -> {거리: [swing...]} (label_cm 이 빈 줄은 건너뜀)."""
    groups = {}
    for p in paths:
        with open(p, encoding="utf-8") as fp:
            for row in csv.DictReader(fp):
                lab = (row.get("label_cm") or "").strip()
                if not lab:
                    continue
                try:
                    groups.setdefault(float(lab), []).append(float(row["swing"]))
                except (KeyError, ValueError):
                    pass
    return groups


def median(v):
    v = sorted(v)
    n = len(v)
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def synthetic():
    """k=9000, d0=1.5, c=6 인 가짜 측정 (물결 흔들림 ±8 %)."""
    groups = {}
    for d in (3, 5, 7, 10, 15):
        groups[float(d)] = [model(d, 9000, 1.5, 6) * random.uniform(0.92, 1.08) + random.gauss(0, 2)
                            for _ in range(100)]
    return groups


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="*", help="mon_*.csv (여러 개 가능, 와일드카드 가능)")
    ap.add_argument("--synthetic", action="store_true", help="가짜 데이터로 시험")
    ap.add_argument("--out", default=CALIB_PATH)
    a = ap.parse_args()

    if a.synthetic:
        groups = synthetic()
    else:
        paths = [p for pat in a.csv for p in (glob.glob(pat) or [pat])]
        if not paths:
            ap.error("mon_*.csv 를 주거나 --synthetic")
        groups = read_csv(paths)
    if len(groups) < 3:
        raise SystemExit(f"거리 라벨이 {len(groups)}개뿐이다. 서로 다른 거리 3개 이상 기록해야 맞출 수 있다.")

    points = [(d, median(v)) for d, v in sorted(groups.items())]
    k, d0, c, rms = fit(points)
    print("거리(cm)  샘플  깜빡임 폭(중앙값)  식 값   추정 거리   오차")
    errs = []
    for d, s in points:
        est, _ = estimate(s, {"k": k, "d0": d0, "c": c, "d_min": 0, "d_max": 1e9})
        errs.append(est - d)
        print(f"{d:7.1f}  {len(groups[d]):5d}  {s:14.1f}  {model(d, k, d0, c):7.1f}  {est:8.2f} cm  {est - d:+.2f}")
    print(f"\nswing = {k:.1f} / (d + {d0:.2f})^2 + {c:.1f}    잔차 RMS {rms:.2f}, 거리 오차 RMS "
          f"{math.sqrt(sum(e * e for e in errs) / len(errs)):.2f} cm")
    # 거리 해상도: 잡음(각 거리 표준편차)이 거리로 얼마나 번지는지
    for d, v in sorted(groups.items()):
        if len(v) > 2:
            m = sum(v) / len(v)
            sd = math.sqrt(sum((x - m) ** 2 for x in v) / (len(v) - 1))
            slope = 2 * k / (d + d0) ** 3  # |d swing / d d|
            print(f"  {d:5.1f} cm: 흔들림 ±{sd:.1f} -> 거리 ±{sd / slope:.2f} cm (1샘플 기준)")

    cal = {"feature": "swing", "k": k, "d0": d0, "c": c, "rms": rms,
           "d_min": min(groups), "d_max": max(groups), "points": points}
    with open(a.out, "w", encoding="utf-8") as fp:
        json.dump(cal, fp, ensure_ascii=False, indent=1)
    print(f"\n저장: {a.out}  (뷰어에서 '보정 다시 읽기')")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(6, 4))
        for d, v in sorted(groups.items()):
            ax.scatter([d] * len(v), v, s=4, alpha=0.3, color="#1f77b4")
        dd = [min(groups) + i * (max(groups) - min(groups)) / 200 for i in range(201)]
        ax.plot(dd, [model(x, k, d0, c) for x in dd], color="#d62728", label="fit")
        ax.set_xlabel("distance (cm)")
        ax.set_ylabel("swing (XADC code)")
        ax.set_title(f"swing = {k:.0f}/(d+{d0:.2f})^2 + {c:.1f}")
        ax.grid(alpha=0.3)
        png = os.path.splitext(a.out)[0] + ".png"
        fig.tight_layout()
        fig.savefig(png, dpi=120)
        print(f"그래프: {png}")
    except ImportError:
        pass


if __name__ == "__main__":
    main()
