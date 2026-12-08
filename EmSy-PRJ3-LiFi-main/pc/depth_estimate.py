#!/usr/bin/env python3
"""기록된 CSV로 높이(거리)를 추정하고, 지금 배치에서 인식 가능한 최대 거리를 계산한다.

입력: 뷰어가 남긴 stats_*.csv (lvl,min,max 열) 또는 mon_*.csv (swing, label_cm 열). 여러 개 가능.
특징값: 깜빡임 폭 swing = max - min (주변광이 빠진 레이저 성분).

보정 방법 (하나 고름)
  1) mon_*.csv 의 label_cm 열이 있으면 그대로 사용
  2) --heights 6 8 10 12 : 라벨이 없을 때. 값이 일정하게 유지된 구간(평탄 구간)을 자동으로 찾아
     깜빡임 폭이 큰 순서대로 가까운 높이에 대응시킨다 (가까울수록 빛이 강함). 찾은 구간을 출력하니 확인할 것.
  3) --points 6:55 8:41 10:37 12:34 : 높이:깜빡임폭 을 직접 입력
  4) 아무것도 없으면 pc/depth_calib.json 사용

    python pc/depth_estimate.py pc/logs/stats_A.csv pc/logs/stats_B.csv --heights 6 8 10 12
    python pc/depth_estimate.py pc/logs/stats_A.csv --points 6:55 8:41 10:37 12:34 --save

출력: 보정 식, 높이별 추정 결과, 잡음 바닥과 인식 가능 거리, 시간별 추정 높이 *_height.csv (+ PNG),
      --save 면 pc/depth_calib.json 저장 (뷰어 '추정 거리' 실시간 표시에 사용)
"""
import argparse
import csv
import glob
import json
import math
import os

import depth_calib as D

WIN = 5  # 이동 중앙값 창 (줄 수: stats 1줄 = 1초, mon 1줄 = 0.1초)


def median(v):
    v = sorted(v)
    n = len(v)
    return None if n == 0 else (v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2]))


def load_rows(path):
    """[(t, swing, label)] (값이 빈 줄은 swing=None)."""
    out = []
    with open(path, encoding="utf-8") as fp:
        for r in csv.DictReader(fp):
            try:
                t = float(r["t"])
            except (KeyError, ValueError):
                continue
            sw = None
            try:
                sw = float(r["swing"]) if r.get("swing") not in (None, "") else float(r["max"]) - float(r["min"])
            except (KeyError, ValueError, TypeError):
                pass
            out.append((t, sw, (r.get("label_cm") or "").strip()))
    return out


def rolling(vals, win):
    out = []
    for i in range(len(vals)):
        w = [v for v in vals[max(0, i - win // 2):i + win // 2 + 1] if v is not None]
        out.append(median(w))
    return out


def plateaus(rows, rm, min_len, tol):
    """이동 중앙값이 tol 안에서 min_len 줄 이상 유지된 구간 [(i0, i1, 중앙값)]."""
    segs, i0 = [], 0
    n = len(rows)
    while i0 < n:
        if rm[i0] is None:
            i0 += 1
            continue
        i1 = i0
        while i1 + 1 < n and rm[i1 + 1] is not None and abs(rm[i1 + 1] - rm[i0]) <= max(tol, 0.1 * rm[i0]):
            i1 += 1
        if i1 - i0 + 1 >= min_len:
            vals = [rows[k][1] for k in range(i0, i1 + 1) if rows[k][1] is not None]
            segs.append((i0, i1, median(vals)))
            i0 = i1 + 1
        else:
            i0 += 1
    return segs


def kmeans1(xs, k, iters=50):
    xs = sorted(xs)
    cs = [xs[int((i + 0.5) * len(xs) / k)] for i in range(k)]
    for _ in range(iters):
        groups = [[] for _ in range(k)]
        for x in xs:
            groups[min(range(k), key=lambda j: abs(x - cs[j]))].append(x)
        cs = [median(g) if g else cs[j] for j, g in enumerate(groups)]
    return cs, groups


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--heights", nargs="+", type=float, help="라벨 없는 기록의 실제 높이 목록 (cm)")
    ap.add_argument("--points", nargs="+", help="높이:깜빡임폭 직접 입력, 예 6:55 8:41")
    ap.add_argument("--noise", type=float, help="잡음 바닥 깜빡임 폭 (없으면 자동: 레이저 없는 평탄 구간)")
    ap.add_argument("--min-len", type=int, default=5, help="평탄 구간 최소 길이 (줄)")
    ap.add_argument("--tol", type=float, default=4.0, help="평탄 구간 허용 흔들림 (깜빡임 폭)")
    ap.add_argument("--save", action="store_true", help="pc/depth_calib.json 저장")
    a = ap.parse_args()

    paths = [p for pat in a.csv for p in (glob.glob(pat) or [pat])]
    data = {p: load_rows(p) for p in paths}

    # ---------------- 잡음 바닥: 모든 평탄 구간 중 가장 낮은 무리
    all_segs = []
    for p, rows in data.items():
        rm = rolling([r[1] for r in rows], WIN)
        for s in plateaus(rows, rm, a.min_len, a.tol):
            all_segs.append((p, *s))
    if a.noise is not None:
        noise = a.noise
    else:
        lows = sorted(s[3] for s in all_segs)
        noise = median(lows[:max(1, len(lows) // 4)]) if lows else 20.0
    noise_sd = 3.0
    for p, rows in data.items():  # 잡음 구간의 흔들림
        sw = [r[1] for r in rows if r[1] is not None and r[1] <= noise * 1.3]
        if len(sw) > 5:
            m = sum(sw) / len(sw)
            noise_sd = max(noise_sd, math.sqrt(sum((x - m) ** 2 for x in sw) / (len(sw) - 1)))
            break

    # ---------------- 보정점
    points, how = [], ""
    labeled = {}
    for rows in data.values():
        for _, sw, lab in rows:
            if lab and sw is not None:
                try:
                    labeled.setdefault(float(lab), []).append(sw)
                except ValueError:
                    pass
    if a.points:
        points = [(float(x.split(":")[0]), float(x.split(":")[1])) for x in a.points]
        how = "직접 입력"
    elif len(labeled) >= 3:
        points = [(d, median(v)) for d, v in sorted(labeled.items())]
        how = "label_cm 열"
    elif a.heights:
        sig = [s for s in all_segs if s[3] > noise + 3 * noise_sd]
        print(f"평탄 구간 (잡음 바닥 {noise:.0f} ± {noise_sd:.1f} 보다 큰 것만):")
        for p, i0, i1, m in sig:
            t0 = data[p][0][0]
            print(f"  {os.path.basename(p)}  {data[p][i0][0] - t0:6.0f}~{data[p][i1][0] - t0:4.0f} s  "
                  f"({i1 - i0 + 1}줄)  깜빡임 폭 {m:.0f}")
        k = len(a.heights)
        if len(sig) < k:
            raise SystemExit(f"신호 있는 평탄 구간이 {len(sig)}개뿐이라 높이 {k}개에 대응시킬 수 없다. "
                             "--points 로 직접 넣거나 --tol/--min-len 을 조정할 것.")
        cs, _ = kmeans1([s[3] for s in sig], k)
        cs = sorted(cs, reverse=True)  # 깜빡임 폭 큰 것 = 가까움
        points = list(zip(sorted(a.heights), cs))
        how = "평탄 구간 자동 대응"
    else:
        cal = D.load()
        if not cal:
            raise SystemExit("보정 정보가 없다: --heights, --points 또는 label_cm 이 있는 mon CSV 가 필요하다.")
        points = [tuple(p) for p in cal["points"]]
        how = "depth_calib.json"

    if len(points) < 3:
        raise SystemExit("보정점이 3개 이상 필요하다.")
    k_, d0, c, rms = D.fit(points)
    cal = {"feature": "swing", "k": k_, "d0": d0, "c": c, "rms": rms,
           "d_min": min(d for d, _ in points), "d_max": max(d for d, _ in points), "points": points}
    print(f"\n보정 ({how}): swing = {k_:.1f} / (d + {d0:.2f})^2 + {c:.1f}")
    print("  높이(cm)  깜빡임 폭  추정 높이  오차")
    for d, s in points:
        e, _ = D.estimate(s, {**cal, "d_min": 0, "d_max": 1e9})
        print(f"  {d:7.1f}  {s:9.1f}  {e:8.2f}  {e - d:+.2f}")

    # ---------------- 인식 가능 거리: 레이저 성분이 잡음 흔들림의 3배를 넘는 최대 거리
    thr = noise + 3 * noise_sd
    cal["detect"] = thr  # 뷰어: 이보다 작으면 '신호 없음'
    cal["noise"] = noise
    if c >= thr:
        reach = float("inf")
    else:
        reach = math.sqrt(k_ / (thr - c)) - d0
    print(f"\n잡음 바닥 깜빡임 폭 {noise:.1f} (흔들림 ±{noise_sd:.1f}), 인식 기준 {thr:.1f}")
    print(f"신호 검출 최대 거리 (레이저 성분 > 잡음 3배, 예상): "
          f"{'식으로는 끝이 안 정해짐 (보정점 밖은 믿기 어려움)' if reach == float('inf') else f'{reach:.1f} cm'}")
    # 높이 구분 가능 거리: 이동 중앙값 해상도가 ±1 cm / ±2 cm 가 되는 거리
    for res in (1.0, 2.0):
        d_res = (2 * k_ * res * math.sqrt(WIN) / noise_sd) ** (1 / 3) - d0
        print(f"높이 ±{res:.0f} cm 로 구분 가능한 최대 거리 (예상): {d_res:.1f} cm")
    for d in (cal["d_min"], (cal["d_min"] + cal["d_max"]) / 2, cal["d_max"]):
        slope = 2 * k_ / (d + d0) ** 3
        print(f"  {d:5.1f} cm 해상도: 1줄 ±{noise_sd / slope:.2f} cm, {WIN}줄 중앙값 약 ±{noise_sd / slope / math.sqrt(WIN):.2f} cm")

    # ---------------- 시간별 추정 높이
    for p, rows in data.items():
        rm = rolling([r[1] for r in rows], WIN)
        out = os.path.splitext(p)[0] + "_height.csv"
        t0 = rows[0][0] if rows else 0
        est = []
        with open(out, "w", newline="", encoding="utf-8") as fp:
            w = csv.writer(fp)
            w.writerow(["t_s", "swing", "swing_med", "height_cm", "state"])
            for (t, sw, _), m in zip(rows, rm):
                if m is None or m < thr:
                    h, st = "", "신호 없음"
                else:
                    e, o = D.estimate(m, cal)
                    h, st = round(e, 2), ("보정 범위 밖" if o else "추정")
                est.append((t - t0, sw, m, h if h != "" else None))
                w.writerow([round(t - t0, 2), "" if sw is None else sw, "" if m is None else m, h, st])
        good = [e for e in est if e[3] is not None]
        last = [e[3] for e in est[-10:] if e[3] is not None]
        print(f"\n{os.path.basename(p)}: {len(rows)}줄 중 추정 {len(good)}줄"
              + (f", 마지막 10줄 추정 높이 {median(last):.1f} cm" if last else ", 마지막 10줄 신호 없음")
              + f" -> {os.path.basename(out)}")
        segs = plateaus(rows, rm, a.min_len, a.tol)
        for i0, i1, m in segs:
            e = D.estimate(m, cal)[0] if m >= thr else None
            print(f"   {rows[i0][0] - t0:6.0f}~{rows[i1][0] - t0:4.0f} s  깜빡임 폭 {m:5.1f}  "
                  + (f"추정 높이 {e:5.1f} cm" if e is not None else "신호 없음"))
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
            ax1.plot([e[0] for e in est], [e[1] if e[1] is not None else float("nan") for e in est], ".", ms=3,
                     color="#9467bd", label="swing")
            ax1.plot([e[0] for e in est], [e[2] if e[2] is not None else float("nan") for e in est], color="#1f77b4",
                     label="median")
            ax1.axhline(thr, color="gray", ls="--", label="detect threshold")
            ax1.set_ylabel("swing")
            ax1.legend(fontsize=8)
            ax2.plot([e[0] for e in est], [e[3] if e[3] is not None else float("nan") for e in est], color="#d62728")
            ax2.set_ylabel("height (cm)")
            ax2.set_xlabel("time (s)")
            ax2.invert_yaxis()
            for a_ in (ax1, ax2):
                a_.grid(alpha=0.3)
            fig.tight_layout()
            fig.savefig(os.path.splitext(p)[0] + "_height.png", dpi=110)
            plt.close(fig)
        except ImportError:
            pass

    if a.save:
        with open(D.CALIB_PATH, "w", encoding="utf-8") as fp:
            json.dump(cal, fp, ensure_ascii=False, indent=1)
        print(f"\n저장: {D.CALIB_PATH} (뷰어 '보정 다시 읽기' -> 추정 거리 실시간 표시)")


if __name__ == "__main__":
    main()
