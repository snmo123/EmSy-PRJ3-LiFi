"""스캔 모드: BPW34(한 점)를 격자 위치로 옮겨 가며 재서 반사/깊이 지도를 만든다.

뷰어의 '스캔 모드' 버튼으로 연다. 칸마다 센서를 놓고 스페이스(또는 '기록')를 누르면
다음 1초 동안의 M 줄(0.1초 x 10개) 깜빡임 폭 중앙값을 그 칸 값으로 저장하고 다음 칸으로 넘어간다.
 - 반사 지도: 깜빡임 폭 그대로 (보정 필요 없음, 클수록 밝음 = 가깝거나 흰 면)
 - 깊이 지도: pc/depth_calib.json 식으로 바꾼 거리 cm (가까울수록 밝음)
저장: pc/logs/scan_YYYYmmdd_HHMMSS.csv (+ .png, matplotlib 있으면)
"""
import csv
import os
import time
import tkinter as tk
from tkinter import ttk

import depth_calib

SAMPLES = 10  # 0.1초 x 10 = 1초


def _color(t):
    """0..1 -> 검정-파랑-초록-노랑 (밝을수록 큰 값)."""
    t = min(max(t, 0.0), 1.0)
    stops = [(0.0, (0, 0, 0)), (0.33, (30, 80, 200)), (0.66, (40, 180, 90)), (1.0, (250, 230, 60))]
    for (t0, c0), (t1, c1) in zip(stops, stops[1:]):
        if t <= t1:
            f = (t - t0) / (t1 - t0)
            return "#%02x%02x%02x" % tuple(int(a + (b - a) * f) for a, b in zip(c0, c1))
    return "#%02x%02x%02x" % stops[-1][1]


class ScanWindow:
    def __init__(self, viewer):
        self.v = viewer
        self.win = tk.Toplevel(viewer.root)
        self.win.title("스캔 모드 (한 점 센서로 지도 만들기)")
        self.win.protocol("WM_DELETE_WINDOW", self.close)
        top = ttk.Frame(self.win, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="가로").pack(side="left")
        self.nx = ttk.Spinbox(top, from_=2, to=32, width=4, command=self.reset)
        self.nx.set(8)
        self.nx.pack(side="left")
        ttk.Label(top, text="세로").pack(side="left", padx=(6, 0))
        self.ny = ttk.Spinbox(top, from_=2, to=32, width=4, command=self.reset)
        self.ny.set(8)
        self.ny.pack(side="left")
        ttk.Label(top, text="칸 간격(cm)").pack(side="left", padx=(6, 0))
        self.pitch = ttk.Spinbox(top, from_=0.5, to=10, increment=0.5, width=5)
        self.pitch.set(1.0)
        self.pitch.pack(side="left")
        self.mode = tk.StringVar(value="반사")
        ttk.Label(top, text="표시").pack(side="left", padx=(10, 0))
        cb = ttk.Combobox(top, textvariable=self.mode, values=["반사", "깊이"], state="readonly", width=5)
        cb.pack(side="left")
        cb.bind("<<ComboboxSelected>>", lambda _e: self.draw())
        self.snake = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text="지그재그 순서", variable=self.snake, command=self.draw).pack(side="left", padx=6)

        bar = ttk.Frame(self.win, padding=(6, 0))
        bar.pack(fill="x")
        ttk.Button(bar, text="기록 (스페이스)", command=self.start).pack(side="left")
        ttk.Button(bar, text="되돌리기 (Backspace)", command=self.undo).pack(side="left", padx=4)
        ttk.Button(bar, text="처음부터", command=self.reset).pack(side="left")
        ttk.Button(bar, text="저장 (CSV·PNG)", command=self.save).pack(side="right")
        self.info = ttk.Label(self.win, text="", font=("Courier", 12, "bold"), foreground="#1f4e78", padding=6)
        self.info.pack(fill="x")
        self.canvas = tk.Canvas(self.win, width=480, height=480, bg="white", highlightthickness=0)
        self.canvas.pack(padx=6, pady=6)
        self.win.bind("<space>", lambda _e: self.start())
        self.win.bind("<BackSpace>", lambda _e: self.undo())
        self.reset()

    # ------------------------------------------------------------ 상태
    def size(self):
        try:
            return max(2, int(self.nx.get())), max(2, int(self.ny.get()))
        except ValueError:
            return 8, 8

    def reset(self):
        nx, ny = self.size()
        self.vals = [[None] * nx for _ in range(ny)]
        self.idx = 0
        self.collect = None
        self.draw()

    def cell(self, i):
        """측정 순서 i -> (x, y). 지그재그면 홀수 줄은 오른쪽에서 왼쪽."""
        nx, _ = self.size()
        y, x = divmod(i, nx)
        if self.snake.get() and y % 2:
            x = nx - 1 - x
        return x, y

    def start(self):
        nx, ny = self.size()
        if self.collect is not None or self.idx >= nx * ny:
            return
        self.collect = []
        self.draw()

    def undo(self):
        if self.collect is not None or self.idx == 0:
            return
        self.idx -= 1
        x, y = self.cell(self.idx)
        self.vals[y][x] = None
        self.draw()

    def feed(self, swing):
        """뷰어가 M 줄마다 부른다."""
        if self.collect is None:
            return
        self.collect.append(swing)
        if len(self.collect) >= SAMPLES:
            s = sorted(self.collect)
            x, y = self.cell(self.idx)
            self.vals[y][x] = s[len(s) // 2]
            self.idx += 1
            self.collect = None
            self.win.bell()
        self.draw()

    def value(self, swing):
        """표시용 값: 반사 = 깜빡임 폭, 깊이 = cm (보정 없으면 None)."""
        if self.mode.get() == "깊이":
            cal = self.v.depth_cal
            return depth_calib.estimate(swing, cal)[0] if cal else None
        return swing

    # ------------------------------------------------------------ 그리기
    def draw(self):
        c = self.canvas
        c.delete("all")
        nx, ny = self.size()
        if len(self.vals) != ny or len(self.vals[0]) != nx:
            self.reset()
            return
        cs = min(480 // nx, 480 // ny)
        depth = self.mode.get() == "깊이"
        shown = [self.value(v) for row in self.vals for v in row if v is not None]
        shown = [v for v in shown if v is not None]
        lo, hi = (min(shown), max(shown)) if shown else (0, 1)
        span = (hi - lo) or 1
        for y in range(ny):
            for x in range(nx):
                v = self.vals[y][x]
                x0, y0 = x * cs, y * cs
                if v is None:
                    c.create_rectangle(x0, y0, x0 + cs, y0 + cs, fill="#dddddd", outline="#bbbbbb")
                    continue
                d = self.value(v)
                if d is None:
                    fill, txt = "#999999", str(v)
                else:
                    t = (d - lo) / span
                    fill = _color(1 - t if depth else t)  # 깊이: 가까울수록 밝게
                    txt = f"{d:.1f}" if depth else str(int(d))
                c.create_rectangle(x0, y0, x0 + cs, y0 + cs, fill=fill, outline="#bbbbbb")
                if cs >= 28:
                    c.create_text(x0 + cs / 2, y0 + cs / 2, text=txt, fill="white" if fill < "#888888" else "black",
                                  font=("TkDefaultFont", 8))
        total = nx * ny
        if self.idx < total:
            x, y = self.cell(self.idx)
            c.create_rectangle(x * cs + 2, y * cs + 2, (x + 1) * cs - 2, (y + 1) * cs - 2,
                               outline="#d62728", width=3)
            try:
                p = float(self.pitch.get())
            except ValueError:
                p = 1.0
            state = (f"측정 중 {len(self.collect)}/{SAMPLES}" if self.collect is not None
                     else "센서를 옮기고 스페이스")
            msg = f"칸 {self.idx + 1}/{total}  위치 x={x * p:g} cm, y={y * p:g} cm  → {state}"
        else:
            msg = f"완료 {total}칸. '저장'을 누르세요."
        if depth and not self.v.depth_cal:
            msg += "   (깊이: 보정 파일 없음 → depth_calib.py)"
        elif shown:
            unit = " cm" if depth else ""
            msg += f"   범위 {lo:.1f}~{hi:.1f}{unit}" if depth else f"   범위 {lo}~{hi}"
        self.info.config(text=msg)

    # ------------------------------------------------------------ 저장
    def save(self):
        nx, ny = self.size()
        try:
            p = float(self.pitch.get())
        except ValueError:
            p = 1.0
        base = os.path.join(self.v.logdir, time.strftime("scan_%Y%m%d_%H%M%S"))
        cal = self.v.depth_cal
        with open(base + ".csv", "w", newline="", encoding="utf-8") as fp:
            w = csv.writer(fp)
            w.writerow(["ix", "iy", "x_cm", "y_cm", "swing", "depth_cm"])
            for y in range(ny):
                for x in range(nx):
                    v = self.vals[y][x]
                    dcm = round(depth_calib.estimate(v, cal)[0], 2) if (v is not None and cal) else ""
                    w.writerow([x, y, x * p, y * p, "" if v is None else v, dcm])
        msg = f"스캔 저장: {base}.csv"
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            panels = [("reflect (swing)", [[float("nan") if v is None else v for v in row] for row in self.vals], "viridis")]
            if cal:
                panels.append(("depth (cm)", [[float("nan") if v is None else depth_calib.estimate(v, cal)[0]
                                                for v in row] for row in self.vals], "viridis_r"))
            fig, axes = plt.subplots(1, len(panels), figsize=(4.2 * len(panels), 3.8), squeeze=False)
            for ax, (title, grid, cmap) in zip(axes[0], panels):
                im = ax.imshow(grid, cmap=cmap, extent=(0, nx * p, ny * p, 0))
                ax.set_title(title)
                ax.set_xlabel("x (cm)")
                ax.set_ylabel("y (cm)")
                fig.colorbar(im, ax=ax, shrink=0.8)
            fig.tight_layout()
            fig.savefig(base + ".png", dpi=120)
            plt.close(fig)
            msg += f", {base}.png"
        except ImportError:
            msg += " (matplotlib 없음: PNG 생략)"
        self.v.append(msg)
        self.info.config(text=msg)

    def close(self):
        self.v.scan_win = None
        self.win.destroy()
