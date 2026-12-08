#!/usr/bin/env python3
"""LiFi 스캔 AI 뷰어 — Zybo 콘솔(PS UART1, 921600 bps)을 읽어
레이저 광통신으로 받은 16x16 스캔 지도와 Zybo CNN 추론 결과, 링크 통계를 보여 준다.
(HDMI 모니터가 없어도 추론 결과는 여기에 나온다.)

    pip install pyserial
    python pc/lifi_viewer.py --zybo COM5                 # Windows
    python pc/lifi_viewer.py --zybo /dev/tty.usbserial-XXXX --nucleo /dev/tty.usbmodemYYYY
    python pc/lifi_viewer.py --replay logs/sample.log    # 보드 없이 기록 다시 보기
    python pc/lifi_viewer.py                             # Zybo(와 있으면 Nucleo 로그) 포트를 USB ID 로 자동으로 찾음
    python pc/lifi_viewer.py --zybo COM5 --uno COM8      # 시험용: 스캔 버튼을 Uno USB 에 직접

Zybo 콘솔 줄 형식 (docs/PROTOCOL.md, docs/SCAN_HDMI.md):
    G tag n hex768   스캔 지도 16x16 (칸마다 16진 3자리, FFF = 아직 안 잰 칸)
    K tag cls conf name us [name=prob ...]   CNN 추론 결과 (cls -1 = 가중치 없음)
    I / R / D        그림(비트맵) 모드 줄: 이 뷰어에서는 표시하지 않음 (스캐너 Uno가 아닐 때)
    S k=v ...        1초 통계
    L text           로그
    C n 16x4hex, CE  캡처 덤프 (cap 명령) → captures/ 에 저장, train_perceptron.py 입력
Nucleo VCP(115200)의 "N ..." 줄과 Uno USB(115200) 줄은 로그 창에 같이 보여 준다.
스캔 버튼(1회/연속/정지)은 Zybo 에 "scan once|loop|stop" 을 보내고, Zybo 가 Nucleo(UART) → Uno(I2C)로 전달한다.
PC 에는 Zybo 만 연결하면 된다. (--uno PORT 를 주면 시험용으로 Uno USB 에 s/L/x 를 직접 보냄)
아래 입력창에 명령을 치면 Zybo로 보낸다 (help, dec nn, w 4, rate 3, selftest 2 1, cap ...).
"""
import argparse
import csv
import os
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

try:
    import serial  # pyserial
except ImportError:  # --replay 는 pyserial 없이도 된다
    serial = None

CELL = 22               # 스캔 지도 한 칸 (px)
MAP_PX = 16 * CELL
# Zybo scan_class_rgb() 와 같은 클래스 색 (HDMI 화면과 같게)
CLASS_COLORS = ["#3070c0", "#d04040", "#40b040", "#e0a020", "#9040c0", "#20b0b0", "#c0c0c0", "#806040"]
HERE = os.path.dirname(os.path.abspath(__file__))
import sys  # noqa: E402
sys.path.insert(0, HERE)
import depth_calib  # noqa: E402
import lifi_scan  # noqa: E402
import scan_roi  # noqa: E402


def parse_stats(line):
    """'S ok=1 crc=0 ...' -> dict(str -> int)."""
    out = {}
    for tok in line[2:].split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            try:
                out[k] = int(v)
            except ValueError:
                pass
    return out


def parse_row(line):
    """'R 12 00FF...' -> (12, bytes[8]) 또는 None."""
    p = line.split()
    if len(p) != 3 or len(p[2]) != 16:
        return None
    try:
        return int(p[1]), bytes.fromhex(p[2])
    except ValueError:
        return None


def port_hint():
    """연결된 포트 목록. Zybo(Digilent FTDI)는 두 포트 중 두 번째(맥: ...1, 윈도우: 번호 큰 COM)가 UART."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return ""
    ports = sorted(list_ports.comports(), key=lambda p: p.device)
    lines = ["연결된 포트:"] + [f"  {p.device:40s} {p.description}" for p in ports]
    dig = [p.device for p in ports if "Digilent" in (p.description or "") or p.vid == 0x0403]
    if len(dig) >= 2:
        lines.append(f"Zybo UART 추천: --zybo {dig[-1]}")
    return "\n".join(lines)


UNO_VIDS = {0x2341, 0x2A03, 0x1A86, 0x10C4}  # Arduino, Arduino.org, CH340, CP210x
NUCLEO_VID = 0x0483                         # ST-LINK VCP
ZYBO_VID = 0x0403                           # Digilent FTDI (두 포트 중 뒤쪽이 UART)


def find_ports():
    """USB VID 로 보드 포트 찾기 -> {"zybo": dev, "nucleo": dev, "uno": dev} (없으면 None)."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return {}
    ports = sorted(list_ports.comports(), key=lambda p: p.device)
    pick = lambda f: [p.device for p in ports if p.vid is not None and f(p)]  # noqa: E731
    zy = pick(lambda p: p.vid == ZYBO_VID)
    nu = pick(lambda p: p.vid == NUCLEO_VID)
    un = pick(lambda p: p.vid in UNO_VIDS)
    # 맥은 cu.* / tty.* 가 둘 다 보인다: cu.* 를 쓴다
    pref = lambda lst: ([d for d in lst if "/cu." in d] or lst)  # noqa: E731
    zy, nu, un = pref(zy), pref(nu), pref(un)
    return {"zybo": zy[-1] if len(zy) >= 2 else (zy[0] if zy else None),
            "nucleo": nu[0] if nu else None, "uno": un[0] if un else None}


class Reader(threading.Thread):
    """시리얼(또는 기록 파일) 한 줄씩 → 큐. src는 'Z'(Zybo) 또는 'N'(Nucleo)."""

    def __init__(self, q, src, port=None, baud=921600, replay=None):
        super().__init__(daemon=True)
        self.q, self.src, self.replay = q, src, replay
        self.port = port
        self.ser = None
        if port:
            if serial is None:
                raise SystemExit("pyserial 이 필요하다: pip install pyserial")
            try:
                self.ser = serial.Serial(port, baud, timeout=0.2)
            except serial.SerialException as e:
                raise SystemExit(f"포트를 열 수 없다: {e}\n" + port_hint())

    def write(self, text):
        if self.ser:
            self.ser.write((text.strip() + "\r\n").encode("ascii", "ignore"))

    def run(self):
        if self.replay:
            with open(self.replay, encoding="utf-8", errors="replace") as fp:
                for line in fp:
                    line = line.rstrip("\r\n")
                    src = self.src
                    if line[:2] in ("Z ", "N ", "U "):  # 뷰어가 남긴 session_*.log 형식
                        src, line = line[0], line[2:]
                    self.q.put((src, line))
                    time.sleep(0.002 if line.startswith(("R", "C")) else 0.05)
            return
        buf = b""
        while True:
            try:
                buf += self.ser.read(512)
            except Exception as e:  # 케이블 뽑힘 등
                self.q.put((self.src, f"L serial error: {e}"))
                return
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self.q.put((self.src, raw.decode("ascii", "replace").strip()))


class Viewer:
    GRAPH_KEYS = [("Bps", "#1f77b4", "B/s"), ("fer_ppm", "#d62728", "FER ppm"), ("cpu", "#2ca02c", "CPU %"),
                  ("thr", "#ff7f0e", "thr(빛 평균)"), ("amp", "#9467bd", "amp(깜빡임)")]

    def __init__(self, root, zybo, nucleo, logdir, uno=None):
        self.root, self.zybo, self.nucleo, self.uno = root, zybo, nucleo, uno
        self.q = queue.Queue()
        zybo.q = self.q
        for r in (nucleo, uno):
            if r:
                r.q = self.q
        os.makedirs(logdir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.logdir = logdir
        self.raw_log = open(os.path.join(logdir, f"session_{stamp}.log"), "w", encoding="utf-8")
        self.csv_fp = open(os.path.join(logdir, f"stats_{stamp}.csv"), "w", newline="", encoding="utf-8")
        self.csv = None
        self.history = []
        self.cap_lines = None
        self.scan_tag = None
        self.scan_saved_tag = None
        self.ai_fp = open(os.path.join(logdir, f"ai_{stamp}.csv"), "w", newline="", encoding="utf-8")
        self.ai_csv = csv.writer(self.ai_fp)
        self.ai_csv.writerow(["t", "tag", "cls", "name", "conf_pct", "infer_us", "probs"])

        root.title("LiFi 스캔 AI 뷰어")
        left = ttk.Frame(root, padding=6)
        left.grid(row=0, column=0, sticky="n")
        right = ttk.Frame(root, padding=6)
        right.grid(row=0, column=1, sticky="nsew")
        root.columnconfigure(1, weight=1)
        root.rowconfigure(0, weight=1)

        bold = ("TkDefaultFont", 11, "bold")
        ttk.Label(left, text="광통신으로 받은 스캔 지도  (Uno 스캐너 → Nucleo → 레이저 → Zybo)",
                  font=bold).pack(anchor="w")
        self.canvas = tk.Canvas(left, width=MAP_PX, height=MAP_PX, bg="#202020", highlightthickness=0)
        self.canvas.pack(pady=(2, 0))
        self.canvas.create_text(MAP_PX / 2, MAP_PX / 2, text="스캔 지도 대기 중", fill="#aaaaaa",
                                font=("TkDefaultFont", 14), tags="scan")
        self.prog = ttk.Progressbar(left, length=MAP_PX, maximum=256)
        self.prog.pack(pady=(3, 0))
        self.map_label = ttk.Label(left, text="받은 칸 0/256", font=("TkDefaultFont", 10))
        self.map_label.pack(anchor="w")
        viewrow = ttk.Frame(left)
        viewrow.pack(anchor="w")
        ttk.Label(viewrow, text="표시").pack(side="left")
        self.map_view = tk.StringVar(value="roi")
        for label, val in [("ROI 강조 (가운데 빨강, 주변 바닥)", "roi"), ("원본 ADC 격자·값", "grid")]:
            ttk.Radiobutton(viewrow, text=label, value=val, variable=self.map_view,
                            command=self.draw_map).pack(side="left", padx=2)
        self.map_vals = None
        self.map_photo = None
        scanrow = ttk.Frame(left)
        scanrow.pack(fill="x", pady=(2, 4))
        via = (f"Uno USB {os.path.basename(uno.port)}" if uno else "Zybo → Nucleo → Uno")
        ttk.Label(scanrow, text=f"스캔 제어 ({via})").pack(side="left")
        for label, kind in [("1회", "once"), ("연속", "loop"), ("정지", "stop")]:
            ttk.Button(scanrow, text=label, command=lambda k=kind: self.scan_ctl(k)).pack(side="left", padx=1)
        # ---- 스캔 범위 (D5 가로 / D6 세로, 도): 1회·연속 스캔이 이 범위를 16칸으로 나눠 움직임 ----
        rng = ttk.LabelFrame(left, text="스캔 범위 (도, 0~180) — 다음 스캔부터 적용", padding=4)
        rng.pack(fill="x", pady=(0, 4))
        self.range_vars = []
        for name in ("D5 가로", "D6 세로"):
            row = ttk.Frame(rng)
            row.pack(fill="x")
            ttk.Label(row, text=name, width=7).pack(side="left")
            for lab, init in (("시작", 0), ("끝", 180)):
                ttk.Label(row, text=lab).pack(side="left", padx=(6, 1))
                var = tk.IntVar(value=init)
                ttk.Spinbox(row, from_=0, to=180, increment=5, width=5, textvariable=var).pack(side="left")
                self.range_vars.append(var)
            ttk.Label(row, text="도").pack(side="left", padx=2)
        brow = ttk.Frame(rng)
        brow.pack(fill="x", pady=(2, 0))
        for label, r in [("전체 0~180", (0, 180, 0, 180)), ("가운데 45~135", (45, 135, 45, 135)),
                         ("가운데 60~120", (60, 120, 60, 120))]:
            ttk.Button(brow, text=label, command=lambda r=r: self.range_set(r)).pack(side="left", padx=1)
        ttk.Button(brow, text="범위 적용", command=self.range_send).pack(side="right", padx=1)

        # ---- Zybo CNN 추론 결과 (K 줄) ----
        ai = ttk.LabelFrame(left, text="Zybo AI 추론 결과 (PS CNN)", padding=6)
        ai.pack(fill="x", pady=2)
        self.ai_class = tk.Label(ai, text="대기", font=("TkDefaultFont", 24, "bold"), bg="#404040", fg="white",
                                 width=14, pady=6)
        self.ai_class.pack(fill="x")
        self.ai_info = ttk.Label(ai, text="지도 256칸이 다 차면 Zybo가 추론한다", font=("TkDefaultFont", 10))
        self.ai_info.pack(anchor="w", pady=(3, 0))
        self.prob_canvas = tk.Canvas(ai, width=MAP_PX - 14, height=24, bg="white", highlightthickness=0)
        self.prob_canvas.pack(pady=2)
        self.hdmi_label = ttk.Label(ai, text="HDMI: 상태 모름 (추론 결과는 HDMI 연결과 상관없이 여기 표시)",
                                    font=("TkDefaultFont", 9), foreground="#555555")
        self.hdmi_label.pack(anchor="w")
        ttk.Label(left, text="최근 추론").pack(anchor="w", pady=(4, 0))
        self.hist = tk.Listbox(left, height=5, font=("Courier", 10))
        self.hist.pack(fill="x")
        lt = ttk.Frame(left)
        lt.pack(fill="x", pady=(4, 0))
        ttk.Label(lt, text="광통신 링크").pack(side="left")
        ttk.Button(lt, text="연결 점검 (UART·SPI)", command=lambda: self.send("linktest")).pack(side="right")
        ai_row = ttk.Frame(left)
        ai_row.pack(fill="x")
        ttk.Label(ai_row, text="AI 출력").pack(side="left")
        ttk.Button(ai_row, text="car 고정", command=lambda: self.send("ai car")).pack(side="left", padx=1)
        ttk.Button(ai_row, text="모델 결과", command=lambda: self.send("ai auto")).pack(side="left", padx=1)
        self.linktest_label = ttk.Label(left, text="연결 점검: 아직 안 함", justify="left",
                                        font=("TkDefaultFont", 10), foreground="#555555")
        self.linktest_label.pack(anchor="w")
        self.linktest_lines = {}
        self.stat_label = ttk.Label(left, text="", justify="left", font=("Courier", 10))
        self.stat_label.pack(anchor="w")

        # ---- 수광 값 실시간 (Zybo M 줄, 0.1초마다) ----
        monrow = ttk.Frame(right)
        monrow.pack(fill="x")
        self.mon_label = ttk.Label(monrow, text="수광 값: M 줄 대기 중 (Zybo 새 BOOT.BIN 필요)",
                                   font=("Courier", 13, "bold"), foreground="#1f4e78")
        self.mon_label.pack(side="left")
        ttk.Button(monrow, text="0점 잡기 (가리고 누름)", command=self.mon_zero).pack(side="right", padx=2)
        self.mon_scale = tk.StringVar(value="자동")
        ttk.Combobox(monrow, textvariable=self.mon_scale, values=["자동", "0~4095"], state="readonly",
                     width=7).pack(side="right", padx=2)
        ttk.Label(monrow, text="세로축").pack(side="right")
        laserrow = ttk.Frame(right)
        laserrow.pack(fill="x", pady=(2, 0))
        ttk.Label(laserrow, text="레이저 시험 (Nucleo)").pack(side="left")
        for label, c in [("켜기", "laser on"), ("끄기", "laser off"), ("1 Hz", "laser 1"), ("5 Hz", "laser 5"),
                         ("50 Hz", "laser 50"), ("200 Hz", "laser 200"), ("데이터 송신", "laser data")]:
            ttk.Button(laserrow, text=label, command=lambda c=c: self.send(c)).pack(side="left", padx=1)
        self.laser_hz = ttk.Spinbox(laserrow, from_=1, to=253, width=5)
        self.laser_hz.set(10)
        self.laser_hz.pack(side="left", padx=(8, 1))
        ttk.Button(laserrow, text="Hz 깜빡임", command=lambda: self.send(f"laser {self.laser_hz.get()}")).pack(side="left")
        # 수광 극성: BPW34 TIA = 빛 많을수록 전압 위 (반전 끔), DM2007 등 모듈 AO/DO = 빛 많을수록 아래 (반전 켬)
        ttk.Button(laserrow, text="극성 반전 켬 (DM2007)", command=lambda: self.send("invert 1")).pack(side="left", padx=(8, 1))
        ttk.Button(laserrow, text="반전 끔 (BPW34)", command=lambda: self.send("invert 0")).pack(side="left")
        self.mon_canvas = tk.Canvas(right, height=150, bg="white")
        self.mon_canvas.pack(fill="x", pady=(2, 6))
        self.mon_hist = []
        self.mon_base = None
        # ---- 수중 거리 (깜빡임 폭 -> 거리, pc/depth_calib.py 로 보정) ----
        deprow = ttk.Frame(right)
        deprow.pack(fill="x", pady=(0, 4))
        ttk.Label(deprow, text="기준 거리(cm, 보정 기록용)").pack(side="left")
        self.depth_label = ttk.Entry(deprow, width=6)
        self.depth_label.pack(side="left", padx=2)
        ttk.Button(deprow, text="지움", command=lambda: self.depth_label.delete(0, "end")).pack(side="left")
        ttk.Button(deprow, text="보정 다시 읽기", command=self.load_depth_cal).pack(side="right", padx=2)
        ttk.Button(deprow, text="스캔 모드", command=self.open_scan).pack(side="right", padx=2)
        self.scan_win = None
        self.depth_out = ttk.Label(deprow, text="", font=("Courier", 13, "bold"), foreground="#d62728")
        self.depth_out.pack(side="left", padx=10)
        self.mon_csv_fp = open(os.path.join(logdir, f"mon_{stamp}.csv"), "w", newline="", encoding="utf-8")
        self.mon_csv = csv.writer(self.mon_csv_fp)
        self.mon_csv.writerow(["t", "lvl", "min", "max", "swing", "thr", "amp", "label_cm", "swing_1s", "est_cm"])
        self.mon_rows = 0
        self.depth_cal = None
        self.load_depth_cal(quiet=True)

        self.graph = tk.Canvas(right, height=180, bg="white")
        self.graph.pack(fill="x")
        self.log = tk.Text(right, height=22, width=90, font=("Courier", 9))
        self.log.pack(fill="both", expand=True, pady=4)
        bar = ttk.Frame(right)
        bar.pack(fill="x")
        self.cmd = ttk.Entry(bar)
        self.cmd.pack(side="left", fill="x", expand=True)
        self.cmd.bind("<Return>", self.send_cmd)
        for label, c in [("help", "help"), ("stat", "stat"), ("selftest", "selftest"), ("cap", "cap"), ("clear", "clear")]:
            ttk.Button(bar, text=label, command=lambda c=c: self.send(c)).pack(side="left", padx=2)
        root.after(30, self.poll)

    # ------------------------------------------------------------ 입출력
    def send(self, text):
        self.append(f"> {text}")
        self.zybo.write(text)

    def scan_ctl(self, kind):
        """스캔 시작/연속/정지. 기본: Zybo 콘솔 "scan ..." -> PL UART-lite -> Nucleo -> I2C -> Uno.
        --uno PORT 를 직접 준 경우에만 Uno USB 로 s/L/x 를 보낸다 (시험용)."""
        if self.uno:
            c = {"once": "s", "loop": "L", "stop": "x"}[kind]
            self.append(f"> [uno] {c}")
            self.uno.write(c)
        else:
            self.send(f"scan {kind}")

    def range_set(self, r):
        for var, v in zip(self.range_vars, r):
            var.set(v)
        self.range_send()

    def range_send(self):
        """스캔 범위 → Zybo "range A0 A1 B0 B1" (Nucleo → SPI → Uno, 다음 스캔부터)."""
        try:
            r = [max(0, min(180, int(v.get()))) for v in self.range_vars]
        except (tk.TclError, ValueError):
            self.append("스캔 범위: 0~180 숫자를 넣어야 한다")
            return
        if self.uno:
            self.append("스캔 범위는 Zybo 경로로만 보낸다 (--uno 시험 모드에서는 Uno 시리얼 w/u 사용)")
            return
        self.send("range {} {} {} {}".format(*r))

    def send_cmd(self, _evt=None):
        text = self.cmd.get().strip()
        if text:
            self.send(text)
            self.cmd.delete(0, "end")

    def append(self, text):
        self.log.insert("end", text + "\n")
        if int(self.log.index("end-1c").split(".")[0]) > 2000:
            self.log.delete("1.0", "500.0")
        self.log.see("end")

    def poll(self):
        n = 0
        while not self.q.empty() and n < 400:
            src, line = self.q.get()
            n += 1
            if line:
                self.raw_log.write(f"{src} {line}\n")
                self.handle(src, line)
        self.raw_log.flush()
        self.root.after(30, self.poll)

    # ------------------------------------------------------------ 줄 처리
    def handle(self, src, line):
        if src == "U":
            self.append("[uno] " + line)
            return
        if src == "N":
            if line.startswith("N "):
                self.append("[nucleo] " + line[2:])
            else:
                self.append("[nucleo] " + line)
            return
        kind = line[:1]
        if self.cap_lines is not None and kind == "C":
            if line.startswith("CE"):
                self.save_capture()
            else:
                self.cap_lines.append(line)
            return
        if kind == "G" and line[1:2] == " ":
            self.on_scan(line)
            return
        if kind == "K" and line[1:2] == " ":
            self.on_infer(line)
            return
        if kind in "IRD" and line[1:2] == " ":
            # 그림(비트맵) 모드: Uno가 스캐너 스케치가 아닐 때. 줄마다 쓰지 않고 시작/끝만 알린다.
            if kind == "I":
                self.map_label.config(text=f"그림(비트맵) 수신 중 tag={line[2:]} — Uno에 lifi_scan_uno 를 올려야 스캔 지도가 온다")
            elif kind == "D":
                self.append(f"bitmap image done: {line[2:]} (이 뷰어는 스캔 지도만 표시)")
            return
        if kind == "S":
            self.on_stats(parse_stats(line))
        elif kind == "M" and line[1:2] == " ":
            self.on_monitor(parse_stats(line))
        elif kind == "C" and line[1:2] == " ":
            self.cap_lines = [line]
        else:
            text = line[2:] if line.startswith("L ") else line
            if text.startswith("linktest:"):
                self.on_linktest(text)
            if "hdmi" in text.lower() or "HDMI" in text:
                self.on_hdmi_log(text)
            self.append(text)

    def on_linktest(self, text):
        """Zybo linktest 결과 줄 -> UART / SPI 두 줄 요약 (OK 초록, FAIL 빨강)."""
        t = text[len("linktest:"):].strip()
        if t.startswith("PING"):
            self.linktest_lines = {"UART": "UART Zybo↔Nucleo: 확인 중…", "SPI": "SPI Nucleo↔Uno: 확인 중…"}
        elif t.startswith("UART"):
            self.linktest_lines["UART"] = ("UART Zybo↔Nucleo: " + ("정상 " + t.split("(", 1)[-1].rstrip(")")
                                           if "OK" in t else "응답 없음 (배선·Nucleo 펌웨어 확인)"))
            if "FAIL" in t:
                self.linktest_lines["SPI"] = "SPI Nucleo↔Uno: UART 가 안 되어 확인 못 함"
        elif t.startswith("SPI"):
            self.linktest_lines["SPI"] = "SPI Nucleo↔Uno: " + t.split(" ", 2)[-1]
        txt = "\n".join(self.linktest_lines.get(k, "") for k in ("UART", "SPI")).strip()
        bad = any(w in txt for w in ("응답 없음", "FAIL", "PARTIAL", "못 함"))
        ok = "정상" in txt and " OK:" in txt
        self.linktest_label.config(text=txt, foreground="#c00000" if bad else "#2c7a2c" if ok else "#555555")

    def on_hdmi_log(self, text):
        t = text.lower()
        if "not in this bitstream" in t:
            msg, col = "HDMI: 이 비트스트림에 없음 (PC 표시만 사용)", "#555555"
        elif "monitor connected" in t:
            msg, col = "HDMI: 모니터 연결됨 (HDMI에도 같은 결과 표시)", "#2c7a2c"
        elif "not connected" in t:
            msg, col = "HDMI: 모니터 없음 (추론은 계속, PC에만 표시)", "#555555"
        elif "ready" in t:
            msg, col = "HDMI: 출력 준비됨", "#2c7a2c"
        else:
            return
        self.hdmi_label.config(text=msg, foreground=col)

    def on_infer(self, line):
        """K tag cls conf name us [name=prob ...] -> 결과 상자, 확률 막대, 최근 목록, ai_*.csv."""
        p = line.split()
        if len(p) < 6:
            return
        try:
            tag, cls, conf, us = p[1], int(p[2]), int(p[3]), int(p[5])
        except ValueError:
            return
        name = p[4]
        probs = []
        cnn = None
        for tok in p[6:]:
            if tok.startswith("cnn="):  # 출력 고정일 때 실제 CNN 결과 (이름:확률)
                n_, _, v_ = tok[4:].partition(":")
                cnn = (n_, v_)
                continue
            if "=" in tok:
                n, v = tok.rsplit("=", 1)
                try:
                    probs.append((n, int(v)))
                except ValueError:
                    pass
        if cls < 0:
            self.ai_class.config(text="가중치 없음", bg="#404040")
            self.ai_info.config(text="pc/scan_ml/export_weights.py 로 가중치를 넣고 build_sw.tcl → BOOT.BIN")
            probs = []
        else:
            self.ai_class.config(text=name, bg=CLASS_COLORS[cls % len(CLASS_COLORS)])
            info = f"확률 {conf} %   추론 {us} µs   지도 tag {tag}   {time.strftime('%H:%M:%S')}"
            if cnn:
                info = f"출력 고정 (CNN 결과 {cnn[0]} {cnn[1]} %)   추론 {us} µs   tag {tag}"
            self.ai_info.config(text=info)
        self.draw_probs(probs or ([(name, conf)] if cls >= 0 else []))
        self.hist.insert(0, f"{time.strftime('%H:%M:%S')}  tag {tag:>2}  {name:<10} {conf:3d} %  {us} us")
        if self.hist.size() > 50:
            self.hist.delete(50, "end")
        self.ai_csv.writerow([round(time.time(), 2), tag, cls, name, conf, us,
                              " ".join(f"{n}={v}" for n, v in probs)])
        self.ai_fp.flush()
        self.append(f"AI: tag {tag} -> {name} {conf} % ({us} us)")

    def draw_map(self):
        """마지막 G 지도를 그림: ROI 강조(부드러운 보간, Zybo HDMI 와 같은 색) 또는 원본 ADC 격자·값."""
        vals = self.map_vals
        if vals is None:
            return
        c = self.canvas
        c.delete("scan")
        if self.map_view.get() == "roi":
            n = MAP_PX // 4  # 보간 해상도, 4배 확대해서 표시
            ph = tk.PhotoImage(width=n, height=n)
            ph.put(" ".join(scan_roi.smooth_rows([v if v <= 1023 else None for v in vals], n)), to=(0, 0))
            self.map_photo = ph.zoom(4)
            c.create_image(0, 0, anchor="nw", image=self.map_photo, tags="scan")
            return
        ok = [v for v in vals if v <= 1023]
        lo, hi = (min(ok), max(ok)) if ok else (0, 1)
        span = (hi - lo) or 1
        cs = CELL
        for i, v in enumerate(vals):
            y, x = divmod(i, 16)
            fill = "#555555" if v > 1023 else lifi_scan._color((v - lo) / span)
            c.create_rectangle(x * cs, y * cs, (x + 1) * cs, (y + 1) * cs, fill=fill, outline="#222222", tags="scan")
            if v <= 1023:
                c.create_text(x * cs + cs / 2, y * cs + cs / 2, text=str(v), font=("TkDefaultFont", 7),
                              fill="white" if (v - lo) / span < 0.5 else "black", tags="scan")

    def draw_probs(self, probs):
        c = self.prob_canvas
        c.delete("all")
        W = int(c["width"])
        h = 20
        c.config(height=max(1, len(probs)) * (h + 4))
        for i, (n, v) in enumerate(probs):
            y = i * (h + 4) + 2
            c.create_rectangle(90, y, W - 40, y + h, fill="#eeeeee", outline="")
            c.create_rectangle(90, y, 90 + (W - 130) * v / 100, y + h, fill=CLASS_COLORS[i % len(CLASS_COLORS)],
                               outline="")
            c.create_text(4, y + h / 2, anchor="w", text=n, font=("TkDefaultFont", 10))
            c.create_text(W - 4, y + h / 2, anchor="e", text=f"{v} %", font=("TkDefaultFont", 10))

    def on_scan(self, line):
        """G tag n_done hex768: 16x16 ADC (FFF = 아직 안 잰 칸) -> 캔버스에 색 칸, 완성되면 CSV 저장."""
        p = line.split()
        if len(p) < 4 or len(p[3]) < 768:
            return
        tag, done, hx = p[1], int(p[2]), p[3]
        if tag != self.scan_tag:  # 새 스캔: 이전 추론 결과는 흐리게
            self.scan_tag = tag
            if self.ai_class["text"] not in ("대기", "가중치 없음"):
                self.ai_class.config(bg="#808080")
                self.ai_info.config(text=f"새 지도 tag {tag} 수신 중 — 이전 결과: {self.ai_class['text']}")
        vals = [int(hx[3 * i:3 * i + 3], 16) for i in range(256)]
        ok = [v for v in vals if v <= 1023]
        lo, hi = (min(ok), max(ok)) if ok else (0, 1)
        self.map_vals = vals
        self.draw_map()
        self.prog["value"] = done
        self.map_label.config(text=f"스캔 지도 tag={tag}   받은 칸 {done}/256   ADC {lo}~{hi}"
                                   + ("   → 완성, 추론 대기" if done == 256 else ""))
        # Zybo 는 여러 장에 걸쳐 칸을 합쳐 보내므로, 256칸이 다 찬 지도가 바뀌었을 때만 저장
        if done == 256 and self.scan_saved_tag != vals:
            self.scan_saved_tag = vals
            path = os.path.join(self.logdir, time.strftime("zscan_%Y%m%d_%H%M%S.csv"))
            with open(path, "w", encoding="utf-8") as fp:
                fp.write("Y/X," + ",".join(str(i) for i in range(16)) + "\n")
                for y in range(16):
                    fp.write(f"{y}," + ",".join(str(v) for v in vals[16 * y:16 * y + 16]) + "\n")
            self.append(f"scan map saved (LiFi 수신): {path}")

    def on_stats(self, s):
        if not s:
            return
        s["t"] = round(time.time(), 2)
        if self.csv is None:
            self.csv_keys = ["t"] + [k for k in s if k != "t"]
            self.csv = csv.DictWriter(self.csv_fp, fieldnames=self.csv_keys, extrasaction="ignore")
            self.csv.writeheader()
        self.csv.writerow(s)
        self.csv_fp.flush()
        self.history = (self.history + [s])[-120:]
        dec = {0: "PL", 1: "PS", 2: "NN"}.get(s.get("dec"), s.get("dec"))
        txt = (f"rate   {s.get('rate', 0):>6} bps   dec {dec}\n"
               f"ok     {s.get('ok', 0):>6}   crc {s.get('crc', 0)}  abort {s.get('abort', 0)}  dup {s.get('dup', 0)}\n"
               f"B/s    {s.get('Bps', 0):>6}   FER {s.get('fer_ppm', 0)} ppm  BER~{s.get('ber_ppm', 0)} ppm\n"
               f"thr    {s.get('thr', 0):>6}   amp {s.get('amp', 0)}  lock {s.get('lock', 0)}  link {s.get('link', 0)}\n"
               f"cpu    {s.get('cpu', 0):>5}%   swload {s.get('swload_permil', 0)}‰  proc {s.get('proc_us', 0)} us\n"
               f"images {s.get('img', 0):>6}   last {s.get('img_ms', 0)} ms")
        self.stat_label.config(text=txt)
        self.draw_graph()

    # ------------------------------------------------------------ 수광 값 실시간
    def mon_zero(self):
        if self.mon_hist:
            last = self.mon_hist[-10:]
            self.mon_base = sum(m["lvl"] for m in last) / len(last)
            self.append(f"수광 0점 = {self.mon_base:.0f} (이 값을 빼서 변화량을 표시)")

    def on_monitor(self, m):
        if not m or "lvl" not in m:
            return
        self.mon_hist = (self.mon_hist + [m])[-300:]  # 30초
        lvl, lo, hi = m["lvl"], m.get("min", m["lvl"]), m.get("max", m["lvl"])
        swing = hi - lo
        txt = f"평균 {lvl:4d} ({lvl / 4095:.3f} V)  깜빡임 폭 {swing:4d}"
        if self.mon_base is not None:
            txt += f"  0점 대비 {lvl - self.mon_base:+.0f}"
        txt += "  → " + ("깜빡임 보임" if swing > 40 else "빛 있음, 깜빡임 없음" if lvl > (self.mon_base or 0) + 20 else "변화 없음")
        self.mon_label.config(text=txt)
        lab = self.depth_label.get().strip()
        if self.scan_win:
            self.scan_win.feed(swing)
        rec = f"기록 중 {lab} cm" if lab else ""
        sw = sorted(h.get("max", h["lvl"]) - h.get("min", h["lvl"]) for h in self.mon_hist[-10:])
        med = sw[len(sw) // 2]  # 1초 중앙값
        est = ""  # CSV est_cm: 추정 높이 (신호 없음/보정 없음이면 빈 칸)
        if self.depth_cal:
            det = self.depth_cal.get("detect")
            if det is not None and med < det:
                self.depth_out.config(text=f"신호 없음 (깜빡임 폭 {med} < {det:.0f})  {rec}")
            else:
                d, out = depth_calib.estimate(med, self.depth_cal)
                est = round(d, 2)
                rng = f"{self.depth_cal['d_min']:g}~{self.depth_cal['d_max']:g}"
                self.depth_out.config(text=f"추정 거리 {d:5.1f} cm  (폭 {med})" + (f" 보정 범위 {rng} 밖" if out else "")
                                      + f"  {rec}")
        else:
            self.depth_out.config(text=rec or "보정 없음 (depth_calib.py)")
        self.mon_csv.writerow([round(time.time(), 2), lvl, lo, hi, swing, m.get("thr", ""), m.get("amp", ""), lab,
                               med, est])
        self.mon_rows += 1
        if self.mon_rows % 10 == 0:  # 1초마다 flush
            self.mon_csv_fp_flush()
        self.draw_monitor()

    def mon_csv_fp_flush(self):
        try:
            self.mon_csv_fp.flush()
        except AttributeError:
            pass

    def open_scan(self):
        if self.scan_win:
            self.scan_win.win.lift()
        else:
            self.scan_win = lifi_scan.ScanWindow(self)

    def load_depth_cal(self, quiet=False):
        self.depth_cal = depth_calib.load()
        if not quiet:
            self.append("거리 보정 " + (f"읽음: swing = {self.depth_cal['k']:.0f}/(d+{self.depth_cal['d0']:.2f})^2"
                                     f" + {self.depth_cal['c']:.1f}" if self.depth_cal else "파일 없음 (pc/depth_calib.json)"))

    def draw_monitor(self):
        c = self.mon_canvas
        c.delete("all")
        w = max(c.winfo_width(), 400)
        h = int(c["height"])
        hist = self.mon_hist
        if self.mon_scale.get() == "자동":
            lo_v = min(m.get("min", m["lvl"]) for m in hist)
            hi_v = max(m.get("max", m["lvl"]) for m in hist)
            pad = max(5, (hi_v - lo_v) // 10)
            lo_v, hi_v = max(0, lo_v - pad), min(4095, hi_v + pad)
        else:
            lo_v, hi_v = 0, 4095
        span = max(hi_v - lo_v, 1)

        def y(v):
            return h - 4 - (h - 24) * (v - lo_v) / span

        def x(i):
            return w * i / 299.0
        if len(hist) >= 2:
            band = [(x(i), y(m.get("max", m["lvl"]))) for i, m in enumerate(hist)]
            band += [(x(i), y(m.get("min", m["lvl"]))) for i, m in reversed(list(enumerate(hist)))]
            c.create_polygon(*[v for p in band for v in p], fill="#e3d7f2", outline="")
            c.create_line(*[v for i, m in enumerate(hist) for v in (x(i), y(m.get("thr", 0)))], fill="#ff7f0e", dash=(4, 3))
            c.create_line(*[v for i, m in enumerate(hist) for v in (x(i), y(m["lvl"]))], fill="#1f77b4", width=2)
        if self.mon_base is not None and lo_v <= self.mon_base <= hi_v:
            c.create_line(0, y(self.mon_base), w, y(self.mon_base), fill="#888", dash=(2, 2))
        c.create_text(6, 9, anchor="w", font=("TkDefaultFont", 9),
                      text=f"파랑 평균  보라 띠 최소~최대(깜빡임)  주황 점선 thr  회색 0점   축 {lo_v}~{hi_v}  (최근 30초)")

    def draw_graph(self):
        g = self.graph
        g.delete("all")
        w = max(g.winfo_width(), 400)
        h = int(g["height"])
        for i, (key, color, label) in enumerate(self.GRAPH_KEYS):
            vals = [s.get(key, 0) for s in self.history]
            top = max(vals + [1])
            g.create_text(8 + (i % 3) * 210, 9 + (i // 3) * 15, anchor="w", fill=color,
                          font=("TkDefaultFont", 9), text=f"{label} (max {top})")
            if len(vals) < 2:
                continue
            pts = []
            for j, v in enumerate(vals):
                pts += [w * j / 119.0, h - 6 - (h - 44) * v / top]
            g.create_line(*pts, fill=color, width=2)

    def save_capture(self):
        path = os.path.join(self.logdir, time.strftime("capture_%Y%m%d_%H%M%S.txt"))
        with open(path, "w", encoding="utf-8") as fp:
            fp.write("\n".join(self.cap_lines) + "\nCE\n")
        self.append(f"capture saved: {path} ({len(self.cap_lines)} lines) -> python pc/train_perceptron.py {path}")
        words = []
        for line in self.cap_lines:
            for h in line.split()[2:]:
                try:
                    words.append(int(h, 16))
                except ValueError:
                    pass
        self.cap_lines = None
        if words:
            self.show_capture(words, os.path.basename(path))

    def show_capture(self, words, title):
        """캡처 파형 창: 위 = XADC 샘플(0~4095 = JA1 0~1 V), 아래 = 슬라이서/비트/잠금/프레임 비트."""
        x = [w & 0xFFF for w in words]
        lo, hi = min(x), max(x)
        win = tk.Toplevel(self.root)
        win.title(f"capture {title}")
        W, H, top = 1024, 300, 20
        c = tk.Canvas(win, width=W, height=H + 90, bg="white")
        c.pack()
        span = max(hi - lo, 1)
        pts = []
        for i, v in enumerate(x):
            pts += [i * W / len(x), top + H - (v - lo) * (H - 10) / span]
        c.create_line(*pts, fill="#1f77b4")
        mean = sum(x) / len(x)
        c.create_text(6, 8, anchor="w",
                      text=f"XADC min {lo}  max {hi}  평균 {mean:.0f}  (≈ {mean / 4095:.3f} V at JA1)  "
                           f"변화폭 {hi - lo}  →  {'깜빡임 보임' if hi - lo > 80 else '변화 거의 없음 (빛이 일정하거나 없음)'}")
        for k, (bit, name, color) in enumerate([(15, "slicer", "#d62728"), (14, "bit", "#2ca02c"),
                                                 (13, "locked", "#9467bd"), (12, "in_frame", "#ff7f0e")]):
            y0 = top + H + 12 + k * 17
            c.create_text(4, y0 + 5, anchor="w", text=name, fill=color, font=("Courier", 8))
            seg = []
            for i, w in enumerate(words):
                seg += [60 + i * (W - 60) / len(words), y0 + (0 if (w >> bit) & 1 else 10)]
            c.create_line(*seg, fill=color)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--zybo", help="Zybo USB-UART 포트 (J14 micro-USB)")
    ap.add_argument("--zybo-baud", type=int, default=921600)
    ap.add_argument("--nucleo", help="Nucleo ST-LINK VCP 포트 (기본: 자동으로 찾음)")
    ap.add_argument("--uno", help="시험용 Uno USB 포트 (주면 스캔 버튼을 Uno 에 직접 보냄, 자동으로 열지 않음)")
    ap.add_argument("--no-auto", action="store_true", help="Zybo/Nucleo 포트를 자동으로 찾지 않음")
    ap.add_argument("--replay", help="session_*.log 또는 Zybo 출력 기록 파일")
    ap.add_argument("--logdir", default=os.path.join(HERE, "logs"))
    a = ap.parse_args()
    found = {} if a.no_auto else find_ports()
    if not (a.zybo or a.replay):
        a.zybo = found.get("zybo")
        if not a.zybo:
            ap.error("--zybo PORT 또는 --replay FILE 이 필요하다 (Zybo 포트를 자동으로 못 찾음)\n" + port_hint())
        print(f"Zybo 포트 자동 선택: {a.zybo}")
    q = queue.Queue()
    zybo = Reader(q, "Z", a.zybo, a.zybo_baud, replay=a.replay)

    def opt(src, port, auto_key):
        """선택 포트 열기. 자동으로 찾은 포트는 못 열어도 (다른 프로그램이 사용 중 등) 뷰어는 계속 뜬다."""
        auto = not port and not a.replay
        port = port or (found.get(auto_key) if auto else None)
        if not port:
            return None
        try:
            r = Reader(q, src, port, 115200)
        except SystemExit as e:
            if not auto:
                raise
            print(f"{auto_key} 포트 {port} 를 열 수 없어 건너뜀: {str(e).splitlines()[0]}")
            return None
        print(f"{auto_key} 포트{' 자동' if auto else ''}: {port}")
        return r

    nucleo = opt("N", a.nucleo, "nucleo")
    uno = Reader(q, "U", a.uno, 115200) if a.uno else None  # 열면 Uno 가 리셋되므로 직접 줄 때만
    root = tk.Tk()
    Viewer(root, zybo, nucleo, a.logdir, uno)
    zybo.start()
    for r in (nucleo, uno):
        if r:
            r.start()
    root.mainloop()


if __name__ == "__main__":
    main()
