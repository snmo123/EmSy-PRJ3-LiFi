#!/usr/bin/env python3
"""Save complete Arduino 16×16 scan frames from USB serial or a serial log."""

from __future__ import annotations

import argparse
import os
import re
import sys
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4

import numpy as np


GRID = 16
START = "===== SCAN START ====="
HEADER = "X,Y,ADC,Measure_us"
COMPLETE = "===== SCAN COMPLETE ====="
ABORT = "SCAN ABORTED"
ROW = re.compile(r"([0-9]{1,2}),([0-9]{1,2}),([0-9]{1,4}),([0-9]{1,10})")


class ScanParser:
    """Use the firmware's point stream. Ignore the final repeated ADC table."""

    def __init__(self):
        self.adc = np.empty((GRID, GRID), dtype=np.uint16)
        self.measure_us = np.empty((GRID, GRID), dtype=np.uint32)
        self.seen = np.zeros((GRID, GRID), dtype=bool)
        self.phase = "idle"
        self.points = 0

    def feed(self, line: str):
        line = line.strip()
        if line == START:
            self.seen.fill(False)
            self.points = 0
            self.phase = "header"
            return None
        if line == ABORT or line.startswith("LASER SCANNING SYSTEM"):
            self.phase = "idle"
            return None
        if line == COMPLETE:
            valid = self.phase in {"points", "footer"} and self.points == GRID * GRID
            self.phase = "idle"
            if valid:
                return self.adc.copy(), self.measure_us.copy()
            return None
        if self.phase == "header" and line == HEADER:
            self.phase = "points"
            return None
        if self.phase != "points" or not line:
            return None
        if line.startswith("Total Scan Time:") or line == "===== RAW ADC MAP =====":
            self.phase = "footer" if self.points == GRID * GRID else "idle"
            return None

        match = ROW.fullmatch(line)
        if match is None:
            self.phase = "idle"
            return None
        x, y, adc, duration = map(int, match.groups())
        if (x >= GRID or y >= GRID or adc > 1023 or duration > 0xFFFFFFFF
                or self.seen[y, x]):
            self.phase = "idle"
            return None
        self.adc[y, x] = adc
        self.measure_us[y, x] = duration
        self.seen[y, x] = True
        self.points += 1
        return None


def save_scan(output: Path, data, label: str, group: str, source: str):
    output.mkdir(parents=True, exist_ok=True)
    created = datetime.now(timezone.utc)
    timestamp = created.strftime("%Y%m%dT%H%M%S")
    path = output / f"{timestamp}_{uuid4().hex}.npz"
    adc, measure_us = data
    with tempfile.NamedTemporaryFile(dir=output, suffix=".tmp", delete=False) as tmp:
        staging = Path(tmp.name)
        try:
            np.savez_compressed(
                tmp, adc=adc, measure_us=measure_us,
                label=np.asarray(label), group=np.asarray(group),
                captured_at_utc=np.asarray(created.isoformat()),
                source=np.asarray(source),
            )
            tmp.close()
            os.replace(staging, path)
        finally:
            staging.unlink(missing_ok=True)
    print(f"Saved {path} (label={label}, group={group})", flush=True)


def replay(args) -> int:
    parser = ScanParser()
    count = 0
    with args.replay.open(encoding="utf-8", errors="replace") as log:
        for line in log:
            data = parser.feed(line)
            if data is not None:
                save_scan(args.output, data, args.label, args.group, "serial_log")
                count += 1
                if args.count is not None and count == args.count:
                    break
    return count


def receive_scan(port, timeout: float):
    deadline = time.monotonic() + timeout
    parser = ScanParser()
    pending = bytearray()
    while time.monotonic() < deadline:
        pending.extend(port.read(min(port.in_waiting or 1, 4096)))
        while b"\n" in pending:
            line, _, rest = pending.partition(b"\n")
            pending = rest
            text = line.decode("ascii", errors="replace").strip()
            data = parser.feed(text)
            if data is not None:
                return data
            if text == ABORT:
                raise RuntimeError("The board aborted this scan.")
            if text == COMPLETE:
                raise RuntimeError(f"Incomplete or malformed scan ({parser.points}/256 points).")
        if len(pending) > 4096:
            raise RuntimeError("Serial line is too long. Check the port and baud rate.")
    raise TimeoutError(f"No complete scan within {timeout:g} seconds ({parser.points}/256 points).")


def capture(args) -> int:
    try:
        import serial
    except ImportError as exc:
        raise RuntimeError("Install pyserial for live capture.") from exc

    count = args.count or 1
    with serial.Serial(args.port, 115200, timeout=0.25, write_timeout=1) as port:
        # Opening the port can reset the Uno. Wait for bootloader and setup().
        time.sleep(2.5)
        port.reset_input_buffer()
        for index in range(count):
            print(f"Scanning {index + 1}/{count} on {args.port} …", flush=True)
            try:
                port.write(b"s\n")
                data = receive_scan(port, args.timeout)
            except (KeyboardInterrupt, RuntimeError, TimeoutError):
                try:
                    port.write(b"x\n")
                except serial.SerialException:
                    pass
                raise
            save_scan(args.output, data, args.label, args.group, "usb_uart")
    return count


def main() -> int:
    cli = argparse.ArgumentParser(description=__doc__)
    source = cli.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="Arduino port, e.g. COM4 or /dev/cu.usbmodem111301")
    source.add_argument("--replay", type=Path, help="Read a text log from the scanner")
    cli.add_argument("--output", type=Path, default=Path("scan_dataset"))
    cli.add_argument("--label", required=True, help="Class label, e.g. empty or car")
    cli.add_argument("--group", required=True, help="ID shared by scans of the same setup/session")
    cli.add_argument("--count", type=int, help="Number of scans (live default 1, replay default all)")
    cli.add_argument("--timeout", type=float, default=330, help="Live timeout per scan, in seconds")
    args = cli.parse_args()
    args.label, args.group = args.label.strip(), args.group.strip()
    if not args.label or not args.group:
        cli.error("--label and --group must be nonempty")
    if args.count is not None and args.count < 1:
        cli.error("--count must be at least 1")
    if not np.isfinite(args.timeout) or args.timeout <= 0:
        cli.error("--timeout must be a positive finite number")
    try:
        saved = replay(args) if args.replay is not None else capture(args)
    except KeyboardInterrupt:
        print("\nCapture stopped. Completed files are retained.", file=sys.stderr)
        return 130
    except (OSError, RuntimeError) as exc:
        print(f"Capture failed: {exc} Completed files are retained.", file=sys.stderr)
        return 1
    print(f"Complete scans saved: {saved}")
    if not saved or (args.count is not None and saved != args.count):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
