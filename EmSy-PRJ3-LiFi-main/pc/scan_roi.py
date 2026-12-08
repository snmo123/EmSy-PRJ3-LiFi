"""스캔 지도 ROI 강조 표시 (numpy 없이) — Zybo scan_cnn.c scan_display_444() / qqq.py render_roi() 와 같은 계산.

    윤곽(탱크 모양 20점) 안: 600 + 423 * clip((v - p5) / (p95 - p5)) * core   -> 주황~빨강
    윤곽 밖: 바닥 배경(0..300, Zybo 와 같은 xorshift 난수) + (600 - 배경) * halo -> 남색~청록, 경계는 halo 로 부드럽게
    p5/p95 = 윤곽 안 측정 칸의 백분위수 (numpy linear 와 같음). 안 잰 칸(None)은 회색.
"""
from __future__ import annotations

import math

GRID = 16
ROI_OUTLINE = (
    (3.0, 5.7), (3.7, 5.0), (5.2, 4.0), (6.9, 3.2), (8.4, 3.0),
    (9.9, 3.6), (11.0, 4.3), (12.3, 5.7), (13.2, 7.2), (13.7, 8.6),
    (13.8, 9.7), (13.2, 10.4), (12.1, 11.2), (10.6, 11.8),
    (9.5, 12.0), (8.6, 11.3), (7.4, 10.6), (5.9, 9.6), (4.3, 8.3), (3.4, 7.3),
)
INNER_FEATHER = 1.0
OUTER_FEATHER = 2.25
PALETTE = [(0.0, (0x12, 0x1d, 0x46)), (300.0, (0x25, 0x8d, 0x9c)), (450.0, (0xed, 0xa0, 0x4c)),
           (600.0, (0xee, 0x3f, 0x32)), (859.0, (0xcb, 0x15, 0x1c)), (1023.0, (0x85, 0x06, 0x19))]
UNMEASURED = (0x55, 0x55, 0x55)


def _smooth(t):
    t = min(max(t, 0.0), 1.0)
    return t * t * (3 - 2 * t)


def _tables():
    v = ROI_OUTLINE
    mask, core, halo = [], [], []
    for y in range(GRID):
        for x in range(GRID):
            d = 1e9
            inside = False
            for i, (x1, y1) in enumerate(v):
                x2, y2 = v[(i + 1) % len(v)]
                ex, ey = x2 - x1, y2 - y1
                f = min(max(((x - x1) * ex + (y - y1) * ey) / (ex * ex + ey * ey), 0.0), 1.0)
                d = min(d, math.hypot(x - x1 - f * ex, y - y1 - f * ey))
                if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
                    inside = not inside
            mask.append(inside)
            core.append(_smooth(d / INNER_FEATHER))
            halo.append(_smooth(1 - d / OUTER_FEATHER))
    return mask, core, halo


MASK, CORE, HALO = _tables()


def _background():
    """scan_cnn.c roi_render() 와 같은 xorshift32: 윤곽 밖 칸에 순서대로 0..300."""
    r, out = 0x2545F491, []
    for i in range(GRID * GRID):
        if MASK[i]:
            out.append(0)
            continue
        r ^= (r << 13) & 0xFFFFFFFF
        r ^= r >> 17
        r ^= (r << 5) & 0xFFFFFFFF
        out.append(r % 301)
    return out


BACKGROUND = _background()


def _percentile(sorted_vals, q):
    pos = q * (len(sorted_vals) - 1)
    lo = int(pos)
    if lo >= len(sorted_vals) - 1:
        return sorted_vals[-1]
    return sorted_vals[lo] + (sorted_vals[lo + 1] - sorted_vals[lo]) * (pos - lo)


def render(vals):
    """vals: 256개 (행 우선) ADC 또는 None(안 잰 칸) -> 표시값 0..1023 또는 None."""
    inside = sorted(v for i, v in enumerate(vals) if MASK[i] and v is not None)
    low = high = 0.0
    if inside:
        low, high = _percentile(inside, 0.05), _percentile(inside, 0.95)
        if not high > low:
            low, high = inside[0], inside[-1]
    out = []
    for i, v in enumerate(vals):
        if v is None:
            out.append(None)
        elif MASK[i]:
            t = min(max((v - low) / (high - low), 0.0), 1.0) if high > low else 0.5
            out.append(600 + 423 * t * CORE[i])
        else:
            bg = BACKGROUND[i]
            out.append(bg + (600 - bg) * HALO[i])
    return out


def color(v):
    """표시값 0..1023 -> (r, g, b). None -> 회색."""
    if v is None:
        return UNMEASURED
    v = min(max(v, 0.0), 1023.0)
    for (v0, c0), (v1, c1) in zip(PALETTE, PALETTE[1:]):
        if v <= v1:
            f = (v - v0) / (v1 - v0)
            return tuple(int(a + (b - a) * f) for a, b in zip(c0, c1))
    return PALETTE[-1][1]


def smooth_rows(vals, size):
    """16x16 표시값 -> size x size 색 (칸 색을 이중 선형 보간, 경계가 자연스럽게). Tk PhotoImage.put 용 행 문자열."""
    cells = [color(v) for v in render(vals)]
    step = GRID / size
    rows = []
    for py in range(size):
        fy = min(max((py + 0.5) * step - 0.5, 0.0), GRID - 1.0)
        y0 = int(fy)
        y1 = min(y0 + 1, GRID - 1)
        ty = fy - y0
        row = []
        for px in range(size):
            fx = min(max((px + 0.5) * step - 0.5, 0.0), GRID - 1.0)
            x0 = int(fx)
            x1 = min(x0 + 1, GRID - 1)
            tx = fx - x0
            c00, c01 = cells[y0 * GRID + x0], cells[y0 * GRID + x1]
            c10, c11 = cells[y1 * GRID + x0], cells[y1 * GRID + x1]
            rgb = [int((c00[k] * (1 - tx) + c01[k] * tx) * (1 - ty) + (c10[k] * (1 - tx) + c11[k] * tx) * ty)
                   for k in range(3)]
            row.append("#%02x%02x%02x" % tuple(rgb))
        rows.append("{" + " ".join(row) + "}")
    return rows
