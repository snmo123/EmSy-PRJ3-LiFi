#!/usr/bin/env python3
"""64x64 1bpp 그림을 만들어 uno/lifi_uno/images.h (PROGMEM)로 쓴다.

python3 tools/make_images.py            # images.h 생성 + 터미널 미리보기
python3 tools/make_images.py --pbm out  # out/imgN.pbm 도 저장 (뷰어 비교용)

새 그림을 넣으려면 IMAGES 목록에 (이름, 함수)를 추가한다. 함수는 (x, y) -> bool.
Uno 플래시 32 KB 중 그림 1장 = 512 B 이므로 10장 이상도 들어간다 (n_images <= 15: SEQ 태그와 무관, 상태 바이트 7비트).
"""
import math
import os
import sys

W = H = 64

FONT = {  # 5x7
    "L": ["10000"] * 6 + ["11111"],
    "I": ["11111", "00100", "00100", "00100", "00100", "00100", "11111"],
    "F": ["11111", "10000", "10000", "11110", "10000", "10000", "10000"],
    "E": ["11111", "10000", "10000", "11110", "10000", "10000", "11111"],
    "M": ["10001", "11011", "10101", "10101", "10001", "10001", "10001"],
    "S": ["01111", "10000", "10000", "01110", "00001", "00001", "11110"],
    "Y": ["10001", "10001", "01010", "00100", "00100", "00100", "00100"],
    "R": ["11110", "10001", "10001", "11110", "10100", "10010", "10001"],
    "T": ["11111", "00100", "00100", "00100", "00100", "00100", "00100"],
    "O": ["01110", "10001", "10001", "10001", "10001", "10001", "01110"],
    "K": ["10001", "10010", "10100", "11000", "10100", "10010", "10001"],
    " ": ["00000"] * 7,
}


def text_fn(lines, sx, sy, y0s):
    def f(x, y):
        for text, y0 in zip(lines, y0s):
            wpx = len(text) * 6 * sx - sx
            x0 = (W - wpx) // 2
            cx, cy = x - x0, y - y0
            if 0 <= cy < 7 * sy and 0 <= cx < wpx:
                ci, px = divmod(cx // sx, 6)
                if px < 5 and FONT[text[ci]][cy // sy][px] == "1":
                    return True
        return False
    return f


def border(f):
    return lambda x, y: x in (0, 63) or y in (0, 63) or f(x, y)


def smiley(x, y):
    dx, dy = x - 31.5, y - 31.5
    r = math.hypot(dx, dy)
    if 27 <= r <= 30:
        return True
    if math.hypot(x - 22, y - 23) <= 4 or math.hypot(x - 41, y - 23) <= 4:
        return True
    return 16 <= r <= 19 and dy > 6


def heart(x, y):
    u, v = (x - 31.5) / 26.0, (31.5 - y) / 26.0 + 0.25
    return (u * u + v * v - 1) ** 3 - u * u * v ** 3 <= 0


def checker(x, y):
    return ((x // 8) + (y // 8)) % 2 == 0


IMAGES = [
    ("LIFI", border(text_fn(["LIFI"], 2, 3, [21]))),
    ("SMILE", smiley),
    ("HEART", heart),
    ("EMSY TEST", border(text_fn(["EMSY", "TEST OK"], 1, 2, [14, 36]))),
    ("CHECKER", checker),
]


def pack(fn):
    out = bytearray()
    for y in range(H):
        for xb in range(0, W, 8):
            v = 0
            for k in range(8):
                if fn(xb + k, y):
                    v |= 0x80 >> k
            out.append(v)
    return bytes(out)


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    path = os.path.join(root, "uno", "lifi_uno", "images.h")
    blobs = [pack(fn) for _, fn in IMAGES]
    with open(path, "w", encoding="utf-8") as fp:
        fp.write("/* tools/make_images.py 로 생성. 직접 고치지 말 것. 64x64 1bpp, 행 우선, MSB = 왼쪽 */\n")
        fp.write("#pragma once\n#include <avr/pgmspace.h>\n\n")
        fp.write(f"#define N_IMAGES {len(blobs)}\n\n")
        fp.write(f"const uint8_t IMAGES[N_IMAGES][512] PROGMEM = {{\n")
        for (name, _), b in zip(IMAGES, blobs):
            fp.write(f"  /* {name} */ {{\n")
            for i in range(0, 512, 16):
                fp.write("    " + ", ".join(f"0x{v:02X}" for v in b[i:i + 16]) + ",\n")
            fp.write("  },\n")
        fp.write("};\n")
    print(f"wrote {path} ({len(blobs)} images)")
    if "--pbm" in sys.argv:
        d = sys.argv[sys.argv.index("--pbm") + 1]
        os.makedirs(d, exist_ok=True)
        for i, b in enumerate(blobs):
            with open(os.path.join(d, f"img{i}.pbm"), "wb") as fp:
                fp.write(b"P4\n64 64\n" + b)
    for (name, fn) in IMAGES[:2]:
        print(name)
        for y in range(0, H, 2):
            print("".join("#" if fn(x, y) else "." for x in range(0, W)))


if __name__ == "__main__":
    main()
