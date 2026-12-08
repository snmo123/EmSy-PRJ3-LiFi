"""송신 측과 똑같이 만든 기준 그림 (64x64 1bpp, 512 B, 행 우선, MSB = 왼쪽).

뷰어가 받은 그림과 비교해 빠진 프레임·틀린 비트를 보여 주는 데 쓴다.
 - nucleo_builtin : Uno가 없을 때 Nucleo가 보내는 내장 시험 그림 (nucleo/src/main.c builtin_chunk)
 - selftest       : Zybo `selftest` 명령이 PL 루프백으로 보내는 그림 (zybo/sw/src/main.c selftest)
 - Uno 그림       : uno/lifi_uno/images.h (tools/make_images.py 로 생성)
C 코드의 식을 그대로 옮겼으므로, 한쪽을 바꾸면 여기도 같이 바꾼다.
"""
import os
import re

W = H = 64
HERE = os.path.dirname(os.path.abspath(__file__))


def _pack(fn):
    out = bytearray()
    for y in range(H):
        for xb in range(0, W, 8):
            v = 0
            for k in range(8):
                if fn(xb + k, y):
                    v |= 0x80 >> k
            out.append(v)
    return bytes(out)


def nucleo_builtin():
    """테두리 + 두 대각선 + 'N' (C: (y - 20) * 15 / 23 는 음수가 아니라 // 와 같다)."""
    def on(x, y):
        return (x == 0 or y == 0 or x == 63 or y == 63) or x == y or x + y == 63 or (
            20 <= y < 44 and (x == 24 or x == 39 or (24 <= x < 40 and x - 24 == (y - 20) * 15 // 23)))
    return _pack(on)


def selftest():
    """동심원(링 번호 홀수) + 대각선."""
    def on(x, y):
        dx, dy = x - 32, y - 32
        return ((dx * dx + dy * dy) // 48) & 1 or x == y
    return _pack(on)


def uno_images(path=None):
    """images.h 에서 (이름, 512 B) 목록을 읽는다. 없으면 빈 목록."""
    path = path or os.path.join(HERE, "..", "uno", "lifi_uno", "images.h")
    try:
        text = open(path, encoding="utf-8").read()
    except OSError:
        return []
    out = []
    for m in re.finditer(r"/\*\s*([^*]+?)\s*\*/\s*\{([^}]*)\}", text):
        vals = [int(v, 16) for v in re.findall(r"0x([0-9A-Fa-f]{2})", m.group(2))]
        if len(vals) == W * H // 8:
            out.append((m.group(1), bytes(vals)))
    return out


def references():
    """뷰어 선택 목록: [(표시 이름, 512 B)]."""
    refs = [("Nucleo 내장 (Uno 없음)", nucleo_builtin()), ("selftest (PL 루프백)", selftest())]
    refs += [(f"Uno {i}: {name}", data) for i, (name, data) in enumerate(uno_images())]
    return refs


def bit_errors(a, b):
    return sum(bin(x ^ y).count("1") for x, y in zip(a, b))
