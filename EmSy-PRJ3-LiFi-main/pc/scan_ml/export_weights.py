#!/usr/bin/env python3
"""train_cnn.py 결과(model_out/)를 Zybo PS 용 C 헤더로 바꾼다.

    python pc/scan_ml/export_weights.py model_out
    python pc/scan_ml/export_weights.py ~/Desktop/weight          (model_int8.onnx 만 있어도 된다)
      -> zybo/sw/src/scan_cnn_weights.h  (다음 build_sw.tcl 빌드에 들어감, PL 재빌드 불필요)

입력 (폴더 안에서 이 순서로 찾음): model_fp32.pt, model_fp32.onnx, model_int8.onnx (QDQ int8 → float 로 되돌림)
      + metadata.json (클래스 순서, 입력 종류)
metadata 의 input.display_mode 가 "ROI Highlight · synthetic background" 이면 qqq.py render_roi() 전처리 표
(윤곽 마스크, core/halo 가중치)도 헤더에 넣어 Zybo 가 같은 입력을 만들게 한다.
--check 를 주면 무작위 지도 몇 개로 C 추론(호스트 컴파일)과 numpy 계산이 같은지,
ONNX 가 있으면 onnxruntime 결과와 분류가 같은지 확인한다.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
SRC = ROOT / "zybo" / "sw" / "src"
OUT = SRC / "scan_cnn_weights.h"
MAX_CLASSES = 8


ROI_MODE = "ROI Highlight · synthetic background"
# qqq.py 의 ROI_OUTLINE / 깃털 폭과 같은 값 (셀 좌표 x, y)
ROI_OUTLINE = (
    (3.0, 5.7), (3.7, 5.0), (5.2, 4.0), (6.9, 3.2), (8.4, 3.0),
    (9.9, 3.6), (11.0, 4.3), (12.3, 5.7), (13.2, 7.2), (13.7, 8.6),
    (13.8, 9.7), (13.2, 10.4), (12.1, 11.2), (10.6, 11.8),
    (9.5, 12.0), (8.6, 11.3), (7.4, 10.6), (5.9, 9.6), (4.3, 8.3), (3.4, 7.3),
)
ROI_INNER_FEATHER = 1.0
ROI_OUTER_FEATHER = 2.25


def smoothstep(f):
    t = np.clip(f, 0, 1)
    return t * t * (3 - 2 * t)


def roi_tables():
    """qqq.py roi_geometry() 와 같은 마스크·거리 → (mask, core, halo) 16x16."""
    cells = np.array([(x, y) for y in range(16) for x in range(16)], float)
    v = np.asarray(ROI_OUTLINE)
    e = np.roll(v, -1, axis=0) - v
    off = cells[:, None, :] - v
    frac = np.clip(np.einsum("ijk,jk->ij", off, e) / np.sum(e ** 2, axis=1), 0, 1)
    dist = np.min(np.linalg.norm(off - frac[..., None] * e, axis=2), axis=1)
    # 짝홀 규칙 점-다각형 판정 (matplotlib Path.contains_points 와 같은 결과)
    inside = np.zeros(len(cells), bool)
    x, y = cells[:, 0], cells[:, 1]
    for (x1, y1), (x2, y2) in zip(v, np.roll(v, -1, axis=0)):
        cross = (y1 > y) != (y2 > y)
        xi = x1 + (y - y1) * (x2 - x1) / np.where(y2 != y1, y2 - y1, 1)
        inside ^= cross & (x < xi)
    try:
        from matplotlib.path import Path as PlotPath
        assert (PlotPath(v).contains_points(cells) == inside).all(), "ROI 마스크가 matplotlib 과 다름"
    except ImportError:
        pass
    dist = dist.reshape(16, 16)
    return inside.reshape(16, 16), smoothstep(dist / ROI_INNER_FEATHER), smoothstep(1 - dist / ROI_OUTER_FEATHER)


def render_roi(adc: np.ndarray, background: np.ndarray, roi) -> np.ndarray:
    """qqq.py render_roi() (모든 칸 측정됨)."""
    mask, core, halo = roi
    raw = adc.astype(np.float64)
    out = background + (600 - background) * halo
    vals = raw[mask]
    low, high = np.percentile(vals, (5, 95))
    if not high > low:
        low, high = vals.min(), vals.max()
    t = np.clip((vals - low) / (high - low), 0, 1) if high > low else 0.5
    out[mask] = 600 + 423 * t * core[mask]
    return out


def c_background():
    """scan_cnn.c roi_render() 의 xorshift32 배경 (윤곽 밖 칸 순서대로 0..300)."""
    r = 0x2545F491
    vals = []
    for _ in range(256):
        r ^= (r << 13) & 0xFFFFFFFF
        r ^= r >> 17
        r ^= (r << 5) & 0xFFFFFFFF
        vals.append(r % 301)
    return vals


def onnx_weights(path: Path) -> dict:
    """ONNX (fp32 또는 QDQ int8) 초기값 → {"0.weight": float32, ...}. int8 은 (q - zp) * scale."""
    import onnx
    from onnx import numpy_helper

    m = onnx.load(str(path))
    init = {t.name: numpy_helper.to_array(t) for t in m.graph.initializer}
    out = {}
    for layer in ("0", "3", "7"):
        for kind in ("weight", "bias"):
            name = f"layers.{layer}.{kind}"
            if name in init:
                out[f"{layer}.{kind}"] = init[name].astype(np.float32)
                continue
            q = f"{name}_quantized"
            scale = init[f"{name}_scale"] if f"{name}_scale" in init else init[f"{q}_scale"]
            zp = init.get(f"{name}_zero_point", init.get(f"{q}_zero_point"))
            a = init[q].astype(np.float64)
            shp = (-1,) + (1,) * (a.ndim - 1)
            a = (a - np.asarray(zp, np.float64).reshape(shp if np.ndim(zp) else ())) * np.asarray(scale, np.float64).reshape(shp if np.ndim(scale) else ())
            out[f"{layer}.{kind}"] = a.astype(np.float32)
    return out


def find_model(model_dir: Path) -> Path:
    for f in ("model_fp32.pt", "model_fp32.onnx", "model_int8.onnx"):
        if (model_dir / f).exists():
            return model_dir / f
    raise SystemExit(f"{model_dir} 에 model_fp32.pt / model_fp32.onnx / model_int8.onnx 가 없다")


def load(model_dir: Path, model_file: Path | None = None):
    src = model_file or find_model(model_dir)
    meta = json.loads((model_dir / "metadata.json").read_text(encoding="utf-8"))
    names = meta["class_by_index"]
    if src.suffix == ".pt":
        import torch

        state = torch.load(src, map_location="cpu", weights_only=True)
        # nn.Sequential 순서: 0 conv1, 3 conv2, 7 linear
        w = {k.split(".", 1)[1] if k.startswith("layers.") else k: v.numpy().astype(np.float32) for k, v in state.items()}
    else:
        w = onnx_weights(src)
    p = {
        "conv1_w": w["0.weight"], "conv1_b": w["0.bias"],
        "conv2_w": w["3.weight"], "conv2_b": w["3.bias"],
        "fc_w": w["7.weight"], "fc_b": w["7.bias"],
    }
    assert p["conv1_w"].shape == (8, 1, 3, 3) and p["conv2_w"].shape == (16, 8, 3, 3)
    assert p["fc_w"].shape == (len(names), 256), p["fc_w"].shape
    if len(names) > MAX_CLASSES:
        raise SystemExit(f"클래스 {len(names)}개: C 쪽 최대 {MAX_CLASSES}개")
    meta["_source"] = src
    return p, names, meta


def input_roi(meta) -> bool:
    inp = meta.get("input", {})
    mode = inp.get("display_mode")
    if inp.get("source") == "display" and mode != ROI_MODE:
        raise SystemExit(f"입력 표시 방식 '{mode}' 는 Zybo 에서 재현하지 않는다 (Raw ADC 또는 {ROI_MODE} 만)")
    return mode == ROI_MODE


def c_float(x) -> str:
    t = f"{float(x):.9g}"
    if not any(ch in t for ch in ".en"):
        t += ".0"  # "0f" 는 C 에서 잘못된 상수
    return t + "f"


def c_array(a: np.ndarray) -> str:
    if a.ndim == 1:
        if a.dtype == bool:
            return "{" + ", ".join("1" if x else "0" for x in a) + "}"
        return "{" + ", ".join(c_float(x) for x in a) + "}"
    return "{" + ",\n ".join(c_array(x) for x in a) + "}"


def c_name(s: str) -> str:
    s = s.encode("ascii", "replace").decode().replace("\\", "/").replace('"', "'")
    return s[:15]


def write_header(p, names, meta, path: Path, src: str):
    acc = meta.get("heldout_test_metrics", {}).get("fp32", {}).get("accuracy")
    lines = [
        "/* scan_cnn_weights.h - generated by pc/scan_ml/export_weights.py, do not edit",
        f" * source: {src}",
        f" * classes: {', '.join(names)}" + (f"   held-out test accuracy (fp32): {acc:.1%}" if acc is not None else ""),
        " */",
        "#ifndef SCAN_CNN_WEIGHTS_H",
        "#define SCAN_CNN_WEIGHTS_H",
        "#define SCAN_CNN_TRAINED 1",
        f"#define SCAN_CNN_CLASSES {len(names)}",
        "static const char *const scan_cnn_names[SCAN_CNN_CLASSES] = {"
        + ", ".join(f'"{c_name(n)}"' for n in names) + "};",
        f"static const float scan_conv1_w[8][1][3][3] = {c_array(p['conv1_w'])};",
        f"static const float scan_conv1_b[8] = {c_array(p['conv1_b'])};",
        f"static const float scan_conv2_w[16][8][3][3] = {c_array(p['conv2_w'])};",
        f"static const float scan_conv2_b[16] = {c_array(p['conv2_b'])};",
        f"static const float scan_fc_w[SCAN_CNN_CLASSES][256] = {c_array(p['fc_w'])};",
        f"static const float scan_fc_b[SCAN_CNN_CLASSES] = {c_array(p['fc_b'])};",
    ]
    if input_roi(meta):
        mask, core, halo = roi_tables()
        lines += [
            f"/* input: {ROI_MODE.encode('ascii', 'replace').decode()} (qqq.py render_roi), then / 1023 */",
            "#define SCAN_CNN_INPUT_ROI 1",
            f"static const unsigned char scan_roi_mask[16][16] = {c_array(mask)};",
            f"static const float scan_roi_core[16][16] = {c_array(core.astype(np.float32))};",
            f"static const float scan_roi_halo[16][16] = {c_array(halo.astype(np.float32))};",
        ]
    else:
        lines += ["/* input: raw ADC / 1023 */", "#define SCAN_CNN_INPUT_ROI 0"]
    lines += ["#endif", ""]
    path.write_text("\n".join(lines), encoding="ascii")


def model_input(adc: np.ndarray, roi=None) -> np.ndarray:
    """C 코드와 같은 입력 [16,16] float32 (0..1)."""
    if roi is None:
        return adc.astype(np.float32) / 1023.0
    bg = np.zeros((16, 16))
    it = iter(c_background())
    for yy in range(16):
        for xx in range(16):
            if not roi[0][yy, xx]:
                bg[yy, xx] = next(it)
    return (render_roi(adc, bg, roi) / 1023.0).astype(np.float32)


def numpy_forward(p, adc: np.ndarray, roi=None) -> np.ndarray:
    """C 코드와 같은 계산 (PyTorch 없이 확인용)."""
    x = model_input(adc, roi)[None]

    def conv(x, w, b):
        c, h, ww = x.shape
        xp = np.pad(x, ((0, 0), (1, 1), (1, 1)))
        out = np.zeros((w.shape[0], h, ww), np.float32)
        for ky in range(3):
            for kx in range(3):
                out += np.einsum("oi,ihw->ohw", w[:, :, ky, kx], xp[:, ky:ky + h, kx:kx + ww])
        return np.maximum(out + b[:, None, None], 0)

    def pool(x):
        c, h, w = x.shape
        return x.reshape(c, h // 2, 2, w // 2, 2).max(axis=(2, 4))

    x = pool(conv(x, p["conv1_w"], p["conv1_b"]))
    x = pool(conv(x, p["conv2_w"], p["conv2_b"]))
    return p["fc_w"] @ x.reshape(-1) + p["fc_b"]


def check_c(p, names, header: Path, roi=None, onnx_path: Path | None = None, n=5) -> float:
    """scan_cnn.c 를 호스트에서 컴파일해 numpy 결과와 비교. 반환: 최대 로짓 차이."""
    rng = np.random.default_rng(0)
    maps = rng.integers(0, 1024, size=(n, 16, 16))
    sess = None
    if onnx_path is not None:
        try:
            import onnxruntime as ort

            sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
        except ImportError:
            print("  (onnxruntime 없음: ONNX 비교 생략)")
    with tempfile.TemporaryDirectory() as tmp:
        t = Path(tmp)
        (t / "scan_cnn_weights.h").write_text(header.read_text(encoding="ascii"), encoding="ascii")
        for f in ("scan_cnn.c", "scan_cnn.h"):  # 같은 폴더에 두어야 새 가중치 헤더를 include 한다
            (t / f).write_bytes((SRC / f).read_bytes())
        main = ["#include <stdio.h>", '#include "scan_cnn.h"', "int main(void){ static uint16_t m[16][16]; scan_result_t r;"]
        for k in range(n):
            vals = ",".join(str(v) for v in maps[k].reshape(-1))
            main.append(f"{{ static const uint16_t v[256]={{{vals}}}; for(int i=0;i<256;i++) m[i/16][i%16]=v[i];")
            main.append(' scan_cnn_run(m,&r); for(int j=0;j<r.n_classes;j++) printf("%.6f ", r.logits[j]); printf("%d %u\\n", r.cls, r.conf_pct); }')
        main.append("return 0; }")
        (t / "t.c").write_text("\n".join(main), encoding="ascii")
        exe = t / "t"
        cc = os.environ.get("CC", "cc")
        subprocess.run([cc, "-std=c99", "-O1", f"-I{t}", str(t / "scan_cnn.c"), str(t / "t.c"), "-o", str(exe)],
                       check=True)
        out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.split("\n")
    worst = 0.0
    for k in range(n):
        f = out[k].split()
        c_logits = np.array([float(v) for v in f[:len(names)]])
        ref = numpy_forward(p, maps[k], roi)
        worst = max(worst, float(np.abs(c_logits - ref).max()))
        extra = ""
        if sess is not None:
            o = sess.run(None, {sess.get_inputs()[0].name: model_input(maps[k], roi)[None, None]})[0][0]
            extra = f"  onnx cls={int(o.argmax())} (logit diff {np.abs(o - ref).max():.2e})"
        print(f"  map {k}: C cls={f[len(names)]} conf={f[len(names) + 1]}%  numpy cls={int(ref.argmax())}  max diff {np.abs(c_logits - ref).max():.2e}{extra}")
    return worst


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("model_dir", type=Path, help="모델 폴더 (model_fp32.pt 또는 *.onnx + metadata.json)")
    ap.add_argument("--model", type=Path, help="모델 파일을 직접 지정 (기본: 폴더에서 자동)")
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--check", action="store_true", help="C 추론을 호스트에서 컴파일해 numpy 결과와 비교")
    a = ap.parse_args()
    p, names, meta = load(a.model_dir, a.model)
    src = meta.pop("_source")
    write_header(p, names, meta, a.out, f"{a.model_dir.name}/{src.name}")
    n_par = sum(v.size for v in p.values())
    roi = roi_tables() if input_roi(meta) else None
    print(f"모델: {src}")
    print(f"저장: {a.out}  (클래스 {len(names)}: {', '.join(names)}, 파라미터 {n_par}개 = {n_par * 4} B, "
          f"입력 {'ROI Highlight 표시값' if roi is not None else 'ADC'} / 1023)")
    if a.check:
        worst = check_c(p, names, a.out, roi, src if src.suffix == ".onnx" else None)
        print(f"C vs numpy 최대 로짓 차이 {worst:.2e} -> {'일치' if worst < 1e-3 else '불일치 확인 필요'}")
        if worst >= 1e-3:
            return 1
    print("다음: Windows XSCT 창에서  source C:/work/PRJ3/zybo/vitis/build_sw.tcl  -> BOOT.BIN 을 SD 에 복사")
    return 0


if __name__ == "__main__":
    sys.exit(main())
