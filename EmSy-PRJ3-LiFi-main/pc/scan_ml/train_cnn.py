#!/usr/bin/env python3
"""Train a 16×16 ADC map classifier and export FP32 and static INT8 ONNX."""

from __future__ import annotations

import argparse
import json
import random
import tempfile
from pathlib import Path

import numpy as np
import onnx
import onnxruntime as ort
import torch
from onnxruntime.quantization import (
    CalibrationDataReader,
    CalibrationMethod,
    QuantFormat,
    QuantType,
    quantize_static,
)
from torch import nn
from torch.utils.data import DataLoader, TensorDataset


INPUT_NAME = "scan"
INPUT_SHAPE = (1, 1, 16, 16)
ADC_MAX = 1023
SPLITS = ("train", "validation", "test")


class TinyScanCNN(nn.Module):
    def __init__(self, classes: int):
        super().__init__()
        self.layers = nn.Sequential(
            nn.Conv2d(1, 8, 3, padding=1),
            nn.ReLU(),
            nn.MaxPool2d(2),
            nn.Conv2d(8, 16, 3, padding=1),
            nn.ReLU(),
            nn.MaxPool2d(2),
            nn.Flatten(),
            nn.Linear(16 * 4 * 4, classes),
        )

    def forward(self, scan):
        return self.layers(scan)


def read_text_field(archive, key: str, path: Path) -> str:
    value = archive[key]
    if value.shape != () or value.dtype.kind != "U" or not value.item().strip():
        raise ValueError(f"{path}: {key} must be a nonempty scalar string")
    return value.item()


def load_data(root: Path):
    files = sorted(root.rglob("*.npz"))
    if not files:
        raise ValueError(f"No .npz captures found under {root}")
    maps, labels, groups = [], [], []
    for path in files:
        with np.load(path, allow_pickle=False) as archive:
            if not {"adc", "label", "group"}.issubset(archive.files):
                raise ValueError(f"{path}: expected adc, label, and group fields")
            adc = archive["adc"]
            if (adc.shape != (16, 16) or not np.issubdtype(adc.dtype, np.integer)
                    or np.any(adc < 0) or np.any(adc > ADC_MAX)):
                raise ValueError(f"{path}: expected a 16×16 integer ADC map in 0..{ADC_MAX}")
            maps.append(adc)
            labels.append(read_text_field(archive, "label", path))
            groups.append(read_text_field(archive, "group", path))
    classes = sorted(set(labels))
    if len(classes) < 2:
        raise ValueError("Classification needs at least two labels.")
    class_ids = {name: i for i, name in enumerate(classes)}
    inputs = np.asarray(maps, dtype=np.float32)[:, None] / np.float32(ADC_MAX)
    targets = np.asarray([class_ids[label] for label in labels], dtype=np.int64)
    return inputs, targets, np.asarray(groups), classes


def group_counts(count: int):
    train = min(count - 2, max(1, round(0.7 * count)))
    valid = min(count - train - 1, max(1, round(0.15 * count)))
    return (train, valid, count - train - valid)


def split_groups(targets, groups, classes, seed: int):
    rng = random.Random(seed)
    group_labels = {}
    for group, target in zip(groups.tolist(), targets.tolist()):
        group_labels.setdefault(group, set()).add(target)
    class_groups = [
        sorted(group for group, labels in group_labels.items() if target in labels)
        for target in range(len(classes))
    ]
    for name, matching in zip(classes, class_groups):
        if len(matching) < 3:
            raise ValueError(f"{name!r} appears in {len(matching)} group(s). Capture at least 3.")

    if all(len(labels) == 1 for labels in group_labels.values()):
        chunks = [[], [], []]
        for matching in class_groups:
            rng.shuffle(matching)
            offset = 0
            for chunk, count in zip(chunks, group_counts(len(matching))):
                chunk.extend(matching[offset:offset + count])
                offset += count
    else:
        # One setup can contain multiple classes. Assign each whole setup.
        unique = sorted(group_labels)
        complete = set(range(len(classes)))
        for _ in range(2000):
            remaining = unique.copy()
            rng.shuffle(remaining)
            chunks = [[], [], []]
            for chunk in (chunks[i] for i in rng.sample(range(3), 3)):
                missing = complete.copy()
                while missing and remaining:
                    group = max(remaining, key=lambda item: len(group_labels[item] & missing))
                    if not (group_labels[group] & missing):
                        break
                    chunk.append(group)
                    remaining.remove(group)
                    missing.difference_update(group_labels[group])
                if missing:
                    break
            else:
                desired = group_counts(len(unique))
                for group in remaining:
                    split = max(range(3), key=lambda i: desired[i] - len(chunks[i]))
                    chunks[split].append(group)
                break
        else:
            raise ValueError("Cannot split whole groups with every label present. Capture more groups.")

    indices = [np.flatnonzero(np.isin(groups, chunk)) for chunk in chunks]
    return dict(zip(SPLITS, indices))


def loader(inputs, targets, indices, batch_size, shuffle=False):
    dataset = TensorDataset(torch.from_numpy(inputs[indices]), torch.from_numpy(targets[indices]))
    return DataLoader(dataset, batch_size=batch_size, shuffle=shuffle)


def train_model(inputs, targets, parts, classes, epochs, batch_size):
    model = TinyScanCNN(len(classes))
    optimizer = torch.optim.Adam(model.parameters(), lr=0.001)
    loss_fn = nn.CrossEntropyLoss()
    train = loader(inputs, targets, parts["train"], batch_size, shuffle=True)
    validation = loader(inputs, targets, parts["validation"], batch_size)
    best_loss = float("inf")
    best_state = None

    for epoch in range(1, epochs + 1):
        model.train()
        train_total = 0.0
        for scan, target in train:
            optimizer.zero_grad()
            loss = loss_fn(model(scan), target)
            loss.backward()
            optimizer.step()
            train_total += loss.item() * len(target)

        model.eval()
        validation_total = 0.0
        with torch.inference_mode():
            for scan, target in validation:
                validation_total += loss_fn(model(scan), target).item() * len(target)
        validation_loss = validation_total / len(validation.dataset)
        if validation_loss < best_loss:
            best_loss = validation_loss
            best_state = {name: tensor.clone() for name, tensor in model.state_dict().items()}
        print(
            f"Epoch {epoch}/{epochs} | train loss {train_total / len(train.dataset):.4f}"
            f" | validation loss {validation_loss:.4f}",
            flush=True,
        )

    if best_state is None:
        raise ValueError("Training did not produce a checkpoint with finite validation loss.")
    model.load_state_dict(best_state)
    return model.eval()


class TrainCalibration(CalibrationDataReader):
    def __init__(self, inputs, indices):
        self.inputs = inputs
        self.indices = indices
        self.rewind()

    def get_next(self):
        index = next(self.iterator, None)
        if index is None:
            return None
        return {INPUT_NAME: self.inputs[index:index + 1]}

    def rewind(self):
        self.iterator = iter(self.indices)


def onnx_predictions(path: Path, inputs, indices):
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    session = ort.InferenceSession(str(path), options, providers=["CPUExecutionProvider"])
    return np.asarray([
        session.run(["logits"], {INPUT_NAME: inputs[i:i + 1]})[0][0].argmax()
        for i in indices
    ])


def export_models(model, inputs, targets, groups, parts, classes, out: Path, seed):
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out, prefix=".export-") as temp:
        stage = Path(temp)
        fp32 = stage / "model_fp32.onnx"
        int8 = stage / "model_int8.onnx"
        torch.save(model.state_dict(), stage / "model_fp32.pt")
        torch.onnx.export(
            model, torch.zeros(INPUT_SHAPE), str(fp32), dynamo=False,
            input_names=[INPUT_NAME], output_names=["logits"], opset_version=13,
        )
        quantize_static(
            str(fp32), str(int8), TrainCalibration(inputs, parts["train"]),
            quant_format=QuantFormat.QDQ, activation_type=QuantType.QInt8,
            weight_type=QuantType.QInt8, per_channel=True,
            calibrate_method=CalibrationMethod.MinMax,
            op_types_to_quantize=["Conv", "Relu", "MaxPool", "Flatten", "Gemm"],
            extra_options={"WeightSymmetric": True, "ActivationSymmetric": False},
        )

        onnx.checker.check_model(str(fp32))
        quantized = onnx.load(int8)
        onnx.checker.check_model(quantized)
        if not any(node.op_type == "QuantizeLinear" for node in quantized.graph.node):
            raise ValueError("INT8 export did not produce a QDQ graph.")

        test = parts["test"]
        reference = targets[test]
        metrics = {}
        for name, path in (("fp32", fp32), ("int8_qdq", int8)):
            predictions = onnx_predictions(path, inputs, test)
            confusion = np.zeros((len(classes), len(classes)), dtype=np.int64)
            np.add.at(confusion, (reference, predictions), 1)
            metrics[name] = {
                "accuracy": float((predictions == reference).mean()),
                "confusion_true_by_predicted": confusion.tolist(),
                "onnx_bytes": path.stat().st_size,
            }

        metadata = {
            "class_by_index": classes,
            "input": {
                "name": INPUT_NAME, "shape": INPUT_SHAPE, "dtype": "float32",
                "layout": "NCHW; spatial [Y, X]", "normalization": "ADC / 1023.0",
            },
            "output": {"name": "logits", "dtype": "float32", "decision": "argmax"},
            "quantization": {
                "format": "QDQ", "activation_type": "int8",
                "weight_type": "int8", "weights_per_channel": True,
                "calibration": "MinMax using train groups only",
                "calibration_samples": len(parts["train"]),
            },
            "seed": seed,
            "split": {
                name: {
                    "groups": sorted(set(groups[indices].tolist())),
                    "counts_by_class": np.bincount(targets[indices], minlength=len(classes)).tolist(),
                }
                for name, indices in parts.items()
            },
            "heldout_test_metrics": metrics,
        }
        (stage / "metadata.json").write_text(
            json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        for name in ("model_fp32.pt", "model_fp32.onnx", "model_int8.onnx", "metadata.json"):
            (stage / name).replace(out / name)
    return metrics


def main() -> int:
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--data", type=Path, required=True, help="Folder of captured NPZ files")
    cli.add_argument("--out", type=Path, default=Path("model_out"))
    cli.add_argument("--epochs", type=int, default=40)
    cli.add_argument("--batch-size", type=int, default=16)
    cli.add_argument("--seed", type=int, default=42)
    args = cli.parse_args()
    if args.epochs < 1 or args.batch_size < 1:
        cli.error("--epochs and --batch-size must be positive")
    if not 0 <= args.seed < 2**32:
        cli.error("--seed must be between 0 and 2^32-1")
    torch.manual_seed(args.seed)
    torch.set_num_threads(1)

    try:
        inputs, targets, groups, classes = load_data(args.data)
        parts = split_groups(targets, groups, classes, args.seed)
        print("Samples: " + ", ".join(f"{name}={len(i)}" for name, i in parts.items()))
        model = train_model(inputs, targets, parts, classes, args.epochs, args.batch_size)
        metrics = export_models(model, inputs, targets, groups, parts, classes, args.out, args.seed)
    except (ValueError, OSError) as exc:
        cli.exit(1, f"Training failed: {exc}\n")

    for name, values in metrics.items():
        print(f"{name} test accuracy: {values['accuracy']:.2%}")
    print(f"Saved checkpoints, ONNX models and metadata in {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
