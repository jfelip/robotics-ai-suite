# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Run OpenVINO YOLO26-seg CPU/GPU parity inference on recorded sample frames."""

import argparse
import json
from pathlib import Path
import sys

sys.path.append("/opt/openvino/lib/python3.12/site-packages")

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import openvino as ov  # noqa: E402


LETTERBOX_FILL = 114
IMAGE_EXTENSIONS = (".png", ".jpg", ".jpeg", ".bmp")
MIN_SCORE = 0.001


def _letterbox(image: np.ndarray, size: int):
    """Resize with aspect ratio preserved and center-pad to size x size."""
    height, width = image.shape[:2]
    scale = min(size / float(width), size / float(height))
    resized_w = max(1, int(round(width * scale)))
    resized_h = max(1, int(round(height * scale)))
    resized = cv2.resize(image, (resized_w, resized_h), interpolation=cv2.INTER_LINEAR)
    pad_x = (size - resized_w) / 2.0
    pad_y = (size - resized_h) / 2.0
    left = int(round(pad_x - 0.1))
    right = size - resized_w - left
    top = int(round(pad_y - 0.1))
    bottom = size - resized_h - top
    padded = cv2.copyMakeBorder(
        resized, top, bottom, left, right,
        cv2.BORDER_CONSTANT, value=(LETTERBOX_FILL, LETTERBOX_FILL, LETTERBOX_FILL),
    )
    rgb = cv2.cvtColor(padded, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    tensor = np.transpose(rgb, (2, 0, 1))[np.newaxis, ...]
    return tensor, scale, float(left), float(top)


def _list_images(input_dir: Path):
    """Collect sorted image files from the recorded observation directory."""
    images = [
        path for path in sorted(input_dir.rglob("*"))
        if path.is_file() and path.suffix.lower() in IMAGE_EXTENSIONS
    ]
    if not images:
        raise FileNotFoundError(f"No sample images found under {input_dir}")
    return images


def main() -> int:
    """Run YOLO26 OpenVINO inference on sample frames and write COCO-style detections."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--device", required=True)
    parser.add_argument("--imgsz", type=int, default=1280)
    parser.add_argument("--input-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    core = ov.Core()
    compiled = core.compile_model(str(args.model), args.device)
    infer_request = compiled.create_infer_request()

    predictions = []
    for image_id, path in enumerate(_list_images(args.input_dir), start=1):
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f"Unable to read sample image: {path}")
        orig_h, orig_w = image.shape[:2]
        tensor, scale, pad_x, pad_y = _letterbox(image, args.imgsz)
        infer_request.infer({0: tensor})
        output = np.asarray(infer_request.get_output_tensor(0).data, dtype=np.float32)
        rows = output[0]
        for row in rows:
            score = float(row[4])
            if not np.isfinite(score) or score < MIN_SCORE:
                continue
            x1 = float(np.clip((row[0] - pad_x) / scale, 0.0, orig_w))
            y1 = float(np.clip((row[1] - pad_y) / scale, 0.0, orig_h))
            x2 = float(np.clip((row[2] - pad_x) / scale, 0.0, orig_w))
            y2 = float(np.clip((row[3] - pad_y) / scale, 0.0, orig_h))
            if x2 <= x1 or y2 <= y1:
                continue
            predictions.append({
                "image_id": image_id,
                "category_id": int(round(float(row[5]))) + 1,
                "bbox": [x1, y1, x2 - x1, y2 - y1],
                "score": score,
            })

    args.output.write_text(json.dumps(predictions, indent=2), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
