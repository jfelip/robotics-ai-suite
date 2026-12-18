# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Camera decoding, policy observation and model input for the Pi0.5 runtime.

State/action contract of the training dataset (``--action-mode joint_velocity``)::

    observation.state  = [q(7), gripper_norm]          (8,)
    action             = [qdot(7), gripper_cmd]        (8,)
    images             = observation.images.<key> per config ``cameras``
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

import cv2
import numpy as np

if TYPE_CHECKING:
    from physicalai.capture.frame import Frame

try:  # Torch reproduces the training image resize; it is optional with align_resize false.
    import torch
    import torch.nn.functional as F

    # Keep the OpenMP pools small: torch otherwise sizes them from the machine's CPU
    # count and busy-spins those threads inside the runtime's CPU affinity mask.
    torch.set_num_threads(2)
    torch.set_num_interop_threads(2)

    TORCH_AVAILABLE = True
except Exception:  # pragma: no cover
    TORCH_AVAILABLE = False


@dataclass(frozen=True)
class LeaderObservation:
    """Policy observation: 8-D state plus the latest frame of every camera."""

    state: np.ndarray
    images: dict[str, Frame]


def decode_raw_image(msg, width: int, height: int) -> np.ndarray | None:
    """Convert a sensor_msgs/Image to a contiguous (height, width, 3) RGB array.

    Returns the same RGB layout as ``decode_compressed_image``, so both transports feed the
    policy the same frames.
    """
    channels = {"rgb8": 3, "bgr8": 3}.get(msg.encoding)
    if channels is None:
        return None
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    pixels = rows[:, : msg.width * channels].reshape(msg.height, msg.width, channels)
    rgb = cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB) if msg.encoding == "bgr8" else pixels
    if rgb.shape[0] != height or rgb.shape[1] != width:
        rgb = cv2.resize(rgb, (width, height), interpolation=cv2.INTER_AREA)
    return np.ascontiguousarray(rgb)


def decode_compressed_image(
    data: bytes, width: int, height: int, flip_bgr: bool
) -> np.ndarray | None:
    """Decode a compressed camera image to a contiguous (height, width, 3) array.

    ``flip_bgr`` converts the decoded BGR payload to RGB like the training dataset
    converter; cameras listed in ``no_bgr_flip`` already deliver RGB.
    """
    bgr = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
    if bgr is None:
        return None
    if bgr.shape[0] != height or bgr.shape[1] != width:
        bgr = cv2.resize(bgr, (width, height), interpolation=cv2.INTER_AREA)
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB) if flip_bgr else bgr
    return np.ascontiguousarray(rgb)


def _resize_with_pad_torch(images, height: int, width: int, mode: str = "bilinear"):
    """Aspect-preserving letterbox resize.

    Verbatim copy of the float path of the physicalai Pi0.5 training preprocessor, so
    the runtime produces the exact image the model was trained on rather than the
    export's OpenCV variant.
    """
    channels_last = images.shape[-1] <= 4
    if channels_last:
        if images.dim() == 3:
            images = images.unsqueeze(0)
        images = images.permute(0, 3, 1, 2)
    elif images.dim() == 3:
        images = images.unsqueeze(0)
    _, _, cur_h, cur_w = images.shape
    ratio = max(cur_w / width, cur_h / height)
    rh, rw = int(cur_h / ratio), int(cur_w / ratio)
    resized = F.interpolate(images, size=(rh, rw), mode=mode, align_corners=False)
    resized = resized.clamp(0.0, 1.0)
    ph0, remh = divmod(height - rh, 2)
    pw0, remw = divmod(width - rw, 2)
    resized = F.pad(resized, (pw0, pw0 + remw, ph0, ph0 + remh), mode="constant", value=0.0)
    return resized.permute(0, 2, 3, 1) if channels_last else resized


def _letterbox01(img_uint8_hwc: np.ndarray, size: int) -> np.ndarray:
    """uint8 HWC RGB -> float32 [0,1] (size,size,3), letterboxed like training."""
    normalized = np.ascontiguousarray(img_uint8_hwc, dtype=np.uint8).astype(np.float32) / 255.0
    out = _resize_with_pad_torch(torch.from_numpy(normalized), size, size)[0].numpy()
    return np.ascontiguousarray(out, dtype=np.float32)


def _letterbox01_batch(images_uint8_hwc: list[np.ndarray], size: int) -> list[np.ndarray]:
    """Letterbox same-shaped frames in one (N,H,W,C) call instead of once per camera."""
    stacked = np.stack([np.ascontiguousarray(img, dtype=np.uint8) for img in images_uint8_hwc])
    tensor = torch.from_numpy(stacked.astype(np.float32) / 255.0)
    out = _resize_with_pad_torch(tensor, size, size).numpy()
    return [np.ascontiguousarray(out[i], dtype=np.float32) for i in range(out.shape[0])]


def model_image_inputs(
    images: dict[str, np.ndarray], align_resize: bool, size: int
) -> dict[str, np.ndarray]:
    """Batched ``images.<key>`` model inputs.

    With ``align_resize`` the frames are letterboxed to ``size`` with the training
    resize, so the export's own resize is skipped; otherwise they are passed raw.
    """
    if not align_resize:
        return {f"images.{key}": data[np.newaxis] for key, data in images.items()}
    keys = list(images)
    frames = [images[key] for key in keys]
    if len(frames) > 1 and len({frame.shape for frame in frames}) == 1:
        batched = _letterbox01_batch(frames, size)
        return {
            f"images.{key}": data[np.newaxis] for key, data in zip(keys, batched, strict=True)
        }
    return {
        f"images.{key}": _letterbox01(data, size)[np.newaxis] for key, data in images.items()
    }


def write_observation(out_dir: Path, observation: LeaderObservation, task: str) -> str:
    """Save the RGB frames and state the policy consumes; return the file pattern."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    for key, frame in observation.images.items():
        cv2.imwrite(
            str(out_dir / f"{stamp}_{key}.png"), cv2.cvtColor(frame.data, cv2.COLOR_RGB2BGR)
        )
    state = np.array2string(observation.state, precision=4)
    (out_dir / f"{stamp}_state.txt").write_text(
        f"task: {task}\nstate [q1..q7, grip_norm]:\n{state}\n"
    )
    return str(out_dir / f"{stamp}_*")


def declared_state_dim(model_dir: str | Path, default: int) -> int:
    """State width a policy package declares (its STATE input feature), else ``default``.

    A package whose preprocessors normalise an unpadded state (for example 8 values:
    7 joints and the gripper) pads it itself, so it must receive that width.
    """
    try:
        manifest = json.loads((Path(model_dir) / "manifest.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default
    for feature in manifest.get("model", {}).get("input_features", []):
        args = feature.get("init_args", feature)
        if args.get("ftype") == "STATE" and args.get("shape"):
            return int(args["shape"][0])
    return default
