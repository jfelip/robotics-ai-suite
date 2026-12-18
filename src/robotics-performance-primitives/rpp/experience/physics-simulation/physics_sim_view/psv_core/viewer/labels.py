# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Text labels of the viewer, rasterised to RGBA images for textured quads."""

from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

_FONT = cv2.FONT_HERSHEY_SIMPLEX
_SCALE = 0.7
_THICKNESS = 1
_MARGIN = 8
_LINE_GAP = 6
_BACKGROUND = (28, 30, 34, 255)
_TEXT = (240, 240, 240, 255)


def camera_label_lines(name: str, frame_id: str, rate: Optional[float], resolution: str,
                       encoding: str, topic: str) -> List[str]:
    """Lines of a camera label, top to bottom.

    The name and publish rate, the resolution and encoding of the published image, the topic
    the image is published to, and the frame the camera is attached to. A line without its
    value (an empty encoding or topic) is left out.
    """
    # Whole hertz: the tag only changes, and uploads a new texture, when the rate does.
    rate_text = f'{rate:.0f} Hz' if rate is not None else '-- Hz'
    format_line = f'{resolution}  {encoding}' if encoding else resolution
    lines = [f'{name}  {rate_text}', format_line, topic, f'frame {frame_id}']
    return [line for line in lines if line]


def label_size(lines: Sequence[str]) -> Tuple[int, int]:
    """Image size (width, height) in pixels that fits the lines."""
    sizes = [cv2.getTextSize(line, _FONT, _SCALE, _THICKNESS)[0] for line in lines]
    line_height = max(height for _, height in sizes)
    width = max(w for w, _ in sizes) + 2 * _MARGIN
    height = len(lines) * line_height + (len(lines) - 1) * _LINE_GAP + 2 * _MARGIN + _THICKNESS * 2
    return int(width), int(height)


def render_label(lines: Sequence[str], size: Tuple[int, int],
                 accent: Sequence[float]) -> np.ndarray:
    """RGBA image of the lines on a dark tag; the first line in the accent colour.

    Args:
        lines: Text lines, top to bottom.
        size: Image (width, height) in pixels; text that does not fit is clipped.
        accent: RGBA colour in [0, 1] of the first line and the border.

    Returns:
        uint8 image of shape (height, width, 4).
    """
    width, height = size
    image = np.empty((height, width, 4), dtype=np.uint8)
    image[:] = _BACKGROUND
    accent_rgba = tuple(int(round(255 * c)) for c in accent[:3]) + (255,)
    cv2.rectangle(image, (0, 0), (width - 1, height - 1), accent_rgba, 3)
    line_height = cv2.getTextSize('Ag', _FONT, _SCALE, _THICKNESS)[0][1]
    y = _MARGIN + line_height
    for i, line in enumerate(lines):
        cv2.putText(image, line, (_MARGIN, y), _FONT, _SCALE, accent_rgba if i == 0 else _TEXT,
                    _THICKNESS, cv2.LINE_AA)
        y += line_height + _LINE_GAP
    return image
