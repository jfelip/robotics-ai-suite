# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Supersampled camera images: rendered at a multiple of the resolution, then reduced."""

import dataclasses
from typing import Optional, Tuple

import cv2
import numpy as np

from psv_core.render_backends.generic_render_engine import CameraIntrinsics


class Supersampler:
    """Anti-aliasing of one camera by supersampling.

    A renderer samples each pixel at one point, so fine texture aliases into
    speckle that real optics average out, and detectors trained on real images
    miss small textured objects. The camera is rendered at ``factor`` times its
    resolution; the colour image is area-averaged down to the published size.
    Depth keeps one sample per pixel (the one nearest the pixel centre), so
    object edges get no mixed depths.

    Args:
        factor: Render resolution over the published resolution; 1 disables it.
    """

    def __init__(self, factor: int = 1) -> None:
        if isinstance(factor, bool) or int(factor) != factor or factor < 1:
            raise ValueError(f'supersample must be a whole number of at least 1, not {factor}')
        self.factor = int(factor)
        self._color: Optional[np.ndarray] = None
        self._depth: Optional[np.ndarray] = None

    def intrinsics(self, published: CameraIntrinsics) -> CameraIntrinsics:
        """Intrinsics to render with: the published ones scaled by the factor."""
        f = self.factor
        if f == 1:
            return published
        # Pixel centres sit at whole coordinates, so a principal point maps to
        # f * c + (f - 1) / 2 in the larger image.
        return dataclasses.replace(
            published, width=published.width * f, height=published.height * f,
            fx=published.fx * f, fy=published.fy * f,
            cx=published.cx * f + (f - 1) / 2.0, cy=published.cy * f + (f - 1) / 2.0)

    def __call__(self, color: Optional[np.ndarray], depth: Optional[np.ndarray]
                 ) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        """Published-size colour and depth, in buffers reused across frames."""
        f = self.factor
        if f == 1:
            return color, depth
        if color is not None:
            shape = (color.shape[0] // f, color.shape[1] // f) + color.shape[2:]
            if self._color is None or self._color.shape != shape:
                self._color = np.empty(shape, dtype=color.dtype)
            cv2.resize(color, (shape[1], shape[0]), dst=self._color,
                       interpolation=cv2.INTER_AREA)
            color = self._color
        if depth is not None:
            sampled = depth[f // 2::f, f // 2::f]
            if self._depth is None or self._depth.shape != sampled.shape:
                self._depth = np.empty(sampled.shape, dtype=depth.dtype)
            np.copyto(self._depth, sampled)
            depth = self._depth
        return color, depth
