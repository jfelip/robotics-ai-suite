# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Deterministic synthetic camera payloads, independent of ROS and hardware."""

import numpy as np


CAMERAS = ("back_yn", "back_yp")
CALIBRATION_CAMERAS = (*CAMERAS, "front_yn")
WIDTH, HEIGHT = 640, 360
OUTPUT_WIDTH, OUTPUT_HEIGHT = 320, 180
FOCAL = 800.0
SLOTS = 8
PADDING = 16
GRID = (24, 20, 24)
REFERENCE = "synthetic_base"


def color_bgr(camera: int, revision: int, slot: int) -> np.ndarray:
    """Return distinct channel/row/column values to detect swaps and bad strides."""
    y, x = np.indices((HEIGHT, WIDTH))
    return np.stack((
        (17 + camera * 61 + revision * 3 + slot + x) % 256,
        (31 + camera * 23 + y * 3 + revision) % 256,
        (89 + x * 2 + y + slot * 5 + revision) % 256,
    ), axis=-1).astype(np.uint8)


def depth_mm(camera: int, revision: int, slot: int) -> np.ndarray:
    """Return a shallow patterned plane inside the test grid."""
    y, x = np.indices((HEIGHT, WIDTH))
    return (500 + camera * 20 + revision + slot + (x + y) % 3).astype("<u2")


def packed_payload(camera: int, revision: int, slot: int, depth: bool) -> bytes:
    """Produce rows with sentinel padding, including four-channel BGRA."""
    if depth:
        pixels = depth_mm(camera, revision, slot).view(np.uint8).reshape(HEIGHT, WIDTH * 2)
    else:
        pixels = np.concatenate((
            color_bgr(camera, revision, slot),
            np.full((HEIGHT, WIDTH, 1), 255, dtype=np.uint8),
        ), axis=2).reshape(HEIGHT, WIDTH * 4)
    padding = np.full((HEIGHT, PADDING), 0xE7, dtype=np.uint8)
    return np.concatenate((pixels, padding), axis=1).tobytes()


def resized_bgr(camera: int, revision: int, slot: int) -> np.ndarray:
    """Reference the deployed nearest-sample resize without importing its code."""
    image = color_bgr(camera, revision, slot)
    rows = np.rint(np.linspace(0, HEIGHT - 1, OUTPUT_HEIGHT)).astype(int)
    columns = np.rint(np.linspace(0, WIDTH - 1, OUTPUT_WIDTH)).astype(int)
    return image[rows[:, None], columns]


def usable_esdf_samples(distances, flags) -> np.ndarray:
    """Respect the field contract: unreachable cells are Invalid with +infinity."""
    values = np.asarray(distances)
    bits = np.asarray(flags)
    assert not np.isnan(values).any() and not np.isneginf(values).any()
    nonfinite = ~np.isfinite(values)
    assert ((bits[nonfinite] & 64) != 0).all(), "Non-finite ESDF cell lacks Invalid flag"
    usable = ((bits & 1) != 0) & ((bits & (2 | 64)) == 0)
    assert np.isfinite(values[usable]).all()
    return usable
