# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""A supersampled camera renders larger and publishes at its configured size."""

import numpy as np
import pytest

from psv_core.render_backends.generic_render_engine import CameraIntrinsics
from psv_core.supersample import Supersampler

PUBLISHED = CameraIntrinsics(width=848, height=480, fx=415.7, fy=415.7, cx=424.0, cy=240.0)


def test_off_by_default_passes_the_render_through():
    sampler = Supersampler()
    color, depth = np.zeros((480, 848, 3), np.uint8), np.ones((480, 848), np.float32)
    assert sampler.intrinsics(PUBLISHED) is PUBLISHED
    out_color, out_depth = sampler(color, depth)
    assert out_color is color and out_depth is depth


def test_intrinsics_scale_with_pixel_centres_kept():
    big = Supersampler(2).intrinsics(PUBLISHED)
    assert (big.width, big.height, big.fx, big.fy) == (1696, 960, 831.4, 831.4)
    assert (big.cx, big.cy) == (848.5, 480.5)
    assert (big.near, big.far) == (PUBLISHED.near, PUBLISHED.far)


def test_colour_is_area_averaged_and_depth_is_sampled():
    sampler = Supersampler(2)
    color = np.zeros((4, 4, 3), np.uint8)
    color[0, 0] = 200  # one bright sample of the top-left 2x2 block
    depth = np.arange(16, dtype=np.float32).reshape(4, 4)
    out_color, out_depth = sampler(color, depth)
    assert out_color.shape == (2, 2, 3) and out_color[0, 0, 0] == 50
    assert out_depth.tolist() == [[5.0, 7.0], [13.0, 15.0]]  # no averaged depths
    assert sampler(color, None)[1] is None


def test_buffers_are_reused_across_frames():
    sampler = Supersampler(2)
    first = sampler(np.zeros((8, 8, 3), np.uint8), np.zeros((8, 8), np.float32))
    second = sampler(np.ones((8, 8, 3), np.uint8), np.ones((8, 8), np.float32))
    assert first[0] is second[0] and first[1] is second[1]


@pytest.mark.parametrize('factor', [0, 1.5, -2, True])
def test_a_factor_that_is_not_a_whole_number_of_at_least_one_is_refused(factor):
    with pytest.raises(ValueError):
        Supersampler(factor)
