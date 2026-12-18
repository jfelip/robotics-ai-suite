# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Control-key state from the X11 keyboard map."""

import os

from psv_core.viewer.x11_keys import ControlKeys
import pytest


def test_without_a_display_no_control_key_is_reported():
    keys = ControlKeys(display_name=':99999')
    assert not keys.available
    assert keys.control_down() is False


@pytest.mark.skipif(not os.environ.get('DISPLAY'), reason='no X display')
def test_a_display_reports_both_control_keys_and_none_held():
    keys = ControlKeys(os.environ['DISPLAY'])
    if not keys.available:
        pytest.skip('X display has no Control keys')
    assert keys.control_down() is False
