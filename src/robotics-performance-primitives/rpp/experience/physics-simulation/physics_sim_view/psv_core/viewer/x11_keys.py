# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Physical state of the Control keys, read from the X11 keyboard map.

SAPIEN's window reports only the right Control key as ``ctrl``, and its key names do not
cover the modifiers. X11 reports the state of every key of the server, so both Control keys
can be read. The reader is optional: without libX11 or a display it reports no key pressed.
"""

import ctypes
import ctypes.util
from typing import Optional

_CONTROL_KEYSYMS = (b'Control_L', b'Control_R')
_KEYMAP_BYTES = 32


class ControlKeys:
    """Reads whether a Control key is held on the X display.

    Args:
        display_name: X display, for example ':1'. Empty uses the DISPLAY variable.
    """

    def __init__(self, display_name: str = '') -> None:
        self._xlib: Optional[ctypes.CDLL] = None
        self._display = None
        self._keycodes = []
        name = ctypes.util.find_library('X11') or 'libX11.so.6'
        try:
            self._xlib = ctypes.CDLL(name)
        except OSError:
            return
        self._xlib.XOpenDisplay.restype = ctypes.c_void_p
        self._xlib.XOpenDisplay.argtypes = [ctypes.c_char_p]
        self._xlib.XQueryKeymap.argtypes = [ctypes.c_void_p, ctypes.c_char * _KEYMAP_BYTES]
        self._xlib.XStringToKeysym.restype = ctypes.c_ulong
        self._xlib.XStringToKeysym.argtypes = [ctypes.c_char_p]
        self._xlib.XKeysymToKeycode.restype = ctypes.c_ubyte
        self._xlib.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        display = (display_name or '').encode() or None
        self._display = self._xlib.XOpenDisplay(display)
        if not self._display:
            self._xlib = None
            return
        for keysym in _CONTROL_KEYSYMS:
            code = self._xlib.XKeysymToKeycode(
                self._display, self._xlib.XStringToKeysym(keysym))
            if code:
                self._keycodes.append(code)

    @property
    def available(self) -> bool:
        """Whether the display was opened and reports the Control keys."""
        return bool(self._keycodes)

    def control_down(self) -> bool:
        """Whether a Control key is held on the display; False when unavailable."""
        if not self.available:
            return False
        keys = (ctypes.c_char * _KEYMAP_BYTES)()
        self._xlib.XQueryKeymap(self._display, keys)
        return any((keys[code // 8][0] >> (code % 8)) & 1 for code in self._keycodes)
