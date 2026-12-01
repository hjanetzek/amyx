"""The board's SysEx control channel.

AmyxTransport loads libamyx's C API (include/amyx/amyx_c.h) with ctypes: the same client as
amyx-test/amyx-dsp (board discovery, ALSA sequencer or rawmidi, request ids so several clients
share the board, timeouts), no extra Python dependency and no second protocol implementation.
The library is found via AMYX_LIB, then the usual build directories, then the system.

request() is thread-safe (libamyx matches replies by request id)."""

import ctypes
import os
import threading
from pathlib import Path
from typing import Optional


class TransportError(RuntimeError):
    pass


class TransportTimeout(TransportError):
    pass


_HERE = Path(__file__).resolve()
_USBIF = _HERE.parents[2]   # tools/amyboard-usbif


def find_libamyx():
    cands = []
    if os.environ.get("AMYX_LIB"):
        cands.append(Path(os.environ["AMYX_LIB"]))
    for d in ("build", "build-release", "build-debug"):
        cands.append(_USBIF / d / "libamyx.so")
    cands += [Path("/usr/local/lib/libamyx.so.0"), Path("/usr/lib/libamyx.so.0")]
    for c in cands:
        if c.exists():
            return str(c)
    return "libamyx.so.0"   # the loader's search path


class AmyxTransport:
    def __init__(self, board="", lib=None):
        path = lib or find_libamyx()
        try:
            self._lib = ctypes.CDLL(path)
        except OSError as e:
            raise TransportError(f"libamyx not loadable ({path}): {e}; build tools/amyboard-usbif or set AMYX_LIB")
        L = self._lib
        try:
            L.amyx_ctl_open.restype = ctypes.c_void_p
        except AttributeError:
            raise TransportError(f"{path}: no C API (amyx_ctl_open); rebuild libamyx")
        L.amyx_ctl_open.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t]
        L.amyx_ctl_close.argtypes = [ctypes.c_void_p]
        L.amyx_ctl_request.restype = ctypes.c_long
        L.amyx_ctl_request.argtypes = [ctypes.c_void_p, ctypes.c_char, ctypes.c_char_p, ctypes.c_int,
                                       ctypes.c_char_p, ctypes.c_size_t]
        L.amyx_ctl_send.restype = ctypes.c_int
        L.amyx_ctl_send.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_size_t]
        L.amyx_ctl_description.restype = ctypes.c_char_p
        L.amyx_ctl_description.argtypes = [ctypes.c_void_p]
        err = ctypes.create_string_buffer(512)
        h = L.amyx_ctl_open(board.encode(), err, len(err))
        if not h:
            raise TransportError(err.value.decode(errors="replace") or "no AMYboard")
        self._h: Optional[int] = h
        self._buf = threading.local()
        self.description = L.amyx_ctl_description(h).decode(errors="replace")
        self.library = path

    def request(self, cmd, args="", timeout_ms=2000):
        """One request; the reply text. Raises TransportTimeout, or TransportError for a '?' reply"""
        if not self._h:
            raise TransportError("closed")
        buf = getattr(self._buf, "b", None)
        if buf is None:
            buf = self._buf.b = ctypes.create_string_buffer(65536)
        n = self._lib.amyx_ctl_request(self._h, cmd.encode()[:1], args.encode(), int(timeout_ms), buf, len(buf))
        text = buf.value.decode(errors="replace")
        if n == -1:
            raise TransportTimeout(text)
        if n < 0:
            raise TransportError(text)
        return text

    def send(self, data):
        """Raw MIDI bytes on the Synth cable (notes)"""
        if self._h and self._lib.amyx_ctl_send(self._h, bytes(data), len(data)) != 0:
            raise TransportError("send failed")

    def close(self):
        if self._h:
            self._lib.amyx_ctl_close(self._h)
            self._h = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass
