"""Against a real board (AMYX_UI_BOARD=1; the native firmware, nothing else using slots 0-1):
load, ports from the generated bundle, set/notify, model swap via model_active, preset, note,
unload."""

import os
import time

import pytest

if not os.environ.get("AMYX_UI_BOARD"):
    pytest.skip("set AMYX_UI_BOARD=1 to run against the board", allow_module_level=True)

from amyboard_ui.board import BoardBackend  # noqa: E402


def wait(cond, t=3.0):
    end = time.time() + t
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


def test_board_roundtrip():
    b = BoardBackend()
    try:
        m = b.add("modal_res_0", core=1, measure=1)
        ports = {p.symbol: p for p in m.ports()}
        out = "mon_model_active" if "mon_model_active" in ports else "model_active"
        m.set("model", 3)
        assert wait(lambda: m.monitors().get(out) == 3)
        assert m.value_text(out) == "FM Voice"
        for i in range(50):
            m.set("brightness", i / 50)
        assert wait(lambda: abs(m.get("brightness") - 0.98) < 1e-6)
        m.note(True, 60, 100)
        m.note(False, 60, 0)
        assert wait(lambda: m.status().get("cpu") is not None)
        m.close()
        e = b.add("biquad_eq", core=0, measure=1)
        e.load_preset("smile")
        assert wait(lambda: e.get("band1_gain") == 4.0)
        assert e.value_text("band1_type") == "Low Shelf"
        e.close()
        assert not b.errors, b.errors
    finally:
        b.close()
