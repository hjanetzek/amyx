import time
import types

import pytest

from amyboard_ui import board as B
from fakeboard import FakeTransport


def wait(cond, t=2.0):
    end = time.time() + t
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


@pytest.fixture
def backend(monkeypatch):
    monkeypatch.setattr(B, "lv2_dirs", lambda: [])   # D P only (hermetic)
    b = B.BoardBackend(FakeTransport(), poll_hz=50, status_period=0.05)
    yield b
    b.close()


def test_load_ports_values(backend):
    assert ("biquad_eq", "masterfx") in backend.plugins() and backend.rate == 48000
    m = backend.add("modal_res_0")
    assert m.uri == B.URI_BASE + "modal_res" and m.slot == 0 and m.midi_chan == 0
    ports = {p.symbol: p for p in m.ports()}
    assert ports["model"].integer and ports["model"].group_name == "Model" and ports["model_active"].output
    assert ports["route"].group == "setup" and m.get("structure") == pytest.approx(0.4)
    assert ("D", "F 0 1 1") in backend.t.log   # notes forwarded on channel 1
    assert ("D", "A 0 modal_res_0 fwd=1") in backend.t.log


def test_set_is_coalesced_and_echo_safe(backend):
    m = backend.add("modal_res_0")
    seen = []
    m.attach(types.SimpleNamespace(notify=lambda sym, v: seen.append(("value", (sym, v)))))   # a page's processor
    for i in range(20):
        m.set("structure", i / 20)
    assert m.get("structure") == pytest.approx(19 / 20)   # at once, no round trip
    assert wait(lambda: backend.t.slots[0]["values"]["structure"] == pytest.approx(0.95))
    sends = [a for c, a in backend.t.log if a.startswith("V 0 structure")]
    assert len(sends) < 20
    time.sleep(0.1)
    # the D V reply (old value) never reached the UI as a value change
    assert not any(k == "value" and d[0] == "structure" and d[1] != pytest.approx(0.95) for k, d in seen)


def test_board_side_changes_notify(backend):
    m = backend.add("modal_res_0")
    seen = []
    m.attach(types.SimpleNamespace(notify=lambda sym, v: seen.append(("value", (sym, v)))))   # a page's processor
    m.set("model", 3)
    assert wait(lambda: m.monitors().get("model_active") == 3)
    assert m.value_text("model_active") == "FM Voice"
    backend.t.slots[0]["queue"].append(("structure", 0.25))   # changed on the board (MIDI map, knob)
    assert wait(lambda: m.get("structure") == 0.25)
    assert ("value", ("structure", 0.25)) in seen


def test_presets_meters_notes_close(backend):
    e = backend.add("biquad_eq")
    assert e.presets() == ["flat", "smile", "telephone"]
    e.load_preset("smile")
    assert wait(lambda: e.get("band1_gain") == 4.0)
    # meters: only with the TTL's mon_out_l port (the fake has no bundle): not reported here
    assert "mon_out_l" not in e.monitors()
    assert wait(lambda: e.status().get("cpu") == "5.00")
    e.note(True, 60, 100)
    e.note(False, 60, 0)
    assert wait(lambda: len(backend.t.sent) == 2)
    assert backend.t.sent[0][0] == 0x90 and backend.t.sent[1][0] == 0x80   # slot 0 -> channel 1
    e.close()
    assert 1 not in backend.t.slots and 1 not in backend.instances


def test_ttl_merge_with_real_bundle(monkeypatch):
    if not B.find_bundle("modal_res_0"):
        pytest.skip("no generated modal_res.lv2 bundle")
    b = B.BoardBackend(FakeTransport(), poll_hz=50)
    try:
        m = b.add("modal_res_0")
        ports = {p.symbol: p for p in m.ports()}
        assert "mon_model_active" in ports and "model_active" not in ports   # LV2 symbol, board name mapped
        assert [lbl for _, lbl in ports["model"].points][:2] == ["Modal", "Sympathet."]
        assert ports["route"].group == ports["model"].group or ports["route"].group_name == "Setup"
        assert ports["latency"].output and m.monitors()["latency"] == 16.0
        assert wait(lambda: m.monitors().get("mon_out_r") == -14.5)   # D G meters=1 -> mon_out_*
        m.set("model", 2)
        assert wait(lambda: m.monitors().get("mon_model_active") == 2)
        m.set("bend_range", 7)
        assert wait(lambda: b.t.bend == 7)
    finally:
        b.close()


def test_load_error(backend):
    with pytest.raises(RuntimeError, match="no plugin"):
        backend.add("nope")
