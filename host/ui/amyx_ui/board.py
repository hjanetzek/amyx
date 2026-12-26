"""The board backend: amyx DSP slots on the AMYboard over SysEx (docs/usb_interface.md §5b).

BoardBackend owns one transport and one worker thread; every round trip runs there, so the
ParamModel calls (get/set/monitors/note) never block the GUI:
  - set(): the latest value per (slot, symbol) is kept and sent once (D V), coalesced;
  - notes: FIFO, raw MIDI on the Synth cable, forwarded to the slot (D F <slot> 1 <chan>);
  - polling: one D G <slot> meters=1 per visible instance at poll_hz (default 15): input values
    that changed on the board (presets, MIDI-mapped params, clamping) go to BaseParamModel.changed(),
    output params (model_active) and the meters into its mons. The meters (@in_l/@in_r/@out_l/
    @out_r, dBFS, held peaks; the firmware meters only while polled) map to the LV2 wrapper's
    mon_in_l/r, mon_out_l/r, clamped to their port range;
  - status: D S (+ D H) about once a second.
Port info: the generated LV2 bundle's TTL (ranges, enum labels, groups exactly as LV2), merged with
D P (log flag, group names, units, and the board-only params the TTL lacks: route, CV-only params,
shown in their D P group); enum labels the TTL doesn't have (logue units: no bundle) from D E."""

import os
import queue
import re
import threading
import time
from pathlib import Path

from . import protocol as P
from typing import Any, Optional

from .model import Backend, BaseParamModel, PortInfo, ports_from_ttl
from .transport import AmyxTransport

URI_BASE = "https://github.com/hjanetzek/amyx/dsp/"
_USBIF = Path(__file__).resolve().parents[2]


def base_name(plugin):
    """modal_res_0 -> modal_res (an instance plugin's unit name = its LV2 bundle)"""
    return re.sub(r"_[0-9]+$", "", plugin)


def lv2_dirs():
    dirs = []
    for e in ("AMYX_LV2_DIR", "LV2_PATH"):
        dirs += [d for d in os.environ.get(e, "").split(os.pathsep) if d]
    dirs += [str(_USBIF / "build" / "lv2"), str(Path.home() / ".lv2"), "/usr/local/lib/lv2", "/usr/lib/lv2"]
    return dirs


def find_bundle(plugin):
    """The generated LV2 bundle directory of a plugin (<base>.lv2 with <base>.ttl), or None"""
    b = base_name(plugin)
    for d in lv2_dirs():
        p = Path(d) / f"{b}.lv2"
        if (p / f"{b}.ttl").exists():
            return str(p)
    return None


def _group_symbol(name):
    return re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_") or None


# LV2-wrapper ports the board has no param for (host/lv2/amyx_lv2.c): the
# wrapper's own monitors and controls. Board instances keep them (same widgets) and feed them from
# board state: meters from the per-slot peaks (proposed firmware field), latency from D L lat=,
# bend_range from the board's global pitch bend range (D O bend=).
WRAPPER_MONITORS = ("mon_in_l", "mon_in_r", "mon_out_l", "mon_out_r", "latency")
WRAPPER_CONTROLS = ("bend_range",)


def board_symbol(symbol, board_params):
    """The board param behind an LV2 port symbol: the wrapper names output params mon_<param>"""
    if symbol in board_params:
        return symbol
    if symbol.startswith("mon_") and symbol[4:] in board_params:
        return symbol[4:]
    return None


def merge_ports(spec, ttl_ports=None):
    """PortInfo list: the TTL's ports (when given; symbols, ranges, labels and groups as LV2)
    completed from D P (log flag, group names), plus the D P params the TTL lacks (route, CV-only
    params), in their D P group (the TTL's group symbol when it has a group of that name)"""
    by_name = {p.name: p for p in spec.params}
    out, seen = [], set()
    group_sym = {}
    for t in ttl_ports or []:
        d = by_name.get(board_symbol(t.symbol, by_name) or "")
        if d is not None:
            t.logarithmic = t.logarithmic or bool(d.flags & P.PARAM_LOG)
            if not t.group_name and d.group:
                t.group_name = d.group
            if not t.group and d.group:
                t.group = _group_symbol(d.group)
            if d.group and t.group:
                group_sym.setdefault(d.group, t.group)
            if d.label and (not t.name or t.name == t.symbol):   # (the TTL has lv2:name from the same labels)
                t.name = d.label
            if d.points and not t.points and not t.integer:
                t.points = sorted((float(v), str(lbl)) for v, lbl in d.points)
            seen.add(d.name)
        out.append(t)
    for d in spec.params:
        if d.name in seen:
            continue
        stepped = bool(d.flags & P.PARAM_STEPPED)
        g = group_sym.get(d.group) or (_group_symbol(d.group) if d.group else None)
        # the API v8 label (D I) when the plugin has one; scale points only on continuous params
        name = d.label or d.name.replace("_", " ").capitalize()
        pts = [] if stepped else list(d.points)
        out.append(PortInfo(d.name, name, d.output, d.min, d.max, d.default,
                            False, stepped, bool(d.flags & P.PARAM_LOG), False, pts, g, d.group or None))
    return out


class _Job:
    __slots__ = ("fn", "done", "result", "error")

    def __init__(self, fn):
        self.fn, self.done = fn, threading.Event()
        self.result: Any = None
        self.error: Optional[BaseException] = None


class BoardBackend(Backend):
    name = "board"

    def __init__(self, transport=None, board="", poll_hz=15.0, status_period=1.0):
        self.t: Any = transport or AmyxTransport(board)   # AmyxTransport, or a fake with request/send/close
        self.poll_hz = poll_hz
        self.status_period = status_period
        self.instances = {}          # slot -> BoardModel
        self._sets = {}              # (slot, symbol) -> value, latest only
        self._notes = queue.SimpleQueue()
        self._jobs = queue.SimpleQueue()
        self._wake = threading.Event()
        self._lock = threading.Lock()
        self._stop = False
        self.errors = []             # (time, text) of failed background requests, last 50
        self._enum_cache = {}        # (plugin, param) -> [(value, label)] from D E
        info = P.parse_kv(self.t.request("I"))
        self.info = info
        self.caps = set(info.get("caps", "").split(","))
        if "dsp" not in self.caps:
            raise RuntimeError(f"board firmware without the DSP slot host (caps={info.get('caps')})")
        self.list_globals, self._plugins = P.parse_list(self.t.request("D", "L"))
        _, hg = P.parse_history(self.t.request("D", "H"))
        self.rate = float(info.get("rate") or hg.get("rate") or 48000)   # I rate= (native), else D H
        self.block = int(self.list_globals.get("block", hg.get("block", 32)) or 32)
        self.status = {"total": None, "worker": None}
        self._thread = threading.Thread(target=self._run, name="amyx-board", daemon=True)
        self._thread.start()

    # ---- Backend

    def plugins(self):
        return [(p.name, p.category) for p in self._plugins]

    def add(self, plugin, core=None, split=None, slot=None, chan=None, mpe=None, **params) -> "BoardModel":
        """Load plugin into a free slot (D A ... fwd=1): a BoardModel. Blocks until loaded. mpe (API v9
        plugins, events "x"): the forwarded MIDI through MPE zones, all channels (D F ... mpe=1);
        else the slot listens on its own channel (chan, default slot + 1)"""
        return self.call(lambda: self._add(plugin, core, split, slot, chan, params, mpe), timeout=30)

    def close(self):
        for m in list(self.instances.values()):
            try:
                m.close()
            except Exception:
                pass
        self._stop = True
        self._wake.set()
        self._thread.join(timeout=2)
        self.t.close()

    # ---- the worker

    def call(self, fn, timeout=10) -> Any:
        """Run fn() on the worker thread and wait for its result (setup calls, not from the GUI tick)"""
        j = _Job(fn)
        self._jobs.put(j)
        self._wake.set()
        if not j.done.wait(timeout):
            raise TimeoutError("board worker busy")
        if j.error:
            raise j.error
        return j.result

    def post(self, fn):
        """Run fn() on the worker thread, don't wait"""
        self._jobs.put(_Job(fn))
        self._wake.set()

    def queue_set(self, slot, symbol, value):
        with self._lock:
            self._sets[(slot, symbol)] = value
        self._wake.set()

    def queue_note(self, data):
        self._notes.put(bytes(data))
        self._wake.set()

    def _err(self, text):
        self.errors.append((time.time(), text))
        del self.errors[:-50]

    def _run(self):
        next_poll = next_status = 0.0
        while not self._stop:
            now = time.monotonic()
            timeout = max(0.0, min(next_poll, next_status) - now)
            self._wake.wait(timeout)
            self._wake.clear()
            if self._stop:
                break
            while True:   # notes first (timing), then jobs, then the coalesced sets
                try:
                    data = self._notes.get_nowait()
                except queue.Empty:
                    break
                try:
                    self.t.send(data)
                except Exception as e:
                    self._err(f"note: {e}")
            while True:
                try:
                    j = self._jobs.get_nowait()
                except queue.Empty:
                    break
                try:
                    j.result = j.fn()
                except Exception as e:
                    j.error = e
                    self._err(str(e))
                j.done.set()
            with self._lock:
                sets, self._sets = self._sets, {}
            for (slot, sym), v in sets.items():
                m = self.instances.get(slot)
                if m is None:
                    continue
                try:
                    m._apply_values(P.parse_values(self.t.request("D", f"V {slot} {sym} {v:.9g}")), sent=sym)
                except Exception as e:
                    self._err(f"D V {slot} {sym}: {e}")
            now = time.monotonic()
            if now >= next_poll:
                next_poll = now + 1.0 / self.poll_hz
                for slot, m in list(self.instances.items()):
                    if not m.polling:
                        continue
                    try:
                        m._apply_values(P.parse_values(self.t.request("D", f"G {slot} meters=1")))
                    except Exception as e:
                        self._err(f"D G {slot}: {e}")
            if now >= next_status:
                next_status = now + self.status_period
                try:
                    self._status()
                except Exception as e:
                    self._err(f"D S: {e}")

    def _status(self):
        slots, glob = P.parse_slots(self.t.request("D", "S"))
        self.status = {"total": glob.get("total"), "worker": glob.get("worker"), "miss": glob.get("miss"),
                       "over": glob.get("over")}
        for slot, m in list(self.instances.items()):
            d = slots.get(slot)
            if d:
                m._status = d

    def _fill_labels(self, plugin, ports):
        """Enum labels the TTL doesn't give (logue units without a bundle): D E per stepped input
        param of at most 64 steps, cached per plugin and param"""
        for p in ports:
            if p.output or not p.integer or p.toggled or p.points or p.max - p.min + 1 > 64:
                continue
            key = (plugin, p.symbol)
            if key not in self._enum_cache:
                try:
                    r = self.t.request("D", f"E {plugin} {p.symbol}", timeout_ms=5000)
                    self._enum_cache[key] = [] if r.startswith("error") else P.parse_enum(r)[0]
                except Exception as e:
                    self._err(f"D E {plugin} {p.symbol}: {e}")
                    self._enum_cache[key] = []
            p.points = list(self._enum_cache[key])

    def _free_slot(self):
        slots, _ = P.parse_slots(self.t.request("D", "S"))
        for i in sorted(slots):
            if slots[i] is None:
                return i
        raise RuntimeError("no free DSP slot")

    def _add(self, plugin, core, split, slot, chan, params, mpe=None):
        if slot is None:
            slot = self._free_slot()
        args = f"A {slot} {plugin} fwd=1"
        if core is not None:
            args += f" core={int(core)}"
        for k, v in params.items():
            args += f" {k}={v}"
        r = self.t.request("D", args, timeout_ms=20000)
        if r.startswith("error"):
            raise RuntimeError(f"D {args}: {r}")
        chan = slot if chan is None else chan   # MIDI channel 0..15: slot i listens on channel i + 1
        if mpe and str(mpe) not in ("0", "false", "False"):
            self.t.request("D", f"F {slot} 1 mpe=1")   # MPE: every channel (zones)
        else:
            self.t.request("D", f"F {slot} 1 {chan + 1}")
        text = self.t.request("D", f"P {plugin}")
        spec = P.parse_plugin(text)
        nxt, guard = P.next_page(text), 0
        while nxt is not None and guard < 64:   # the params in pages (D P <plugin> <from>)
            text = self.t.request("D", f"P {plugin} {nxt}")
            P.merge_plugin_page(spec, text)
            n2 = P.next_page(text)
            nxt = n2 if n2 is not None and n2 > nxt else None
            guard += 1
        if spec.raw.get("info") == "1":   # API v8 labels, paged
            nxt, guard = 0, 0
            while nxt is not None and guard < 64:
                nxt_new = P.parse_info(self.t.request("D", f"I {plugin} {nxt}"), spec)
                nxt = nxt_new if nxt_new is not None and nxt_new > nxt else None
                guard += 1
        bundle = find_bundle(plugin)
        ttl: Optional[list] = None
        if bundle:
            try:
                ttl = ports_from_ttl(str(Path(bundle) / f"{base_name(plugin)}.ttl"))
            except Exception as e:
                self._err(f"{bundle}: {e}")
        ports = merge_ports(spec, ttl)
        self._fill_labels(plugin, ports)
        m = BoardModel(self, slot, plugin, spec, ports, bundle, chan, r)
        m._apply_values(P.parse_values(self.t.request("D", f"G {slot}")), initial=True)
        if "bend_range" in m._inputs:
            bend = P.parse_kv(self.t.request("D", "O")).get("bend")
            if bend:
                m.values["bend_range"] = float(bend)
        self.instances[slot] = m
        return m


class BoardModel(BaseParamModel):
    """One board slot as a uniwidgets.standalone ParamModel. Non-blocking: get()/monitors() read
    BaseParamModel's values/mons caches, set()/note() queue to the backend's worker. What the board
    reports goes to changed() (inputs: values and the pages' processors) and mons (outputs)."""

    def __init__(self, backend, slot, plugin, spec, ports, bundle_dir, chan, load_reply=""):
        base = base_name(plugin)
        super().__init__(URI_BASE + base, f"{spec.name or plugin} (AMYboard slot {slot})", ports,
                         bundle_dir=bundle_dir, midi_chan=chan, rate=backend.rate)
        self.backend, self.slot, self.plugin, self.spec = backend, slot, plugin, spec
        self.load_reply = load_reply
        self.polling = True          # set False while no page shows it
        self._texts = {}             # symbol -> the plugin's text for the current value (D G)
        names = {d.name for d in spec.params}
        # LV2 symbol <-> board param name (mon_model_active <-> model_active)
        self._to_board = {p.symbol: board_symbol(p.symbol, names) for p in ports}
        self._from_board = {b: s for s, b in self._to_board.items() if b}
        self._outputs = {p.symbol for p in ports if p.output}
        self._inputs = {p.symbol for p in ports if not p.output}
        self._range = {p.symbol: (p.min, p.max) for p in ports if p.output}
        lat = next((e.extra.get("lat") for e in backend._plugins if e.name == plugin), None)
        if "latency" in self._outputs and lat:
            self.mons["latency"] = float(lat)
        self._status = {}
        self._closed = False
        self._pending = {}           # symbol -> (value, time) of sets not yet echoed

    # ParamModel
    def set(self, symbol, value):
        if self._closed or symbol not in self._inputs:
            return
        super().set(symbol, value)
        b = self._to_board.get(symbol)
        if b:
            self._pending[symbol] = (float(value), time.monotonic())
            self.backend.queue_set(self.slot, b, float(value))
        elif symbol == "bend_range":   # the board's pitch bend range is global (all slots)
            self.backend.post(lambda: self.backend.t.request("D", f"O bend={float(value):g}"))

    def note(self, on, note, vel, chan=None):
        if self._closed:
            return
        self.backend.queue_note(P.note_bytes((self.midi_chan if chan is None else chan) + 1, note, vel if on else 0))

    def sample_rate(self):
        """The board's rate (I rate=, else D H rate=: the firmware's DSP_SR)"""
        return self.backend.rate

    def plugin_file(self, name):
        """A file of the plugin's generated LV2 bundle (models.json for zw.ModelWidget)"""
        return super().plugin_file(name)

    def close(self):
        if self._closed:
            return
        self._closed = True
        self.polling = False
        self.backend.instances.pop(self.slot, None)
        try:
            self.backend.call(lambda: self.backend.t.request("D", f"U {self.slot}"), timeout=5)
        except Exception as e:
            self.backend._err(f"D U {self.slot}: {e}")

    # extras for the app shell
    def presets(self):
        return list(self.spec.presets)

    def load_preset(self, which):
        i = self.spec.presets.index(which) if isinstance(which, str) else int(which)

        def job():
            self.backend.t.request("D", f"K {self.slot} {i}")
            time.sleep(0.02)   # applied by the audio task at its next block
            self._apply_values(P.parse_values(self.backend.t.request("D", f"G {self.slot}")))
        self.backend.post(job)

    def reset(self):
        self.backend.post(lambda: self.backend.t.request("D", f"Z {self.slot}"))

    def value_text(self, symbol):
        """The plugin's own text (param_str) for the symbol's current value, from the last D G"""
        return self._texts.get(symbol)

    def status(self):
        d = dict(self._status)
        return {"cpu": d.get("mean"), "cpu_max": d.get("max"), "est": d.get("est"), "core": d.get("core"),
                "split": d.get("split"), "over": d.get("over"), "miss": d.get("miss"), "state": d.get("state")}

    # worker side
    def _apply_values(self, vals, sent: Optional[str] = None, initial=False):
        mons = {}
        now = time.monotonic()
        for bsym, (v, txt) in vals.items():
            if bsym.startswith("@"):   # meters: D G <slot> meters=1 -> @in_l/@in_r/@out_l/@out_r in dBFS
                sym = "mon_" + bsym[1:]
                rng = self._range.get(sym)
                if rng:   # into the meter port's range (TTL: -60..6; the firmware's floor is -90)
                    mons[sym] = min(rng[1], max(rng[0], v))
                continue
            sym = self._from_board.get(bsym, bsym)
            if txt is not None:
                self._texts[sym] = txt
            if sym in self._outputs:
                mons[sym] = v
            elif sym in self._inputs:
                pend = self._pending.get(sym)
                if pend is not None:
                    # a set in flight: the board reports the old value until its audio task applied
                    # the event (D V's own reply included), so keep the user's value until the board
                    # shows it, or for 0.5 s (then the board's value wins: clamped or quantized)
                    if v == pend[0] or now - pend[1] > 0.5:
                        self._pending.pop(sym, None)
                    else:
                        continue
                if initial:
                    self.values[sym] = v
                elif v != self.values.get(sym):
                    self.changed(sym, v)
        self.mons.update(mons)
