"""Parsers for the board's SysEx replies (docs/usb_interface.md, the 'D' DSP slot
commands and 'I'). Pure functions over the reply text, so they are unit-tested without a board."""

from dataclasses import dataclass, field
from typing import Optional

# AMYX_DSP_PARAM_* (dsp/amyx_dsp.h)
PARAM_LOG, PARAM_STEPPED, PARAM_OUTPUT, PARAM_CV = 1, 2, 4, 8


def parse_kv(text, seps=";"):
    """'a=1;b=2' -> {'a': '1', 'b': '2'} (entries without '=' are skipped)"""
    kv = {}
    for part in _split(text, seps):
        k, eq, v = part.partition("=")
        if eq:
            kv[k] = v
    return kv


def _split(text, seps):
    out, cur = [], []
    for c in text:
        if c in seps:
            out.append("".join(cur))
            cur = []
        else:
            cur.append(c)
    out.append("".join(cur))
    return out


def _num(s, default: float = 0.0) -> float:
    try:
        return float(s)
    except (TypeError, ValueError):
        return default


def _opt(s) -> Optional[float]:
    try:
        return float(s)
    except (TypeError, ValueError):
        return None


@dataclass
class PluginEntry:
    """One plugin of `D L`: name:category:version[:bg=..][:bus=..][:lat=..][:fp=..][:prof=..]"""
    name: str
    category: str = ""
    version: str = ""
    extra: dict = field(default_factory=dict)


def parse_list(text):
    """`D L` -> (globals dict, [PluginEntry])"""
    kv = parse_kv(text)
    plugins = []
    for item in filter(None, kv.get("plugins", "").split(",")):
        f = item.split(":")
        e = PluginEntry(f[0], f[1] if len(f) > 1 else "", f[2] if len(f) > 2 else "")
        for x in f[3:]:
            k, eq, v = x.partition("=")
            e.extra[k] = v if eq else True
        plugins.append(e)
    return kv, plugins


@dataclass
class ParamSpec:
    """One `p<i>=` entry of `D P`"""
    index: int
    name: str
    unit: str
    min: float
    max: float
    default: float
    flags: int
    group: str
    output: bool
    value: Optional[float] = None
    label: str = ""              # API v8 param_info (D I): display label, "" = none
    short_label: str = ""
    points: list = field(default_factory=list)   # [(value, label)] on a continuous param


@dataclass
class PluginSpec:
    """`D P <plugin>`"""
    name: str
    category: str = ""
    version: str = ""
    description: str = ""
    api: int = 0
    events: str = ""
    swap_blocks: int = 0
    presets: list = field(default_factory=list)
    params: list = field(default_factory=list)
    slot: int = -1
    display_name: str = ""       # API v10 display_name (D P display=)
    raw: dict = field(default_factory=dict)


def parse_plugin(text):
    kv = parse_kv(text)
    spec = PluginSpec(kv.get("name", ""), kv.get("cat", ""), kv.get("ver", ""), kv.get("desc", ""),
                      int(_num(kv.get("api"), 0)), kv.get("events", ""), int(_num(kv.get("swap_blocks"), 0)),
                      raw=kv)
    spec.display_name = kv.get("display", "")
    n, _, names = kv.get("presets", "0").partition(":")
    names = names.split("|") if names else []
    count = int(_num(n, 0))
    spec.presets = [names[i] if i < len(names) else str(i) for i in range(count)]
    spec.slot = int(_num(kv.get("slot"), -1.0))
    params = []
    for k, v in kv.items():
        if k.startswith("p") and k[1:].isdigit():
            f = v.split(",")
            f += [""] * (9 - len(f))
            flags = int(_num(f[5], 0))
            params.append(ParamSpec(int(k[1:]), f[0], f[1], _num(f[2]), _num(f[3]), _num(f[4]), flags, f[6],
                                    f[7] == "out" or bool(flags & PARAM_OUTPUT),
                                    _opt(f[8])))
    spec.params = sorted(params, key=lambda p: p.index)
    return spec


def next_page(text):
    """the `next=<k>` of a paged reply (D P, D I), or None"""
    nxt = parse_kv(text).get("next")
    return int(nxt) if nxt and nxt.isdigit() else None


def merge_plugin_page(spec, text):
    """the params of a later `D P <plugin> <from>` page into spec"""
    more = parse_plugin(text)
    have = {p.index for p in spec.params}
    spec.params = sorted(spec.params + [p for p in more.params if p.index not in have], key=lambda p: p.index)


def parse_info(text, spec):
    """`D I <plugin> [from]` (API v8 labels) into spec.params; returns the next index to ask for
    (the reply was full) or None"""
    kv = parse_kv(text)
    by_index = {p.index: p for p in spec.params}
    for k, v in kv.items():
        if k.startswith("i") and k[1:].isdigit() and int(k[1:]) in by_index:
            f = v.split(",", 2) + ["", "", ""]
            p = by_index[int(k[1:])]
            p.label, p.short_label = f[0], f[1]
            p.points = []
            for pt in filter(None, f[2].split("|")):
                val, _, lbl = pt.partition(":")
                p.points.append((_num(val), lbl))
    nxt = kv.get("next")
    return int(nxt) if nxt and nxt.isdigit() else None


def parse_values(text):
    """`D G`/`D V` -> {name: (value, text or None)}"""
    out = {}
    for k, v in parse_kv(text).items():
        val, bar, txt = v.partition("|")
        out[k] = (_num(val), txt if bar else None)
    return out


def parse_slots(text):
    """`D S` -> ({slot index: {field: value} or None (empty)}, globals)"""
    kv = parse_kv(text)
    slots, glob = {}, {}
    for k, v in kv.items():
        if k.startswith("s") and k[1:].isdigit():
            i = int(k[1:])
            if v == "-":
                slots[i] = None
                continue
            f = v.split(",")
            d = {"plugin": f[0]}
            for x in f[1:]:
                a, eq, b = x.partition("=")
                if eq:
                    d[a] = b
            slots[i] = d
        else:
            glob[k] = v
    return slots, glob


def parse_history(text):
    """`D H` -> ({slot: {field: value}}, globals: budget, rate, block, wdelay)"""
    kv = parse_kv(text)
    slots, glob = {}, {}
    for k, v in kv.items():
        if k.startswith("h") and k[1:].isdigit():
            f = v.split(",")
            d = {"plugin": f[0]}
            for x in f[1:]:
                a, eq, b = x.partition("=")
                if eq:
                    d[a] = b
            slots[int(k[1:])] = d
        else:
            glob[k] = v
    return slots, glob


def parse_enum(text):
    """`D E <plugin> <param>` -> ([(value, label)], truncated): labels of a stepped param, from=first"""
    kv = parse_kv(text)
    start = _num(kv.get("from"), 0.0)
    n = int(_num(kv.get("n"), 0))
    points = [(start + i, kv.get(f"v{i}", "")) for i in range(n)]
    return points, kv.get("truncated") == "1"


def note_bytes(chan, note, vel):
    """MIDI note on (vel > 0) / off on channel 1..16"""
    c = (max(1, min(16, chan)) - 1) & 0x0F
    note = max(0, min(127, int(note)))
    if vel > 0:
        return bytes([0x90 | c, note, max(1, min(127, int(vel)))])
    return bytes([0x80 | c, note, 0])
