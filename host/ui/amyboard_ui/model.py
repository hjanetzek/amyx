"""The parameter model of one plugin instance: zynwidgets.standalone's ParamModel
(~/bastel/github/zynwidgets/docs/standalone.md, API 0.3). When that module is importable, its
PortInfo / BaseParamModel / ports_from_ttl are used; until then, local stand-ins with the same
fields and semantics, so a board instance plugs into WidgetController unchanged later.

Also the Backend interface (where instances run: the board here; host LV2 instances come from
zynwidgets.standalone.lv2)."""

import os
import sys
import threading
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from pathlib import Path


def ensure_zynwidgets():
    """Put a zynwidgets checkout on sys.path (ZYNWIDGETS_PATH, else ~/bastel/github/zynwidgets or a
    sibling of the repo) if it isn't importable yet. True if it is importable afterwards."""
    try:
        import zynwidgets  # noqa: F401
        return True
    except ImportError:
        pass
    here = Path(__file__).resolve()
    cands = [os.environ.get("ZYNWIDGETS_PATH"), str(Path.home() / "bastel/github/zynwidgets"),
             str(here.parents[5] / "zynwidgets")]
    for c in cands:
        if c and (Path(c) / "zynwidgets" / "__init__.py").exists():
            sys.path.insert(0, c)
            try:
                import zynwidgets  # noqa: F401
                return True
            except ImportError:
                sys.path.remove(c)
    return False


ensure_zynwidgets()

try:   # the official module, once it exists
    from zynwidgets.standalone import BaseParamModel, PortInfo, ports_from_ttl  # noqa: F401
    HAVE_STANDALONE = True
except ImportError:
    HAVE_STANDALONE = False

    @dataclass
    class PortInfo:
        symbol: str
        name: str
        output: bool = False
        min: float = 0.0
        max: float = 1.0
        default: float = 0.0
        toggled: bool = False
        integer: bool = False
        logarithmic: bool = False
        trigger: bool = False
        points: list = field(default_factory=list)   # [(value, label)] sorted by value
        group: str = None
        group_name: str = None

    def ports_from_ttl(path):
        """PortInfo list from a TTL (zynwidgets.testing's reader)"""
        from zynwidgets.testing import ttl_ports
        out = []
        for p in ttl_ports(path):
            out.append(PortInfo(p["symbol"], p["name"], p["out"], p["min"], p["max"], p["default"],
                                p["toggled"], p["integer"], False, False, list(p["points"]), p["group"], None))
        return out

    class BaseParamModel:
        """The spec's BaseParamModel: a value cache and the optional parts"""

        def __init__(self, uri, name=None, ports=(), bundle_dir=None, midi_chan=0, rate=None):
            self.uri, self.name, self.bundle_dir, self.midi_chan = uri, name, bundle_dir, midi_chan
            self.rate = rate
            self._ports = list(ports)
            self.values = {p.symbol: p.default for p in self._ports if not p.output}
            self.mons = {p.symbol: p.default for p in self._ports if p.output}

        def ports(self):
            return self._ports

        def get(self, symbol):
            return self.values.get(symbol, 0.0)

        def set(self, symbol, value):
            self.values[symbol] = float(value)

        def monitors(self):
            return dict(self.mons)

        def sample_rate(self):
            return self.rate

        def plugin_file(self, name):
            if self.bundle_dir:
                p = os.path.join(self.bundle_dir, name)
                if os.path.isfile(p):
                    return p
            return None

        def note(self, on, note, vel, chan):
            pass

        def close(self):
            pass


class CachedModel:
    """Mixin for device backends (before BaseParamModel in the bases): thread-safe value and monitor
    caches, and listeners for what arrives from the device. The app connects a listener to the
    page's processor (processor.notify / notify_monitors, docs/standalone.md); without a page the
    caches alone serve get()/monitors()."""

    def _init_cache(self, ports):
        self._lock = threading.Lock()
        self._vals = {p.symbol: p.default for p in ports if not p.output}
        self._mons = {p.symbol: p.default for p in ports if p.output}
        self._listeners = []

    def get(self, symbol):
        with self._lock:
            return self._vals.get(symbol, 0.0)

    def _store(self, symbol, value):
        with self._lock:
            self._vals[symbol] = float(value)

    def monitors(self):
        with self._lock:
            return dict(self._mons)

    def add_listener(self, fn):
        """fn(kind, data), any thread: ('value', (symbol, value)) / ('monitors', {symbol: value})"""
        self._listeners.append(fn)

    def remove_listener(self, fn):
        if fn in self._listeners:
            self._listeners.remove(fn)

    def notify(self, symbol, value):
        self._store(symbol, value)
        for fn in list(self._listeners):
            fn("value", (symbol, float(value)))

    def notify_monitors(self, d):
        with self._lock:
            self._mons.update(d)
        for fn in list(self._listeners):
            fn("monitors", dict(d))


class Backend(ABC):
    """Where instances run"""
    name = ""

    @abstractmethod
    def plugins(self):
        """[(name, category)] this backend can instantiate"""

    @abstractmethod
    def add(self, plugin, **options):
        """A new ParamModel instance (may block: loading takes up to seconds; call off the GUI thread)"""

    def close(self):
        pass
