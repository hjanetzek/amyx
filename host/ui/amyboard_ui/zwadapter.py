"""ParamModel -> a zynwidgets page. With zynwidgets.standalone (the official adapters,
docs/standalone.md) its WidgetController is used. Until that module exists, a stand-in built on
zynwidgets.testing's duck-typed fakes (Zctrl, Processor, Backend) drives zynwidgets.qt's DeclModel
the same way: user changes -> model.set(), model notify() -> the zctrls on the next tick,
model.monitors() -> engine.monitors each tick."""

import threading
from pathlib import Path

from .model import HAVE_STANDALONE, ensure_zynwidgets

ensure_zynwidgets()


def find_declaration_file(uri):
    """The declaration module (zynthian_widget_*.py) for a plugin URI: zynwidgets.standalone's
    lookup when available, else declarations/<name>-zyngui.lv2/ of the zynwidgets checkout"""
    if HAVE_STANDALONE:
        from zynwidgets import standalone as zs
        return zs.find_declaration(uri)
    import zynwidgets
    base = uri.rstrip("/").rsplit("/", 1)[-1]
    root = Path(zynwidgets.__file__).resolve().parents[1] / "declarations" / f"{base}-zyngui.lv2"
    files = sorted(root.glob("zynthian_widget_*.py"))
    return str(files[0]) if files else None


def load_declaration(path):
    if HAVE_STANDALONE:
        from zynwidgets import standalone as zs
        return zs.load_declaration(path)
    from zynwidgets import qt as zwqt
    return zwqt.find_declaration(path)


if not HAVE_STANDALONE:
    from zynwidgets import testing as T

    class ParamZctrl(T.Zctrl):
        """testing.Zctrl over a PortInfo; set_value(send=True) -> model.set()"""

        def __init__(self, port, model):
            spec = {"symbol": port.symbol, "name": port.name, "out": port.output, "min": port.min, "max": port.max,
                    "default": port.default, "toggled": port.toggled, "integer": port.integer,
                    "points": list(port.points)}
            super().__init__(spec, port.group or "ctrl")
            self.group_name = port.group_name or port.group or "ctrl"
            self.is_logarithmic = port.logarithmic
            self._model = model
            self.value = model.get(port.symbol)

        def set_value(self, v, send=True):
            super().set_value(v, send)
            if send:
                self._model.set(self.symbol, self.value)

    class ParamProcessor(T.Processor):
        """testing.Processor over a ParamModel (pages by group, or by fours)"""

        def __init__(self, model, page_size=4):
            super().__init__(model.name)
            self.model = model
            self.controllers_dict = {}
            mons = {}
            for p in model.ports():
                if p.output:
                    mons[p.symbol] = p.default
                else:
                    self.controllers_dict[p.symbol] = ParamZctrl(p, model)
            self.engine = T.Engine(model.name, mons)
            self.engine.plugin_url = model.uri
            self.engine.jackname = model.name.lower().replace(" ", "_")
            self.midi_chan = model.midi_chan
            self.ctrl_screens_dict = {}
            groups = {}
            for z in self.controllers_dict.values():
                groups.setdefault(z.group_name, []).append(z)
            for g, zs in groups.items():
                for i in range(0, len(zs), page_size):
                    title = g if len(zs) <= page_size else f"{g} {i // page_size + 1}"
                    self.ctrl_screens_dict[title] = zs[i:i + page_size]
            self._pending = {}
            self._lock = threading.Lock()
            if hasattr(model, "add_listener"):
                model.add_listener(self._on_model)

        def sample_rate(self):
            return self.model.sample_rate()

        def plugin_file(self, name):
            return self.model.plugin_file(name)

        def _on_model(self, kind, data):   # any thread
            if kind == "value":
                with self._lock:
                    self._pending[data[0]] = data[1]

        def notify(self, symbol, value):
            self._on_model("value", (symbol, value))

        def tick(self):
            """GUI thread: apply backend changes, refresh the monitors"""
            with self._lock:
                pend, self._pending = self._pending, {}
            for sym, v in pend.items():
                z = self.controllers_dict.get(sym)
                if z is not None:
                    T.Zctrl.set_value(z, v)   # no send back
            self.engine.monitors.update(self.model.monitors())

    class WidgetController:
        """The stand-in for zynwidgets.standalone.WidgetController: DeclModel + processor + tick"""

        def __init__(self, decl, model):
            from zynwidgets.qt.model import DeclModel
            from zynwidgets.shim import adapter
            self.model = model
            self.processor = ParamProcessor(model)
            self.backend = T.Backend(self.processor)
            self.declModel = DeclModel(decl, adapter.ControlAdapter(self.backend))
            self._shown = False

        def show(self):
            if not self._shown:
                self.declModel.set_processor(self.processor)
                self._shown = True

        def refresh(self):
            self.processor.tick()
            if self._shown:
                self.declModel.refresh()

        def close(self):
            self.model.close()
else:
    from zynwidgets.standalone import WidgetController  # noqa: F401


def controller_for(model):
    """A WidgetController for the model's declaration, or None (no declaration for the plugin).
    A model with listeners (CachedModel: the board) gets one feeding the processor's notify()"""
    path = find_declaration_file(model.uri)
    if not path:
        return None
    decl = load_declaration(path)
    if not decl:
        return None
    ctl = WidgetController(decl, model)
    if HAVE_STANDALONE and hasattr(model, "add_listener"):
        proc = ctl.processor

        def feed(kind, data):
            if kind == "value":
                proc.notify(*data)
            else:
                proc.notify_monitors(data)
        model.add_listener(feed)
    return ctl
