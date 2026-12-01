"""The app shell: AMYboard DSP plugins on the board (SysEx) and as host LV2 instances (jalv,
zynwidgets.standalone.lv2), one widget page each.

    python3 -m amyboard_ui [--board SEL] [--theme tk|classic|enterprise] [--add PLUGIN[@core=1,measure=1]]...
                           [--host PLUGIN]... [--jalv PATH]

Each page is the plugin's zynwidgets declaration in a WidgetPage (zynwidgets.standalone) when one
exists, else a generic list of the ports. zynwidgets: see model.py (ZYNWIDGETS_PATH). Host
monitors need zynthian's jalv fork (ZW_JALV / --jalv; the status line warns on stock jalv)."""

import argparse
import sys
import threading
import traceback

from PySide6.QtCore import Property, QObject, QTimer, QUrl, Signal, Slot

from typing import TYPE_CHECKING, Optional

if TYPE_CHECKING:
    from zynwidgets.standalone import WidgetController

    from .board import BoardBackend

from .model import find_jalv
from . import zwadapter
QML_DIR = __import__("pathlib").Path(__file__).resolve().parent / "qml"


class Page(QObject):
    """One instance as seen by QML"""
    changed = Signal()
    valuesChanged = Signal()

    def __init__(self, model, backend_name, parent=None):
        super().__init__(parent)
        self.model = model
        self.backend_name = backend_name
        self.ctl: Optional["WidgetController"] = None
        try:
            self.ctl = zwadapter.controller_for(model)
        except Exception:
            traceback.print_exc()
        self._rev = 0
        self._last = {}
        self._ports = [dict(symbol=p.symbol, name=p.name, output=p.output, min=p.min, max=p.max,
                            integer=p.integer or p.toggled, labels=[lbl for _, lbl in p.points],
                            ticks=[v for v, _ in p.points], group=p.group_name or p.group or "")
                       for p in model.ports()]

    @Property(str, notify=changed)
    def title(self):
        return f"{self.model.name} [{self.backend_name}]"

    @Property(bool, notify=changed)
    def hasDecl(self):
        return self.ctl is not None

    @Property(QObject, notify=changed)
    def declModel(self):
        return self.ctl.declModel if self.ctl else None

    @Property(QObject, notify=changed)
    def controller(self):
        """The WidgetController (zynwidgets.standalone: for WidgetPage, which ticks it itself)"""
        return self.ctl

    @Property(list, notify=changed)
    def ports(self):
        return self._ports

    @Property(list, notify=changed)
    def presets(self):
        return list(getattr(self.model, "presets", lambda: [])())

    @Property(int, notify=valuesChanged)
    def rev(self):
        return self._rev

    @Property(str, notify=valuesChanged)
    def statusText(self):
        st = getattr(self.model, "status", lambda: {})()
        if not st:
            return ""
        parts = []
        if st.get("cpu") is not None:
            parts.append(f"cpu {st['cpu']}% (max {st.get('cpu_max')}%)")
        if st.get("core") is not None:
            parts.append("inline" if st["core"] == "1" else "worker")
        if st.get("split"):
            parts.append(f"split {st['split']}")
        if st.get("over") not in (None, "0"):
            parts.append(f"overruns {st['over']}")
        return ", ".join(parts)

    @Slot(str, result=float)
    def value(self, sym):
        if sym in self.model.monitors():
            return float(self.model.monitors()[sym])
        return float(self.model.get(sym))

    @Slot(str, result=str)
    def text(self, sym):
        t = getattr(self.model, "value_text", lambda s: None)(sym)
        return t if t is not None else ""

    @Slot(str, float)
    def setValue(self, sym, v):
        z = self.ctl.processor.controllers_dict.get(sym) if self.ctl else None
        if z is not None:
            z.set_value(v)   # the declaration's zctrl, which sends to the model
        else:
            self.model.set(sym, v)
        self._rev += 1
        self.valuesChanged.emit()

    @Slot(int)
    def loadPreset(self, i):
        self.model.load_preset(i)

    def tick(self, visible):
        if hasattr(self.model, "polling"):
            self.model.polling = visible
        snap = (tuple(self.model.monitors().items()), tuple((p["symbol"], self.model.get(p["symbol"]))
                                                             for p in self._ports if not p["output"]))
        if snap != self._last:
            self._last = snap
            self._rev += 1
            self.valuesChanged.emit()


class App(QObject):
    pagesChanged = Signal()
    statusChanged = Signal()
    pluginsChanged = Signal()
    _added = Signal(object, str)
    _failed = Signal(str, str)

    def __init__(self, board_sel="", connect_board=True, parent=None, theme="enterprise", jalv=None):
        super().__init__(parent)
        self._theme = theme
        # host instances: zynthian's jalv fork (#CTR>/#MON> output); stock jalv sets values but
        # its monitor output is wrong (meters, model_active)
        self.jalv, self.jalv_fork = find_jalv(jalv)
        self.jalv_note = ("" if self.jalv is None or self.jalv_fork else
                          f"host monitors unreliable: {self.jalv} is stock jalv (set ZW_JALV/--jalv to zynthian's jalv)")
        if self.jalv is None:
            self.jalv_note = "no jalv: host instances unavailable"
        self._pages = []
        self._status = ""
        self._busy = False
        self._queue = []
        self.board: Optional["BoardBackend"] = None
        self.current = 0
        if connect_board:
            try:
                from .board import BoardBackend
                self.board = BoardBackend(board=board_sel)
                self._status = f"board: {self.board.t.description}, {self.board.rate:g} Hz, block {self.board.block}"
            except Exception as e:
                self._status = f"no board: {e}"
        self._added.connect(self._on_added)
        self._failed.connect(self._on_failed)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(50)
        self._n = 0

    @Property(list, notify=pagesChanged)
    def pages(self):
        return self._pages

    @Property(str, notify=statusChanged)
    def status(self):
        return self._status

    @Property(list, notify=pluginsChanged)
    def boardPlugins(self):
        return [n for n, _ in self.board.plugins()] if self.board else []

    @Property(str, constant=True)
    def jalvNote(self):
        """The host-instance warning for the status line ("" with zynthian's jalv)"""
        return self.jalv_note

    @Property(bool, constant=True)
    def hostAvailable(self):
        return self.jalv is not None

    @Property(str, constant=True)
    def widgetPageUrl(self):
        from zynwidgets.standalone import qt as zsqt
        return QUrl.fromLocalFile(str(zsqt.WIDGET_PAGE)).toString()

    @Property(str, constant=True)
    def themeName(self):
        return self._theme


    @Slot(int)
    def setCurrent(self, i):
        self.current = i

    @Slot(str, str)
    def addBoard(self, plugin, options=""):
        """Load plugin on the board (off the GUI thread: a load takes up to seconds)"""
        if not self.board:
            return
        if self._busy:   # one load at a time
            self._queue.append((plugin, options))
            return
        opts = {}
        for kv in filter(None, options.replace(",", " ").split()):
            k, _, v = kv.partition("=")
            opts[k] = v
        self._busy = True
        self._set_status(f"loading {plugin} ...")

        def run():
            try:
                core = opts.pop("core", None)
                assert self.board is not None
                m = self.board.add(plugin, core=core, **opts)
                self._added.emit(m, "board")
            except Exception as e:
                self._failed.emit(f"{plugin}: {e}", "board")
        threading.Thread(target=run, daemon=True).start()

    @Slot(str)
    def addHost(self, plugin):
        """The same plugin as a host LV2 instance (zynwidgets.standalone.lv2: jalv on JACK), from our
        generated bundle when found, else by URI on the LV2 path. Off the GUI thread (jalv start)"""
        if self.jalv is None:
            self._set_status(self.jalv_note)
            return
        from zynwidgets.standalone import lv2
        from .board import URI_BASE, base_name, find_bundle
        target = find_bundle(plugin) or URI_BASE + base_name(plugin)
        self._set_status(f"starting jalv for {target} ...")

        def run():
            try:
                self._added.emit(lv2.Lv2Model.open(target, jalv=self.jalv), "host")
            except Exception as e:
                self._failed.emit(f"host {plugin}: {e}", "host")
        threading.Thread(target=run, daemon=True).start()

    @Slot(int)
    def remove(self, i):
        if 0 <= i < len(self._pages):
            p = self._pages.pop(i)
            self.pagesChanged.emit()
            threading.Thread(target=p.model.close, daemon=True).start()

    def _next(self):
        self._busy = False
        if self._queue:
            self.addBoard(*self._queue.pop(0))

    def _on_added(self, model, kind):
        if kind == "host":
            self._pages.append(Page(model, kind, self))
            self.pagesChanged.emit()
            self._set_status(f"started {model.name} ({self.jalv})")
            return
        self._pages.append(Page(model, kind, self))
        self.pagesChanged.emit()
        self._set_status(f"loaded {model.name}: {getattr(model, 'load_reply', '')[:120]}")
        self._next()

    def _on_failed(self, text, kind):
        self._set_status(text)
        if kind == "board":
            self._next()

    def _set_status(self, s):
        self._status = s
        self.statusChanged.emit()

    def _tick(self):
        for i, p in enumerate(self._pages):
            try:
                p.tick(i == self.current)
            except Exception:
                traceback.print_exc()
        self._n += 1
        if self.board and self._n % 20 == 0:
            st = self.board.status
            if st.get("total"):
                s = self._status.split(" | ")[0]
                self._set_status(f"{s} | board total {st['total']}%, worker {st['worker']}%")

    def close(self):
        for p in self._pages:
            try:
                p.model.close()
            except Exception:
                pass
        self._pages = []
        if self.board:
            self.board.close()


def main(argv=None):
    ap = argparse.ArgumentParser(prog="amyboard_ui")
    ap.add_argument("--board", default="")
    ap.add_argument("--theme", default="enterprise")
    ap.add_argument("--add", action="append", default=[], help="PLUGIN[@opt=v,...] to load on the board")
    ap.add_argument("--host", action="append", default=[], help="PLUGIN to start as a host LV2 instance (jalv)")
    ap.add_argument("--jalv", default=None, help="the jalv binary for host instances (default: ZW_JALV, a zynthian "
                    "jalv build, the jalv on PATH)")
    ap.add_argument("--quit-after", type=float, default=0, help="seconds (smoke tests)")
    ap.add_argument("--shot", default="", help="save a screenshot of each tab before quitting (PATH prefix)")
    ap.add_argument("--no-board", action="store_true", help="don't connect to a board")
    a = ap.parse_args(argv)
    from PySide6.QtGui import QGuiApplication
    from PySide6.QtQml import QQmlApplicationEngine
    app = QGuiApplication(sys.argv[:1])
    engine = QQmlApplicationEngine()
    from zynwidgets.standalone.qt import register_qml
    register_qml(engine)
    shell = App(a.board, connect_board=not a.no_board, theme=a.theme, jalv=a.jalv)
    for spec in a.add:
        plugin, _, opts = spec.partition("@")
        shell.addBoard(plugin, opts)
    for plugin in a.host:
        shell.addHost(plugin)
    engine.setInitialProperties({"app": shell})
    engine.load(QUrl.fromLocalFile(str(QML_DIR / "Main.qml")))
    if not engine.rootObjects():
        shell.close()
        return 1
    if a.quit_after:
        if a.shot:
            def shots():
                from typing import cast
                from PySide6.QtQuick import QQuickWindow
                win = cast(QQuickWindow, engine.rootObjects()[0])
                tabs = win.findChild(QObject, "tabs")
                n = len(shell._pages)
                for i in range(max(1, n)):
                    if tabs is not None and n:
                        tabs.setProperty("currentIndex", i)
                    for _ in range(10):
                        app.processEvents()
                        shell._tick()
                        __import__("time").sleep(0.05)
                    win.grabWindow().save(f"{a.shot}{i}.png")
            QTimer.singleShot(int(max(0.5, a.quit_after - 1.5) * 1000), shots)
        QTimer.singleShot(int(a.quit_after * 1000), app.quit)
    rc = app.exec()
    # teardown order: the QML scene before the pages and controllers it references (else Qt
    # touches deleted Python-owned QObjects at interpreter exit)
    for w in engine.rootObjects():
        w.deleteLater()
    del engine
    import gc
    gc.collect()
    shell.close()
    del shell
    gc.collect()
    return rc
