"""Headless smoke test: the app shell on the offscreen platform with the fake board: a declaration
page (biquad_eq, when zynwidgets is there) and a generic page, values both ways, a screenshot."""

import time

import pytest

pytest.importorskip("PySide6")

from amyboard_ui import board as B  # noqa: E402
from fakeboard import FakeTransport  # noqa: E402


@pytest.fixture(scope="module")
def qapp():
    from PySide6.QtGui import QGuiApplication
    from PySide6.QtQuick import QQuickWindow, QSGRendererInterface
    a = QGuiApplication.instance()
    if a is None:
        QQuickWindow.setGraphicsApi(QSGRendererInterface.GraphicsApi.Software)
        a = QGuiApplication([])
        from zynwidgets import qt as zwqt
        zwqt.register_qml()
    return a


def pump(app, s):
    end = time.time() + s
    while time.time() < end:
        app.processEvents()
        time.sleep(0.01)


def test_shell(qapp, tmp_path, monkeypatch):
    from PySide6.QtCore import QUrl
    from PySide6.QtQml import QQmlApplicationEngine
    from amyboard_ui.app import QML_DIR, App
    shell = App(connect_board=False)
    shell.board = B.BoardBackend(FakeTransport(), poll_hz=50, status_period=0.1)
    engine = QQmlApplicationEngine()
    from amyboard_ui.model import HAVE_STANDALONE
    if HAVE_STANDALONE:
        from zynwidgets import standalone as zs
        zs.register_qml(engine)
    errors = []
    engine.warnings.connect(lambda ws: errors.extend(w.toString() for w in ws))
    engine.setInitialProperties({"app": shell})
    engine.load(QUrl.fromLocalFile(str(QML_DIR / "Main.qml")))
    assert engine.rootObjects(), "Main.qml failed to load"
    shell.addBoard("biquad_eq", "")
    shell.addBoard("modal_res_0", "")
    pump(qapp, 1.0)
    assert len(shell.pages) == 2
    eq, mr = shell.pages
    assert eq.presets == ["flat", "smile", "telephone"]
    # a user change through the page -> the board
    eq.setValue("out_gain", -6.0)
    pump(qapp, 0.3)
    assert shell.board.t.slots[0]["values"]["out_gain"] == -6.0
    # a board-side change -> the page (and the declaration's zctrl)
    shell.board.t.slots[0]["queue"].append(("band1_gain", 3.0))
    pump(qapp, 0.4)
    assert eq.value("band1_gain") == 3.0
    if eq.ctl:
        assert eq.ctl.processor.controllers_dict["band1_gain"].value == 3.0
    assert not [e for e in errors if "Main.qml" in e or "GenericPage" in e or "WidgetPage" in e], errors
    win = engine.rootObjects()[0]
    img = win.grabWindow()
    assert img.width() > 0
    img.save(str(tmp_path / "shell.png"))
    shell.remove(1)
    pump(qapp, 0.3)
    assert len(shell.pages) == 1
    shell.close()
    engine.deleteLater()
