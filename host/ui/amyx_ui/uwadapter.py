"""A ParamModel -> its widget page: uniwidgets.standalone's declaration lookup and WidgetController."""

from typing import Optional

from . import model  # noqa: F401  (puts uniwidgets on sys.path)
from uniwidgets.standalone import find_declaration, load_declaration
from uniwidgets.standalone.qt import WidgetController


def controller_for(m) -> Optional[WidgetController]:
    """A WidgetController for the model's declaration, or None (no declaration for the plugin)"""
    path = find_declaration(m.uri)
    if not path:
        return None
    decl = load_declaration(path)
    return WidgetController(decl, m) if decl else None
