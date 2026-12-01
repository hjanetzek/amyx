"""zynwidgets.standalone (API 0.4) for the board backend, the jalv choice for host instances, and
the Backend interface (where instances run: the board here; host LV2 instances are
zynwidgets.standalone.lv2's Lv2Model).

zynwidgets is found on sys.path, else in ZYNWIDGETS_PATH, else in a checkout next to this
repository (../zynwidgets) or ~/bastel/github/zynwidgets. Editors: ui/pyrightconfig.json lists the
sibling checkout; elsewhere set PYTHONPATH=<zynwidgets checkout>."""

import os
import shutil
import sys
from abc import ABC, abstractmethod
from pathlib import Path
from typing import Optional

_REPO = Path(__file__).resolve().parents[4]   # the tulipcc checkout


def zynwidgets_candidates():
    return [c for c in (os.environ.get("ZYNWIDGETS_PATH"), str(_REPO.parent / "zynwidgets"),
                        str(Path.home() / "bastel/github/zynwidgets")) if c]


def ensure_zynwidgets():
    """Make zynwidgets importable (see the module doc); True if it is"""
    try:
        import zynwidgets  # noqa: F401
        return True
    except ImportError:
        pass
    for c in zynwidgets_candidates():
        if (Path(c) / "zynwidgets" / "__init__.py").exists():
            sys.path.insert(0, c)
            try:
                import zynwidgets  # noqa: F401
                return True
            except ImportError:
                sys.path.remove(c)
    return False


if not ensure_zynwidgets():
    raise ImportError("zynwidgets not found: set ZYNWIDGETS_PATH (or PYTHONPATH) to a zynwidgets checkout "
                      f"(tried {', '.join(zynwidgets_candidates())})")

from zynwidgets.standalone import BaseParamModel, PortInfo, ports_from_ttl  # noqa: E402,F401


def _is_zynthian_jalv(path):
    """zynthian's jalv fork prints #CTR> / #MON> lines (stock jalv's monitor output is unreliable)"""
    try:
        return b"#MON>" in Path(path).read_bytes()
    except OSError:
        return False


def find_jalv(explicit=None):
    """(path, is_zynthian_fork): explicit / ZW_JALV, else a zynthian jalv build next to this
    repository or in ~/bastel/github/jalv (build/), else the jalv on PATH"""
    cands = [explicit, os.environ.get("ZW_JALV")]
    for root in (_REPO.parent / "jalv", Path.home() / "bastel/github/jalv", Path.home() / "src/jalv"):
        cands += [str(root / "build" / "jalv"), str(root / "builddir" / "jalv")]
    cands.append(shutil.which("jalv"))
    first = None
    for c in cands:
        if c and os.path.isfile(c) and os.access(c, os.X_OK):
            if _is_zynthian_jalv(c):
                return c, True
            first = first or c
    return first, False


class Backend(ABC):
    """Where instances run"""
    name = ""

    @abstractmethod
    def plugins(self) -> list:
        """[(name, category)] this backend can instantiate"""

    @abstractmethod
    def add(self, plugin: str, **options) -> BaseParamModel:
        """A new ParamModel instance (may block: loading takes up to seconds; call off the GUI thread)"""

    def close(self) -> None:
        pass


__all__ = ["BaseParamModel", "PortInfo", "ports_from_ttl", "Backend", "ensure_zynwidgets", "find_jalv", "Optional"]
