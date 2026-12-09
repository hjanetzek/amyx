"""uniwidgets.standalone (API 0.4) for the board backend, the jalv choice for host instances, and
the Backend interface (where instances run: the board here; host LV2 instances are
uniwidgets.standalone.lv2's Lv2Model).

uniwidgets (formerly zynwidgets) is found on sys.path, else in UNIWIDGETS_PATH (the old
ZYNWIDGETS_PATH still works), else in a checkout next to this repository (../uniwidgets or
../zynwidgets) or ~/bastel/github/{uniwidgets,zynwidgets}. Editors: ui/pyrightconfig.json lists the
sibling checkout; elsewhere set PYTHONPATH=<uniwidgets checkout>."""

import os
import shutil
import sys
from abc import ABC, abstractmethod
from pathlib import Path
from typing import Optional

_REPO = Path(__file__).resolve().parents[3]   # the amyx checkout


def uniwidgets_candidates():
    env = [os.environ.get("UNIWIDGETS_PATH"), os.environ.get("ZYNWIDGETS_PATH")]   # (the old name: fallback)
    dirs = [str(base / name) for base in (_REPO.parent, Path.home() / "bastel/github")
            for name in ("uniwidgets", "zynwidgets")]   # (the checkout may keep the old directory name)
    return [c for c in env + dirs if c]


def ensure_uniwidgets():
    """Make uniwidgets importable (see the module doc); True if it is"""
    try:
        import uniwidgets  # noqa: F401
        return True
    except ImportError:
        pass
    for c in uniwidgets_candidates():
        if (Path(c) / "uniwidgets" / "__init__.py").exists():
            sys.path.insert(0, c)
            try:
                import uniwidgets  # noqa: F401
                return True
            except ImportError:
                sys.path.remove(c)
    return False


if not ensure_uniwidgets():
    raise ImportError("uniwidgets not found: set UNIWIDGETS_PATH (or PYTHONPATH) to a uniwidgets checkout "
                      f"(tried {', '.join(uniwidgets_candidates())})")

from uniwidgets.standalone import BaseParamModel, PortInfo, ports_from_ttl  # noqa: E402,F401


def _is_zynthian_jalv(path):
    """zynthian's jalv fork prints #CTR> / #MON> lines (stock jalv's monitor output is unreliable)"""
    try:
        return b"#MON>" in Path(path).read_bytes()
    except OSError:
        return False


def find_jalv(explicit=None):
    """(path, is_zynthian_fork): explicit / UW_JALV (or the old ZW_JALV), else a zynthian jalv build next to this
    repository or in ~/bastel/github/jalv (build/), else the jalv on PATH"""
    cands = [explicit, os.environ.get("UW_JALV"), os.environ.get("ZW_JALV")]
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


__all__ = ["BaseParamModel", "PortInfo", "ports_from_ttl", "Backend", "ensure_uniwidgets", "find_jalv", "Optional"]
