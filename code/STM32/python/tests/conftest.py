from __future__ import annotations

import os
import sys
from pathlib import Path

os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.dont_write_bytecode = True

_TESTS_DIR = Path(__file__).resolve().parent
_PYTHON_DIR = _TESTS_DIR.parent
_STM32_DIR = _PYTHON_DIR.parent
_DK_ROBOT_DIR = _STM32_DIR
_DATN_ROOT = _STM32_DIR.parent.parent

if str(_PYTHON_DIR) not in sys.path:
    sys.path.insert(0, str(_PYTHON_DIR))


def pytest_collection_modifyitems(items):
    """Run KiCad CLI fixture tests before heavy matplotlib/ziglang suites to avoid Windows commit exhaustion (std::bad_alloc)."""
    kicad_fx = {"lxb_sch_erc_report", "shield_sch_erc_report", "shield_pcb_drc_report"}
    first = [it for it in items if kicad_fx.intersection(getattr(it, "fixturenames", ()))]
    if first:
        first_ids = {id(it) for it in first}
        rest = [it for it in items if id(it) not in first_ids]
        items[:] = first + rest
