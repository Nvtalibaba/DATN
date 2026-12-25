"""Pytest bootstrap (Batch 5 Q41-19 / Critic C30D & C11 Locks 1..4):
1. Force zero bytecode generation and single-threaded BLAS/OpenMP BEFORE any test
   module (notably test_gui_smoke.py) imports numpy, preventing 20-thread OpenBLAS
   spinlock thrashing in downstream linear algebra tests (e.g. test_p02).
2. Overlap <=4 compute worker processes for `test_lqr_vib_offline.py` (`b5_unified_pipeline`)
   with single-threaded GUI/protocol tests in multi-file runs while isolating cold-importtime
   tests first (0% background CPU load -> zero flaky timings) and releasing all workers cleanly
   at session finish.
"""
from __future__ import annotations

import os
import sys

sys.dont_write_bytecode = True
for _env_k, _env_v in (
    ("PYTHONDONTWRITEBYTECODE", "1"),
    ("OPENBLAS_NUM_THREADS", "1"),
    ("OMP_NUM_THREADS", "1"),
    ("MKL_NUM_THREADS", "1"),
    ("NUMEXPR_NUM_THREADS", "1"),
    ("VECLIB_MAXIMUM_THREADS", "1"),
):
    os.environ.setdefault(_env_k, _env_v)

_B5_PIPE_FIXTURES = frozenset(("b5_unified_pipeline", "b5_heavy_sim_bundle", "v509_4case_matrix"))
_COLD_TIMING_TESTS = frozenset(
    (
        "test_cold_importtime_robot_control_under_650ms",
        "test_cold_importtime_protocol_fast",
        "test_v505_checkboxes_preset_0x77_dry_run_iso9283_and_cold_import_130ms",
        "test_p08_bg_job_nonblocking_pbar_and_generation_cancel",
        "test_b4_py31_c13_c14_m31_09_loc_widgets_views3d_and_views_import",
        "test_pydev_deep_lqr_module_present_and_fast_cold_import",
        "test_b5_vibration_shaper_concurrent_ensure_ext_py41b_02_03_09_and_large_enc",
    )
)


def pytest_collection_modifyitems(session, config, items) -> None:
    serial_flag = os.environ.get("PYTEST_LQR_SERIAL", "").strip().lower()
    if serial_flag in ("1", "true", "yes", "on"):
        return

    pipe_items = []
    non_pipe_items = []
    cold_items = []
    for item in items:
        fnames = getattr(item, "fixturenames", ())
        if any(fn in _B5_PIPE_FIXTURES for fn in fnames):
            pipe_items.append(item)
        elif item.originalname in _COLD_TIMING_TESTS:
            cold_items.append(item)
        else:
            non_pipe_items.append(item)

    if not pipe_items:
        return

    # Run cold-importtime tests first at 0% background load, then launch <=4 LQR background workers
    # at the start of non_pipe_items so GUI/protocol/light-LQR tests overlap with heavy sims!
    items[:] = cold_items + non_pipe_items + pipe_items
    config._b5_lqr_mod = getattr(pipe_items[0], "module", None)
    if non_pipe_items:
        config._b5_bg_trigger_nodeid = non_pipe_items[0].nodeid
        config._b5_bg_started = False


def pytest_runtest_setup(item) -> None:
    trig = getattr(item.config, "_b5_bg_trigger_nodeid", None)
    if trig and item.nodeid == trig and not getattr(item.config, "_b5_bg_started", False):
        item.config._b5_bg_started = True
        mod = getattr(item.config, "_b5_lqr_mod", None) or sys.modules.get("test_lqr_vib_offline")
        if mod is not None and callable(getattr(mod, "start_background_b5_pipeline", None)):
            mod.start_background_b5_pipeline()


def pytest_sessionfinish(session, exitstatus) -> None:
    mod = getattr(session.config, "_b5_lqr_mod", None) or sys.modules.get("test_lqr_vib_offline")
    if mod is not None and callable(getattr(mod, "shutdown_background_b5_pipeline", None)):
        try:
            mod.shutdown_background_b5_pipeline()
        except Exception:
            pass
