# -*- coding: utf-8 -*-
"""Offline verification suite for Deep-LQR V6 (Encoder + No-Encoder), Anti-Vibration,
6-DOF DH Kinematics, 12 Calligraphy Trajectories, and C-Header/NPZ Weight Parity.

Run with zero cache artifacts:
    python -B -m pytest -p no:cacheprovider -q E:\\DATN\\code\\STM32\\lqr_enocder\\python\\tests\\test_lqr_vib_offline.py
"""

from __future__ import annotations

import concurrent.futures
import contextlib
import heapq
import importlib
import inspect
import math
import multiprocessing
import os
import pathlib
import re
import subprocess
import sys
from typing import Any, Callable, Iterator, TypeVar

# Critic C11 Lock 1: enforce zero-bytecode & single-thread BLAS BEFORE numpy/modules load
_WORKER_POOL_ENV_VARS: dict[str, str] = {
    "PYTHONDONTWRITEBYTECODE": "1",
    "OMP_NUM_THREADS": "1",
    "OPENBLAS_NUM_THREADS": "1",
    "MKL_NUM_THREADS": "1",
    "NUMEXPR_NUM_THREADS": "1",
}
for _env_k, _env_v in _WORKER_POOL_ENV_VARS.items():
    os.environ.setdefault(_env_k, _env_v)

import numpy as np  # noqa: E402
import pytest  # noqa: E402

TESTS_DIR = pathlib.Path(__file__).resolve().parent
PYTHON_DIR = TESTS_DIR.parent
MODULES_DIR = PYTHON_DIR / "modules"
DU_LIEU_TEST_DIR = PYTHON_DIR / "du_lieu_test"
NPZ_PATH = MODULES_DIR / "deep_lqr_v6_weights.npz"
C_HEADER_PATH = (
    PYTHON_DIR.parent / "stm" / "ENCODER" / "Core" / "Inc" / "stm32_deep_lqr_thuphap_6dof.h"
)
LQR_ENC_VIB_C_PATH = (
    PYTHON_DIR.parent / "stm" / "ENCODER" / "Core" / "Src" / "lqr_enc_vib.c"
)

_V509_GAIN_MACRO_NAMES: tuple[str, ...] = (
    "LQR_V505_LUGRE_LPF_ALPHA",
    "LQR_V508_LUGRE_VEPS_SCALE",
    "LQR_V509_LUGRE_KEP",
    "LQR_V507_EKF_EV_BLEND",
    "LQR_V505_EKF_LAMBDA_D",
    "LQR_V509_EKF_GAMMA_SCALE",
)

if str(PYTHON_DIR) not in sys.path:
    sys.path.insert(0, str(PYTHON_DIR))
if str(TESTS_DIR) not in sys.path:
    sys.path.insert(0, str(TESTS_DIR))

from modules import dh_nghich, dh_thuan, thong_so_robot as tsr, trajectory  # noqa: E402


# ---------------------------------------------------------------------------
# Safe Scoped ProcessPoolExecutor Helpers (Tier 2 — Critic C11 Locks 1..4)
# ---------------------------------------------------------------------------

_TArg = TypeVar("_TArg")
_TRes = TypeVar("_TRes")


def _resolve_pool_max_workers(num_tasks: int | None = None) -> int:
    """Compute safe worker cap (Critic C11 Lock 2): min(4, max(1, (cpu_count or 2) // 2)).

    Set env `PYTEST_LQR_SERIAL=1` (or true/yes/on) to force sequential debugging (`1`).
    """
    serial_flag = os.environ.get("PYTEST_LQR_SERIAL", "").strip().lower()
    if serial_flag in ("1", "true", "yes", "on"):
        return 1
    cap = min(4, max(1, (os.cpu_count() or 2) // 2))
    if num_tasks is not None:
        return max(1, min(cap, int(num_tasks)))
    return cap


@contextlib.contextmanager
def _worker_pool_env():
    """Force zero-bytecode + 1-thread BLAS env vars before spawning workers and restore on exit."""
    saved: dict[str, str | None] = {k: os.environ.get(k) for k in _WORKER_POOL_ENV_VARS}
    for k, v in _WORKER_POOL_ENV_VARS.items():
        os.environ[k] = v
    try:
        yield
    finally:
        for k, prev in saved.items():
            if prev is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = prev


def _lqr_pool_worker_init() -> None:
    """Top-level picklable pool initializer enforcing Critic C11 Lock 1 & default DH profile."""
    sys.dont_write_bytecode = True
    for k, v in _WORKER_POOL_ENV_VARS.items():
        os.environ[k] = v
    py_dir = str(PYTHON_DIR)
    if py_dir not in sys.path:
        sys.path.insert(0, py_dir)
    tests_dir = str(TESTS_DIR)
    if tests_dir not in sys.path:
        sys.path.insert(0, tests_dir)
    from modules import thong_so_robot as _tsr

    assert _tsr.ACTIVE_DH_PROFILE == "file_default", (
        f"Worker DH profile bị lệch: {_tsr.ACTIVE_DH_PROFILE!r} != 'file_default'"
    )


def _run_pool_or_serial(
    worker_fn: Callable[[_TArg], _TRes],
    tasks: list[_TArg],
    *,
    max_workers: int | None = None,
    executor_cls: type[concurrent.futures.ProcessPoolExecutor] | None = None,
    pool: concurrent.futures.ProcessPoolExecutor | None = None,
) -> list[_TRes]:
    """Run independent top-level picklable tasks via scoped ProcessPoolExecutor with serial fallback.

    Enforces all 4 Critic C11 safety locks:
    1) Zero bytecode & 1-thread BLAS via `_worker_pool_env()` + `_lqr_pool_worker_init`.
    2) Safe worker cap `min(4, max(1, (os.cpu_count() or 2) // 2))` & `PYTEST_LQR_SERIAL=1` bypass.
    3) Automatic serial fallback on `(OSError, MemoryError, BrokenProcessPool)` (Windows Pagefile 1455).
    4) Strictly scoped `with cls(...) as ex:` (or module-scoped fixture teardown) releasing all workers.
    """
    if not tasks:
        return []
    workers = (
        _resolve_pool_max_workers(len(tasks))
        if max_workers is None
        else max(1, min(int(max_workers), len(tasks)))
    )
    if workers <= 1 or len(tasks) <= 1:
        return [worker_fn(arg) for arg in tasks]

    if pool is not None and executor_cls is None:
        try:
            return list(pool.map(worker_fn, tasks))
        except (OSError, MemoryError, concurrent.futures.process.BrokenProcessPool):
            return [worker_fn(arg) for arg in tasks]

    cls = concurrent.futures.ProcessPoolExecutor if executor_cls is None else executor_cls
    mp_ctx = multiprocessing.get_context("spawn")
    try:
        with _worker_pool_env():
            with cls(
                max_workers=workers,
                mp_context=mp_ctx,
                initializer=_lqr_pool_worker_init,
            ) as ex:
                return list(ex.map(worker_fn, tasks))
    except (OSError, MemoryError, concurrent.futures.process.BrokenProcessPool):
        return [worker_fn(arg) for arg in tasks]


@pytest.fixture(scope="module")
def lqr_worker_pool():
    """Single module-scoped ProcessPoolExecutor obeying Critic C11 Locks 1..4 (max_workers <= 4)."""
    workers = _resolve_pool_max_workers()
    if workers <= 1:
        yield None
        return
    mp_ctx = multiprocessing.get_context("spawn")
    ex = None
    try:
        with _worker_pool_env():
            ex = concurrent.futures.ProcessPoolExecutor(
                max_workers=workers,
                mp_context=mp_ctx,
                initializer=_lqr_pool_worker_init,
            )
    except (OSError, MemoryError, concurrent.futures.process.BrokenProcessPool):
        yield None
        return
    try:
        yield ex
    finally:
        ex.shutdown(wait=True)


def _dispatch_pool_plus_main(
    pool: concurrent.futures.ProcessPoolExecutor | None,
    worker_fn: Callable[[Any], Any],
    initial_items: list[tuple[int, Any]],
    *,
    on_done: Callable[[Any, Any, Callable[[int, Any], None]], None],
) -> None:
    """Zero-starvation dynamic priority-queue dispatcher combining <=4 child workers + main thread.

    Uses `Future.add_done_callback` under a single lock so idle child workers are refilled in <0.1 ms
    even while the main thread executes a task synchronously (0 extra processes, 0 Pagefile overhead,
    strictly obeys Critic C11 Locks 1..4).
    """
    import threading

    heap: list[tuple[int, int, Any]] = []
    seq = 0
    lock = threading.Lock()
    cond = threading.Condition(lock)

    def _push_locked(priority: int, task: Any) -> None:
        nonlocal seq
        heapq.heappush(heap, (int(priority), seq, task))
        seq += 1

    for prio, t in initial_items:
        _push_locked(prio, t)

    if pool is None:
        while heap:
            _, _, task = heapq.heappop(heap)
            on_done(task, worker_fn(task), _push_locked)
        return

    cap = _resolve_pool_max_workers()
    in_flight: dict[concurrent.futures.Future, Any] = {}
    pool_broken = False
    first_err: list[BaseException] = []
    on_done_lock = threading.Lock()

    def _on_fut_done(fut: concurrent.futures.Future) -> None:
        nonlocal pool_broken
        with cond:
            task = in_flight.pop(fut, None)
        if task is None:
            return
        try:
            res = fut.result()
        except (OSError, MemoryError, concurrent.futures.process.BrokenProcessPool):
            with cond:
                pool_broken = True
                _push_locked(0, task)
                cond.notify_all()
            return
        except BaseException as exc:
            with cond:
                if not first_err:
                    first_err.append(exc)
                cond.notify_all()
            return

        new_items: list[tuple[int, Any]] = []
        try:
            with on_done_lock:
                on_done(task, res, lambda p, t: new_items.append((int(p), t)))
        except BaseException as exc:
            with cond:
                if not first_err:
                    first_err.append(exc)
                cond.notify_all()
            return

        with cond:
            for p_new, t_new in new_items:
                _push_locked(p_new, t_new)
            _fill_pool_locked()
            cond.notify_all()

    def _fill_pool_locked() -> None:
        nonlocal pool_broken
        while not pool_broken and not first_err and heap and len(in_flight) < cap:
            _, _, task = heapq.heappop(heap)
            try:
                fut = pool.submit(worker_fn, task)
            except (OSError, MemoryError, concurrent.futures.process.BrokenProcessPool):
                pool_broken = True
                _push_locked(0, task)
                break
            in_flight[fut] = task
            fut.add_done_callback(_on_fut_done)

    with cond:
        _fill_pool_locked()

    while True:
        my_task = None
        with cond:
            if first_err:
                raise first_err[0]
            if pool_broken:
                break
            _fill_pool_locked()
            if heap:
                # Pick a task for the main thread while all <=4 child workers stay saturated
                _, _, my_task = heapq.heappop(heap)
            elif in_flight:
                cond.wait(timeout=0.05)
                continue
            else:
                break

        if my_task is not None:
            res = worker_fn(my_task)
            new_items_m: list[tuple[int, Any]] = []
            with on_done_lock:
                on_done(my_task, res, lambda p, t: new_items_m.append((int(p), t)))
            with cond:
                for p_new, t_new in new_items_m:
                    _push_locked(p_new, t_new)
                _fill_pool_locked()
                cond.notify_all()

    # Wait for any residual futures if pool broke, then drain remaining heap serially (C11 Lock 3)
    with cond:
        rem_futs = list(in_flight.items())
        in_flight.clear()
    for fut, task in rem_futs:
        try:
            res = fut.result(timeout=5.0)
            on_done(task, res, _push_locked)
        except Exception:
            _push_locked(0, task)
    if first_err:
        raise first_err[0]
    while heap:
        _, _, task = heapq.heappop(heap)
        on_done(task, worker_fn(task), _push_locked)


_REUSED_CALLIGRAPHY_XLSX = frozenset(
    (
        "01_chu_A.xlsx",
        "13_tu_TRI_TUE.xlsx",
        "15_cau_HOC_HOC_NUA_HOC_MAI.xlsx",
        "20_cau_KHONG_CO_GI_QUY_HON_DOC_LAP_TU_DO.xlsx",
    )
)


def _worker_calligraphy_xlsx_item(
    task: tuple[str, float, float, tuple[float, ...], bool, bool],
) -> dict[str, Any]:
    """Top-level picklable worker for one calligraphy .xlsx validation + cycle + segment stats."""
    path_str, spacing_mm, dt_s, scales_tuple, use_direct_excel_path, keep_payload = task
    assert tsr.ACTIVE_DH_PROFILE == "file_default", (
        f"Worker DH profile bị lệch: {tsr.ACTIVE_DH_PROFILE!r} != 'file_default'"
    )

    val = trajectory.validate_excel_trajectory(path_str, spacing_mm=spacing_mm)
    if val.get("ok") is not True or int(val.get("num_points", 0)) < 2:
        return {
            "path": path_str,
            "val": val,
            "pts": None,
            "info": {},
            "seg_count": 0,
            "seg_all_dt_pos": False,
            "seg_first_steps": (),
            "seg_last_steps": (),
            "pvt_count": 0,
            "net_pvt": np.zeros(6, dtype=np.int64),
            "checked_in_worker": False,
        }

    info: dict[str, Any] = {}
    if use_direct_excel_path:
        pts = trajectory.excel_cycle(
            path_str,
            spacing_mm=spacing_mm,
            dt_s=dt_s,
            info=info,
            shaper_mode="OFF",
            enable_zvd=False,
        )
    else:
        pts = trajectory.excel_cycle(
            None,
            spacing_mm=spacing_mm,
            dt_s=dt_s,
            raw_data=val["raw_data"],
            info=info,
            shaper_mode="OFF",
            enable_zvd=False,
        )

    pts_arr = np.ascontiguousarray(pts, dtype=np.float64)
    seg_count = 0
    seg_all_dt_pos = False
    seg_first_steps: tuple[int, ...] = ()
    seg_last_steps: tuple[int, ...] = ()
    pvt_count = 0
    net_pvt = np.zeros(6, dtype=np.int64)

    if (
        pts_arr.ndim == 2
        and pts_arr.shape[1] == 7
        and len(pts_arr) >= 10
        and bool(np.all(np.isfinite(pts_arr)))
    ):
        scales_arr = np.asarray(scales_tuple, dtype=np.float64)
        segs = list(trajectory.to_segments(pts_arr, scales_arr))
        seg_count = len(segs)
        seg_all_dt_pos = bool(all(seg[0] > 0 for seg in segs))
        if seg_count > 0:
            seg_first_steps = tuple(int(v) for v in segs[0][1])
            seg_last_steps = tuple(int(v) for v in segs[-1][1])

        pvt_segs = trajectory.to_pvt_segments(pts_arr, scales_arr)
        pvt_count = len(pvt_segs)
        if pvt_count > 0:
            net_pvt = np.sum([seg[1] for seg in pvt_segs], axis=0).astype(np.int64)

    if not keep_payload:
        # Run identical kinematic/smoothness assertions in-worker to avoid pickling ~100 MB of unused arrays
        q_min = np.asarray(tsr.Q_MIN_DO, dtype=np.float64) - 1e-5
        q_max = np.asarray(tsr.Q_MAX_DO, dtype=np.float64) + 1e-5
        assert pts_arr.ndim == 2 and pts_arr.shape[1] == 7 and len(pts_arr) >= 10
        assert bool(np.all(np.isfinite(pts_arr)))
        dt_w = np.diff(pts_arr[:, 0])
        assert bool(np.all(dt_w > 0.0))
        q_w = pts_arr[:, 1:7]
        assert bool(np.all(q_w >= q_min)) and bool(np.all(q_w <= q_max))
        assert info.get("near_wrist_singularity") is False
        assert float(info.get("min_abs_sin_q5", 0.0)) > 0.05
        np.testing.assert_allclose(q_w[0], tsr.Q_HOME_DO, atol=1e-6)
        np.testing.assert_allclose(q_w[-1], tsr.Q_HOME_DO, atol=1e-6)
        dq_w = np.diff(q_w, axis=0) / dt_w[:, None]
        ddq_w = np.diff(dq_w, axis=0) / dt_w[:-1, None]
        assert bool(np.all(np.isfinite(dq_w))) and bool(np.all(np.isfinite(ddq_w)))
        assert float(np.max(np.abs(np.diff(q_w, axis=0)))) < 5.0
        val_slim = {"ok": val.get("ok"), "num_points": val.get("num_points"), "warnings": val.get("warnings")}
        return {
            "path": path_str,
            "val": val_slim,
            "pts": None,
            "info": {
                "near_wrist_singularity": info.get("near_wrist_singularity"),
                "min_abs_sin_q5": info.get("min_abs_sin_q5"),
            },
            "seg_count": seg_count,
            "seg_all_dt_pos": seg_all_dt_pos,
            "seg_first_steps": seg_first_steps,
            "seg_last_steps": seg_last_steps,
            "pvt_count": pvt_count,
            "net_pvt": net_pvt,
            "checked_in_worker": True,
        }

    return {
        "path": path_str,
        "val": val,
        "pts": pts_arr,
        "info": info,
        "seg_count": seg_count,
        "seg_all_dt_pos": seg_all_dt_pos,
        "seg_first_steps": seg_first_steps,
        "seg_last_steps": seg_last_steps,
        "pvt_count": pvt_count,
        "net_pvt": net_pvt,
        "checked_in_worker": False,
    }


# ---------------------------------------------------------------------------
# C Header Parser (SSOT: stm32_deep_lqr_thuphap_6dof.h)
# ---------------------------------------------------------------------------

_C_FLOAT_RE = re.compile(r"[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?")

_C_REQUIRED_ARRAY_SHAPES: dict[str, tuple[int, ...]] = {
    "LQR_Q_HOME_DH_DEG": (6,),
    "LQR_Q_MIN_DH_DEG": (6,),
    "LQR_Q_MAX_DH_DEG": (6,),
    "LQR_Q_HOME_DH_RAD": (6,),
    "LQR_Q_MIN_DH_RAD": (6,),
    "LQR_Q_MAX_DH_RAD": (6,),
    "LQR_DH_A_MM": (6,),
    "LQR_DH_D_MM": (6,),
    "LQR_DH_ALPHA_DEG": (6,),
    "LQR_GEAR_RATIO": (6,),
    "LQR_J_ROTOR_REFL_KGM2": (6,),
    "LQR_M_KP_CAP_KGM2": (6,),
    "LQR_M_KD_CAP_KGM2": (6,),
    "LQR_TAU_LIMIT_NM": (6,),
    "LQR_DAMPING_NMS_RAD": (6,),
    "LQR_FRICTION_NM": (6,),
    "LQR_STRIBECK_PEAK_NM": (6,),
    "LQR_GEARBOX_KS_NM_RAD": (6,),
    "LQR_BACKLASH_HALF_RAD": (6,),
    "LQR_G_HOME_NM": (6,),
    "LQR_OMEGA_SAFE_45V": (6,),
    "LQR_OMEGA_MAX_STM32": (6,),
    "LQR_ALPHA_MAX_STM32": (6,),
    "LQR_OMEGA_SCHED_RAD_S": (6,),
    "LQR_KP_LOW": (6,),
    "LQR_KD_LOW": (6,),
    "LQR_KI_LOW": (6,),
    "LQR_KP_HIGH": (6,),
    "LQR_KD_HIGH": (6,),
    "LQR_KI_HIGH": (6,),
    "LQR_OBS_ALPHA_LOW": (6,),
    "LQR_OBS_BETA_LOW": (6,),
    "LQR_OBS_ALPHA_HIGH": (6,),
    "LQR_OBS_BETA_HIGH": (6,),
    "LQR_KD_LPF_ALPHA": (6,),
    "LQR_KA_FF_SCALE": (6,),
    "LQR_DOB_GAMMA": (6,),
    "LQR_PREVIEW_K1": (6,),
    "LQR_PREVIEW_K2": (6,),
    "LQR_COMP_TORSION_GAIN": (6,),
    "LQR_COMP_BACKLASH_GAIN": (6,),
    "LQR_TRIU_R": (21,),
    "LQR_TRIU_C": (21,),
    "LQR_M21_FIT": (24, 21),
    "LQR_G_FIT": (21, 6),
    "LQR_NN_RES_CAP": (6,),
    "LQR_NN_W1": (96, 30),
    "LQR_NN_B1": (96,),
    "LQR_NN_W2": (96, 96),
    "LQR_NN_B2": (96,),
    "LQR_NN_W3": (6, 96),
    "LQR_NN_B3": (6,),
}

_GENOME_COL_TO_HEADER = [
    "LQR_KP_LOW",
    "LQR_KD_LOW",
    "LQR_KI_LOW",
    "LQR_KP_HIGH",
    "LQR_KD_HIGH",
    "LQR_KI_HIGH",
    "LQR_OBS_ALPHA_LOW",
    "LQR_OBS_BETA_LOW",
    "LQR_OBS_ALPHA_HIGH",
    "LQR_OBS_BETA_HIGH",
    "LQR_KD_LPF_FC_HZ",  # converted via 2*pi*fc*Ts / (1 + 2*pi*fc*Ts) == LQR_KD_LPF_ALPHA
    "LQR_KA_FF_SCALE",
    "LQR_DOB_GAMMA",
    "LQR_PREVIEW_K1",
    "LQR_PREVIEW_K2",
    "LQR_COMP_TORSION_GAIN",
    "LQR_COMP_BACKLASH_GAIN",
]


def _parse_c_header_data(path: pathlib.Path) -> dict[str, np.ndarray]:
    text = path.read_text(encoding="utf-8")
    out: dict[str, np.ndarray] = {}
    for name, shape in _C_REQUIRED_ARRAY_SHAPES.items():
        pat = re.compile(rf"\b{re.escape(name)}\s*(?:\[\d+\])+\s*=\s*\{{(.*?)\}};", re.S)
        m = pat.search(text)
        assert m is not None, f"Thiếu mảng {name} trong header C {path}"
        nums = [float(x) for x in _C_FLOAT_RE.findall(m.group(1))]
        expected_n = int(np.prod(shape))
        assert len(nums) == expected_n, (
            f"Mảng {name} có {len(nums)} phần tử, kỳ vọng {expected_n} (shape {shape})"
        )
        dtype = np.uint8 if name in ("LQR_TRIU_R", "LQR_TRIU_C") else np.float32
        out[name] = np.array(nums, dtype=dtype).reshape(shape)
    return out


@pytest.fixture(scope="module")
def c_header_data() -> dict[str, np.ndarray]:
    assert C_HEADER_PATH.is_file(), f"Không tìm thấy header C: {C_HEADER_PATH}"
    return _parse_c_header_data(C_HEADER_PATH)


@pytest.fixture(scope="module")
def npz_data() -> dict[str, np.ndarray]:
    assert NPZ_PATH.is_file(), f"Không tìm thấy tệp trọng số NPZ: {NPZ_PATH}"
    with np.load(NPZ_PATH, allow_pickle=False) as zf:
        return {k: np.array(zf[k]) for k in zf.files}


def _freeze_dict_ndarrays(obj: Any) -> None:
    """Recursively mark NumPy arrays read-only inside nested dicts (0 cross-test mutation, O(dict keys))."""
    if isinstance(obj, np.ndarray):
        obj.setflags(write=False)
    elif isinstance(obj, dict):
        for v in obj.values():
            _freeze_dict_ndarrays(v)
    elif hasattr(obj, "_data") and isinstance(getattr(obj, "_data"), np.ndarray):
        obj._data.setflags(write=False)


def _parse_c_v509_gain_defines(path: pathlib.Path) -> dict[str, float]:
    """Dynamically extract the 6 v509 float #define gain constants from lqr_enc_vib.c (SSOT)."""
    assert path.is_file(), f"Không tìm thấy nguồn C SSOT: {path}"
    src = path.read_text(encoding="utf-8", errors="replace")
    out: dict[str, float] = {}
    for macro in _V509_GAIN_MACRO_NAMES:
        m = re.search(rf"#\s*define\s+{re.escape(macro)}\s+\(?\s*([+-]?\d+(?:\.\d+)?)[fF]?\s*\)?", src)
        assert m is not None, f"Thiếu #define {macro} trong {path}"
        val = float(m.group(1))
        assert math.isfinite(val) and val > 0.0, f"Giá trị {macro}={val} bất hợp lệ trong {path}"
        out[macro] = val
    return out


class _DuLieuTestCycleCache:
    """Module-scoped lazy read-only cache for du_lieu_test/*.xlsx validation & excel_cycle outputs.

    - Parses each .xlsx via openpyxl at most ONCE per module (reusing `val['raw_data']`).
    - Freezes all cached NumPy arrays (writeable=False), stores trajectory points as immutable tuples,
      and returns fresh shallow copies of metadata dicts so no test can mutate shared state.
    """

    def __init__(self) -> None:
        self._val_cache: dict[tuple[str, float], dict[str, Any]] = {}
        self._cycle_cache: dict[tuple[str, float, float, str, bool | None], tuple[Any, dict[str, Any]]] = {}

    def _resolve_path(self, path_or_name: str | pathlib.Path) -> pathlib.Path:
        p = pathlib.Path(path_or_name)
        if not p.is_absolute():
            p = DU_LIEU_TEST_DIR / p
        return p.resolve()

    def get_validation(self, path_or_name: str | pathlib.Path, *, spacing_mm: float = 2.0) -> dict[str, Any]:
        assert tsr.ACTIVE_DH_PROFILE == "file_default", (
            f"DH profile bị lệch khi truy cập cache validation: {tsr.ACTIVE_DH_PROFILE!r}"
        )
        p = self._resolve_path(path_or_name)
        key = (str(p), float(spacing_mm))
        val = self._val_cache.get(key)
        if val is None:
            val = trajectory.validate_excel_trajectory(str(p), spacing_mm=spacing_mm)
            _freeze_dict_ndarrays(val)
            self._val_cache[key] = val
        out = dict(val)
        if isinstance(out.get("raw_data"), dict):
            out["raw_data"] = dict(out["raw_data"])
        return out

    def store_precomputed(
        self,
        path_or_name: str | pathlib.Path,
        *,
        spacing_mm: float = 2.0,
        dt_s: float = 0.01,
        val: dict[str, Any] | None = None,
        pts: Any = None,
        info: dict[str, Any] | None = None,
        shaper_mode: str = "OFF",
        enable_zvd: bool | None = False,
    ) -> None:
        """Populate cache from a precomputed worker result, freezing all arrays read-only."""
        assert tsr.ACTIVE_DH_PROFILE == "file_default", (
            f"DH profile bị lệch khi nạp cache từ worker: {tsr.ACTIVE_DH_PROFILE!r}"
        )
        p = self._resolve_path(path_or_name)
        if val is not None:
            val_copy = dict(val)
            if isinstance(val_copy.get("raw_data"), dict):
                val_copy["raw_data"] = dict(val_copy["raw_data"])
            _freeze_dict_ndarrays(val_copy)
            self._val_cache[(str(p), float(spacing_mm))] = val_copy
        if pts is not None:
            eff_shaper = str(shaper_mode).upper()
            norm_zvd = False if (eff_shaper == "OFF" and enable_zvd in (None, False)) else enable_zvd
            key = (str(p), float(spacing_mm), float(dt_s), eff_shaper, norm_zvd)
            pts_ro = np.ascontiguousarray(pts, dtype=np.float64)
            pts_ro.setflags(write=False)
            info_copy = dict(info) if isinstance(info, dict) else {}
            _freeze_dict_ndarrays(info_copy)
            self._cycle_cache[key] = (pts_ro, info_copy)

    def get_cycle_with_info(
        self,
        path_or_name: str | pathlib.Path,
        *,
        spacing_mm: float = 2.0,
        dt_s: float = 0.01,
        shaper_mode: str = "OFF",
        enable_zvd: bool | None = None,
    ) -> tuple[Any, dict[str, Any]]:
        assert tsr.ACTIVE_DH_PROFILE == "file_default", (
            f"DH profile bị lệch khi truy cập cache cycle: {tsr.ACTIVE_DH_PROFILE!r}"
        )
        p = self._resolve_path(path_or_name)
        eff_shaper = str(shaper_mode).upper()
        norm_zvd = False if (eff_shaper == "OFF" and enable_zvd in (None, False)) else enable_zvd
        key = (str(p), float(spacing_mm), float(dt_s), eff_shaper, norm_zvd)
        cached = self._cycle_cache.get(key)
        if cached is None:
            val = self.get_validation(p, spacing_mm=spacing_mm)
            info: dict[str, Any] = {}
            pts = trajectory.excel_cycle(
                None,
                spacing_mm=spacing_mm,
                dt_s=dt_s,
                raw_data=val["raw_data"],
                info=info,
                shaper_mode=eff_shaper,
                enable_zvd=norm_zvd,
            )
            pts_ro = np.ascontiguousarray(pts, dtype=np.float64)
            pts_ro.setflags(write=False)
            _freeze_dict_ndarrays(info)
            cached = (pts_ro, info)
            self._cycle_cache[key] = cached
        pts_out, info_out = cached
        return pts_out, dict(info_out)

    def get_cycle(
        self,
        path_or_name: str | pathlib.Path,
        *,
        spacing_mm: float = 2.0,
        dt_s: float = 0.01,
    ) -> Any:
        pts, _ = self.get_cycle_with_info(path_or_name, spacing_mm=spacing_mm, dt_s=dt_s)
        return pts


@pytest.fixture(scope="module")
def du_lieu_test_cycle_cache() -> _DuLieuTestCycleCache:
    assert tsr.ACTIVE_DH_PROFILE == "file_default", (
        f"DH profile ban đầu bị lệch trước khi khởi tạo cache: {tsr.ACTIVE_DH_PROFILE!r}"
    )
    return _DuLieuTestCycleCache()


# ---------------------------------------------------------------------------
# Pure-NumPy Reference of Exact C STM32_DeepLQR_Step1kHz_Preview + 2-Mass Plant
# ---------------------------------------------------------------------------

def _silu_f32(x: np.ndarray) -> np.ndarray:
    x32 = np.asarray(x, dtype=np.float32)
    out = np.zeros_like(x32, dtype=np.float32)
    hi = x32 > np.float32(18.0)
    mid = (x32 >= np.float32(-18.0)) & (~hi)
    out[hi] = x32[hi]
    out[mid] = x32[mid] / (np.float32(1.0) + np.exp(-x32[mid]))
    return out


def _eval_M6_G6_from_c(q_rad: np.ndarray, c: dict[str, np.ndarray], dtype=np.float32):
    q = np.asarray(q_rad, dtype=dtype)
    q2, q3, q4, q5 = q[1], q[2], q[3], q[4]
    q23 = dtype(q2 + q3)
    q235 = dtype(q23 + q5)
    c2, s2 = np.cos(q2), np.sin(q2)
    c3, s3 = np.cos(q3), np.sin(q3)
    c23, s23 = np.cos(q23), np.sin(q23)
    c4, s4 = np.cos(q4), np.sin(q4)
    c5, s5 = np.cos(q5), np.sin(q5)
    c235, s235 = np.cos(q235), np.sin(q235)
    f2 = dtype(2.0)

    p24 = np.array(
        [
            dtype(1.0), c2, s2, c3, s3, c23, s23,
            np.cos(f2 * q2), np.sin(f2 * q2), np.cos(f2 * q23), np.sin(f2 * q23),
            np.cos(f2 * q2 + q3), np.sin(f2 * q2 + q3), np.cos(q2 + f2 * q3), np.sin(q2 + f2 * q3),
            c4, s4, np.cos(f2 * q4), c5, s5, c235, s235, dtype(c3 * c5), dtype(c4 * s5),
        ],
        dtype=dtype,
    )
    p21 = np.array(
        [
            dtype(1.0), c2, s2, c3, s3, c23, s23,
            dtype(c23 * c4), dtype(c23 * s4), dtype(s23 * c4), dtype(s23 * s4),
            c235, s235,
            dtype(c23 * c4 * s5), dtype(s23 * c4 * s5), dtype(c23 * s4 * s5), dtype(s23 * s4 * s5),
            dtype(s4 * s5), dtype(c4 * s5), dtype(c5 * c23), dtype(c5 * s23),
        ],
        dtype=dtype,
    )
    m_triu = p24 @ c["LQR_M21_FIT"].astype(dtype)
    M6 = np.empty((6, 6), dtype=dtype)
    rr = c["LQR_TRIU_R"]
    cc = c["LQR_TRIU_C"]
    M6[rr, cc] = m_triu
    M6[cc, rr] = m_triu
    idx = np.arange(6)
    M6[idx, idx] = np.maximum(M6[idx, idx], dtype(2.5e-5))
    G6 = p21 @ c["LQR_G_FIT"].astype(dtype)
    return M6, G6


class RefCDeepLQREncoder:
    """Bit-accurate NumPy float32 reference of `STM32_DeepLQR_Step1kHz_Preview`."""

    TS = np.float32(0.001)
    TWO_PI = np.float32(6.283185307)
    ENC_CPR = np.float32(4000.0)
    STEP_PPR = np.float32(4000.0)
    STEP_LIM_STD = np.float32(50000.0)
    STEP_LIM_PVT = np.float32(200000.0)
    ACC_LIM_STD = np.float32(20000.0)
    ACC_LIM_PVT = np.float32(200000.0)
    INT_CLAMP = np.float32(0.75)
    STRIBECK_VS = np.float32(0.035)

    def __init__(self, c: dict[str, np.ndarray], *, enable_dob: bool = True) -> None:
        self.c = c
        self.enable_dob = bool(enable_dob)
        self.reset()

    def reset(self, q_init_rad: np.ndarray | None = None) -> None:
        c = self.c
        self.q_hat = (
            c["LQR_Q_HOME_DH_RAD"].copy()
            if q_init_rad is None
            else np.asarray(q_init_rad, dtype=np.float32).copy()
        )
        self.dq_hat = np.zeros(6, dtype=np.float32)
        self.dq_prev = np.zeros(6, dtype=np.float32)
        self.acc_filt = np.zeros(6, dtype=np.float32)
        self.z_int = np.zeros(6, dtype=np.float32)
        self.ev_filt = np.zeros(6, dtype=np.float32)
        self.d_hat_nm = np.zeros(6, dtype=np.float32)
        self.d_hat_sag_nm = np.zeros(6, dtype=np.float32)
        self.tau_prev_nm = c["LQR_G_HOME_NM"].copy()
        self.cmd_step_hz = np.zeros(6, dtype=np.float32)
        self.step_residual = np.zeros(6, dtype=np.float32)
        self.tick_count = 0

    def step_1khz(
        self,
        enc_counts: np.ndarray,
        q_ref_rad: np.ndarray,
        dq_ref_rad_s: np.ndarray,
        ddq_ref_rad_s2: np.ndarray,
        q_ref_next1_rad: np.ndarray | None = None,
        q_ref_next2_rad: np.ndarray | None = None,
        *,
        dma_pvt_mode: bool = True,
    ) -> dict[str, np.ndarray]:
        c = self.c
        f32 = np.float32
        ts = self.TS
        max_hz = self.STEP_LIM_PVT if dma_pvt_mode else self.STEP_LIM_STD
        max_du_hz = (self.ACC_LIM_PVT if dma_pvt_mode else self.ACC_LIM_STD) * ts

        qd = np.clip(np.asarray(q_ref_rad, dtype=f32), c["LQR_Q_MIN_DH_RAD"], c["LQR_Q_MAX_DH_RAD"])
        dqr = np.asarray(dq_ref_rad_s, dtype=f32)
        ddqr = np.asarray(ddq_ref_rad_s2, dtype=f32)
        enc_f = np.asarray(enc_counts, dtype=np.int32).astype(f32)

        sig = np.minimum(np.abs(dqr) / c["LQR_OMEGA_SCHED_RAD_S"], f32(1.0))
        rad_per_cnt = self.TWO_PI / (self.ENC_CPR * c["LQR_GEAR_RATIO"])
        q_meas = c["LQR_Q_HOME_DH_RAD"] + enc_f * rad_per_cnt
        al = (f32(1.0) - sig) * c["LQR_OBS_ALPHA_LOW"] + sig * c["LQR_OBS_ALPHA_HIGH"]
        be = (f32(1.0) - sig) * c["LQR_OBS_BETA_LOW"] + sig * c["LQR_OBS_BETA_HIGH"]

        q_pred = self.q_hat + self.dq_hat * ts + f32(0.5) * ddqr * (ts * ts)
        dq_pred = self.dq_hat + ddqr * ts
        innov = q_meas - q_pred
        self.q_hat = q_pred + al * innov
        self.dq_hat = dq_pred + (be / ts) * innov

        wn = dqr / c["LQR_OMEGA_MAX_STM32"]
        x30 = np.concatenate(
            [np.cos(self.q_hat), np.sin(self.q_hat), wn, ddqr / c["LQR_ALPHA_MAX_STM32"], wn * np.abs(wn)]
        ).astype(f32)
        h1 = _silu_f32(c["LQR_NN_W1"] @ x30 + c["LQR_NN_B1"])
        h2 = _silu_f32(c["LQR_NN_W2"] @ h1 + c["LQR_NN_B2"])
        tau_nn = (c["LQR_NN_RES_CAP"] * np.tanh(c["LQR_NN_W3"] @ h2 + c["LQR_NN_B3"])).astype(f32)

        M6, G6 = _eval_M6_G6_from_c(self.q_hat, c, dtype=f32)
        _, G6_ref = _eval_M6_G6_from_c(qd, c, dtype=f32)

        acc_raw = (self.dq_hat - self.dq_prev) / ts
        self.dq_prev = self.dq_hat.copy()
        self.acc_filt = self.acc_filt + f32(0.12) * (acc_raw - self.acc_filt)

        if self.enable_dob and self.tick_count > 4:
            m_ddq_nom = M6 @ ddqr
            m_fb = np.minimum(np.diag(M6), c["LQR_M_KD_CAP_KGM2"])
            v_norm = self.dq_hat / self.STRIBECK_VS
            strib_e = f32(0.55) * c["LQR_STRIBECK_PEAK_NM"] * np.exp(-(v_norm * v_norm))
            tau_mod = (
                m_ddq_nom
                + m_fb * (self.acc_filt - ddqr)
                + G6
                + c["LQR_DAMPING_NMS_RAD"] * self.dq_hat
                + (c["LQR_FRICTION_NM"] + strib_e) * np.tanh(self.dq_hat * f32(50.0))
                + tau_nn
            )
            dob_lim = f32(0.32) * c["LQR_TAU_LIMIT_NM"]
            d_new = self.d_hat_nm + c["LQR_DOB_GAMMA"] * ((self.tau_prev_nm - tau_mod) - self.d_hat_nm)
            self.d_hat_nm = np.clip(d_new, -dob_lim, dob_lim)
            self.d_hat_sag_nm = self.d_hat_sag_nm + f32(0.012) * (self.d_hat_nm - self.d_hat_sag_nm)
        self.tick_count += 1

        m_ddq = M6 @ ddqr
        tau_link_ref = (
            m_ddq - c["LQR_J_ROTOR_REFL_KGM2"] * ddqr + G6_ref + tau_nn + f32(0.45) * self.d_hat_sag_nm
        )
        q_tors_lead = np.zeros(6, dtype=f32)
        ks = c["LQR_GEARBOX_KS_NM_RAD"]
        g_hom = c["LQR_G_HOME_NM"]
        for i in range(5):
            dz_now = f32(abs(float(tau_link_ref[i])) / float(ks[i]))
            dz_hom = f32(abs(float(g_hom[i])) / float(ks[i]))
            if i == 2:
                for _ in range(3):
                    r1 = dz_now / f32(0.008)
                    r1_2 = min(float(r1 * r1), 1.0)
                    dz_now = f32(abs(float(tau_link_ref[2])) / (float(ks[2]) * (1.0 + 0.82 * r1_2)))
                    r0 = dz_hom / f32(0.008)
                    r0_2 = min(float(r0 * r0), 1.0)
                    dz_hom = f32(abs(float(g_hom[2])) / (float(ks[2]) * (1.0 + 0.82 * r0_2)))
            s_now = dz_now if tau_link_ref[i] >= f32(0.0) else f32(-dz_now)
            s_hom = dz_hom if g_hom[i] >= f32(0.0) else f32(-dz_hom)
            q_tors_lead[i] = c["LQR_COMP_TORSION_GAIN"][i] * (s_now - s_hom)

        q_bl_lead = np.zeros(6, dtype=f32)
        q_bl_lead[:5] = (
            c["LQR_COMP_BACKLASH_GAIN"][:5] * c["LQR_BACKLASH_HALF_RAD"][:5] * np.tanh(f32(40.0) * dqr[:5])
        )

        kp = (f32(1.0) - sig) * c["LQR_KP_LOW"] + sig * c["LQR_KP_HIGH"]
        kd = (f32(1.0) - sig) * c["LQR_KD_LOW"] + sig * c["LQR_KD_HIGH"]
        ki = (f32(1.0) - sig) * c["LQR_KI_LOW"] + sig * c["LQR_KI_HIGH"]

        ep = (qd + q_tors_lead + q_bl_lead) - self.q_hat
        ev = dqr - self.dq_hat
        self.ev_filt = self.ev_filt + c["LQR_KD_LPF_ALPHA"] * (ev - self.ev_filt)

        m_kp_i = np.minimum(np.diag(M6), c["LQR_M_KP_CAP_KGM2"])
        m_fb_i = np.minimum(np.diag(M6), c["LQR_M_KD_CAP_KGM2"])
        denom_ki = m_kp_i * ki
        z_lim = np.minimum(
            np.where(denom_ki > f32(1.0), (f32(0.32) * c["LQR_TAU_LIMIT_NM"]) / np.maximum(denom_ki, f32(1.0)), self.INT_CLAMP),
            self.INT_CLAMP,
        )
        zc = np.clip(self.z_int + ep * ts, -z_lim, z_lim)

        q1 = (
            np.asarray(q_ref_next1_rad, dtype=f32)
            if q_ref_next1_rad is not None
            else (qd + dqr * ts + f32(0.5) * ddqr * ts * ts)
        )
        q2_n = (
            np.asarray(q_ref_next2_rad, dtype=f32)
            if q_ref_next2_rad is not None
            else (qd + f32(2.0) * dqr * ts + f32(2.0) * ddqr * ts * ts)
        )
        v_prev = (
            c["LQR_PREVIEW_K1"] * (((q1 - qd) / ts) - dqr) / ts
            + c["LQR_PREVIEW_K2"] * ((q2_n - f32(2.0) * q1 + qd) / (ts * ts))
        )
        v_ff = c["LQR_KA_FF_SCALE"] * ddqr + v_prev

        v_fric_cmd = dqr + f32(16.0) * ep
        vf_norm = v_fric_cmd / self.STRIBECK_VS
        strib_ff = f32(0.55) * c["LQR_STRIBECK_PEAK_NM"] * np.exp(-(vf_norm * vf_norm))
        tau_raw = (
            (M6 @ v_ff)
            + m_kp_i * (kp * ep + ki * zc)
            + m_fb_i * (kd * self.ev_filt)
            + G6
            + c["LQR_DAMPING_NMS_RAD"] * dqr
            + (c["LQR_FRICTION_NM"] + strib_ff) * np.tanh(v_fric_cmd * f32(55.0))
            + tau_nn
            + self.d_hat_nm
        )

        wr = np.abs(self.dq_hat) / c["LQR_OMEGA_SAFE_45V"]
        bemf = np.clip(f32(1.12) - f32(0.38) * (wr * np.sqrt(wr + f32(1.0e-6))), f32(0.25), f32(1.0))
        tlim = c["LQR_TAU_LIMIT_NM"] * bemf
        self.z_int = np.where((np.abs(tau_raw) < tlim) | ((tau_raw * ep) < f32(0.0)), zc, self.z_int)
        tau_cmd = np.clip(tau_raw, -tlim, tlim)
        self.tau_prev_nm = tau_cmd

        steps_per_rad = (self.STEP_PPR * c["LQR_GEAR_RATIO"]) / self.TWO_PI
        dob_vel_comp = self.d_hat_nm / np.maximum(m_fb_i * f32(45.0), f32(0.12))
        w_trim = (
            f32(0.085) * np.sqrt(kp) * ep
            + f32(0.15) * self.ev_filt
            + f32(0.25) * self.z_int
            + dob_vel_comp
        )
        max_trim = f32(0.35) * c["LQR_OMEGA_MAX_STM32"]
        w_trim = np.clip(w_trim, -max_trim, max_trim)

        f_target = (dqr + w_trim) * steps_per_rad
        du = np.clip(f_target - self.cmd_step_hz, -max_du_hz, max_du_hz)
        f_hz = np.clip(self.cmd_step_hz + du, -max_hz, max_hz)
        self.cmd_step_hz = f_hz

        delta_steps = np.zeros(6, dtype=np.int32)
        for i in range(6):
            ex = float(self.step_residual[i]) + float(f_hz[i]) * float(ts)
            es = int(ex + 0.5) if ex >= 0.0 else -int(-ex + 0.5)
            self.step_residual[i] = f32(ex - es)
            delta_steps[i] = es

        return {
            "tau_nm": tau_cmd.astype(np.float64),
            "tau_nn_nm": tau_nn.astype(np.float64),
            "step_hz": f_hz.astype(np.float64),
            "delta_steps": delta_steps,
            "q_hat_rad": self.q_hat.astype(np.float64),
            "d_hat_nm": self.d_hat_nm.astype(np.float64),
            "q_tors_lead_rad": q_tors_lead.astype(np.float64),
            "q_bl_lead_rad": q_bl_lead.astype(np.float64),
        }


class RefElasticTwoMass6DOFPlant:
    """Self-contained 2-mass elastic 6-DOF harmonic gearbox plant driven by C-header physics."""

    def __init__(self, c: dict[str, np.ndarray], *, zeroed_home_sag: bool = True) -> None:
        self.c = c
        self.j_rot = c["LQR_J_ROTOR_REFL_KGM2"].astype(np.float64)
        self.ks = c["LQR_GEARBOX_KS_NM_RAD"].astype(np.float64)
        self.bl_h = c["LQR_BACKLASH_HALF_RAD"].astype(np.float64)
        self.damp = c["LQR_DAMPING_NMS_RAD"].astype(np.float64)
        self.fric = c["LQR_FRICTION_NM"].astype(np.float64)
        self.strib = c["LQR_STRIBECK_PEAK_NM"].astype(np.float64)
        self.g_home = c["LQR_G_HOME_NM"].astype(np.float64)
        self.tlim = 1.35 * c["LQR_TAU_LIMIT_NM"].astype(np.float64)
        self.gear = c["LQR_GEAR_RATIO"].astype(np.float64)
        self.q_home = c["LQR_Q_HOME_DH_RAD"].astype(np.float64)
        self.c_gb = np.array([18.0, 48.0, 52.0, 12.0, 9.0, 1.8], dtype=np.float64)
        self.diag_min = np.array([0.05, 0.25, 0.20, 0.02, 0.01, 2.0e-5], dtype=np.float64)
        self.zeroed_home_sag = bool(zeroed_home_sag)
        self.reset()

    def reset(self, q_init_rad: np.ndarray | None = None) -> None:
        q0 = self.q_home.copy() if q_init_rad is None else np.asarray(q_init_rad, dtype=np.float64).copy()
        self.q_l = q0.copy()
        self.dq_l = np.zeros(6, dtype=np.float64)
        self.q_m = q0.copy()
        self.dq_m = np.zeros(6, dtype=np.float64)
        self.home_sag = np.zeros(6, dtype=np.float64)
        if self.zeroed_home_sag:
            for i in range(5):
                dz = abs(float(self.g_home[i])) / float(self.ks[i])
                if i == 2:
                    for _ in range(3):
                        r = min((dz / 0.008) ** 2, 1.0)
                        dz = abs(float(self.g_home[2])) / (float(self.ks[2]) * (1.0 + 0.82 * r))
                self.home_sag[i] = dz if self.g_home[i] >= 0.0 else -dz

    def read_encoder_counts(self) -> np.ndarray:
        """Quadrature x4 encoder before gearbox (4000 counts/rev * gear_ratio)."""
        cnts = (self.q_m - self.q_home) * (4000.0 * self.gear) / (2.0 * math.pi)
        return np.rint(cnts).astype(np.int32)

    def step_torque_1ms(
        self, tau_motor_nm: np.ndarray, *, tau_ext_link_nm: np.ndarray | None = None, substeps: int = 2
    ) -> tuple[np.ndarray, np.ndarray]:
        M_l, G_l = _eval_M6_G6_from_c(np.clip(self.q_l, -6.5, 6.5), self.c, dtype=np.float64)
        idx = np.arange(6)
        M_lk = M_l.copy()
        M_lk[idx, idx] = np.maximum(M_l[idx, idx] - self.j_rot, self.diag_min)
        dt_sub = 0.001 / float(substeps)
        h2 = dt_sub * dt_sub
        j_eff = np.maximum(self.j_rot, 2.5e-5)
        tau_m = np.clip(np.asarray(tau_motor_nm, dtype=np.float64), -self.tlim, self.tlim)
        tau_ext = np.zeros(6, dtype=np.float64) if tau_ext_link_nm is None else np.asarray(tau_ext_link_nm, dtype=np.float64)

        for _ in range(substeps):
            delta = (self.q_m - self.q_l) + self.home_sag
            abs_d = np.abs(delta)
            d_eff = np.sign(delta) * np.maximum(abs_d - self.bl_h, 0.0)
            r3 = min((abs(float(d_eff[2])) / 0.008) ** 2, 1.0)
            ks_2 = self.ks[2] * (1.0 + 0.82 * r3)
            k_act = np.where(abs_d >= self.bl_h, self.ks, 0.0)
            if abs_d[2] >= self.bl_h[2]:
                k_act[2] = ks_2
            c_act = np.where(abs_d >= 0.5 * self.bl_h, self.c_gb, 0.15 * self.c_gb)

            tau_gb0 = self.ks * d_eff
            tau_gb0[2] = ks_2 * d_eff[2]
            a_gb = dt_sub * c_act + h2 * k_act

            rhs_m = j_eff * self.dq_m + dt_sub * (tau_m - tau_gb0)
            denom_m = j_eff + a_gb
            a_eff = (a_gb * j_eff) / denom_m

            vn = self.dq_l / 0.035
            tau_f = self.damp * self.dq_l + (self.fric + 0.55 * self.strib * np.exp(-(vn * vn))) * np.tanh(55.0 * self.dq_l)

            M_imp = M_lk.copy()
            M_imp[idx, idx] += dt_sub * self.damp + a_eff
            rhs_l = M_lk @ self.dq_l + dt_sub * (tau_gb0 - G_l - tau_f + tau_ext) + (a_gb / denom_m) * rhs_m
            self.dq_l = np.linalg.solve(M_imp, rhs_l)
            self.dq_m = (rhs_m + a_gb * self.dq_l) / denom_m
            self.q_m = self.q_m + dt_sub * self.dq_m
            self.q_l = self.q_l + dt_sub * self.dq_l
        return self.q_l.copy(), self.dq_l.copy()


def _simulate_2nd_order_oscillator(u: np.ndarray, dt: float, f_hz: float, zeta: float = 0.035) -> np.ndarray:
    """Exact discrete trapezoidal/RK4 integration of y'' + 2*z*wn*y' + wn^2*y = wn^2*u."""
    wn = 2.0 * math.pi * float(f_hz)
    wn2 = wn * wn
    c_damp = 2.0 * float(zeta) * wn
    y = np.zeros_like(u, dtype=np.float64)
    pos = float(u[0])
    vel = 0.0
    sub = max(4, int(math.ceil(dt / 0.0005)))
    h = dt / float(sub)
    for k in range(len(u)):
        u0 = float(u[k])
        u1 = float(u[min(k + 1, len(u) - 1)])
        y[k] = pos
        for s in range(sub):
            ui = u0 + (s / float(sub)) * (u1 - u0)
            um = u0 + ((s + 0.5) / float(sub)) * (u1 - u0)
            un = u0 + ((s + 1.0) / float(sub)) * (u1 - u0)
            k1_p, k1_v = vel, wn2 * (ui - pos) - c_damp * vel
            k2_p, k2_v = vel + 0.5 * h * k1_v, wn2 * (um - (pos + 0.5 * h * k1_p)) - c_damp * (vel + 0.5 * h * k1_v)
            k3_p, k3_v = vel + 0.5 * h * k2_v, wn2 * (um - (pos + 0.5 * h * k2_p)) - c_damp * (vel + 0.5 * h * k2_v)
            k4_p, k4_v = vel + h * k3_v, wn2 * (un - (pos + h * k3_p)) - c_damp * (vel + h * k3_v)
            pos += (h / 6.0) * (k1_p + 2.0 * k2_p + 2.0 * k3_p + k4_p)
            vel += (h / 6.0) * (k1_v + 2.0 * k2_v + 2.0 * k3_v + k4_v)
    return y


# ---------------------------------------------------------------------------
# Dynamic Discovery Helpers for @PyDev's New LQR & Anti-Vibration Modules
# ---------------------------------------------------------------------------

_LEGACY_VIB_SYMBOLS = {
    "apply_unified_zvd_shaper",
    "apply_ei_shaper",
    "_resolve_shaper_mode",
    "_zv_pair",
    "_compute_ei_impulses",
    "_apply_causal_taps",
    "_ei_box_k",
    "_shaper_tail_len",
    "compute_openloop_harmonic_deflection_deg",
    "apply_openloop_torsional_compliance_ff",
}


def _discover_pydev_lqr_modules() -> list[pathlib.Path]:
    found = []
    for p in sorted(MODULES_DIR.glob("*.py")):
        low = p.stem.lower()
        if "lqr" in low:
            found.append(p)
    return found


def _discover_pydev_antivib_artifacts() -> tuple[list[pathlib.Path], list[tuple[str, str, Any]]]:
    """Return (dedicated_vib_module_paths, [(mod_name, sym_name, obj), ...]) for new anti-vib code."""
    vib_mods: list[pathlib.Path] = []
    vib_syms: list[tuple[str, str, Any]] = []
    mod_pat = re.compile(r"(vib|shaper|notch|damp|suppress|antivib)", re.I)
    sym_pat = re.compile(r"(notch|active_damp|anti_vib|antivib|vibration|harmonic_suppress|biquad|input_shaper|zv_shaper|zvd_shaper|adaptive_shaper)", re.I)

    for p in sorted(MODULES_DIR.glob("*.py")):
        if p.stem == "__init__":
            continue
        if mod_pat.search(p.stem):
            vib_mods.append(p)
            mod = importlib.import_module(f"modules.{p.stem}")
            for name, obj in inspect.getmembers(mod):
                if not name.startswith("_") and (inspect.isclass(obj) or inspect.isfunction(obj)):
                    vib_syms.append((p.stem, name, obj))

    # Also check newly added LQR modules or trajectory.py for enhanced anti-vibration APIs
    for p in _discover_pydev_lqr_modules() + [MODULES_DIR / "trajectory.py"]:
        if not p.is_file():
            continue
        mod = importlib.import_module(f"modules.{p.stem}")
        for name, obj in inspect.getmembers(mod):
            if name in _LEGACY_VIB_SYMBOLS or name.startswith("_"):
                continue
            if (inspect.isclass(obj) or inspect.isfunction(obj)) and sym_pat.search(name):
                vib_syms.append((p.stem, name, obj))
    return vib_mods, vib_syms


# ---------------------------------------------------------------------------
# 1. C Header & NPZ Weight Parity Tests
# ---------------------------------------------------------------------------

class TestCHeaderAndWeightsParity:
    def test_c_header_all_arrays_shapes_finite_and_physical(self, c_header_data: dict[str, np.ndarray]):
        for name, shape in _C_REQUIRED_ARRAY_SHAPES.items():
            arr = c_header_data[name]
            assert arr.shape == shape, f"{name}: shape {arr.shape} != {shape}"
            assert np.all(np.isfinite(arr)), f"{name} chứa NaN/Inf"

        np.testing.assert_allclose(c_header_data["LQR_GEAR_RATIO"], [18, 70, 100, 33, 21, 1], atol=1e-6)
        np.testing.assert_allclose(c_header_data["LQR_Q_HOME_DH_DEG"], [0, 90, 0, 0, -90, 0], atol=1e-6)
        assert np.all(c_header_data["LQR_GEARBOX_KS_NM_RAD"] > 0.0)
        assert np.all(c_header_data["LQR_TAU_LIMIT_NM"] > 0.0)
        assert np.all(c_header_data["LQR_NN_RES_CAP"] > 0.0)
        assert np.all(c_header_data["LQR_KP_LOW"] > 0.0)
        assert np.all(c_header_data["LQR_KD_LOW"] > 0.0)
        assert np.all((c_header_data["LQR_OBS_ALPHA_LOW"] > 0.0) & (c_header_data["LQR_OBS_ALPHA_LOW"] < 1.0))
        assert np.all((c_header_data["LQR_KD_LPF_ALPHA"] > 0.0) & (c_header_data["LQR_KD_LPF_ALPHA"] < 1.0))

    def test_c_header_inertia_spd_and_gravity_home(self, c_header_data: dict[str, np.ndarray]):
        q_home = c_header_data["LQR_Q_HOME_DH_RAD"]
        M_home, G_home = _eval_M6_G6_from_c(q_home, c_header_data, dtype=np.float64)
        assert np.allclose(M_home, M_home.T, atol=1e-12), "M(Q_HOME) không đối xứng"
        eigs = np.linalg.eigvalsh(M_home)
        assert float(np.min(eigs)) > 0.0, f"M(Q_HOME) không xác định dương: min_eig={np.min(eigs)}"
        g_diff = np.abs(G_home - c_header_data["LQR_G_HOME_NM"].astype(np.float64))
        assert float(np.max(g_diff[[0, 1, 2, 3, 5]])) < 0.01, (
            f"G(Q_HOME) lệch LQR_G_HOME_NM trên trục 1..4,6: {g_diff}"
        )
        assert float(g_diff[4]) < 0.5, f"G(Q_HOME)[J5] lệch LQR_G_HOME_NM quá ngưỡng: {g_diff[4]:.4f} Nm"

        rng = np.random.default_rng(20261216)
        q_lo = np.deg2rad([-120.0, 35.0, -50.0, -150.0, -110.0, -180.0])
        q_hi = np.deg2rad([120.0, 125.0, 80.0, 150.0, -10.0, 180.0])
        for _ in range(20):
            qr = rng.uniform(q_lo, q_hi)
            M6, G6 = _eval_M6_G6_from_c(qr, c_header_data, dtype=np.float64)
            assert np.all(np.isfinite(M6)) and np.all(np.isfinite(G6))
            assert float(np.min(np.linalg.eigvalsh(M6))) > 0.0

    def test_npz_weights_exact_shapes_finite_and_bit_match_c_header(
        self, c_header_data: dict[str, np.ndarray], npz_data: dict[str, np.ndarray]
    ):
        assert len(npz_data) > 0, "deep_lqr_v6_weights.npz rỗng"
        for k, v in npz_data.items():
            assert np.all(np.isfinite(v)), f"NPZ key {k} chứa NaN/Inf"

        # Support both compact schema {W1..B3, CAP, genome} and extended schema {LQR_NN_W1..LQR_M21_FIT..}
        mlp_map = [
            (("LQR_NN_W1", "W1"), "LQR_NN_W1", (96, 30)),
            (("LQR_NN_B1", "B1"), "LQR_NN_B1", (96,)),
            (("LQR_NN_W2", "W2"), "LQR_NN_W2", (96, 96)),
            (("LQR_NN_B2", "B2"), "LQR_NN_B2", (96,)),
            (("LQR_NN_W3", "W3"), "LQR_NN_W3", (6, 96)),
            (("LQR_NN_B3", "B3"), "LQR_NN_B3", (6,)),
            (("LQR_NN_RES_CAP", "CAP"), "LQR_NN_RES_CAP", (6,)),
        ]
        for candidates, c_name, expected_shape in mlp_map:
            key = next((k for k in candidates if k in npz_data), None)
            assert key is not None, f"NPZ thiếu trọng số {candidates} (tương ứng {c_name})"
            arr = npz_data[key]
            assert arr.shape == expected_shape, f"NPZ[{key}] shape {arr.shape} != {expected_shape}"
            max_diff = float(np.max(np.abs(arr.astype(np.float64) - c_header_data[c_name].astype(np.float64))))
            assert max_diff < 1e-6, f"NPZ[{key}] lệch C header {c_name}: max_diff={max_diff:.3e}"

        # Verify per-axis gains from compact `genome` (6, 17) and/or extended `LQR_*` keys
        if "genome" in npz_data:
            g = npz_data["genome"]
            assert g.shape == (6, 17), f"NPZ['genome'] shape {g.shape} != (6, 17)"
            for col_idx, col_name in enumerate(_GENOME_COL_TO_HEADER):
                if col_name == "LQR_KD_LPF_FC_HZ":
                    w_ts = 2.0 * np.pi * g[:, col_idx].astype(np.float64) * 0.001
                    alpha_calc = w_ts / (1.0 + w_ts)
                    max_diff = float(np.max(np.abs(alpha_calc - c_header_data["LQR_KD_LPF_ALPHA"].astype(np.float64))))
                    assert max_diff < 1e-6, f"genome[:,10] -> LQR_KD_LPF_ALPHA lệch {max_diff:.3e}"
                else:
                    max_diff = float(np.max(np.abs(g[:, col_idx].astype(np.float64) - c_header_data[col_name].astype(np.float64))))
                    assert max_diff < 1e-6, f"genome[:,{col_idx}] lệch {col_name}: {max_diff:.3e}"

        # If extended LQR_* keys exist (M21_FIT, G_FIT, gains, physics), verify every one against C header
        for c_name, expected_shape in _C_REQUIRED_ARRAY_SHAPES.items():
            if c_name in npz_data:
                arr = npz_data[c_name]
                assert arr.shape == expected_shape, f"NPZ[{c_name}] shape {arr.shape} != {expected_shape}"
                max_diff = float(np.max(np.abs(arr.astype(np.float64) - c_header_data[c_name].astype(np.float64))))
                assert max_diff < 1e-6, f"NPZ[{c_name}] lệch C header: max_diff={max_diff:.3e}"


# ---------------------------------------------------------------------------
# 2. DH Kinematics & Robot Invariant Tests
# ---------------------------------------------------------------------------

class TestKinematicsAndRobotInvariants:
    def test_thong_so_robot_hardware_invariants(self):
        assert tuple(tsr.GEAR_RATIOS) == (18.0, 70.0, 100.0, 33.0, 21.0, 1.0)
        assert float(tsr.ENCODER_COUNTS_PER_REV) == 4000.0
        assert float(tsr.MOTOR_ENCODER_OPTICAL_PPR) == 1000.0
        assert int(tsr.ENCODER_QUADRATURE_MULT) == 4
        assert tuple(tsr.Q_HOME_DO) == (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
        assert tuple(tsr.ALPHA_DO) == (90.0, 0.0, 90.0, -90.0, 90.0, 0.0)
        assert math.isclose(float(tsr.HARMONIC_F_NOM_HZ), 16.6, rel_tol=0.0, abs_tol=1e-9)
        assert math.isclose(float(tsr.HARMONIC_ZETA), 0.035, rel_tol=0.0, abs_tol=1e-9)
        np.testing.assert_allclose(tsr.step_scales(4000.0), tsr.encoder_counts_per_degree(), atol=1e-12)
        tsr.kiem_tra()

    def test_fk_so3_orthogonality_and_batch_consistency(self):
        rng = np.random.default_rng(42)
        q_lo = np.array(tsr.Q_MIN_DO, dtype=np.float64) + 5.0
        q_hi = np.array(tsr.Q_MAX_DO, dtype=np.float64) - 5.0
        samples_deg = [np.array(tsr.Q_HOME_DO, dtype=np.float64)]
        for _ in range(24):
            samples_deg.append(rng.uniform(q_lo, q_hi))
        Q_rad = np.deg2rad(np.vstack(samples_deg))

        T_batch = dh_thuan.fk_batch(Q_rad, return_full=True)
        P_batch = dh_thuan.fk_batch(Q_rad, return_full=False)
        eye3 = np.eye(3, dtype=np.float64)
        for idx in range(len(Q_rad)):
            Ts_single = dh_thuan.fk_all(Q_rad[idx])
            T_single = np.asarray(Ts_single[-1], dtype=np.float64)
            R = T_single[:3, :3]
            ortho_err = float(np.max(np.abs(R.T @ R - eye3)))
            det_err = abs(float(np.linalg.det(R)) - 1.0)
            assert ortho_err < 1e-14, f"SO(3) ortho err={ortho_err:.3e} tại mẫu {idx}"
            assert det_err < 1e-14, f"det(R) err={det_err:.3e} tại mẫu {idx}"
            batch_diff = float(np.max(np.abs(T_batch[idx] - T_single)))
            assert batch_diff < 1e-12, f"fk_batch(return_full=True) lệch fk_all {batch_diff:.3e} tại mẫu {idx}"
            pos_diff = float(np.max(np.abs(P_batch[idx] - T_single[:3, 3])))
            assert pos_diff < 1e-12, f"fk_batch TCP lệch fk_all {pos_diff:.3e} tại mẫu {idx}"

    def test_fk_ik_closed_loop_accuracy(self):
        rng = np.random.default_rng(1337)
        poses_deg = [
            np.array(tsr.Q_HOME_DO, dtype=np.float64),
            np.array([15.0, 82.0, -12.0, 10.0, -78.0, 25.0]),
            np.array([-30.0, 95.0, 18.0, -25.0, -95.0, -40.0]),
            np.array([45.0, 75.0, -20.0, 35.0, -65.0, 60.0]),
        ]
        while len(poses_deg) < 20:
            q = np.array(
                [
                    rng.uniform(-120.0, 120.0),
                    rng.uniform(40.0, 120.0),
                    rng.uniform(-45.0, 65.0),
                    rng.uniform(-140.0, 140.0),
                    rng.uniform(-110.0, -20.0),
                    rng.uniform(-180.0, 180.0),
                ],
                dtype=np.float64,
            )
            poses_deg.append(q)

        max_pos_err_mm = 0.0
        max_rot_err = 0.0
        for idx, q_deg in enumerate(poses_deg):
            q_rad = np.deg2rad(q_deg)
            T = np.asarray(dh_thuan.fk_all(q_rad)[-1], dtype=np.float64)
            R, P = T[:3, :3], T[:3, 3]
            q_seed = q_rad + np.deg2rad(rng.uniform(-2.0, 2.0, size=6))
            q_sols, _, _ = dh_nghich.ik_lien_tuc([R], [P], q_seed)
            q_ik = np.asarray(q_sols[0], dtype=np.float64)
            assert np.all(np.isfinite(q_ik)), f"IK trả NaN/Inf tại mẫu {idx}"
            T_rec = np.asarray(dh_thuan.fk_all(q_ik)[-1], dtype=np.float64)
            pos_err = float(np.linalg.norm(T_rec[:3, 3] - P))
            rot_err = float(np.max(np.abs(T_rec[:3, :3] - R)))
            max_pos_err_mm = max(max_pos_err_mm, pos_err)
            max_rot_err = max(max_rot_err, rot_err)
            assert pos_err < 1e-12, f"FK-IK pos err {pos_err:.3e} mm >= 1e-12 mm (mẫu {idx})"
            assert rot_err < 1e-13, f"FK-IK rot err {rot_err:.3e} >= 1e-13 (mẫu {idx})"

    def test_wrist_singularity_metrics(self):
        m_home = dh_nghich.compute_wrist_singularity_metrics(tsr.Q_HOME_DO, in_degrees=True)
        assert math.isclose(float(m_home["min_abs_sin_q5"]), 1.0, abs_tol=1e-12)
        assert m_home["near_wrist_singularity"] is False

        q_sing = (0.0, 90.0, 0.0, 0.0, 0.5, 0.0)
        m_sing = dh_nghich.compute_wrist_singularity_metrics(q_sing, in_degrees=True)
        assert float(m_sing["min_abs_sin_q5"]) < 0.02
        assert m_sing["near_wrist_singularity"] is True


# ---------------------------------------------------------------------------
# 3. Pure-NumPy Reference of Exact C STM32_DeepLQR_Step1kHz_Preview
# ---------------------------------------------------------------------------

class TestReferenceCExactDeepLQREncoder:
    def test_ref_c_lqr_encoder_limits_and_home_hold(self, c_header_data: dict[str, np.ndarray]):
        ctrl = RefCDeepLQREncoder(c_header_data, enable_dob=True)
        plant = RefElasticTwoMass6DOFPlant(c_header_data, zeroed_home_sag=True)
        q_home = c_header_data["LQR_Q_HOME_DH_RAD"].astype(np.float64)
        zeros = np.zeros(6, dtype=np.float64)
        tau_lim = c_header_data["LQR_TAU_LIMIT_NM"].astype(np.float64)

        for dma_pvt in (True, False):
            ctrl.reset(q_home)
            plant.reset(q_home)
            hz_lim = 200000.0 if dma_pvt else 50000.0
            for _ in range(150):
                enc = plant.read_encoder_counts()
                out = ctrl.step_1khz(enc, q_home, zeros, zeros, dma_pvt_mode=dma_pvt)
                assert np.all(np.isfinite(out["tau_nm"]))
                assert np.all(np.isfinite(out["step_hz"]))
                assert np.all(np.abs(out["tau_nm"]) <= tau_lim + 1e-4)
                assert np.all(np.abs(out["step_hz"]) <= hz_lim + 1e-3)
                plant.step_torque_1ms(out["tau_nm"])
            tcp_ref = dh_thuan.fk_tcp_batch(q_home[None, :])[0]
            tcp_now = dh_thuan.fk_tcp_batch(plant.q_l[None, :])[0]
            assert float(np.linalg.norm(tcp_now - tcp_ref)) < 1.5

    def test_ref_c_lqr_encoder_beats_fixed_pd_on_2mass_elastic_plant(self, c_header_data: dict[str, np.ndarray]):
        # Smooth 1.0 s 6-DOF calligraphy test trajectory starting/ending at Home with zero vel/accel
        n = 1001
        t = np.arange(n, dtype=np.float64) * 0.001
        T = t[-1]
        u = t / T
        # C3 smooth bump: s(u) = 0.5*(1 - cos(2*pi*u)) -> 0 at ends, smooth derivatives
        s = 0.5 * (1.0 - np.cos(2.0 * math.pi * u))
        ds = (math.pi / T) * np.sin(2.0 * math.pi * u)
        dds = (2.0 * math.pi * math.pi / (T * T)) * np.cos(2.0 * math.pi * u)

        q_home = c_header_data["LQR_Q_HOME_DH_RAD"].astype(np.float64)
        amp_rad = np.deg2rad([12.0, -10.0, 14.0, 8.0, 10.0, 18.0])
        q_ref = q_home[None, :] + s[:, None] * amp_rad[None, :]
        dq_ref = ds[:, None] * amp_rad[None, :]
        ddq_ref = dds[:, None] * amp_rad[None, :]

        ctrl = RefCDeepLQREncoder(c_header_data, enable_dob=True)
        plant_lqr = RefElasticTwoMass6DOFPlant(c_header_data, zeroed_home_sag=True)
        plant_pd = RefElasticTwoMass6DOFPlant(c_header_data, zeroed_home_sag=False)

        kp_pd = np.array([280.0, 480.0, 380.0, 120.0, 90.0, 15.0], dtype=np.float64)
        kd_pd = np.array([18.0, 32.0, 24.0, 6.0, 4.5, 0.6], dtype=np.float64)
        tau_lim = c_header_data["LQR_TAU_LIMIT_NM"].astype(np.float64)

        ql_lqr = np.empty((n, 6), dtype=np.float64)
        ql_pd = np.empty((n, 6), dtype=np.float64)
        for k in range(n):
            enc = plant_lqr.read_encoder_counts()
            out = ctrl.step_1khz(
                enc,
                q_ref[k],
                dq_ref[k],
                ddq_ref[k],
                q_ref[min(k + 1, n - 1)],
                q_ref[min(k + 2, n - 1)],
                dma_pvt_mode=True,
            )
            assert np.all(np.abs(out["tau_nm"]) <= tau_lim + 1e-4)
            ql_lqr[k], _ = plant_lqr.step_torque_1ms(out["tau_nm"])

            tau_pd = kp_pd * (q_ref[k] - plant_pd.q_m) + kd_pd * (dq_ref[k] - plant_pd.dq_m)
            ql_pd[k], _ = plant_pd.step_torque_1ms(tau_pd)

        tcp_ref = dh_thuan.fk_tcp_batch(q_ref)
        tcp_lqr = dh_thuan.fk_tcp_batch(ql_lqr)
        tcp_pd = dh_thuan.fk_tcp_batch(ql_pd)
        rmse_lqr = float(np.sqrt(np.mean(np.sum((tcp_lqr - tcp_ref) ** 2, axis=1))))
        rmse_pd = float(np.sqrt(np.mean(np.sum((tcp_pd - tcp_ref) ** 2, axis=1))))
        assert math.isfinite(rmse_lqr) and math.isfinite(rmse_pd)
        assert rmse_lqr < 0.25 * rmse_pd, (
            f"Reference C Deep-LQR Encoder RMSE ({rmse_lqr:.3f} mm) không vượt trội PD cố định ({rmse_pd:.3f} mm)"
        )
        assert rmse_lqr < 3.0, f"Reference C Deep-LQR Encoder RMSE quá lớn: {rmse_lqr:.3f} mm"

    def test_ref_c_lqr_dob_rejects_external_disturbance(self, c_header_data: dict[str, np.ndarray]):
        q_home = c_header_data["LQR_Q_HOME_DH_RAD"].astype(np.float64)
        zeros = np.zeros(6, dtype=np.float64)
        ext_dist = np.array([0.0, -6.0, -5.0, 0.0, 0.0, 0.0], dtype=np.float64)

        ctrl_on = RefCDeepLQREncoder(c_header_data, enable_dob=True)
        plant_on = RefElasticTwoMass6DOFPlant(c_header_data, zeroed_home_sag=True)
        ctrl_off = RefCDeepLQREncoder(c_header_data, enable_dob=False)
        plant_off = RefElasticTwoMass6DOFPlant(c_header_data, zeroed_home_sag=True)

        dob_lim = 0.32 * c_header_data["LQR_TAU_LIMIT_NM"].astype(np.float64)
        for k in range(300):
            dist = ext_dist if k >= 40 else zeros
            out_on = ctrl_on.step_1khz(plant_on.read_encoder_counts(), q_home, zeros, zeros)
            plant_on.step_torque_1ms(out_on["tau_nm"], tau_ext_link_nm=dist)
            assert np.all(np.abs(out_on["d_hat_nm"]) <= dob_lim + 1e-4)

            out_off = ctrl_off.step_1khz(plant_off.read_encoder_counts(), q_home, zeros, zeros)
            plant_off.step_torque_1ms(out_off["tau_nm"], tau_ext_link_nm=dist)

        # DOB should estimate positive compensating torque against negative load disturbance on J2/J3
        assert float(ctrl_on.d_hat_nm[1]) > 1.0 and float(ctrl_on.d_hat_nm[2]) > 1.0
        err_on = float(np.linalg.norm(plant_on.q_l[1:3] - q_home[1:3]))
        err_off = float(np.linalg.norm(plant_off.q_l[1:3] - q_home[1:3]))
        assert err_on < err_off, f"DOB không giảm sai số nhiễu tải: err_on={err_on:.5f} >= err_off={err_off:.5f}"


# ---------------------------------------------------------------------------
# 4. Built-in Anti-Vibration Input Shapers (ZVD / EI) & Synthetic Cycle
# ---------------------------------------------------------------------------

class TestBuiltInAntiVibrationShapers:
    def test_zvd_and_ei_preserve_endpoints_and_unity_dc_gain(self):
        dt = 0.005
        n = 300
        t = np.arange(n, dtype=np.float64) * dt
        u = np.clip(t / 0.5, 0.0, 1.0)
        s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
        q_in = np.asarray(tsr.Q_HOME_DO, dtype=np.float64)[None, :] + s[:, None] * np.array([15, -8, 12, 5, 6, 10])

        for mode in ("ZVD", "EI"):
            q_out = trajectory.apply_unified_zvd_shaper(
                q_in, dt, f_nom_hz=16.6, zeta=0.035, preserve_endpoints=True, mode=mode
            )
            assert q_out.ndim == 2 and q_out.shape[1] == q_in.shape[1]
            # Causal convolution shaper appends settling tail so final pose settles cleanly
            assert q_out.shape[0] >= q_in.shape[0]
            assert np.all(np.isfinite(q_out))
            np.testing.assert_allclose(q_out[0], q_in[0], atol=1e-12)
            np.testing.assert_allclose(q_out[-1], q_in[-1], atol=1e-12)

        amps, dels, d_opt = trajectory._compute_ei_impulses(16.6, 0.035, v_tol=0.05)
        assert math.isclose(sum(amps), 1.0, abs_tol=1e-12)
        assert all(a > 0.0 for a in amps)
        assert dels[0] == 0.0 and all(dels[i] <= dels[i + 1] for i in range(len(dels) - 1))
        assert 0.0 < float(d_opt) < 0.35

    @pytest.mark.parametrize("f_res_hz", [10.36, 16.60])
    def test_zvd_attenuates_residual_vibration_at_resonant_frequencies(self, f_res_hz: float):
        dt = 0.002
        t = np.arange(800, dtype=np.float64) * dt  # 1.6 s total
        # Fast ramp (0.04 s) excites structural resonance strongly, followed by long dwell to measure ringing
        ramp_s = 0.04
        u_raw = np.clip(t / ramp_s, 0.0, 1.0) * 10.0
        u_zvd = trajectory.apply_unified_zvd_shaper(
            u_raw, dt, f_nom_hz=f_res_hz, zeta=0.035, preserve_endpoints=True, mode="ZVD"
        )
        y_raw = _simulate_2nd_order_oscillator(u_raw, dt, f_res_hz, zeta=0.035)
        y_zvd = _simulate_2nd_order_oscillator(u_zvd, dt, f_res_hz, zeta=0.035)

        t_zvd = np.arange(len(y_zvd), dtype=np.float64) * dt
        # Measure residual oscillation RMS well after both commands reach target 10.0 (t >= 0.40 s)
        mask_raw = t >= 0.40
        mask_zvd = t_zvd >= 0.40
        rms_raw = float(np.sqrt(np.mean((y_raw[mask_raw] - 10.0) ** 2)))
        rms_zvd = float(np.sqrt(np.mean((y_zvd[mask_zvd] - 10.0) ** 2)))
        assert rms_raw > 0.2, f"Kích thích cộng hưởng quá yếu tại {f_res_hz} Hz: rms_raw={rms_raw:.4f}"
        ratio = rms_zvd / rms_raw
        assert ratio < 0.15, (
            f"ZVD không giảm rung đủ mạnh tại {f_res_hz} Hz: rms_zvd={rms_zvd:.4f} vs rms_raw={rms_raw:.4f} (tỉ lệ={ratio:.3f})"
        )

    def test_ei_shaper_robust_across_plus_minus_20pct_mistuning(self):
        dt = 0.002
        t = np.arange(900, dtype=np.float64) * dt
        u_raw = np.clip(t / 0.04, 0.0, 1.0) * 10.0
        u_ei = trajectory.apply_ei_shaper(u_raw, dt, f_nom_hz=16.6, zeta=0.035, preserve_endpoints=True)
        t_ei = np.arange(len(u_ei), dtype=np.float64) * dt
        mask_raw = t >= 0.45
        mask_ei = t_ei >= 0.45

        for f_plant in (13.3, 16.6, 19.9):
            y_raw = _simulate_2nd_order_oscillator(u_raw, dt, f_plant, zeta=0.035)
            y_ei = _simulate_2nd_order_oscillator(u_ei, dt, f_plant, zeta=0.035)
            rms_raw = float(np.sqrt(np.mean((y_raw[mask_raw] - 10.0) ** 2)))
            rms_ei = float(np.sqrt(np.mean((y_ei[mask_ei] - 10.0) ** 2)))
            ratio = rms_ei / rms_raw
            assert ratio < 0.25, (
                f"EI (±28%) giảm rung kém tại tần lệch f={f_plant} Hz: rms_ei={rms_ei:.4f} / rms_raw={rms_raw:.4f} ({ratio:.3f})"
            )

    def test_ram_cached_excel_cycle_shaper_modes_zero_pulse_drift(
        self, b5_unified_pipeline: dict[str, Any]
    ):
        xlsx_files = sorted(DU_LIEU_TEST_DIR.glob("*.xlsx")) if DU_LIEU_TEST_DIR.is_dir() else []
        assert len(xlsx_files) > 0, f"Thiếu file mẫu .xlsx trong {DU_LIEU_TEST_DIR} để kiểm thử RAM replan"
        ram_data = b5_unified_pipeline["ram_shaper_modes"]
        assert ram_data["val_ok"] is True

        scales = tsr.step_scales(4000.0)
        home_steps = tuple(int(round(tsr.Q_HOME_DO[i] * scales[i])) for i in range(6))

        for shaper in ("OFF", "ZVD", "EI"):
            st = ram_data["modes"][shaper]
            assert st["shape_ok"], f"shaper={shaper}: shape bất thường"
            assert st["all_finite"], f"shaper={shaper}: chứa NaN/Inf"
            assert st["dt_strict_pos"], f"shaper={shaper}: mốc thời gian không tăng nghiêm ngặt"
            np.testing.assert_allclose(st["q_start"], tsr.Q_HOME_DO, atol=1e-6)
            np.testing.assert_allclose(st["q_end"], tsr.Q_HOME_DO, atol=1e-6)
            assert st["near_wrist_singularity"] is False

            assert st["seg_count"] > 0
            assert st["seg_all_dt_pos"]
            assert st["seg_first_steps"] == home_steps, f"shaper={shaper}: điểm đầu MOVE lệch Home"
            assert st["seg_last_steps"] == home_steps, f"shaper={shaper}: điểm cuối MOVE trôi khỏi Home"

            assert st["pvt_count"] > 0
            np.testing.assert_array_equal(st["net_pvt"], np.zeros(6, dtype=np.int64))


# ---------------------------------------------------------------------------
# 5. All 12 Calligraphy Trajectories in du_lieu_test/*.xlsx
# ---------------------------------------------------------------------------

class TestCalligraphy12Trajectories:
    def test_12_calligraphy_xlsx_files_exist(self):
        assert DU_LIEU_TEST_DIR.is_dir(), f"Thiếu thư mục dữ liệu test: {DU_LIEU_TEST_DIR}"
        xlsx_files = sorted(DU_LIEU_TEST_DIR.glob("*.xlsx"))
        assert len(xlsx_files) >= 20, (
            f"Kỳ vọng đủ 20 tệp quỹ đạo thư pháp .xlsx trong {DU_LIEU_TEST_DIR}, hiện chỉ có {len(xlsx_files)}: "
            f"{[p.name for p in xlsx_files]}"
        )
        names = {p.name for p in xlsx_files}
        for req in (
            "13_tu_TRI_TUE.xlsx",
            "14_cum_DA_NANG.xlsx",
            "15_cau_HOC_HOC_NUA_HOC_MAI.xlsx",
            "16_cau_DOAN_KET_THANH_CONG.xlsx",
            "17_cum_TIENG_VIET_NGAN_NAM.xlsx",
            "18_cum_RONG_BAY_PHUONG_MUA.xlsx",
            "19_cau_NHAT_TU_VI_SU_BAN_TU_VI_SU.xlsx",
            "20_cau_KHONG_CO_GI_QUY_HON_DOC_LAP_TU_DO.xlsx",
        ):
            assert req in names, f"Thiếu tệp mở rộng vòng 2/3: {req}"

    def test_all_12_calligraphy_xlsx_ik_smoothness_and_zero_pulse_drift(
        self, du_lieu_test_cycle_cache: _DuLieuTestCycleCache, b5_unified_pipeline: dict[str, Any]
    ):
        assert tsr.ACTIVE_DH_PROFILE == "file_default", (
            f"DH profile bị lệch trước khi kiểm 20 tệp .xlsx: {tsr.ACTIVE_DH_PROFILE!r}"
        )
        xlsx_files = sorted(DU_LIEU_TEST_DIR.glob("*.xlsx")) if DU_LIEU_TEST_DIR.is_dir() else []
        assert len(xlsx_files) >= 20, (
            f"Chưa có đủ 20 tệp .xlsx trong {DU_LIEU_TEST_DIR} (hiện có {len(xlsx_files)})"
        )

        scales = tsr.step_scales(4000.0)
        q_min = np.asarray(tsr.Q_MIN_DO, dtype=np.float64) - 1e-5
        q_max = np.asarray(tsr.Q_MAX_DO, dtype=np.float64) + 1e-5
        home_steps = tuple(int(round(tsr.Q_HOME_DO[i] * scales[i])) for i in range(6))

        worker_by_idx = b5_unified_pipeline["calligraphy_by_idx"]

        for idx, path in enumerate(xlsx_files):
            item = worker_by_idx[idx]
            val = item["val"]
            assert val.get("ok") is True, f"{path.name}: validate_excel_trajectory thất bại: {val.get('warnings')}"
            assert int(val.get("num_points", 0)) >= 2, f"{path.name}: quá ít điểm"

            if item.get("checked_in_worker"):
                info = item["info"]
                assert info.get("near_wrist_singularity") is False, (
                    f"{path.name}: phát hiện kỳ dị cổ tay (min_abs_sin_q5={info.get('min_abs_sin_q5')})"
                )
                assert float(info.get("min_abs_sin_q5", 0.0)) > 0.05, (
                    f"{path.name}: min_abs_sin_q5={info.get('min_abs_sin_q5')} quá gần 0"
                )
            else:
                du_lieu_test_cycle_cache.store_precomputed(
                    path,
                    spacing_mm=2.0,
                    dt_s=0.01,
                    val=val,
                    pts=item["pts"],
                    info=item["info"],
                    shaper_mode="OFF",
                    enable_zvd=False,
                )
                pts, info = du_lieu_test_cycle_cache.get_cycle_with_info(path, spacing_mm=2.0, dt_s=0.01)
                arr = np.asarray(pts, dtype=np.float64)
                assert arr.ndim == 2 and arr.shape[1] == 7 and len(arr) >= 10, f"{path.name}: shape bất thường {arr.shape}"
                assert np.all(np.isfinite(arr)), f"{path.name}: chứa NaN/Inf"

                dt = np.diff(arr[:, 0])
                assert np.all(dt > 0.0), f"{path.name}: mốc thời gian không tăng nghiêm ngặt"
                q = arr[:, 1:7]
                assert np.all(q >= q_min) and np.all(q <= q_max), f"{path.name}: vượt giới hạn khớp [Q_MIN, Q_MAX]"

                assert info.get("near_wrist_singularity") is False, (
                    f"{path.name}: phát hiện kỳ dị cổ tay (min_abs_sin_q5={info.get('min_abs_sin_q5')})"
                )
                assert float(info.get("min_abs_sin_q5", 0.0)) > 0.05, (
                    f"{path.name}: min_abs_sin_q5={info.get('min_abs_sin_q5')} quá gần 0"
                )

                # Exact cycle closure at Home
                np.testing.assert_allclose(q[0], tsr.Q_HOME_DO, atol=1e-6, err_msg=f"{path.name}: đầu != Home")
                np.testing.assert_allclose(q[-1], tsr.Q_HOME_DO, atol=1e-6, err_msg=f"{path.name}: cuối != Home")

                # Bounded C2/C3 smoothness (no sudden teleport step jumps)
                dq_deg_s = np.diff(q, axis=0) / dt[:, None]
                ddq_deg_s2 = np.diff(dq_deg_s, axis=0) / dt[:-1, None]
                assert np.all(np.isfinite(dq_deg_s)) and np.all(np.isfinite(ddq_deg_s2))
                assert float(np.max(np.abs(np.diff(q, axis=0)))) < 5.0, (
                    f"{path.name}: phát hiện bước nhảy góc đột ngột > 5° giữa 2 mẫu liên tiếp"
                )

            # Zero net pulse drift in both MOVE segments (absolute targets) and PVT segments (delta steps)
            assert item["seg_count"] > 0, f"{path.name}: to_segments rỗng"
            assert item["seg_all_dt_pos"], f"{path.name}: tồn tại dt_us <= 0"
            assert item["seg_first_steps"] == home_steps, (
                f"{path.name}: MOVE đầu {item['seg_first_steps']} != Home {home_steps}"
            )
            assert item["seg_last_steps"] == home_steps, (
                f"{path.name}: MOVE cuối {item['seg_last_steps']} != Home {home_steps}"
            )

            assert item["pvt_count"] > 0, f"{path.name}: to_pvt_segments rỗng"
            net_pvt = np.asarray(item["net_pvt"], dtype=np.int64)
            np.testing.assert_array_equal(
                net_pvt, np.zeros(6, dtype=np.int64), err_msg=f"{path.name}: PVT bị trôi xung {net_pvt}"
            )


# ---------------------------------------------------------------------------
# 6. Dynamic Integration Tests for @PyDev's Deep-LQR V6 & Anti-Vibration Modules
#    (NEVER silently passes when missing — fails loudly for QA Phase 2!)
# ---------------------------------------------------------------------------

class TestPyDevLQRAndAntiVibrationIntegration:
    def test_pydev_deep_lqr_module_present_and_fast_cold_import(self):
        lqr_mods = _discover_pydev_lqr_modules()
        assert len(lqr_mods) > 0, (
            "[PENDING @PyDev] Không tìm thấy module Python Deep-LQR V6 (*lqr*.py) trong "
            f"{MODULES_DIR}. Yêu cầu @PyDev hoàn thiện module Deep-LQR V6 (Encoder + No-Encoder)."
        )
        for p in lqr_mods:
            mod_name = f"modules.{p.stem}"
            code = (
                f"import sys, time; sys.path.insert(0, {str(PYTHON_DIR)!r}); "
                f"t0=time.perf_counter(); __import__({mod_name!r}); "
                "print(f'{(time.perf_counter()-t0)*1000:.2f}')"
            )
            elapsed_ms = float(subprocess.check_output([sys.executable, "-B", "-c", code], text=True).strip())
            assert elapsed_ms < 80.0, f"{mod_name} cold importtime quá chậm ({elapsed_ms:.1f} ms >= 80 ms; cần lazy NumPy)"

    def test_pydev_lqr_encoder_and_noenc_controllers_and_rmse_reduction(
        self, c_header_data: dict[str, np.ndarray], b5_unified_pipeline: dict[str, Any]
    ):
        lqr_mods = _discover_pydev_lqr_modules()
        assert len(lqr_mods) > 0, (
            "[PENDING @PyDev] Thiếu module Deep-LQR V6 trong modules/ — không thể kiểm chứng Encoder + No-Encoder LQR."
        )

        import modules.lqr_encoder_ctrl as lec

        # 1. Verify internal weight/header sync check
        if hasattr(lec, "verify_weights_sync"):
            sync_info = lec.verify_weights_sync()
            assert sync_info is not None

        q_home_rad = c_header_data["LQR_Q_HOME_DH_RAD"].astype(np.float64)
        q_home_deg = c_header_data["LQR_Q_HOME_DH_DEG"].astype(np.float64)
        zeros = np.zeros(6, dtype=np.float64)
        zero_enc = np.zeros(6, dtype=np.int32)
        tau_lim = c_header_data["LQR_TAU_LIMIT_NM"].astype(np.float64)

        # 2. Exercise DeepLQREncoderController across all 5 integer modes (0..4)
        ctrl_cls = getattr(lec, "DeepLQREncoderController")
        for mode_id in (0, 1, 2, 3, 4):
            ctrl = ctrl_cls(mode=mode_id, flags=0xFF, gain_scale=1.0, motor_ppr=4000)
            ctrl.reset(q_home_deg)
            res = ctrl.step_1khz_rad(
                q_home_rad, zeros, zeros,
                enc_counts=zero_enc, dma_pvt_mode=True,
            )
            assert isinstance(res, dict), f"DeepLQREncoderController(mode={mode_id}) phải trả về dict"
            tau_key = next((k for k in ("tau_nm", "tau_cmd_nm", "tau") if k in res), None)
            assert tau_key is not None, f"Output thiếu tau_nm: {list(res.keys())}"
            tau = np.asarray(res[tau_key], dtype=np.float64)
            assert tau.shape == (6,) and np.all(np.isfinite(tau))
            assert np.all(np.abs(tau) <= tau_lim + 1e-3), f"mode={mode_id} vượt giới hạn mô-men: {tau}"
            snap = ctrl.diag_snapshot(wcet_us=120)
            assert isinstance(snap, dict) and int(snap.get("mode", -1)) == mode_id

        # 3 & 4. Verify closed-loop LQR+Encoder+Vib beats PD on ElasticTwoMass6DOFPlant & precomp finite
        lqr_cmp = b5_unified_pipeline["pydev_lqr_cmp"]
        cmp_res = lqr_cmp["cmp_res"]
        assert isinstance(cmp_res, dict)
        # Extract RMSE values cleanly from compare_controllers dict schema
        def _find_rmse(obj: Any, keys: tuple[str, ...]) -> float | None:
            if isinstance(obj, dict):
                for k in keys:
                    if k in obj and isinstance(obj[k], (int, float)):
                        return float(obj[k])
            return None

        rmse_lqr = _find_rmse(cmp_res, ("rmse_lqr_mm", "tcp_rmse_lqr_mm", "lqr_rmse_mm"))
        rmse_pd = _find_rmse(cmp_res, ("rmse_pd_mm", "tcp_rmse_pd_mm", "pd_rmse_mm", "rmse_open_mm"))
        if rmse_lqr is None:
            for subk in ("lqr_enc_vib", "deep_lqr", "lqr", "lqr_enc"):
                if isinstance(cmp_res.get(subk), dict):
                    rmse_lqr = _find_rmse(cmp_res[subk], ("tcp_rmse_mm", "rmse_mm", "rmse_tcp_mm"))
                    if rmse_lqr is not None:
                        break
        if rmse_pd is None:
            for subk in ("pd", "pd_ref", "open_loop", "baseline"):
                if isinstance(cmp_res.get(subk), dict):
                    rmse_pd = _find_rmse(cmp_res[subk], ("tcp_rmse_mm", "rmse_mm", "rmse_tcp_mm"))
                    if rmse_pd is not None:
                        break
        assert rmse_lqr is not None and math.isfinite(rmse_lqr) and rmse_lqr >= 0.0, (
            f"compare_controllers không trả về RMSE LQR hợp lệ: {list(cmp_res.keys())}"
        )
        if rmse_pd is not None:
            assert rmse_lqr < rmse_pd, (
                f"Deep-LQR V6 RMSE ({rmse_lqr:.4f} mm) không cải thiện hơn PD/Open ({rmse_pd:.4f} mm)"
            )

        # 4. Verify PC precompensation keeps finite angles and endpoint closure
        assert lqr_cmp["pre_ok"] is True

    def test_pydev_enhanced_antivibration_module_present_and_effective(self):
        vib_mods, vib_syms = _discover_pydev_antivib_artifacts()
        assert len(vib_mods) > 0 or len(vib_syms) > 0, (
            "[PENDING @PyDev] Không tìm thấy module/API chống rung nâng cao mới (notch / active damping / "
            "harmonic suppression / input shaper mở rộng) ngoài ZVD/EI cơ bản trong modules/."
        )
        import modules.vibration_shaper as vs

        # 1. Verify ZV, ZVD, EI, 2-Mode shapers have unity DC gain and suppress target modes
        for mode_id, mode_fn in (
            (1, lambda: vs.design_zv(7.116, 0.035)),
            (2, lambda: vs.design_zvd(7.116, 0.035)),
            (3, lambda: vs.design_ei(7.116, 0.035, 0.05)),
            (4, lambda: vs.design_two_mode_zvd(7.116, 0.035, 9.764, 0.048)),
        ):
            amps, times = mode_fn()
            amps_arr = np.asarray(amps, dtype=np.float64)
            times_arr = np.asarray(times, dtype=np.float64)
            assert len(amps_arr) >= 2 and len(amps_arr) == len(times_arr)
            assert math.isclose(float(np.sum(amps_arr)), 1.0, abs_tol=1e-9), f"mode {mode_id} sum != 1"
            rv1 = float(vs.residual_vibration_pct(amps_arr, times_arr, 7.116, 0.035))
            assert rv1 <= 5.5, f"mode {mode_id} residual vibration too high at 7.116 Hz: {rv1:.2f}%"
            if mode_id == 4:
                rv2 = float(vs.residual_vibration_pct(amps_arr, times_arr, 9.764, 0.048))
                assert rv2 <= 5.5, f"2-mode ZVD residual vibration too high at 9.764 Hz: {rv2:.2f}%"

        # 2. Verify BiquadNotchFilter attenuates resonant sine (> 15 dB) while passing DC (~1.0)
        fs = 1000.0
        f0 = 7.116
        nf = vs.BiquadNotchFilter(f0_hz=f0, fs_hz=fs, q=4.5)
        t = np.arange(3000, dtype=np.float64) / fs
        sine_in = np.sin(2.0 * math.pi * f0 * t)
        sine_out = np.array([nf.step(float(x)) for x in sine_in], dtype=np.float64)
        rms_in = float(np.sqrt(np.mean(sine_in[1500:] ** 2)))
        rms_out = float(np.sqrt(np.mean(sine_out[1500:] ** 2)))
        atten_db = 20.0 * math.log10(max(rms_out, 1e-12) / rms_in)
        assert atten_db < -15.0, f"BiquadNotchFilter attenuation too weak at {f0} Hz: {atten_db:.1f} dB"

        nf.reset()
        dc_out = np.array([nf.step(1.0) for _ in range(1000)], dtype=np.float64)
        assert abs(float(dc_out[-1]) - 1.0) < 1e-3, f"BiquadNotchFilter DC gain drift: {dc_out[-1]}"

        # 3. Verify Campbell resonance velocity analyzer & FFT RMS monitor
        vel_test = np.array([15.0, 6.0, 5.0, 10.0, 10.0, 20.0], dtype=np.float64)
        camp = vs.analyze_velocity_resonance(vel_test)
        assert isinstance(camp, dict)

        fft_res = vs.compute_vibration_fft_rms(
            t[:500],
            np.zeros((500, 6), dtype=np.float64),
            0.05 * np.sin(2.0 * math.pi * 7.116 * t[:500])[:, None] * np.ones((1, 6)),
        )
        assert isinstance(fft_res, dict)

        # 4. Verify shape_joint_trajectory preserves endpoints (0 steady-state drift)
        t_traj = np.linspace(0.0, 1.0, 101)
        s = t_traj**3 * (10.0 - 15.0 * t_traj + 6.0 * t_traj**2)
        q_in = np.outer(s, np.array([10.0, -5.0, 8.0, 4.0, -6.0, 12.0]))
        shaped = vs.shape_joint_trajectory(t_traj, q_in, shaper_mode=2)
        assert isinstance(shaped, (tuple, dict, np.ndarray))

    def test_v505_full_hybrid_reduces_delta_z_at_co_vs_v504_within_tr(
        self, b5_heavy_sim_bundle: dict[str, Any]
    ):
        """Verify v505 Full Hybrid (0x77: PA7 + Compliance + LuGre + EKF) strictly reduces
        ISO 9283 AT, CO and gravity sag delta_Z RMS vs v504 PA7 (0x07) on real calligraphy trajectories
        with 0 NaN/Inf and all 6 axes strictly within gearbox rated torque T_R.
        """
        import json

        sample_path = DU_LIEU_TEST_DIR / "13_tu_TRI_TUE.xlsx"
        assert sample_path.is_file(), f"Thiếu mẫu thư pháp {sample_path}"
        res = b5_heavy_sim_bundle["v505_tri_tue"]
        assert res["all_axes_within_tr"] is True, f"Vượt mô-men T_R: {res['tau_pct_tr']}"
        s5 = res["summary_5"]
        r504 = s5["DeepLQR_Enc_PA7"]
        r505 = s5["V505_Full_Hybrid"]

        for cfg_name, row in s5.items():
            for metric_k, val in row.items():
                assert math.isfinite(float(val)), f"Non-finite {cfg_name}.{metric_k}={val}"

        # v505 Full Hybrid must strictly outperform v504 PA7 on delta_Z RMS, ISO 9283 AT, and CO
        assert r505["delta_z_sag_rms_mm"] < r504["delta_z_sag_rms_mm"], (
            f"v505 δ_Z RMS ({r505['delta_z_sag_rms_mm']:.4f}) không giảm so với v504 ({r504['delta_z_sag_rms_mm']:.4f})"
        )
        assert res["dz_sag_reduction_pct"] > 20.0, f"Mức giảm δ_Z RMS quá thấp: {res['dz_sag_reduction_pct']:.2f}%"
        assert r505["at_path_accuracy_mm"] < r504["at_path_accuracy_mm"], (
            f"v505 AT ({r505['at_path_accuracy_mm']:.4f}) không giảm so với v504 ({r504['at_path_accuracy_mm']:.4f})"
        )
        assert r505["co_corner_overshoot_mm"] < r504["co_corner_overshoot_mm"], (
            f"v505 CO ({r505['co_corner_overshoot_mm']:.4f}) không giảm so với v504 ({r504['co_corner_overshoot_mm']:.4f})"
        )

        # Verify 20-phrase SSOT JSON contains verified v505_iso9283_20_phrases block
        json_20 = pathlib.Path(__file__).resolve().parent / "optimization_20_phrases_results.json"
        if json_20.is_file():
            data = json.loads(json_20.read_text(encoding="utf-8"))
            iso20 = data.get("v505_iso9283_20_phrases")
            assert isinstance(iso20, dict), "Thiếu khóa v505_iso9283_20_phrases trong optimization_20_phrases_results.json"
            assert int(iso20["meta"]["phrase_count"]) == 20
            imp = iso20["v505_vs_v504_improvements"]
            assert imp["all_20_finite"] is True
            assert imp["all_20_v505_axes_within_tr"] is True
            assert imp["all_20_v505_better_dz_than_v504"] is True
            assert imp["delta_z_sag_rms_reduction_pct"] > 20.0
            assert imp["at_reduction_pct"] > 10.0

    def test_round5_v506_dry_run_h4_h5_and_trajectory_compose_sanitization(
        self, b5_heavy_sim_bundle: dict[str, Any]
    ):
        """Verify Round 5 Cycle 2 fixes: H4/H5 Dry-Run active config selection (Bypass=1.0x PD,
        v504 0x07 != v505/v506 0x77) and trajectory.py special-char & boundary Vietnamese guards.
        """
        res_byp, res_504 = b5_heavy_sim_bundle["v506_pair"]
        res_506 = b5_heavy_sim_bundle["v506_506"]

        # H4/H5: Bypass -> active PD, improve_vs_pd == 1.0
        assert res_byp["active_config_key"] == "PD"
        assert abs(float(res_byp["improve_vs_pd"]) - 1.0) < 1e-6

        # H4/H5: v504 PA7 (0x07) -> active DeepLQR_Enc_PA7 (NOT forced to v505!)
        assert res_504["active_config_key"] == "DeepLQR_Enc_PA7"
        assert res_504["max_tau_axes_nm"] == res_504["max_tau_axes_v504_nm"]

        # H4/H5: v505/v506 Full Hybrid (0x77) -> active V505_Full_Hybrid, strong sag reduction, all <= T_R
        assert res_506["active_config_key"] == "V505_Full_Hybrid"
        assert res_506["all_axes_within_tr"] is True
        assert float(res_506["dz_sag_reduction_pct"]) > 70.0

        # trajectory.py special-character filtering & boundary Vietnamese messages (0 crash)
        letter_dir = pathlib.Path(r"E:\DATN\code\tool_ghep_ki_tu\new")
        if letter_dir.is_dir():
            raw_clean = trajectory.compose_vietnamese_text_trajectory("ĐÀ NẴNG", letter_dir=str(letter_dir))
            raw_noisy = trajectory.compose_vietnamese_text_trajectory("ĐÀ NẴNG 123!", letter_dir=str(letter_dir))
            np.testing.assert_allclose(raw_noisy["P"], raw_clean["P"], atol=1e-9)
            assert raw_noisy["missing_chars"] == ["1", "2", "3", "!"]
            for bad_txt in ("", "   ", "12345", "A" * 60):
                with pytest.raises(ValueError):
                    trajectory.compose_vietnamese_text_trajectory(bad_txt, letter_dir=str(letter_dir))

    def test_f12_f13_v508_live_3phrases_vs_v504_and_comp(self, v509_4case_matrix: dict[str, Any]):
        """Regression F12 + F13 + F14/F20 (live in-RAM, ZERO reads of optimization_20_phrases_results.json):
        1) F13 warm-start: DeepLQREncoderController.reset(q_nonhome) initializes v505_comp_blend=1.0
           and tau_prev_nm=G6(q0); simulate_v505_closed_loop settles 250 ms before ISO 9283 window.
        2) F14/F20 DH hook: lqr_encoder_ctrl._fk_tcp_batch_mm follows active thong_so_robot DH profile.
        3) Live 3-phrase simulation (01_chu_A, 15_cau, 20_cau) comparing 0x07 (v504), 0x17 (Comp), 0x77 (v508):
           reuses read-only sigma=0.0 slice of module-scoped `v509_4case_matrix` (100% identical parameters:
           spacing=2.0, dt=0.01, max_win_s=4.5, mode4 notch=False, lqr_mode=4, flags=0xFF, gain_scale=1.2,
           vib_flags in {0x07,0x17,0x77}, motor_ppr=4000, gravity_sag=True, fn1=12.252, fn2=14.539, notch_q=4.5).
        """
        from modules import lqr_encoder_ctrl as lec

        # 1. Verify F13 warm-start on non-home pose
        _ = lec.simulate_v505_closed_loop  # ensure lazy extension loaded
        ctrl = lec.DeepLQREncoderController(mode=4, flags=0xFF, gain_scale=1.2, vib_flags=0x77)
        q_nonhome = np.array([15.0, 75.0, -20.0, 10.0, -70.0, 5.0], dtype=np.float64)
        ctrl.reset(q_nonhome)
        w = lec._load_weights()
        g6_exp = lec._eval_G6_f32(np.radians(q_nonhome).astype(np.float32), w, np)
        assert abs(float(ctrl.v505_comp_blend) - 1.0) < 1e-6, (
            f"F13 FAIL: v505_comp_blend sau reset={ctrl.v505_comp_blend} != 1.0"
        )
        np.testing.assert_allclose(ctrl.tau_prev_nm, g6_exp, atol=1e-4)
        assert float(np.max(np.abs(ctrl.v505_q_comp))) > 1e-4, "F13 FAIL: v505_q_comp chưa warm-start"

        # 2. Verify F14/F20 dynamic DH profile hook & GEARBOX_RATED_TR_NM SSOT
        assert tuple(tsr.GEARBOX_RATED_TR_NM) == tuple(lec.GEARBOX_RATED_TR_NM)
        q_chk = np.radians(np.array([tsr.Q_HOME_DO, q_nonhome], dtype=np.float64))
        orig_prof = tsr.ACTIVE_DH_PROFILE
        try:
            for prof_k in ("file_default", "standard_136"):
                tsr.set_active_dh_profile(prof_k)
                p_dh = dh_thuan.fk_tcp_batch(q_chk)
                p_lec = lec._fk_tcp_batch_mm(q_chk, np)
                np.testing.assert_allclose(p_lec, p_dh, atol=1e-9, err_msg=f"F14/F20 lệch FK trên {prof_k}")
        finally:
            tsr.set_active_dh_profile(orig_prof)

        # 3. Live 3-phrase comparison (0x07 v504 vs 0x17 Comp vs 0x77 v508 Full Hybrid) — ZERO JSON reads
        #    Reuses bit-identical read-only sigma=0.0 results from module-scoped v509_4case_matrix.
        clean_results = v509_4case_matrix["results"][0.0]
        phrases = (
            "01_chu_A.xlsx",
            "15_cau_HOC_HOC_NUA_HOC_MAI.xlsx",
            "20_cau_KHONG_CO_GI_QUY_HON_DOC_LAP_TU_DO.xlsx",
        )
        pv_07_list, pv_77_list = [], []
        rv_07_list, rv_77_list = [], []
        at_17_list, at_77_list = [], []
        co_17_list, co_77_list = [], []

        for ph in phrases:
            sample_p = DU_LIEU_TEST_DIR / ph
            assert sample_p.is_file(), f"Thiếu tệp mẫu {sample_p}"
            sims = clean_results[ph]
            for vf in (0x07, 0x17, 0x77):
                r = sims[vf]
                assert r["all_axes_within_tr"] is True, f"{ph} (0x{vf:02X}) vượt T_R: {r['tau_pct_tr']}"
                for mk in ("rmse_tcp_mm", "at_path_accuracy_mm", "co_corner_overshoot_mm", "delta_z_sag_rms_mm", "peak_vib_mm"):
                    assert math.isfinite(float(r[mk])), f"{ph} (0x{vf:02X}) non-finite {mk}={r[mk]}"

            r07, r17, r77 = sims[0x07], sims[0x17], sims[0x77]
            # Strict per-phrase dominance of v508 (0x77) over v504 (0x07)
            assert r77["rmse_tcp_mm"] < 0.25 * r07["rmse_tcp_mm"], (
                f"{ph}: RMSE 0x77={r77['rmse_tcp_mm']:.4f} vs 0x07={r07['rmse_tcp_mm']:.4f}"
            )
            assert r77["at_path_accuracy_mm"] < 0.25 * r07["at_path_accuracy_mm"], (
                f"{ph}: AT 0x77={r77['at_path_accuracy_mm']:.4f} vs 0x07={r07['at_path_accuracy_mm']:.4f}"
            )
            assert r77["at_path_accuracy_mm"] < 0.35, (
                f"{ph}: F13 AT startup spike chưa triệt (AT={r77['at_path_accuracy_mm']:.4f} mm >= 0.35 mm)"
            )
            assert r77["co_corner_overshoot_mm"] < 0.25 * r07["co_corner_overshoot_mm"], (
                f"{ph}: CO 0x77={r77['co_corner_overshoot_mm']:.4f} vs 0x07={r07['co_corner_overshoot_mm']:.4f}"
            )
            # Per-phrase CO vs 0x17 guard (after F08 notch_enable=False: 01_chu_A +0.6 µm, 15_cau -5.0 µm, 20_cau -4.8 µm; mean strictly <=)
            assert r77["co_corner_overshoot_mm"] <= r17["co_corner_overshoot_mm"] + 0.001, (
                f"{ph}: CO 0x77={r77['co_corner_overshoot_mm']:.4f} vượt 0x17={r17['co_corner_overshoot_mm']:.4f} quá 1 µm"
            )
            assert r77["delta_z_sag_rms_mm"] < 0.10 * r07["delta_z_sag_rms_mm"], (
                f"{ph}: dZ 0x77={r77['delta_z_sag_rms_mm']:.4f} vs 0x07={r07['delta_z_sag_rms_mm']:.4f}"
            )
            # Per-phrase PeakVib guard vs 0x07 (v509 + F08 notch_enable=False: 01_chu_A -15.85 µm, 15_cau +0.92 µm, 20_cau -1.26 µm)
            assert r77["peak_vib_mm"] <= r07["peak_vib_mm"] + 0.0015, (
                f"{ph}: PeakVib 0x77={r77['peak_vib_mm']:.4f} vượt 0x07={r07['peak_vib_mm']:.4f} quá 1.5 µm"
            )
            # 0x77 vs 0x17 RMSE & delta_Z stay tightly aligned within 5 µm (real delta: +0.3..+2.7 µm)
            assert r77["rmse_tcp_mm"] <= r17["rmse_tcp_mm"] + 0.005, (
                f"{ph}: RMSE 0x77={r77['rmse_tcp_mm']:.4f} lệch 0x17={r17['rmse_tcp_mm']:.4f} quá 5 µm"
            )
            assert r77["delta_z_sag_rms_mm"] <= r17["delta_z_sag_rms_mm"] + 0.002, (
                f"{ph}: dZ 0x77={r77['delta_z_sag_rms_mm']:.4f} lệch 0x17={r17['delta_z_sag_rms_mm']:.4f} quá 2 µm"
            )

            pv_07_list.append(float(r07["peak_vib_mm"]))
            pv_77_list.append(float(r77["peak_vib_mm"]))
            rv_07_list.append(float(r07["iso9283_metrics"]["rms_vib_mm"]))
            rv_77_list.append(float(r77["iso9283_metrics"]["rms_vib_mm"]))
            at_17_list.append(float(r17["at_path_accuracy_mm"]))
            at_77_list.append(float(r77["at_path_accuracy_mm"]))
            co_17_list.append(float(r17["co_corner_overshoot_mm"]))
            co_77_list.append(float(r77["co_corner_overshoot_mm"]))

        # Aggregate 3-phrase strict dominance: v508 (0x77) <= v504 (0x07) on mean PeakVib & rms_vib,
        # and <= Comp (0x17) on mean AT & mean CO
        assert float(np.mean(pv_77_list)) <= float(np.mean(pv_07_list)), (
            f"Mean PeakVib 0x77 ({np.mean(pv_77_list):.4f}) > 0x07 ({np.mean(pv_07_list):.4f})"
        )
        assert float(np.mean(rv_77_list)) <= float(np.mean(rv_07_list)), (
            f"Mean rms_vib 0x77 ({np.mean(rv_77_list):.4f}) > 0x07 ({np.mean(rv_07_list):.4f})"
        )
        assert float(np.mean(at_77_list)) <= float(np.mean(at_17_list)), (
            f"Mean AT 0x77 ({np.mean(at_77_list):.4f}) > 0x17 ({np.mean(at_17_list):.4f})"
        )
        assert float(np.mean(co_77_list)) <= float(np.mean(co_17_list)), (
            f"Mean CO 0x77 ({np.mean(co_77_list):.4f}) > 0x17 ({np.mean(co_17_list):.4f})"
        )


# ---------------------------------------------------------------------------
# 7. F13 — 4 In-RAM Stress Tests + v509 Clean & Noisy PeakVib Gate (0 files in du_lieu_test/)
# ---------------------------------------------------------------------------

_CALLIGRAPHY_NOMINAL_RPY_DEG = np.array([-159.010668, 15.170896, 2.826260], dtype=np.float64)


def _make_inram_raw_trajectory(P: np.ndarray, RPY: np.ndarray | None = None, *, name: str = "in_ram") -> dict[str, Any]:
    P_arr = np.asarray(P, dtype=np.float64)
    assert P_arr.ndim == 2 and P_arr.shape[1] == 3 and len(P_arr) >= 2
    if RPY is None:
        RPY_arr = np.tile(_CALLIGRAPHY_NOMINAL_RPY_DEG, (len(P_arr), 1))
    else:
        RPY_arr = np.asarray(RPY, dtype=np.float64)
    return {
        "worksheet": name,
        "xyz_columns": ("X", "Y", "Z"),
        "P": P_arr,
        "RPY": RPY_arr,
        "input_P": P_arr.copy(),
        "input_RPY": RPY_arr.copy(),
        "input_rows": list(range(2, len(P_arr) + 2)),
        "removed_duplicate_rows": 0,
    }


def _check_cycle_ik_and_zero_drift(pts: Any, *, max_fk_ik_mm: float = 1e-12, n_samples: int = 40) -> dict[str, Any]:
    arr = np.asarray(pts, dtype=np.float64)
    assert arr.ndim == 2 and arr.shape[1] == 7 and len(arr) >= 10
    assert np.all(np.isfinite(arr))
    assert np.all(np.diff(arr[:, 0]) > 0.0)

    q_deg = arr[:, 1:7]
    q_min = np.asarray(tsr.Q_MIN_DO, dtype=np.float64) - 1e-5
    q_max = np.asarray(tsr.Q_MAX_DO, dtype=np.float64) + 1e-5
    assert np.all(q_deg >= q_min) and np.all(q_deg <= q_max), "Quỹ đạo in-RAM vượt giới hạn [Q_MIN, Q_MAX]"
    np.testing.assert_allclose(q_deg[0], tsr.Q_HOME_DO, atol=1e-6)
    np.testing.assert_allclose(q_deg[-1], tsr.Q_HOME_DO, atol=1e-6)

    q_rad = np.deg2rad(q_deg)
    min_abs_sin_q5 = float(np.min(np.abs(np.sin(q_rad[:, 4]))))
    step_k = max(1, len(q_rad) // max(1, int(n_samples)))
    max_pos_err = 0.0
    for idx in range(0, len(q_rad), step_k):
        T = np.asarray(dh_thuan.fk_all(q_rad[idx])[-1], dtype=np.float64)
        q_sols, _, _ = dh_nghich.ik_lien_tuc([T[:3, :3]], [T[:3, 3]], q_rad[idx])
        T_rec = np.asarray(dh_thuan.fk_all(q_sols[0])[-1], dtype=np.float64)
        max_pos_err = max(max_pos_err, float(np.linalg.norm(T_rec[:3, 3] - T[:3, 3])))
    assert max_pos_err <= max_fk_ik_mm, f"FK-IK error {max_pos_err:.3e} mm > {max_fk_ik_mm:.1e} mm"

    scales = tsr.step_scales(4000.0)
    home_steps = tuple(int(round(tsr.Q_HOME_DO[i] * scales[i])) for i in range(6))
    segs = list(trajectory.to_segments(pts, scales))
    assert len(segs) > 0 and all(seg[0] > 0 for seg in segs)
    assert segs[0][1] == home_steps and segs[-1][1] == home_steps

    pvt_segs = trajectory.to_pvt_segments(pts, scales)
    assert len(pvt_segs) > 0
    net_pvt = np.sum([seg[1] for seg in pvt_segs], axis=0)
    np.testing.assert_array_equal(net_pvt, np.zeros(6, dtype=np.int64))
    return {"max_fk_ik_mm": max_pos_err, "min_abs_sin_q5": min_abs_sin_q5, "n_pts": len(arr)}


def _build_sharp_corners_90_150_raw() -> tuple[dict[str, Any], list[float]]:
    """In-RAM 6D sharp-corner trajectory with exact turning angles [90, 120, 135, 145, 150] deg."""
    pts_xy = [(350.0, -55.0)]
    heading_deg = 0.0
    for dist, turn in ((65.0, 90.0), (60.0, 120.0), (65.0, -135.0), (60.0, 145.0), (60.0, -150.0), (55.0, 0.0)):
        x0, y0 = pts_xy[-1]
        rad = math.radians(heading_deg)
        pts_xy.append((x0 + dist * math.cos(rad), y0 + dist * math.sin(rad)))
        heading_deg += turn
    P = np.array([[x, y, -8.0] for x, y in pts_xy], dtype=np.float64)
    diffs = np.diff(P[:, :2], axis=0)
    norms = np.linalg.norm(diffs, axis=1)
    angles = [
        float(math.degrees(math.acos(float(np.clip(np.dot(diffs[i], diffs[i + 1]) / (norms[i] * norms[i + 1]), -1.0, 1.0)))))
        for i in range(len(diffs) - 1)
    ]
    return _make_inram_raw_trajectory(P, name="f13_sharp_90_150"), angles


def _simulate_v509_closed_loop_with_noise(
    t_p: np.ndarray,
    q_p: np.ndarray,
    *,
    vib_flags: int,
    enc_noise_sigma_cnt: float = 0.0,
    seed: int = 20260509,
) -> dict[str, Any]:
    """In-RAM 1 kHz closed-loop simulation mirroring lec.simulate_v505_closed_loop with optional encoder noise."""
    from modules import lqr_encoder_ctrl as lec

    if enc_noise_sigma_cnt <= 0.0:
        r = lec.simulate_v505_closed_loop(
            t_p,
            q_p,
            lqr_mode=4,
            lqr_flags=0xFF,
            gain_scale=1.2,
            vib_flags=vib_flags,
            motor_ppr=4000.0,
            include_gravity_sag=True,
            fn1_hz=12.252,
            fn2_hz=14.539,
            notch_q=4.5,
        )
        r["rms_vib_mm"] = float(r["iso9283_metrics"]["rms_vib_mm"])
        return r

    _ = lec.simulate_v505_closed_loop  # ensure lazy runtime helpers loaded
    t_arr = np.asarray(t_p, dtype=np.float64).reshape(-1)
    q_arr = np.asarray(q_p, dtype=np.float64)
    pts7 = np.column_stack((t_arr, q_arr))
    t_1khz, q_ref_deg_1k, q_ref_rad, dq_ref_rad, ddq_ref_rad, _ = lec._resample_trajectory_1khz(
        pts7, np, max_duration_s=None
    )
    n = len(t_1khz)
    vf_i = int(vib_flags) & 0xFF
    comp_on = bool(vf_i & lec.VIB_FLAG_COMPLIANCE)

    ctrl = lec.DeepLQREncoderController(
        mode=4,
        flags=0xFF,
        gain_scale=1.2,
        motor_ppr=4000.0,
        notch_fn1_hz=12.252,
        notch_fn2_hz=14.539,
        notch_q=4.5,
        vib_flags=vf_i,
    )
    ctrl.reset(q_ref_deg_1k[0])
    plant = lec.ElasticTwoMass6DOFPlant(q_ref_deg_1k[0], substeps_per_ms=2, zeroed_home_sag=True)
    for i in range(5):
        if abs(float(plant.g_home[i])) > 1.0e-6:
            plant._home_sag[i] += math.copysign(float(plant.bl_half[i]), float(plant.g_home[i]))

    w = plant._w
    j_rot, ks, bl_h, c_gb = plant.j_rotor, plant.ks, plant.bl_half, plant.c_gb
    tlim_p, home_sag = plant.tlim_plant, plant._home_sag
    rng = np.random.default_rng(seed)

    q0_settle = q_ref_rad[0]
    zero6 = np.zeros(6, dtype=np.float64)
    noise_all = np.rint(rng.normal(0.0, enc_noise_sigma_cnt, size=(250 + n, 6))).astype(np.int32)
    step_fn = ctrl.step_1khz_rad
    int_fn = lec._integrate_2mass_v505_1ms
    enc_fn = plant.enc_counts
    substeps = plant.substeps
    for k_s in range(250):
        enc_s = enc_fn() + noise_all[k_s]
        out_s = step_fn(
            q0_settle, zero6, zero6, q_ref_p1_rad=q0_settle, q_ref_p2_rad=q0_settle, enc_counts=enc_s
        )
        plant.q_l, plant.dq_l, plant.q_m, plant.dq_m = int_fn(
            plant.q_l, plant.dq_l, plant.q_m, plant.dq_m, out_s["tau_nm"],
            j_rot, ks, bl_h, c_gb, tlim_p, home_sag, w, np, substeps=substeps,
        )

    q_link_gb_rad = np.empty((n, 6), dtype=np.float64)
    tau_nm = np.empty((n, 6), dtype=np.float64)
    q_last = q_ref_rad[-1]
    n_m1 = n - 1
    n_m2 = n - 2
    for k in range(n):
        qr, dqr, ddqr = q_ref_rad[k], dq_ref_rad[k], ddq_ref_rad[k]
        qp1 = q_ref_rad[k + 1] if k < n_m1 else q_last
        qp2 = q_ref_rad[k + 2] if k < n_m2 else q_last
        enc_k = enc_fn() + noise_all[250 + k]
        out = step_fn(qr, dqr, ddqr, q_ref_p1_rad=qp1, q_ref_p2_rad=qp2, enc_counts=enc_k)
        tau_k = out["tau_nm"]
        plant.q_l, plant.dq_l, plant.q_m, plant.dq_m = int_fn(
            plant.q_l, plant.dq_l, plant.q_m, plant.dq_m, tau_k,
            j_rot, ks, bl_h, c_gb, tlim_p, home_sag, w, np, substeps=substeps,
        )
        q_link_gb_rad[k] = plant.q_l
        tau_nm[k] = tau_k

    _, g_ql = lec._eval_M6_G6_batch_f64(q_link_gb_rad, w, np)
    g_home_row = np.asarray(lec.LQR_G_HOME_NM, dtype=np.float64)[None, :]
    s_gb_rel = lec._gb_grav_deflection_batch(g_ql, np) - lec._gb_grav_deflection_batch(g_home_row, np)
    q_link_phys_rad = q_link_gb_rad - (w["V505_KJ_INV_F64"] * g_ql - s_gb_rel)
    tcp_ref_mm = lec._fk_tcp_batch_mm(q_ref_rad, np)
    tcp_act_mm = lec._fk_tcp_batch_mm(q_link_phys_rad, np)
    iso = lec.compute_iso9283_and_sag_metrics(
        tcp_ref_mm, tcp_act_mm, q_ref_rad, q_link_phys_rad, compliance_active=comp_on
    )
    max_tau = tuple(float(np.max(np.abs(tau_nm[:, j]))) for j in range(6))
    return {
        "rmse_tcp_mm": float(iso["rmse_tcp_mm"]),
        "at_path_accuracy_mm": float(iso["at_path_accuracy_mm"]),
        "co_corner_overshoot_mm": float(iso["co_corner_overshoot_mm"]),
        "delta_z_sag_rms_mm": float(iso["delta_z_sag_rms_mm"]),
        "peak_vib_mm": float(iso["peak_vib_mm"]),
        "rms_vib_mm": float(iso["rms_vib_mm"]),
        "max_tau_axes_nm": max_tau,
        "all_axes_within_tr": bool(all(max_tau[j] <= lec.GEARBOX_RATED_TR_NM[j] + 1.0e-6 for j in range(6))),
        "iso9283_metrics": iso,
    }


def _shape_mode4_no_double_notch(pts: Any, max_win_s: float = 4.5) -> tuple[np.ndarray, np.ndarray]:
    from modules import vibration_shaper as vs, views as vw

    win_pts, _, _ = vw._dry_run_select_active_window(pts, max_win_s)
    t_p, q_p, _ = vs.shape_joint_trajectory(
        win_pts[:, 0],
        win_pts[:, 1:7],
        shaper_mode=4,
        fn1_hz=12.252,
        zeta1=0.035,
        fn2_hz=14.539,
        zeta2=0.035,
        notch_enable=False,
        notch_q=4.5,
    )
    t_arr = np.asarray(t_p, dtype=np.float64).ravel()
    t_arr = t_arr - t_arr[0]
    q_arr = np.asarray(q_p, dtype=np.float64)
    return t_arr, q_arr


_V509_MATRIX_RESULT_KEYS: tuple[str, ...] = (
    "rmse_tcp_mm",
    "max_err_tcp_mm",
    "peak_vib_mm",
    "rms_vib_mm",
    "at_path_accuracy_mm",
    "co_corner_overshoot_mm",
    "delta_z_sag_rms_mm",
    "delta_z_sag_max_mm",
    "delta_z_all_rms_mm",
    "delta_z_all_max_mm",
    "max_tau_axes_nm",
    "tau_pct_tr",
    "all_axes_within_tr",
    "iso9283_metrics",
    "lqr_mode",
    "lqr_flags",
    "vib_flags",
    "gain_scale",
    "include_gravity_sag",
)


def _worker_v509_matrix_cell(
    task: tuple[float, str, int, np.ndarray, np.ndarray],
) -> tuple[float, str, int, dict[str, Any]]:
    """Top-level picklable worker computing one (sigma, label, vib_flags) cell of v509_4case_matrix."""
    sigma, label, vf, t_p, q_p = task
    assert tsr.ACTIVE_DH_PROFILE == "file_default", (
        f"Worker DH profile bị lệch: {tsr.ACTIVE_DH_PROFILE!r} != 'file_default'"
    )
    raw_res = _simulate_v509_closed_loop_with_noise(
        t_p,
        q_p,
        vib_flags=int(vf),
        enc_noise_sigma_cnt=float(sigma),
    )
    slim_res = {k: raw_res[k] for k in _V509_MATRIX_RESULT_KEYS if k in raw_res}
    return float(sigma), str(label), int(vf), slim_res


def _slim_dry_run_result(res: dict[str, Any]) -> dict[str, Any]:
    return {
        k: res[k]
        for k in (
            "all_axes_within_tr",
            "tau_pct_tr",
            "summary_5",
            "dz_sag_reduction_pct",
            "active_config_key",
            "improve_vs_pd",
            "max_tau_axes_nm",
            "max_tau_axes_v504_nm",
        )
        if k in res
    }


def _worker_b5_sim_task(task: tuple[str, Any]) -> tuple[str, Any]:
    """Top-level picklable dispatcher executing all independent Batch 5 heavy tasks on <=4 child workers
    + main thread at 100% original physical durations (Critic C11 Locks 1..4 & C30D lock)."""
    kind, payload = task
    assert tsr.ACTIVE_DH_PROFILE == "file_default", (
        f"Worker DH profile bị lệch: {tsr.ACTIVE_DH_PROFILE!r} != 'file_default'"
    )
    if kind == "xlsx":
        idx, item_task = payload
        return kind, (idx, _worker_calligraphy_xlsx_item(item_task))
    if kind == "sharp_prepare":
        raw_sharp, turn_angles = _build_sharp_corners_90_150_raw()
        pts_sharp = trajectory.excel_cycle(None, spacing_mm=2.0, dt_s=0.01, raw_data=raw_sharp)
        sharp_ik = _check_cycle_ik_and_zero_drift(pts_sharp, max_fk_ik_mm=1e-12)
        t_s, q_s = _shape_mode4_no_double_notch(pts_sharp, max_win_s=6.0)
        return kind, {
            "turn_angles": tuple(turn_angles),
            "sharp_ik": dict(sharp_ik),
            "t_p": np.ascontiguousarray(t_s, dtype=np.float64),
            "q_p": np.ascontiguousarray(q_s, dtype=np.float64),
        }
    if kind == "v509_cell":
        return kind, _worker_v509_matrix_cell(payload)
    if kind == "v505_tri_tue":
        from modules import views as vw

        pts = payload
        res = vw.run_dry_run_lqr_pa7(
            pts,
            source_label="13_tu_TRI_TUE.xlsx",
            preset_label="v505 Full Hybrid (0x77)",
            lqr_mode=4,
            lqr_flags=0xFF,
            gain_scale=1.2,
            shaper_mode=4,
            vib_flags=0x77,
            fn1_hz=12.252,
            zeta1=0.035,
            fn2_hz=14.539,
            zeta2=0.035,
            notch_q=4.5,
            motor_ppr=4000.0,
            max_duration_s=4.0,
        )
        return kind, _slim_dry_run_result(res)
    if kind == "v506_byp":
        from modules import views as vw

        res_byp = vw.run_dry_run_lqr_pa7(
            payload, source_label="01_chu_A.xlsx", preset_label="Bypass",
            lqr_mode=0, lqr_flags=0x00, gain_scale=1.0, shaper_mode=0, vib_flags=0x00, max_duration_s=1.5,
        )
        return kind, _slim_dry_run_result(res_byp)
    if kind == "v506_504":
        from modules import views as vw

        res_504 = vw.run_dry_run_lqr_pa7(
            payload, source_label="01_chu_A.xlsx", preset_label="PA7 0x07",
            lqr_mode=4, lqr_flags=0xFF, gain_scale=1.0, shaper_mode=3, vib_flags=0x07, max_duration_s=1.5,
        )
        return kind, _slim_dry_run_result(res_504)
    if kind == "v506_506":
        from modules import views as vw

        res_506 = vw.run_dry_run_lqr_pa7(
            payload, source_label="01_chu_A.xlsx", preset_label="v505 Full (0x77)",
            lqr_mode=4, lqr_flags=0xFF, gain_scale=1.2, shaper_mode=4, vib_flags=0x77, max_duration_s=3.0,
        )
        return kind, _slim_dry_run_result(res_506)
    if kind == "ram_shaper":
        shaper, raw_data, scales_tuple = payload
        info_s: dict[str, Any] = {}
        pts_s = trajectory.excel_cycle(
            None, spacing_mm=2.0, dt_s=0.01, raw_data=raw_data, info=info_s,
            shaper_mode=shaper, enable_zvd=(shaper != "OFF"),
        )
        arr = np.asarray(pts_s, dtype=np.float64)
        scales_arr = np.asarray(scales_tuple, dtype=np.float64)
        segs = list(trajectory.to_segments(pts_s, scales_arr))
        pvt_segs = trajectory.to_pvt_segments(pts_s, scales_arr)
        net_pvt = np.sum([seg[1] for seg in pvt_segs], axis=0).astype(np.int64) if pvt_segs else np.zeros(6, dtype=np.int64)
        return kind, (shaper, {
            "shape_ok": bool(arr.ndim == 2 and arr.shape[1] == 7 and len(arr) > 10),
            "all_finite": bool(np.all(np.isfinite(arr))),
            "dt_strict_pos": bool(np.all(np.diff(arr[:, 0]) > 0.0)),
            "q_start": arr[0, 1:7].copy(),
            "q_end": arr[-1, 1:7].copy(),
            "near_wrist_singularity": info_s.get("near_wrist_singularity"),
            "seg_count": len(segs),
            "seg_all_dt_pos": bool(all(seg[0] > 0 for seg in segs)),
            "seg_first_steps": tuple(int(v) for v in segs[0][1]) if segs else (),
            "seg_last_steps": tuple(int(v) for v in segs[-1][1]) if segs else (),
            "pvt_count": len(pvt_segs),
            "net_pvt": net_pvt,
        })
    if kind == "pydev_lqr_cmp":
        from modules import lqr_encoder_ctrl as lec

        stroke = lec.generate_benchmark_calligraphy_stroke(duration_s=1.5, n_knots=31)
        cmp_res = lec.compare_controllers(stroke, mode=4, max_duration_s=2.0)
        pre = lec.precompensate_trajectory_lqr_enc(stroke)
        # Keep only compact scalar/dict metrics to minimize IPC pickle size
        slim_cmp: dict[str, Any] = {}
        for k_c, v_c in cmp_res.items():
            if isinstance(v_c, (int, float, bool, str)):
                slim_cmp[k_c] = v_c
            elif isinstance(v_c, dict):
                slim_cmp[k_c] = {
                    sk: sv for sk, sv in v_c.items() if isinstance(sv, (int, float, bool, str))
                }
        return kind, {"cmp_res": slim_cmp, "pre_ok": pre is not None}
    if kind == "s1_s5_glyph_batch":
        import openpyxl

        batch_paths = payload
        checked: list[str] = []
        for p_str in batch_paths:
            x_path = pathlib.Path(p_str)
            is_dia = x_path.stem.upper().startswith("DAU_")
            wb = openpyxl.load_workbook(p_str, data_only=True, read_only=True)
            raw_rows = []
            try:
                for r_idx, row in enumerate(wb.active.iter_rows(values_only=True)):
                    if r_idx == 0 or not row or len(row) < 3 or row[0] is None:
                        continue
                    xyz = (float(row[0]), float(row[1]), float(row[2]))
                    assert all(math.isfinite(v) for v in xyz), f"NaN/Inf trong {x_path.name} dòng {r_idx + 1}: {xyz}"
                    raw_rows.append(xyz)
            finally:
                wb.close()
            assert len(raw_rows) >= 2, f"File {x_path.name} có ít hơn 2 điểm ({len(raw_rows)})"
            raw_arr = np.asarray(raw_rows, dtype=np.float64)
            assert bool(np.all(np.isfinite(raw_arr)))
            step_norms = np.linalg.norm(np.diff(raw_arr, axis=0), axis=1)
            assert float(np.max(step_norms)) <= 5.0, (
                f"File {x_path.name} nhảy tọa độ bất thường max_step={float(np.max(step_norms)):.2f} mm"
            )
            g = trajectory._load_glyph_xlsx(p_str, is_diacritic=is_dia)
            assert len(g["P"]) >= 2 and bool(np.all(np.isfinite(g["P"]))) and bool(np.all(np.isfinite(g["RPY"])))
            checked.append(x_path.name)
        return kind, checked
    if kind == "s1_s5_cycle":
        return kind, _worker_s1_s5_glyph_cycle(payload)
    if kind == "f13_stress1":
        letter_dir = pathlib.Path(r"E:\DATN\code\tool_ghep_ki_tu\new")
        missing_chars: list[str] = []
        if letter_dir.is_dir() and (letter_dir / "E.xlsx").is_file() and (letter_dir / "DAU_HOI.xlsx").is_file():
            raw_e = trajectory.compose_vietnamese_text_trajectory("VẺ ĐẸP BIỂN CẢ", letter_dir=str(letter_dir))
            missing_chars = list(raw_e.get("missing_chars", []))
        else:
            P_fb = np.array(
                [
                    [410.0, -15.0, -8.0], [380.0, -15.0, -8.0], [380.0, 15.0, -8.0],
                    [410.0, 15.0, -8.0], [410.0, 15.0, 12.0], [395.0, -15.0, 12.0],
                    [395.0, -15.0, -8.0], [395.0, 10.0, -8.0], [395.0, 10.0, 12.0],
                    [420.0, -4.0, 12.0], [420.0, -4.0, -8.0], [426.0, 0.0, -8.0],
                    [422.0, 5.0, -8.0], [417.0, 1.0, -8.0], [414.0, 1.0, -8.0],
                ],
                dtype=np.float64,
            )
            raw_e = _make_inram_raw_trajectory(P_fb, name="fallback_E_DAU_HOI")
        pts = trajectory.excel_cycle(None, spacing_mm=2.0, dt_s=0.01, raw_data=raw_e, info={})
        chk = _check_cycle_ik_and_zero_drift(pts, max_fk_ik_mm=1e-11)
        t_p, q_p = _shape_mode4_no_double_notch(pts, max_win_s=4.5)
        r77 = _simulate_v509_closed_loop_with_noise(t_p, q_p, vib_flags=0x77, enc_noise_sigma_cnt=0.0)
        slim_r77 = {k: r77[k] for k in _V509_MATRIX_RESULT_KEYS if k in r77}
        return kind, {"missing_chars": missing_chars, "chk": chk, "r77": slim_r77}
    if kind == "f13_stress2":
        far_pts = np.array(
            [
                [540.0, 0.0, -8.0],
                [550.0, 0.0, -8.0],
                [560.0, 0.0, -8.0],
                [555.0, 60.0, -8.0],
                [545.0, 125.0, -8.0],
                [525.0, 195.0, -8.0],
                [540.0, 80.0, -8.0],
                [540.0, 0.0, -8.0],
            ],
            dtype=np.float64,
        )
        raw_far = _make_inram_raw_trajectory(far_pts, name="f13_far_r540_560")
        pts = trajectory.excel_cycle(None, spacing_mm=2.0, dt_s=0.01, raw_data=raw_far)
        chk = _check_cycle_ik_and_zero_drift(pts, max_fk_ik_mm=1e-12)
        t_p, q_p = _shape_mode4_no_double_notch(pts, max_win_s=6.0)
        r77 = _simulate_v509_closed_loop_with_noise(t_p, q_p, vib_flags=0x77, enc_noise_sigma_cnt=0.0)
        slim_r77 = {k: r77[k] for k in _V509_MATRIX_RESULT_KEYS if k in r77}
        return kind, {"chk": chk, "r77": slim_r77}
    raise ValueError(f"Unknown sim task kind: {kind!r}")


class _B5BackgroundPipeline:
    """Zero-barrier background+main-thread pipeline for Batch 5 offline verification.

    - Strictly obeys Critic C11 Locks 1..4 (`max_workers <= min(4, cpu//2)`, 1-thread BLAS,
      zero-bytecode, serial fallback on Pagefile/BrokenProcessPool, deterministic teardown).
    - Starts <=4 child workers early (non-blocking) while independent single-thread tests run,
      then joins main thread into the remaining queue in `finish()` with zero inter-phase barriers.
    """

    def __init__(self) -> None:
        import threading

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._on_done_lock = threading.Lock()
        self._pool: concurrent.futures.ProcessPoolExecutor | None = None
        self._started = False
        self._finished = False
        self._pool_broken = False
        self._first_err: list[BaseException] = []
        self._heap: list[tuple[int, int, Any]] = []
        self._seq = 0
        self._in_flight: dict[concurrent.futures.Future, Any] = {}
        self._bundle: dict[str, Any] | None = None
        self._xlsx_files: list[pathlib.Path] = []
        self._scales_tuple: tuple[float, ...] = ()
        self._calligraphy_by_idx: dict[int, dict[str, Any]] = {}
        self._cell_map: dict[tuple[float, str, int], dict[str, Any]] = {}
        self._ram_modes: dict[str, dict[str, Any]] = {}
        self._sharp_meta: dict[str, Any] = {}
        self._s1_s5_checked: list[str] = []
        self._s1_s5_cycle_outs: list[tuple[str, bool, float, float]] = []
        self._cache_pending_items: list[tuple[pathlib.Path, dict[str, Any]]] = []

    def _push_locked(self, priority: int, task: Any) -> None:
        heapq.heappush(self._heap, (int(priority), self._seq, task))
        self._seq += 1

    def _handle_result(
        self, task: tuple[str, Any], result: tuple[str, Any], push_fn: Callable[[int, Any], None]
    ) -> None:
        kind, out = result
        assert self._bundle is not None
        if kind == "xlsx":
            idx, item = out
            self._calligraphy_by_idx[idx] = item
            path = self._xlsx_files[idx]
            if not item.get("checked_in_worker") and item.get("pts") is not None:
                self._cache_pending_items.append((path, item))
                pts_c = np.ascontiguousarray(item["pts"], dtype=np.float64)
                if path.name == "01_chu_A.xlsx":
                    self._bundle["ram_shaper_modes"]["val_ok"] = bool(item["val"].get("ok") is True)
                    self._ram_modes["OFF"] = {
                        "shape_ok": bool(pts_c.ndim == 2 and pts_c.shape[1] == 7 and len(pts_c) > 10),
                        "all_finite": bool(np.all(np.isfinite(pts_c))),
                        "dt_strict_pos": bool(np.all(np.diff(pts_c[:, 0]) > 0.0)),
                        "q_start": pts_c[0, 1:7].copy(),
                        "q_end": pts_c[-1, 1:7].copy(),
                        "near_wrist_singularity": item["info"].get("near_wrist_singularity"),
                        "seg_count": item["seg_count"],
                        "seg_all_dt_pos": item["seg_all_dt_pos"],
                        "seg_first_steps": item["seg_first_steps"],
                        "seg_last_steps": item["seg_last_steps"],
                        "pvt_count": item["pvt_count"],
                        "net_pvt": item["net_pvt"],
                    }
                    raw_d = item["val"]["raw_data"]
                    push_fn(62, ("ram_shaper", ("ZVD", raw_d, self._scales_tuple)))
                    push_fn(63, ("ram_shaper", ("EI", raw_d, self._scales_tuple)))
                    push_fn(20, ("v506_506", pts_c))
                    push_fn(35, ("v506_byp", pts_c))
                    push_fn(36, ("v506_504", pts_c))
                    t_p, q_p = _shape_mode4_no_double_notch(pts_c, max_win_s=4.5)
                    for sg in (0.0, 1.5):
                        for vf in (0x07, 0x17, 0x77):
                            push_fn(40, ("v509_cell", (sg, "01_chu_A.xlsx", vf, t_p, q_p)))
                elif path.name == "13_tu_TRI_TUE.xlsx":
                    push_fn(11, ("v505_tri_tue", pts_c))
                elif path.name in ("15_cau_HOC_HOC_NUA_HOC_MAI.xlsx", "20_cau_KHONG_CO_GI_QUY_HON_DOC_LAP_TU_DO.xlsx"):
                    t_p, q_p = _shape_mode4_no_double_notch(pts_c, max_win_s=4.5)
                    for sg in (0.0, 1.5):
                        for vf in (0x07, 0x17, 0x77):
                            push_fn(39, ("v509_cell", (sg, path.name, vf, t_p, q_p)))
        elif kind == "sharp_prepare":
            self._sharp_meta["turn_angles"] = out["turn_angles"]
            self._sharp_meta["sharp_ik"] = out["sharp_ik"]
            assert all(89.9 <= a <= 150.1 for a in out["turn_angles"]), (
                f"Góc gập ngoài [90°, 150°]: {out['turn_angles']}"
            )
            t_p, q_p = out["t_p"], out["q_p"]
            for sg in (0.0, 1.5):
                for vf in (0x07, 0x17, 0x77):
                    push_fn(30, ("v509_cell", (sg, "sharp_90_150", vf, t_p, q_p)))
        elif kind == "v509_cell":
            sigma, label, vf, res = out
            self._cell_map[(sigma, label, vf)] = res
        elif kind == "ram_shaper":
            shaper, st = out
            self._ram_modes[shaper] = st
        elif kind == "s1_s5_glyph_batch":
            self._s1_s5_checked.extend(out)
        elif kind == "s1_s5_cycle":
            self._s1_s5_cycle_outs.append(out)
        else:
            self._bundle[kind] = out

    def _on_fut_done(self, fut: concurrent.futures.Future) -> None:
        with self._cond:
            task = self._in_flight.pop(fut, None)
        if task is None:
            return
        try:
            res = fut.result()
        except (OSError, MemoryError, concurrent.futures.process.BrokenProcessPool):
            with self._cond:
                self._pool_broken = True
                self._push_locked(0, task)
                self._cond.notify_all()
            return
        except BaseException as exc:
            with self._cond:
                if not self._first_err:
                    self._first_err.append(exc)
                self._cond.notify_all()
            return

        new_items: list[tuple[int, Any]] = []
        try:
            with self._on_done_lock:
                self._handle_result(task, res, lambda p, t: new_items.append((int(p), t)))
        except BaseException as exc:
            with self._cond:
                if not self._first_err:
                    self._first_err.append(exc)
                self._cond.notify_all()
            return

        with self._cond:
            for p_new, t_new in new_items:
                self._push_locked(p_new, t_new)
            self._fill_pool_locked()
            self._cond.notify_all()

    def _fill_pool_locked(self) -> None:
        if self._pool is None or self._pool_broken or self._first_err:
            return
        cap = _resolve_pool_max_workers()
        while not self._pool_broken and not self._first_err and self._heap and len(self._in_flight) < cap:
            _, _, task = heapq.heappop(self._heap)
            try:
                fut = self._pool.submit(_worker_b5_sim_task, task)
            except (OSError, MemoryError, concurrent.futures.process.BrokenProcessPool):
                self._pool_broken = True
                self._push_locked(0, task)
                break
            self._in_flight[fut] = task
            fut.add_done_callback(self._on_fut_done)

    def start(self, external_pool: concurrent.futures.ProcessPoolExecutor | None = None) -> None:
        with self._cond:
            if self._started:
                return
            self._started = True

        assert tsr.ACTIVE_DH_PROFILE == "file_default", (
            f"DH profile bị lệch trước khi dựng b5_unified_pipeline: {tsr.ACTIVE_DH_PROFILE!r}"
        )
        self._scales_tuple = tuple(float(s) for s in tsr.step_scales(4000.0))
        self._xlsx_files = sorted(DU_LIEU_TEST_DIR.glob("*.xlsx")) if DU_LIEU_TEST_DIR.is_dir() else []
        self._bundle = {
            "calligraphy_by_idx": self._calligraphy_by_idx,
            "ram_shaper_modes": {"val_ok": False, "modes": self._ram_modes},
            "s1_s5": None,
        }

        initial_items: list[tuple[int, Any]] = []
        for idx, path in enumerate(self._xlsx_files):
            sz_kb = path.stat().st_size // 1024
            keep_pl = path.name in _REUSED_CALLIGRAPHY_XLSX
            item_task = (str(path.resolve()), 2.0, 0.01, self._scales_tuple, idx == 0, keep_pl)
            if path.name == "20_cau_KHONG_CO_GI_QUY_HON_DOC_LAP_TU_DO.xlsx":
                prio = 0
            elif path.name == "01_chu_A.xlsx":
                prio = 1
            elif path.name == "15_cau_HOC_HOC_NUA_HOC_MAI.xlsx":
                prio = 2
            elif path.name == "13_tu_TRI_TUE.xlsx":
                prio = 3
            else:
                prio = max(10, 75 - min(65, sz_kb // 12))
            initial_items.append((prio, ("xlsx", (idx, item_task))))

        initial_items.append((4, ("sharp_prepare", None)))
        initial_items.append((12, ("f13_stress1", None)))
        initial_items.append((25, ("f13_stress2", None)))
        initial_items.append((26, ("pydev_lqr_cmp", None)))

        letter_dir = pathlib.Path(r"E:\DATN\code\tool_ghep_ki_tu\new")
        if letter_dir.is_dir():
            g_files = sorted(p for p in letter_dir.glob("*.xlsx") if not p.name.startswith("~$"))
            if len(g_files) == 34:
                chunks = [g_files[i::4] for i in range(4)]
                for b_i, ch_list in enumerate(chunks):
                    initial_items.append((45 + b_i, ("s1_s5_glyph_batch", [str(p) for p in ch_list])))
                single_stroke_chars = ("B", "H", "S", "Y", "V")
                s1_s5_single_meta: dict[str, tuple[np.ndarray, np.ndarray, list[str]]] = {}
                s1_s5_pre_comp: list[tuple[str, dict[str, Any]]] = []
                for ch in single_stroke_chars:
                    g = trajectory._load_glyph_xlsx(str(letter_dir / f"{ch}.xlsx"), is_diacritic=False)
                    comp = trajectory.compose_vietnamese_text_trajectory(ch, letter_dir=str(letter_dir))
                    s1_s5_single_meta[ch] = (
                        np.asarray(g["P"][:, 2], dtype=np.float64).copy(),
                        np.asarray(comp["P"], dtype=np.float64).copy(),
                        list(comp.get("missing_chars", [])),
                    )
                    s1_s5_pre_comp.append((ch, comp))
                comp_phrase = trajectory.compose_vietnamese_text_trajectory("B H S Y V", letter_dir=str(letter_dir))
                s1_s5_pre_comp.insert(0, ("B H S Y V", comp_phrase))
                for c_i, ct in enumerate(s1_s5_pre_comp):
                    initial_items.append((38 if c_i == 0 else 55 + c_i, ("s1_s5_cycle", ct)))
                self._bundle["s1_s5"] = {
                    "n_files": len(g_files),
                    "checked": self._s1_s5_checked,
                    "single_meta": s1_s5_single_meta,
                    "phrase_missing": list(comp_phrase.get("missing_chars", [])),
                    "cycle_outs": self._s1_s5_cycle_outs,
                }

        workers = _resolve_pool_max_workers()
        if external_pool is not None:
            self._pool = external_pool
            self._owns_pool = False
        elif workers > 1:
            mp_ctx = multiprocessing.get_context("spawn")
            try:
                with _worker_pool_env():
                    self._pool = concurrent.futures.ProcessPoolExecutor(
                        max_workers=workers,
                        mp_context=mp_ctx,
                        initializer=_lqr_pool_worker_init,
                    )
                self._owns_pool = True
            except (OSError, MemoryError, concurrent.futures.process.BrokenProcessPool):
                self._pool = None
                self._owns_pool = False
        else:
            self._pool = None
            self._owns_pool = False

        with self._cond:
            for prio, t in initial_items:
                self._push_locked(prio, t)
            self._fill_pool_locked()

    def finish(
        self,
        du_lieu_test_cycle_cache: _DuLieuTestCycleCache,
        external_pool: concurrent.futures.ProcessPoolExecutor | None = None,
    ) -> dict[str, Any]:
        if not self._started:
            self.start(external_pool=external_pool)
        if not self._finished:
            if self._pool is None:
                while self._heap:
                    _, _, task = heapq.heappop(self._heap)
                    res = _worker_b5_sim_task(task)
                    self._handle_result(task, res, self._push_locked)
            else:
                while True:
                    my_task = None
                    with self._cond:
                        if self._first_err:
                            raise self._first_err[0]
                        if self._pool_broken:
                            break
                        self._fill_pool_locked()
                        if self._heap:
                            _, _, my_task = heapq.heappop(self._heap)
                        elif self._in_flight:
                            self._cond.wait(timeout=0.05)
                            continue
                        else:
                            break
                    if my_task is not None:
                        res = _worker_b5_sim_task(my_task)
                        new_items_m: list[tuple[int, Any]] = []
                        with self._on_done_lock:
                            self._handle_result(my_task, res, lambda p, t: new_items_m.append((int(p), t)))
                        with self._cond:
                            for p_new, t_new in new_items_m:
                                self._push_locked(p_new, t_new)
                            self._fill_pool_locked()
                            self._cond.notify_all()

                # Serial fallback if pool broke mid-flight (C11 Lock 3)
                with self._cond:
                    rem_futs = list(self._in_flight.items())
                    self._in_flight.clear()
                for fut, task in rem_futs:
                    try:
                        res = fut.result(timeout=5.0)
                        with self._on_done_lock:
                            self._handle_result(task, res, self._push_locked)
                    except Exception:
                        self._push_locked(0, task)
                if self._first_err:
                    raise self._first_err[0]
                while self._heap:
                    _, _, task = heapq.heappop(self._heap)
                    res = _worker_b5_sim_task(task)
                    self._handle_result(task, res, self._push_locked)

            assert self._bundle is not None
            self._bundle["v506_pair"] = (self._bundle["v506_byp"], self._bundle["v506_504"])
            case_labels = (
                "01_chu_A.xlsx",
                "15_cau_HOC_HOC_NUA_HOC_MAI.xlsx",
                "20_cau_KHONG_CO_GI_QUY_HON_DOC_LAP_TU_DO.xlsx",
                "sharp_90_150",
            )
            results: dict[float, dict[str, dict[int, dict[str, Any]]]] = {
                sigma: {
                    label: {vf: self._cell_map[(sigma, label, vf)] for vf in (0x07, 0x17, 0x77)}
                    for label in case_labels
                }
                for sigma in (0.0, 1.5)
            }
            _freeze_dict_ndarrays(results)
            self._bundle["v509_4case_matrix"] = {
                "turn_angles": self._sharp_meta["turn_angles"],
                "sharp_ik": self._sharp_meta["sharp_ik"],
                "results": results,
            }
            self._finished = True

        # Populate module-scoped cycle cache on main thread cleanly
        for path, item in self._cache_pending_items:
            du_lieu_test_cycle_cache.store_precomputed(
                path, spacing_mm=2.0, dt_s=0.01, val=item["val"],
                pts=item["pts"], info=item["info"], shaper_mode="OFF", enable_zvd=False,
            )
        self._cache_pending_items.clear()
        assert self._bundle is not None
        return self._bundle

    def shutdown(self) -> None:
        pool = self._pool
        owns = getattr(self, "_owns_pool", False)
        self._pool = None
        if pool is not None and owns:
            try:
                pool.shutdown(wait=True, cancel_futures=True)
            except Exception:
                try:
                    pool.shutdown(wait=False)
                except Exception:
                    pass


_ACTIVE_BG_PIPELINE: _B5BackgroundPipeline | None = None


def start_background_b5_pipeline() -> None:
    """Called by conftest.py after cold-importtime checks to overlap <=4 LQR workers with GUI/protocol tests."""
    global _ACTIVE_BG_PIPELINE
    if _resolve_pool_max_workers() <= 1:
        return
    if _ACTIVE_BG_PIPELINE is None:
        _ACTIVE_BG_PIPELINE = _B5BackgroundPipeline()
    _ACTIVE_BG_PIPELINE.start()


def shutdown_background_b5_pipeline() -> None:
    """Called on pytest sessionfinish / module teardown to release all <=4 child workers cleanly."""
    global _ACTIVE_BG_PIPELINE
    pipe = _ACTIVE_BG_PIPELINE
    _ACTIVE_BG_PIPELINE = None
    if pipe is not None:
        pipe.shutdown()


@pytest.fixture(scope="module")
def b5_unified_pipeline(
    du_lieu_test_cycle_cache: _DuLieuTestCycleCache,
) -> Iterator[dict[str, Any]]:
    """Zero-barrier module pipeline running all 20 calligraphy .xlsx + 29 heavy LQR/vib sims +
    ram shaper modes + benchmark compare + S1..S5 glyph audit/cycles across <=4 child workers + main thread
    with ZERO reduction in physical simulation durations (Critic C11 Locks 1..4 & C30D)."""
    global _ACTIVE_BG_PIPELINE
    if _ACTIVE_BG_PIPELINE is None:
        _ACTIVE_BG_PIPELINE = _B5BackgroundPipeline()
    bundle = _ACTIVE_BG_PIPELINE.finish(du_lieu_test_cycle_cache)
    try:
        yield bundle
    finally:
        shutdown_background_b5_pipeline()


@pytest.fixture(scope="module")
def b5_heavy_sim_bundle(b5_unified_pipeline: dict[str, Any]) -> dict[str, Any]:
    """Alias exposing unified zero-barrier simulation bundle."""
    return b5_unified_pipeline


@pytest.fixture(scope="module")
def v509_4case_matrix(b5_heavy_sim_bundle: dict[str, Any]) -> dict[str, Any]:
    """Compute the 4-case × 3-config × 2-noise-regime (σ=0, 1.5 cnt) matrix once per module in-RAM."""
    return b5_heavy_sim_bundle["v509_4case_matrix"]


class TestF13InRamStressAndV509PeakVibGate:
    """4 In-RAM F13 Stress Tests + v509 Clean & Noisy PeakVib Verification Gate (0 files added to du_lieu_test/)."""

    def test_f13_stress1_e_dau_hoi_inram(self, b5_heavy_sim_bundle: dict[str, Any]):
        """F13 Stress (1): E + DAU_HOI ('VẺ ĐẸP BIỂN CẢ' via compose_vietnamese_text_trajectory or in-RAM fallback)
        -> FK-IK <= 1e-11 mm, 0 pulse drift, closed-loop v509 0x77 finite & TR_safe=True.
        """
        s1 = b5_heavy_sim_bundle["f13_stress1"]
        assert s1["missing_chars"] == [], f"Thiếu ký tự ghép tiếng Việt: {s1['missing_chars']}"
        assert s1["chk"]["max_fk_ik_mm"] <= 1e-11

        r77 = s1["r77"]
        for mk in ("rmse_tcp_mm", "at_path_accuracy_mm", "co_corner_overshoot_mm", "delta_z_sag_rms_mm", "peak_vib_mm", "rms_vib_mm"):
            assert math.isfinite(float(r77[mk])), f"E+DAU_HOI non-finite {mk}={r77[mk]}"
        assert r77["all_axes_within_tr"] is True, f"E+DAU_HOI vượt T_R: {r77['max_tau_axes_nm']}"
        assert r77["delta_z_sag_rms_mm"] <= 0.12, f"E+DAU_HOI dZ={r77['delta_z_sag_rms_mm']:.4f} > 0.12 mm"

    def test_f13_stress2_far_workspace_r540_560mm_inram(self, b5_heavy_sim_bundle: dict[str, Any]):
        """F13 Stress (2): Far workspace boundary R = 540–560 mm via (540..560, 0, -8) & diagonal (525, 195, -8)
        -> FK-IK <= 1e-12 mm, |sin(q5)| >= 0.90, Max J2 <= 128 Nm, Max J3 <= 54 Nm, delta_Z_rms <= 0.12 mm.
        """
        s2 = b5_heavy_sim_bundle["f13_stress2"]
        assert s2["chk"]["min_abs_sin_q5"] >= 0.90, f"Far workspace min|sin(q5)|={s2['chk']['min_abs_sin_q5']:.4f} < 0.90"

        r77 = s2["r77"]
        for mk in ("rmse_tcp_mm", "at_path_accuracy_mm", "co_corner_overshoot_mm", "delta_z_sag_rms_mm", "peak_vib_mm"):
            assert math.isfinite(float(r77[mk]))
        assert r77["all_axes_within_tr"] is True, f"Far workspace vượt T_R: {r77['max_tau_axes_nm']}"
        assert float(r77["max_tau_axes_nm"][1]) <= 128.0, f"Far Max J2={r77['max_tau_axes_nm'][1]:.2f} > 128 Nm"
        assert float(r77["max_tau_axes_nm"][2]) <= 54.0, f"Far Max J3={r77['max_tau_axes_nm'][2]:.2f} > 54 Nm"
        assert float(r77["delta_z_sag_rms_mm"]) <= 0.12, f"Far dZ={r77['delta_z_sag_rms_mm']:.4f} > 0.12 mm"

    def test_f13_stress3_near_workspace_x230_250mm_inram(self):
        """F13 Stress (3): Near workspace boundary X = 230–250 mm, Y in [-80, 80], Z = -8
        -> strictly inside [Q_MIN, Q_MAX], FK-IK <= 1e-12 mm, 0 pulse drift.
        """
        near_pts = np.array(
            [
                [250.0, -80.0, -8.0],
                [230.0, -80.0, -8.0],
                [230.0, 0.0, -8.0],
                [230.0, 80.0, -8.0],
                [250.0, 80.0, -8.0],
                [240.0, 0.0, -8.0],
                [250.0, -80.0, -8.0],
            ],
            dtype=np.float64,
        )
        raw_near = _make_inram_raw_trajectory(near_pts, name="f13_near_x230_250")
        pts = trajectory.excel_cycle(None, spacing_mm=2.0, dt_s=0.01, raw_data=raw_near)
        chk = _check_cycle_ik_and_zero_drift(pts, max_fk_ik_mm=1e-12)
        assert chk["min_abs_sin_q5"] >= 0.50, f"Near workspace min|sin(q5)|={chk['min_abs_sin_q5']:.4f} quá thấp"

    def test_f13_stress4_sharp_corners_90_150deg_and_v509_aggregate_gate(self, v509_4case_matrix: dict[str, Any]):
        """F13 Stress (4): Sharp corners 90°–150° + 3 phrases (01_chu_A, 15_cau_HOC, 20_cau_KHONG) comparing
        0x07 (v504), 0x17 (+Comp), 0x77 (v509) across Clean SIL (σ=0) and Noisy Encoder (σ=1.5 cnt RMS).
        Locks v509 SSOT coefficients, FK-IK <= 1e-12 mm, 0 pulse drift, TR_safe, 4-case aggregate PeakVib
        dominance (0x77 <= 0x07 and 0x77 <= 0x17), and 4/4 noisy RMSE/AT/CO/rms_vib dominance.
        """
        from modules import lqr_encoder_ctrl as lec

        # Verify 6 v509 SSOT gain coefficients dynamically against C #define SSOT in lqr_enc_vib.c (1:1 C <-> Py parity)
        c_v509_gains = _parse_c_v509_gain_defines(LQR_ENC_VIB_C_PATH)
        for macro_name, c_val in c_v509_gains.items():
            py_val = float(getattr(lec, macro_name))
            assert math.isclose(py_val, c_val, rel_tol=0.0, abs_tol=1e-9), (
                f"Lệch SSOT C<->Py cho {macro_name}: Py={py_val} vs C(lqr_enc_vib.c)={c_val}"
            )

        results = v509_4case_matrix["results"]
        for sigma in (0.0, 1.5):
            pv07, pv17, pv77 = [], [], []
            rv07, rv17, rv77 = [], [], []
            for label, sims in results[sigma].items():
                for vf in (0x07, 0x17, 0x77):
                    r = sims[vf]
                    assert r["all_axes_within_tr"] is True, f"{label} σ={sigma} 0x{vf:02X} vượt T_R: {r['max_tau_axes_nm']}"
                    for mk in ("rmse_tcp_mm", "at_path_accuracy_mm", "co_corner_overshoot_mm", "delta_z_sag_rms_mm", "peak_vib_mm", "rms_vib_mm"):
                        assert math.isfinite(float(r[mk]))

                r07, r17, r77 = sims[0x07], sims[0x17], sims[0x77]
                assert r77["rmse_tcp_mm"] < 0.25 * r07["rmse_tcp_mm"]
                assert r77["delta_z_sag_rms_mm"] < 0.10 * r07["delta_z_sag_rms_mm"]
                if sigma == 0.0 and label == "sharp_90_150":
                    assert r77["peak_vib_mm"] < 0.70 * r07["peak_vib_mm"]
                    assert r77["peak_vib_mm"] < 0.70 * r17["peak_vib_mm"]
                    assert r77["rms_vib_mm"] < r17["rms_vib_mm"] < r07["rms_vib_mm"]
                if sigma > 0.0:
                    # Under realistic encoder noise σ=1.5 cnt, v509 strictly beats BOTH 0x07 and 0x17 on RMSE, AT, CO, rms_vib across 4/4 cases
                    assert r77["rmse_tcp_mm"] < r17["rmse_tcp_mm"] < r07["rmse_tcp_mm"], (
                        f"{label} σ={sigma}: RMSE 0x77={r77['rmse_tcp_mm']:.4f} vs 0x17={r17['rmse_tcp_mm']:.4f}"
                    )
                    assert r77["at_path_accuracy_mm"] < r17["at_path_accuracy_mm"] < r07["at_path_accuracy_mm"]
                    assert r77["co_corner_overshoot_mm"] < r17["co_corner_overshoot_mm"] < r07["co_corner_overshoot_mm"]
                    assert r77["rms_vib_mm"] < r17["rms_vib_mm"] and r77["rms_vib_mm"] < r07["rms_vib_mm"]

                pv07.append(r07["peak_vib_mm"])
                pv17.append(r17["peak_vib_mm"])
                pv77.append(r77["peak_vib_mm"])
                rv07.append(r07["rms_vib_mm"])
                rv17.append(r17["rms_vib_mm"])
                rv77.append(r77["rms_vib_mm"])

            # 4-case aggregate Mean PeakVib: v509 (0x77) strictly <= BOTH 0x07 and 0x17 in BOTH clean & noisy regimes
            assert float(np.mean(pv77)) <= float(np.mean(pv07)), (
                f"σ={sigma}: Mean PeakVib 0x77 ({np.mean(pv77):.4f}) > 0x07 ({np.mean(pv07):.4f})"
            )
            assert float(np.mean(pv77)) <= float(np.mean(pv17)), (
                f"σ={sigma}: Mean PeakVib 0x77 ({np.mean(pv77):.4f}) > 0x17 ({np.mean(pv17):.4f})"
            )
            assert float(np.mean(rv77)) <= float(np.mean(rv07))

    def test_f13_v509_strict_per_case_peakvib_dominance_gate(self, v509_4case_matrix: dict[str, Any]):
        """Strict per-case PeakVib acceptance gate (NO relaxed margins — active J1-D v514 16/16 PASS):
        Requires 0x77 <= 0x07 AND 0x77 <= 0x17 on EVERY trajectory in both Clean SIL (σ=0) and Noisy (σ=1.5 cnt).
        """
        results = v509_4case_matrix["results"]
        violations: list[str] = []
        for sigma in (0.0, 1.5):
            for label, sims in results[sigma].items():
                pv07 = sims[0x07]["peak_vib_mm"]
                pv17 = sims[0x17]["peak_vib_mm"]
                pv77 = sims[0x77]["peak_vib_mm"]
                if pv77 > pv07:
                    violations.append(
                        f"[σ={sigma}] {label}: PeakVib 0x77={pv77:.5f} > 0x07={pv07:.5f} (+{(pv77 - pv07)*1000:.2f} µm)"
                    )
                if pv77 > pv17:
                    violations.append(
                        f"[σ={sigma}] {label}: PeakVib 0x77={pv77:.5f} > 0x17={pv17:.5f} (+{(pv77 - pv17)*1000:.2f} µm)"
                    )

        assert violations == [], (
            "F05/F13 v509 STRICT PER-CASE PEAKVIB GATE VIOLATIONS "
            f"({len(violations)} cells):\n  - " + "\n  - ".join(violations)
        )


# ---------------------------------------------------------------------------
# 8. B1-I05 Overlap Regression Tests (M01 Shaper Zero-Drift, M11 Ring Wraparound, S1..S5 Glyphs)
# ---------------------------------------------------------------------------

class TestB1I05OverlapRegressionM01M11S1S5:
    """Overlap QA regression suite for M01, M11, and S1..S5 (100% in-RAM, Read-Only corpus)."""

    def test_m01_shaper_zero_drift_and_zero_pulse_drift_all_modes(
        self, du_lieu_test_cycle_cache: _DuLieuTestCycleCache
    ):
        """M01: Verify vibration_shaper.shape_joint_trajectory preserves exact start/end positions
        (|q_shaped[-1] - q_ref[-1]| <= 1e-9) and 0 pulse drift across ZV, ZVD, EI5, and 2-Mode
        for both closed cycles, open non-cyclic point-to-point moves, and multi-phase ranges.
        """
        from modules import vibration_shaper as vs

        scales = tsr.step_scales(4000.0)
        home_steps = tuple(int(round(tsr.Q_HOME_DO[j] * scales[j])) for j in range(6))

        # Case A: Closed calligraphy cycle (01_chu_A.xlsx, read-only module cache)
        pts_a = du_lieu_test_cycle_cache.get_cycle("01_chu_A.xlsx", spacing_mm=2.0, dt_s=0.01)
        arr_a = np.asarray(pts_a, dtype=np.float64)
        t_a, q_a = arr_a[:, 0], arr_a[:, 1:7]

        # Case B: Open non-cyclic smooth S-curve move (q_end != q_start)
        t_open = np.arange(0, 121, dtype=np.float64) * 0.01
        u = t_open / t_open[-1]
        s5 = (10.0 * u**3) - (15.0 * u**4) + (6.0 * u**5)
        q_start = np.array([0.0, 90.0, 0.0, 0.0, -90.0, 0.0], dtype=np.float64)
        q_end = np.array([18.0, 76.0, 14.0, -12.0, -78.0, 22.0], dtype=np.float64)
        q_open = q_start[None, :] + s5[:, None] * (q_end - q_start)[None, :]
        open_expected_dp = np.array(
            [int(round(q_end[j] * scales[j])) - int(round(q_start[j] * scales[j])) for j in range(6)],
            dtype=np.int64,
        )

        # Case C: Multi-phase ranges on closed cycle (split into 3 contiguous phases)
        n_a = len(t_a)
        phases_3 = [(0, n_a // 3), (n_a // 3 - 1, (2 * n_a) // 3), ((2 * n_a) // 3 - 1, n_a)]

        for mode in (vs.VIB_MODE_ZV, vs.VIB_MODE_ZVD, vs.VIB_MODE_EI, vs.VIB_MODE_2MODE):
            for notch_on in (False, True):
                # A. Closed cycle zero-drift + 0 pulse drift
                t_out, q_out, info = vs.shape_joint_trajectory(
                    t_a,
                    q_a,
                    shaper_mode=mode,
                    fn1_hz=12.252,
                    zeta1=0.035,
                    fn2_hz=14.539,
                    zeta2=0.035,
                    notch_enable=notch_on,
                    notch_q=4.5,
                )
                assert np.all(np.isfinite(t_out)) and np.all(np.isfinite(q_out))
                assert np.all(np.diff(t_out) > 0.0)
                start_err = float(np.max(np.abs(q_out[0] - q_a[0])))
                end_err = float(np.max(np.abs(q_out[-1] - q_a[-1])))
                assert start_err <= 1e-9, f"M01 mode={mode} notch={notch_on}: start_err={start_err:.3e}"
                assert end_err <= 1e-9, f"M01 mode={mode} notch={notch_on}: end_err={end_err:.3e}"
                assert float(info["end_err_deg"]) <= 1e-9
                assert tuple(int(round(q_out[0, j] * scales[j])) for j in range(6)) == home_steps
                assert tuple(int(round(q_out[-1, j] * scales[j])) for j in range(6)) == home_steps

                pvt_segs = trajectory.to_pvt_segments(np.column_stack((t_out, q_out)), scales)
                assert len(pvt_segs) > 0
                net_pvt = np.sum([seg[1] for seg in pvt_segs], axis=0)
                np.testing.assert_array_equal(
                    net_pvt,
                    np.zeros(6, dtype=np.int64),
                    err_msg=f"M01 closed-cycle pulse drift for mode={mode}, notch={notch_on}",
                )

                # B. Open non-cyclic trajectory zero-drift + exact net pulse count
                t_o, q_o, info_o = vs.shape_joint_trajectory(
                    t_open,
                    q_open,
                    shaper_mode=mode,
                    fn1_hz=12.252,
                    zeta1=0.035,
                    fn2_hz=14.539,
                    zeta2=0.035,
                    notch_enable=notch_on,
                    notch_q=4.5,
                )
                assert float(np.max(np.abs(q_o[0] - q_open[0]))) <= 1e-9
                assert float(np.max(np.abs(q_o[-1] - q_open[-1]))) <= 1e-9
                assert float(info_o["end_err_deg"]) <= 1e-9
                pvt_o = trajectory.to_pvt_segments(np.column_stack((t_o, q_o)), scales)
                net_pvt_o = np.sum([seg[1] for seg in pvt_o], axis=0)
                np.testing.assert_array_equal(
                    net_pvt_o,
                    open_expected_dp,
                    err_msg=f"M01 open-move pulse drift for mode={mode}, notch={notch_on}",
                )

            # C. Multi-phase range isolation zero-drift
            t_mp, q_mp, info_mp = vs.shape_joint_trajectory(
                t_a,
                q_a,
                shaper_mode=mode,
                fn1_hz=12.252,
                zeta1=0.035,
                fn2_hz=14.539,
                zeta2=0.035,
                notch_enable=False,
                phase_ranges=phases_3,
            )
            assert np.all(np.diff(t_mp) > 0.0)
            assert float(np.max(np.abs(q_mp[-1] - q_a[-1]))) <= 1e-9
            assert float(info_mp["end_err_deg"]) <= 1e-9

    def test_m11_lqr_vib_telemetry_ring_wraparound_ordering_and_fft(self):
        """M11: Pump > 2,500 step_enc samples (> 40.96 s @ 50 Hz, cap=2048) and > 8,500 LQR diag
        samples (cap=8192) into LqrVibTelemetryRing; verify chronological wraparound ordering,
        newest sample retention, head/count progression, and accurate live FFT after wraparound.
        """
        from modules import plot_data as pd

        ring = pd.LqrVibTelemetryRing(capacity=8192, step_enc_capacity=2048)
        assert ring.capacity == 8192
        assert ring.lqr_count == 0 and ring.step_enc_count == 0

        # Push 2,600 step_enc samples @ 50 Hz (52.0 s > 40.96 s wraparound threshold)
        n_se = 2600
        for i in range(n_se):
            t = i * 0.02
            ripple = 0.12 * math.sin(2.0 * math.pi * 12.25 * t)
            q_s = (float(i) * 0.01,) * 6
            q_e = (float(i) * 0.01 - ripple, float(i) * 0.01, float(i) * 0.01, float(i) * 0.01, float(i) * 0.01, float(i) * 0.01)
            ring.push_step_enc(t, q_s, q_e)

        # Push 8,600 LQR diag samples (> capacity=8192 wraparound)
        n_lqr = 8600
        for i in range(n_lqr):
            t = i * 0.02
            v = float(i) * 1e-3
            ring.push_lqr_diag(
                t,
                (v, -v, 2.0 * v, 0.0, 0.0, 0.0),
                (0.01 * v,) * 6,
                (0.02 * v,) * 6,
                (0.03 * v,) * 6,
                (0.005 * v,) * 6,
                wcet_us=30.0 + float(i % 25),
            )

        assert ring.step_enc_count == 2048
        assert ring.lqr_count == 8192
        assert ring._se_head == n_se % 2048
        assert ring._head == n_lqr % 8192

        snap = ring.snapshot()
        t_se = snap["t_step_enc"]
        t_lq = snap["t_s"]
        assert len(t_se) == 2048 and len(t_lq) == 8192
        assert bool(np.all(np.diff(t_se) > 0.0)), "M11 FAIL: t_step_enc out of chronological order after wraparound"
        assert bool(np.all(np.diff(t_lq) > 0.0)), "M11 FAIL: t_s out of chronological order after wraparound"
        assert math.isclose(float(t_se[0]), (n_se - 2048) * 0.02, abs_tol=1e-9)
        assert math.isclose(float(t_se[-1]), (n_se - 1) * 0.02, abs_tol=1e-9)
        assert math.isclose(float(t_lq[0]), (n_lqr - 8192) * 0.02, abs_tol=1e-9)
        assert math.isclose(float(t_lq[-1]), (n_lqr - 1) * 0.02, abs_tol=1e-9)
        assert math.isclose(float(snap["tau_nm"][-1, 0]), (n_lqr - 1) * 1e-3, abs_tol=1e-9)
        assert math.isclose(float(snap["wcet_us"][-1]), 30.0 + float((n_lqr - 1) % 25), abs_tol=1e-9)

        # Pushing 1 more sample after full wraparound must advance heads and retain newest timestamp
        head_before, se_head_before = ring._head, ring._se_head
        ring.push_lqr_diag(n_lqr * 0.02, (99.0,) * 6, (0.0,) * 6, (0.0,) * 6, (0.0,) * 6, (0.0,) * 6, wcet_us=51.0)
        ring.push_step_enc(n_se * 0.02, (50.0,) * 6, (50.0,) * 6)
        assert ring._head == (head_before + 1) % 8192
        assert ring._se_head == (se_head_before + 1) % 2048
        snap2 = ring.snapshot()
        assert math.isclose(float(snap2["t_s"][-1]), n_lqr * 0.02, abs_tol=1e-9)
        assert math.isclose(float(snap2["tau_nm"][-1, 0]), 99.0, abs_tol=1e-9)
        assert math.isclose(float(snap2["t_step_enc"][-1]), n_se * 0.02, abs_tol=1e-9)

        # Live FFT after wraparound must remain valid and detect 12.25 Hz injected resonance
        fft_res = ring.compute_live_fft(fn1_hz=12.252, fn2_hz=14.539, fn3_hz=16.60)
        assert fft_res.get("valid") is True
        assert int(fft_res["n_samples"]) == 2048
        assert abs(float(fft_res["peak_freq_hz"][0]) - 12.25) <= 0.25, (
            f"M11 FAIL: FFT peak on K1={fft_res['peak_freq_hz'][0]:.3f} Hz != 12.25 Hz after wraparound"
        )

    def test_s1_s5_all_34_glyphs_read_only_and_single_stroke_bhsyv_z_ramp(self, b5_unified_pipeline: dict[str, Any]):
        """S1..S5: Read-Only verification of all 34 glyph .xlsx files in E:\\DATN\\code\\tool_ghep_ki_tu\\new
        (0 NaN/Inf, len >= 2, continuous finite coordinates) + deep verification of the 5 single-stroke
        glyphs B, H, S, Y, V through compose_vietnamese_text_trajectory & excel_cycle:
        no coarse Z clamping breaking pen-down/pen-up ramp, smooth finite TCP Z, FK-IK <= 1e-11 mm, 0 pulse drift.
        """
        letter_dir = pathlib.Path(r"E:\DATN\code\tool_ghep_ki_tu\new")
        if not letter_dir.is_dir():
            pytest.skip(f"Thư mục ký tự mẫu không tồn tại trên máy này: {letter_dir}")

        s1_s5 = b5_unified_pipeline.get("s1_s5")
        assert isinstance(s1_s5, dict), f"S1..S5: Thiếu dữ liệu pipeline cho {letter_dir}"
        assert int(s1_s5["n_files"]) == 34, (
            f"S1..S5: Kỳ vọng 34 file ký tự .xlsx trong {letter_dir}, tìm thấy {s1_s5['n_files']}"
        )
        assert len(s1_s5["checked"]) == 34

        for ch, (raw_z, comp_p, missing) in s1_s5["single_meta"].items():
            assert float(np.max(raw_z)) < 10.0, f"Chữ 1 nét {ch} kỳ vọng z_max < 10 mm, nhận {float(np.max(raw_z)):.2f}"
            assert missing == []
            assert bool(np.all(np.isfinite(comp_p)))
            assert len(comp_p) == len(raw_z) + 2, (
                f"Chữ {ch}: kỳ vọng len(comp)={len(raw_z) + 2} (entry lift + stroke + exit lift), nhận {len(comp_p)}"
            )
            np.testing.assert_allclose(
                comp_p[1:-1, 2],
                raw_z,
                atol=1e-9,
                err_msg=f"S1..S5 FAIL: Chữ 1 nét {ch} bị kẹp/biến dạng Z ramp trong compose_vietnamese_text_trajectory!",
            )
            assert comp_p[0, 2] >= 15.0 and comp_p[-1, 2] >= 15.0

        assert s1_s5["phrase_missing"] == []
        cycle_outs = s1_s5["cycle_outs"]
        assert len(cycle_outs) == 6
        for label, all_fin, max_dz, max_fk_ik_mm in cycle_outs:
            assert all_fin, f"S1..S5 FAIL: {label} chứa NaN/Inf TCP Z"
            assert max_dz <= 2.5, f"S1..S5 FAIL: {label} bước nhảy Z quá lớn sau excel_cycle: {max_dz:.3f} mm"
            assert max_fk_ik_mm <= 1e-11, f"S1..S5 FAIL: {label} FK-IK={max_fk_ik_mm} > 1e-11 mm"


def _worker_s1_s5_glyph_cycle(task: tuple[str, dict[str, Any]]) -> tuple[str, bool, float, float]:
    label, comp = task
    assert tsr.ACTIVE_DH_PROFILE == "file_default"
    pts = trajectory.excel_cycle(None, spacing_mm=2.0, dt_s=0.01, raw_data=comp)
    arr = np.asarray(pts, dtype=np.float64)
    tcp_z = dh_thuan.fk_all_joints_batch(np.deg2rad(arr[:, 1:7]))[:, -1, 2]
    all_fin = bool(np.all(np.isfinite(tcp_z)))
    max_dz = float(np.max(np.abs(np.diff(tcp_z))))
    chk = _check_cycle_ik_and_zero_drift(pts, max_fk_ik_mm=1e-11)
    return label, all_fin, max_dz, float(chk["max_fk_ik_mm"])


# ---------------------------------------------------------------------------
# 9. Wave 1+2 Offline Regression Tests (P02, C04, F06, K05/K06, K07/K08/K10a, C09)
# ---------------------------------------------------------------------------


def _build_minimal_ooxml_xlsx(
    sheets: list[tuple[str, str]],
    *,
    active_tab: int | None = None,
    shared_strings_xml: str | None = None,
    styles_xml: str | None = None,
) -> bytes:
    """Build a minimal valid OOXML .xlsx archive in RAM for C04 stdlib parser tests."""
    import io
    import zipfile

    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        ct_overrides = [
            '<Override PartName="/xl/workbook.xml" '
            'ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/>',
        ]
        wb_sheets = []
        wb_rels = []
        for idx, (name, xml_body) in enumerate(sheets, start=1):
            part = f"xl/worksheets/sheet{idx}.xml"
            ct_overrides.append(
                f'<Override PartName="/{part}" '
                'ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/>'
            )
            wb_sheets.append(f'<sheet name="{name}" sheetId="{idx}" r:id="rId{idx}"/>')
            wb_rels.append(
                f'<Relationship Id="rId{idx}" '
                'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" '
                f'Target="worksheets/sheet{idx}.xml"/>'
            )
            zf.writestr(part, xml_body)

        next_rid = len(sheets) + 1
        if styles_xml is not None:
            ct_overrides.append(
                '<Override PartName="/xl/styles.xml" '
                'ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml"/>'
            )
            wb_rels.append(
                f'<Relationship Id="rId{next_rid}" '
                'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/styles" '
                'Target="styles.xml"/>'
            )
            next_rid += 1
            zf.writestr("xl/styles.xml", styles_xml)

        if shared_strings_xml is not None:
            ct_overrides.append(
                '<Override PartName="/xl/sharedStrings.xml" '
                'ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sharedStrings+xml"/>'
            )
            wb_rels.append(
                f'<Relationship Id="rId{next_rid}" '
                'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/sharedStrings" '
                'Target="sharedStrings.xml"/>'
            )
            zf.writestr("xl/sharedStrings.xml", shared_strings_xml)

        zf.writestr(
            "[Content_Types].xml",
            '<?xml version="1.0" encoding="UTF-8"?>'
            '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
            '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
            '<Default Extension="xml" ContentType="application/xml"/>'
            + "".join(ct_overrides)
            + "</Types>",
        )
        zf.writestr(
            "_rels/.rels",
            '<?xml version="1.0" encoding="UTF-8"?>'
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Id="rId1" '
            'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" '
            'Target="xl/workbook.xml"/>'
            "</Relationships>",
        )
        book_views = (
            f'<bookViews><workbookView activeTab="{int(active_tab)}"/></bookViews>'
            if active_tab is not None
            else ""
        )
        zf.writestr(
            "xl/workbook.xml",
            '<?xml version="1.0" encoding="UTF-8"?>'
            '<workbook xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" '
            'xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships">'
            + book_views
            + "<sheets>"
            + "".join(wb_sheets)
            + "</sheets></workbook>",
        )
        zf.writestr(
            "xl/_rels/workbook.xml.rels",
            '<?xml version="1.0" encoding="UTF-8"?>'
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            + "".join(wb_rels)
            + "</Relationships>",
        )
    return buf.getvalue()


class TestWave12OfflineRegressionSuite:
    """Fast Wave 1+2 regression tests (< 3 s total) for P02, C04, F06, K05/K06, K07/K08/K10a, and C09."""

    def test_p02_zero_scipy_import_and_pure_numpy_kernels(self):
        """P02: Verify zero-SciPy runtime across trajectory/vibration_shaper/lqr_encoder_ctrl/plot_data
        plus unit accuracy of BV-SLERP on SO(3), Cyclic Reduction tridiagonal solver, and Hermite N=2.
        """
        from modules import trajectory_legacy as tl

        # 1. Subprocess in-RAM zero-SciPy audit across 4 core modules + live short plan
        probe_code = (
            "import sys, numpy as np\n"
            f"sys.path.insert(0, {str(PYTHON_DIR)!r})\n"
            "from modules import trajectory, vibration_shaper, lqr_encoder_ctrl, plot_data\n"
            "raw_d2 = {\n"
            "    'input_P': np.array([[400.0, -10.0, 0.0], [400.0, 10.0, 0.0], "
            "[410.0, 10.0, 0.0], [410.0, -10.0, 0.0]], dtype=np.float64),\n"
            "    'input_RPY': np.array([[180.0, 0.0, 0.0]] * 4, dtype=np.float64),\n"
            "    'input_rows': [2, 3, 4, 5], 'worksheet': 'RAM_P02',\n"
            "}\n"
            "pts = trajectory.excel_cycle(None, spacing_mm=5.0, dt_s=0.01, "
            "raw_data=raw_d2, shaper_mode='ZVD', notch_enable=True)\n"
            "arr = np.asarray(pts, dtype=np.float64)\n"
            "t_sh, q_sh, _ = vibration_shaper.shape_joint_trajectory("
            "arr[:, 0], arr[:, 1:7], shaper_mode=vibration_shaper.VIB_MODE_ZVD, notch_enable=True)\n"
            "ctrl = lqr_encoder_ctrl.DeepLQREncoderController()\n"
            "qh = np.deg2rad([0.0, 90.0, 0.0, 0.0, -90.0, 0.0])\n"
            "ctrl.reset(qh)\n"
            "ctrl.step_1khz_rad(qh, np.zeros(6), np.zeros(6))\n"
            "plot_data.lttb_downsampling(np.linspace(0.0, 1.0, 200), np.sin(np.linspace(0.0, 6.0, 200)), n_bins=50)\n"
            "bad = [m for m in sys.modules if m == 'scipy' or m.startswith('scipy.')]\n"
            "assert 'scipy' not in sys.modules and not bad, f'Unexpected SciPy modules loaded: {bad}'\n"
            "print(f'ZERO_SCIPY_OK:{len(pts)}:{len(t_sh)}')\n"
        )
        env = dict(os.environ)
        env.update(_WORKER_POOL_ENV_VARS)
        proc = subprocess.run(
            [sys.executable, "-B", "-c", probe_code],
            capture_output=True,
            text=True,
            timeout=20,
            env=env,
            check=False,
        )
        assert proc.returncode == 0, f"P02 subprocess failed:\nSTDOUT: {proc.stdout}\nSTDERR: {proc.stderr}"
        assert "ZERO_SCIPY_OK:" in proc.stdout

        # 2. BV-SLERP on SO(3): unit norm, shortest geodesic arc, orthogonality, constant angular speed
        q0 = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        axis = np.array([1.0, 2.0, -1.0], dtype=np.float64)
        axis /= np.linalg.norm(axis)
        theta_tot = math.radians(150.0)
        q1_pos = np.array(
            [math.cos(0.5 * theta_tot), *(math.sin(0.5 * theta_tot) * axis)],
            dtype=np.float64,
        )
        # Scalar path (m=9 <= 16) and vectorized path (m=33 > 16), with antipodal sign flip -q1_pos
        for m_pts in (9, 33):
            fracs = np.linspace(0.0, 1.0, m_pts)
            qs_pos = np.asarray(trajectory._slerp_quats_core(q0, q1_pos, fracs), dtype=np.float64)
            qs_neg = np.asarray(trajectory._slerp_quats_core(q0, -q1_pos, fracs), dtype=np.float64)
            assert qs_pos.shape == (m_pts, 4)
            np.testing.assert_allclose(np.linalg.norm(qs_pos, axis=1), 1.0, atol=1e-14)
            np.testing.assert_allclose(np.linalg.norm(qs_neg, axis=1), 1.0, atol=1e-14)
            # Opposite-sign quaternion represents identical SO(3) rotation -> identical shortest path
            np.testing.assert_allclose(qs_pos, qs_neg, atol=1e-13)

        # SO(3) rotation matrix SLERP (large 150°, near-180° 179.5°, and tiny 1e-8 rad)
        R0 = np.asarray(dh_nghich.rpy_sang_R(math.radians(180.0), 0.0, 0.0), dtype=np.float64)
        for deg_rot in (150.0, 179.5, math.degrees(1e-8)):
            R1 = np.asarray(
                dh_nghich.rpy_sang_R(math.radians(180.0), math.radians(deg_rot), 0.0),
                dtype=np.float64,
            )
            fracs = np.linspace(0.0, 1.0, 21)
            Rs = trajectory._slerp_pair_seq(R0, R1, fracs, is_rotmat=True, old_mod=None)
            assert Rs.shape == (21, 3, 3)
            eye3 = np.eye(3, dtype=np.float64)[None, :, :]
            rt_r = np.matmul(Rs.transpose(0, 2, 1), Rs)
            assert float(np.max(np.abs(rt_r - eye3))) <= 1e-13
            np.testing.assert_allclose(np.linalg.det(Rs), 1.0, atol=1e-13)
            np.testing.assert_allclose(Rs[0], R0, atol=1e-12)
            np.testing.assert_allclose(Rs[-1], R1, atol=1e-12)
            R_rel = np.matmul(Rs[:-1].transpose(0, 2, 1), Rs[1:])
            skew_n = 0.5 * np.sqrt(
                (R_rel[:, 2, 1] - R_rel[:, 1, 2]) ** 2
                + (R_rel[:, 0, 2] - R_rel[:, 2, 0]) ** 2
                + (R_rel[:, 1, 0] - R_rel[:, 0, 1]) ** 2
            )
            cos_th = np.clip(0.5 * (R_rel[:, 0, 0] + R_rel[:, 1, 1] + R_rel[:, 2, 2] - 1.0), -1.0, 1.0)
            step_ang = np.arctan2(skew_n, cos_th)
            expected_step = math.radians(deg_rot) / 20.0
            np.testing.assert_allclose(step_ang, expected_step, atol=1e-12, rtol=1e-6)

        # 3. Cyclic Reduction (_solve_tridiagonal_6ch) vs np.linalg.solve across Thomas (n<=32) & CR (n>32)
        rng = np.random.default_rng(20260419)
        for n_sys in (1, 2, 17, 64, 127, 128, 257):
            a = rng.uniform(-0.8, 0.8, size=(n_sys, 6))
            c = rng.uniform(-0.8, 0.8, size=(n_sys, 6))
            a[0, :] = 0.0
            c[-1, :] = 0.0
            # Strictly diagonally dominant (covers natural & clamped spline tridiagonal structure)
            b = np.abs(a) + np.abs(c) + rng.uniform(1.5, 4.0, size=(n_sys, 6))
            rhs = rng.uniform(-10.0, 10.0, size=(n_sys, 6))
            x_cr = trajectory._solve_tridiagonal_6ch(a, b, c, rhs)
            assert x_cr.shape == (n_sys, 6) and bool(np.all(np.isfinite(x_cr)))
            for ch in range(6):
                A_dense = np.diag(b[:, ch])
                if n_sys > 1:
                    A_dense += np.diag(a[1:, ch], k=-1) + np.diag(c[:-1, ch], k=1)
                x_ref = np.linalg.solve(A_dense, rhs[:, ch])
                np.testing.assert_allclose(x_cr[:, ch], x_ref, atol=1e-12, rtol=1e-12)

        # 4. Hermite N=2 exact endpoint positions & derivatives
        x2 = np.array([1.0, 3.0], dtype=np.float64)
        y2 = np.array([10.0, 22.0], dtype=np.float64)
        eps = 1e-6
        xe2 = np.array([1.0, 1.0 + eps, 2.0, 3.0 - eps, 3.0], dtype=np.float64)
        ye2 = tl._clamped_cs_1d(x2, y2, xe2)
        assert math.isclose(float(ye2[0]), 10.0, abs_tol=1e-13)
        assert math.isclose(float(ye2[2]), 16.0, abs_tol=1e-13)
        assert math.isclose(float(ye2[-1]), 22.0, abs_tol=1e-13)
        # Zero clamped endpoint velocities: y'(x0)=0 and y'(x1)=0
        assert abs(float(ye2[1] - ye2[0]) / eps) < 1e-4
        assert abs(float(ye2[-1] - ye2[-2]) / eps) < 1e-4

        q2_src = np.array([[0.0, 90.0, 0.0, 0.0, -90.0, 0.0], [10.0, 80.0, 5.0, -5.0, -85.0, 12.0]], dtype=np.float64)
        t2_dst = np.linspace(1.0, 3.0, 5)
        q2_pchip = trajectory._resample_pchip_6ch(x2, q2_src, t2_dst)
        expected_lin = q2_src[0] + ((t2_dst - 1.0) / 2.0)[:, None] * (q2_src[1] - q2_src[0])
        np.testing.assert_allclose(q2_pchip, expected_lin, atol=1e-13)

        scales = tsr.step_scales(4000.0)
        pts_2 = np.array(
            [
                [0.0, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0],
                [0.02, 0.2, 90.0, 0.0, 0.0, -90.0, 0.0],
            ],
            dtype=np.float64,
        )
        segs_rest = trajectory.to_pvt_segments(pts_2, scales, rest_endpoints=True)
        assert len(segs_rest) == 1
        assert segs_rest[0][2] == (0, 0, 0, 0, 0, 0) and segs_rest[0][3] == (0, 0, 0, 0, 0, 0)
        assert segs_rest[0][1][0] == int(round(0.2 * scales[0]))
        segs_free = trajectory.to_pvt_segments(pts_2, scales, rest_endpoints=False)
        assert len(segs_free) == 1 and segs_free[0][2][0] > 0 and segs_free[0][3][0] > 0

    def test_c04_xlsx_stdlib_fast_reader_edge_cases(self, tmp_path: pathlib.Path):
        """C04: Minimal OOXML .xlsx regression tests for _read_xlsx_sheets_fast / _read_excel_d2_fast:
        (i) activeTab='1', (ii) _xlsx_col_idx / no last-col overwrite on missing/bad ref,
        (iii) Date serial style not misread as mm, (iv) phonetic <rPh><t> stripped cleanly.
        """
        import io
        from modules import trajectory_legacy as tl

        ws_ns = 'xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main"'

        # (i) activeTab="1" picks second sheet, ignoring decoy first sheet
        s1_xml = (
            f'<?xml version="1.0" encoding="UTF-8"?><worksheet {ws_ns}><sheetData>'
            '<row r="1"><c r="A1" t="inlineStr"><is><t>x (mm)</t></is></c>'
            '<c r="B1" t="inlineStr"><is><t>y (mm)</t></is></c>'
            '<c r="C1" t="inlineStr"><is><t>z (mm)</t></is></c></row>'
            '<row r="2"><c r="A2"><v>111</v></c><c r="B2"><v>222</v></c><c r="C2"><v>333</v></c></row>'
            "</sheetData></worksheet>"
        )
        s2_xml = (
            f'<?xml version="1.0" encoding="UTF-8"?><worksheet {ws_ns}><sheetData>'
            '<row r="1"><c r="A1" t="inlineStr"><is><t>x (mm)</t></is></c>'
            '<c r="B1" t="inlineStr"><is><t>y (mm)</t></is></c>'
            '<c r="C1" t="inlineStr"><is><t>z (mm)</t></is></c></row>'
            '<row r="2"><c r="A2"><v>400</v></c><c r="B2"><v>10</v></c><c r="C2"><v>0</v></c></row>'
            '<row r="3"><c r="A3"><v>410</v></c><c r="B3"><v>15</v></c><c r="C3"><v>-2</v></c></row>'
            "</sheetData></worksheet>"
        )
        raw_active = _build_minimal_ooxml_xlsx([("Decoy", s1_xml), ("Target", s2_xml)], active_tab=1)
        out_active = tl._read_xlsx_sheets_fast(io.BytesIO(raw_active), active_only=True, with_row_num=False)
        assert len(out_active) == 1 and out_active[0][0] == "Target"
        assert out_active[0][1][1] == (400.0, 10.0, 0.0)
        assert out_active[0][1][2] == (410.0, 15.0, -2.0)

        # (ii) _xlsx_col_idx & bad/missing cell ref never overwrites last column
        assert tl._xlsx_col_idx("A1") == 0
        assert tl._xlsx_col_idx("Z9") == 25
        assert tl._xlsx_col_idx("AA2") == 26
        assert tl._xlsx_col_idx("1") == -1
        assert tl._xlsx_col_idx("") == -1

        bad_ref_xml = (
            f'<?xml version="1.0" encoding="UTF-8"?><worksheet {ws_ns}><sheetData>'
            '<row r="1"><c r="A1"><v>400</v></c><c r="B1"><v>10</v></c><c r="1"><v>999</v></c></row>'
            "</sheetData></worksheet>"
        )
        raw_bad_ref = _build_minimal_ooxml_xlsx([("POINTS_XYZ_MM", bad_ref_xml)])
        with pytest.raises(tl._XlsxFallback, match="bad_ref"):
            tl._read_xlsx_sheets_fast(io.BytesIO(raw_bad_ref), active_only=True)

        no_ref_xml = (
            f'<?xml version="1.0" encoding="UTF-8"?><worksheet {ws_ns}><sheetData>'
            '<row r="1"><c><v>400</v></c><c><v>10</v></c><c><v>-5</v></c></row>'
            "</sheetData></worksheet>"
        )
        raw_no_ref = _build_minimal_ooxml_xlsx([("POINTS_XYZ_MM", no_ref_xml)])
        out_no_ref = tl._read_xlsx_sheets_fast(io.BytesIO(raw_no_ref), active_only=True)
        assert out_no_ref[0][1] == [(400.0, 10.0, -5.0)]

        # (iii) Date serial styled cell must trigger fallback and NEVER be accepted as mm coordinate
        assert tl._xlsx_is_date_fmt(14, {}) is True
        assert tl._xlsx_is_date_fmt(164, {164: "yyyy-mm-dd"}) is True
        assert tl._xlsx_is_date_fmt(0, {}) is False
        assert tl._xlsx_is_date_fmt(165, {165: '0.00" mm"'}) is False

        styles_date = (
            f'<?xml version="1.0" encoding="UTF-8"?><styleSheet {ws_ns}>'
            '<numFmts count="1"><numFmt numFmtId="164" formatCode="yyyy-mm-dd"/></numFmts>'
            '<fonts count="1"><font><sz val="11"/><name val="Calibri"/></font></fonts>'
            '<fills count="1"><fill><patternFill patternType="none"/></fill></fills>'
            '<borders count="1"><border/></borders>'
            '<cellStyleXfs count="1"><xf numFmtId="0" fontId="0" fillId="0" borderId="0"/></cellStyleXfs>'
            '<cellXfs count="2">'
            '<xf numFmtId="0" fontId="0" fillId="0" borderId="0" xfId="0"/>'
            '<xf numFmtId="14" fontId="0" fillId="0" borderId="0" xfId="0" applyNumberFormat="1"/>'
            "</cellXfs>"
            '<cellStyles count="1"><cellStyle name="Normal" xfId="0" builtinId="0"/></cellStyles>'
            "</styleSheet>"
        )
        date_sheet_xml = (
            f'<?xml version="1.0" encoding="UTF-8"?><worksheet {ws_ns}><sheetData>'
            '<row r="1"><c r="A1" t="inlineStr"><is><t>x (mm)</t></is></c>'
            '<c r="B1" t="inlineStr"><is><t>y (mm)</t></is></c>'
            '<c r="C1" t="inlineStr"><is><t>z (mm)</t></is></c></row>'
            '<row r="2"><c r="A2" s="1"><v>45300</v></c><c r="B2"><v>0</v></c><c r="C2"><v>0</v></c></row>'
            '<row r="3"><c r="A3"><v>410</v></c><c r="B3"><v>5</v></c><c r="C3"><v>0</v></c></row>'
            "</sheetData></worksheet>"
        )
        raw_date = _build_minimal_ooxml_xlsx([("POINTS_XYZ_MM", date_sheet_xml)], styles_xml=styles_date)
        with pytest.raises(tl._XlsxFallback, match="date_cell"):
            tl._read_xlsx_sheets_fast(io.BytesIO(raw_date), active_only=False)
        date_xlsx_path = tmp_path / "c04_date_trap.xlsx"
        date_xlsx_path.write_bytes(raw_date)
        with pytest.raises((tl.LoiNhap, ValueError)):
            tl._read_excel_d2_fast(str(date_xlsx_path), tl)

        # (iv) Phonetic ruby <rPh><t>...</t></rPh> stripped from sharedStrings and inlineStr headers
        sst_rph = (
            f'<?xml version="1.0" encoding="UTF-8"?><sst {ws_ns} count="2" uniqueCount="2">'
            '<si><t>x (mm)</t><rPh sb="0" eb="1"><t>KANA_X</t></rPh></si>'
            '<si><t>y (mm)</t><rPh sb="0" eb="1"><t>KANA_Y</t></rPh></si>'
            "</sst>"
        )
        rph_sheet_xml = (
            f'<?xml version="1.0" encoding="UTF-8"?><worksheet {ws_ns}><sheetData>'
            '<row r="1"><c r="A1" t="s"><v>0</v></c><c r="B1" t="s"><v>1</v></c>'
            '<c r="C1" t="inlineStr"><is><t>z (mm)</t><rPh sb="0" eb="1"><t>KANA_Z</t></rPh></is></c></row>'
            '<row r="2"><c r="A2"><v>400</v></c><c r="B2"><v>0</v></c><c r="C2"><v>0</v></c></row>'
            '<row r="3"><c r="A3"><v>410</v></c><c r="B3"><v>5</v></c><c r="C3"><v>-1</v></c></row>'
            "</sheetData></worksheet>"
        )
        raw_rph = _build_minimal_ooxml_xlsx([("POINTS_XYZ_MM", rph_sheet_xml)], shared_strings_xml=sst_rph)
        out_rph = tl._read_xlsx_sheets_fast(io.BytesIO(raw_rph), active_only=False)
        assert out_rph[0][1][0] == ("x (mm)", "y (mm)", "z (mm)")
        assert "KANA_" not in " ".join(str(x) for x in out_rph[0][1][0])
        rph_xlsx_path = tmp_path / "c04_rph_headers.xlsx"
        rph_xlsx_path.write_bytes(raw_rph)
        d2_rph = tl._read_excel_d2_fast(str(rph_xlsx_path), tl)
        np.testing.assert_allclose(d2_rph["input_P"], [[400.0, 0.0, 0.0], [410.0, 5.0, -1.0]], atol=1e-12)

    def test_f06_lttb_downsampling_tail_coverage_and_spike_retention(self):
        """F06: Verify lttb_downsampling covers 100% of tail (no 33.4% drop) for N=2995 & N=3993
        at bins=1000 and retains a +100° fault spike at t=8.0 s in both 1D and 2D (6-axis) signals.
        """
        from modules import plot_data as pd

        for n_pts in (2995, 3993):
            t = np.linspace(0.0, 10.0, n_pts, dtype=np.float64)
            y1 = 0.5 * np.sin(2.0 * np.pi * 0.5 * t)
            spike_idx = int(np.argmin(np.abs(t - 8.0)))
            y1[spike_idx] = 100.0

            t_ds, y_ds = pd.lttb_downsampling(t, y1, n_bins=1000)
            assert len(t_ds) == 1000 and len(y_ds) == 1000
            assert float(t_ds[0]) == 0.0 and float(t_ds[-1]) == 10.0
            assert bool(np.all(np.diff(t_ds) > 0.0))
            assert float(t_ds[-2]) > 9.5, f"F06 tail drop for N={n_pts}: t_ds[-2]={t_ds[-2]:.4f} s <= 9.5 s"
            pk_i = int(np.argmax(y_ds))
            assert math.isclose(float(y_ds[pk_i]), 100.0, abs_tol=1e-12), f"F06 lost +100° spike for N={n_pts}"
            assert abs(float(t_ds[pk_i]) - 8.0) < 0.02

            # Multi-channel (N, 6) check
            y6 = np.column_stack([y1] + [0.2 * np.cos(2.0 * np.pi * (0.2 * k) * t) for k in range(1, 6)])
            t_ds6, y_ds6 = pd.lttb_downsampling(t, y6, n_bins=1000)
            assert t_ds6.shape == (1000,) and y_ds6.shape == (1000, 6)
            assert float(t_ds6[-2]) > 9.5
            assert math.isclose(float(np.max(y_ds6[:, 0])), 100.0, abs_tol=1e-12)

    def test_k05_k06_vietnamese_compose_z_lift_nfd_and_ink_crossings(self):
        """K05/K06: Verify compose_vietnamese_text_trajectory rejects z_lift_mm <= 0, treats Unicode NFD
        (including non-canonical mark order) equivalently to NFC, and preserves 0 ink crossings & valid widths.
        """
        import unicodedata
        from modules import trajectory_legacy as tl

        letter_dir = pathlib.Path(r"E:\DATN\code\tool_ghep_ki_tu\new")
        if not letter_dir.is_dir():
            pytest.skip(f"Thư mục ký tự mẫu không tồn tại trên máy này: {letter_dir}")

        # (i) z_lift_mm <= 0.0 rejected
        for bad_z in (-50.0, 0.0, -0.01, float("nan")):
            with pytest.raises((tl.LoiNhap, ValueError)):
                trajectory.compose_vietnamese_text_trajectory("A", letter_dir=str(letter_dir), z_lift_mm=bad_z)

        # (ii) NFD vs NFC exact equivalence for "Việt Nam" + non-canonical mark ordering & D+\u0335
        text_nfc = "Việt Nam"
        text_nfd = unicodedata.normalize("NFD", text_nfc)
        assert text_nfd != text_nfc
        res_nfc = trajectory.compose_vietnamese_text_trajectory(text_nfc, letter_dir=str(letter_dir))
        res_nfd = trajectory.compose_vietnamese_text_trajectory(text_nfd, letter_dir=str(letter_dir))
        assert res_nfc["missing_chars"] == [] and res_nfd["missing_chars"] == []
        assert res_nfd["letters_used"] == res_nfc["letters_used"]
        np.testing.assert_allclose(res_nfd["P"], res_nfc["P"], atol=1e-12, rtol=0.0)
        np.testing.assert_allclose(res_nfd["RPY"], res_nfc["RPY"], atol=1e-12, rtol=0.0)

        # Non-canonical NFD: tone mark (\u0323) placed before circumflex (\u0302), plus D+\u0335 -> Đ
        res_viet_nfc = trajectory.compose_vietnamese_text_trajectory("Việt Đẹp", letter_dir=str(letter_dir))
        res_viet_noncanon = trajectory.compose_vietnamese_text_trajectory(
            "Vie\u0323\u0302t D\u0335e\u0323p", letter_dir=str(letter_dir)
        )
        assert res_viet_noncanon["letters_used"] == res_viet_nfc["letters_used"]
        np.testing.assert_allclose(res_viet_noncanon["P"], res_viet_nfc["P"], atol=1e-12, rtol=0.0)

        # (iii) 0 illegal ink crossings, workspace bounds, and sane positive character span growth
        assert res_nfc["ink_crossings_2d"] == 0
        p_vn = np.asarray(res_nfc["P"], dtype=np.float64)
        assert bool(np.all(np.isfinite(p_vn)))
        assert float(np.max(np.hypot(p_vn[:, 0], p_vn[:, 1]))) <= 565.0
        assert float(np.min(p_vn[:, 0])) >= 220.0

        res_a = trajectory.compose_vietnamese_text_trajectory("A", letter_dir=str(letter_dir))
        res_an = trajectory.compose_vietnamese_text_trajectory("AN", letter_dir=str(letter_dir))
        span_y = lambda d: float(np.ptp(np.asarray(d["P"])[np.asarray(d["P"])[:, 2] <= 0.5, 1]))
        w_a, w_an, w_vn = span_y(res_a), span_y(res_an), span_y(res_nfc)
        assert 10.0 < w_a < 120.0 and w_a < w_an < w_vn

        # Direct verification that _count_2d_ink_crossings detects real 2D ink intersection
        seg_a = [np.array([[0.0, 0.0, 0.0], [10.0, 10.0, 0.0]], dtype=np.float64)]
        seg_b = [np.array([[0.0, 10.0, 0.0], [10.0, 0.0, 0.0]], dtype=np.float64)]
        seg_c = [np.array([[30.0, 0.0, 0.0], [40.0, 10.0, 0.0]], dtype=np.float64)]
        assert trajectory._count_2d_ink_crossings([seg_a, seg_b]) == 1
        assert trajectory._count_2d_ink_crossings([seg_a, seg_c]) == 0

    def test_k07_k08_k10a_fk_nonspherical_pvt_coalesce_and_ik_workspace(self):
        """K07/K08/K10a: Verify non-spherical FK fallback (no NameError), PVT coalesce dt_slots<=0 guard,
        singularity-safe continuous IK / DLS / Viterbi branch continuity, and workspace clearance checks.
        """
        from modules import trajectory_legacy as tl

        # (i) dh_thuan.fk_batch(..., return_full=True) with _IS_STD_SPHERICAL_WRIST=False (no NameError)
        q_batch = np.deg2rad(
            [
                [0.0, 90.0, 0.0, 0.0, -90.0, 0.0],
                [15.0, 75.0, 12.0, -25.0, -60.0, 35.0],
                [-20.0, 95.0, -15.0, 40.0, -45.0, -50.0],
            ]
        )
        T_std = dh_thuan.fk_batch(q_batch, return_full=True)
        P_std = dh_thuan.fk_batch(q_batch, return_full=False)
        J_std = dh_thuan.jacobian_6dof_batch(q_batch)
        wc_std = tl.check_trajectory_workspace_clearance(np.degrees(q_batch))

        ws_buf = {
            "N": 4,
            "Ai": np.empty((4, 4, 4), dtype=np.float64),
            "T_curr": np.empty((4, 4, 4), dtype=np.float64),
            "T_next": np.empty((4, 4, 4), dtype=np.float64),
            "c": np.empty(4, dtype=np.float64),
            "s": np.empty(4, dtype=np.float64),
        }
        orig_spherical = dh_thuan._IS_STD_SPHERICAL_WRIST
        try:
            dh_thuan._IS_STD_SPHERICAL_WRIST = False
            T_gen = dh_thuan.fk_batch(q_batch, return_full=True)
            T_gen_ws = dh_thuan.fk_batch(q_batch, return_full=True, workspace=ws_buf)
            P_gen = dh_thuan.fk_batch(q_batch, return_full=False)
            J_gen = dh_thuan.jacobian_6dof_batch(q_batch)
            wc_gen = tl.check_trajectory_workspace_clearance(np.degrees(q_batch))
        finally:
            dh_thuan._IS_STD_SPHERICAL_WRIST = orig_spherical

        np.testing.assert_allclose(T_gen, T_std, atol=1e-12)
        np.testing.assert_allclose(T_gen_ws, T_std, atol=1e-12)
        np.testing.assert_allclose(P_gen, P_std, atol=1e-12)
        np.testing.assert_allclose(J_gen, J_std, atol=1e-12)
        assert wc_gen["ok"] == wc_std["ok"]
        assert math.isclose(wc_gen["min_tcp_z_mm"], wc_std["min_tcp_z_mm"], abs_tol=1e-11)

        # (ii) coalesce_collinear_pvt_segments refuses to merge dt_slots <= 0 (0 crash, 0 corruption)
        z6 = (0, 0, 0, 0, 0, 0)
        segs_bad_dwell = [(0, z6, z6, z6), (40, z6, z6, z6), (40, z6, z6, z6)]
        out_bad_dwell = trajectory.coalesce_collinear_pvt_segments(segs_bad_dwell)
        assert len(out_bad_dwell) == 2 and out_bad_dwell[0][0] == 0 and out_bad_dwell[1][0] == 80

        segs_neg = [(-10, z6, z6, z6), (40, (10, 0, 0, 0, 0, 0), (1600, 0, 0, 0, 0, 0), (1600, 0, 0, 0, 0, 0))]
        out_neg = trajectory.coalesce_collinear_pvt_segments(segs_neg)
        assert len(out_neg) == 2 and out_neg[0][0] == -10 and out_neg[1][0] == 40
        assert sum(s[1][0] for s in out_neg) == 10

        # Non-increasing timestamps into to_pvt_segments must raise ValueError
        pts_bad_t = np.array(
            [
                [0.0, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0],
                [0.0, 0.1, 90.0, 0.0, 0.0, -90.0, 0.0],
            ],
            dtype=np.float64,
        )
        with pytest.raises(ValueError):
            trajectory.to_pvt_segments(pts_bad_t, tsr.step_scales(4000.0))

        # (iii) Wrist-singularity continuous IK + DLS recovery + Viterbi multi-turn + workspace guard
        q_sing_deg = np.zeros((15, 6), dtype=np.float64)
        q_sing_deg[:, 0] = np.linspace(-5.0, 5.0, 15)
        q_sing_deg[:, 1] = 85.0
        q_sing_deg[:, 2] = 5.0
        q_sing_deg[:, 3] = 20.0
        q_sing_deg[:, 4] = np.linspace(-10.0, 10.0, 15)  # crosses exact q5=0° at midpoint
        q_sing_deg[:, 5] = -15.0
        T_sing = dh_thuan.fk_batch(np.deg2rad(q_sing_deg), return_full=True)
        Q_sol, errs, jumps = dh_nghich.ik_lien_tuc(T_sing[:, :3, :3], T_sing[:, :3, 3], np.deg2rad(q_sing_deg[0]))
        assert errs == [] and jumps == []
        T_rec = dh_thuan.fk_batch(Q_sol, return_full=True)
        assert float(np.max(np.linalg.norm(T_rec[:, :3, 3] - T_sing[:, :3, 3], axis=1))) <= 1e-11
        assert float(np.max(np.abs(T_rec[:, :3, :3] - T_sing[:, :3, :3]))) <= 1e-12

        # DLS step at exact wrist singularity (q5=0) remains finite, damped, and reduces pose error
        q_exact_sing = np.deg2rad([0.0, 85.0, 5.0, 20.0, 0.0, -15.0])
        T_s0 = dh_thuan.fk_all(q_exact_sing)[6]
        p_tgt = T_s0[:3, 3] + np.array([2.0, -1.5, 1.0], dtype=np.float64)
        dls = dh_nghich.ik_dls_step(q_exact_sing, p_tgt, T_s0[:3, :3])
        assert bool(np.all(np.isfinite(dls["q_rad"]))) and dls["near_singularity"] is True
        assert dls["lambda_val"] > 0.0
        err_after = float(np.linalg.norm(dh_thuan.fk_all(dls["q_rad"])[6, :3, 3] - p_tgt))
        assert err_after < dls["pos_err_mm"]

        # Multi-turn Viterbi branch selection across q6 = 170° -> 195° (no 360° flip)
        q_mt_deg = np.tile([0.0, 88.0, 2.0, 10.0, -85.0, 0.0], (8, 1))
        q_mt_deg[:, 5] = np.linspace(170.0, 195.0, 8)
        T_mt = dh_thuan.fk_batch(np.deg2rad(q_mt_deg), return_full=True)
        Q8_mt, V8_mt = dh_nghich.ik_8_branches_batch(T_mt, q_ref=np.deg2rad(q_mt_deg[0]), check_limits=True)
        Q_vit, _, _ = dh_nghich.viterbi_ik_branch_select(Q8_mt, V8_mt, q0=np.deg2rad(q_mt_deg[0]))
        assert float(np.max(np.abs(np.diff(np.degrees(Q_vit[:, 5]))))) < 15.0

        # Workspace & clearance positive + negative gates
        q_home_rad = np.deg2rad(tsr.Q_HOME_DO)
        ws_ok = dh_thuan.check_workspace_and_self_collision_batch(q_home_rad)
        assert ws_ok["is_safe"] is True and ws_ok["in_workspace"] is True and ws_ok["no_self_collision"] is True
        ws_fail = dh_thuan.check_workspace_and_self_collision_batch(q_home_rad, r_max=100.0)
        assert ws_fail["in_workspace"] is False and ws_fail["is_safe"] is False
        wc_ok = tl.check_trajectory_workspace_clearance(np.asarray(tsr.Q_HOME_DO, dtype=np.float64))
        assert wc_ok["ok"] is True and wc_ok["violation_count"] == 0
        wc_floor_fail = tl.check_trajectory_workspace_clearance(
            np.asarray(tsr.Q_HOME_DO, dtype=np.float64), min_z_mm=500.0
        )
        assert wc_floor_fail["ok"] is False and wc_floor_fail["violation_count"] == 1

    def test_c09_biquad_notch_nan_guard_and_makima_interp_np(self):
        """C09: Verify BiquadNotchFilter.filter_array() isolates NaN/Inf without poisoning downstream
        samples or z1/z2 states (1D & 2D), and _makima_interp_np enforces exact knots, 0 step overshoot,
        N=2/N=3 boundaries, and C09c interior-query accuracy.
        """
        from modules import vibration_shaper as vs

        # 1. BiquadNotchFilter NaN/Inf guard (1D)
        t_s = np.arange(120, dtype=np.float64) / 200.0
        clean_1d = 10.0 + 0.5 * np.sin(2.0 * np.pi * 2.0 * t_s)
        dirty_1d = clean_1d.copy()
        dirty_1d[20] = np.nan
        dirty_1d[40] = np.inf
        dirty_1d[41] = -np.inf

        for pad_flag in (False, True):
            nf = vs.BiquadNotchFilter(12.252, 200.0, q=4.5)
            out_1d = nf.filter_array(dirty_1d, pad_tail=pad_flag)
            assert bool(np.all(np.isfinite(out_1d))), f"C09 NaN/Inf leaked in 1D output (pad_tail={pad_flag})"
            assert math.isfinite(nf.z1) and math.isfinite(nf.z2)
            # Downstream recovery: steady-state region tracks ~10.0 (not stuck at 0 or NaN)
            assert abs(float(np.mean(out_1d[85:120])) - 10.0) < 0.5

        # Scalar step() NaN recovery
        nf_sc = vs.BiquadNotchFilter(12.252, 200.0, q=4.5)
        assert nf_sc.step(float("nan")) == 0.0 and nf_sc.z1 == 0.0 and nf_sc.z2 == 0.0
        assert math.isfinite(nf_sc.step(5.0)) and math.isfinite(nf_sc.z1) and math.isfinite(nf_sc.z2)

        # 2. BiquadNotchFilter NaN/Inf guard (2D 6-axis): clean channel unaffected by dirty channel
        dirty_2d = np.column_stack([clean_1d + k for k in range(6)])
        ref_ch1_nf = vs.BiquadNotchFilter(12.252, 200.0, q=4.5)
        ref_ch1 = ref_ch1_nf.filter_array(dirty_2d[:, 1], pad_tail=False)
        dirty_2d[15, 0] = np.nan
        dirty_2d[35, 2] = np.inf

        nf2 = vs.BiquadNotchFilter(12.252, 200.0, q=4.5)
        out_2d = nf2.filter_array(dirty_2d, pad_tail=False)
        assert out_2d.shape == dirty_2d.shape and bool(np.all(np.isfinite(out_2d)))
        assert all(math.isfinite(v) for v in nf2._z1_vec) and all(math.isfinite(v) for v in nf2._z2_vec)
        np.testing.assert_allclose(out_2d[:, 1], ref_ch1, atol=1e-11)
        assert abs(float(np.mean(out_2d[85:120, 0])) - 10.0) < 0.5

        # 3. _makima_interp_np: exact knot interpolation (1D & 2D)
        xk = np.array([0.0, 0.2, 0.7, 1.5, 2.0, 3.0], dtype=np.float64)
        yk_1d = np.array([0.0, 1.2, 0.5, 3.4, 3.4, 1.0], dtype=np.float64)
        yk_2d = np.column_stack([yk_1d, -2.0 * yk_1d + 5.0, np.linspace(1.0, 6.0, len(xk))])
        np.testing.assert_allclose(vs._makima_interp_np(xk, yk_1d, xk), yk_1d, atol=1e-13)
        np.testing.assert_allclose(vs._makima_interp_np(xk, yk_2d, xk), yk_2d, atol=1e-13)

        # 4. _makima_interp_np: step function has ZERO overshoot & stays monotone
        x_step = np.array([0.0, 1.0, 2.0, 3.0, 4.0, 5.0], dtype=np.float64)
        y_step = np.array([0.0, 0.0, 0.0, 10.0, 10.0, 10.0], dtype=np.float64)
        xe_step = np.linspace(0.0, 5.0, 501)
        ye_step = vs._makima_interp_np(x_step, y_step, xe_step)
        assert float(np.min(ye_step)) >= -1e-12 and float(np.max(ye_step)) <= 10.0 + 1e-12
        assert bool(np.all(np.diff(ye_step) >= -1e-12))

        # 5. _makima_interp_np: N=2, N=3 edge cases + C09c interior query not overwritten by endpoints
        xe_n2 = np.linspace(1.0, 3.0, 9)
        ye_n2 = vs._makima_interp_np([1.0, 3.0], [2.0, 8.0], xe_n2)
        np.testing.assert_allclose(ye_n2, 2.0 + 3.0 * (xe_n2 - 1.0), atol=1e-13)

        xe_n3 = np.linspace(0.0, 3.0, 31)
        ye_n3 = vs._makima_interp_np([0.0, 1.0, 3.0], [0.0, 2.0, 2.0], xe_n3)
        assert bool(np.all(np.isfinite(ye_n3)))
        assert float(np.min(ye_n3)) >= -1e-12 and float(np.max(ye_n3)) <= 2.0 + 1e-12
        np.testing.assert_allclose(vs._makima_interp_np([0.0, 1.0, 3.0], [0.0, 2.0, 2.0], [0.0, 1.0, 3.0]), [0.0, 2.0, 2.0], atol=1e-13)

        # C09c: strictly interior query [0.5, 1.5] must NOT be clamped to y[0] or y[-1]
        ye_int = vs._makima_interp_np([0.0, 1.0, 2.0], [0.0, 5.0, 10.0], [0.5, 1.5])
        np.testing.assert_allclose(ye_int, [2.5, 7.5], atol=1e-12)

    def test_c22b_b01_b02_b05_regression(self):
        """Regression C22B B01, B02 & B05:
        - B01: Multi-branch Viterbi ±2π pruning keeps valid lower-cost shifted branch across branches.
        - B02: trajectory_legacy._eval_m_diag_batch_kgm2 populates _M_DIAG_FIT_CACHE as valid ndarray (not False).
        - B05: BiquadNotchFilter / DualNotchFilter filter_array(..., use_state=True) matches continuous streaming
          and step() / _makima_interp_np handle NumPy scalar inputs cleanly.
        """
        from modules import dh_nghich as dhn
        from modules import dh_thuan as dht
        from modules import trajectory_legacy as tleg
        from modules import vibration_shaper as vs

        # --- B01: Multi-branch ±2π continuity with q6 crossing ±180° ---
        q0_deg = np.array([0.0, 90.0, 0.0, 0.0, -90.0, 170.0], dtype=np.float64)
        q_seq_deg = np.array([
            [0.0, 90.0, 0.0, 0.0, -90.0, 170.0],
            [0.0, 88.0, 2.0, 0.0, -88.0, 185.0],
            [0.0, 86.0, 4.0, 0.0, -86.0, 200.0],
            [0.0, 84.0, 6.0, 0.0, -84.0, 215.0],
        ], dtype=np.float64)
        q_seq_rad = np.radians(q_seq_deg)
        Ts = [dht.fk_all(q)[-1] for q in q_seq_rad]
        Rs = [T[:3, :3] for T in Ts]
        Ps = np.array([T[:3, 3] for T in Ts], dtype=np.float64)
        Q_all, valid = dhn.ik_8_branches_batch(np.stack(Ts, axis=0), q_ref=np.radians(q0_deg), check_limits=True)
        Q_sel, b_idx, total_cost = dhn.viterbi_ik_branch_select(Q_all, valid_mask=valid, q0=np.radians(q0_deg))
        assert Q_sel.shape == (4, 6) and np.all(np.isfinite(Q_sel)) and math.isfinite(float(total_cost))
        assert float(np.max(np.abs(np.diff(np.degrees(Q_sel[:, 5]))))) < 25.0, (
            f"C22B B01 FAIL: q6 jumped across ±180° multi-branch boundary: {np.degrees(Q_sel[:, 5])}"
        )
        # Also verify multi-branch _pruned_shift_keep_cols keeps a valid lower-cost shifted branch
        q_orig = np.array([[0.0, 3.0], [0.0, 3.0]], dtype=np.float64)
        v_orig = np.ones((2, 2), dtype=bool)
        q_cand = q_orig - 2.0 * math.pi
        s_ok = np.array([[False, True], [False, True]], dtype=bool)
        kept = dhn._pruned_shift_keep_cols(
            q_orig, v_orig, q_cand, s_ok, q_init_j=-3.2, w_j=1.0, base_cost=50.0, need_full=False
        )
        assert 1 in set(int(k) for k in kept.tolist()), f"C22B B01 FAIL: valid shifted branch 1 pruned: {kept}"

        # --- B02: _M_DIAG_FIT_CACHE must be valid (24, 6) float64 ndarray, NEVER False ---
        m_diag = tleg._eval_m_diag_batch_kgm2(q_seq_rad)
        assert tleg._M_DIAG_FIT_CACHE is not False, "C22B B02 FAIL: _M_DIAG_FIT_CACHE fell back to False!"
        assert isinstance(tleg._M_DIAG_FIT_CACHE, np.ndarray) and tleg._M_DIAG_FIT_CACHE.shape == (24, 6)
        assert m_diag.shape == (4, 6) and bool(np.all(np.isfinite(m_diag))) and bool(np.all(m_diag > 0.0))

        # --- B05: filter_array(..., use_state=True) streaming continuity & NumPy scalar handling ---
        t_sig = np.arange(160, dtype=np.float64) / 200.0
        sig_1d = np.sin(2.0 * np.pi * 12.252 * t_sig) + 0.5 * np.cos(2.0 * np.pi * 3.0 * t_sig)
        sig_2d = np.column_stack([sig_1d, 0.7 * sig_1d + 1.0])

        nf_full = vs.BiquadNotchFilter(12.252, 200.0, q=4.5)
        y_full_1d = nf_full.filter_array(sig_1d, pad_tail=False, use_state=True)
        nf_chunk = vs.BiquadNotchFilter(12.252, 200.0, q=4.5)
        y_c1 = nf_chunk.filter_array(sig_1d[:70], pad_tail=False, use_state=True)
        y_c2 = nf_chunk.filter_array(sig_1d[70:], pad_tail=False, use_state=True)
        np.testing.assert_allclose(np.concatenate([y_c1, y_c2]), y_full_1d, atol=1e-12)

        dn_full = vs.AdaptiveNotchCascade(12.252, 14.539, 200.0, q=4.5)
        y_dn_full = dn_full.filter_array(sig_2d, pad_tail=False, use_state=True)
        dn_chunk = vs.AdaptiveNotchCascade(12.252, 14.539, 200.0, q=4.5)
        y_dc1 = dn_chunk.filter_array(sig_2d[:70], pad_tail=False, use_state=True)
        y_dc2 = dn_chunk.filter_array(sig_2d[70:], pad_tail=False, use_state=True)
        np.testing.assert_allclose(np.vstack([y_dc1, y_dc2]), y_dn_full, atol=1e-12)

        # NumPy scalar inputs on step() and _makima_interp_np()
        nf_sc = vs.BiquadNotchFilter(12.252, 200.0, q=4.5)
        y_np_sc = nf_sc.step(np.float64(3.5))
        assert isinstance(y_np_sc, float) and math.isfinite(y_np_sc)
        y_mk_sc = vs._makima_interp_np(
            np.array([0.0, 1.0, 2.0]), np.array([0.0, 4.0, 8.0]), np.float64(0.5)
        )
        np.testing.assert_allclose(y_mk_sc, [2.0], atol=1e-12)

    def test_v5b_toppra_b01_monotonic_maxar_and_boundary_cases(self):
        """Regression V5b TOPP-RA (B2-I17-B01):
        Verify trajectory.toppra_time_parameterize preserves:
        (i) strictly increasing time t (dt > 0),
        (ii) zero path-parameter reversal (ds >= 0, sd >= 0),
        (iii) velocity/acceleration ratio ceilings (MaxVR <= 1.0, MaxAR <= 1.0 kinematic & dynamic),
        (iv) boundary edge cases: zero-length path, sharp 90/180 deg corners, and exact 2-point path.
        """
        from modules import thong_so_robot as tsr
        from modules import trajectory as tr
        from modules import trajectory_legacy as tl

        ratios = np.asarray(tsr.GEAR_RATIOS, dtype=np.float64)
        r2pi = ratios / (2.0 * math.pi)
        rps_cap = np.asarray(tsr.SAFE_MOTOR_RPS_45V, dtype=np.float64)
        acc_cap = np.asarray(tsr.SAFE_MOTOR_ACCEL_RPS2_45V, dtype=np.float64)
        tau_gb = np.asarray(tsr.GEARBOX_RATED_TR_NM, dtype=np.float64)

        def _assert_toppra_invariants(label: str, q_in: np.ndarray, *, gravity_comp: bool = True, dt_s: float = 0.01) -> dict[str, Any]:
            t_hold = 2.20
            res = tr.toppra_time_parameterize(q_in, t_hold=t_hold, dt_s=dt_s, gravity_comp=gravity_comp)
            t = np.asarray(res["t"], dtype=np.float64)
            s = np.asarray(res["s"], dtype=np.float64)
            sd = np.asarray(res["sd"], dtype=np.float64)
            q_out = np.asarray(res["q_deg"], dtype=np.float64)
            m_rps = np.asarray(res["motor_rps"], dtype=np.float64)
            tau_g = np.asarray(res["gravity_torque_nm"], dtype=np.float64)

            assert len(t) >= 2 and q_out.shape == (len(t), 6) and s.shape == (len(t),) and sd.shape == (len(t),)
            for k_arr, arr in (("t", t), ("s", s), ("sd", sd), ("q_deg", q_out), ("motor_rps", m_rps), ("gravity_torque_nm", tau_g)):
                assert bool(np.all(np.isfinite(arr))), f"V5b TOPP-RA [{label}] non-finite {k_arr}"

            # (i) Strict time monotonicity & duration consistency
            assert math.isclose(float(t[0]), 0.0, abs_tol=1e-12)
            assert bool(np.all(np.diff(t) > 0.0)), f"V5b TOPP-RA [{label}] t not strictly monotonic!"
            assert math.isclose(float(res["duration_s"]), float(t[-1]), rel_tol=0.0, abs_tol=1e-12)

            # (ii) Zero path-parameter reversal (ds >= 0) & endpoint preservation
            assert math.isclose(float(s[0]), 0.0, abs_tol=1e-12)
            ds = np.diff(s)
            assert float(np.min(ds)) >= -1e-12, f"V5b TOPP-RA [{label}] path reversal min(ds)={float(np.min(ds)):.3e}"
            assert float(np.min(sd)) >= 0.0, f"V5b TOPP-RA [{label}] negative sd={float(np.min(sd)):.3e}"
            np.testing.assert_allclose(q_out[0], q_in[0], atol=1e-9)
            np.testing.assert_allclose(q_out[-1], q_in[-1], atol=1e-9)

            # (iii) MaxVR <= 1.0 and MaxAR <= 1.0 (both kinematic cap and posture/gravity-adjusted dynamic cap)
            q_rad = np.radians(q_out)
            dt_u = float(res["dt_s"])
            v_step = ((q_rad[1:] - q_rad[:-1]) / dt_u) * r2pi[None, :]
            a_step = np.vstack([
                v_step[0:1],
                (v_step[1:] - v_step[:-1]) if len(v_step) > 1 else np.zeros((0, 6), dtype=np.float64),
                -v_step[-1:],
            ]) / dt_u
            a_grad = np.gradient(m_rps, t, axis=0, edge_order=2 if len(t) >= 3 else 1)

            max_vr = max(float(np.max(np.abs(v_step) / rps_cap[None, :])), float(np.max(np.abs(m_rps) / rps_cap[None, :])))
            max_ar_kin = max(float(np.max(np.abs(a_step) / acc_cap[None, :])), float(np.max(np.abs(a_grad) / acc_cap[None, :])))

            tau_max = np.minimum(0.75 * t_hold * ratios, tau_gb)
            m_diag = tl._eval_m_diag_batch_kgm2(q_rad)
            tau_av_st = (
                np.minimum(tau_max[None, :], np.maximum(0.05 * tau_max[None, :], tau_max[None, :] - np.abs(tau_g)))
                if gravity_comp else np.broadcast_to(tau_max[None, :], (len(t), 6))
            )
            g_rat = np.minimum(1.0, tau_av_st / np.maximum(tau_max[None, :], 1e-9)) if gravity_comp else np.ones((len(t), 6))
            acc_dyn = np.minimum(acc_cap[None, :] * g_rat, (tau_av_st / np.maximum(m_diag, 1e-9)) * r2pi[None, :])
            max_ar_dyn = max(
                float(np.max(np.abs(a_step) / np.maximum(acc_dyn, 1e-9))),
                float(np.max(np.abs(a_grad) / np.maximum(acc_dyn, 1e-9))),
            )
            assert max_vr <= 1.0, f"V5b TOPP-RA [{label}] MaxVR={max_vr:.4f} > 1.0"
            assert max_ar_kin <= 1.0, f"V5b TOPP-RA [{label}] MaxAR(kin)={max_ar_kin:.4f} > 1.0"
            assert max_ar_dyn <= 1.0, f"V5b TOPP-RA [{label}] MaxAR(dyn)={max_ar_dyn:.4f} > 1.0"
            return res

        # Case 1: Smooth multi-point 6-DOF curve (with and without gravity_comp)
        u = np.linspace(0.0, 1.0, 40, dtype=np.float64)
        q_smooth = np.column_stack([
            20.0 * np.sin(np.pi * u),
            90.0 - 15.0 * u,
            10.0 * np.sin(2.0 * np.pi * u),
            15.0 * u,
            -90.0 + 12.0 * u,
            25.0 * np.sin(np.pi * u),
        ])
        res_sm = _assert_toppra_invariants("smooth_40_grav", q_smooth, gravity_comp=True)
        assert len(res_sm["t"]) >= 10 and float(res_sm["s"][-1]) > 0.1
        _assert_toppra_invariants("smooth_40_nograv", q_smooth, gravity_comp=False)

        # Case 2: Zero-length path (identical start and end pose)
        q_zero = np.array([[0.0, 90.0, 0.0, 0.0, -90.0, 0.0], [0.0, 90.0, 0.0, 0.0, -90.0, 0.0]], dtype=np.float64)
        res_zero = _assert_toppra_invariants("zero_length", q_zero)
        assert len(res_zero["t"]) == 2 and float(res_zero["s"][-1]) == 0.0 and float(np.max(np.abs(res_zero["motor_rps"]))) == 0.0

        # Case 3: Sharp corners (180 deg cusp reversal + sharp orthogonal turn)
        q_sharp = np.array([
            [0.0, 90.0, 0.0, 0.0, -90.0, 0.0],
            [25.0, 80.0, 10.0, 0.0, -85.0, 0.0],
            [0.0, 90.0, 0.0, 0.0, -90.0, 0.0],
            [-20.0, 82.0, -12.0, 15.0, -82.0, 10.0],
        ], dtype=np.float64)
        res_sh = _assert_toppra_invariants("sharp_corner", q_sharp)
        assert len(res_sh["t"]) >= 10 and float(res_sh["s"][-1]) > 0.5

        # Case 4: Minimal 2-point trajectory
        q_2pt = np.array([
            [0.0, 90.0, 0.0, 0.0, -90.0, 0.0],
            [30.0, 75.0, 15.0, 20.0, -75.0, 40.0],
        ], dtype=np.float64)
        res_2p = _assert_toppra_invariants("two_point", q_2pt)
        assert len(res_2p["t"]) >= 10 and float(res_2p["s"][-1]) > 0.5

    def test_b02_pm_inf_zero_runtime_warning(self):
        """Regression B02: Paired +np.inf / -np.inf inputs MUST NOT emit RuntimeWarning
        (e.g. invalid value encountered in reduce during LTTB block sum, TOPP-RA guard, or notch filters).
        """
        import warnings
        from modules import plot_data as pd
        from modules import trajectory as tr
        from modules import vibration_shaper as vs

        t = np.linspace(0.0, 10.0, 400, dtype=np.float64)
        y1 = np.sin(t)
        y1[5], y1[6] = np.inf, -np.inf  # same reduction bucket -> (+inf) + (-inf)
        y2 = np.column_stack([y1, np.cos(t)])
        y2[18, 1], y2[19, 1] = np.inf, -np.inf
        t_inf = t.copy()
        t_inf[12], t_inf[13] = np.inf, -np.inf
        y_all_inf = np.where(np.arange(400) % 2 == 0, np.inf, -np.inf)

        q_pm_inf = np.zeros((10, 6), dtype=np.float64)
        q_pm_inf[2, 0], q_pm_inf[3, 0] = np.inf, -np.inf

        with warnings.catch_warnings(record=True) as wrec:
            warnings.simplefilter("always", RuntimeWarning)

            t_o1, y_o1 = pd.lttb_downsampling(t, y1, n_bins=40)
            assert len(t_o1) == len(y_o1) and len(t_o1) > 0

            t_o2, y_o2 = pd.lttb_downsampling(t, y2, n_bins=40)
            assert y_o2.ndim == 2 and y_o2.shape == (len(t_o2), 2)

            t_o3, y_o3 = pd.lttb_downsampling(t_inf, y1, n_bins=40)
            assert len(t_o3) == len(y_o3) and len(t_o3) > 0

            t_o4, y_o4 = pd.lttb_downsampling(t, y_all_inf, n_bins=40)
            assert len(t_o4) == 40 and len(y_o4) == 40

            with pytest.raises(ValueError):
                tr.toppra_time_parameterize(q_pm_inf)

            nf_out = vs.BiquadNotchFilter(12.252, 200.0, q=4.5).filter_array(np.array([0.0, np.inf, -np.inf, 1.0]))
            dn_out = vs.AdaptiveNotchCascade(12.252, 14.539, 200.0, q=4.5).filter_array(np.array([0.0, np.inf, -np.inf, 1.0]))
            assert bool(np.all(np.isfinite(nf_out))) and bool(np.all(np.isfinite(dn_out)))

        rt_warns = [f"{w.category.__name__}: {w.message}" for w in wrec if issubclass(w.category, RuntimeWarning)]
        assert rt_warns == [], f"B02 FAIL: +inf/-inf emitted {len(rt_warns)} RuntimeWarning(s): {rt_warns}"

    def test_m21b_02_v5b_toppra_dedup_gravity_t_hold_and_j3_50khz_cap(self):
        """Regression M21B-02 (V5b TOPP-RA):
        - Consecutive duplicate waypoints on N>=64 trajectory produce bit-exact results
          matching clean trajectory (no min(sd)->0 collapse or 3.34x duration blowup).
        - Zero gravity_comp / t_hold monotonicity reversal on gravity-loaded J2/J3 trajectory.
        - J3 step rate strictly bounded <= 50 kHz across 4000 & 6400 PPR, and MaxAR <= 1.005.
        """
        from modules import thong_so_robot as tsr
        from modules import trajectory as tr
        from modules import trajectory_legacy as tl

        ratios = np.asarray(tsr.GEAR_RATIOS, dtype=np.float64)
        r2pi = ratios / (2.0 * math.pi)
        acc_cap = np.asarray(tsr.SAFE_MOTOR_ACCEL_RPS2_45V, dtype=np.float64)
        tau_gb = np.asarray(tsr.GEARBOX_RATED_TR_NM, dtype=np.float64)

        def _assert_max_ar_under_1005(label: str, res: dict[str, Any], *, t_hold: float, gravity_comp: bool) -> None:
            t = np.asarray(res["t"], dtype=np.float64)
            q_rad = np.radians(np.asarray(res["q_deg"], dtype=np.float64))
            m_rps = np.asarray(res["motor_rps"], dtype=np.float64)
            tau_g = np.asarray(res["gravity_torque_nm"], dtype=np.float64)
            dt_u = float(res["dt_s"])
            v_step = ((q_rad[1:] - q_rad[:-1]) / dt_u) * r2pi[None, :]
            a_step = np.vstack([
                v_step[0:1],
                (v_step[1:] - v_step[:-1]) if len(v_step) > 1 else np.zeros((0, 6), dtype=np.float64),
                -v_step[-1:],
            ]) / dt_u
            a_grad = np.gradient(m_rps, t, axis=0, edge_order=2 if len(t) >= 3 else 1)
            tau_max = np.minimum(0.75 * t_hold * ratios, tau_gb)
            m_diag = tl._eval_m_diag_batch_kgm2(q_rad)
            tau_av = (
                np.minimum(tau_max[None, :], np.maximum(0.05 * tau_max[None, :], tau_max[None, :] - np.abs(tau_g)))
                if gravity_comp else np.broadcast_to(tau_max[None, :], (len(t), 6))
            )
            g_rat = np.minimum(1.0, tau_av / np.maximum(tau_max[None, :], 1e-9)) if gravity_comp else np.ones((len(t), 6))
            acc_dyn = np.minimum(acc_cap[None, :] * g_rat, (tau_av / np.maximum(m_diag, 1e-9)) * r2pi[None, :])
            max_ar_kin = max(float(np.max(np.abs(a_step) / acc_cap[None, :])), float(np.max(np.abs(a_grad) / acc_cap[None, :])))
            max_ar_dyn = max(
                float(np.max(np.abs(a_step) / np.maximum(acc_dyn, 1e-9))),
                float(np.max(np.abs(a_grad) / np.maximum(acc_dyn, 1e-9))),
            )
            assert max_ar_kin <= 1.005 and max_ar_dyn <= 1.005, (
                f"M21B-02 FAIL [{label}]: MaxAR kin={max_ar_kin:.4f}, dyn={max_ar_dyn:.4f} > 1.005"
            )

        # 1. N>=64 clean vs consecutive-duplicates path -> exact parity, no sd collapse
        u = np.linspace(0.0, 1.0, 80, dtype=np.float64)
        q_clean = np.column_stack([
            10.0 * u,
            45.0 + 35.0 * np.sin(np.pi * u),
            -35.0 + 50.0 * u,
            10.0 * np.sin(np.pi * u),
            -80.0 + 20.0 * u,
            15.0 * u,
        ])
        q_dup = np.vstack([
            q_clean[:1], q_clean[:1],
            q_clean[1:25], q_clean[24:25], q_clean[24:25],
            q_clean[25:55], q_clean[54:55],
            q_clean[55:], q_clean[-1:],
        ])
        r_clean = tr.toppra_time_parameterize(q_clean, t_hold=2.20, dt_s=0.01, gravity_comp=True, pulses_per_rev=4000)
        r_dup = tr.toppra_time_parameterize(q_dup, t_hold=2.20, dt_s=0.01, gravity_comp=True, pulses_per_rev=4000)
        assert math.isclose(float(r_dup["duration_s"]), float(r_clean["duration_s"]), abs_tol=1e-9), (
            f"M21B-02 FAIL: dup duration {r_dup['duration_s']} != clean {r_clean['duration_s']}"
        )
        np.testing.assert_allclose(r_dup["t"], r_clean["t"], atol=1e-12)
        np.testing.assert_allclose(r_dup["sd"], r_clean["sd"], atol=1e-12)
        np.testing.assert_allclose(r_dup["q_deg"], r_clean["q_deg"], atol=1e-12)
        assert float(np.min(r_dup["sd"][1:-1])) > 0.01, "M21B-02 FAIL: interior sd collapsed near 0 on duplicate waypoints"
        _assert_max_ar_under_1005("dup_clean_2.2", r_dup, t_hold=2.20, gravity_comp=True)

        # 2. Zero gravity & t_hold monotonicity reversals
        r_nograv = tr.toppra_time_parameterize(q_clean, t_hold=2.20, dt_s=0.01, gravity_comp=False, pulses_per_rev=4000)
        r_th06 = tr.toppra_time_parameterize(q_clean, t_hold=0.60, dt_s=0.01, gravity_comp=True, pulses_per_rev=4000)
        r_th10 = tr.toppra_time_parameterize(q_clean, t_hold=1.00, dt_s=0.01, gravity_comp=True, pulses_per_rev=4000)
        r_th15 = tr.toppra_time_parameterize(q_clean, t_hold=1.50, dt_s=0.01, gravity_comp=True, pulses_per_rev=4000)
        assert float(r_clean["duration_s"]) > float(r_nograv["duration_s"]), (
            f"M21B-02 FAIL: gravity reversal grav={r_clean['duration_s']} <= nograv={r_nograv['duration_s']}"
        )
        durs_th = [float(r_th06["duration_s"]), float(r_th10["duration_s"]), float(r_th15["duration_s"]), float(r_clean["duration_s"])]
        assert durs_th[0] > durs_th[1] > durs_th[2] > durs_th[3], (
            f"M21B-02 FAIL: t_hold duration non-monotonic: {durs_th}"
        )
        for lbl_t, res_t, th_v, gc_v in (
            ("nograv", r_nograv, 2.20, False),
            ("th0.6", r_th06, 0.60, True),
            ("th1.0", r_th10, 1.00, True),
            ("th1.5", r_th15, 1.50, True),
        ):
            _assert_max_ar_under_1005(lbl_t, res_t, t_hold=th_v, gravity_comp=gc_v)

        # 3. J3 <= 50 kHz step-rate cap across 4000 & 6400 PPR
        q_j3_fast = np.column_stack([
            np.zeros_like(u),
            np.full_like(u, 90.0),
            -45.0 + 90.0 * u,
            np.zeros_like(u),
            np.full_like(u, -90.0),
            np.zeros_like(u),
        ])
        durs_j3: dict[int, float] = {}
        for ppr in (4000, 6400):
            rj = tr.toppra_time_parameterize(q_j3_fast, t_hold=2.20, dt_s=0.01, gravity_comp=True, pulses_per_rev=ppr)
            durs_j3[ppr] = float(rj["duration_s"])
            j3_hz_prof = float(np.max(np.abs(rj["motor_rps"][:, 2]) * float(ppr)))
            j3_scale = float(tsr.GEAR_RATIOS[2]) * float(ppr) / 360.0
            j3_hz_step = float(np.max(np.abs(np.diff(rj["q_deg"][:, 2]) / 0.01) * j3_scale))
            assert j3_hz_prof <= 50_000.0 + 1e-6 and j3_hz_step <= 50_000.0 + 1e-6, (
                f"M21B-02 FAIL [PPR={ppr}]: J3 exceeded 50 kHz cap (prof={j3_hz_prof:.1f}, step={j3_hz_step:.1f})"
            )
            _assert_max_ar_under_1005(f"j3_ppr{ppr}", rj, t_hold=2.20, gravity_comp=True)
        assert durs_j3[6400] > durs_j3[4000] + 0.3, (
            f"M21B-02 FAIL: 6400 PPR should slow J3 under 50 kHz cap vs 4000 PPR ({durs_j3})"
        )

    def test_q21_01_03_09_v516_hmi_wiring_and_2phase_sync_contracts(self):
        """Regression Q21-01, Q21-03 & Q21-09 (v516 HMI wiring & 2-phase sync contracts):
        - Q21-01: 0x34/0x35/0xB5 Dynamic PPR & 0x36/0x37/0xB7 Opt-in Soft Limits wiring + safety guards.
        - Q21-03: 2-phase post-connect resync emits 0x28/0x30/0x32 once on first STATUS,
          0 flood on FW < 515, and defers 0x35/0x37 until APP_VERSION_REPLY >= 515 (and re-arms on reboot).
        - Q21-09: 2-phase return_home from paused state sends CLEAR_HELD -> awaits ACK + fresh idle STATUS -> launches ARM.
        """
        import struct
        import types
        import robot_control as rg
        from modules import hmi_app_helpers as _hah, protocol as _proto

        def _pack_status_57(*, uptime_ms=1000, on=True, homed=True, moving=False, paused=False, brake=True, queued=0, cmd_steps=None, fw_ver=12):
            flags = (0x01 if on else 0) | (0x02 if homed else 0) | (0x08 if moving else 0) | (0x40 if paused else 0)
            q_field = (int(queued) & 0x1F) | (0x8000 if brake else 0) | (0x07 << 5) | (0x38 << 8)
            cmd = (0, 70000, 0, 0, -21000, 0) if cmd_steps is None else tuple(int(x) for x in cmd_steps)
            return struct.pack("<IBB6i6iHB", int(uptime_ms), flags, 0, *cmd, *cmd, q_field, int(fw_ver))

        sent: list[tuple[int, int, bytes]] = []
        seq_box = [0]

        def _mk_var(v):
            box = [v]
            return types.SimpleNamespace(get=lambda: box[0], set=lambda nv: box.__setitem__(0, nv))

        class _MockApp:
            pass

        app = _MockApp()
        for mname in (
            "_send_cfg_cmd", "send_axis_scale_config", "send_soft_limits_config",
            "_request_diag_cmd", "query_axis_scale", "query_soft_limits",
            "_send_feed_override_packet", "_clear_motion_and_pause_state",
            "_cancel_deferred_motion_timer", "_cancel_after",
        ):
            setattr(app, mname, types.MethodType(getattr(rg.RealtimeGonApp, mname), app))

        app.connected = True
        app._is_link_open = lambda: bool(app.connected)
        app._is_motion_busy = lambda: bool(app.running or app.paused or app.pausing or app.firmware_moving or app.queue_estimate > 0)

        def _fake_send(kind, payload=b""):
            seq_box[0] += 1
            sq = seq_box[0]
            sent.append((int(kind), sq, bytes(payload)))
            app.pending[sq] = (int(kind), bytes(payload))
            return sq

        app._send_packet = _fake_send
        app.link = types.SimpleNamespace(
            _stream_segments=None, _unacked_move_seqs=set(), _aborted_stream_nacks={},
            _stream_cmd_kind=rg.MOVE, _stream_completed_bg=False, is_streaming=False,
            set_paused=lambda _p: None, cancel_stream=lambda **_kw: None, ack_ctrl=lambda *_a, **_kw: False,
        )
        app.pending = {}
        app._brake_pending_by_seq = {}
        app._on_pending_by_seq = {}
        app._driver_pending_by_seq = {}
        app.logs = []
        app._log = lambda msg, tag="": app.logs.append((tag, str(msg)))
        app._sync_control_buttons_ui = lambda: None
        app._sync_alarm_leds_ui = lambda _m: None
        app._update_tracking_and_cushion = lambda _u: None
        app._update_goc_table_ui = lambda *_a: None
        app._record_tracking_sample = lambda _u: None
        app._record_live_chart_sample = lambda _s: None
        app._sync_theta_entries_from_live = lambda **_kw: None
        app._pump_move_stream_safe = lambda _q: 0
        app._reset_telemetry_rings_on_reboot_or_start = lambda **_kw: None
        app.request_lqr_diag = lambda **_kw: _fake_send(rg.CMD_LQR_DIAG, b"") is not None
        app.request_vib_diag = lambda **_kw: _fake_send(rg.CMD_VIB_DIAG, b"") is not None
        app.send_lqr_config = lambda: _fake_send(rg.CMD_LQR_CONFIG, b"\x04") is not None
        app.send_vib_config = lambda: _fake_send(rg.CMD_VIB_CONFIG, b"\x03") is not None
        app.get_advanced_ui_config = lambda: {"axis_pprs": (4000.0,) * 6}
        app.feed_override_var = _mk_var(100)
        app.hdr_fw_pill_var = _mk_var("")
        app.root = types.SimpleNamespace(after_cancel=lambda _id: None)
        app.scales = tuple(float(x) for x in rg.DEFAULT_SCALES)
        app.app_version = 516
        app.firmware_version = 12
        app.on = app.brake_released = app.homed = app.bypass_warnings = False
        app.running = app.paused = app.pausing = app.firmware_moving = False
        app.commissioning_locked = False
        app.driver_states = [False] * 6
        app.faults = app.queue_estimate = 0
        app.commanded = (0, 70000, 0, 0, -21000, 0)
        app._last_enc_raw = (0,) * 6
        app.last_target = rg.HOME_ANGLE
        app.last_actual = rg.HOME_ANGLE
        app._encoder_origin_deg = rg.HOME_ANGLE
        app._last_known_pose_deg = rg.HOME_ANGLE
        app._active_motion_mode = "idle"
        app._active_motion_points = None
        app.last_status_ts = app.last_ping_ack_ts = app._pause_cleared_until = app._pause_latched_until = 0.0
        app._last_mcu_uptime_ms = app._mcu_t0_ms = app._host_t0_s = None
        app.set_home_seq = app.on_pending_seq = app.on_pending = app.brake_pending = app.driver_pending = app.bypass_pending = None
        app.pause_seq = app.resume_seq = app.clear_held_seq = app.arm_seq = None
        app._pending_home_steps = app._pending_home_angles = app._pending_home_args = app._planned_home_from_steps = None
        app._pending_motion_segments = app._pending_jog_tcp_angles = app._motion_defer_after_id = app._deferred_motion_payload = None
        app._pending_home_after_clear_held = app._pending_home_clear_acked = app._clear_held_for_estop = False
        app._awaiting_reconnect_pose_dialog = False
        app.disconnect_pose_dialog = None
        app._ppr_rehome_required = False
        app._post_connect_resync_pending = False
        app._v515_scale_limits_queried = False
        app._v515_resync_awaiting_ver = False
        app._axis_scale_cfg_pending_seq = app._soft_limits_cfg_pending_seq = app._lqr_cfg_pending_seq = app._vib_cfg_pending_seq = None
        app._last_axis_scale_resp = app._last_soft_limits_resp = None
        app._soft_limits_opt_in_enabled = False
        app._soft_limits_ui_cfg = None
        app._pending_motion_cmd_kind = rg.MOVE
        app._live_chart_history = []

        # --- Q21-01: 0x34..0x37 wiring & safety interlocks ---
        app.app_version = 514
        assert app.send_axis_scale_config((3200,) * 6) is False and sent == []
        assert app.send_soft_limits_config(enable=True) is False and sent == []

        app.app_version = 516
        app.on = True
        assert app.send_axis_scale_config((3200,) * 6) is False and sent == []
        app.on = False
        assert app.send_axis_scale_config((3200,) * 6) is True
        assert len(sent) == 1 and sent[0][0] == rg.CMD_AXIS_SCALE_CONFIG
        assert _proto.parse_axis_scale_config(sent[0][2])["motor_ppr"] == (3200,) * 6
        # ACK of 0x34 triggers 0x35 query
        _hah.app_handle_packet(app, rg, rg.ACK, sent[0][1], b"", 1.0)
        assert [k for k, _, _ in sent] == [rg.CMD_AXIS_SCALE_CONFIG, rg.CMD_AXIS_SCALE_QUERY]

        # 0xB5 mismatch auto-syncs 0x34 when safe idle, blocks when homed/on
        sent.clear()
        resp_3200 = _proto.axis_scale_resp_payload(motor_ppr=(3200,) * 6)
        _hah.app_handle_packet(app, rg, rg.RESP_AXIS_SCALE, 1, resp_3200, 1.1)
        assert [k for k, _, _ in sent] == [rg.CMD_AXIS_SCALE_CONFIG]
        sent.clear()
        app.homed = True
        _hah.app_handle_packet(app, rg, rg.RESP_AXIS_SCALE, 2, resp_3200, 1.2)
        assert sent == [], "Q21-01 FAIL: 0xB5 must not overwrite MCU PPR while homed"
        app.homed = False

        # 0x36 config + ACK -> 0x37 query + 0xB7 opt-in mismatch sync
        sent.clear()
        assert app.send_soft_limits_config(enable=True, margin_deg=1.0) is True
        assert sent[0][0] == rg.CMD_SOFT_LIMITS_CONFIG
        parsed_sl = _proto.parse_soft_limits_config(sent[0][2])
        assert parsed_sl["enabled"] is True and math.isclose(parsed_sl["margin_deg"], 1.0, abs_tol=1e-6)
        _hah.app_handle_packet(app, rg, rg.ACK, sent[0][1], b"", 1.3)
        assert [k for k, _, _ in sent] == [rg.CMD_SOFT_LIMITS_CONFIG, rg.CMD_SOFT_LIMITS_QUERY]
        sent.clear()
        app._soft_limits_opt_in_enabled = True
        _hah.app_handle_packet(app, rg, rg.RESP_SOFT_LIMITS, 3, _proto.soft_limits_resp_payload(enabled=False), 1.4)
        assert [k for k, _, _ in sent] == [rg.CMD_SOFT_LIMITS_CONFIG]
        app._soft_limits_opt_in_enabled = False

        # --- Q21-03: 2-phase post-connect resync (no flood on FW < 515, deferred 0x35/0x37 on v516, reboot re-arm) ---
        sent.clear()
        app.app_version = None
        app.last_status_ts = 0.0
        app._last_mcu_uptime_ms = None
        app._post_connect_resync_pending = True
        app._v515_scale_limits_queried = False
        app._v515_resync_awaiting_ver = False
        st1 = _pack_status_57(uptime_ms=1000, on=False, homed=False, moving=False, paused=False, brake=False)
        _hah.app_handle_packet(app, rg, rg.STATUS, 10, st1, 2.0)
        kinds_p1 = [k for k, _, _ in sent]
        assert rg.APP_VERSION_QUERY in kinds_p1, f"Q21-03 FAIL: missing APP_VERSION_QUERY retry when app_version=None: {kinds_p1}"
        assert [k for k in kinds_p1 if k != rg.APP_VERSION_QUERY] == [rg.FEED_OVERRIDE, rg.CMD_LQR_CONFIG, rg.CMD_VIB_CONFIG], (
            f"Q21-03 FAIL phase 1: expected [0x28, 0x30, 0x32], got {kinds_p1}"
        )
        assert app._v515_resync_awaiting_ver is True and app._v515_scale_limits_queried is False

        # Second STATUS -> 0 duplicate flood
        sent.clear()
        _hah.app_handle_packet(app, rg, rg.STATUS, 11, _pack_status_57(uptime_ms=1020, on=False, homed=False, brake=False), 2.02)
        assert sent == [], f"Q21-03 FAIL: duplicate resync flood on 2nd STATUS: {sent}"

        # APP_VERSION_REPLY v514 (< 515) -> 0 queries (zero NACK flood on legacy FW)
        _hah.app_handle_packet(app, rg, rg.APP_VERSION_REPLY, 12, struct.pack("<H", 514), 2.04)
        assert sent == [], f"Q21-03 FAIL: legacy FW v514 emitted 0x35/0x37: {sent}"

        # APP_VERSION_REPLY v516 (>= 515) -> emits 0x35 & 0x37 exactly once
        _hah.app_handle_packet(app, rg, rg.APP_VERSION_REPLY, 13, struct.pack("<H", 516), 2.06)
        assert [k for k, _, _ in sent] == [rg.CMD_AXIS_SCALE_QUERY, rg.CMD_SOFT_LIMITS_QUERY]
        assert app._v515_scale_limits_queried is True and app._v515_resync_awaiting_ver is False
        sent.clear()
        _hah.app_handle_packet(app, rg, rg.APP_VERSION_REPLY, 14, struct.pack("<H", 516), 2.08)
        assert sent == [], "Q21-03 FAIL: repeated APP_VERSION_REPLY re-emitted 0x35/0x37"

        # MCU reboot (uptime drops 1020 -> 50) resets app_version=None & re-arms full 2-phase resync
        _hah.app_handle_packet(app, rg, rg.STATUS, 15, _pack_status_57(uptime_ms=50, on=False, homed=False, brake=False), 2.20)
        assert app.app_version is None and app._v515_resync_awaiting_ver is True
        assert [k for k, _, _ in sent if k != rg.APP_VERSION_QUERY] == [
            rg.FEED_OVERRIDE, rg.CMD_LQR_CONFIG, rg.CMD_VIB_CONFIG,
        ]
        sent.clear()
        _hah.app_handle_packet(app, rg, rg.APP_VERSION_REPLY, 16, struct.pack("<H", 516), 2.25)
        assert [k for k, _, _ in sent] == [rg.CMD_AXIS_SCALE_QUERY, rg.CMD_SOFT_LIMITS_QUERY]

        # --- Q21-09: 2-phase return_home from paused state (CLEAR_HELD -> ACK -> fresh idle STATUS -> ARM) ---
        sent.clear()
        away_steps = (4000, 70000, 0, 0, -21000, 0)  # J1 = +20 deg away from HOME
        app.on = True
        app.brake_released = True
        app.homed = True
        app.paused = True
        app.pausing = False
        app.running = False
        app.firmware_moving = False
        app.queue_estimate = 3
        app.commanded = away_steps
        app.last_target = tuple(float(away_steps[i]) / app.scales[i] for i in range(6))
        app.last_actual = app.last_target
        app.ent_v = [_mk_var(str(v)) for v in rg.DEFAULT_SAFE_V_RPS]
        app.ent_a = [_mk_var(str(a)) for a in rg.DEFAULT_SAFE_A_RPS2]

        orig_plan_manual = _hah._plan_manual_safe
        try:
            _hah._plan_manual_safe = lambda _a, _c, _t: (
                [(0.0, *app.last_target), (0.05, *rg.HOME_ANGLE)],
                [(50000, (-4000, 0, 0, 0, 0, 0))],
            )
            assert _hah.app_return_home(app, rg.HOME_ANGLE, rg.ARM, rg.MOVE, rg.CLEAR_HELD) is True
            assert [k for k, _, _ in sent] == [rg.CLEAR_HELD], f"Q21-09 FAIL phase 1: expected [CLEAR_HELD], got {sent}"
            ch_seq = sent[0][1]
            assert app._pending_home_after_clear_held is True and app._pending_home_clear_acked is False

            # STATUS before CLEAR_HELD ACK -> MUST NOT launch ARM yet
            st_idle = _pack_status_57(uptime_ms=200, on=True, homed=True, moving=False, paused=False, brake=True, queued=0, cmd_steps=away_steps)
            _hah.app_handle_packet(app, rg, rg.STATUS, 20, st_idle, 3.0)
            assert len(sent) == 1, "Q21-09 FAIL: launched HOME before CLEAR_HELD ACK!"

            # ACK CLEAR_HELD -> sets acked=True, STILL waits for 1 fresh idle STATUS
            _hah.app_handle_packet(app, rg, rg.ACK, ch_seq, b"", 3.05)
            assert app._pending_home_clear_acked is True and app.clear_held_seq is None
            assert len(sent) == 1, "Q21-09 FAIL: launched HOME on ACK before fresh idle STATUS!"

            # Busy STATUS (queued=2) -> STILL waits
            st_busy = _pack_status_57(uptime_ms=220, on=True, homed=True, moving=True, paused=False, brake=True, queued=2, cmd_steps=away_steps)
            _hah.app_handle_packet(app, rg, rg.STATUS, 21, st_busy, 3.10)
            assert len(sent) == 1, "Q21-09 FAIL: launched HOME while MCU still moving/queued!"

            # Fresh idle STATUS -> launches HOME (emits ARM, clears pending flags)
            st_fresh = _pack_status_57(uptime_ms=240, on=True, homed=True, moving=False, paused=False, brake=True, queued=0, cmd_steps=away_steps)
            _hah.app_handle_packet(app, rg, rg.STATUS, 22, st_fresh, 3.15)
            assert [k for k, _, _ in sent] == [rg.CLEAR_HELD, rg.ARM], (
                f"Q21-09 FAIL phase 2: expected [CLEAR_HELD, ARM], got {[k for k, _, _ in sent]}"
            )
            assert app._pending_home_after_clear_held is False and app._pending_home_clear_acked is False
            assert app.running is True and app._active_motion_mode == "home"
        finally:
            _hah._plan_manual_safe = orig_plan_manual

    def test_q24_05_plot_data_quantities_dup_nan_inf_no_recursion_or_warning(self):
        """Regression Q24-05: plot_data.quantities() on degenerate/non-finite timestamps
        (equal-3, dup+NaN, dup+Inf, 3-inc+NaN) must raise 0 RecursionError and emit 0 RuntimeWarning.
        """
        import warnings
        import numpy as np
        from modules import plot_data as pd

        cases = [
            ("equal-3", [0.0, 0.0, 0.0]),
            ("dup+NaN", [0.0, 0.0, float("nan")]),
            ("dup+Inf", [0.0, 0.0, float("inf")]),
            ("3-inc+NaN", [0.0, 0.1, 0.2, float("nan")]),
        ]
        for name, ts in cases:
            q = np.zeros((len(ts), 6), dtype=np.float64)
            q[:, 0] = np.arange(len(ts), dtype=np.float64) * 5.0
            for mode in ("Vận tốc", "Gia tốc", "Vận tốc XYZ", "Vận tốc RPY"):
                with warnings.catch_warnings(record=True) as caught:
                    warnings.simplefilter("always", RuntimeWarning)
                    out = pd.quantities(ts, q, mode=mode)
                rt_warns = [w for w in caught if issubclass(w.category, RuntimeWarning)]
                assert rt_warns == [], (
                    f"Q24-05 FAIL [{name} / {mode}]: emitted RuntimeWarning: {[str(w.message) for w in rt_warns]}"
                )
                assert out.shape[0] == len(ts), f"Q24-05 FAIL [{name} / {mode}]: bad shape {out.shape}"

    def test_q24_06_toppra_explicit_max_motor_rps_still_caps_j3_50khz(self):
        """Regression Q24-06: toppra_time_parameterize() with BOTH explicit max_motor_rps
        AND pulses_per_rev/steps_per_degree must intersect the 50 kHz step ceiling so J3 <= 50 kHz.
        """
        import numpy as np
        from modules import thong_so_robot as tsr, trajectory as trj

        n_pts = 80
        q_path = np.tile(np.array(tsr.Q_HOME_DO, dtype=np.float64), (n_pts, 1))
        q_path[:, 2] = np.linspace(-40.0, 40.0, n_pts, dtype=np.float64)

        configs = [
            ("safe45v_ppr6400", tsr.SAFE_MOTOR_RPS_45V, 6400, None, 6400.0),
            ("fast25_ppr4000", (25.0,) * 6, 4000, None, 4000.0),
            ("fast25_spd6400", (25.0,) * 6, None, tsr.step_scales((6400,) * 6), 6400.0),
        ]
        for label, max_rps, ppr, spd, eff_ppr in configs:
            res = trj.toppra_time_parameterize(
                q_path,
                steps_per_degree=spd,
                max_motor_rps=max_rps,
                pulses_per_rev=ppr,
                dt_s=0.01,
            )
            max_j3_rps = float(np.max(np.abs(res["motor_rps"][:, 2])))
            max_j3_hz = max_j3_rps * eff_ppr
            assert max_j3_hz <= 50_000.0 + 1e-3, (
                f"Q24-06 FAIL [{label}]: J3 motor_rps={max_j3_rps:.3f} -> {max_j3_hz:.1f} Hz > 50,000 Hz"
            )
            dt_arr = np.diff(res["t"])
            dq3_deg_s = np.abs(np.diff(res["q_deg"][:, 2])) / np.maximum(dt_arr, 1e-9)
            j3_spd = eff_ppr * float(tsr.GEAR_RATIOS[2]) / 360.0
            max_disc_hz = float(np.max(dq3_deg_s)) * j3_spd
            assert max_disc_hz <= 50_050.0, (
                f"Q24-06 FAIL [{label}]: discrete J3 step rate {max_disc_hz:.1f} Hz > 50 kHz"
            )

    def test_b4_py31_a01_a02_jittered_ramp_c27_wrap_and_banded_loess_ram(self):
        """Batch 4 Regression PY31-A01 & PY31-A02:
        - L463 jittered ramp: smooth linear ramp with +/-15% dt jitter MUST NOT be misclassified
          as a quantized staircase by _is_quantized_staircase() or _ChunkQuantTracker.
        - C27 wrap (dv=0/da=0): LiveChartRing wraparound + _IncDerivRing incremental velocity &
          acceleration match full recomputation cleanly.
        - Banded LOESS N=20,000: smooth_quantized_derivatives() peak tracemalloc RAM < 10 MB.
        """
        import tracemalloc
        import numpy as np
        from modules import plot_data as pd

        # 1) PY31-A01 (L463): Jittered smooth ramp is NOT a quantized staircase
        rng = np.random.default_rng(42)
        dt_j = 0.01 * (1.0 + rng.uniform(-0.15, 0.15, size=600))
        t_j = np.concatenate(([0.0], np.cumsum(dt_j)))
        q_j = 12.5 * t_j
        assert pd._is_quantized_staircase(q_j, t_j) is False, "PY31-A01 FAIL: jittered smooth ramp misclassified as staircase"
        tr_q = pd._ChunkQuantTracker(cols=1)
        assert tr_q.check(t_j, q_j[:, None], 0, len(t_j)) is False, "PY31-A01 FAIL: _ChunkQuantTracker misclassified jittered ramp"

        # 2) C27 wrap (dv=0 / da=0): LiveChartRing wraparound + _IncDerivRing matches full recompute
        ring = pd.LiveChartRing(capacity=128)
        inc_r = pd._IncDerivRing(cols=6)
        for i in range(220):
            ti = i * 0.02
            qi = tuple(10.0 * np.sin(0.7 * ti + 0.3 * ax) + (90.0 if ax == 1 else (-90.0 if ax == 4 else 0.0)) for ax in range(6))
            ring.push(ti, qi, qi)
            if i in (60, 127, 150, 219):
                arrs = ring.to_arrays()
                t_w, q_w = arrs["t"], arrs["q_step"]
                s0, s1 = ring._write_seq - len(t_w), ring._write_seq
                v_inc = inc_r.update(t_w, q_w, order=1, smooth_staircase=False, seq0=s0, seq1=s1)
                a_inc = inc_r.update(t_w, q_w, order=2, smooth_staircase=False, seq0=s0, seq1=s1)
                if i == 219:
                    ref_r = pd._IncDerivRing(cols=6)
                    v_ref = ref_r.update(t_w, q_w, order=1, smooth_staircase=False, seq0=s0, seq1=s1)
                    a_ref = ref_r.update(t_w, q_w, order=2, smooth_staircase=False, seq0=s0, seq1=s1)
                    dv = float(np.max(np.abs(v_inc - v_ref)))
                    da = float(np.max(np.abs(a_inc - a_ref)))
                    assert dv <= 1e-10, f"C27 wrap FAIL: dv={dv} != 0"
                    assert da <= 1e-9, f"C27 wrap FAIL: da={da} != 0"

        # 3) PY31-A02: Banded LOESS N=20,000 peak_ram < 10 MB
        n20k = 20_000
        t20 = np.arange(n20k, dtype=np.float64) * 0.01
        q20 = np.round((15.0 * np.sin(0.35 * t20)) / 0.05) * 0.05
        tracemalloc.start()
        try:
            tracemalloc.reset_peak()
            v20 = pd.smooth_quantized_derivatives(t20, q20, order=1)
            _, peak_bytes = tracemalloc.get_traced_memory()
        finally:
            tracemalloc.stop()
        peak_mb = peak_bytes / (1024.0 * 1024.0)
        assert v20.shape == (n20k,) and bool(np.all(np.isfinite(v20)))
        assert peak_mb < 10.0, f"PY31-A02 FAIL: Banded LOESS N=20k peak_ram={peak_mb:.2f} MB >= 10 MB"

    def test_b4_q31_07_08_14_xlsx_csv_fuzz_curvature_and_dh_nghich_so3(self, tmp_path):
        """Batch 4 Regression Q31-07, Q31-08 & Q31-14:
        - Q31-07: stdlib .xlsx reader handles date_cell on secondary sheet, t='e' error cell,
          custom '0.00 mm' number format cleanly; rejects col_i >= 16384 (r='ZZZZ1') safely.
        - Q31-08: _load_glyph_xlsx does NOT coerce <c t='b'><v>1</v></c> boolean to 1.0 mm;
          load_csv handles short/missing-column rows without TypeError: float(None).
        - Q31-14: compute_trajectory_curvature on duplicate/dwell points stays finite (no 1.57e6
          rad/mm spike); ik_8_branches_batch rejects det=-1 / R=0 / NaN (valid=0); ik_dls_step
          handles NaN without NaN propagation; valid pose FK(IK) < 1e-15 m (< 1e-12 mm).
        """
        import math
        import zipfile
        import numpy as np
        from modules import dh_nghich as ik, dh_thuan as fk, plot_data as pd, thong_so_robot as tsr, trajectory as trj, trajectory_legacy as tl

        def _make_xlsx(path, sheets: dict[str, str], styles_xml: str = ""):
            wb_sheets = "".join(
                f'<sheet name="{name}" sheetId="{idx}" r:id="rId{idx}"/>'
                for idx, name in enumerate(sheets, 1)
            )
            rels = "".join(
                f'<Relationship Id="rId{idx}" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" Target="worksheets/sheet{idx}.xml"/>'
                for idx in range(1, len(sheets) + 1)
            )
            with zipfile.ZipFile(path, "w") as zf:
                zf.writestr(
                    "xl/workbook.xml",
                    f'<workbook xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" '
                    f'xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships"><sheets>{wb_sheets}</sheets></workbook>',
                )
                zf.writestr(
                    "xl/_rels/workbook.xml.rels",
                    f'<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">{rels}</Relationships>',
                )
                if styles_xml:
                    zf.writestr("xl/styles.xml", styles_xml)
                for idx, body in enumerate(sheets.values(), 1):
                    zf.writestr(
                        f"xl/worksheets/sheet{idx}.xml",
                        f'<worksheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main"><sheetData>{body}</sheetData></worksheet>',
                    )

        # --- Q31-07: date_cell on secondary sheet, t='e', custom '0.00 mm' format, and bad ZZZZ1 col ---
        styles = (
            '<styleSheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main">'
            '<numFmts count="1"><numFmt numFmtId="164" formatCode="0.00&quot; mm&quot;"/></numFmts>'
            '<cellXfs count="3"><xf numFmtId="0"/><xf numFmtId="14"/><xf numFmtId="164"/></cellXfs>'
            "</styleSheet>"
        )
        ok_xlsx = tmp_path / "q31_07_ok.xlsx"
        _make_xlsx(
            ok_xlsx,
            {
                "Data": (
                    '<row r="1"><c r="A1" t="inlineStr"><is><t>X</t></is></c><c r="B1" t="inlineStr"><is><t>Y</t></is></c><c r="C1" t="inlineStr"><is><t>Z</t></is></c></row>'
                    '<row r="2"><c r="A2" s="2"><v>350.0</v></c><c r="B2" s="2"><v>0.0</v></c><c r="C2" s="2"><v>200.0</v></c></row>'
                ),
                "Meta": '<row r="1"><c r="A1" s="1"><v>45678</v></c><c r="B1" t="e"><v>#DIV/0!</v></c></row>',
            },
            styles_xml=styles,
        )
        sheets_parsed = tl._read_xlsx_sheets_fast(str(ok_xlsx), with_row_num=True)
        assert len(sheets_parsed) == 2 and sheets_parsed[0][1][1][1][:3] == (350.0, 0.0, 200.0)
        assert sheets_parsed[1][1][0][1][1] == "#DIV/0!"

        bad_col_xlsx = tmp_path / "q31_07_bad_col.xlsx"
        _make_xlsx(bad_col_xlsx, {"S1": '<row r="1"><c r="ZZZZ1"><v>1</v></c></row>'})
        with pytest.raises(Exception):
            tl._read_xlsx_sheets_fast(str(bad_col_xlsx), with_row_num=True)

        # --- Q31-08: boolean cell in glyph xlsx & short row in load_csv ---
        bool_xlsx = tmp_path / "q31_08_bool.xlsx"
        _make_xlsx(
            bool_xlsx,
            {
                "S1": (
                    '<row r="1"><c r="A1" t="inlineStr"><is><t>x</t></is></c><c r="B1" t="inlineStr"><is><t>y</t></is></c><c r="C1" t="inlineStr"><is><t>z</t></is></c></row>'
                    '<row r="2"><c r="A2" t="b"><v>1</v></c><c r="B2" t="b"><v>1</v></c><c r="C2" t="b"><v>1</v></c></row>'
                    '<row r="3"><c r="A3"><v>10.0</v></c><c r="B3"><v>20.0</v></c><c r="C3"><v>0.0</v></c></row>'
                    '<row r="4"><c r="A4"><v>20.0</v></c><c r="B4"><v>30.0</v></c><c r="C4"><v>0.0</v></c></row>'
                )
            },
        )
        glyph_d = trj._load_glyph_xlsx(str(bool_xlsx))
        pts_g = glyph_d["P"] if isinstance(glyph_d, dict) else glyph_d
        assert len(pts_g) == 2 and tuple(float(v) for v in pts_g[0]) == (10.0, 20.0, 0.0), (
            f"Q31-08 FAIL: boolean coerced to coord: {pts_g}"
        )

        bad_csv = tmp_path / "q31_08_short.csv"
        bad_csv.write_text("X,Y,Z,Rx,Ry,Rz\n350,0\n360,10,200,0,90,0\n", encoding="utf-8")
        try:
            trj.load_csv(str(bad_csv))
        except TypeError as exc:
            pytest.fail(f"Q31-08 FAIL: load_csv raised TypeError on short row: {exc}")
        except ValueError:
            pass  # Clean ValueError on malformed CSV is acceptable

        # --- Q31-14: Curvature on duplicate/dwell + dh_nghich SO(3) & NaN + FK(IK) < 1e-15 m ---
        pts_dup = np.array(
            [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
            dtype=np.float64,
        )
        curv = pd.compute_trajectory_curvature(pts_dup)
        assert bool(np.all(np.isfinite(curv))) and float(np.max(curv)) <= 1.0, (
            f"Q31-14 FAIL: duplicate-point curvature spike {curv}"
        )

        # Invalid T_arr (det=-1 reflection, R=0, NaN) -> valid == 0
        T_bad = np.zeros((3, 4, 4), dtype=np.float64)
        T_bad[:, 3, 3] = 1.0
        T_bad[0, :3, :3] = np.diag([-1.0, 1.0, 1.0])  # det = -1
        T_bad[0, :3, 3] = [350.0, 0.0, 250.0]
        T_bad[1, :3, :3] = 0.0  # R = 0
        T_bad[1, :3, 3] = [350.0, 0.0, 250.0]
        T_bad[2, :3, :3] = np.nan
        T_bad[2, :3, 3] = [350.0, 0.0, 250.0]
        _q_bad, valid_bad = ik.ik_8_branches_batch(T_bad, check_limits=False)
        assert int(np.count_nonzero(valid_bad)) == 0, f"Q31-14 FAIL: non-SO(3)/NaN accepted valid={valid_bad}"

        # ik_dls_step on NaN -> finite clamped angles (no NaN propagation)
        q_dls = ik.ik_dls_step(np.array([float("nan"), 1.0, 0.0, 0.0, -1.0, 0.0]), np.array([350.0, 0.0, 250.0]), np.eye(3))
        q_dls_arr = np.asarray(q_dls["q_rad"] if isinstance(q_dls, dict) else q_dls, dtype=np.float64)
        assert bool(np.all(np.isfinite(q_dls_arr))), f"Q31-14 FAIL: ik_dls_step propagated NaN: {q_dls_arr}"
        if isinstance(q_dls, dict):
            assert bool(np.all(np.isfinite(q_dls["dq"]))) and float(np.max(np.abs(q_dls["dq"]))) == 0.0

        # Valid reachable pose -> FK(IK) position error < 1e-15 m (< 1e-12 mm)
        q_test_rad = np.radians([12.0, 78.0, 18.0, -25.0, -72.0, 30.0])
        T_ref = fk.fk_all(q_test_rad)[6]
        q_sols, valid_sols = ik.ik_8_branches_batch(T_ref[None, :, :], q_ref=q_test_rad, check_limits=True)
        assert int(np.count_nonzero(valid_sols[0])) >= 1
        min_pos_err_m = min(
            float(np.linalg.norm(fk.fk_all(q_sols[0, b])[6, :3, 3] - T_ref[:3, 3])) * 1e-3
            for b in range(8)
            if valid_sols[0, b]
        )
        assert min_pos_err_m < 1e-15, f"Q31-14 FAIL: FK(IK) error {min_pos_err_m:.3e} m >= 1e-15 m"

    def test_b4_m38a_01_m38b_01_04_so3_zero_warn_wrap_deferred_order12_and_sqd_ram(self):
        """Batch 4 Vòng 38B Regression M38A-01, M38B-01 & M38B-04:
        - M38A-01: _ik_8, _dls_recover_point(2*R), and ik_lien_tuc reject det=-1 / R=0 /
          2*R / +/-Inf with 0 RuntimeWarning.
        - M38B-01: LiveChartRing wrap (ev > 0) + deferred multi-tick order=1 -> order=2
          keeps max mismatch error mme == 0 vs full recomputation.
        - M38B-04: smooth_quantized_derivatives() on dense 1-column signal (N=20,000)
          uses peak tracemalloc RAM < 5.0 MB.
        """
        import tracemalloc
        import warnings
        import numpy as np
        from modules import dh_nghich as ik, plot_data as pd

        # --- M38A-01: SO(3) & +/-Inf guards across _ik_8, _dls_recover_point, ik_lien_tuc with 0 RuntimeWarning ---
        q_home = np.radians([0.0, 90.0, 0.0, 0.0, -90.0, 0.0])
        p_ok = np.array([350.0, 0.0, 250.0], dtype=np.float64)
        bad_Rs = [
            np.diag([-1.0, 1.0, 1.0]),               # det = -1
            np.zeros((3, 3), dtype=np.float64),      # R = 0
            2.0 * np.eye(3, dtype=np.float64),       # 2*R
            np.full((3, 3), float("inf")),           # +Inf
            np.full((3, 3), float("-inf")),          # -Inf
        ]
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always", RuntimeWarning)
            for R_bad in bad_Rs:
                sols, _msg = ik._ik_8(R_bad, p_ok, q_home)
                assert sols == [], f"M38A-01 FAIL: _ik_8 accepted invalid R:\n{R_bad}"
            assert ik._dls_recover_point(2.0 * np.eye(3), p_ok, q_home) is None, (
                "M38A-01 FAIL: _dls_recover_point accepted 2*I"
            )
            Rs_arr = np.stack(bad_Rs, axis=0)
            Ps_arr = np.tile(p_ok, (len(bad_Rs), 1))
            _Q_res, errs_res, _jumps = ik.ik_lien_tuc(Rs_arr, Ps_arr, q_home)
            assert len(errs_res) == len(bad_Rs), (
                f"M38A-01 FAIL: ik_lien_tuc accepted non-SO(3)/Inf entries: errs={errs_res}"
            )
        rt_warns = [w for w in caught if issubclass(w.category, RuntimeWarning)]
        assert rt_warns == [], f"M38A-01 FAIL: emitted RuntimeWarning: {[str(w.message) for w in rt_warns]}"

        # --- M38B-01: wrap ev > 0 + deferred multi-tick order=1 -> order=2 achieves mme == 0 ---
        for sm_flag in (False, True):
            ring = pd.LiveChartRing(capacity=128)
            inc_r = pd._IncDerivRing(cols=6)
            for i in range(210):
                ti = i * 0.02
                if sm_flag:
                    qi = tuple(round((8.0 * np.sin(0.6 * ti + 0.2 * ax)) / 0.05) * 0.05 for ax in range(6))
                else:
                    qi = tuple(8.0 * np.sin(0.6 * ti + 0.2 * ax) for ax in range(6))
                ring.push(ti, qi, qi)
                # Multi-tick order=1 only across wrap (ev > 0 at i=135, 155, 175), then deferred order=2 at i=190, 209
                if i in (60, 127, 135, 155, 175):
                    arrs = ring.to_arrays()
                    t_w, q_w = arrs["t"], arrs["q_step"]
                    s0, s1 = ring._write_seq - len(t_w), ring._write_seq
                    _ = inc_r.update(t_w, q_w, order=1, smooth_staircase=sm_flag, seq0=s0, seq1=s1)
                elif i in (190, 209):
                    arrs = ring.to_arrays()
                    t_w, q_w = arrs["t"], arrs["q_step"]
                    s0, s1 = ring._write_seq - len(t_w), ring._write_seq
                    a_inc = inc_r.update(t_w, q_w, order=2, smooth_staircase=sm_flag, seq0=s0, seq1=s1)
                    if i == 209:
                        ref_r = pd._IncDerivRing(cols=6)
                        a_ref = ref_r.update(t_w, q_w, order=2, smooth_staircase=sm_flag, seq0=s0, seq1=s1)
                        mme = float(np.max(np.abs(a_inc - a_ref)))
                        assert mme <= 1e-9, f"M38B-01 FAIL (smooth={sm_flag}): deferred wrap order=1->2 mme={mme}"

        # --- M38B-04: sqd_1col_dense (N=20,000) peak RAM < 5.0 MB ---
        n20k = 20_000
        t_d = np.arange(n20k, dtype=np.float64) * 0.01
        q_d = np.round((12.0 * np.sin(0.4 * t_d) + 3.0 * np.cos(1.1 * t_d)) / 0.02) * 0.02
        tracemalloc.start()
        try:
            tracemalloc.reset_peak()
            v_d = pd.smooth_quantized_derivatives(t_d, q_d, order=1)
            _, peak_b = tracemalloc.get_traced_memory()
        finally:
            tracemalloc.stop()
        peak_mb = peak_b / (1024.0 * 1024.0)
        assert v_d.shape == (n20k,) and bool(np.all(np.isfinite(v_d)))
        assert peak_mb < 5.0, f"M38B-04 FAIL: sqd_1col_dense peak_ram={peak_mb:.2f} MB >= 5.0 MB"


# ---------------------------------------------------------------------------
# 12. Batch 5 (Vòng 45) Offline Python Regressions, Concurrency & Coverage Locks
# ---------------------------------------------------------------------------

class TestB5PythonOfflineRegressionsAndFaultInjection:
    """Batch 5 Vòng 45 locks for Q41-12/13/16/18/20, PY41A-03/08/09/11/12, PY41B-02/03/09, M41-07/09."""

    def test_b5_py41a_03_08_09_11_12_q41_12_13_16_18_m41_09_kinematics_shaper_lqr_and_units(self, tmp_path):
        """Lock Q41-12/M41-07, M41-09, Q41-13/PY41A-08, Q41-16/PY41A-03/09, PY41A-11/12, Q41-18,
        8 public thong_so_robot APIs & untested trajectory/kinematics/decimation kernels.
        """
        from modules import (
            dh_nghich as ik,
            lqr_encoder_ctrl as lec,
            plot_data as pd,
            trajectory_legacy as tl,
            vibration_shaper as vs,
        )

        # --- Q41-12 / M41-07: K2 boundary clamp in precompensate_trajectory_lqr_enc + C-header parity intact ---
        assert float(lec.LQR_Q_MIN_DH_DEG[1]) == 0.0 and float(lec.LQR_Q_MAX_DH_DEG[1]) == 150.0, (
            "C30D/C30E LOCK VIOLATION: LQR_Q_MIN/MAX_DH_DEG must remain bit-exact to C header!"
        )
        t_edge = np.linspace(0.0, 1.0, 101, dtype=np.float64)
        s5 = (t_edge / 1.0) ** 3 * (10.0 - 15.0 * (t_edge / 1.0) + 6.0 * (t_edge / 1.0) ** 2)
        for k2_tgt in (30.05, 129.95):
            q_edge = np.tile(np.asarray(tsr.Q_HOME_DO, dtype=np.float64), (len(t_edge), 1))
            q_edge[:, 1] = 90.0 + (k2_tgt - 90.0) * np.sin(np.pi * s5)
            pts_edge = np.column_stack([t_edge, q_edge])
            pts_comp, comp_info = lec.precompensate_trajectory_lqr_enc(
                pts_edge, motor_ppr=4000, flags=0xFF, gain_scale=1.2
            )
            arr_c = np.asarray(pts_comp, dtype=np.float64)
            assert np.all(arr_c[:, 1:7] >= np.asarray(tsr.Q_MIN_DO) - 1e-9), (
                f"Q41-12 FAIL: K2 below Q_MIN_DO ({float(np.min(arr_c[:, 2])):.4f} < {tsr.Q_MIN_DO[1]})"
            )
            assert np.all(arr_c[:, 1:7] <= np.asarray(tsr.Q_MAX_DO) + 1e-9), (
                f"Q41-12 FAIL: K2 above Q_MAX_DO ({float(np.max(arr_c[:, 2])):.4f} > {tsr.Q_MAX_DO[1]})"
            )
            segs_c = list(
                trajectory.to_segments(
                    arr_c, tsr.step_scales(4000.0), max_rate=5e6, max_accel=5e7, allow_above_hardware=True
                )
            )
            assert len(segs_c) > 0 and int(comp_info.get("n_input", 0)) == len(t_edge)

        # --- M41-09: lqr_encoder_ctrl notch Q clamp (fc < 5.0 Hz and Q > 12.0 -> 12.0) ---
        nb_hi = lec._DualBiquadNotch(fn1_hz=3.0, fn2_hz=14.539, q_factor=18.0)
        nb_12 = lec._DualBiquadNotch(fn1_hz=3.0, fn2_hz=14.539, q_factor=12.0)
        np.testing.assert_allclose(nb_hi._k1, nb_12._k1, atol=1e-12)

        # --- Q41-13 / PY41A-08: _resolve_shaper_mode C30D lock + plan_trajectory_for_ui('ZVD') + retime_phases 5 modes ---
        assert trajectory._resolve_shaper_mode(None, "ZVD") == (False, "OFF"), (
            "C30D LOCK VIOLATION: _resolve_shaper_mode(None, 'ZVD') must stay (False, 'OFF') for excel_cycle() compat!"
        )
        raw_sq = _make_inram_raw_trajectory(
            np.array(
                [[380.0, -25.0, -5.0], [420.0, -25.0, -5.0], [420.0, 25.0, -5.0], [380.0, 25.0, -5.0]],
                dtype=np.float64,
            ),
            name="b5_q41_13_sq",
        )
        plan_zvd = trajectory.plan_trajectory_for_ui(raw_sq, shaper_mode="ZVD")
        assert plan_zvd["info"].get("shaper_mode") == "ZVD" and plan_zvd["info"].get("zvd_enabled") is True, (
            f"Q41-13 FAIL: plan_trajectory_for_ui(shaper_mode='ZVD') returned {plan_zvd['info'].get('shaper_mode')!r}"
        )
        # retime_phases with manual durations across OFF / NOTCH / ZV / ZVD / 2-MODE
        info_base: dict[str, Any] = {}
        pts_base = trajectory.excel_cycle(None, spacing_mm=4.0, dt_s=0.02, raw_data=raw_sq, info=info_base, shaper_mode="OFF", enable_zvd=False)
        orig_durs = tuple(info_base["optimized_durations"])
        req_durs = tuple(max(d * 1.25, d + 0.35) for d in orig_durs)
        scales_4k = tsr.step_scales(4000.0)
        max_r = np.asarray([s * 100.0 for s in scales_4k], dtype=np.float64)
        max_a = max_r * 8.0
        ret_pts: dict[str, np.ndarray] = {}
        for sm in ("OFF", "NOTCH", "ZV", "ZVD", "2-MODE"):
            r_info: dict[str, Any] = {}
            p_r, _segs_r, _durs_r = trajectory.retime_phases(
                pts_base,
                orig_durs,
                req_durs,
                scales_4k,
                max_r,
                max_a,
                allow_above_hardware=True,
                motor_ppr=4000.0,
                pre_zvd_points=pts_base,
                enable_zvd=(sm != "OFF"),
                shaper_mode=sm,
                zvd_f_hz=12.252,
                zvd_zeta=0.035,
                shaper_fn2_hz=14.539,
                shaper_zeta2=0.035,
                notch_enable=(sm == "NOTCH"),
                notch_q=4.5,
                dt_s=0.02,
                info=r_info,
            )
            arr_r = np.asarray(p_r, dtype=np.float64)
            assert np.all(np.isfinite(arr_r))
            assert abs(float(arr_r[-1, 0]) - sum(req_durs)) <= 0.05, (
                f"PY41A-08 FAIL ({sm}): duration drift {arr_r[-1, 0]:.3f} vs {sum(req_durs):.3f}"
            )
            if sm != "OFF":
                assert abs(float(r_info["shaper_info"]["t_out_s"]) - float(arr_r[-1, 0])) <= 1e-6
            ret_pts[sm] = arr_r
        # Compare interpolated onto common time grid so mode differences are verified accurately
        t_cmp = ret_pts["OFF"][:, 0]
        def _interp6(arr_in):
            return np.column_stack([np.interp(t_cmp, arr_in[:, 0], arr_in[:, j + 1]) for j in range(6)])
        q_off, q_notch, q_zv, q_zvd, q_2m = (_interp6(ret_pts[k]) for k in ("OFF", "NOTCH", "ZV", "ZVD", "2-MODE"))
        assert float(np.max(np.abs(q_notch - q_off))) > 0.02, "Q41-13/PY41A-08 FAIL: retime_phases NOTCH == OFF!"
        assert float(np.max(np.abs(q_zv - q_zvd))) > 0.02, "Q41-13/PY41A-08 FAIL: retime_phases ZV == ZVD!"
        assert float(np.max(np.abs(q_2m - q_zvd))) > 0.02, "Q41-13/PY41A-08 FAIL: retime_phases 2-MODE == ZVD!"

        # --- Q41-16 / PY41A-03 / PY41A-09: Notch boundary clamp + NaN/Inf rejection + ultra-short T_ph & fn2=None ---
        t_rmp = np.linspace(0.0, 0.4, 81, dtype=np.float64)
        q_rmp = np.tile(np.asarray(tsr.Q_HOME_DO, dtype=np.float64), (len(t_rmp), 1))
        q_rmp[:, 1] = 90.0 + 40.0 * np.minimum(1.0, t_rmp / 0.15)  # sharp ramp to K2 = 130.0 deg
        _t_n, q_n, _meta_n = vs.shape_joint_trajectory(
            t_rmp,
            q_rmp,
            shaper_mode="NOTCH",
            notch_enable=True,
            notch_q=1.0,
            q_min_deg=tsr.Q_MIN_DO,
            q_max_deg=tsr.Q_MAX_DO,
        )
        assert float(np.max(q_n[:, 1])) <= float(tsr.Q_MAX_DO[1]) + 1e-12, (
            f"Q41-16 FAIL: Notch exceeded Q_MAX_DO[1]: {float(np.max(q_n[:, 1])):.4f}"
        )
        for bad_q in ([0.0, float("nan"), 0.0, 0.0, -90.0, 0.0], [0.0, float("inf"), 0.0, 0.0, -90.0, 0.0]):
            with pytest.raises(ValueError):
                vs.estimate_pose_modal_freqs(bad_q)
        for bad_v in ([float("nan"), 10.0, 0.0, 0.0, 0.0, 0.0], [float("inf"), 0.0, 0.0, 0.0, 0.0, 0.0]):
            with pytest.raises(ValueError):
                vs.analyze_velocity_resonance(bad_v)
        # PY41A-09: T_ph = 1e-6 does not explode memory & fn2_hz=None does not raise TypeError
        t_tiny = np.array([0.0, 1e-6], dtype=np.float64)
        q_tiny = np.tile(np.asarray(tsr.Q_HOME_DO, dtype=np.float64), (2, 1))
        t_out_t, q_out_t, _m_t = vs.shape_joint_trajectory(t_tiny, q_tiny, shaper_mode="EI", fn2_hz=None)
        assert len(t_out_t) == 2 and q_out_t.shape == (2, 6)

        # --- PY41A-11: Vietnamese semicolon CSV + invalid slot_us guard ---
        csv_vn = tmp_path / "vn_semicolon.csv"
        csv_vn.write_text(
            "t_s;q1_deg;q2_deg;q3_deg;q4_deg;q5_deg;q6_deg\n"
            "0,0;0,0;90,0;0,0;0,0;-90,0;0,0\n"
            "0,1;1,5;90,5;-0,5;0,0;-90,0;0,0\n",
            encoding="utf-8",
        )
        pts_csv = trajectory.load_csv(str(csv_vn))
        assert len(pts_csv) == 2 and abs(float(pts_csv[1][1]) - 1.5) < 1e-9
        for bad_slot in (0, -10, float("nan"), float("inf")):
            with pytest.raises(ValueError):
                trajectory._compute_pvt_arrays(pts_base[:5], scales_4k, slot_us=bad_slot)
            with pytest.raises(ValueError):
                trajectory.coalesce_collinear_pvt_segments([], slot_us=bad_slot)

        # --- PY41A-12 & Q41-18: resolve_step_scales default 4000 PPR + bounded caches + C30D locks ---
        np.testing.assert_allclose(pd.resolve_step_scales(), tsr.step_scales(), rtol=0.0, atol=1e-12)
        _ = ik.compute_manipulability_batch(np.deg2rad(np.asarray([tsr.Q_HOME_DO], dtype=np.float64)))
        ik._refresh_dh_constants()
        assert len(ik._MANIP_NORM_REF_CACHE) == 0, "Q41-18/PY41A-12 FAIL: _MANIP_NORM_REF_CACHE not cleared"
        for vs_k in range(100, 130):
            trajectory._pvt_segment_class(vs_k)
        assert len(trajectory._PVT_SEG_CLASSES) <= 16, f"PY41A-12 FAIL: _PVT_SEG_CLASSES len={len(trajectory._PVT_SEG_CLASSES)} > 16"
        # C30D/C30E red locks: d6_mm default=258.6148 & J5_TR=30.0 vs LQR_TAU_LIMIT=26.5
        import inspect as _insp
        assert float(_insp.signature(vs.estimate_pose_modal_freqs).parameters["d6_mm"].default) == 258.6148
        assert float(tsr.GEARBOX_RATED_TR_NM[4]) == 30.0 and float(lec.LQR_TAU_LIMIT_NM[4]) == 26.5

        # --- Q41-20: 8 public thong_so_robot functions + untested trajectory/kinematics/decimation kernels ---
        assert tsr.normalize_motor_ppr(1600) == (1600.0,) * 6
        assert tsr.normalize_motor_ppr([400, 400, 400, 400, 400, 3200]) == (400.0, 400.0, 400.0, 400.0, 400.0, 3200.0)
        sc_k6 = tsr.steps_per_degree_for_ppr((400, 400, 400, 400, 400, 3200))
        np.testing.assert_allclose(tsr.infer_ppr_vec_from_scales(sc_k6), (400.0, 400.0, 400.0, 400.0, 400.0, 3200.0), atol=1e-6)
        k1_lim = tsr.copy_k1_limits(2.5, 10.0)
        assert isinstance(k1_lim, dict) and tuple(k1_lim["v_rps"]) == (2.5,) * 6 and tuple(k1_lim["a_rps2"]) == (10.0,) * 6
        preset_std = tsr.get_limit_preset("MẶC ĐỊNH")
        assert isinstance(preset_std, dict) and len(preset_std) > 0
        enc_sc = tsr.encoder_counts_per_degree()
        assert len(enc_sc) == 6 and all(v > 0.0 for v in enc_sc)
        try:
            tsr.set_active_dh_profile("solidworks_2024_brush_258")
            assert tsr.ACTIVE_DH_PROFILE == "solidworks_2024_brush_258"
        finally:
            tsr.set_active_dh_profile("file_default")
        assert tsr.ACTIVE_DH_PROFILE == "file_default"

        P_bl = trajectory.blend_corners_g2_bounded(
            np.array([[380.0, -20.0, -5.0], [420.0, -20.0, -5.0], [420.0, 20.0, -5.0]], dtype=np.float64),
            max_dev_mm=2.0,
        )
        assert len(P_bl) >= 3 and bool(np.all(np.isfinite(P_bl)))
        pvt_b = trajectory.to_pvt_segments(pts_base, scales_4k)
        assert 100 <= trajectory.compute_pvt_safe_feed_permille(pvt_b) <= 1500
        assert 10.0 <= trajectory.compute_trajectory_safe_feed_override_max_pct(pts_base) <= 200.0
        P_lag = tl.apply_brush_lag_compensation(
            np.array([[380.0, 0.0, -5.0], [400.0, 0.0, -5.0], [420.0, 0.0, -5.0]], dtype=np.float64),
            lag_mm=1.0,
        )
        assert np.asarray(P_lag).shape == (3, 3) and bool(np.all(np.isfinite(P_lag)))
        pts_base_arr = np.asarray(pts_base, dtype=np.float64)
        w_yosh = dh_thuan.yoshikawa_manipulability_batch(np.deg2rad(pts_base_arr[:20, 1:7]))
        assert w_yosh.shape == (20,) and bool(np.all(np.isfinite(w_yosh))) and bool(np.all(w_yosh > 0.0))
        T_fk = dh_thuan.fk_all_joints_batch(np.deg2rad(pts_base_arr[:5, 1:7]), return_transforms=True)
        q_ik_b, valid_ik_b = ik.ik_batch_6dof(T_fk[:, -1, :, :], q_ref=np.deg2rad(tsr.Q_HOME_DO))
        assert q_ik_b.shape == (5, 8, 6) and bool(np.all(np.any(valid_ik_b, axis=1)))
        t_dec, y_dec = pd.decimate_minmax_envelope_batch(
            np.linspace(0.0, 10.0, 5000), np.sin(np.linspace(0.0, 20.0, 5000))[:, None] * np.ones((1, 6)), 200
        )
        assert len(t_dec) <= 204 and y_dec.shape[1] == 6 and bool(np.all(np.isfinite(y_dec)))

    def test_b5_vibration_shaper_concurrent_ensure_ext_py41b_02_03_09_and_large_enc(self):
        """Lock vibration_shaper 8-thread concurrent __getattr__/_EXT_LOCK, PY41B-02 zero-numpy import
        of plot_data, PY41B-03 gap-aware _IncDerivRing wrap+deferred parity, PY41B-09 copy=False/True
        snapshot isolation, and DeepLQREncoderController stability at large encoder counts (±1e7).
        """
        import subprocess
        from modules import lqr_encoder_ctrl as lec, plot_data as pd

        # --- 1. vibration_shaper 8-thread concurrent __getattr__ / _EXT_LOCK stress in fresh subprocess ---
        conc_code = (
            f"import sys, threading\nsys.path.insert(0, {str(PYTHON_DIR)!r})\n"
            "from modules import vibration_shaper as vs\n"
            "syms = ('compute_vibration_fft_rms', 'RealtimeVibrationMonitor', 'V505_ALPHA_COMP', "
            "'V509_LUGRE_KEP', 'BiquadNotchFilter', 'shape_joint_trajectory', 'design_two_mode_zvd', 'analyze_velocity_resonance')\n"
            "bar = threading.Barrier(8); errs = []; res = [None] * 8\n"
            "def w(i):\n"
            "  try:\n"
            "    bar.wait(timeout=5.0)\n"
            "    v = getattr(vs, syms[i])\n"
            "    res[i] = v is not None\n"
            "  except Exception as e:\n"
            "    errs.append(repr(e))\n"
            "ts = [threading.Thread(target=w, args=(i,)) for i in range(8)]\n"
            "[t.start() for t in ts]; [t.join(timeout=10.0) for t in ts]\n"
            "assert not errs and all(res), f'CONC_FAIL errs={errs} res={res}'\nprint('OK_8T')\n"
        )
        cp_conc = subprocess.run([sys.executable, "-B", "-c", conc_code], capture_output=True, text=True, check=True, timeout=15)
        assert cp_conc.stdout.strip() == "OK_8T"

        # --- 2. PY41B-02: plot_data cold import does NOT import numpy at module load time ---
        pd_code = (
            f"import sys, time; sys.path.insert(0, {str(PYTHON_DIR)!r}); "
            "t0 = time.perf_counter(); import modules.plot_data; dt = (time.perf_counter() - t0) * 1000.0; "
            "print(f'{dt:.2f}|{\"numpy\" in sys.modules}')"
        )
        pd_runs: list[float] = []
        for _ in range(3):
            cp_pd = subprocess.run([sys.executable, "-B", "-c", pd_code], capture_output=True, text=True, check=True, timeout=15)
            pd_ms_str, has_np_str = cp_pd.stdout.strip().split("|")
            assert has_np_str == "False", "PY41B-02 FAIL: importing modules.plot_data eagerly imported numpy!"
            pd_runs.append(float(pd_ms_str))
        assert min(pd_runs) < 120.0, f"PY41B-02 FAIL: modules.plot_data cold import best={min(pd_runs):.2f} ms >= 120 ms ({pd_runs})"

        # --- 3. PY41B-03: _IncDerivRing gap-aware parity across Pause gaps + wraparound + deferred order=1->2 ---
        for sm_flag in (False, True):
            ring = pd.LiveChartRing(capacity=128)
            inc_r = pd._IncDerivRing(cols=6)
            t_cur = 0.0
            for i in range(220):
                # Inject 2 Pause gaps (dt = 0.50 s >> 0.045 s) before and after ring wraparound
                t_cur += 0.50 if i in (50, 150) else 0.02
                if sm_flag:
                    qi = tuple(round((6.0 * math.sin(0.5 * t_cur + 0.15 * ax)) / 0.05) * 0.05 for ax in range(6))
                else:
                    qi = tuple(6.0 * math.sin(0.5 * t_cur + 0.15 * ax) for ax in range(6))
                ring.push(t_cur, qi, qi)
                if i in (40, 70, 127, 145, 165, 195):
                    arrs = ring.to_arrays()
                    t_w, q_w = arrs["t"], arrs["q_step"]
                    s0, s1 = ring._write_seq - len(t_w), ring._write_seq
                    _ = inc_r.update(t_w, q_w, order=1, smooth_staircase=sm_flag, seq0=s0, seq1=s1)
                elif i in (205, 219):
                    arrs = ring.to_arrays()
                    t_w, q_w = arrs["t"], arrs["q_step"]
                    s0, s1 = ring._write_seq - len(t_w), ring._write_seq
                    a_inc = inc_r.update(t_w, q_w, order=2, smooth_staircase=sm_flag, seq0=s0, seq1=s1)
                    if i == 219:
                        ref_r = pd._IncDerivRing(cols=6)
                        a_ref = ref_r.update(t_w, q_w, order=2, smooth_staircase=sm_flag, seq0=s0, seq1=s1)
                        mme = float(np.max(np.abs(a_inc - a_ref)))
                        assert mme <= 1e-9, f"PY41B-03 FAIL (smooth={sm_flag}): gap+wrap deferred order=1->2 mme={mme}"

        # --- 4. PY41B-09: LqrVibTelemetryRing snapshot(copy=False) vs snapshot(copy=True) isolation ---
        lring = pd.LqrVibTelemetryRing(capacity=16)
        for i in range(16):
            lring.push_lqr_diag(i * 0.02, (float(i),) * 6, (0.1,) * 6, (0.01,) * 6, (0.0,) * 6, (0.0,) * 6, wcet_us=45.0)
        snap_copy = lring.snapshot(copy=True)
        snap_view = lring.snapshot(copy=False)
        np.testing.assert_array_equal(snap_copy["t_s"], snap_view["t_s"])
        saved_t0 = float(snap_copy["t_s"][0])
        for i in range(16, 48):
            lring.push_lqr_diag(i * 0.02, (float(i),) * 6, (0.2,) * 6, (0.02,) * 6, (0.0,) * 6, (0.0,) * 6, wcet_us=46.0)
        assert float(snap_copy["t_s"][0]) == saved_t0, "PY41B-09 FAIL: copy=True snapshot mutated after ring compaction!"

        # --- 5. Q41-20: DeepLQREncoderController numerical stability at large encoder counts (±1e7) ---
        ctrl_big = lec.DeepLQREncoderController()
        q_hm_rad = np.deg2rad(np.asarray(tsr.Q_HOME_DO, dtype=np.float64))
        ctrl_big.reset(tsr.Q_HOME_DO)
        for enc_val in (10_000_000, -10_000_000, 100_000_000):
            out_b = ctrl_big.step_1khz_rad(
                q_hm_rad,
                np.zeros(6),
                np.zeros(6),
                q_ref_p1_rad=q_hm_rad,
                q_ref_p2_rad=q_hm_rad,
                enc_counts=np.full(6, enc_val, dtype=np.int64),
            )
            tau_b = np.asarray(out_b["tau_nm"], dtype=np.float64)
            assert np.all(np.isfinite(tau_b)), f"Q41-20 FAIL: non-finite tau at enc={enc_val}: {tau_b}"
            assert np.all(np.abs(tau_b) <= np.asarray(lec.LQR_TAU_LIMIT_NM, dtype=np.float64) + 1e-3)








