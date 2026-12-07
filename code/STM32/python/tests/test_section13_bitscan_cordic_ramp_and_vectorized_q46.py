from __future__ import annotations

import ctypes
import gc
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import pytest

from modules import protocol, thong_so_robot, trajectory

_TESTS_DIR = Path(__file__).resolve().parent
_PYTHON_DIR = _TESTS_DIR.parent
_STM32_DIR = _PYTHON_DIR.parent
_ENCODER_DIR = _STM32_DIR / "stm" / "ENCODER"
_MAIN_C_PATH = _ENCODER_DIR / "Core" / "Src" / "main.c"
_ELF_PATH = _ENCODER_DIR / "Debug" / "ENCODER.elf"


def _compile_q46_host_dll(td: str) -> ctypes.CDLL:
    c_src = rf"""
#define ROBOT_PROTOCOL_HOST_TEST
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#define main robot_main_unused
#include "{_MAIN_C_PATH.as_posix()}"
#undef main

__declspec(dllexport) void host_q46_eval(
    int32_t dp, int16_t v0_q, int16_t v1_q, uint32_t dt_slots,
    int64_t *vel_out, int64_t *acc_out, int64_t *jrk_out
) {{
    pvt_compute_cubic_q46(dp, v0_q, v1_q, dt_slots, vel_out, acc_out, jrk_out);
}}
"""
    c_path = Path(td) / "q46_host.c"
    dll_path = Path(td) / "q46_host.dll"
    c_path.write_text(c_src, encoding="utf-8")
    comp = subprocess.run(
        [
            sys.executable, "-B", "-m", "ziglang", "cc",
            "-O2", "-Wall", "-Wextra", "-Wno-unknown-attributes", "-Wno-unused-function",
            "-shared", str(c_path), "-o", str(dll_path),
        ],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert comp.returncode == 0, f"ziglang host compile failed:\n{comp.stderr}"
    lib = ctypes.CDLL(str(dll_path))
    lib.host_q46_eval.argtypes = [
        ctypes.c_int32, ctypes.c_int16, ctypes.c_int16, ctypes.c_uint32,
        ctypes.POINTER(ctypes.c_int64), ctypes.POINTER(ctypes.c_int64), ctypes.POINTER(ctypes.c_int64),
    ]
    lib.host_q46_eval.restype = None
    return lib


def _free_dll(lib) -> None:
    try:
        ctypes.windll.kernel32.FreeLibrary(ctypes.c_void_p(lib._handle))
    except Exception:
        pass


def test_section13_zero_pinout_change_and_mach_read_only_invariants():
    """Verify exact 6-axis GPIO pinout invariants in main.c and untouched read-only mach/ assets."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")
    norm = re.sub(r"\s+", "", src)
    for exact in (
        "staticconstio_pinstep_pin[AXES]={{GPIOE,9},{GPIOB,4},{GPIOD,12},{GPIOA,0},{GPIOC,6},{GPIOE,5}};",
        "staticconstio_pindir_pin[AXES]={{GPIOD,0},{GPIOD,1},{GPIOD,3},{GPIOD,4},{GPIOD,5},{GPIOD,6}};",
        "staticconstio_pinena_pin[AXES]={{GPIOE,2},{GPIOE,6},{GPIOE,7},{GPIOE,8},{GPIOE,10},{GPIOE,12}};",
        "staticconstio_pinalm_pin[AXES]={{GPIOF,2},{GPIOF,3},{GPIOF,4},{GPIOF,5},{GPIOE,13},{GPIOE,14}};",
        "staticconstio_pinbrake_pin={GPIOB,14};",
        "staticconstio_pinestop_pin={GPIOC,0};",
    ):
        assert exact in norm, f"Pinout invariant broken: {exact}"

    mach_dir = _STM32_DIR.parent.parent / "bản vẽ" / "mach" / "mạch điều khiển" / "gia công smt"
    assert (mach_dir / "robot6dof_shield.kicad_sch").is_file()
    assert (mach_dir / "robot6dof_shield.kicad_pcb").is_file()
    assert not (_TESTS_DIR / "__pycache__").exists()


def test_section13_vectorized_q46_as_arrays_0_lsb_vs_legacy_and_c():
    """Verify precompute_q46_segments(as_arrays=True) matches as_arrays=False and C pvt_compute_cubic_q46 0-LSB over 1,000+ segs."""
    rng = np.random.default_rng(20261207)
    m = 1024
    dt_choices = np.array([800, 801, 1200, 1600, 4000, 8000, 16000, 23999, 24000], dtype=np.int64)
    dt_col = rng.choice(dt_choices, size=m)
    dp_mat = np.zeros((m, 6), dtype=np.int64)
    v0_mat = np.zeros((m, 6), dtype=np.int64)
    v1_mat = np.zeros((m, 6), dtype=np.int64)
    for ax in range(6):
        cap = 200000.0 if ax < 3 else 50000.0
        max_dp_arr = np.minimum(32767, (cap * dt_col * 2.5e-6).astype(np.int64))
        for i in range(m):
            lim = int(max_dp_arr[i])
            dp_mat[i, ax] = int(rng.integers(-lim, lim + 1))
        vlim = min(32000, int(cap * 0.16))
        v0_mat[:, ax] = rng.integers(-vlim, vlim + 1, size=m)
        v1_mat[:, ax] = rng.integers(-vlim, vlim + 1, size=m)

    # Inject tight boundary corners on index 0..3
    dt_col[0], dp_mat[0], v0_mat[0], v1_mat[0] = 800, [0] * 6, [0] * 6, [0] * 6
    dt_col[1], dp_mat[1], v0_mat[1], v1_mat[1] = 24000, [32767, -32768, 1200, -1200, 1, -1], [40, -40, 20, -20, 0, 0], [-40, 40, -20, 20, 0, 0]
    dt_col[2], dp_mat[2], v0_mat[2], v1_mat[2] = 801, [101, -101, 55, -55, 13, -13], [20000, -20000, 8000, -4000, 1200, -1200], [19999, -19999, 8001, -3999, 1201, -1199]

    segs_tup = [
        (int(dt_col[i]), tuple(int(x) for x in dp_mat[i]), tuple(int(x) for x in v0_mat[i]), tuple(int(x) for x in v1_mat[i]))
        for i in range(m)
    ]
    res_std = trajectory.precompute_q46_segments(segs_tup, as_arrays=False)
    res_arr = trajectory.precompute_q46_segments(segs_tup, as_arrays=True)

    assert res_arr["dt_slots"].dtype == np.uint16
    assert res_arr["safe_feed_permille"].dtype == np.uint16
    assert res_arr["dp"].dtype == np.int32
    assert res_arr["jrk_q46"].dtype == np.int32
    assert res_arr["vel_q46"].dtype == np.int64
    assert res_arr["acc_q46"].dtype == np.int64
    assert res_arr["fits_q46_wire"].all()

    for k in ("dt_slots", "safe_feed_permille", "dp", "v0_raw", "v1_raw", "vel_q46", "acc_q46", "jrk_q46", "vel_lo", "vel_hi", "acc_lo", "acc_hi"):
        assert np.array_equal(res_arr[k], res_std[k]), f"Mismatch for {k}"

    # Verify ndarray (N, 19) fast path matches tuple path
    inv_vs = 1.0 / float(thong_so_robot.PVT_VEL_SCALE)
    arr19 = np.column_stack((dt_col.astype(np.float64), dp_mat.astype(np.float64), v0_mat * inv_vs, v1_mat * inv_vs))
    res_nd = trajectory.precompute_q46_segments(arr19, as_arrays=True)
    for k in ("dt_slots", "safe_feed_permille", "dp", "vel_q46", "acc_q46", "jrk_q46"):
        assert np.array_equal(res_nd[k], res_arr[k]), f"ndarray fast-path mismatch on {k}"

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        lib = _compile_q46_host_dll(td)
        try:
            vq, aq, jq = ctypes.c_int64(), ctypes.c_int64(), ctypes.c_int64()
            for idx in range(m):
                dt = int(dt_col[idx])
                for ax in range(6):
                    lib.host_q46_eval(int(dp_mat[idx, ax]), int(v0_mat[idx, ax]), int(v1_mat[idx, ax]), dt, ctypes.byref(vq), ctypes.byref(aq), ctypes.byref(jq))
                    assert int(res_arr["vel_q46"][idx, ax]) == vq.value
                    assert int(res_arr["acc_q46"][idx, ax]) == aq.value
                    assert int(res_arr["jrk_q46"][idx, ax]) == jq.value
        finally:
            _free_dll(lib)
            del lib


def test_section13_vectorized_q46_plus_pack_pvt_q46_frames_under_budget():
    """Verify combined precompute_q46_segments(as_arrays=True) + pack_pvt_q46_frames on 1,000 segs runs < 2.5 ms and emits valid 0x2A CRC frames."""
    rng = np.random.default_rng(1302)
    n = 1000
    inv_vs = 1.0 / float(thong_so_robot.PVT_VEL_SCALE)
    arr19 = np.zeros((n, 19), dtype=np.float64)
    arr19[:, 0] = rng.integers(800, 16001, size=n)
    arr19[:, 1:7] = rng.integers(-200, 201, size=(n, 6))
    arr19[:, 7:13] = rng.integers(-4000, 4001, size=(n, 6)) * inv_vs
    arr19[:, 13:19] = rng.integers(-4000, 4001, size=(n, 6)) * inv_vs

    q_warm = trajectory.precompute_q46_segments(arr19, as_arrays=True)
    raw_warm, spans_warm = protocol.pack_pvt_q46_frames(q_warm, start_seq=3, as_bytes=True, return_spans=True)
    assert len(raw_warm) == n * 132 and len(spans_warm) == n

    dec = protocol.Decoder()
    frames = dec.feed(raw_warm)
    assert dec.crc_errors == 0 and len(frames) == n
    for idx, (ft, fq, pl) in enumerate(frames):
        assert ft == protocol.PVT_Q46
        assert fq == ((3 + idx) & 0xFF)
        u = protocol.unpack_pvt_q46_payload(pl)
        assert u["dt_slots"] == int(arr19[idx, 0])
        assert u["dp"] == tuple(int(x) for x in arr19[idx, 1:7])

    times_ms = []
    was_gc = gc.isenabled()
    gc.disable()
    try:
        for _ in range(7):
            t0 = time.perf_counter()
            q46 = trajectory.precompute_q46_segments(arr19, as_arrays=True)
            raw_b, sp_b = protocol.pack_pvt_q46_frames(q46, start_seq=0, as_bytes=True, return_spans=True)
            times_ms.append((time.perf_counter() - t0) * 1000.0)
            assert len(raw_b) == n * 132 and len(sp_b) == n
    finally:
        if was_gc:
            gc.enable()

    assert min(times_ms) < 2.5, f"Combined 1k Q46 precompute+pack too slow: min={min(times_ms):.3f}ms ({times_ms})"


def test_section13_ik_geom_lru_cache_hit_miss_equivalence_and_speedup():
    """Verify excel_cycle hits _IK_GEOM_LRU_CACHE when varying Vmax/Amax/ZVD/TOPP-RA/dt_s on identical D2, matching use_ik_cache=False."""
    spd = thong_so_robot.steps_per_degree_for_ppr(400.0)
    t_theta = np.linspace(0.0, 2.0 * np.pi, 40)
    raw = {
        "worksheet": "XYZ_SPLINE",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.column_stack((
            220.0 + 18.0 * np.cos(t_theta),
            -35.0 + 70.0 * (t_theta / (2.0 * np.pi)),
            180.0 - 14.0 * np.sin(2.0 * t_theta),
        )),
        "input_RPY": np.column_stack((
            4.0 * np.sin(t_theta),
            180.0 - 3.0 * np.cos(t_theta),
            8.0 * (t_theta / (2.0 * np.pi)),
        )),
        "input_rows": list(range(2, 42)),
    }

    # Warm lazy SciPy / ZVD / TOPPRA modules once so timing measures IK cache hit vs miss directly
    _ = trajectory.excel_cycle(
        None, spacing_mm=5.0, dt_s=0.03, steps_per_degree=spd,
        enable_toppra=True, enable_zvd=True, shaper_mode="ZVD", raw_data=raw, use_ik_cache=False,
    )
    trajectory._IK_GEOM_LRU_CACHE.clear()
    info1, info2, info3, info_ref2, info_ref3 = {}, {}, {}, {}, {}

    t0 = time.perf_counter()
    pts1 = trajectory.excel_cycle(None, spacing_mm=0.1, dt_s=0.03, steps_per_degree=spd, info=info1, max_rate=20000, max_accel=4000, raw_data=raw)
    t_miss_ms = (time.perf_counter() - t0) * 1000.0
    assert info1["ik_cache_hit"] is False and len(pts1) >= 2

    t1_fast = time.perf_counter()
    pts_fast = trajectory.excel_cycle(
        None, spacing_mm=0.1, dt_s=0.03, steps_per_degree=spd, info=info2,
        max_rate=35000, max_accel=7000, raw_data=raw,
    )
    t_hit_fast_ms = (time.perf_counter() - t1_fast) * 1000.0
    assert info2["ik_cache_hit"] is True and len(pts_fast) >= 2
    assert t_hit_fast_ms < t_miss_ms * 0.45, f"Cache hit not faster enough: hit={t_hit_fast_ms:.2f}ms miss={t_miss_ms:.2f}ms"

    t1 = time.perf_counter()
    pts2 = trajectory.excel_cycle(
        None, spacing_mm=0.1, dt_s=0.02, steps_per_degree=spd, info=info2,
        max_rate=30000, max_accel=6000, enable_zvd=True, shaper_mode="ZVD", raw_data=raw,
    )
    t_hit2_ms = (time.perf_counter() - t1) * 1000.0
    assert info2["ik_cache_hit"] is True

    t2 = time.perf_counter()
    pts3 = trajectory.excel_cycle(
        None, spacing_mm=0.1, dt_s=0.01, steps_per_degree=spd, info=info3,
        max_rate=40000, max_accel=8000, enable_toppra=True, enable_zvd=False, raw_data=raw,
    )
    t_hit3_ms = (time.perf_counter() - t2) * 1000.0
    assert info3["ik_cache_hit"] is True

    t_r2 = time.perf_counter()
    pts_ref2 = trajectory.excel_cycle(
        None, spacing_mm=0.1, dt_s=0.02, steps_per_degree=spd, info=info_ref2,
        max_rate=30000, max_accel=6000, enable_zvd=True, shaper_mode="ZVD", raw_data=raw, use_ik_cache=False,
    )
    t_ref2_ms = (time.perf_counter() - t_r2) * 1000.0
    t_r3 = time.perf_counter()
    pts_ref3 = trajectory.excel_cycle(
        None, spacing_mm=0.1, dt_s=0.01, steps_per_degree=spd, info=info_ref3,
        max_rate=40000, max_accel=8000, enable_toppra=True, enable_zvd=False, raw_data=raw, use_ik_cache=False,
    )
    t_ref3_ms = (time.perf_counter() - t_r3) * 1000.0
    assert info_ref2["ik_cache_hit"] is False and info_ref3["ik_cache_hit"] is False
    assert t_hit2_ms < t_ref2_ms * 0.55 and t_hit3_ms < t_ref3_ms
    assert np.allclose(np.asarray(pts2), np.asarray(pts_ref2), atol=1e-12)
    assert np.allclose(np.asarray(pts3), np.asarray(pts_ref3), atol=1e-12)


def test_section13_ik_geom_lru_cache_eviction_and_mutation_isolation():
    """Verify _IK_GEOM_LRU_CACHE enforces LRU cap (<= 8) and external mutation of returned arrays does not poison cached values."""
    spd = thong_so_robot.steps_per_degree_for_ppr(400.0)
    trajectory._IK_GEOM_LRU_CACHE.clear()

    def _make_raw(offset_x: float):
        return {
            "worksheet": "XYZ_SPLINE",
            "xyz_columns": ("X", "Y", "Z"),
            "removed_duplicate_rows": [],
            "input_P": np.array([[220.0 + offset_x, -20.0, 180.0], [230.0 + offset_x, 10.0, 180.0]], dtype=float),
            "input_RPY": np.tile([0.0, 180.0, 0.0], (2, 1)),
            "input_rows": [2, 3],
        }

    # Verify mutation isolation via cached info['q_raw'] / returned arrays
    raw0 = _make_raw(0.0)
    info_a = {}
    pts_a = trajectory.excel_cycle(None, spacing_mm=5.0, dt_s=0.03, steps_per_degree=spd, info=info_a, enable_zvd=True, raw_data=raw0)
    assert info_a["ik_cache_hit"] is False
    snapshot_a = np.asarray(pts_a).copy()
    if "q_raw" in info_a:
        info_a["q_raw"][:] = 999.0
    if "pre_zvd_points" in info_a:
        info_a["pre_zvd_points"][:] = -999.0
    pts_a[0] = (999.0,) * 7

    info_b = {}
    pts_b = trajectory.excel_cycle(None, spacing_mm=5.0, dt_s=0.03, steps_per_degree=spd, info=info_b, enable_zvd=True, raw_data=raw0)
    assert info_b["ik_cache_hit"] is True
    assert np.allclose(np.asarray(pts_b), snapshot_a, atol=1e-12)

    # Fill 9 distinct geometries -> cap must stay <= _MAX_IK_GEOM_CACHE (8) and oldest evicted
    for idx in range(1, 10):
        trajectory.excel_cycle(None, spacing_mm=5.0, dt_s=0.03, steps_per_degree=spd, info={}, raw_data=_make_raw(float(idx) * 1.5))
    assert len(trajectory._IK_GEOM_LRU_CACHE) <= int(trajectory._MAX_IK_GEOM_CACHE)

    info_evicted = {}
    trajectory.excel_cycle(None, spacing_mm=5.0, dt_s=0.03, steps_per_degree=spd, info=info_evicted, raw_data=raw0)
    assert info_evicted["ik_cache_hit"] is False


def _compile_m13_runtime_dll(td: str) -> ctypes.CDLL:
    """Compile real STM32 main.c under -DROBOT_RUNTIME_TEST exposing Mục 13 DMA, packed delta, CORDIC C2 ramp & STOP prefix."""
    hal_h = r"""
#ifndef FIRMWARE_TEST_HAL_H
#define FIRMWARE_TEST_HAL_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
typedef struct { volatile uint32_t MODER, OTYPER, OSPEEDR, PUPDR, IDR, ODR, BSRR, LCKR, AFR[2]; } GPIO_TypeDef;
typedef struct { volatile uint32_t CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER, CNT, PSC, ARR, RCR, CCR1, CCR2, CCR3, CCR4, BDTR, DCR, DMAR; } TIM_TypeDef;
static GPIO_TypeDef _g[6];
static TIM_TypeDef _t[8];
#define GPIOA (&_g[0])
#define GPIOB (&_g[1])
#define GPIOC (&_g[2])
#define GPIOD (&_g[3])
#define GPIOE (&_g[4])
#define GPIOF (&_g[5])
#define TIM1  (&_t[0])
#define TIM2  (&_t[1])
#define TIM3  (&_t[2])
#define TIM4  (&_t[3])
#define TIM6  (&_t[4])
#define TIM8  (&_t[5])
#define TIM23 (&_t[6])
#define TIM24 (&_t[7])
static uint32_t uwTick = 0u;
static inline uint32_t HAL_GetTick(void) { return uwTick; }
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}
static inline void __DMB(void) {}
static inline void __DSB(void) {}
static inline void __NOP(void) {}
void robot_test_pin(GPIO_TypeDef *port, uint8_t pin, int high);
void robot_test_capture(const uint8_t *data, size_t n);
#endif
"""
    harness_c = rf"""
#define main robot_mcu_main_unused
#include "{_MAIN_C_PATH.as_posix()}"
#undef main

void robot_test_pin(GPIO_TypeDef *port, uint8_t pin, int high) {{ (void)port; (void)pin; (void)high; }}
static uint8_t rt_tx_buf[8192];
static size_t rt_tx_len = 0u;
void robot_test_capture(const uint8_t *data, size_t n) {{
    if (rt_tx_len + n <= sizeof(rt_tx_buf)) {{
        for (size_t i = 0u; i < n; i++) rt_tx_buf[rt_tx_len + i] = data[i];
        rt_tx_len += n;
    }}
}}

__declspec(dllexport) void rt_get_pin_maps(uint8_t *step_p_out, uint32_t *step_bit_out, uint32_t *dir_bit_out) {{
    for (unsigned i = 0u; i < AXES; i++) {{
        step_p_out[i] = step_port_idx[i];
        step_bit_out[i] = step_bsrr_xor[i] & 0xFFFFu;
        dir_bit_out[i] = dir_pin_bit[i];
    }}
}}

__declspec(dllexport) void rt_reset_state(void) {{
    Motion_Init_DTCM_Defaults();
    stop_now();
    memset(step_wave, 0, sizeof(step_wave));
    memset(&decoder, 0, sizeof(decoder));
    rt_tx_len = 0u;
    uwTick = 1000u;
    GPIOC->IDR = (1u << 0u);
    GPIOF->IDR = 0xFFFFu;
    GPIOE->IDR = 0xFFFFu;
    estop_boot_settle_ticks = ESTOP_BOOT_SETTLE_HALF_MS;
    estop_high_cnt = ESTOP_DEBOUNCE_TICKS;
    estop_low_cnt = 0u;
    estop_tripped = 0u;
    estop_latched = 0u;
    bypass_alarm = 1u;
    homed = 1u;
    armed = 1u;
    on_enabled = 1u;
    brake_released = 1u;
    driver_mask = 0x3Fu;
    bench_active = 0u;
    dma_pvt_mode = 1u;
    g_feed_override_q24 = FEED_ONE_Q24;
    g_feed_override_permille = 1000u;
    feed_q24 = FEED_ONE_Q24;
    feed_phase_q24 = FEED_ONE_Q24;
    feed_ramp_start_q24 = FEED_ONE_Q24;
    feed_ramp_goal_q24 = FEED_ONE_Q24;
    feed_ramp_u_q24 = FEED_ONE_Q24;
    for (unsigned i = 0u; i < AXES; i++) {{
        commanded[i] = 0;
        encoder_zero[i] = 0;
        dma_producer_pos[i] = 0;
        planned_rate[i] = 0;
        pulse_direction[i] = 0;
    }}
}}

__declspec(dllexport) size_t rt_feed_wire(const uint8_t *wire, size_t n, uint8_t *tx_out, size_t tx_cap) {{
    rt_tx_len = 0u;
    robot_feed(&decoder, wire, n, command, NULL);
    size_t copy_n = (rt_tx_len <= tx_cap) ? rt_tx_len : tx_cap;
    if (copy_n > 0u) memcpy(tx_out, rt_tx_buf, copy_n);
    return copy_n;
}}

__declspec(dllexport) void rt_start_pvt(uint32_t *wave01_out) {{
    dma_pvt_mode = 1u;
    dma_active_slots = PVT_DMA_SLOTS;
    dma_active_half = PVT_DMA_HALF;
    dma_fault = 0u;
    dma_phase = 0u;
    dma_tick_active = 0u;
    dma_generating = 0u;
    dma_last_half = 0u;
    pvt_seg_slots_rem = 0u;
    memset(pvt_axes, 0, sizeof(pvt_axes));
    memset(pt_pending, 0, sizeof(pt_pending));
    pause_requested = 0u;
    paused = 0u;
    uint32_t init_feed = g_feed_override_q24;
    if (count > 0u && q[tail].max_safe_feed_q24 > 0u && init_feed > q[tail].max_safe_feed_q24) {{
        init_feed = q[tail].max_safe_feed_q24;
    }}
    feed_q24 = init_feed;
    feed_phase_q24 = (init_feed > FEED_ONE_Q24) ? FEED_ONE_Q24 : init_feed;
    feed_acc_q24 = 0u;
    feed_ramp_start_q24 = init_feed;
    feed_ramp_goal_q24 = init_feed;
    feed_ramp_u_q24 = FEED_ONE_Q24;
    feed_ramp_axis = AXES;
    feed_ramp_remainder = 0ULL;
    for (unsigned i = 0u; i < AXES; i++) dma_producer_pos[i] = commanded[i];
    dma_running = 1u;
    moving = 1u;
    dma_fill_half_pvt(0u);
    dma_fill_half_pvt(1u);
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        memcpy(&wave01_out[p * PVT_DMA_SLOTS], &step_wave[p][0], PVT_DMA_SLOTS * sizeof(uint32_t));
    }}
}}

__declspec(dllexport) int rt_step_half(unsigned half, uint32_t *half_wave_out, int32_t *cmd_out) {{
    for (unsigned i = 0u; i < AXES; i++) commanded[i] += dma_half_delta[half][i];
    dma_last_half = (uint8_t)(half ^ 1u);
    feed_ramp(32u);
    dma_fill_half_pvt(half);
    unsigned first = half * PVT_DMA_HALF;
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        memcpy(&half_wave_out[p * PVT_DMA_HALF], &step_wave[p][first], PVT_DMA_HALF * sizeof(uint32_t));
    }}
    uint8_t rem_busy = 0u;
    for (unsigned i = 0u; i < AXES; i++) {{
        if (pvt_axes[i].pending_pulses != 0 || pvt_axes[i].step_hold_slots != 0u ||
            pvt_axes[i].step_cooldown != 0u || pvt_axes[i].dir_guard != 0u) {{
            rem_busy = 1u;
        }}
        cmd_out[i] = commanded[i];
    }}
    uint8_t other = (uint8_t)(half ^ 1u);
    uint8_t other_nz = 0u;
    for (unsigned i = 0u; i < AXES; i++) {{
        if (dma_half_delta[other][i] != 0) other_nz = 1u;
    }}
    return (dma_generating || count > 0u || rem_busy || other_nz || dma_half_busy[half] != 0u || dma_half_busy[other] != 0u) ? 1 : 0;
}}

__declspec(dllexport) void rt_start_move(uint32_t *wave01_out) {{
    dma_pvt_mode = 0u;
    dma_active_slots = STEP_DMA_SLOTS;
    dma_active_half = STEP_DMA_HALF;
    dma_fault = 0u;
    dma_phase = 0u;
    dma_tick_active = 0u;
    dma_generating = 0u;
    dma_last_half = 0u;
    memset(pt_pending, 0, sizeof(pt_pending));
    pause_requested = 0u;
    paused = 0u;
    feed_q24 = g_feed_override_q24;
    feed_phase_q24 = (feed_q24 > FEED_ONE_Q24) ? FEED_ONE_Q24 : feed_q24;
    feed_acc_q24 = 0u;
    for (unsigned i = 0u; i < AXES; i++) dma_producer_pos[i] = commanded[i];
    dma_running = 1u;
    moving = 1u;
    dma_fill_half(0u);
    dma_fill_half(1u);
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        memcpy(&wave01_out[p * STEP_DMA_SLOTS], &step_wave[p][0], STEP_DMA_SLOTS * sizeof(uint32_t));
    }}
}}

__declspec(dllexport) void rt_read_packed_half(unsigned half, uint16_t *out_128) {{
    memcpy(out_128, dma_slot_delta_packed[half & 1u], PVT_DMA_HALF * sizeof(uint16_t));
}}

__declspec(dllexport) void rt_check_stop_prefix(unsigned half, unsigned consumed, int32_t *cmd_before, int32_t *cmd_after) {{
    for (unsigned i = 0u; i < AXES; i++) cmd_before[i] = commanded[i];
    dma_add_prefix(half, consumed);
    for (unsigned i = 0u; i < AXES; i++) {{
        cmd_after[i] = commanded[i];
        commanded[i] = cmd_before[i];
    }}
}}

__declspec(dllexport) uint32_t rt_shape_c2_q24(uint32_t u_q24) {{
    return feed_ramp_shape_c2_q24(u_q24);
}}

__declspec(dllexport) void rt_step_feed_ramp(unsigned logical_ticks, uint32_t *feed_out, uint32_t *u_out) {{
    feed_ramp(logical_ticks);
    *feed_out = feed_q24;
    *u_out = feed_ramp_u_q24;
}}

__declspec(dllexport) void rt_set_pause_req(uint8_t val) {{
    pause_requested = val ? 1u : 0u;
}}
"""
    (Path(td) / "firmware_test_hal.h").write_text(hal_h, encoding="utf-8")
    c_path = Path(td) / "m13_runtime.c"
    dll_path = Path(td) / "m13_runtime.dll"
    c_path.write_text(harness_c, encoding="utf-8")
    comp = subprocess.run(
        [
            sys.executable, "-B", "-m", "ziglang", "cc",
            "-O2", "-DROBOT_RUNTIME_TEST", "-Wall", "-Wextra",
            "-Wno-unknown-attributes", "-Wno-unused-function",
            f"-I{td}", "-shared", str(c_path), "-o", str(dll_path),
        ],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert comp.returncode == 0, f"M13 C runtime compile failed:\n{comp.stderr}"
    lib = ctypes.CDLL(str(dll_path))
    lib.rt_feed_wire.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t, ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t]
    lib.rt_feed_wire.restype = ctypes.c_size_t
    lib.rt_step_half.argtypes = [ctypes.c_uint, ctypes.POINTER(ctypes.c_uint32), ctypes.POINTER(ctypes.c_int32)]
    lib.rt_step_half.restype = ctypes.c_int
    lib.rt_shape_c2_q24.argtypes = [ctypes.c_uint32]
    lib.rt_shape_c2_q24.restype = ctypes.c_uint32
    lib.rt_step_feed_ramp.argtypes = [ctypes.c_uint, ctypes.POINTER(ctypes.c_uint32), ctypes.POINTER(ctypes.c_uint32)]
    return lib


def _extract_bsrr_slot_deltas(wave_5xS: np.ndarray, cur_dir: list[int], prev_high: list[bool], step_p: list[int], step_bit: list[int], dir_bit: list[int]) -> np.ndarray:
    """Decode per-slot (+1 / -1 / 0) actual BSRR step rising edges across all 6 axes from step_wave[5][S]."""
    slots = wave_5xS.shape[1]
    out = np.zeros((slots, 6), dtype=np.int32)
    for s in range(slots):
        wd = int(wave_5xS[3, s])
        for ax in range(6):
            db = dir_bit[ax]
            if wd & db:
                cur_dir[ax] = 1
            elif wd & (db << 16):
                cur_dir[ax] = -1
            ws = int(wave_5xS[step_p[ax], s])
            sb = step_bit[ax]
            is_high = bool(ws & sb) and not bool(ws & (sb << 16))
            if is_high and not prev_high[ax]:
                assert cur_dir[ax] != 0, f"Step pulse emitted with unset DIR on axis {ax} slot {s}"
                out[s, ax] = cur_dir[ax]
            prev_high[ax] = is_high
    return out


def test_section13_bitscan_ctz_register_bitmasks_fastpath_and_packed_delta_structure():
    """Verify Mục 13.1 structural optimizations in main.c: __builtin_ctz, register bitmasks, 100% feed fast-path, and 2-bit packed DTCM delta."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")
    assert re.search(r"static\s+uint16_t\s+dma_slot_delta_packed\[2\]\[PVT_DMA_HALF\]\s+ROBOT_SEC_DTCM", src)
    assert "dma_slot_delta[" not in src, "Uncompressed int8_t dma_slot_delta still exists!"

    m_fill = re.search(r"ROBOT_ITCM_NOLOOP\s+static\s+void\s+dma_fill_half_pvt\s*\([^)]*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_fill is not None
    fn_fill = m_fill.group(0)
    assert fn_fill.count("__builtin_ctz") >= 4
    for tok in (
        "held_mask",
        "cool_mask",
        "guard_mask",
        "emit_mask",
        "eff_feed_q24 == FEED_ONE_Q24 && feed_acc_q24 == 0u && dma_generating && pvt_seg_slots_rem > 1u",
        "dma_slot_delta_packed[half][k] = (uint16_t)slot_delta_pack",
    ):
        assert tok in fn_fill, f"Missing Mục 13 optimization token in dma_fill_half_pvt: {tok!r}"
    for banned in ("held_this_slot", "cooling_this_slot", "dir_guard_this_slot"):
        assert banned not in fn_fill

    m_part = re.search(r"ROBOT_ITCM_FUNC\s+static\s+void\s+dma_account_partial\s*\([^)]*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_part is not None
    assert "unpack_slot_delta_2b(dma_slot_delta_packed[half][slot], i)" in m_part.group(0)


def test_section13_c_runtime_fastpath_vs_feed_override_bsrr_bit_exact():
    """Verify compiled C dma_fill_half_pvt 100% fast-path vs FEED_OVERRIDE (50%..150%) produces 0-drift BSRR pulses across 1, 3, and 6-axis reversals."""
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        lib = _compile_m13_runtime_dll(td)
        try:
            sp_c = (ctypes.c_uint8 * 6)()
            sb_c = (ctypes.c_uint32 * 6)()
            db_c = (ctypes.c_uint32 * 6)()
            lib.rt_get_pin_maps(sp_c, sb_c, db_c)
            step_p = [int(sp_c[i]) for i in range(6)]
            step_bit = [int(sb_c[i]) for i in range(6)]
            dir_bit = [int(db_c[i]) for i in range(6)]

            cases = [
                # 1-axis odd (wrist J4 <= 50 kHz physical cap: 120/1600 = 30 kHz -> v_raw = 4800)
                [(1600, (0, 0, 0, 120, 0, 0), (0, 0, 0, 4800, 0, 0), (0, 0, 0, 4800, 0, 0)),
                 (1600, (0, 0, 0, -90, 0, 0), (0, 0, 0, -3600, 0, 0), (0, 0, 0, -3600, 0, 0))],
                # 3-axis bidirectional + rapid reversal
                [(2000, (180, -140, 210, 0, 0, 0), (5760, -4480, 6720, 0, 0, 0), (5760, -4480, 6720, 0, 0, 0)),
                 (2000, (-120, 110, -160, 0, 0, 0), (-3840, 3520, -5120, 0, 0, 0), (-3840, 3520, -5120, 0, 0, 0))],
                # All 6 axes simultaneous + reversal
                [(2400, (310, -250, 190, 80, -65, 50), (8267, -6667, 5067, 2133, -1733, 1333), (8267, -6667, 5067, 2133, -1733, 1333)),
                 (2400, (-210, 175, -130, -55, 45, -35), (-5600, 4667, -3467, -1467, 1200, -933), (-5600, 4667, -3467, -1467, 1200, -933))],
            ]
            dec = protocol.Decoder()
            for segs in cases:
                expected_dp = tuple(int(sum(s[1][ax] for s in segs)) for ax in range(6))
                q46_raw, _ = protocol.pack_pvt_q46_frames(trajectory.precompute_q46_segments(segs, as_arrays=True), as_bytes=True, return_spans=True)
                outputs = {}
                for feed_pct in (1000, 500, 1500):
                    lib.rt_reset_state()
                    if feed_pct != 1000:
                        ovr_f = protocol.frame(protocol.FEED_OVERRIDE, 0x05, feed_pct.to_bytes(2, "little"))
                        tx_b = (ctypes.c_uint8 * 512)()
                        lib.rt_feed_wire((ctypes.c_uint8 * len(ovr_f)).from_buffer_copy(ovr_f), len(ovr_f), tx_b, 512)
                    w_arr = (ctypes.c_uint8 * len(q46_raw)).from_buffer_copy(q46_raw)
                    tx_arr = (ctypes.c_uint8 * 2048)()
                    tx_n = lib.rt_feed_wire(w_arr, len(q46_raw), tx_arr, 2048)
                    ack_f = dec.feed(bytes(tx_arr[:tx_n]))
                    assert dec.crc_errors == 0 and len(ack_f) == len(segs) and all(f[0] == protocol.ACK for f in ack_f)

                    init_w = (ctypes.c_uint32 * (5 * 256))()
                    lib.rt_start_pvt(init_w)
                    w_np = np.frombuffer(init_w, dtype=np.uint32).reshape(5, 256)
                    cur_dir = [0] * 6
                    prev_high = [False] * 6
                    bsrr_totals = _extract_bsrr_slot_deltas(w_np, cur_dir, prev_high, step_p, step_bit, dir_bit).sum(axis=0)
                    half_w = (ctypes.c_uint32 * (5 * 128))()
                    cmd6 = (ctypes.c_int32 * 6)()
                    for st in range(1200):
                        more = lib.rt_step_half(st & 1, half_w, cmd6)
                        h_np = np.frombuffer(half_w, dtype=np.uint32).reshape(5, 128)
                        bsrr_totals += _extract_bsrr_slot_deltas(h_np, cur_dir, prev_high, step_p, step_bit, dir_bit).sum(axis=0)
                        if not more:
                            break
                    assert not more
                    cmd_tuple = tuple(int(cmd6[k]) for k in range(6))
                    assert cmd_tuple == expected_dp
                    assert tuple(int(x) for x in bsrr_totals) == expected_dp
                    outputs[feed_pct] = cmd_tuple
                assert outputs[1000] == outputs[500] == outputs[1500] == expected_dp
        finally:
            _free_dll(lib)
            del lib


def test_section13_c_runtime_packed_delta_stop_mid_half_pvt_single_pulse_exact():
    """Verify dma_slot_delta_packed decodes single +1/-1/0 pulses on STOP mid-half across PVT 128-slot buffers (consumed=0..128)."""
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        lib = _compile_m13_runtime_dll(td)
        try:
            sp_c = (ctypes.c_uint8 * 6)()
            sb_c = (ctypes.c_uint32 * 6)()
            db_c = (ctypes.c_uint32 * 6)()
            lib.rt_get_pin_maps(sp_c, sb_c, db_c)
            step_p = [int(sp_c[i]) for i in range(6)]
            step_bit = [int(sb_c[i]) for i in range(6)]
            dir_bit = [int(db_c[i]) for i in range(6)]

            segs = [(800, (29, -23, 17, -13, 11, -7), (5800, -4600, 3400, -2600, 2200, -1400), (5800, -4600, 3400, -2600, 2200, -1400))]
            raw_b, _ = protocol.pack_pvt_q46_frames(trajectory.precompute_q46_segments(segs, as_arrays=True), as_bytes=True, return_spans=True)
            lib.rt_reset_state()
            tx_arr = (ctypes.c_uint8 * 512)()
            lib.rt_feed_wire((ctypes.c_uint8 * len(raw_b)).from_buffer_copy(raw_b), len(raw_b), tx_arr, 512)

            init_w = (ctypes.c_uint32 * (5 * 256))()
            lib.rt_start_pvt(init_w)
            w01 = np.frombuffer(init_w, dtype=np.uint32).reshape(5, 256)
            cur_dir = [0] * 6
            prev_high = [False] * 6
            bsrr_01 = _extract_bsrr_slot_deltas(w01, cur_dir, prev_high, step_p, step_bit, dir_bit)

            pk0 = (ctypes.c_uint16 * 128)()
            pk1 = (ctypes.c_uint16 * 128)()
            lib.rt_read_packed_half(0, pk0)
            lib.rt_read_packed_half(1, pk1)
            for k in range(128):
                for ax in range(6):
                    c0 = (int(pk0[k]) >> (2 * ax)) & 3
                    d0 = 1 if c0 == 1 else (-1 if c0 == 2 else 0)
                    assert d0 == int(bsrr_01[k, ax])
                    c1 = (int(pk1[k]) >> (2 * ax)) & 3
                    d1 = 1 if c1 == 1 else (-1 if c1 == 2 else 0)
                    assert d1 == int(bsrr_01[128 + k, ax])

            cmd_before = (ctypes.c_int32 * 6)()
            cmd_after = (ctypes.c_int32 * 6)()
            for consumed in (0, 1, 17, 37, 64, 95, 127, 128):
                lib.rt_check_stop_prefix(0, consumed, cmd_before, cmd_after)
                got = [int(cmd_after[i]) - int(cmd_before[i]) for i in range(6)]
                exp = [int(x) for x in bsrr_01[:consumed].sum(axis=0)]
                assert got == exp, f"PVT half 0 STOP prefix mismatch at consumed={consumed}: {got} vs {exp}"

                lib.rt_check_stop_prefix(1, consumed, cmd_before, cmd_after)
                got1 = [int(cmd_after[i]) - int(cmd_before[i]) for i in range(6)]
                exp1 = [int(x) for x in bsrr_01[128 : 128 + consumed].sum(axis=0)]
                assert got1 == exp1, f"PVT half 1 STOP prefix mismatch at consumed={consumed}: {got1} vs {exp1}"
        finally:
            _free_dll(lib)
            del lib


def test_section13_c_runtime_packed_delta_stop_mid_half_move_single_pulse_exact():
    """Verify dma_slot_delta_packed decodes single +1/-1/0 pulses on STOP mid-half for legacy ROBOT_MOVE 0x04 64-slot buffers."""
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        lib = _compile_m13_runtime_dll(td)
        try:
            sp_c = (ctypes.c_uint8 * 6)()
            sb_c = (ctypes.c_uint32 * 6)()
            db_c = (ctypes.c_uint32 * 6)()
            lib.rt_get_pin_maps(sp_c, sb_c, db_c)
            step_p = [int(sp_c[i]) for i in range(6)]
            step_bit = [int(sb_c[i]) for i in range(6)]
            dir_bit = [int(db_c[i]) for i in range(6)]

            lib.rt_reset_state()
            mv_payload = protocol.move_payload(5000, (42, -31, 24, -19, 13, -8))
            mv_frame = protocol.frame(protocol.MOVE, 1, mv_payload)
            tx_arr = (ctypes.c_uint8 * 512)()
            lib.rt_feed_wire((ctypes.c_uint8 * len(mv_frame)).from_buffer_copy(mv_frame), len(mv_frame), tx_arr, 512)

            init_w = (ctypes.c_uint32 * (5 * 128))()
            lib.rt_start_move(init_w)
            w01 = np.frombuffer(init_w, dtype=np.uint32).reshape(5, 128)
            cur_dir = [0] * 6
            prev_high = [False] * 6
            bsrr_01 = _extract_bsrr_slot_deltas(w01, cur_dir, prev_high, step_p, step_bit, dir_bit)

            cmd_before = (ctypes.c_int32 * 6)()
            cmd_after = (ctypes.c_int32 * 6)()
            for consumed in (0, 1, 19, 32, 63, 64):
                lib.rt_check_stop_prefix(0, consumed, cmd_before, cmd_after)
                got = [int(cmd_after[i]) - int(cmd_before[i]) for i in range(6)]
                exp = [int(x) for x in bsrr_01[:consumed].sum(axis=0)]
                assert got == exp, f"MOVE half 0 STOP prefix mismatch at consumed={consumed}: {got} vs {exp}"

                lib.rt_check_stop_prefix(1, consumed, cmd_before, cmd_after)
                got1 = [int(cmd_after[i]) - int(cmd_before[i]) for i in range(6)]
                exp1 = [int(x) for x in bsrr_01[64 : 64 + consumed].sum(axis=0)]
                assert got1 == exp1, f"MOVE half 1 STOP prefix mismatch at consumed={consumed}: {got1} vs {exp1}"
        finally:
            _free_dll(lib)
            del lib


def test_section13_cordic_c2_ramp_source_nres0_primask_negative_arg_and_314160_den():
    """Verify feed_ramp_shape_c2_q24 uses CORDIC NRES=0, PRIMASK lock, negative arg_q31 avoiding +1.0, 314160ULL den, and tight Raised-Cosine accuracy."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")
    m_shape = re.search(r"ROBOT_ITCM_FUNC\s+static\s+inline\s+uint32_t\s+feed_ramp_shape_c2_q24\s*\([^)]*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_shape is not None
    fn_shape = m_shape.group(0)
    assert "CORDIC_CSR_NRES" not in fn_shape, "feed_ramp_shape_c2_q24 must configure NRES=0 (1 RDATA read)!"
    assert "(0u << CORDIC_CSR_FUNC_Pos)" in fn_shape
    assert "__get_PRIMASK()" in fn_shape and "__disable_irq()" in fn_shape and "__set_PRIMASK(" in fn_shape
    assert "((int64_t)u_q24 - (int64_t)FEED_ONE_Q24) << 7u" in fn_shape

    m_ramp = re.search(r"ROBOT_ITCM_FUNC\s+static\s+void\s+feed_ramp\s*\([^)]*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_ramp is not None
    fn_ramp = m_ramp.group(0)
    assert "314160ULL" in fn_ramp and "300000ULL" not in fn_ramp
    assert "feed_ramp_shape_c2_q24(feed_ramp_u_q24)" in fn_ramp

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        lib = _compile_m13_runtime_dll(td)
        try:
            assert lib.rt_shape_c2_q24(0) == 0
            assert lib.rt_shape_c2_q24(1 << 24) == (1 << 24)
            prev = 0
            max_err = 0.0
            for k in range(1, 256):
                u_q24 = (k << 24) // 256
                got = int(lib.rt_shape_c2_q24(u_q24)) / float(1 << 24)
                exp = 0.5 * (1.0 - float(np.cos(np.pi * (k / 256.0))))
                assert got >= prev / float(1 << 24) - 1e-9
                prev = int(lib.rt_shape_c2_q24(u_q24))
                max_err = max(max_err, abs(got - exp))
            assert max_err < 2e-6, f"Fallback Raised-Cosine max error too high: {max_err}"
        finally:
            _free_dll(lib)
            del lib


def test_section13_c_runtime_feed_ramp_c2_accel_bound_and_pause_resume_override():
    """Verify feed_ramp() maintains C2 smoothness, respects best_cap accel bound (314160ULL), and finishes PAUSE->RESUME->150%->10%->100% with 0 drift."""
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        lib = _compile_m13_runtime_dll(td)
        try:
            segs = [(4000, (4, -2, 0, 0, 0, 0), (64, -32, 0, 0, 0, 0), (64, -32, 0, 0, 0, 0))] * 8
            raw_b, _ = protocol.pack_pvt_q46_frames(trajectory.precompute_q46_segments(segs, as_arrays=True), as_bytes=True, return_spans=True)
            lib.rt_reset_state()
            tx_arr = (ctypes.c_uint8 * 2048)()
            tx_n = lib.rt_feed_wire((ctypes.c_uint8 * len(raw_b)).from_buffer_copy(raw_b), len(raw_b), tx_arr, 2048)
            dec = protocol.Decoder()
            acks = dec.feed(bytes(tx_arr[:tx_n]))
            assert dec.crc_errors == 0 and len(acks) == len(segs) and all(f[0] == protocol.ACK for f in acks)

            init_w = (ctypes.c_uint32 * (5 * 256))()
            lib.rt_start_pvt(init_w)
            half_w = (ctypes.c_uint32 * (5 * 128))()
            cmd6 = (ctypes.c_int32 * 6)()

            # Trigger PAUSE, then inspect step-by-step C2 ramp deceleration (400 Hz -> 0 at 20 kHz/s^2 takes ~98 x 32-tick steps)
            lib.rt_set_pause_req(1)
            f_out, u_out = ctypes.c_uint32(), ctypes.c_uint32()
            feeds_pause = []
            for _ in range(150):
                lib.rt_step_feed_ramp(32, ctypes.byref(f_out), ctypes.byref(u_out))
                feeds_pause.append(int(f_out.value))
                if int(u_out.value) == (1 << 24):
                    break
            assert feeds_pause[-1] == 0 and len(feeds_pause) >= 10
            assert all(feeds_pause[i] >= feeds_pause[i + 1] for i in range(len(feeds_pause) - 1))

            # Peak deceleration in ticks must obey pause_accel_limit[0] = 20000 step/s^2
            diffs = [abs(feeds_pause[i] - feeds_pause[i + 1]) / float(1 << 24) for i in range(len(feeds_pause) - 1)]
            max_df = max(diffs)
            assert (max_df * 400.0) / 0.00032 <= 20500.0

            # Resume -> 150% -> 10% -> 100% until completion with 0 pulse drift
            lib.rt_set_pause_req(0)
            step_idx = 0
            for pct, n_halves in ((1000, 15), (1500, 15), (100, 10), (1000, 2000)):
                ovr_f = protocol.frame(protocol.FEED_OVERRIDE, (pct & 0xFF), pct.to_bytes(2, "little"))
                lib.rt_feed_wire((ctypes.c_uint8 * len(ovr_f)).from_buffer_copy(ovr_f), len(ovr_f), tx_arr, 2048)
                for _ in range(n_halves):
                    more = lib.rt_step_half(step_idx & 1, half_w, cmd6)
                    step_idx += 1
                    if not more:
                        break
                if not more:
                    break
            assert not more
            expected_dp = (4 * 8, -2 * 8, 0, 0, 0, 0)
            assert tuple(int(cmd6[k]) for k in range(6)) == expected_dp
        finally:
            _free_dll(lib)
            del lib


def test_section13_arm_gcc_warnings_free_elf_cordic_and_zero_veneers_itcm():
    """Verify arm-none-eabi-gcc -O2 -Wall -Wextra builds 0 warnings, ENCODER.elf is fresh, uses rbit/clz + CORDIC, 0 veneers, 0 __aeabi_ in .itcm_text."""
    bat_text = (_ENCODER_DIR / "build_stm32.bat").read_text(encoding="utf-8", errors="ignore")
    m_gcc = re.search(r'set\s+"GCC_DIR=([^"]+)"', bat_text)

    def _tool(exe: str) -> Path:
        if m_gcc and (Path(m_gcc.group(1)) / exe).is_file():
            return Path(m_gcc.group(1)) / exe
        found = shutil.which(exe) or shutil.which(exe.replace(".exe", ""))
        assert found, f"{exe} missing"
        return Path(found)

    gcc_exe, nm_exe, objdump_exe = _tool("arm-none-eabi-gcc.exe"), _tool("arm-none-eabi-nm.exe"), _tool("arm-none-eabi-objdump.exe")
    with tempfile.TemporaryDirectory() as td:
        obj = Path(td) / "main.o"
        res = subprocess.run([
            str(gcc_exe), str(_MAIN_C_PATH), "-mcpu=cortex-m7", "-std=gnu11", "-g3", "-DDEBUG",
            "-DUSE_PWR_LDO_SUPPLY", "-DUSE_HAL_DRIVER", "-DSTM32H723xx", "-c",
            f"-I{_ENCODER_DIR / 'Core' / 'Inc'}", f"-I{_ENCODER_DIR / 'Drivers' / 'STM32H7xx_HAL_Driver' / 'Inc'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'STM32H7xx_HAL_Driver' / 'Inc' / 'Legacy'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'CMSIS' / 'Device' / 'ST' / 'STM32H7xx' / 'Include'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'CMSIS' / 'Include'}",
            "-O2", "-Wall", "-Wextra", "-ffunction-sections", "-fdata-sections",
            "--specs=nano.specs", "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-mthumb", "-o", str(obj),
        ], capture_output=True, text=True, timeout=60)
        assert res.returncode == 0 and res.stderr.strip() == "", f"GCC compile warnings/errors:\n{res.stderr}"

    assert _ELF_PATH.is_file() and _ELF_PATH.stat().st_mtime >= _MAIN_C_PATH.stat().st_mtime - 2.0
    nm_out = subprocess.run([str(nm_exe), "-S", "-n", str(_ELF_PATH)], capture_output=True, text=True, timeout=30, check=True).stdout
    syms = {}
    for ln in nm_out.splitlines():
        parts = ln.split()
        if len(parts) >= 3:
            try:
                syms[parts[-1]] = int(parts[0], 16)
            except ValueError:
                pass
    assert 0 < (syms["_eitcm"] - syms["_sitcm"]) < 63 * 1024
    assert syms["dtcm_vector_table"] == 0x20000000
    assert "dma_slot_delta_packed" in syms and 0x20000000 <= syms["dma_slot_delta_packed"] < 0x20020000

    itcm_dis = subprocess.run([str(objdump_exe), "-d", "-j", ".itcm_text", str(_ELF_PATH)], capture_output=True, text=True, timeout=20, check=True).stdout
    assert "_veneer>" not in itcm_dis, "Unexpected Flash veneer in .itcm_text"
    assert "__aeabi_" not in itcm_dis, "Unexpected __aeabi_ helper call in .itcm_text"
    assert re.search(r"\brbit\b", itcm_dis) and re.search(r"\bclz\b", itcm_dis), "Expected hardware rbit+clz from __builtin_ctz in .itcm_text"
    assert "48024400" in itcm_dis, "Expected CORDIC MMIO base (0x48024400) inside .itcm_text feed_ramp"


def test_section13_protocol_mixed_fit_and_pack_pvt_q46_vectorized_crc_exact():
    """Verify vectorized CRC16 LUT in pack_pvt_q46_frames handles mixed 0x2A + 0x26 overflow slabs with 0 CRC mismatch vs crc16()."""
    segs = [
        (1600, (50, -40, 30, -20, 10, -5), (1000, -800, 600, -400, 200, -100), (1000, -800, 600, -400, 200, -100)),
        (16000, (40000, -40000, 0, 0, 0, 0), (0,) * 6, (0,) * 6),
        (2400, (-60, 50, -40, 30, -20, 10), (-1200, 1000, -800, 600, -400, 200), (-1200, 1000, -800, 600, -400, 200)),
    ]
    q_arr = trajectory.precompute_q46_segments(segs, as_arrays=True)
    raw_b, counts, spans = protocol.pack_pvt_q46_frames(q_arr, start_seq=9, as_bytes=True, return_counts=True, return_spans=True)
    assert counts == [1, 1, 1] and len(spans) == 3

    dec = protocol.Decoder()
    frames = dec.feed(raw_b)
    assert dec.crc_errors == 0 and len(frames) == 3
    assert [f[0] for f in frames] == [protocol.PVT_Q46, protocol.PVT, protocol.PVT_Q46]
    assert [f[1] for f in frames] == [9, 10, 11]

    for off, fl, _, _ in spans:
        blk = raw_b[off : off + fl]
        calc_crc = protocol.crc16(blk[2:-2])
        wire_crc = int.from_bytes(blk[-2:], "little")
        assert calc_crc == wire_crc


def test_section13_realtime_uses_vectorized_q46_as_arrays_pipeline():
    """Verify realtime.Link._pack_pvt_q46_slab passes as_arrays=True + uses _Q46SegmentsView cleanly with 0 dropped pulses."""
    import queue
    import realtime

    spd = np.asarray(thong_so_robot.steps_per_degree_for_ppr(400.0), dtype=np.float64)
    q0 = np.asarray(thong_so_robot.Q_HOME_DO, dtype=np.float64)
    pts = [tuple([i * 0.01, *(q0 + i * np.array([0.2, -0.15, 0.1, 0.08, -0.05, 0.12]))]) for i in range(11)]
    segs = trajectory.to_pvt_segments(pts, spd, dt_s=0.01, max_rate=(200000.0, 200000.0, 200000.0, 50000.0, 50000.0, 50000.0))

    slab_buf, mv, spans, seg_to_span, q46_src = realtime.Link._pack_pvt_q46_slab(segs, start_seq=2)
    assert isinstance(mv, memoryview) and q46_src is not None
    assert q46_src["dt_slots"].dtype == np.uint16
    assert q46_src["jrk_q46"].dtype == np.int32
    assert len(spans) == len(segs)

    view = realtime._Q46SegmentsView(q46_src)
    assert len(view) == len(segs) and view.as_q46_dict() is q46_src
    assert np.asarray(view).shape == (len(segs), 19)

    dec = protocol.Decoder()
    decoded = dec.feed(bytes(mv))
    assert dec.crc_errors == 0 and len(decoded) == len(segs)
    sum_dp = tuple(int(sum(protocol.unpack_pvt_q46_payload(pl)["dp"][ax] for _, _, pl in decoded)) for ax in range(6))
    expected_dp = tuple(int(sum(s[1][ax] for s in segs)) for ax in range(6))
    assert sum_dp == expected_dp


def test_section13_realtime_displays_cache_ik_status_and_importtime():
    """Verify realtime.py surfaces '(Cache IK)' status marker and all Mục 13 Python modules keep cold importtime within strict ceilings."""
    import ast

    rt_text = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8", errors="ignore")
    ast.parse(rt_text)
    assert 'info.get("ik_cache_hit")' in rt_text and "(Cache IK)" in rt_text
    assert '"as_arrays": True' in rt_text

    for mod, limit_ms in (
        ("modules.protocol", 5.0),
        ("modules.dh_thuan", 50.0),
        ("modules.trajectory", 150.0),
        ("modules.views", 120.0),
        ("realtime", 650.0),
    ):
        vals = []
        for _ in range(3):
            p = subprocess.run(
                [sys.executable, "-B", "-X", "importtime", "-c", f"import {mod}"],
                cwd=str(_PYTHON_DIR),
                capture_output=True,
                text=True,
                timeout=30,
                check=True,
            )
            lines = [ln for ln in p.stderr.splitlines() if ln.strip().endswith(mod)]
            assert lines
            vals.append(int(lines[-1].split("|")[1].strip()) / 1000.0)
        assert statistics.median(vals) < limit_ms, f"{mod} cold importtime {vals} >= {limit_ms}"

    assert not (_TESTS_DIR / "__pycache__").exists()

