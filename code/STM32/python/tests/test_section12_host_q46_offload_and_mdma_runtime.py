from __future__ import annotations

import ctypes
import math
import os
import queue
import random
import re
import shutil
import statistics
import struct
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


def _compile_q46_diff_dll(td: str) -> tuple[Path, ctypes.CDLL]:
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
    int64_t *vel_out, int64_t *acc_out, int64_t *jrk_out, double *peak_out
) {{
    pvt_compute_cubic_q46(dp, v0_q, v1_q, dt_slots, vel_out, acc_out, jrk_out);
    *peak_out = pvt_hermite_peak_hz(dp, v0_q, v1_q, dt_slots);
}}
"""
    c_path = Path(td) / "q46_diff.c"
    dll_path = Path(td) / "q46_diff.dll"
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
        ctypes.POINTER(ctypes.c_int64), ctypes.POINTER(ctypes.c_int64),
        ctypes.POINTER(ctypes.c_int64), ctypes.POINTER(ctypes.c_double),
    ]
    lib.host_q46_eval.restype = None
    return dll_path, lib


def _free_dll(lib) -> None:
    try:
        ctypes.windll.kernel32.FreeLibrary(ctypes.c_void_p(lib._handle))
    except Exception:
        pass


def test_section12_precompute_q46_bit_exact_vs_c_and_speed_budget():
    """Verify trajectory.precompute_q46_segments matches C pvt_compute_cubic_q46 0-LSB across 550+ cases in < 3 ms / 1000 segs."""
    rng = random.Random(20261206)
    segs = [
        # Dwell & boundary dt_slots + full int16 dp + tie-break candidates
        (800, (0, 0, 0, 0, 0, 0), (0,) * 6, (0,) * 6),
        (800, (400, -400, 200, -100, 99, -99), (32000, -32000, 32000, -8000, 8000, -7999), (32000, -32000, -32000, 8000, -8000, 7999)),
        (801, (101, -101, 55, -55, 13, -13), (20000, -20000, 8000, -4000, 1200, -1200), (19999, -19999, 8001, -3999, 1201, -1199)),
        (23999, (32767, -32768, 12000, -3000, 2999, -1), (2000, -2000, 800, -400, 200, 0), (2100, -1900, 850, -390, 210, -10)),
        (24000, (32767, -32768, 1, -1, 0, 0), (40, -40, 80, -80, 0, 0), (-40, 40, -80, 80, 0, 0)),
    ]
    for _ in range(550):
        dt = rng.choice([800, 801, 1000, 1600, 2400, 4000, 8000, 15999, 16000, 23999, 24000])
        dps, v0s, v1s = [], [], []
        for ax in range(6):
            cap = 200000.0 if ax < 3 else 50000.0
            max_dp = min(32767, int(cap * dt * 2.5e-6))
            dps.append(rng.randint(-max_dp, max_dp))
            v_lim = min(32000, int(cap * 0.16))
            v0s.append(rng.randint(-v_lim, v_lim))
            v1s.append(rng.randint(-v_lim, v_lim))
        segs.append((dt, tuple(dps), tuple(v0s), tuple(v1s)))

    res = trajectory.precompute_q46_segments(segs)
    assert res["count"] == len(segs)
    assert res["fits_q46_wire"].all()

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        _, lib = _compile_q46_diff_dll(td)
        try:
            vq, aq, jq = ctypes.c_int64(), ctypes.c_int64(), ctypes.c_int64()
            pk = ctypes.c_double()
            caps = (200000.0, 200000.0, 200000.0, 50000.0, 50000.0, 50000.0)
            for idx, (dt, dp_t, v0_t, v1_t) in enumerate(segs):
                sf = int(res["safe_feed_permille"][idx])
                assert 50 <= sf <= 1500
                for ax in range(6):
                    lib.host_q46_eval(dp_t[ax], v0_t[ax], v1_t[ax], dt, ctypes.byref(vq), ctypes.byref(aq), ctypes.byref(jq), ctypes.byref(pk))
                    assert int(res["vel_q46"][idx, ax]) == vq.value, f"vel_q46 LSB mismatch idx={idx} ax={ax}"
                    assert int(res["acc_q46"][idx, ax]) == aq.value, f"acc_q46 LSB mismatch idx={idx} ax={ax}"
                    assert int(res["jrk_q46"][idx, ax]) == jq.value, f"jrk_q46 LSB mismatch idx={idx} ax={ax}"
                    # Check lossless 48-bit (lo32, hi16) reconstruction
                    re_v = (int(res["vel_hi"][idx, ax]) << 32) | int(res["vel_lo"][idx, ax])
                    re_a = (int(res["acc_hi"][idx, ax]) << 32) | int(res["acc_lo"][idx, ax])
                    assert re_v == vq.value and re_a == aq.value
                    # Check exact 128-bit discrete sum == dp << 46
                    c1 = dt
                    c2 = (dt * (dt - 1)) // 2
                    c3 = (dt * (dt - 1) * (dt - 2)) // 6
                    sigma = c1 * vq.value + c2 * aq.value + c3 * jq.value
                    assert abs(sigma - (dp_t[ax] << 46)) <= (dt // 2)
                    # Check safe_feed_permille clamps peak safely inside per-axis ceiling
                    if pk.value > 1.0 and int(res["safe_feed_permille"][idx]) > 50:
                        assert (pk.value * sf / 1000.0) <= caps[ax] + 1e-6
        finally:
            _free_dll(lib)
            del lib

    # Warm throughput benchmark: 1,000 segments < 3.0 ms (gc paused to avoid GC jitter inside full-suite CPU load)
    import gc as _gc

    segs_1k = (segs * 2)[:1000]
    _ = trajectory.precompute_q46_segments(segs_1k)
    times_ms = []
    was_gc = _gc.isenabled()
    _gc.disable()
    try:
        for _ in range(7):
            t0 = time.perf_counter()
            out_1k = trajectory.precompute_q46_segments(segs_1k)
            times_ms.append((time.perf_counter() - t0) * 1000.0)
            assert out_1k["count"] == 1000
    finally:
        if was_gc:
            _gc.enable()
    assert min(times_ms) < 3.0 and statistics.median(times_ms) < 5.0, (
        f"precompute_q46_segments 1k segs too slow: min={min(times_ms):.2f}ms med={statistics.median(times_ms):.2f}ms ({times_ms})"
    )


def test_section12_precompute_q46_edge_cases_and_overflow_detection():
    """Verify precompute_q46_segments handles empty, out-of-range dt, |dp|>32767 flag, 50kHz wrist cap, and dict/ndarray/vel_scale=1 inputs."""
    emp = trajectory.precompute_q46_segments([])
    assert emp["count"] == 0 and len(emp["dt_slots"]) == 0 and len(emp["fits_q46_wire"]) == 0

    with pytest.raises(ValueError):
        trajectory.precompute_q46_segments([(799, (0,) * 6, (0,) * 6, (0,) * 6)])
    with pytest.raises(ValueError):
        trajectory.precompute_q46_segments([(24001, (0,) * 6, (0,) * 6, (0,) * 6)])

    # |dp| > 32767 OR impossible jerk overflow (32767 steps in 2 ms) must flag fits_q46_wire=False for clean 0x26 split
    ovf_segs = [
        (1600, (100, 0, 0, 0, 0, 0), (160, 0, 0, 0, 0, 0), (160, 0, 0, 0, 0, 0)),
        (16000, (40000, 0, 0, 0, 0, 0), (0,) * 6, (0,) * 6),
        (800, (32767, 0, 0, 0, 0, 0), (0,) * 6, (0,) * 6),
    ]
    res_ovf = trajectory.precompute_q46_segments(ovf_segs)
    assert list(res_ovf["fits_q46_wire"]) == [True, False, False]

    # Wrist J4 @ 100 kHz -> safe_feed_permille must scale down to <= 500 (50%)
    wrist_segs = [(1600, (0, 0, 0, 400, 0, 0), (0, 0, 0, 16000, 0, 0), (0, 0, 0, 16000, 0, 0))]
    res_wr = trajectory.precompute_q46_segments(wrist_segs)
    assert int(res_wr["safe_feed_permille"][0]) == 500

    # Format equivalence: tuple vs dict (physical step/s) vs ndarray (N, 19)
    inv_vs = 1.0 / float(thong_so_robot.PVT_VEL_SCALE)
    s_t = (1600, (120, -80, 40, -20, 10, -5), (4800, -3200, 1600, -800, 400, -200), (4800, -3200, 1600, -800, 400, -200))
    res_t = trajectory.precompute_q46_segments([s_t])
    s_d = {
        "dt_slots": s_t[0],
        "dp": s_t[1],
        "v0": tuple(x * inv_vs for x in s_t[2]),
        "v1": tuple(x * inv_vs for x in s_t[3]),
    }
    res_d = trajectory.precompute_q46_segments([s_d])
    s_nd = np.asarray([[float(s_t[0]), *s_t[1], *(x * inv_vs for x in s_t[2]), *(x * inv_vs for x in s_t[3])]], dtype=np.float64)
    res_nd = trajectory.precompute_q46_segments(s_nd)
    for k in ("dt_slots", "safe_feed_permille", "dp", "vel_q46", "acc_q46", "jrk_q46"):
        assert np.array_equal(res_t[k], res_d[k])
        assert np.array_equal(res_t[k], res_nd[k])


def _compile_runtime_dll(td: str) -> ctypes.CDLL:
    """Compile real STM32 main.c under -DROBOT_RUNTIME_TEST to execute real command/PVT/DMA step generation natively."""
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

__declspec(dllexport) void rt_reset_state(void) {{
    stop_now();
    memset(step_wave, 0, sizeof(step_wave));
    memset(&decoder, 0, sizeof(decoder));
    rt_tx_len = 0u;
    uwTick = 1000u;
    GPIOC->IDR = (1u << 0u);  /* E-STOP HIGH */
    GPIOF->IDR = 0xFFFFu;     /* ALM PF2..PF5 normal */
    GPIOE->IDR = 0xFFFFu;     /* ALM PE13..PE14 normal */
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
    for (unsigned i = 0u; i < AXES; i++) cmd_out[i] = commanded[i];
    int active_more = (dma_generating || count > 0u || dma_half_busy[0] || dma_half_busy[1]) ? 1 : 0;
    if (!active_more) {{ moving = 0u; dma_running = 0u; }}
    return active_more;
}}

__declspec(dllexport) uint32_t rt_last_queued_safe_feed(void) {{
    uint8_t idx = (uint8_t)((head + QUEUE_CAP - 1u) & (QUEUE_CAP - 1u));
    return count ? q[idx].max_safe_feed_q24 : active.max_safe_feed_q24;
}}
"""
    (Path(td) / "firmware_test_hal.h").write_text(hal_h, encoding="utf-8")
    c_path = Path(td) / "harness.c"
    dll_path = Path(td) / "rt_q46.dll"
    c_path.write_text(harness_c, encoding="utf-8")
    comp = subprocess.run(
        [
            sys.executable, "-B", "-m", "ziglang", "cc",
            "-DROBOT_RUNTIME_TEST", "-O2", "-Wno-unknown-attributes",
            "-shared", str(c_path), "-I", td, "-o", str(dll_path),
        ],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert comp.returncode == 0, f"ziglang runtime compile failed:\n{comp.stderr}"
    lib = ctypes.CDLL(str(dll_path))
    lib.rt_feed_wire.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t, ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t]
    lib.rt_feed_wire.restype = ctypes.c_size_t
    lib.rt_start_pvt.argtypes = [ctypes.POINTER(ctypes.c_uint32)]
    lib.rt_step_half.argtypes = [ctypes.c_uint, ctypes.POINTER(ctypes.c_uint32), ctypes.POINTER(ctypes.c_int32)]
    lib.rt_step_half.restype = ctypes.c_int
    lib.rt_last_queued_safe_feed.restype = ctypes.c_uint32
    return lib


def test_section12_protocol_pvt_q46_wire_format_48bit_and_decoder():
    """Verify PVT_Q46 (0x2A, 124B = %4==0) 48-bit (lo32, hi16) roundtrip, argument forms & Decoder streaming."""
    assert protocol.PVT_Q46 == protocol.CMD_PVT_Q46 == protocol.ROBOT_PVT_Q46 == 0x2A
    assert protocol.PVT_Q46_PAYLOAD_SIZE == 124 and (124 % 4) == 0

    i48_min = -(1 << 47)
    i48_max = (1 << 47) - 1
    vq = (i48_min, i48_max, -12345678901234, 12345678901234, -1, 0)
    aq = (-9876543210987, 9876543210987, i48_min, i48_max, 0, 1)
    jq = (-2000000000, 2000000000, -1, 1, 0, 54321)
    dp = (-32768, 32767, -100, 100, 1, 0)
    v1_raw = (-32000, 32000, -500, 500, 10, 0)

    pl_7 = protocol.pvt_q46_payload(1600, 850, dp, v1_raw, vq, aq, jq)
    assert len(pl_7) == 124
    pl_kw = protocol.pvt_q46_payload(dt_slots=1600, safe_feed_permille=850, dp=dp, v1_raw=v1_raw, vel_q46=vq, acc_q46=aq, jrk_q46=jq)
    assert pl_kw == pl_7

    out_ba = bytearray(124)
    ret_ba = protocol.pvt_q46_payload(1600, 850, dp, v1_raw, vq, aq, jq, out=out_ba)
    assert ret_ba is out_ba and bytes(out_ba) == pl_7

    unp = protocol.unpack_pvt_q46_payload(pl_7)
    assert unp["dt_slots"] == 1600 and unp["safe_feed_permille"] == 850
    assert unp["dp"] == dp and unp["v1_raw"] == v1_raw
    assert unp["vel_q46"] == vq and unp["acc_q46"] == aq and unp["jrk_q46"] == jq
    for ax in range(6):
        assert ((int(unp["vel_hi"][ax]) << 32) | int(unp["vel_lo"][ax])) == vq[ax]
        assert ((int(unp["acc_hi"][ax]) << 32) | int(unp["acc_lo"][ax])) == aq[ax]

    # Overflow checks & invalid decode lengths
    with pytest.raises(ValueError):
        protocol.pvt_q46_payload(799, 1000, dp, v1_raw, vq, aq, jq)
    with pytest.raises(ValueError):
        protocol.pvt_q46_payload(1600, 1000, dp, v1_raw, (i48_max + 1, 0, 0, 0, 0, 0), aq, jq)
    with pytest.raises(ValueError):
        protocol.unpack_pvt_q46_payload(b"\x00" * 123)

    # Stream 50 frames through protocol.Decoder
    fr_bytes = b"".join(protocol.frame(protocol.PVT_Q46, seq=(240 + i) & 0xFF, payload=pl_7) for i in range(50))
    dec = protocol.Decoder()
    got = dec.feed(fr_bytes)
    assert len(got) == 50 and dec.crc_errors == 0
    assert all(ft == protocol.PVT_Q46 and len(pl) == 124 for ft, _, pl in got)


def test_section12_protocol_pack_pvt_q46_frames_mixed_overflow_and_spans():
    """Verify pack_pvt_q46_frames builds exact 132B frames & spans, wraps seq, and splits |dp|>32767 cleanly to 0x26."""
    assert protocol.pack_pvt_q46_frames([], return_spans=True) == (b"", [])
    assert protocol.pack_pvt_q46_frames(None, as_bytes=True) == b""

    # Pure valid Q46 frames from trajectory.precompute_q46_segments
    segs = [(1600, (40 + i, -40 - i, 12, -12, 6, -6), (80, -80, 20, -20, 10, -10), (80, -80, 20, -20, 10, -10)) for i in range(6)]
    q46_pre = trajectory.precompute_q46_segments(segs)
    raw_slab, counts, spans = protocol.pack_pvt_q46_frames(q46_pre, start_seq=254, return_counts=True, return_spans=True)
    assert counts == [1] * 6 and len(raw_slab) == 6 * 132
    mv = memoryview(raw_slab)
    dec = protocol.Decoder()
    off_cur = 0
    for idx, (off, fl, k_cnt, dt_sum) in enumerate(spans):
        assert off == off_cur and fl == 132 and k_cnt == 1 and dt_sum == 1600
        out = dec.feed(mv[off : off + fl])
        assert len(out) == 1 and out[0][0] == protocol.PVT_Q46 and out[0][1] == ((254 + idx) & 0xFF)
        rec = protocol.unpack_pvt_q46_payload(out[0][2])
        assert rec["dp"] == segs[idx][1]
        assert rec["vel_q46"] == tuple(int(x) for x in q46_pre["vel_q46"][idx])
        off_cur += fl
    assert off_cur == len(raw_slab) and dec.crc_errors == 0

    # Mixed path with |dp| > 32767 -> splits overflowing segment to 0x26 while keeping 0x2A for valid ones
    mix_segs = [segs[0], (16000, (40000, -40000, 0, 0, 0, 0), (0,) * 6, (0,) * 6), segs[1]]
    raw_mix, spans_mix = protocol.pack_pvt_q46_frames(mix_segs, start_seq=10, return_spans=True)
    out_mix = dec.feed(raw_mix)
    assert dec.crc_errors == 0 and [f[0] for f in out_mix] == [protocol.PVT_Q46, protocol.PVT, protocol.PVT_Q46]
    assert sum(sp[3] for sp in spans_mix) == 1600 + 16000 + 1600
    assert protocol.unpack_pvt_payload(out_mix[1][2])["dp"][:2] == (40000, -40000)


def test_section12_c_runtime_0x2a_vs_0x29_vs_0x26_bit_exact_bsrr_and_feed_override():
    """Compile real C runtime (-DROBOT_RUNTIME_TEST) and assert 0x2A BSRR waves & commanded[0..5] match 0x26 & 0x29 diff==0."""
    spd = np.asarray(thong_so_robot.steps_per_degree_for_ppr(4000.0), dtype=np.float64)
    q0 = np.asarray(thong_so_robot.Q_HOME_DO, dtype=np.float64)
    pts = np.vstack([
        q0,
        q0 + np.array([1.2, -0.8, 0.5, 0.6, -0.4, 1.0]),
        q0 + np.array([2.2, -0.3, -0.2, 0.9, -0.2, 0.4]),
        q0 + np.array([0.8, 0.3, 0.1, 0.2, 0.1, -0.3]),
        q0 + np.array([0.8, 0.3, 0.1, 0.2, 0.1, -0.3]),  # zero dwell
    ])
    pvt_segs = trajectory.to_pvt_segments(pts, spd, dt_s=0.020, max_rate=(200000.0, 200000.0, 200000.0, 50000.0, 50000.0, 50000.0))
    assert len(pvt_segs) == 4

    wire_0x2a = protocol.pack_pvt_q46_frames(pvt_segs, start_seq=1, as_bytes=True)
    wire_0x29 = protocol.pack_pvt_batch_frames(pvt_segs, start_seq=1, as_bytes=True)
    wire_0x26 = b"".join(protocol.pack_pvt_frames_batch(pvt_segs, start_seq=1))

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        lib = _compile_runtime_dll(td)
        try:
            def _run_wire(wire_bytes: bytes):
                lib.rt_reset_state()
                w_arr = (ctypes.c_uint8 * len(wire_bytes)).from_buffer_copy(wire_bytes)
                tx_arr = (ctypes.c_uint8 * 2048)()
                tx_n = lib.rt_feed_wire(w_arr, len(wire_bytes), tx_arr, 2048)
                dec = protocol.Decoder()
                acks = dec.feed(bytes(tx_arr[:tx_n]))
                assert dec.crc_errors == 0 and all(f[0] == protocol.ACK for f in acks), f"Non-ACK reply: {acks}"

                init_w = (ctypes.c_uint32 * (5 * 256))()
                lib.rt_start_pvt(init_w)
                trace = [bytes(init_w)]
                cmd_trace = []
                half_w = (ctypes.c_uint32 * (5 * 128))()
                cmd6 = (ctypes.c_int32 * 6)()
                overrides = {
                    1: protocol.frame(protocol.FEED_OVERRIDE, 90, struct.pack("<H", 500)),   # 50%
                    3: protocol.frame(protocol.FEED_OVERRIDE, 91, struct.pack("<H", 50)),    # 5% min
                    5: protocol.frame(protocol.FEED_OVERRIDE, 92, struct.pack("<H", 1500)),  # 150% max
                    8: protocol.frame(protocol.FEED_OVERRIDE, 93, struct.pack("<H", 1000)),  # 100%
                }
                for step_i in range(2500):
                    if step_i in overrides:
                        ov_b = overrides[step_i]
                        ov_a = (ctypes.c_uint8 * len(ov_b)).from_buffer_copy(ov_b)
                        lib.rt_feed_wire(ov_a, len(ov_b), tx_arr, 2048)
                    more = lib.rt_step_half(step_i & 1, half_w, cmd6)
                    trace.append(bytes(half_w))
                    cmd_trace.append(tuple(int(cmd6[k]) for k in range(6)))
                    if not more:
                        break
                assert not more, "Stream did not finish cleanly within 2500 DMA halves"
                return trace, cmd_trace

            tr_2a, cmd_2a = _run_wire(wire_0x2a)
            tr_29, cmd_29 = _run_wire(wire_0x29)
            tr_26, cmd_26 = _run_wire(wire_0x26)

            assert cmd_2a[-1] == tuple(int(x) for x in np.sum([s[1] for s in pvt_segs], axis=0))
            assert tr_2a == tr_26 and cmd_2a == cmd_26, "BSRR / commanded mismatch between 0x2A and 0x26!"
            assert tr_2a == tr_29 and cmd_2a == cmd_29, "BSRR / commanded mismatch between 0x2A and 0x29!"
        finally:
            _free_dll(lib)
            del lib


def test_section12_c_runtime_0x2a_safety_nack_validation_and_interior_spoof():
    """Verify real C on_frame rejects invalid length (NACK 1), bad dt (NACK 3), endpoint/interior speed spoofs (NACK 5), and clamps safe_feed."""
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        lib = _compile_runtime_dll(td)
        try:
            def _send_and_reply(wire: bytes):
                lib.rt_reset_state()
                w = (ctypes.c_uint8 * len(wire)).from_buffer_copy(wire)
                tx = (ctypes.c_uint8 * 512)()
                tn = lib.rt_feed_wire(w, len(wire), tx, 512)
                dec = protocol.Decoder()
                fs = dec.feed(bytes(tx[:tn]))
                assert dec.crc_errors == 0 and len(fs) == 1
                return fs[0][0], fs[0][2]

            # 1. Wrong payload length -> NACK 1
            ft, pl = _send_and_reply(protocol.frame(protocol.PVT_Q46, 1, b"\x00" * 120))
            assert ft == protocol.NACK and pl[0] == 1

            # 2. Out-of-bounds dt_slots (799 & 24001) -> NACK 3
            pl_valid = bytearray(protocol.pvt_q46_payload((1600, (10, 0, 0, 0, 0, 0), (40, 0, 0, 0, 0, 0), (40, 0, 0, 0, 0, 0))))
            pl_bad_dt = bytearray(pl_valid)
            struct.pack_into("<H", pl_bad_dt, 0, 799)
            ft, pl = _send_and_reply(protocol.frame(protocol.PVT_Q46, 2, bytes(pl_bad_dt)))
            assert ft == protocol.NACK and pl[0] == 3

            # 3. J4 wrist > 50 kHz endpoint spoof -> NACK 5
            pl_wr_over = struct.pack(
                "<HH6h6h6I6h6I6h6i",
                1600, 1000,
                0, 0, 0, 250, 0, 0,         # 250/0.004 = 62.5 kHz > 50 kHz wrist limit!
                0, 0, 0, 10000, 0, 0,
                *([0] * 6), *([0] * 6), *([0] * 6), *([0] * 6), *([0] * 6),
            )
            ft, pl = _send_and_reply(protocol.frame(protocol.PVT_Q46, 3, pl_wr_over))
            assert ft == protocol.NACK and pl[0] == 5

            # 4. Zero dp / zero v1 interior quadratic spoof (acc_q46 large) -> NACK 5!
            acc_spoof = 1 << 40  # large acceleration while dp=0, v1=0 -> breaks rev_tol & octile velocity!
            alo = [acc_spoof & 0xFFFFFFFF, 0, 0, 0, 0, 0]
            ahi = [(acc_spoof >> 32) & 0xFFFF, 0, 0, 0, 0, 0]
            pl_int_spoof = protocol.pvt_q46_payload(
                1600, 1000, (0,) * 6, (0,) * 6,
                (0,) * 6, (0,) * 6, alo, ahi, (0,) * 6,
            )
            ft, pl = _send_and_reply(protocol.frame(protocol.PVT_Q46, 4, pl_int_spoof))
            assert ft == protocol.NACK and pl[0] == 5

            # 5. Spoofed sigma mismatch -> NACK 5
            base_pre = trajectory.precompute_q46_segments([(1600, (100, 0, 0, 0, 0, 0), (400, 0, 0, 0, 0, 0), (400, 0, 0, 0, 0, 0))])
            pl_sig_bad = protocol.pvt_q46_payload(
                1600, 1000, (100, 0, 0, 0, 0, 0), (400, 0, 0, 0, 0, 0),
                (int(base_pre["vel_q46"][0, 0]) + 5000, 0, 0, 0, 0, 0),
                tuple(int(x) for x in base_pre["acc_q46"][0]),
                tuple(int(x) for x in base_pre["jrk_q46"][0]),
            )
            ft, pl = _send_and_reply(protocol.frame(protocol.PVT_Q46, 5, pl_sig_bad))
            assert ft == protocol.NACK and pl[0] == 5

            # 6. Spoofed safe_feed_permille=1500 on 50 kHz wrist J4 segment -> firmware clamps max_safe_feed_q24 <= 1.0x!
            wr50 = trajectory.precompute_q46_segments([(1600, (0, 0, 0, 200, 0, 0), (0, 0, 0, 8000, 0, 0), (0, 0, 0, 8000, 0, 0))])
            pl_clamp = protocol.pvt_q46_payload(
                1600, 1500, (0, 0, 0, 200, 0, 0), (0, 0, 0, 8000, 0, 0),
                tuple(int(x) for x in wr50["vel_q46"][0]),
                tuple(int(x) for x in wr50["acc_q46"][0]),
                tuple(int(x) for x in wr50["jrk_q46"][0]),
            )
            ft, _ = _send_and_reply(protocol.frame(protocol.PVT_Q46, 6, pl_clamp))
            assert ft == protocol.ACK and lib.rt_last_queued_safe_feed() <= (1 << 24) + 2000
        finally:
            _free_dll(lib)
            del lib


def test_section12_main_c_zero_float_zero_div_and_feed_ramp_no_udiv_loop():
    """Verify pvt_prepare_q46_segment uses 0 float/double/div and feed_ramp reads segment.axis_avg_hz without per-axis udiv."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")
    m_q46 = re.search(r"ROBOT_ITCM_(?:FUNC|NOLOOP)\s+static\s+uint8_t\s+pvt_prepare_q46_segment\b.*?\n\}", src, flags=re.S)
    assert m_q46 is not None
    fn_q46 = m_q46.group(0)
    assert "double" not in fn_q46 and "float" not in fn_q46
    assert "itcm_udivmod64" not in fn_q46 and "pvt_compute_cubic_q46" not in fn_q46

    assert "uint32_t axis_avg_hz[AXES];" in src
    m_ramp = re.search(r"ROBOT_ITCM_FUNC\s+static\s+void\s+feed_ramp\s*\([^)]*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_ramp is not None
    fn_ramp = m_ramp.group(0)
    assert "active.axis_avg_hz[i]" in fn_ramp and "q[next_idx].axis_avg_hz[i]" in fn_ramp
    assert fn_ramp.count("itcm_udivmod64") == 1, f"Expected exactly 1 scalar udiv in feed_ramp, got:\n{fn_ramp}"


def test_section12_main_c_mdma_2d_block_repeat_and_fmac_runtime_checks():
    """Verify Zero Pinout Change, MDMA_Channel0 2D Block-Repeat (BRC=4, DUV=512, SBUS, PKE, TRGM), and separated FMAC channel history."""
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

    assert re.search(r"local_wave\[STEP_DMA_PORTS\]\[PVT_DMA_HALF\]\s+ROBOT_SEC_DTCM\s+__attribute__\(\(aligned\(32\)", src)
    assert "idle_reset_wave[p][k] = rst" in src

    m_2d = re.search(r"mdma_copy_wave_2d_to_sram1\b.*?\n\}", src, flags=re.S)
    assert m_2d is not None
    fn_2d = m_2d.group(0)
    for tok in ("MDMA_CTCR_TRGM", "MDMA_CTCR_PKE", "MDMA_CTCR_DINC_1", "MDMA_CTCR_DINCOS",
                "MDMA_CBNDTR_BRC_Pos", "MDMA_CBRUR_DUV_Pos", "MDMA_CTBR_SBUS", "512UL", "4UL"):
        assert tok in fn_2d, f"Missing MDMA 2D register setup {tok!r}"

    # Verify FMAC runtime separates channel delay history [2][4] and stays < 0x8000 signed safe
    assert "adc3_fmac_hist[2][4]" in src
    assert "(raw12 & 0x0FFFu) << 3u" in src
    assert "FMAC->RDATA & 0x7FFFu" in src
    assert "adc3_fmac_filter_raw12(is_vsense, raw12)" in src


def test_section12_arm_gcc_build_elf_zero_veneers_zero_aeabi_itcm():
    """Verify arm-none-eabi-gcc -O2 -Wall -Wextra produces 0 errors/warnings and ENCODER.elf has 0 Flash veneers & 0 __aeabi_ in .itcm_text."""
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
        assert res.returncode == 0 and res.stderr.strip() == "", f"GCC compile error/warnings:\n{res.stderr}"

    assert _ELF_PATH.is_file() and _ELF_PATH.stat().st_mtime >= _MAIN_C_PATH.stat().st_mtime - 2.0, "ENCODER.elf stale relative to main.c"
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
    assert "local_wave" in syms and 0x20000000 <= syms["local_wave"] < 0x20020000
    assert "step_wave" in syms and 0x30000000 <= syms["step_wave"] < 0x30008000

    itcm_dis = subprocess.run([str(objdump_exe), "-d", "-j", ".itcm_text", str(_ELF_PATH)], capture_output=True, text=True, timeout=20, check=True).stdout
    assert "_veneer>" not in itcm_dis, "Unexpected Flash veneer in .itcm_text"
    assert "__aeabi_" not in itcm_dis, "Unexpected software float/div __aeabi_ call inside .itcm_text"


class _DummyPortQ46:
    def __init__(self):
        self.is_open = True
        self.writes = []

    def write(self, data):
        mv_flag = isinstance(data, memoryview)
        raw = bytes(data)
        self.writes.append((mv_flag, raw))
        return len(raw)


class _DummyVarQ46:
    def __init__(self, value=None):
        self._val = value

    def get(self):
        return self._val

    def set(self, value):
        self._val = value


def test_section12_realtime_link_q46_zero_copy_slab_streaming():
    """Verify realtime.Link streams 0x2A Q46 + mixed 0x26 overflow segments via memoryview slab with 0 dropped segments."""
    import realtime

    segs = [(1600, (40 + i, -40 - i, 12, -12, 6, -6), (80, -80, 20, -20, 10, -10), (80, -80, 20, -20, 10, -10)) for i in range(10)]
    segs[5] = (16000, (40000, -40000, 0, 0, 0, 0), (0,) * 6, (0,) * 6)  # forces clean 0x26 fallback frame inside slab

    port = _DummyPortQ46()
    link = realtime.Link(queue.Queue())
    link.port = port
    link.running = True
    link.queue_cap = 64
    link._supports_pvt_q46 = True
    link.supports_pvt_batch = True
    link.active_baud = 2000000

    now = time.monotonic()
    link.last_status_received = now
    link._start_stream_locked(segs, cmd_kind=realtime.PVT_Q46)
    link.stream_moving = True
    link.stream_last_status = now

    dec = protocol.Decoder()
    decoded_dp = []
    saw_0x2a = 0
    saw_0x26 = 0
    t_cur = now
    for _ in range(30):
        t_cur += 0.01
        link.last_status_received = t_cur
        link._service_stream(t_cur)
        while port.writes:
            is_mv, wire = port.writes.pop(0)
            assert is_mv, "Expected zero-copy memoryview slice sent to port.write()"
            frames = dec.feed(wire)
            assert dec.crc_errors == 0
            for ft, fq, pl in frames:
                if ft == realtime.PVT_Q46:
                    saw_0x2a += 1
                    decoded_dp.append(protocol.unpack_pvt_q46_payload(pl)["dp"])
                elif ft == realtime.PVT:
                    saw_0x26 += 1
                    decoded_dp.append(protocol.unpack_pvt_payload(pl)["dp"])
                link.observe_packet(realtime.ACK, fq, b"", t_cur + 0.001)
        if link.stream_index >= len(segs) and link.in_flight_segs == 0:
            break

    assert link.zero_copy_slab_writes > 0
    assert saw_0x2a == 9 and saw_0x26 == 1
    assert decoded_dp == [s[1] for s in segs]


def test_section12_realtime_link_fallback_chain_0x2a_to_0x29_to_0x26_and_0x04():
    """Verify NACK 6 (UNKNOWN_COMMAND) downgrades cleanly across 0x2A -> 0x29 -> 0x26 -> 0x04 without dropping or duplicating segments."""
    import realtime

    segs = [(1600, (10 + i, -10 - i, 4, -4, 2, -2), (0,) * 6, (0,) * 6) for i in range(9)]
    port = _DummyPortQ46()
    link = realtime.Link(queue.Queue())
    link.port = port
    link.running = True
    link.queue_cap = 64
    link._supports_pvt_q46 = True
    link.supports_pvt_batch = True
    link.active_baud = 460800  # small initial max_frames=4 -> lets us observe clean ACK then NACK 6 mid-stream

    t0 = time.monotonic()
    link.last_status_received = t0
    link._start_stream_locked(segs, cmd_kind=realtime.PVT_Q46)
    link.stream_moving = True
    link.stream_last_status = t0
    link._service_stream(t0)

    dec = protocol.Decoder()
    received_dp = []
    # 1. Accept first 2 frames of 0x2A, reject 3rd with NACK_UNKNOWN_COMMAND -> downgrades to 0x29 (PVT_BATCH)
    try:
        batch0 = dec.feed(port.writes.pop(0)[1])
        assert len(batch0) >= 3 and all(f[0] == realtime.PVT_Q46 for f in batch0)
        for ft, fq, pl in batch0[:2]:
            received_dp.append(protocol.unpack_pvt_q46_payload(pl)["dp"])
            link.observe_packet(realtime.ACK, fq, b"", t0 + 0.002)
        for _, fq, _ in batch0[2:]:
            link.observe_packet(realtime.NACK, fq, bytes([realtime.NACK_UNKNOWN_COMMAND]), t0 + 0.004)
        link.stop_background_pump()

        assert link._supports_pvt_q46 is False
        assert link.stream_cmd_kind == realtime.PVT_BATCH
        assert link.stream_index == 2

        # 2. Pump 0x29 (PVT_BATCH): reject immediately with NACK 6 -> downgrades to 0x26 (PVT) at stream_index == 2
        t1 = time.monotonic()
        link.last_status_received = t1
        link._service_stream(t1)
        b_frames = dec.feed(port.writes.pop(0)[1])
        assert len(b_frames) >= 1 and b_frames[0][0] == realtime.PVT_BATCH
        for _, fq, _ in b_frames:
            link.observe_packet(realtime.NACK, fq, bytes([realtime.NACK_UNKNOWN_COMMAND]), t1 + 0.004)
        link.stop_background_pump()

        assert link.supports_pvt_batch is False
        assert link.stream_cmd_kind == realtime.PVT
        assert link.stream_index == 2

        # 3. Drain remaining 7 segments smoothly via 0x26 (PVT)
        t_cur = t1 + 0.01
        for _ in range(12):
            t_cur += 0.01
            link.last_status_received = t_cur
            link._service_stream(t_cur)
            while port.writes:
                _, wire = port.writes.pop(0)
                for ft, fq, pl in dec.feed(wire):
                    assert ft == realtime.PVT
                    received_dp.append(protocol.unpack_pvt_payload(pl)["dp"])
                    link.observe_packet(realtime.ACK, fq, b"", t_cur + 0.001)
            if len(received_dp) >= len(segs):
                break
        assert dec.crc_errors == 0
        assert received_dp == [s[1] for s in segs]

        # 4. Also verify App._fallback_pvt_to_move reaches MOVE (0x04) cleanly when 0x26 receives NACK 6
        app = realtime.App.__new__(realtime.App)
        app.link = link
        app.running = False
        app.supports_pvt = True
        app._supports_pvt_q46 = True
        app.supports_pvt_batch = True
        app._motion_mode_info = None
        app.use_pvt_var = _DummyVarQ46(True)
        app._fallback_pvt_to_move(seq=99, reason=realtime.NACK_UNKNOWN_COMMAND, decoded_reason="UNKNOWN_COMMAND")
        assert app.supports_pvt is False
        assert app._supports_pvt_q46 is False
        assert app._active_stream_cmd_kind == realtime.MOVE
    finally:
        link.stop_background_pump()


def test_section12_realtime_link_q46_nack4_inplace_seq_crc_resend():
    """Verify NACK 4 on 0x2A slab rewinds cleanly, patches seq & CRC16 in-place, and resends via memoryview."""
    import realtime

    segs = [(1600, (25 + i, -25 - i, 0, 0, 0, 0), (0,) * 6, (0,) * 6) for i in range(4)]
    port = _DummyPortQ46()
    link = realtime.Link(queue.Queue())
    link.port = port
    link.running = True
    link.queue_cap = 64
    link._supports_pvt_q46 = True
    link.active_baud = 2000000

    t0 = time.monotonic()
    link.last_status_received = t0
    link._start_stream_locked(segs, cmd_kind=realtime.PVT_Q46)
    link.stream_moving = True
    link.stream_last_status = t0
    link._service_stream(t0)

    dec = protocol.Decoder()
    first = dec.feed(port.writes.pop(0)[1])
    assert len(first) == 4 and all(f[0] == realtime.PVT_Q46 for f in first)
    link.observe_packet(realtime.ACK, first[0][1], b"", t0 + 0.002)
    link.seq = 42
    for _, fq, _ in first[1:]:
        link.observe_packet(realtime.NACK, fq, bytes([realtime.NACK_QUEUE_FULL]), t0 + 0.004)
    status_drain = struct.pack("<I2B12iHB", 1020, 9, 0, *([0] * 12), 8, 10)
    link.observe_packet(realtime.STATUS, 0, status_drain, t0 + 0.02)
    link._service_stream(t0 + 0.02)

    assert len(port.writes) == 1 and port.writes[0][0] is True
    resent = dec.feed(port.writes[0][1])
    assert dec.crc_errors == 0 and len(resent) == 3
    assert resent[0][0] == realtime.PVT_Q46 and resent[0][1] == 42
    assert [protocol.unpack_pvt_q46_payload(f[2])["dp"] for f in resent] == [s[1] for s in segs[1:]]


def test_section12_realtime_app_use_host_q46_var_prepack_and_status_ui():
    """Verify App.use_host_q46_var, UI checkbox text, Q46 slab prepack, and Q46·Host / PVT×3 / PVT×1 status rendering."""
    import realtime

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    assert "Tiền tính Q17.46 trên Laptop (0x2A)" in rt_src and "use_host_q46_var" in rt_src

    segs = [(1600, (15 + i, -15, 5, -5, 2, -2), (0,) * 6, (0,) * 6) for i in range(8)]
    app = realtime.App.__new__(realtime.App)
    app.use_adaptive_pvt_var = _DummyVarQ46(True)
    app.use_host_q46_var = _DummyVarQ46(True)
    app.use_pvt_var = _DummyVarQ46(True)
    app.motor_ppr_var = _DummyVarQ46("4000")
    app._supports_pvt_q46 = True
    app.supports_pvt = True
    app.supports_pvt_batch = True
    app.pvt_segments = segs
    app.running = False
    app._motion_active = False
    app._active_baud_rate = 2000000

    app._refresh_pvt_stream_slab(segs)
    assert isinstance(app._prepacked_pvt_q46_slab_buf, bytearray)
    assert isinstance(app._prepacked_pvt_q46_slab_view, memoryview)
    assert len(app._prepacked_pvt_q46_slab_spans) > 0
    assert isinstance(app.q46_segments, dict) and app.q46_segments["count"] >= 1

    diag = {
        "system_core_clock_hz": 550_000_000,
        "fill_max_cycles": 4400,
        "dma_fill_cpu_pct": 2.5,
        "supervisor_max_cycles": 5000,
        "cordic_ok": True,
        "fmac_ok": True,
        "mdma_ok": True,
        "iocomp_ready": True,
    }
    txt_q46 = realtime.App._format_silicon_perf_text(diag, active_baud=2000000, pvt_batch_active=None, mcu_cushion_ms=42.0, host_q46_active=True)
    assert "Q46·Host" in txt_q46 and "MDMA: OK" in txt_q46 and "FMAC: OK" in txt_q46

    app.hw_diagnostic_var = _DummyVarQ46("")
    app.link = None
    app._apply_silicon_diagnostic_ui(diag)
    assert "Q46·Host" in app.hw_diagnostic_var.get()

    app.use_host_q46_var.set(False)
    app._apply_silicon_diagnostic_ui(diag)
    assert "Q46·Host" not in app.hw_diagnostic_var.get() and "PVT×3" in app.hw_diagnostic_var.get()


def test_section12_realtime_importtime_under_650ms_and_mach_read_only_guard():
    """Verify cold importtimes remain well below budget after Mục 12 edits and mach/ remains intact."""
    import ast

    for mod, limit_ms in (
        ("modules.protocol", 5.0),
        ("modules.trajectory", 150.0),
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
        assert statistics.median(vals) < limit_ms, f"{mod} importtime {vals} >= {limit_ms}"

    for py_path in (_PYTHON_DIR / "realtime.py", _PYTHON_DIR / "modules" / "protocol.py", _PYTHON_DIR / "modules" / "trajectory.py"):
        ast.parse(py_path.read_text(encoding="utf-8"))

    pcb_path = _STM32_DIR.parent.parent / "bản vẽ" / "mach" / "mạch điều khiển" / "gia công smt" / "robot6dof_shield.kicad_pcb"
    assert pcb_path.is_file()
    assert not (_TESTS_DIR / "__pycache__").exists()


def test_section12_end_to_end_q46_host_to_c_runtime_bsrr_pipeline():
    """End-to-end test: trajectory coalesce + precompute_q46 -> Link zero-copy 0x2A slab -> C runtime BSRR pulses == exact sum(dp)."""
    import realtime

    spd = np.asarray(thong_so_robot.steps_per_degree_for_ppr(4000.0), dtype=np.float64)
    q0 = np.asarray(thong_so_robot.Q_HOME_DO, dtype=np.float64)
    t_arr = np.arange(0, 41, dtype=np.float64) * 0.005
    q_arr = q0[None, :] + (t_arr[:, None] / 0.2) * np.array([[3.0, -2.0, 1.5, 1.2, -0.8, 2.0]])
    raw_segs = trajectory.to_pvt_segments(q_arr, spd, dt_s=0.005, max_rate=(200000.0, 200000.0, 200000.0, 50000.0, 50000.0, 50000.0))
    coal_segs = trajectory.coalesce_collinear_pvt_segments(raw_segs)
    expected_dp = tuple(int(x) for x in np.sum([s[1] for s in raw_segs], axis=0))

    port = _DummyPortQ46()
    link = realtime.Link(queue.Queue())
    link.port = port
    link.running = True
    link.queue_cap = 64
    link._supports_pvt_q46 = True
    link.active_baud = 2000000
    t0 = time.monotonic()
    link.last_status_received = t0
    link._start_stream_locked(coal_segs, cmd_kind=realtime.PVT_Q46)
    link.stream_moving = True
    link.stream_last_status = t0

    dec = protocol.Decoder()
    wire_chunks = []
    t_cur = t0
    for _ in range(25):
        t_cur += 0.01
        link.last_status_received = t_cur
        link._service_stream(t_cur)
        while port.writes:
            is_mv, wb = port.writes.pop(0)
            assert is_mv
            wire_chunks.append(wb)
            for _, fq, _ in dec.feed(wb):
                link.observe_packet(realtime.ACK, fq, b"", t_cur + 0.001)
        if link.stream_index >= len(coal_segs) and link.in_flight_segs == 0:
            break

    full_wire = b"".join(wire_chunks)
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        lib = _compile_runtime_dll(td)
        try:
            lib.rt_reset_state()
            w_arr = (ctypes.c_uint8 * len(full_wire)).from_buffer_copy(full_wire)
            tx_arr = (ctypes.c_uint8 * 2048)()
            tx_n = lib.rt_feed_wire(w_arr, len(full_wire), tx_arr, 2048)
            ack_frames = dec.feed(bytes(tx_arr[:tx_n]))
            assert dec.crc_errors == 0 and len(ack_frames) == len(coal_segs) and all(f[0] == protocol.ACK for f in ack_frames)

            init_w = (ctypes.c_uint32 * (5 * 256))()
            lib.rt_start_pvt(init_w)
            half_w = (ctypes.c_uint32 * (5 * 128))()
            cmd6 = (ctypes.c_int32 * 6)()
            for step_i in range(800):
                more = lib.rt_step_half(step_i & 1, half_w, cmd6)
                if not more:
                    break
            assert not more
            assert tuple(int(cmd6[k]) for k in range(6)) == expected_dp
        finally:
            _free_dll(lib)
            del lib
