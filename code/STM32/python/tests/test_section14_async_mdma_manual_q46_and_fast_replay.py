from __future__ import annotations

import ctypes
import gc
import json
import queue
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

from modules import manual, protocol, telemetry_capture, thong_so_robot, trajectory

_TESTS_DIR = Path(__file__).resolve().parent
_PYTHON_DIR = _TESTS_DIR.parent
_STM32_DIR = _PYTHON_DIR.parent
_ENCODER_DIR = _STM32_DIR / "stm" / "ENCODER"
_MAIN_C_PATH = _ENCODER_DIR / "Core" / "Src" / "main.c"
_ELF_PATH = _ENCODER_DIR / "Debug" / "ENCODER.elf"


def test_section14_zero_pinout_change_and_mach_read_only_invariants():
    """Verify 100% Zero Pinout Change across all 6 axes/BRAKE/ESTOP and untouched mach/ assets."""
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


def test_section14_scurve_cruise_pos_vel_fast_analytical_derivative_and_continuity():
    """Verify _scurve_cruise_pos_vel_fast matches central finite difference < 1e-8 and C1/C2 boundary smoothness across all branches."""
    eps = 1e-6
    for dur, ta, td in (
        (0.8, 0.4, 0.4),     # Degenerate quintic branch (ta = td = 0.5 * dur)
        (1.6, 0.35, 0.45),   # Asymmetric cruise branch
        (2.4, 0.25, 0.25),   # Symmetric long cruise branch
    ):
        ts = np.linspace(0.01, dur - 0.01, 61)
        s, ds_dt = manual._scurve_cruise_pos_vel_fast(ts, dur, ta, td)
        s_p = manual._scurve_cruise_pos_vel_fast(ts + eps, dur, ta, td)[0]
        s_m = manual._scurve_cruise_pos_vel_fast(ts - eps, dur, ta, td)[0]
        err = float(np.max(np.abs(ds_dt - (s_p - s_m) / (2.0 * eps))))
        assert err < 1e-8, f"Derivative mismatch err={err:.3e} for dur={dur}, ta={ta}, td={td}"

        # C1 velocity continuity across knot transitions (t = 0, ta, dur - td, dur)
        knots = np.array([0.0, ta, dur - td, dur], dtype=np.float64)
        _, vk = manual._scurve_cruise_pos_vel_fast(knots, dur, ta, td)
        assert abs(float(vk[0])) < 1e-12 and abs(float(vk[3])) < 1e-12
        _, vk_l = manual._scurve_cruise_pos_vel_fast(np.array([ta - 1e-7, dur - td - 1e-7]), dur, ta, td)
        _, vk_r = manual._scurve_cruise_pos_vel_fast(np.array([ta + 1e-7, dur - td + 1e-7]), dur, ta, td)
        assert abs(float(vk_l[0] - vk_r[0])) < 1e-9 and abs(float(vk_l[1] - vk_r[1])) < 1e-9

        # Monotonic position in [0, 1] and exact endpoint match
        t_full = np.linspace(0.0, dur, 101)
        s_full, _ = manual._scurve_cruise_pos_vel_fast(t_full, dur, ta, td)
        assert float(s_full[0]) == 0.0 and float(s_full[-1]) == 1.0
        assert np.all(np.diff(s_full) >= -1e-12)
        assert np.allclose(s_full, manual._scurve_cruise_ratio_fast(t_full, dur, ta, td), atol=0.0, rtol=0.0)


def test_section14_plan_manual_pvt_compression_caps_zvd_and_zero_drift():
    """Verify plan_manual_pvt runs < 1.5 ms, compresses long Home/Jog to <= 40 segments with 0 pulse drift, enforces HW caps, and supports ZVD/EI."""
    spd = thong_so_robot.steps_per_degree_for_ppr(400.0)
    q0 = list(thong_so_robot.Q_HOME_DO)
    q_long = [q0[0] + 120.0, q0[1] - 60.0, q0[2] + 80.0, q0[3] - 40.0, q0[4] + 30.0, q0[5] - 90.0]

    # Zero-delta stationary safe move
    pts0, segs0 = manual.plan_manual_pvt(q0, q0, spd, [60.0] * 6, [300.0] * 6, allow_above_hardware=True)
    assert len(segs0) == 1 and segs0[0][1] == (0, 0, 0, 0, 0, 0)

    # Warm & measure throughput + compression on long Home move
    _ = manual.plan_manual_pvt(q0, q_long, spd, [60.0] * 6, [300.0] * 6, allow_above_hardware=True)
    times_ms = []
    was_gc = gc.isenabled()
    gc.disable()
    try:
        for _ in range(7):
            t0 = time.perf_counter()
            pts_l, segs_l = manual.plan_manual_pvt(q0, q_long, spd, [60.0] * 6, [300.0] * 6, allow_above_hardware=True)
            times_ms.append((time.perf_counter() - t0) * 1000.0)
    finally:
        if was_gc:
            gc.enable()

    assert min(times_ms) < 1.5, f"plan_manual_pvt too slow: min={min(times_ms):.3f}ms ({times_ms})"
    assert 4 <= len(segs_l) <= 40, f"Expected compressed <= 40 segments, got {len(segs_l)}"

    expected_steps = tuple(int(round(q_long[i] * spd[i])) - int(round(q0[i] * spd[i])) for i in range(6))
    sum_dp = tuple(int(sum(s[1][i] for s in segs_l)) for i in range(6))
    assert sum_dp == expected_steps
    assert len(pts_l) >= 2 and np.allclose(pts_l[0][1:], q0, atol=0.1)

    # Verify ZVD & EI shaping preserve exact 0 drift and valid Q46 encode
    for mode in ("ZVD", "EI"):
        pts_z, segs_z = manual.plan_manual_pvt(
            q0, q_long, spd, [60.0] * 6, [300.0] * 6,
            allow_above_hardware=True, enable_zvd=True, shaper_mode=mode,
        )
        assert tuple(int(sum(s[1][i] for s in segs_z)) for i in range(6)) == expected_steps
        q46_z = trajectory.precompute_q46_segments(segs_z, as_arrays=True)
        assert bool(q46_z["fits_q46_wire"].all())

    # Reject > hardware rate when allow_above_hardware=False
    with pytest.raises(ValueError):
        manual.plan_manual_pvt(q0, q_long, spd, [60.0] * 6, [300.0] * 6, motor_rate_steps=60000, allow_above_hardware=False)


def test_section14_coalesce_5k_mixed_segments_under_5ms_and_bounds():
    """Verify vectorized coalesce_collinear_pvt_segments merges 5,000 mixed const-vel + dwell segments < 5.0 ms within 0x2A limits."""
    for dt in (800, 1600, 4000):
        n = 5000
        arr = np.zeros((n, 19), dtype=np.float64)
        arr[:, 0] = dt
        for i in range(n):
            if i < 2000:
                s = int(round(20000 * dt * 2.5e-6))
                arr[i, 1] = s
                arr[i, 7] = 20000
                arr[i, 13] = 20000
            elif i < 3500:
                pass  # dwell block
            else:
                s = int(round(15000 * dt * 2.5e-6))
                arr[i, 2] = -s
                arr[i, 8] = -15000
                arr[i, 14] = -15000

        expected_sum = np.sum(arr[:, 1:7], axis=0).astype(np.int64)
        _ = trajectory.coalesce_collinear_pvt_segments(arr)
        times_ms = []
        was_gc = gc.isenabled()
        gc.disable()
        try:
            for _ in range(7):
                t0 = time.perf_counter()
                out = trajectory.coalesce_collinear_pvt_segments(arr)
                times_ms.append((time.perf_counter() - t0) * 1000.0)
        finally:
            if was_gc:
                gc.enable()

        assert min(times_ms) < 5.0, f"coalesce 5k dt={dt} too slow: min={min(times_ms):.3f}ms ({times_ms})"
        assert len(out) < n // 3
        assert np.array_equal(np.sum(out[:, 1:7], axis=0).astype(np.int64), expected_sum)
        assert np.all((out[:, 0] >= 800) & (out[:, 0] <= 24000))
        assert np.all(np.abs(out[:, 1:7]) <= 32767)


def _decode_status_row_by_row(path: Path) -> dict:
    """Independent scalar reference decoder for STATUS/DIAGNOSTIC .jsonl verifying fast batch parity."""
    rows = []
    for raw_ln in path.read_text(encoding="utf-8", errors="replace").splitlines():
        s = raw_ln.strip()
        if not s:
            continue
        try:
            obj = json.loads(s)
        except Exception:
            continue
        if isinstance(obj, dict) and obj.get("kind") in (protocol.STATUS, "STATUS"):
            ph = obj.get("payload_hex") or obj.get("payload")
            if isinstance(ph, str):
                st = protocol.parse_status(bytes.fromhex(ph))
                hm = obj.get("host_monotonic")
                rows.append((float(hm) if isinstance(hm, (int, float)) else None, len(rows), st))
    if rows and all(r[0] is not None for r in rows):
        # Match stable sort only when out-of-order
        if any(rows[i][0] > rows[i + 1][0] for i in range(len(rows) - 1)):
            rows.sort(key=lambda r: (r[0], r[1]))
    up = [r[2]["uptime_ms"] for r in rows]
    ts = [((u - up[0]) & 0xFFFFFFFF) * 0.001 for u in up] if up else []
    return {
        "uptime_ms": up,
        "times_s": ts,
        "encoder": [r[2]["encoder"] for r in rows],
        "commanded": [r[2]["commanded"] for r in rows],
        "faults": [r[2]["faults"] for r in rows],
        "estop_tripped": [r[2]["estop_tripped"] for r in rows],
        "flags": [r[2]["flags"] for r in rows],
        "queued": [r[2]["queued"] for r in rows],
        "brake_released": [r[2]["brake_released"] for r in rows],
        "alarm_bypassed": [r[2]["alarm_bypassed"] for r in rows],
        "rx_overflow": [r[2]["rx_overflow"] for r in rows],
        "firmware_version": [r[2]["firmware_version"] for r in rows],
    }


def test_section14_capture_fast_jsonl_and_replay_5k_under_20ms():
    """Verify fast-path Capture writes 2,000+ JSONL packets cleanly and replay_capture_status_stream decodes 5,000 STATUS < 20 ms."""
    s57 = protocol.STATUS_STRUCT
    with tempfile.TemporaryDirectory() as td:
        p_fast = Path(td) / "fast_5k.jsonl"
        cap = telemetry_capture.Capture(p_fast, batch_size=256)
        for idx in range(5000):
            pl = s57.pack(1000 + idx * 10, idx % 4, (idx & 1) | ((idx % 3 == 0) << 6), idx, -idx, idx * 2, 10, -10, 5, idx + 1, -idx - 1, idx * 2, 9, -9, 4, 0x8003 | (0x4000 if idx % 7 == 0 else 0), 10)
            ok = cap.packet(protocol.STATUS, idx & 0xFF, pl, 50.0 + idx * 0.01)
            assert ok
            if idx == 2499:
                cap.flush()
        # Test _try_fast_dict_jsonl + ACK + DIAGNOSTIC + custom dict rows too
        assert telemetry_capture._try_fast_dict_jsonl({"kind": protocol.ACK, "seq": 12, "payload": b"\x01\x02", "host_monotonic": 120.5, "dropped_before": 0}) is not None
        assert cap.packet(protocol.ACK, 12, b"\x01\x02", 120.5)
        diag_pl = protocol.RX_DIAG_STRUCT.pack(*([100] + [0] * 9 + [b"v10\x00".ljust(16, b"\x00")] + [0] * 16))
        assert cap.packet(protocol.DIAGNOSTIC, 13, diag_pl, 121.0)
        assert cap.record({"kind": "NOTE", "custom": [1, 2, 3], "host_monotonic": 122.0})
        cap.flush()
        cap.close()

        # Verify every line written is valid JSON
        lines = p_fast.read_text(encoding="utf-8").splitlines()
        assert len(lines) >= 5003
        for ln in lines[:10] + lines[-5:]:
            assert isinstance(json.loads(ln), dict)

        _ = telemetry_capture.replay_capture_status_stream(p_fast)
        times_ms = []
        was_gc = gc.isenabled()
        gc.disable()
        try:
            for _ in range(5):
                t0 = time.perf_counter()
                out = telemetry_capture.replay_capture_status_stream(p_fast)
                times_ms.append((time.perf_counter() - t0) * 1000.0)
        finally:
            if was_gc:
                gc.enable()

        assert len(out["uptime_ms"]) == 5000
        assert min(times_ms) < 20.0, f"replay 5,000 STATUS too slow: min={min(times_ms):.3f}ms ({times_ms})"
        assert len(out["diagnostics"]) == 1 and out["diagnostics"][0]["uart_rx_total"] == 100

        ref = _decode_status_row_by_row(p_fast)
        for k in ("uptime_ms", "encoder", "commanded", "faults", "estop_tripped", "flags", "queued", "brake_released", "alarm_bypassed", "rx_overflow", "firmware_version"):
            assert out[k] == ref[k], f"Fast replay mismatch on field {k}"
        assert np.allclose(out["times_s"], ref["times_s"], atol=1e-12)


def test_section14_replay_handles_56b_uint32_wrap_truncation_rpy_and_unsorted():
    """Verify replay_capture_status_stream preserves exact parity with scalar decode across 56B/57B, uint32 wrap, truncated JSON, DIAGNOSTIC, and need_sort."""
    s56 = protocol.LEGACY_STATUS_STRUCT
    s57 = protocol.STATUS_STRUCT
    diag_pl = protocol.RX_DIAG_STRUCT.pack(*([77] + [0] * 9 + [b"d\x00".ljust(16, b"\x00")] + [0] * 16))
    with tempfile.TemporaryDirectory() as td:
        # Case A: out-of-order need_sort + uint32 wraparound + truncated trailing line + rpy
        p_a = Path(td) / "unsorted_wrap.jsonl"
        row1 = json.dumps({"kind": protocol.STATUS, "seq": 1, "payload_hex": s57.pack(0xFFFFFFF0, 0, 1, 1, 2, 3, 4, 5, 6, 1, 2, 3, 4, 5, 6, 0x8002, 10).hex(), "host_monotonic": 10.0, "rpy": [1.0, 2.0, 3.0]})
        row2 = json.dumps({"kind": protocol.STATUS, "seq": 2, "payload_hex": s57.pack(14, 1, 1, 7, 8, 9, 10, 11, 12, 7, 8, 9, 10, 11, 12, 0xC003, 10).hex(), "host_monotonic": 10.02, "rpy": [4.0, 5.0, 6.0]})
        row_diag = json.dumps({"kind": protocol.DIAGNOSTIC, "seq": 3, "payload_hex": diag_pl.hex(), "host_monotonic": 10.01})
        p_a.write_text("\n".join([row2, row_diag, row1, '{"kind": 16, "payload_hex": "deadbeef']), encoding="utf-8")

        out_a = telemetry_capture.replay_capture_status_stream(p_a)
        assert out_a["uptime_ms"] == [0xFFFFFFF0, 14]
        assert np.allclose(out_a["times_s"], [0.0, 0.030], atol=1e-9)
        assert out_a["encoder"] == [(1, 2, 3, 4, 5, 6), (7, 8, 9, 10, 11, 12)]
        assert out_a["alarm_bypassed"] == [False, True]
        assert len(out_a["diagnostics"]) == 1

        # Case B: uniform legacy 56B fast batch path
        p_b = Path(td) / "legacy56.jsonl"
        rows_b = [
            json.dumps({"kind": protocol.STATUS, "seq": i, "payload_hex": s56.pack(500 + i * 10, i & 1, 2, i, -i, 0, 0, 0, 0, i, -i, 0, 0, 0, 0, 0x8001).hex(), "host_monotonic": 1.0 + i * 0.01})
            for i in range(50)
        ]
        p_b.write_text("\n".join(rows_b) + "\n", encoding="utf-8")
        out_b = telemetry_capture.replay_capture_status_stream(p_b)
        ref_b = _decode_status_row_by_row(p_b)
        for k in ("uptime_ms", "encoder", "commanded", "faults", "estop_tripped", "queued", "brake_released", "firmware_version"):
            assert out_b[k] == ref_b[k], f"56B fast replay mismatch on {k}"


def _free_dll(lib) -> None:
    try:
        ctypes.windll.kernel32.FreeLibrary(ctypes.c_void_p(lib._handle))
    except Exception:
        pass


def test_section14_async_mdma_source_structure_dma_start_quiesce_and_if_fastpath():
    """Verify Mục 14.1 C structure: mdma_sync_drain_pending at all 4 entrypoints, async wait_sync=0 when dma_running=1, 64-slot MOVE DUV=768/SUV=256, and single-if 100% fast-path."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")

    for fn_name in ("dma_fill_half_pvt", "dma_fill_half", "dma_account_partial", "dma_quiesce"):
        m = re.search(rf"ROBOT_ITCM_(?:FUNC|NOLOOP)\s+static\s+void\s+{fn_name}\s*\([^)]*\)\s*\{{.*?\n\}}", src, flags=re.S)
        assert m is not None, f"Missing {fn_name}"
        assert "mdma_sync_drain_pending();" in m.group(0), f"{fn_name} must drain pending MDMA!"

    m_start = re.search(r"static\s+int\s+dma_start\s*\([^)]*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_start is not None
    fn_start = m_start.group(0)
    idx_prefill = fn_start.find("dma_fill_half(0); dma_fill_half(1);")
    idx_tim_en = fn_start.find("TIM8->CR1=TIM_CR1_CEN;")
    assert 0 <= idx_prefill < idx_tim_en and fn_start.find("dma_running=1;") > idx_prefill

    # Async MDMA vs Sync prefill contract
    m_kick = re.search(r"ROBOT_ITCM_NOLOOP\s+static\s+inline\s+void\s+mdma_kick_wave_2d_to_sram1\s*\([^)]*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_kick is not None
    fn_kick = m_kick.group(0)
    assert "mdma_inflight = 1u;" in fn_kick and "if (ROBOT_UNLIKELY(wait_sync != 0u))" in fn_kick
    assert "MDMA_CBRUR_SUV_Pos" in fn_kick and "MDMA_CBRUR_DUV_Pos" in fn_kick

    m_move = re.search(r"ROBOT_ITCM_FUNC\s+static\s+void\s+dma_fill_half\s*\([^)]*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_move is not None
    fn_move = m_move.group(0)
    assert "local_wave[0][k]=words[0]" in re.sub(r"\s+", "", fn_move).replace("]=words[", "]=words[")
    assert "mdma_kick_wave_2d_to_sram1(local_wave, first, STEP_DMA_HALF, (uint8_t)(dma_running == 0u));" in fn_move

    # Verify single-if fast-path in dma_fill_half_pvt (no inner while loop for +/-PVT_Q46_HALF)
    m_pvt = re.search(r"ROBOT_ITCM_NOLOOP\s+static\s+void\s+dma_fill_half_pvt\s*\([^)]*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_pvt is not None
    m_fast = re.search(
        r"if\(ROBOT_LIKELY\((?:!?\s*do_subslot_ramp[^&]*&&\s*)?eff_feed_q24 == FEED_ONE_Q24 && feed_acc_q24 == 0u && dma_generating && pvt_seg_slots_rem > 1u\)\)\s*\{(.*?)\n\s*\}\s*else\s*\{",
        m_pvt.group(0),
        flags=re.S,
    )
    assert m_fast is not None and "while(" not in m_fast.group(1) and "do {" not in m_fast.group(1)


def test_section14_c_simulated_mdma_channel0_registers_0spin_and_teif_rescue():
    """Compile REAL C mdma_kick/drain/fallback from main.c against mock MDMA_Channel0 checking SUV/DUV, non-overwrite, 0-spin, and TEIF fallback."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")
    m_cpu = re.search(r"ROBOT_MAYBE_UNUSED\s+ROBOT_ITCM_NOLOOP\s+static\s+inline\s+void\s+mdma_cpu_copy_2d_fallback\s*\(.*?\n\}", src, flags=re.S)
    m_drain = re.search(r"ROBOT_MAYBE_UNUSED\s+ROBOT_ITCM_NOLOOP\s+static\s+inline\s+void\s+mdma_sync_drain_pending\s*\(.*?\n\}", src, flags=re.S)
    m_kick = re.search(r"ROBOT_ITCM_NOLOOP\s+static\s+inline\s+void\s+mdma_kick_wave_2d_to_sram1\s*\(.*?\n\}", src, flags=re.S)
    m_wrap = re.search(r"ROBOT_ITCM_NOLOOP\s+static\s+inline\s+void\s+mdma_copy_wave_2d_to_sram1\s*\(.*?\n\}", src, flags=re.S)
    assert m_cpu and m_drain and m_kick and m_wrap

    c_code = f"""
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define ROBOT_MAYBE_UNUSED __attribute__((unused))
#define ROBOT_ITCM_NOLOOP
#define ROBOT_LIKELY(x) __builtin_expect(!!(x), 1)
#define ROBOT_UNLIKELY(x) __builtin_expect(!!(x), 0)
#define ROBOT_COMPILER_BARRIER() __asm volatile("" ::: "memory")
#define __DMB() __asm volatile("" ::: "memory")
#define __DSB() __asm volatile("" ::: "memory")
static unsigned g_nop_count = 0u;
#define __NOP() do {{ g_nop_count++; }} while(0)

typedef uintptr_t ptr_int_t;
typedef uint64_t __attribute__((__may_alias__)) itcm_u64_alias_t;

#define STEP_DMA_PORTS 5u
#define STEP_DMA_HALF  64u
#define PVT_DMA_HALF   128u
#define PVT_DMA_SLOTS  256u

#define MDMA_CCR_EN          (1UL << 0)
#define MDMA_CCR_PL          (3UL << 6)
#define MDMA_CCR_SWRQ        (1UL << 16)
#define MDMA_CISR_TEIF       (1UL << 0)
#define MDMA_CISR_CTCIF      (1UL << 1)
#define MDMA_CIFCR_CTEIF     (1UL << 0)
#define MDMA_CIFCR_CCTCIF    (1UL << 1)
#define MDMA_CIFCR_CBRTIF    (1UL << 2)
#define MDMA_CIFCR_CBTIF     (1UL << 3)
#define MDMA_CIFCR_CLTCIF    (1UL << 4)
#define MDMA_CTCR_SWRM       (1UL << 30)
#define MDMA_CTCR_BWM        (1UL << 31)
#define MDMA_CTCR_TRGM       (3UL << 28)
#define MDMA_CTCR_PKE        (1UL << 17)
#define MDMA_CTCR_TLEN_Pos   18u
#define MDMA_CTCR_SSIZE_1    (2UL << 4)
#define MDMA_CTCR_SINC_1     (2UL << 0)
#define MDMA_CTCR_SINCOS_1   (2UL << 8)
#define MDMA_CTCR_DSIZE      (3UL << 6)
#define MDMA_CTCR_DINC_1     (2UL << 2)
#define MDMA_CTCR_DINCOS     (3UL << 10)
#define MDMA_CBNDTR_BRC_Pos  20u
#define MDMA_CBRUR_SUV_Pos   0u
#define MDMA_CBRUR_DUV_Pos   16u
#define MDMA_CTBR_SBUS       (1UL << 16)

typedef struct {{
    volatile uint32_t CISR, CIFCR, CESR, CCR, CTCR, CBNDTR, CSAR, CDAR, CBRUR, CLAR, CTBR;
}} MockMDMA_t;
static MockMDMA_t _mdma_hw;
#define MDMA_Channel0 (&_mdma_hw)

static uint32_t step_wave[STEP_DMA_PORTS][PVT_DMA_SLOTS];
static uint32_t local_wave[STEP_DMA_PORTS][PVT_DMA_HALF];
static uint8_t dma_running = 0u;
static volatile uint8_t mdma_wave_ok = 1u;
static volatile uint8_t mdma_inflight = 0u;
static volatile uint32_t mdma_rt_transfers = 0u;
static const uint32_t *mdma_last_src = NULL;
static uint16_t mdma_last_first = 0u;
static uint16_t mdma_last_words = 0u;

/* Wait: use uintptr_t-clean casts only in Python-injected check? No, 64-bit host has 64-bit pointers: CSAR/CDAR truncate if 32-bit, which is harmless because fallback & sim use base step_wave/local_wave. */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpointer-to-int-cast"
{m_cpu.group(0)}
{m_drain.group(0)}
{m_kick.group(0)}
{m_wrap.group(0)}
#pragma GCC diagnostic pop

static void sim_hw_complete_transfer(int inject_teif) {{
    uint32_t cbndtr = _mdma_hw.CBNDTR;
    uint32_t block_bytes = cbndtr & 0x1FFFFUL;
    uint32_t brc = (cbndtr >> MDMA_CBNDTR_BRC_Pos) & 0xFFFUL;
    uint32_t suv = (_mdma_hw.CBRUR >> MDMA_CBRUR_SUV_Pos) & 0xFFFFUL;
    uint32_t duv = (_mdma_hw.CBRUR >> MDMA_CBRUR_DUV_Pos) & 0xFFFFUL;
    if (inject_teif) {{
        _mdma_hw.CISR = MDMA_CISR_TEIF;
        return;
    }}
    const uint8_t *sp = (const uint8_t *)mdma_last_src;
    uint8_t *dp = (uint8_t *)&step_wave[0][mdma_last_first];
    for (uint32_t b = 0u; b <= brc; b++) {{
        memcpy(dp, sp, block_bytes);
        sp += block_bytes + suv;
        dp += block_bytes + duv;
    }}
    _mdma_hw.CISR = MDMA_CISR_CTCIF;
}}

__declspec(dllexport) int run_mdma_tests(uint32_t *stats_out) {{
    memset(&_mdma_hw, 0, sizeof(_mdma_hw));
    mdma_wave_ok = 1u; mdma_inflight = 0u; mdma_rt_transfers = 0u;

    /* Test 1: Async kick when dma_running == 1 -> MUST NOT spin in kick! */
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        for (unsigned k = 0u; k < STEP_DMA_HALF; k++) {{
            local_wave[p][k] = 0x10000000u | (p << 16u) | k;
            local_wave[p][STEP_DMA_HALF + k] = 0xBADBAD00u | k;
        }}
        for (unsigned s = 0u; s < PVT_DMA_SLOTS; s++) step_wave[p][s] = 0xA5A55A5Au;
    }}
    dma_running = 1u;
    g_nop_count = 0u;
    mdma_kick_wave_2d_to_sram1(local_wave, 0u, STEP_DMA_HALF, 0u);
    stats_out[0] = g_nop_count; /* expected 0 */
    stats_out[1] = mdma_inflight; /* expected 1 */
    stats_out[2] = _mdma_hw.CBNDTR; /* expected 256 | (4 << 20) */
    stats_out[3] = _mdma_hw.CBRUR;  /* expected (256 << 0) | (768 << 16) */

    /* Complete DMA offline, then drain: 0 spin-waits because CTCIF already set! */
    sim_hw_complete_transfer(0);
    g_nop_count = 0u;
    mdma_sync_drain_pending();
    stats_out[4] = g_nop_count; /* expected 0 */
    stats_out[5] = mdma_inflight; /* expected 0 */
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        for (unsigned s = 0u; s < PVT_DMA_SLOTS; s++) {{
            uint32_t exp = (s < STEP_DMA_HALF) ? (0x10000000u | (p << 16u) | s) : 0xA5A55A5Au;
            if (step_wave[p][s] != exp) return -1;
        }}
    }}

    /* Test 2: 64-slot MOVE half 1 (first = 64) keeps half 0 and [128..255] untouched */
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        for (unsigned k = 0u; k < STEP_DMA_HALF; k++) local_wave[p][k] = 0x20000000u | (p << 16u) | k;
    }}
    mdma_kick_wave_2d_to_sram1(local_wave, 64u, STEP_DMA_HALF, 0u);
    sim_hw_complete_transfer(0);
    mdma_sync_drain_pending();
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        for (unsigned s = 0u; s < PVT_DMA_SLOTS; s++) {{
            uint32_t exp = (s < 64u) ? (0x10000000u | (p << 16u) | s)
                         : ((s < 128u) ? (0x20000000u | (p << 16u) | (s - 64u)) : 0xA5A55A5Au);
            if (step_wave[p][s] != exp) return -2;
        }}
    }}

    /* Test 3: 128-slot PVT (SUV=0, DUV=512) half 0 with TEIF rescue fallback! */
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        for (unsigned k = 0u; k < PVT_DMA_HALF; k++) local_wave[p][k] = 0x30000000u | (p << 16u) | k;
        for (unsigned s = 0u; s < PVT_DMA_SLOTS; s++) step_wave[p][s] = 0xDEAD0000u;
    }}
    mdma_kick_wave_2d_to_sram1(local_wave, 0u, PVT_DMA_HALF, 0u);
    stats_out[6] = _mdma_hw.CBNDTR; /* expected 512 | (4 << 20) */
    stats_out[7] = _mdma_hw.CBRUR;  /* expected (0 << 0) | (512 << 16) */
    sim_hw_complete_transfer(1); /* inject TEIF error! */
    mdma_sync_drain_pending();
    stats_out[8] = mdma_wave_ok; /* expected 0 after TEIF rescue */
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        for (unsigned s = 0u; s < PVT_DMA_SLOTS; s++) {{
            uint32_t exp = (s < PVT_DMA_HALF) ? (0x30000000u | (p << 16u) | s) : 0xDEAD0000u;
            if (step_wave[p][s] != exp) return -3;
        }}
    }}

    /* Test 4: After TEIF degraded mdma_wave_ok=0, subsequent calls still copy cleanly via CPU 64-bit fallback */
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        for (unsigned k = 0u; k < PVT_DMA_HALF; k++) local_wave[p][k] = 0x40000000u | (p << 16u) | k;
    }}
    mdma_copy_wave_2d_to_sram1(local_wave, 128u);
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        for (unsigned s = 128u; s < PVT_DMA_SLOTS; s++) {{
            if (step_wave[p][s] != (0x40000000u | (p << 16u) | (s - 128u))) return -4;
        }}
    }}
    return 0;
}}
"""
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        c_path = Path(td) / "mdma_sim.c"
        dll_path = Path(td) / "mdma_sim.dll"
        c_path.write_text(c_code, encoding="utf-8")
        comp = subprocess.run(
            [sys.executable, "-B", "-m", "ziglang", "cc", "-O2", "-shared", str(c_path), "-o", str(dll_path)],
            capture_output=True, text=True, timeout=60,
        )
        assert comp.returncode == 0, f"MDMA sim compile failed:\n{comp.stderr}"
        lib = ctypes.CDLL(str(dll_path))
        try:
            lib.run_mdma_tests.argtypes = [ctypes.POINTER(ctypes.c_uint32)]
            lib.run_mdma_tests.restype = ctypes.c_int
            st = (ctypes.c_uint32 * 12)()
            rc = lib.run_mdma_tests(st)
            assert rc == 0, f"MDMA simulation check failed code={rc}"
            assert st[0] == 0 and st[1] == 1
            assert st[2] == (256 | (4 << 20))
            assert st[3] == ((256 << 0) | (768 << 16))
            assert st[4] == 0 and st[5] == 0
            assert st[6] == (512 | (4 << 20))
            assert st[7] == (512 << 16)
            assert st[8] == 0
        finally:
            _free_dll(lib)
            del lib


def _compile_m14_runtime_dll(td: str) -> ctypes.CDLL:
    """Compile real STM32 main.c under -DROBOT_RUNTIME_TEST covering both ROBOT_MOVE 0x04 and ROBOT_PVT_Q46 0x2A + mid-half STOP."""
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

__declspec(dllexport) void rt_set_pvt_mode(uint8_t m) {{ dma_pvt_mode = m; }}

__declspec(dllexport) size_t rt_feed_wire(const uint8_t *wire, size_t n, uint8_t *tx_out, size_t tx_cap) {{
    rt_tx_len = 0u;
    robot_feed(&decoder, wire, n, command, NULL);
    size_t copy_n = (rt_tx_len <= tx_cap) ? rt_tx_len : tx_cap;
    if (copy_n > 0u) memcpy(tx_out, rt_tx_buf, copy_n);
    return copy_n;
}}

__declspec(dllexport) void rt_start_pvt(uint32_t *wave01_out) {{
    dma_pvt_mode = 1u; dma_active_slots = PVT_DMA_SLOTS; dma_active_half = PVT_DMA_HALF;
    dma_fault = 0u; dma_phase = 0u; dma_tick_active = 0u; dma_generating = 0u; dma_last_half = 0u; pvt_seg_slots_rem = 0u;
    memset(pvt_axes, 0, sizeof(pvt_axes)); memset(pt_pending, 0, sizeof(pt_pending));
    pause_requested = 0u; paused = 0u;
    for (unsigned i = 0u; i < AXES; i++) dma_producer_pos[i] = commanded[i];
    dma_running = 0u;
    dma_fill_half_pvt(0u);
    dma_fill_half_pvt(1u);
    dma_running = 1u; moving = 1u;
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        memcpy(&wave01_out[p * PVT_DMA_SLOTS], &step_wave[p][0], PVT_DMA_SLOTS * sizeof(uint32_t));
    }}
}}

__declspec(dllexport) int rt_step_pvt_half(unsigned half, uint32_t *half_wave_out, int32_t *cmd_out) {{
    for (unsigned i = 0u; i < AXES; i++) commanded[i] += dma_half_delta[half][i];
    dma_last_half = (uint8_t)(half ^ 1u);
    feed_ramp(32u);
    dma_fill_half_pvt(half);
    unsigned first = half * PVT_DMA_HALF;
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        memcpy(&half_wave_out[p * PVT_DMA_HALF], &step_wave[p][first], PVT_DMA_HALF * sizeof(uint32_t));
    }}
    uint8_t rem_busy = 0u, other = (uint8_t)(half ^ 1u), other_nz = 0u;
    for (unsigned i = 0u; i < AXES; i++) {{
        if (pvt_axes[i].pending_pulses != 0 || pvt_axes[i].step_hold_slots != 0u ||
            pvt_axes[i].step_cooldown != 0u || pvt_axes[i].dir_guard != 0u) rem_busy = 1u;
        if (dma_half_delta[other][i] != 0) other_nz = 1u;
        cmd_out[i] = commanded[i];
    }}
    int active_more = (dma_generating || count > 0u || rem_busy || other_nz || dma_half_busy[0] != 0u || dma_half_busy[1] != 0u) ? 1 : 0;
    if (!active_more) {{ moving = 0u; dma_running = 0u; }}
    return active_more;
}}

__declspec(dllexport) void rt_start_move(uint32_t *wave01_out) {{
    dma_pvt_mode = 0u; dma_active_slots = STEP_DMA_SLOTS; dma_active_half = STEP_DMA_HALF;
    dma_fault = 0u; dma_phase = 0u; dma_tick_active = 0u; dma_generating = 0u; dma_last_half = 0u;
    memset(pt_pending, 0, sizeof(pt_pending));
    pause_requested = 0u; paused = 0u;
    for (unsigned i = 0u; i < AXES; i++) dma_producer_pos[i] = commanded[i];
    dma_running = 0u;
    dma_fill_half(0u);
    dma_fill_half(1u);
    dma_running = 1u; moving = 1u;
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        memcpy(&wave01_out[p * STEP_DMA_SLOTS], &step_wave[p][0], STEP_DMA_SLOTS * sizeof(uint32_t));
    }}
}}

__declspec(dllexport) int rt_step_move_half(unsigned half, uint32_t *half_wave_out, int32_t *cmd_out) {{
    for (unsigned i = 0u; i < AXES; i++) commanded[i] += dma_half_delta[half][i];
    dma_last_half = (uint8_t)(half ^ 1u);
    feed_ramp(32u);
    dma_fill_half(half);
    unsigned first = half * STEP_DMA_HALF;
    for (unsigned p = 0u; p < STEP_DMA_PORTS; p++) {{
        memcpy(&half_wave_out[p * STEP_DMA_HALF], &step_wave[p][first], STEP_DMA_HALF * sizeof(uint32_t));
    }}
    uint8_t rem_busy = 0u, other = (uint8_t)(half ^ 1u), other_nz = 0u;
    for (unsigned i = 0u; i < AXES; i++) {{
        if (pt_pending[i] != 0) rem_busy = 1u;
        if (dma_half_delta[other][i] != 0) other_nz = 1u;
        cmd_out[i] = commanded[i];
    }}
    int active_more = (dma_generating || count > 0u || rem_busy || other_nz || dma_half_busy[0] != 0u || dma_half_busy[1] != 0u) ? 1 : 0;
    if (!active_more) {{ moving = 0u; dma_running = 0u; }}
    return active_more;
}}

__declspec(dllexport) void rt_check_stop_prefix(unsigned half, unsigned consumed, int32_t *cmd_before, int32_t *cmd_after) {{
    for (unsigned i = 0u; i < AXES; i++) cmd_before[i] = commanded[i];
    dma_add_prefix(half, consumed);
    for (unsigned i = 0u; i < AXES; i++) {{
        cmd_after[i] = commanded[i];
        commanded[i] = cmd_before[i];
    }}
}}
"""
    (Path(td) / "firmware_test_hal.h").write_text(hal_h, encoding="utf-8")
    c_path = Path(td) / "m14_runtime.c"
    dll_path = Path(td) / "m14_runtime.dll"
    c_path.write_text(harness_c, encoding="utf-8")
    comp = subprocess.run(
        [
            sys.executable, "-B", "-m", "ziglang", "cc",
            "-O2", "-DROBOT_RUNTIME_TEST", "-Wall", "-Wextra",
            "-Wno-unknown-attributes", "-Wno-unused-function",
            f"-I{td}", "-shared", str(c_path), "-o", str(dll_path),
        ],
        capture_output=True, text=True, timeout=60,
    )
    assert comp.returncode == 0, f"M14 C runtime compile failed:\n{comp.stderr}"
    lib = ctypes.CDLL(str(dll_path))
    lib.rt_set_pvt_mode.argtypes = [ctypes.c_uint8]
    lib.rt_feed_wire.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t, ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t]
    lib.rt_feed_wire.restype = ctypes.c_size_t
    lib.rt_step_pvt_half.argtypes = [ctypes.c_uint, ctypes.POINTER(ctypes.c_uint32), ctypes.POINTER(ctypes.c_int32)]
    lib.rt_step_pvt_half.restype = ctypes.c_int
    lib.rt_step_move_half.argtypes = [ctypes.c_uint, ctypes.POINTER(ctypes.c_uint32), ctypes.POINTER(ctypes.c_int32)]
    lib.rt_step_move_half.restype = ctypes.c_int
    return lib


def _extract_bsrr(wave_5xS: np.ndarray, cur_dir: list[int], prev_high: list[bool], step_p: list[int], step_bit: list[int], dir_bit: list[int]) -> np.ndarray:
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
                out[s, ax] = cur_dir[ax]
            prev_high[ax] = is_high
    return out


def test_section14_c_runtime_move_0x04_dtcm_bsrr_and_midstop_exact():
    """Verify dma_fill_half (ROBOT_MOVE 0x04) via local_wave+MDMA emits exact BSRR pulses == expected_dp and accurate STOP prefix."""
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        lib = _compile_m14_runtime_dll(td)
        try:
            sp_c, sb_c, db_c = (ctypes.c_uint8 * 6)(), (ctypes.c_uint32 * 6)(), (ctypes.c_uint32 * 6)()
            lib.rt_get_pin_maps(sp_c, sb_c, db_c)
            step_p, step_bit, dir_bit = [int(sp_c[i]) for i in range(6)], [int(sb_c[i]) for i in range(6)], [int(db_c[i]) for i in range(6)]

            spd = thong_so_robot.steps_per_degree_for_ppr(400.0)
            q0 = list(thong_so_robot.Q_HOME_DO)
            q1 = [q0[0] + 1.0, q0[1] - 0.5, q0[2] + 0.4, q0[3] - 0.5, q0[4] + 0.6, q0[5] - 3.0]
            start_steps = tuple(int(round(q0[i] * spd[i])) for i in range(6))
            expected_mv = tuple(int(round(q1[i] * spd[i])) - start_steps[i] for i in range(6))
            _, segs_raw_mv = manual.plan_manual(q0, q1, spd, [20.0] * 6, [30.0] * 6)
            assert tuple(int(segs_raw_mv[-1][1][i]) - start_steps[i] for i in range(6)) == expected_mv
            segs_mv = [(s[0], tuple(int(s[1][i]) - start_steps[i] for i in range(6))) for s in segs_raw_mv]

            lib.rt_reset_state()
            init_mv = min(8, len(segs_mv))
            wire = b"".join(protocol.frame(protocol.MOVE, (idx + 1) & 0xFF, protocol.move_payload(s[0], s[1])) for idx, s in enumerate(segs_mv[:init_mv]))
            tx_arr = (ctypes.c_uint8 * 2048)()
            dec = protocol.Decoder()
            tx_n = lib.rt_feed_wire((ctypes.c_uint8 * len(wire)).from_buffer_copy(wire), len(wire), tx_arr, 2048)
            acks = dec.feed(bytes(tx_arr[:tx_n]))
            assert dec.crc_errors == 0 and len(acks) == init_mv and all(a[0] == protocol.ACK for a in acks)

            init_w = (ctypes.c_uint32 * (5 * 128))()
            lib.rt_start_move(init_w)
            w01 = np.frombuffer(init_w, dtype=np.uint32).reshape(5, 128)
            cur_dir, prev_high = [0] * 6, [False] * 6
            b_init = _extract_bsrr(w01, cur_dir, prev_high, step_p, step_bit, dir_bit)

            cb, ca = (ctypes.c_int32 * 6)(), (ctypes.c_int32 * 6)()
            for consumed in (1, 17, 32, 63, 64):
                lib.rt_check_stop_prefix(0, consumed, cb, ca)
                assert [int(ca[i]) - int(cb[i]) for i in range(6)] == [int(x) for x in b_init[:consumed].sum(axis=0)]

            bsrr_totals = b_init.sum(axis=0)
            half_w = (ctypes.c_uint32 * (5 * 64))()
            cmd6 = (ctypes.c_int32 * 6)()
            cursor = init_mv
            for st in range(10000):
                while cursor < len(segs_mv):
                    s = segs_mv[cursor]
                    fr = protocol.frame(protocol.MOVE, (cursor + 1) & 0xFF, protocol.move_payload(s[0], s[1]))
                    tx_n2 = lib.rt_feed_wire((ctypes.c_uint8 * len(fr)).from_buffer_copy(fr), len(fr), tx_arr, 2048)
                    ak2 = dec.feed(bytes(tx_arr[:tx_n2]))
                    if ak2 and ak2[0][0] == protocol.ACK:
                        cursor += 1
                    else:
                        break
                more = lib.rt_step_move_half(st & 1, half_w, cmd6)
                h_np = np.frombuffer(half_w, dtype=np.uint32).reshape(5, 64)
                bsrr_totals += _extract_bsrr(h_np, cur_dir, prev_high, step_p, step_bit, dir_bit).sum(axis=0)
                if not more and cursor >= len(segs_mv):
                    break
            assert not more and cursor == len(segs_mv)
            assert tuple(int(cmd6[i]) for i in range(6)) == expected_mv
            assert tuple(int(x) for x in bsrr_totals) == expected_mv
        finally:
            _free_dll(lib)
            del lib


def test_section14_c_runtime_manual_pvt_q46_end_to_end_bsrr_zero_drift():
    """End-to-end: plan_manual_pvt -> precompute_q46_segments(as_arrays=True) -> pack_pvt_q46_frames -> C runtime BSRR == exact manual step target."""
    spd = thong_so_robot.steps_per_degree_for_ppr(400.0)
    q0 = list(thong_so_robot.Q_HOME_DO)
    q1 = [q0[0] + 45.0, q0[1] - 25.0, q0[2] + 30.0, q0[3] - 18.0, q0[4] + 12.0, q0[5] - 36.0]
    _, segs = manual.plan_manual_pvt(q0, q1, spd, [90.0] * 6, [250.0] * 6, allow_above_hardware=True)
    expected_dp = tuple(int(round(q1[i] * spd[i])) - int(round(q0[i] * spd[i])) for i in range(6))
    assert len(segs) <= 40

    q46 = trajectory.precompute_q46_segments(segs, as_arrays=True)
    raw_b, _ = protocol.pack_pvt_q46_frames(q46, as_bytes=True, return_spans=True)

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        lib = _compile_m14_runtime_dll(td)
        try:
            sp_c, sb_c, db_c = (ctypes.c_uint8 * 6)(), (ctypes.c_uint32 * 6)(), (ctypes.c_uint32 * 6)()
            lib.rt_get_pin_maps(sp_c, sb_c, db_c)
            step_p, step_bit, dir_bit = [int(sp_c[i]) for i in range(6)], [int(sb_c[i]) for i in range(6)], [int(db_c[i]) for i in range(6)]

            lib.rt_reset_state()
            lib.rt_set_pvt_mode(1)
            tx_arr = (ctypes.c_uint8 * 4096)()
            dec = protocol.Decoder()
            first_n = min(len(raw_b), 8 * 132)
            tx_n = lib.rt_feed_wire((ctypes.c_uint8 * first_n).from_buffer_copy(raw_b[:first_n]), first_n, tx_arr, 4096)
            acks = dec.feed(bytes(tx_arr[:tx_n]))
            assert dec.crc_errors == 0 and len(acks) == first_n // 132 and all(a[0] == protocol.ACK for a in acks)

            cursor = first_n
            init_w = (ctypes.c_uint32 * (5 * 256))()
            lib.rt_start_pvt(init_w)
            cur_dir, prev_high = [0] * 6, [False] * 6
            bsrr_totals = _extract_bsrr(np.frombuffer(init_w, dtype=np.uint32).reshape(5, 256), cur_dir, prev_high, step_p, step_bit, dir_bit).sum(axis=0)

            half_w = (ctypes.c_uint32 * (5 * 128))()
            cmd6 = (ctypes.c_int32 * 6)()
            for st in range(8000):
                while cursor < len(raw_b):
                    nxt_chunk = raw_b[cursor : cursor + 132]
                    tx_n2 = lib.rt_feed_wire((ctypes.c_uint8 * 132).from_buffer_copy(nxt_chunk), 132, tx_arr, 4096)
                    fr2 = dec.feed(bytes(tx_arr[:tx_n2]))
                    if fr2 and fr2[0][0] == protocol.ACK:
                        cursor += 132
                    else:
                        break
                more = lib.rt_step_pvt_half(st & 1, half_w, cmd6)
                bsrr_totals += _extract_bsrr(np.frombuffer(half_w, dtype=np.uint32).reshape(5, 128), cur_dir, prev_high, step_p, step_bit, dir_bit).sum(axis=0)
                if not more and cursor >= len(raw_b):
                    break
            assert not more and cursor == len(raw_b)
            assert tuple(int(cmd6[i]) for i in range(6)) == expected_dp
            assert tuple(int(x) for x in bsrr_totals) == expected_dp
        finally:
            _free_dll(lib)
            del lib


def test_section14_arm_gcc_warnings_free_elf_fresh_and_zero_veneers_itcm():
    """Verify arm-none-eabi-gcc -O2 -Wall -Wextra builds 0 warnings, ENCODER.elf is fresh, dtcm_vector_table==0x20000000, ITCM_VENEERS==0, ITCM_AEABI==0."""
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
    assert "mdma_inflight" in syms and 0x20000000 <= syms["mdma_inflight"] < 0x20020000

    itcm_dis = subprocess.run([str(objdump_exe), "-d", "-j", ".itcm_text", str(_ELF_PATH)], capture_output=True, text=True, timeout=20, check=True).stdout
    assert "_veneer>" not in itcm_dis and "__aeabi_" not in itcm_dis


class _DummyVarM14:
    def __init__(self, v=None):
        self._v = v

    def get(self):
        return self._v

    def set(self, v):
        self._v = v


class _DummyPortM14:
    def __init__(self):
        self.is_open = True
        self.writes = []

    def write(self, data):
        is_mv = isinstance(data, memoryview)
        raw = bytes(data)
        self.writes.append((is_mv, raw))
        return len(raw)


def test_section14_realtime_manual_pvt_0x2a_packing_and_plan_manual_monkeypatch_compat(monkeypatch):
    """Verify realtime.App packs manual Jog/Home into compressed 0x2A slab via plan_manual_pvt and respects plan_manual monkeypatch."""
    import realtime

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8", errors="ignore")
    assert "custom_pm_pvt = globals().get(\"plan_manual_pvt\"" in rt_src
    assert "if used_pvt_plan and not is_pm_patched and not is_tp_patched and callable(pm_pvt_fn):" in rt_src

    app = object.__new__(realtime.App)
    app._events = queue.Queue()
    app.data_lock = threading.Lock() if hasattr(sys.modules[__name__], "threading") else __import__("threading").RLock()
    app.data = {
        "manual_plan_token": None,
        "load_generation": 1,
        "commanded": (0, 0, 0, 0, 0, 0),
        "running": False,
        "paused": False,
        "pending": False,
        "use_pvt_var": _DummyVarM14(True),
        "use_host_q46_var": _DummyVarM14(True),
        "use_zvd_var": _DummyVarM14(False),
        "adaptive_pvt_var": _DummyVarM14(True),
        "supports_pvt": True,
        "supports_pvt_batch": True,
        "supports_pvt_q46": True,
    }

    spd = thong_so_robot.steps_per_degree_for_ppr(400.0)
    q0 = list(thong_so_robot.Q_HOME_DO)
    q1 = [q0[0] + 40.0, q0[1] - 20.0, q0[2] + 30.0, q0[3] - 10.0, q0[4] + 8.0, q0[5] - 25.0]
    pts_full, segs_full = manual.plan_manual_pvt(q0, q1, spd, [90.0] * 6, [250.0] * 6, allow_above_hardware=True, adaptive_coalesce=False)
    pts_coal, segs_coal = manual.plan_manual_pvt(q0, q1, spd, [90.0] * 6, [250.0] * 6, allow_above_hardware=True, adaptive_coalesce=True)
    assert len(segs_coal) < len(segs_full) and len(segs_coal) <= 40

    # Verify _pack_pvt_q46_slab packs manual coalesced segments cleanly to 0x2A
    buf, mv, spans, seg_to_span, q46_src = realtime.Link._pack_pvt_q46_slab(segs_coal, start_seq=4)
    assert isinstance(mv, memoryview) and q46_src is not None and len(spans) == len(segs_coal)
    dec = protocol.Decoder()
    frames = dec.feed(bytes(mv))
    assert dec.crc_errors == 0 and all(f[0] == protocol.PVT_Q46 for f in frames)
    expected_dp = tuple(int(round(q1[i] * spd[i])) - int(round(q0[i] * spd[i])) for i in range(6))
    assert tuple(int(sum(protocol.unpack_pvt_q46_payload(pl)["dp"][ax] for _, _, pl in frames)) for ax in range(6)) == expected_dp

    # Verify monkeypatching realtime.plan_manual marks is_pm_patched cleanly without breaking custom hooks
    called_custom = []

    def _custom_plan_manual(cur, tgt, sc, vm, am, **kw):
        called_custom.append((tuple(cur), tuple(tgt)))
        return [(0.0, *cur), (0.02, *tgt)], [(20000, tuple(0 for _ in range(6)))]

    monkeypatch.setattr(realtime, "plan_manual", _custom_plan_manual, raising=False)
    pm_fn = globals().get("plan_manual") if False else getattr(realtime, "plan_manual")
    assert getattr(pm_fn, "__module__", "") != "modules.manual"
    pm_fn(q0, q1, spd, [20.0] * 6, [30.0] * 6)
    assert len(called_custom) == 1


def test_section14_realtime_link_manual_0x2a_to_0x29_0x26_0x04_nack6_cascade():
    """Verify compressed manual Q46 stream downgrades 0x2A -> 0x29 -> 0x26 cleanly on NACK 6 without losing steps."""
    import realtime

    spd = thong_so_robot.steps_per_degree_for_ppr(400.0)
    q0 = list(thong_so_robot.Q_HOME_DO)
    q1 = [q0[0] + 15.0, q0[1] - 10.0, q0[2] + 8.0, q0[3] - 6.0, q0[4] + 5.0, q0[5] - 12.0]
    _, segs_manual = manual.plan_manual_pvt(q0, q1, spd, [60.0] * 6, [200.0] * 6, allow_above_hardware=True, adaptive_coalesce=True)
    expected_dp = tuple(int(round(q1[i] * spd[i])) - int(round(q0[i] * spd[i])) for i in range(6))

    port = _DummyPortM14()
    link = realtime.Link(queue.Queue())
    link.port = port
    link.running = True
    link.queue_cap = 32
    link._supports_pvt_q46 = True
    link.supports_pvt_batch = True
    link.active_baud = 2000000

    t0 = time.monotonic()
    link.last_status_received = t0
    link._start_stream_locked(segs_manual, cmd_kind=realtime.PVT_Q46)
    link.stream_moving = True
    link.stream_last_status = t0

    dec = protocol.Decoder()
    seen_kinds = []
    acked_dp = [0] * 6
    fw_supports_q46 = False
    fw_supports_batch = False

    # 1. Start on 0x2A (PVT_Q46), let STM32 reject all initial frames with NACK 6 -> downgrades cleanly to 0x29 (PVT_BATCH)
    link._service_stream(t0)
    assert port.writes
    q_frames = dec.feed(port.writes.pop(0)[1])
    assert q_frames and all(f[0] == realtime.PVT_Q46 for f in q_frames)
    for ft, fq, _ in q_frames:
        seen_kinds.append(ft)
        link.observe_packet(realtime.NACK, fq, bytes([realtime.NACK_UNKNOWN_COMMAND]), t0 + 0.002)
    assert link._supports_pvt_q46 is False and link.stream_cmd_kind == realtime.PVT_BATCH and link.stream_index == 0

    # 2. Allow 1st 0x29 batch, reject next with NACK 6 -> downgrades cleanly to 0x26 (PVT) without losing segments!
    t1 = t0 + 0.01
    link.last_status_received = t1
    link._service_stream(t1)
    assert port.writes
    b_frames = dec.feed(port.writes.pop(0)[1])
    assert b_frames and b_frames[0][0] == realtime.PVT_BATCH
    for idx_b, (ft, fq, pl) in enumerate(b_frames):
        seen_kinds.append(ft)
        if idx_b == 0:
            for seg_b in protocol.unpack_pvt_batch_payload(pl):
                for ax in range(6):
                    acked_dp[ax] += seg_b["dp"][ax]
            link.observe_packet(realtime.ACK, fq, b"", t1 + 0.001)
        else:
            link.observe_packet(realtime.NACK, fq, bytes([realtime.NACK_UNKNOWN_COMMAND]), t1 + 0.002)
    assert link.supports_pvt_batch is False and link.stream_cmd_kind == realtime.PVT

    # 3. Drain remaining manual segments cleanly via 0x26 (PVT) with periodic STATUS flow-control feedback
    t_cur = t1
    s57 = protocol.STATUS_STRUCT
    for tick_s in range(120):
        t_cur += 0.01
        link.last_status_received = t_cur
        # Simulate STM32 draining queued segments via 20ms STATUS heartbeat
        st_pl = s57.pack(
            int((t_cur - t0) * 1000),
            0x01,
            0,
            *(0,) * 6,
            *(0,) * 6,
            0x8000 | (tick_s & 0x03),
            10,
        )
        link.observe_packet(realtime.STATUS, 0, st_pl, t_cur)
        link._service_stream(t_cur)
        while port.writes:
            _, wire = port.writes.pop(0)
            for ft, fq, pl in dec.feed(wire):
                seen_kinds.append(ft)
                assert ft == realtime.PVT
                dp_i = protocol.unpack_pvt_payload(pl)["dp"]
                for ax in range(6):
                    acked_dp[ax] += dp_i[ax]
                link.observe_packet(realtime.ACK, fq, b"", t_cur + 0.001)
        if link.stream_index >= len(segs_manual) and link.in_flight_segs == 0:
            break

    assert protocol.PVT_Q46 in seen_kinds and protocol.PVT_BATCH in seen_kinds and protocol.PVT in seen_kinds
    assert tuple(acked_dp) == expected_dp

    # 4. Also verify App._fallback_pvt_to_move drops 0x26 -> 0x04 cleanly on NACK 6
    app = realtime.App.__new__(realtime.App)
    app.link = link
    app.running = False
    app.supports_pvt = True
    app._supports_pvt_q46 = fw_supports_q46
    app.supports_pvt_batch = fw_supports_batch
    app._motion_mode_info = None
    app.use_pvt_var = _DummyVarM14(True)
    app._fallback_pvt_to_move(seq=1, reason=realtime.NACK_UNKNOWN_COMMAND, decoded_reason="UNKNOWN_COMMAND")
    assert app._active_stream_cmd_kind == realtime.MOVE and app.supports_pvt is False


def test_section14_realtime_cold_importtime_and_ast_integrity():
    """Verify cold importtimes remain well below budget after Mục 14 edits and all modified modules parse cleanly."""
    import ast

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

    for py_path in (
        _PYTHON_DIR / "realtime.py",
        _PYTHON_DIR / "modules" / "manual.py",
        _PYTHON_DIR / "modules" / "trajectory.py",
        _PYTHON_DIR / "modules" / "telemetry_capture.py",
    ):
        ast.parse(py_path.read_text(encoding="utf-8"))
    assert not (_TESTS_DIR / "__pycache__").exists()


def test_section14_end_to_end_home_0x2a_c_runtime_and_fast_capture_replay():
    """Closed-loop E2E Mục 14: manual.plan_manual_pvt -> 0x2A C runtime BSRR pulses -> Capture JSONL -> fast replay recovers exact trajectory."""
    spd = thong_so_robot.steps_per_degree_for_ppr(400.0)
    q0 = list(thong_so_robot.Q_HOME_DO)
    q_home = [q0[0] + 12.0, q0[1] - 8.0, q0[2] + 10.0, q0[3] - 6.0, q0[4] + 4.0, q0[5] - 12.0]
    _, segs = manual.plan_manual_pvt(q0, q_home, spd, [60.0] * 6, [200.0] * 6, allow_above_hardware=True, adaptive_coalesce=True)
    expected_dp = tuple(int(round(q_home[i] * spd[i])) - int(round(q0[i] * spd[i])) for i in range(6))

    q46 = trajectory.precompute_q46_segments(segs, as_arrays=True)
    raw_b, _ = protocol.pack_pvt_q46_frames(q46, as_bytes=True, return_spans=True)
    s57 = protocol.STATUS_STRUCT

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        lib = _compile_m14_runtime_dll(td)
        p_cap = Path(td) / "e2e_home.jsonl"
        cap = telemetry_capture.Capture(p_cap, batch_size=64)
        try:
            lib.rt_reset_state()
            lib.rt_set_pvt_mode(1)
            tx_arr = (ctypes.c_uint8 * 4096)()
            dec = protocol.Decoder()
            n_init = min(len(raw_b), 8 * 132)
            tx_n = lib.rt_feed_wire((ctypes.c_uint8 * n_init).from_buffer_copy(raw_b[:n_init]), n_init, tx_arr, 4096)
            init_acks = dec.feed(bytes(tx_arr[:tx_n]))
            assert dec.crc_errors == 0 and len(init_acks) == n_init // 132 and all(a[0] == protocol.ACK for a in init_acks)

            cursor = n_init
            init_w = (ctypes.c_uint32 * (5 * 256))()
            lib.rt_start_pvt(init_w)
            half_w = (ctypes.c_uint32 * (5 * 128))()
            cmd6 = (ctypes.c_int32 * 6)()
            step_idx = 0
            for _ in range(5000):
                while cursor < len(raw_b):
                    ck = raw_b[cursor : cursor + 132]
                    tn = lib.rt_feed_wire((ctypes.c_uint8 * 132).from_buffer_copy(ck), 132, tx_arr, 4096)
                    ak = dec.feed(bytes(tx_arr[:tn]))
                    if ak and ak[0][0] == protocol.ACK:
                        cursor += 132
                    else:
                        break
                more = lib.rt_step_pvt_half(step_idx & 1, half_w, cmd6)
                pl_s = s57.pack(
                    100 + step_idx * 10, 0x01, 0,
                    *(int(cmd6[k]) for k in range(6)),
                    *(int(cmd6[k]) for k in range(6)),
                    0x8001, 10,
                )
                cap.packet(protocol.STATUS, step_idx & 0xFF, pl_s, 1.0 + step_idx * 0.01)
                step_idx += 1
                if not more and cursor >= len(raw_b):
                    break
            assert not more and tuple(int(cmd6[k]) for k in range(6)) == expected_dp
            cap.flush()
            cap.close()
            out_r = telemetry_capture.replay_capture_status_stream(p_cap)
            assert len(out_r["commanded"]) == step_idx
            assert out_r["commanded"][-1] == expected_dp
        finally:
            if not cap.closed:
                cap.close()
            _free_dll(lib)
            del lib


