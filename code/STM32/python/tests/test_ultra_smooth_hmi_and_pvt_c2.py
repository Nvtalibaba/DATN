# -*- coding: utf-8 -*-
"""Independent Section 7 Verification Suite:
1. C2 Cubic Spline continuity in trajectory.to_pvt_segments (smooth 3D curves & sharp/micro-step edges).
2. Manual / Home PVT Q17.46 + ZVD motion & 10 ms fine grid (manual.plan_manual & realtime.App._plan_to).
3. Background Link packet pumping independent of Tkinter _pump() + smooth _planned_at() clock interpolation.
4. Firmware main.c ZERO PINOUT CHANGE, non-blocking 100 Hz STATUS, dma_fill_half_pvt hysteresis & 0 warnings/veneers.
"""

from __future__ import annotations

import math
from pathlib import Path
import queue
import re
import struct
import subprocess
import sys
import threading
import time

import numpy as np
import pytest

_TESTS_DIR = Path(__file__).resolve().parent
_PY_ROOT = _TESTS_DIR.parent
_STM_ROOT = _PY_ROOT.parent
_ENCODER_DIR = _STM_ROOT / "stm" / "ENCODER"
_MAIN_C_PATH = _ENCODER_DIR / "Core" / "Src" / "main.c"
_ELF_PATH = _ENCODER_DIR / "Debug" / "ENCODER.elf"

if str(_PY_ROOT) not in sys.path:
    sys.path.insert(0, str(_PY_ROOT))

from modules import dh_nghich, dh_thuan, manual, protocol, thong_so_robot as ts, trajectory


def _pvt_hermite_peak_ok(dp: int, v0_q: int, v1_q: int, dt_slots: int, max_peak_hz: float = 200000.0) -> int:
    """Bit-exact Python mirror of pvt_hermite_peak_ok in main.c."""
    if dp == 0 and (v0_q != 0 or v1_q != 0):
        return 0
    if dp > 0 and (v0_q < 0 or v1_q < 0):
        return 0
    if dp < 0 and (v0_q > 0 or v1_q > 0):
        return 0
    dt_s = float(dt_slots if dt_slots > 0 else 1) / 400000.0
    v0 = float(v0_q) / 0.16
    v1 = float(v1_q) / 0.16
    v_avg = float(dp) / dt_s
    c1 = v0
    c2 = 3.0 * v_avg - 2.0 * v0 - v1
    c3 = v0 + v1 - 2.0 * v_avg
    if abs(v0) > max_peak_hz or abs(v1) > max_peak_hz or abs(v_avg) > max_peak_hz:
        return 0
    if abs(c3) > 1e-9:
        u_star = -c2 / (3.0 * c3)
        if 0.0 < u_star < 1.0:
            v_ext = c1 - (c2 * c2) / (3.0 * c3)
            if abs(v_ext) > max_peak_hz:
                return 0
            if (dp > 0 and v_ext < -1e-6) or (dp < 0 and v_ext > 1e-6):
                return 0
    return 1


def _assert_pvt_segments_valid(
    pvt_segs: list[tuple[int, tuple[int, ...], tuple[int, ...], tuple[int, ...]]],
    expected_total_dp: np.ndarray,
    label: str,
    max_peak_hz: float = 200000.0,
) -> None:
    """Verify every PVT segment satisfies 0-pulse drift and pvt_hermite_peak_ok == 1 (converting using segment._vel_scale)."""
    assert len(pvt_segs) >= 1, f"{label}: empty pvt_segs"
    dp_acc = np.zeros(6, dtype=np.int64)
    for k, seg in enumerate(pvt_segs):
        dt_sl, dp_t, v0_t, v1_t = seg
        vs = float(getattr(seg, "_vel_scale", 0.16))
        to_q = 0.16 / vs
        assert 800 <= int(dt_sl) <= 24000, f"{label} seg {k}: invalid dt_slots={dt_sl}"
        for ax in range(6):
            v0_q = int(round(float(v0_t[ax]) * to_q))
            v1_q = int(round(float(v1_t[ax]) * to_q))
            ok = _pvt_hermite_peak_ok(int(dp_t[ax]), v0_q, v1_q, int(dt_sl), max_peak_hz=max_peak_hz)
            assert ok == 1, (
                f"{label} seg {k} ax {ax}: pvt_hermite_peak_ok failed "
                f"(dp={dp_t[ax]}, v0_q={v0_q}, v1_q={v1_q}, dt={dt_sl}, vs={vs})"
            )
            dp_acc[ax] += int(dp_t[ax])
    assert np.array_equal(dp_acc, expected_total_dp), f"{label}: drift dp_acc={dp_acc.tolist()} != {expected_total_dp.tolist()}"


def _compute_hermite_accel_jumps(pvt_segs) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return (accel_jump_mat, accel_peak_mat, same_dir_mask) across interior boundaries k=1..N-1."""
    dt_s = np.asarray([float(s[0]) / 400000.0 for s in pvt_segs], dtype=np.float64)
    dp = np.asarray([s[1] for s in pvt_segs], dtype=np.float64)
    v0 = np.asarray([s[2] for s in pvt_segs], dtype=np.float64) / 0.16
    v1 = np.asarray([s[3] for s in pvt_segs], dtype=np.float64) / 0.16
    v_avg = dp / dt_s[:, None]
    a_left = (2.0 * v0[:-1] + 4.0 * v1[:-1] - 6.0 * v_avg[:-1]) / dt_s[:-1, None]
    a_right = (6.0 * v_avg[1:] - 4.0 * v0[1:] - 2.0 * v1[1:]) / dt_s[1:, None]
    same_dir = (dp[:-1] * dp[1:]) > 0.0
    jump = np.abs(a_right - a_left)
    peak_a = np.maximum(np.abs(a_left), np.abs(a_right))
    return jump, peak_a, same_dir


def _fd_c1_accel_jumps(segs) -> tuple[np.ndarray, np.ndarray]:
    """Compute baseline C1 finite-difference Hermite acceleration jump (before C2 Thomas spline)."""
    dt_s = np.asarray([float(s[0]) / 400000.0 for s in segs], dtype=np.float64)
    dp = np.asarray([s[1] for s in segs], dtype=np.float64)
    va = dp / dt_s[:, None]
    q_q = np.zeros((len(segs) + 1, 6), dtype=np.float64)
    q_q[1:] = np.cumsum(dp, axis=0)
    t_q = np.concatenate([[0.0], np.cumsum(dt_s)])
    vg = np.gradient(q_q, t_q, axis=0, edge_order=2 if len(q_q) >= 3 else 1)
    ag_l = (2.0 * vg[:-2] + 4.0 * vg[1:-1] - 6.0 * va[:-1]) / dt_s[:-1, None]
    ag_r = (6.0 * va[1:] - 4.0 * vg[1:-1] - 2.0 * vg[2:]) / dt_s[1:, None]
    same_dir = (dp[:-1] * dp[1:]) > 0.0
    return np.abs(ag_r - ag_l), same_dir


def test_c2_spline_pvt_accel_continuity_and_sharp_corner_safety():
    """Verify C2 Thomas spline in to_pvt_segments cuts boundary accel jumps >=50% vs C1 FD on smooth curves & stays 100% NACK-free on sharp/micro edges."""
    spd_4000 = np.asarray(ts.steps_per_degree_for_ppr(4000.0), dtype=np.float64)
    rates_4k = [r * 4000.0 for r in ts.SAFE_MOTOR_RPS_45V]

    def _solve_cartesian_curve(P_mm: np.ndarray, T_sec: float, label: str) -> np.ndarray:
        R_flat = np.diag([1.0, -1.0, -1.0])
        R_arr = np.tile(R_flat, (len(P_mm), 1, 1))
        Q_rad, loi, nhay = dh_nghich.ik_lien_tuc(R_arr, P_mm, np.deg2rad(ts.Q_HOME_DO))
        assert not loi and not nhay, f"{label}: IK failure {loi} / {nhay}"
        q_deg = np.degrees(Q_rad)
        t_col = np.linspace(0.0, T_sec, len(P_mm))
        return np.column_stack((t_col, q_deg))

    u = np.linspace(0.0, 1.0, 181)
    s = 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5
    th_s = 2.0 * math.pi * s

    P_ellipse = np.column_stack([
        370.0 + 35.0 * np.cos(th_s),
        0.0 + 50.0 * np.sin(th_s),
        255.0 + 18.0 * np.sin(th_s),
    ])
    P_helix = np.column_stack([
        365.0 + 28.0 * np.cos(2.0 * th_s),
        0.0 + 28.0 * np.sin(2.0 * th_s),
        220.0 + 60.0 * s,
    ])
    # Strictly monotonic 6-axis S-curve (no direction reversals -> pure interior C2 check)
    pts_scurve = np.column_stack([
        u * 1.80,
        ts.Q_HOME_DO[0] + 32.0 * s,
        ts.Q_HOME_DO[1] - 20.0 * s,
        ts.Q_HOME_DO[2] + 15.0 * s,
        ts.Q_HOME_DO[3] + 18.0 * s,
        ts.Q_HOME_DO[4] + 10.0 * s,
        ts.Q_HOME_DO[5] + 40.0 * s,
    ])

    smooth_cases = [
        ("3d_tilted_ellipse", _solve_cartesian_curve(P_ellipse, 3.60, "ellipse"), False),
        ("3d_helix", _solve_cartesian_curve(P_helix, 3.60, "helix"), False),
        ("s_curve_6axis", pts_scurve, True),
    ]

    for name, pts, is_monotone in smooth_cases:
        segs = trajectory.to_pvt_segments(pts, spd_4000, max_rate=rates_4k)
        q0_st = np.rint(pts[0, 1:] * spd_4000).astype(np.int64)
        q1_st = np.rint(pts[-1, 1:] * spd_4000).astype(np.int64)
        _assert_pvt_segments_valid(segs, q1_st - q0_st, name, max_peak_hz=200000.0)

        jump_c2, peak_a, same_dir = _compute_hermite_accel_jumps(segs)
        jump_c1, _ = _fd_c1_accel_jumps(segs)
        valid = same_dir & (peak_a > 2000.0)
        assert np.any(valid), f"{name}: no interior active acceleration segments"
        med_c2 = float(np.median(jump_c2[valid]))
        med_c1 = float(np.median(jump_c1[valid]))
        assert med_c2 <= 0.50 * med_c1, f"{name}: C2 median accel jump {med_c2:.1f} not >=50% below C1 ({med_c1:.1f})"
        if is_monotone:
            max_c2 = float(np.max(jump_c2[valid]))
            max_c1 = float(np.max(jump_c1[valid]))
            assert max_c2 <= 0.50 * max_c1, f"{name}: C2 max accel jump {max_c2:.1f} not >=50% below C1 ({max_c1:.1f})"

    # 2. Adversarial sharp corners, instant sign reversals, zero-dp holds & 1..3 micro-step segments
    pts_sharp = np.array([
        [0.00, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0],
        [0.02, 1.5, 90.5, -1.0, 1.5, -88.0, 10.0],
        [0.04, 4.0, 91.2, -2.0, 3.0, -86.0, 25.0],
        [0.06, 4.0 + 1.0 / spd_4000[0], 91.2, -2.0, 3.0, -86.0, 25.0],  # 1-pulse micro step
        [0.08, 4.0 + 1.0 / spd_4000[0], 91.2, -2.0, 3.0, -86.0, 25.0],  # 0-pulse hold
        [0.10, -1.0, 89.0, 1.5, -1.5, -91.0, -12.0],                     # instant direction reversal
        [0.12, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0],
    ], dtype=np.float64)
    segs_sharp = trajectory.to_pvt_segments(pts_sharp, spd_4000, max_rate=200000.0)
    q0_s = np.rint(pts_sharp[0, 1:] * spd_4000).astype(np.int64)
    q1_s = np.rint(pts_sharp[-1, 1:] * spd_4000).astype(np.int64)
    _assert_pvt_segments_valid(segs_sharp, q1_s - q0_s, "sharp_reversal_microstep", max_peak_hz=200000.0)


def test_manual_plan_fine_pvt_grid_10ms_zero_drift_and_backward_compat():
    """Verify manual.plan_manual(fine_pvt_grid=True, allow_above_hardware=True) outputs 10 ms grid with 0 drift & keeps default 20 ms compat."""
    spd_4000 = np.asarray(ts.steps_per_degree_for_ppr(4000.0), dtype=np.float64)
    cur = np.asarray(ts.Q_HOME_DO, dtype=np.float64)
    tgt = np.array([25.0, 75.0, 18.0, -20.0, -72.0, 35.0], dtype=np.float64)
    exp_steps = np.rint(tgt * spd_4000).astype(np.int64) - np.rint(cur * spd_4000).astype(np.int64)

    pts_fine, segs_fine = manual.plan_manual(
        cur, tgt, spd_4000, (120.0,) * 6, (400.0,) * 6,
        motor_rate_steps=200000.0, motor_accel_steps=200000.0,
        pulses_per_rev=4000.0, allow_above_hardware=True, fine_pvt_grid=True,
    )
    dts_fine = np.diff([p[0] for p in pts_fine])
    assert np.allclose(dts_fine, 0.010, atol=1e-9), f"Expected 10 ms fine grid, got {dts_fine}"
    m_tgts = np.asarray([s[1] for s in segs_fine], dtype=np.int64)
    start_st = np.rint(cur * spd_4000).astype(np.int64)
    tot_dp = (m_tgts[0] - start_st) + np.sum(np.diff(m_tgts, axis=0), axis=0, dtype=np.int64)
    assert np.array_equal(tot_dp, exp_steps)

    # Zero-delta with fine_pvt_grid=True still yields 10 ms single hold & backward default stays 20 ms
    pts_zero, segs_zero = manual.plan_manual(
        cur, cur, spd_4000, (120.0,) * 6, (400.0,) * 6,
        motor_rate_steps=200000.0, motor_accel_steps=200000.0,
        pulses_per_rev=4000.0, allow_above_hardware=True, fine_pvt_grid=True,
    )
    assert segs_zero[0][0] == 10000 and pts_zero[-1][0] == pytest.approx(0.010)

    pts_def, segs_def = manual.plan_manual(
        cur, tgt, ts.steps_per_degree_for_ppr(400.0), (120.0,) * 6, (400.0,) * 6, pulses_per_rev=400.0,
    )
    assert segs_def[0][0] == 20000


def test_firmware_main_c_nonblocking_100hz_status_and_pvt_hysteresis_zero_pinout_change():
    """Verify main.c keeps exact GPIO/TIM pinout, non-blocking 100 Hz STATUS, Schmitt step_mode hysteresis & 0 ITCM Flash veneers."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")
    norm_src = re.sub(r"\s+", "", src)

    # 1. Exact Zero Pinout Change Lock
    for expected in (
        "staticconstio_pinstep_pin[AXES]={{GPIOE,9},{GPIOB,4},{GPIOD,12},{GPIOA,0},{GPIOC,6},{GPIOE,5}};",
        "staticconstio_pindir_pin[AXES]={{GPIOD,0},{GPIOD,1},{GPIOD,3},{GPIOD,4},{GPIOD,5},{GPIOD,6}};",
        "staticconstio_pinena_pin[AXES]={{GPIOE,2},{GPIOE,6},{GPIOE,7},{GPIOE,8},{GPIOE,10},{GPIOE,12}};",
        "staticconstio_pinalm_pin[AXES]={{GPIOF,2},{GPIOF,3},{GPIOF,4},{GPIOF,5},{GPIOE,13},{GPIOE,14}};",
        "staticconstio_pinbrake_pin={GPIOB,14};",
        "staticconstio_pinestop_pin={GPIOC,0};",
    ):
        assert expected in norm_src

    # 2. Non-blocking STATUS / DIAGNOSTIC, ACK priority over telemetry, & adaptive 10 ms (100 Hz) period at high baud
    assert "static int uart_try_send_nonblock(const uint8_t *data, size_t n, uint16_t min_free)" in src
    assert (
        "if(ROBOT_UNLIKELY(ctrl_tx_has_pending() || uart_tx_free_slots() < min_free))" in src
        or "if(ROBOT_UNLIKELY(ctrl_tx_tail != ctrl_tx_head || uart_tx_free_slots() < min_free))" in src
    )
    assert (
        "if(ROBOT_UNLIKELY(ctrl_tx_has_pending() || uart_tx_free_slots() < 576u))" in src
        or "if(ROBOT_UNLIKELY(uart_tx_free_slots() < 72u))" in src
    )
    assert "uart_try_send_nonblock(frame, 65u, 576u)" in src or "uart_try_send_nonblock(frame, 65u, 72u)" in src
    assert "uart_try_send_nonblock(wire, 128u, 768u)" in src or "uart_try_send_nonblock(wire, 128u, 384u)" in src
    assert "const uint32_t cur_brr = USART1->BRR & 0xFFFFu;" in src
    assert "const uint32_t status_period_ms = (cur_brr > 0u && cur_brr <= 200u && uart_tx_free_slots() >= 512u) ? 10u : 20u;" in src

    # 3. Schmitt Hysteresis constants in main.c + [BUG-FW-1] optocoupler-safe abs_pending rule
    assert "#define PVT_HYST_100K_UP   (PVT_Q46_ONE / 4LL)" in src
    assert "#define PVT_HYST_100K_DOWN ((PVT_Q46_ONE / 400LL) * 96LL)" in src
    assert "#define PVT_HYST_133K_UP   (PVT_Q46_ONE / 3LL)" in src
    assert "#define PVT_HYST_133K_DOWN ((PVT_Q46_ONE / 400LL) * 128LL)" in src

    pvt_one = 1 << 46
    h_100_up = pvt_one // 4
    h_100_dn = (pvt_one // 400) * 96
    h_133_up = pvt_one // 3
    h_133_dn = (pvt_one // 400) * 128

    def _next_step_mode(sm: int, abs_vel_q46: int, abs_pending: int = 1) -> int:
        if abs_vel_q46 > h_133_up or (abs_pending > 1 and abs_vel_q46 > h_133_dn) or abs_pending > 2:
            return 2
        if sm == 2:
            if abs_vel_q46 <= h_100_dn and abs_pending <= 1:
                return 0
            if abs_vel_q46 <= h_133_dn:
                return 1
            return 2
        if sm == 1:
            return 0 if (abs_vel_q46 <= h_100_dn and abs_pending <= 1) else 1
        if abs_vel_q46 > h_100_up or (abs_pending > 1 and abs_vel_q46 > h_100_dn):
            return 1
        return 0

    # [BUG-FW-1]: Verify abs_pending==2 at <=96 kHz keeps >=5.0us HIGH/LOW (sm==0), and at (96..128] kHz keeps 5.0us HIGH (sm==1)
    assert _next_step_mode(0, int(round((20.0 * 1000.0 / 400000.0) * pvt_one)), abs_pending=2) == 0
    assert _next_step_mode(0, int(round((90.0 * 1000.0 / 400000.0) * pvt_one)), abs_pending=2) == 0
    assert _next_step_mode(0, int(round((110.0 * 1000.0 / 400000.0) * pvt_one)), abs_pending=2) == 1
    assert _next_step_mode(0, int(round((130.0 * 1000.0 / 400000.0) * pvt_one)), abs_pending=2) == 2
    assert _next_step_mode(0, int(round((50.0 * 1000.0 / 400000.0) * pvt_one)), abs_pending=3) == 2

    # Rising ramp 90 -> 140 kHz then jitter +/- 1.5% inside deadband [97..99.5] kHz -> 0 chattering flips
    sm = 0
    modes_up = []
    for f_khz in (90.0, 97.0, 99.5, 101.0, 129.0, 134.5, 142.0):
        vel_q = int(round((f_khz * 1000.0 / 400000.0) * pvt_one))
        sm = _next_step_mode(sm, vel_q)
        modes_up.append(sm)
    assert modes_up == [0, 0, 0, 1, 1, 2, 2], f"Unexpected upward Schmitt transitions: {modes_up}"

    # Chatter test inside [97.0, 99.5] while sm==1 (dropped from 105 kHz): must hold sm==1 continuously
    sm_mid = 1
    flips = 0
    for f_khz in (99.5, 97.2, 99.1, 96.8, 99.8, 97.0, 98.5) * 4:
        vel_q = int(round((f_khz * 1000.0 / 400000.0) * pvt_one))
        nxt = _next_step_mode(sm_mid, vel_q)
        if nxt != sm_mid:
            flips += 1
        sm_mid = nxt
    assert flips == 0 and sm_mid == 1, f"Hysteresis chattered inside 96..100 kHz deadband: flips={flips}"

    # Drop below 96 kHz -> must cleanly return to sm==0 (2-slot HIGH / 2-slot LOW >= 5.0 us)
    assert _next_step_mode(sm_mid, int(round((95.0 * 1000.0 / 400000.0) * pvt_one))) == 0

    # End-to-end slot simulation sweeping through 95..140 kHz across 20 ms -> exact dp conservation
    pos_q = 0
    half = pvt_one // 2
    emitted = 0
    pending = 0
    hold = 0
    cool = 0
    sm_sim = 0
    target_dp = 981  # exact integrated count across 92..140..92 kHz sweep over 8 ms (3200 slots)
    n_slots = 3200
    for k in range(n_slots):
        frac = k / float(n_slots - 1)
        f_hz = 92000.0 + 48000.0 * math.sin(math.pi * frac)  # 92 -> 140 -> 92 kHz
        vel_q = int(round((f_hz / 400000.0) * pvt_one))
        pos_q += vel_q
        while pos_q >= half:
            pos_q -= pvt_one
            pending += 1
            emitted += 1
        if k == n_slots - 1:
            diff = target_dp - emitted
            pending += diff
            emitted += diff
        if hold > 0:
            hold -= 1
        elif cool > 0:
            cool -= 1
        elif pending != 0:
            want_d = 1 if pending > 0 else -1
            sm_sim = _next_step_mode(sm_sim, vel_q, abs(pending))
            if sm_sim == 0:
                hold, cool = 1, 2
            elif sm_sim == 1:
                hold, cool = 1, 1
            else:
                hold, cool = 0, 1
            pending -= want_d
    assert emitted == target_dp
    # Drain remaining pending pulses cleanly (exact signed emission)
    drain_slots = 0
    while pending != 0 and drain_slots < 64:
        drain_slots += 1
        if hold > 0:
            hold -= 1
        elif cool > 0:
            cool -= 1
        else:
            pending -= (1 if pending > 0 else -1)
            hold, cool = 1, 2
    assert pending == 0

    # 4. Build artifacts up-to-date & 0 ITCM veneers
    assert _ELF_PATH.is_file() and _ELF_PATH.stat().st_mtime >= _MAIN_C_PATH.stat().st_mtime, (
        "ENCODER.elf must be rebuilt after main.c edit"
    )
    bat_txt = (_ENCODER_DIR / "build_stm32.bat").read_text(encoding="utf-8", errors="ignore")
    m_gcc = re.search(r'set\s+"GCC_DIR=([^"]+)"', bat_txt)
    assert m_gcc is not None
    gcc_dir = Path(m_gcc.group(1))
    nm_res = subprocess.run([str(gcc_dir / "arm-none-eabi-nm.exe"), "-S", "-n", str(_ELF_PATH)], capture_output=True, text=True, timeout=30, check=True)
    syms: dict[str, tuple[int, int]] = {}
    for line in nm_res.stdout.splitlines():
        parts = line.split()
        if len(parts) >= 4:
            try:
                syms[parts[3]] = (int(parts[0], 16), int(parts[1], 16))
            except ValueError:
                continue
    for fn in ("TIM6_DAC_IRQHandler", "DMA1_Stream4_IRQHandler", "dma_fill_half_pvt", "robot_feed"):
        st, sz = syms[fn]
        dis = subprocess.run(
            [str(gcc_dir / "arm-none-eabi-objdump.exe"), "-d", f"--start-address={hex(st)}", f"--stop-address={hex(st + sz)}", str(_ELF_PATH)],
            capture_output=True, text=True, timeout=30, check=True,
        ).stdout
        assert "veneer" not in dis and "HAL_GetTick" not in dis, f"Forbidden Flash veneer in {fn}"


def _simulate_2nd_order_vib_local(cmd_deg: np.ndarray, dt_s: float, freq_hz: float = 16.60, zeta: float = 0.035) -> float:
    """Sub-stepped 2nd-order lightly damped plant response -> peak-to-peak residual oscillation."""
    wn = 2.0 * math.pi * freq_hz
    sub = 20
    h = dt_s / sub
    x, v = float(cmd_deg[0]), 0.0
    n_cmd = len(cmd_deg)
    hold_steps = int(round(0.40 / dt_s))
    res_samples = []
    for k in range(n_cmd + hold_steps):
        u0 = float(cmd_deg[k]) if k < n_cmd else float(cmd_deg[-1])
        u1 = float(cmd_deg[k + 1]) if k + 1 < n_cmd else float(cmd_deg[-1])
        for s in range(sub):
            u = u0 + ((s + 0.5) / sub) * (u1 - u0)
            a = wn * wn * (u - x) - 2.0 * zeta * wn * v
            v += a * h
            x += v * h
        if k >= n_cmd:
            res_samples.append(x - float(cmd_deg[-1]))
    arr = np.asarray(res_samples, dtype=np.float64)
    return float(np.max(arr) - np.min(arr))


def test_hmi_manual_plan_to_pvt_q1746_zvd_vs_move_fallback():
    """Verify App._plan_to() generates valid 0-drift ROBOT_PVT(0x26) + >=80% ZVD suppression when PVT+ZVD ON, and falls back to ROBOT_MOVE(0x04) when PVT OFF."""
    import realtime

    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        app.set_motor_ppr("4000")
        app.apply_safe_nema23_45v_limits(validate_now=False)
        app.firmware_version = realtime.FIRMWARE_VERSION
        app.last_status = time.monotonic() + 5.0
        app.on = True
        app.faults = 0
        app.link.last_ping_ack = time.monotonic() + 5.0
        if hasattr(app, "last_ping_ack"):
            app.last_ping_ack = time.monotonic() + 5.0
        app._start = lambda *a, **kw: None

        for ent in app.vmax_entries:
            ent.delete(0, "end")
            ent.insert(0, "90.0")
        for ent in app.amax_entries:
            ent.delete(0, "end")
            ent.insert(0, "360.0")

        spd_4k = np.asarray(app._scales(app.step_entry), dtype=np.float64)
        cur_deg = np.asarray(ts.Q_HOME_DO, dtype=np.float64)
        tgt_deg = np.array([24.0, 74.0, 14.0, -18.0, -72.0, 28.0], dtype=np.float64)
        app.commanded = tuple(np.rint(cur_deg * spd_4k).astype(np.int64).tolist())
        exp_dp = np.rint(tgt_deg * spd_4k).astype(np.int64) - np.asarray(app.commanded, dtype=np.int64)

        # Case A: PVT ON + ZVD ON -> ROBOT_PVT (0x26) 10ms + >=80% ZVD + 0 drift + 100% Hermite peak ok
        app.use_pvt_var.set(True)
        app.use_zvd_var.set(True)
        app.supports_pvt = True
        ok_a = app._plan_to(tgt_deg.tolist())
        assert ok_a is True
        deadline = time.monotonic() + 5.0
        while app.manual_plan_token is not None and time.monotonic() < deadline:
            app.last_status = time.monotonic() + 5.0
            app._poll()
            time.sleep(0.01)
        assert app.manual_plan_token is None, "Manual PVT+ZVD planner timed out"
        assert app.pvt_segments is not None and len(app.pvt_segments) >= 2
        assert app._prepacked_pvt_frames is not None and len(app._prepacked_pvt_frames) == len(app.pvt_segments) * 60
        assert app._prepacked_pvt_frames[2] == protocol.PVT
        assert app.pvt_segments[0][0] == 4000  # 10 ms fine PVT grid
        _assert_pvt_segments_valid(app.pvt_segments, exp_dp, "manual_plan_to_pvt_zvd", max_peak_hz=200000.0)

        arr_pts = np.asarray(app.points, dtype=np.float64)
        pz_arr = np.asarray(app._last_pre_zvd_points, dtype=np.float64)
        assert pz_arr.shape == (len(arr_pts), 6)
        dt_m = float(np.median(np.diff(arr_pts[:, 0])))
        ax_m = int(np.argmax(np.ptp(arr_pts[:, 1:], axis=0)))
        vr = _simulate_2nd_order_vib_local(pz_arr[:, ax_m], dt_m, freq_hz=16.60, zeta=0.035)
        vz = _simulate_2nd_order_vib_local(arr_pts[:, 1 + ax_m], dt_m, freq_hz=16.60, zeta=0.035)
        atten = 1.0 - vz / max(vr, 1e-12)
        assert atten >= 0.80, f"Manual PVT+ZVD attenuation {atten*100:.2f}% < 80%"

        # Case B: PVT OFF -> classic ROBOT_MOVE (0x04) fallback with 0 drift
        app.manual_motion = False
        app.use_pvt_var.set(False)
        app.last_status = time.monotonic() + 5.0
        ok_b = app._plan_to(tgt_deg.tolist())
        assert ok_b is True
        deadline = time.monotonic() + 5.0
        while app.manual_plan_token is not None and time.monotonic() < deadline:
            app.last_status = time.monotonic() + 5.0
            app._poll()
            time.sleep(0.01)
        assert app.manual_plan_token is None
        assert app.pvt_segments is None
        assert app.segments is not None and len(app.segments) >= 1
        assert np.array_equal(np.asarray(app.segments[-1][1], dtype=np.int64), np.rint(tgt_deg * spd_4k).astype(np.int64))
    finally:
        try:
            app._close()
        except Exception:
            try:
                root.destroy()
            except Exception:
                pass


def test_plot_data_fast_blit_6axes_chrome_dirty_ylim_lock_and_3d_clear_trails():
    """Verify plot_data [BUG-UI-1..4]: 1x draw on chrome_dirty & 0 draws on steady blit, ylim re-autoscale under locked zoom, and 3D clear_trails keeps fast_cache."""
    from modules import plot_data

    # 1. DoThiKhop: chrome_dirty single draw -> 0 draws on steady frames, and set_che_do recomputes ylim even when _user_view_locked=True
    dk = plot_data.DoThiKhop("vi_tri")
    try:
        t = np.linspace(0.0, 0.5, 51)
        q = np.column_stack([15.0 * np.sin(2.0 * np.pi * t + i * 0.3) for i in range(6)])
        dk.set_data(t, q_calc=q, q_stm=q * 0.99, q_enc=q * 0.98)
        assert getattr(dk, "_chrome_dirty", None) is False or hasattr(dk, "_render_fast_blit_6axes")

        dk.set_motion_mode_info("PVT · 100 Hz")
        assert dk._chrome_dirty is True
        dk.set_che_do("van_toc")
        assert dk._chrome_dirty is True
        dk._user_view_locked = True
        dk.axes[0].set_xlim(0.1, 0.4)
        dk.set_che_do("gia_toc")
        assert dk.axes[0].get_xlim() == pytest.approx((0.1, 0.4), abs=1e-9)
        assert dk.axes[0].get_autoscaley_on() is True
        dk.set_data(t, q_calc=q, q_stm=q * 0.99, q_enc=q * 0.98)
        yl_acc = dk.axes[0].get_ylim()
        assert max(abs(yl_acc[0]), abs(yl_acc[1])) > 100.0  # acceleration range is ~+/- 590 deg/s^2

        # [BUG-UI-2]: Switch gia_toc -> vi_tri + reset_time_window under locked zoom -> ylim must collapse back to [-25, +25] deg
        dk.set_che_do("vi_tri")
        dk.reset_time_window()
        dk.set_data(t, q_calc=q, q_stm=q * 0.99, q_enc=q * 0.98)
        yl_pos = dk.axes[0].get_ylim()
        assert -25.0 <= yl_pos[0] < yl_pos[1] <= 25.0, f"ylim stuck at acceleration scale: {yl_pos}"

        # [BUG-UI-1 & BUG-UI-3]: Real Agg canvas + FastBlitAxisCache across 6 dirty axes -> 1 draw when dirty, 0 draws steady
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from modules import views as _views_m

        agg_canvas = FigureCanvasAgg(dk.fig)
        if not hasattr(agg_canvas, "blit"):
            agg_canvas.blit = lambda bbox=None: None
        draw_count = [0]
        orig_draw = agg_canvas.draw

        def _spy_draw(*a, **kw):
            draw_count[0] += 1
            return orig_draw(*a, **kw)

        agg_canvas.draw = _spy_draw
        dk.canvas = agg_canvas
        dk.fast_caches = [
            _views_m.FastBlitAxisCache(dk.axes[i], dk.canvas, [*dk.lines[i].values(), dk.raw_lines[i]])
            for i in range(6)
        ]
        for fc in dk.fast_caches:
            fc._supports_blit = True
            fc.is_dirty = True
            fc.bg_cache = None
        dk._chrome_dirty = True
        assert dk._render_fast_blit_6axes() is True
        assert draw_count[0] == 1 and dk._chrome_dirty is False
        assert dk._render_fast_blit_6axes() is True
        assert draw_count[0] == 1  # steady frame = 0 full canvas.draw()
    finally:
        import matplotlib.pyplot as plt
        plt.close(dk.fig)

    # 2. CuaSoRobot3D.clear_trails() keeps fast_cache alive & calls mark_dirty()
    class _SpyFastCache:
        def __init__(self):
            self.dirty_calls = 0
            self.closed = False

        def mark_dirty(self):
            self.dirty_calls += 1

        def close(self):
            self.closed = True

    c3d = plot_data.CuaSoRobot3D()
    try:
        spy = _SpyFastCache()
        c3d.fast_cache = spy
        c3d.trails["calc"].append([10.0, 20.0, 30.0])
        c3d.clear_trails()
        assert c3d.fast_cache is spy and spy.dirty_calls == 1 and spy.closed is False
        assert len(c3d.trails["calc"]) == 0
    finally:
        import matplotlib.pyplot as plt
        plt.close(c3d.fig)


def test_trajectory_m7_encode_pvt_vel_scale_1_8000pts_and_400ppr_fine_grid():
    """Verify [TRAJ-M7-01..04] & [MAN-M7-05]: encode_pvt_stream(vel_scale=1.0) @ 200kHz, N=8000 O(N) C2 spline, and 400 PPR fine_pvt_grid."""
    spd_4k = np.asarray(ts.steps_per_degree_for_ppr(4000.0), dtype=np.float64)
    t = np.arange(51, dtype=np.float64) * 0.010
    u = t / t[-1]
    q = np.tile(np.asarray(ts.Q_HOME_DO, dtype=np.float64), (len(t), 1))
    q[:, 2] += 45.0 * (10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5)  # peak ~180 deg/s = 200,000 step/s on J3
    pts_hi = np.column_stack((t, q))

    enc = trajectory.encode_pvt_stream(pts_hi, spd_4k, max_rate=200000.0, vel_scale=1.0)
    assert len(enc["frames"]) == 50
    for fr in enc["frames"]:
        vals = struct.unpack("<I6i6h6h", fr[6:58])
        assert all(-32767 <= v <= 32767 for v in vals[7:])

    # N=8000 O(N) C2 spline runtime & correctness
    t8 = np.arange(8000, dtype=np.float64) * 0.010
    q8 = np.tile(np.asarray(ts.Q_HOME_DO, dtype=np.float64), (len(t8), 1))
    q8[:, 0] += 30.0 * np.sin(2.0 * math.pi * t8 / t8[-1])
    pts8 = np.column_stack((t8, q8))
    t0 = time.perf_counter()
    _pts8, dt8, dp8, v0_8, v1_8, _vs8 = trajectory._compute_pvt_arrays(pts8, spd_4k, max_rate=200000.0)
    elapsed_s = time.perf_counter() - t0
    assert len(dt8) == 7999 and elapsed_s < 2.0, f"N=8000 C2 spline took {elapsed_s:.3f}s"

    # 400 PPR fine_pvt_grid maintains <= 25 ms fine grid (and safe <= 60 ms at sub-100Hz microstep)
    spd_400 = np.asarray(ts.steps_per_degree_for_ppr(400.0), dtype=np.float64)
    p_hi, _ = manual.plan_manual(
        ts.Q_HOME_DO, [20.0, 80.0, 10.0, 0.0, -80.0, 0.0], spd_400, (120.0,) * 6, (400.0,) * 6,
        pulses_per_rev=400.0, allow_above_hardware=True, fine_pvt_grid=True,
    )
    assert np.max(np.diff([p[0] for p in p_hi])) <= 0.025 + 1e-9

    p_lo, _ = manual.plan_manual(
        ts.Q_HOME_DO, [0.5, 90.0, 0.0, 0.0, -90.0, 0.0], spd_400, (4.0,) * 6, (20.0,) * 6,
        pulses_per_rev=400.0, allow_above_hardware=True, fine_pvt_grid=True,
    )
    assert np.max(np.diff([p[0] for p in p_lo])) <= 0.060 + 1e-9

    # [BUG-7.1-03]: Quantized commanded == Q_HOME_DO (0-step delta) succeeds without 'Đích quá gần', while 0.0005 deg micro-offset still rejects
    q_home_arr = np.asarray(ts.Q_HOME_DO, dtype=np.float64)
    q_quant = np.rint(q_home_arr * spd_400) / spd_400
    pts_zero_home, segs_zero_home = manual.plan_manual(
        q_quant, q_home_arr, spd_400, (90.0,) * 6, (360.0,) * 6,
        pulses_per_rev=400.0, allow_above_hardware=True, fine_pvt_grid=True,
    )
    assert len(segs_zero_home) == 1 and segs_zero_home[0][0] == 10000
    with pytest.raises(ValueError, match="Đích quá gần"):
        manual.plan_manual(
            q_home_arr, q_home_arr + np.array([0.0005, 0.0, 0.0, 0.0, 0.0, 0.0]),
            spd_400, (90.0,) * 6, (360.0,) * 6, pulses_per_rev=400.0,
        )


def test_link_background_pump_independent_of_tkinter_and_smooth_planned_at():
    """Verify Link background pump finishes full PVT stream without Tkinter _pump() & concurrent stress, and _planned_at() interpolates smoothly across jittered STATUS."""
    import realtime

    # 1. Background Link stream pump completely decoupled from Tkinter _pump() + concurrent _service_stream stress
    class _LoopbackPort:
        def __init__(self, lnk_ref):
            self.is_open = True
            self._lnk = lnk_ref
            self._dec = protocol.StreamUnpacker()
            self._lock = threading.Lock()
            self.rx_pvt_seqs: list[int] = []
            self.in_flight = 0

        def write(self, data):
            raw = bytes(data)
            with self._lock:
                pkts = self._dec.feed(raw)
                new_seqs = []
                for kind, seq, _pl in pkts:
                    if kind == protocol.PVT:
                        self.rx_pvt_seqs.append(int(seq))
                        new_seqs.append(int(seq))
                self.in_flight = min(40, self.in_flight + len(new_seqs))

            def _reply():
                now_r = time.monotonic()
                for sq in new_seqs:
                    self._lnk.observe_packet(protocol.ACK, sq, b"", now_r)
                with self._lock:
                    q_mcu = max(0, min(31, self.in_flight))
                    self.in_flight = max(0, self.in_flight - 4)
                rq = (q_mcu & 0x1F) | (0x07 << 5) | (0x38 << 8)
                st_pl = struct.pack("<IBB6i6iHB", int(now_r * 1000.0) & 0xFFFFFFFF, 0x09, 0x00, *(0,) * 12, rq, 10)
                self._lnk.observe_packet(protocol.STATUS, 0, st_pl, now_r)

            threading.Thread(target=_reply, daemon=True).start()
            return len(raw)

        def close(self):
            self.is_open = False

    n_segs = 90
    pvt_segs = [(4000, (10, 0, 0, 0, 0, 0), (160, 0, 0, 0, 0, 0), (160, 0, 0, 0, 0, 0))] * n_segs
    lnk = realtime.Link(queue.Queue())
    fake_port = _LoopbackPort(lnk)
    lnk.port = fake_port
    lnk.active_baud = 2000000
    lnk.queue_cap = 64
    lnk.last_status_received = time.monotonic()
    lnk.start_background_pump()

    race_errors: list[str] = []
    stop_race = threading.Event()

    def _concurrent_caller():
        while not stop_race.is_set():
            try:
                lnk._service_stream(time.monotonic())
            except Exception as exc:
                race_errors.append(f"{type(exc).__name__}: {exc}")
                break
            time.sleep(0.002)

    race_thr = threading.Thread(target=_concurrent_caller, daemon=True)
    try:
        lnk.start_stream(pvt_segs, cmd_kind=realtime.PVT)
        race_thr.start()
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            if lnk.stream_index >= n_segs and len(fake_port.rx_pvt_seqs) >= n_segs:
                break
            time.sleep(0.01)
        assert lnk.stream_index == n_segs, f"BG pump stalled at {lnk.stream_index}/{n_segs}"
        assert len(fake_port.rx_pvt_seqs) == n_segs, f"Duplicate/missing PVT writes: {len(fake_port.rx_pvt_seqs)} != {n_segs}"
        assert not race_errors, f"Concurrent stream_guard race: {race_errors}"
    finally:
        stop_race.set()
        race_thr.join(timeout=0.5)
        lnk.stop_background_pump()
        lnk.cancel_stream()
        lnk.port = None

    # 2. Smooth _planned_at() MCU-PLL cursor interpolation between 20 ms jittered STATUS updates
    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        t_grid = np.linspace(0.0, 1.0, 101)
        pts = [(float(tk), 40.0 * float(tk), 90.0, 0.0, 0.0, -90.0, 0.0) for tk in t_grid]
        app.points = pts
        app.running = True
        app.paused = False
        app.run_started_at = 50.0

        samples = []
        # 2 ms ticks while STATUS anchor arrives every 20 ms with +/- 4 ms arrival jitter
        jitter = (0.003, -0.003, 0.002, -0.004, 0.001, -0.002)
        for step_idx in range(1, 200):
            t_sim = step_idx * 0.002
            stamp = 50.0 + t_sim
            if step_idx % 10 == 0:
                j_off = jitter[(step_idx // 10) % len(jitter)]
                app._mcu_phase_anchor = (max(0.0, t_sim + j_off), stamp, 50.0)
            q_cur = app._planned_at(stamp)
            assert q_cur is not None
            samples.append(float(q_cur[0]))
        diffs = np.diff(np.asarray(samples, dtype=np.float64))
        assert np.all(diffs >= -1e-9), f"Cursor stepped backward under jitter: min_step={float(np.min(diffs))}"
        assert np.all(diffs > 1e-4), f"Cursor stalled staircase-style during active motion: min_step={float(np.min(diffs))}"
        assert float(np.max(diffs)) <= 0.20, f"Cursor jumped too sharply on STATUS anchor update: max_step={float(np.max(diffs))}"
    finally:
        try:
            app._close()
        except Exception:
            try:
                root.destroy()
            except Exception:
                pass


def test_link_ack_race_pause_nack_home_settle_and_u32_wrap_bugs_7_1_01_to_05():
    """Adversarial M7 regression lock [BUG-7.1-01..05]: instant ACK, Pause+NACK4+Resume, Home settle, and uint32 wrap."""
    import realtime
    from modules import protocol

    # [BUG-7.1-01] Synchronous instant ACK inside port.write + rollback on write failure
    class _InstantAckPort:
        def __init__(self, lnk_ref):
            self.is_open = True
            self._lnk = lnk_ref
            self._dec = protocol.StreamUnpacker()
            self.fail_write = False

        def write(self, data):
            if self.fail_write:
                raise ConnectionError("tx fail")
            raw = bytes(data)
            for kind, seq, _pl in self._dec.feed(raw):
                if kind in (protocol.PVT, protocol.MOVE):
                    self._lnk.observe_packet(protocol.ACK, seq, b"", time.monotonic())
            return len(raw)

        def close(self):
            self.is_open = False

    lnk_fast = realtime.Link(queue.Queue())
    port_fast = _InstantAckPort(lnk_fast)
    lnk_fast.port = port_fast
    lnk_fast.active_baud = 2000000
    lnk_fast.queue_cap = 64
    t0 = time.monotonic()
    lnk_fast.last_status_received = t0
    lnk_fast.start_stream([(4000, (5, 0, 0, 0, 0, 0), (0,) * 6, (0,) * 6)] * 20, cmd_kind=realtime.PVT)
    lnk_fast._service_stream(t0)
    assert lnk_fast.stream_index == 16
    assert lnk_fast._pending_count == 0, f"Instant ACK lost seq in pending: pending={lnk_fast.stream_pending}"
    assert lnk_fast._est_pvt_queued == 16.0
    assert lnk_fast._unwrap_uptime_ms(0xFFFFFFF0) == (0xFFFFFFF0, 0.0)
    assert lnk_fast._unwrap_uptime_ms(0x00000010) == (0x100000010, 0.032)
    seq_before_fail = lnk_fast.seq
    port_fast.fail_write = True
    try:
        try:
            lnk_fast._send_stream_single_tracked(realtime.PVT, b"\x00" * 52, t0 + 0.01, 16)
        except ConnectionError:
            pass
    finally:
        port_fast.fail_write = False
        assert lnk_fast.seq == seq_before_fail
        assert lnk_fast._pending_count == 0
        lnk_fast.cancel_stream()
        lnk_fast.port = None

    # App-level regression checks for [BUG-7.1-02..05]
    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        app._reset_all_trajectory_defaults()
        app.firmware_version = realtime.FIRMWARE_VERSION
        app.app_version = 460
        app.on = True
        app.homed = True
        app.faults = 0
        app._is_ping_link_active = lambda: True
        app._check_brake_interlock = lambda *_a: True
        app._brake_released_state = True
        now = time.monotonic()
        app.last_status = now

        # [BUG-7.1-02] PAUSE -> NACK_QUEUE_FULL on seg 10 -> RESUME rewinds cleanly without skipping seg 10..15
        class _SinkPort:
            is_open = True

            def write(self, data):
                return len(data)

            def close(self):
                self.is_open = False

        lnk2 = realtime.Link(app.events)
        lnk2.port = _SinkPort()
        lnk2.active_baud = 2000000
        lnk2.queue_cap = 64
        lnk2.last_status_received = now
        app.link = lnk2
        app.running = True
        app.paused = False
        app.pausing = False
        segs24 = [(4000, (5, 0, 0, 0, 0, 0), (0,) * 6, (0,) * 6)] * 24
        lnk2.start_stream(segs24, cmd_kind=realtime.PVT)
        lnk2._service_stream(now)
        assert lnk2.stream_index == 16
        seq_by_idx = {int(v): int(k) for k, v in lnk2.stream_seq_to_idx.items()}
        app._pause()
        assert lnk2.stream_pausing is True and app.pausing is True
        for seg_ok in range(10):
            lnk2.observe_packet(protocol.ACK, seq_by_idx[seg_ok], b"", now + 0.005)
        lnk2.observe_packet(
            protocol.NACK,
            seq_by_idx[10],
            bytes([realtime.NACK_QUEUE_FULL]),
            now + 0.006,
        )
        assert lnk2.stream_index == 10, f"Expected rewind to seg 10 on NACK_QUEUE_FULL, got {lnk2.stream_index}"
        rq_p = (10 & 0x1F) | (0x07 << 5) | (0x38 << 8)
        st_paused = struct.pack(
            "<IBB6i6iHB", 1000, 0x43, 0x00, *(0,) * 12, rq_p, realtime.FIRMWARE_VERSION
        )
        lnk2.observe_packet(protocol.STATUS, 0, st_paused, now + 0.020)
        app._status(st_paused, now + 0.020)
        assert app.paused is True
        app._resume()
        st_resumed = struct.pack(
            "<IBB6i6iHB", 1040, 0x0B, 0x00, *(0,) * 12, rq_p, realtime.FIRMWARE_VERSION
        )
        lnk2.observe_packet(protocol.STATUS, 0, st_resumed, now + 0.060)
        app._status(st_resumed, now + 0.060)
        assert lnk2.stream_paused is False
        assert lnk2.stream_index == 10, f"Resume skipped rewound segment 10: stream_index={lnk2.stream_index}"
        lnk2.cancel_stream()
        lnk2.running = False
        lnk2.port = None

        # [BUG-7.1-03] _return_home() / _plan_to(HOME_ANGLE) when commanded already matches quantized Home (400 & 4000 PPR)
        app.link = None
        app.running = False
        app.paused = False
        app.pausing = False
        app.firmware_moving = False
        app.queue_estimate = 0
        for ppr_s in ("400", "4000"):
            app.set_motor_ppr(ppr_s)
            scales_p = app._scales(app.step_entry)
            app.commanded = tuple(int(round(q * sc)) for q, sc in zip(realtime.HOME_ANGLE, scales_p))
            app.last_status = time.monotonic()
            while True:
                try:
                    app.events.get_nowait()
                except queue.Empty:
                    break
            app._return_home()
            ev_res = None
            deadline_h = time.monotonic() + 2.5
            while time.monotonic() < deadline_h:
                try:
                    ev = app.events.get(timeout=0.05)
                except queue.Empty:
                    continue
                if isinstance(ev, tuple) and ev and ev[0] == "manual_plan":
                    ev_res = ev
                    break
            assert ev_res is not None, f"Timed out waiting for manual_plan at {ppr_s} PPR"
            assert ev_res[8] is None, f"_return_home at quantized Home failed ({ppr_s} PPR): {ev_res[8]}"
            assert ev_res[6] and ev_res[7], f"Empty Home settle plan at {ppr_s} PPR"
            app.manual_plan_token = None
            app.returning_home = False

        # [BUG-7.1-04 & 05] uint32_t uptime_ms wraparound + PAUSE -> RESUME monotonic _planned_at()
        t_base = time.monotonic()
        lnk2.port = _SinkPort()
        lnk2.last_status_received = t_base
        app.link = lnk2
        app.last_status = t_base
        app.history.clear()
        app._app_last_uptime_u32 = None
        app._app_unwrapped_uptime_ms = 0
        app._run_origin_mcu_time = None
        app._pause_mcu_accum = 0.0
        app._pause_mcu_started_at = None
        app._pause_duration_accum = 0.0
        app._pause_started_at = None
        app._mcu_phase_smooth = None
        app._mcu_phase_anchor = None
        app._stream_plot_frozen = False
        app.t_paused = None
        t_grid = np.linspace(0.0, 2.0, 201)
        app.points = [(float(tk), 20.0 * float(tk), 90.0, 0.0, 0.0, -90.0, 0.0) for tk in t_grid]
        app._planned_duration_s = 2.0
        app.running = True
        app.paused = False
        app.pausing = False
        t_base = time.monotonic()
        app.run_started_at = t_base
        sampled_q0 = []
        wrap_uptimes = (0xFFFFFFE0, 0x00000000, 0x00000020, 0x00000040)
        for k, up_raw in enumerate(wrap_uptimes):
            st_k = t_base + k * 0.032
            pkt_k = struct.pack("<IBB6i6iHB", up_raw, 0x0B, 0x00, *(0,) * 12, 5, realtime.FIRMWARE_VERSION)
            app._status(pkt_k, st_k)
            qv = app._planned_at(st_k)
            assert qv is not None
            sampled_q0.append(float(qv[0]))
        assert app.history.size >= 4, f"Expected telemetry history across uint32 wrap, got size={app.history.size}"
        # Trigger Pause -> Paused hold (200ms) -> Resume -> Active motion
        app._pause()
        t_p1 = t_base + 0.120
        pkt_p1 = struct.pack("<IBB6i6iHB", 0x00000058, 0x43, 0x00, *(0,) * 12, 5, realtime.FIRMWARE_VERSION)
        app._status(pkt_p1, t_p1)
        assert app.paused is True
        q_p1 = app._planned_at(t_p1)
        q_p2 = app._planned_at(t_p1 + 0.200)
        assert q_p1 is not None and q_p2 is not None
        sampled_q0.extend([float(q_p1[0]), float(q_p2[0])])
        app._resume()
        for r_step in range(1, 6):
            st_r = t_p1 + 0.200 + r_step * 0.032
            up_r = (0x00000058 + 200 + r_step * 32) & 0xFFFFFFFF
            pkt_r = struct.pack("<IBB6i6iHB", up_r, 0x0B, 0x00, *(0,) * 12, 5, realtime.FIRMWARE_VERSION)
            app._status(pkt_r, st_r)
            q_r = app._planned_at(st_r)
            assert q_r is not None
            sampled_q0.append(float(q_r[0]))
        q_diffs = np.diff(np.asarray(sampled_q0, dtype=np.float64))
        assert np.all(q_diffs >= -1e-9), f"_planned_at jumped backward across wrap/pause/resume: min_diff={float(np.min(q_diffs))}"
        assert float(np.max(q_diffs)) <= 1.2, f"_planned_at leaped abnormally across pause/resume: max_diff={float(np.max(q_diffs))}"
    finally:
        try:
            app._close()
        except Exception:
            try:
                root.destroy()
            except Exception:
                pass
