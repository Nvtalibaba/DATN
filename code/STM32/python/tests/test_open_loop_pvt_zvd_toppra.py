"""Independent QA verification suite for Open-Loop Master Motion Synthesis:
PVT Q17.46 (0x26), Unified 6-Axis ZVD Shaper (16.60 Hz), TOPP-RA + NEMA23 45V,
400/4000 PPR switching, D2 SRAM1/SRAM2 DMA placement, and HMI controls.
"""

from __future__ import annotations

import math
import os
from pathlib import Path
import re
import struct
import subprocess
import sys

import numpy as np
import pytest

_TESTS_DIR = Path(__file__).resolve().parent
_PYTHON_DIR = _TESTS_DIR.parent
_STM_ROOT = _PYTHON_DIR.parent
_ENCODER_DIR = _STM_ROOT / "stm" / "ENCODER"
_LD_PATH = _ENCODER_DIR / "STM32H723ZGTX_FLASH.ld"
_MAIN_C_PATH = _ENCODER_DIR / "Core" / "Src" / "main.c"

if str(_PYTHON_DIR) not in sys.path:
    sys.path.insert(0, str(_PYTHON_DIR))


def test_thong_so_robot_400_and_4000_ppr_constants():
    """Verify 4000 PPR & 400 PPR constants and backwards-compatible defaults."""
    from modules import thong_so_robot as ts

    assert ts.MOTOR_PULSES_PER_REV == pytest.approx(400.0)
    assert ts.FIRMWARE_MAX_STEP_HZ == pytest.approx(50000.0)
    assert tuple(ts.GEAR_RATIOS) == pytest.approx((18.0, 70.0, 100.0, 33.0, 21.0, 1.0))
    assert tuple(ts.SUPPORTED_MOTOR_PPR) == pytest.approx((400.0, 4000.0))
    assert tuple(ts.SAFE_MOTOR_RPS_45V) == pytest.approx((9.0, 8.5, 9.5, 10.0, 10.0, 6.0))
    assert ts.HARMONIC_F_NOM_HZ == pytest.approx(16.60)
    assert ts.HARMONIC_ZETA == pytest.approx(0.035)
    assert ts.PVT_MAX_STEP_HZ == pytest.approx(200000.0)
    assert ts.PVT_SLOT_US == pytest.approx(2.5)
    assert ts.PVT_VEL_SCALE == pytest.approx(0.16)

    spd_400 = ts.steps_per_degree_for_ppr(400.0)
    spd_4000 = ts.steps_per_degree_for_ppr(4000.0)
    assert spd_400 == pytest.approx((20.0, 700.0 / 9.0, 1000.0 / 9.0, 330.0 / 9.0, 210.0 / 9.0, 10.0 / 9.0), rel=1e-9)
    assert spd_4000 == pytest.approx(tuple(x * 10.0 for x in spd_400), rel=1e-9)
    with pytest.raises(ValueError):
        ts.steps_per_degree_for_ppr(0.0)


def test_protocol_robot_pvt_0x26_roundtrip_and_high_speed_no_int16_overflow():
    """Verify 60B ROBOT_PVT (0x26) batch packing, CRC16, Decoder.feed, and 150 kHz speed."""
    from modules import protocol

    assert protocol.PVT == protocol.CMD_PVT == protocol.ROBOT_PVT == 0x26
    assert protocol.PVT_VEL_SCALE == pytest.approx(0.16)
    assert protocol.PVT_SLOT_US == pytest.approx(2.5)

    v0_high = [40000.0, -90000.0, 150000.0, -150000.0, 75000.0, -12500.0]
    v1_high = [60000.0, -120000.0, 140000.0, -45000.0, 0.0, 12500.0]
    dp = [1200, -4500, 16000, -3200, 800, -400]

    pl = protocol.pvt_payload(4000, dp, v0_high, v1_high)
    assert len(pl) == 52
    unpacked = struct.unpack("<I6i6h6h", pl)
    assert unpacked[0] == 4000
    assert list(unpacked[1:7]) == dp
    # 150,000 * 0.16 = 24,000 < 32,767 (int16 max) -> no clipping/overflow!
    assert unpacked[9] == int(round(150000.0 * 0.16)) == 24000
    assert unpacked[10] == int(round(-150000.0 * 0.16)) == -24000

    with pytest.raises(ValueError):
        protocol.pvt_payload(799, dp, v0_high, v1_high)
    with pytest.raises(ValueError):
        protocol.pvt_payload(24001, dp, v0_high, v1_high)

    segs = np.zeros((3, 19), dtype=np.float64)
    segs[0, 0] = 2000
    segs[0, 1:7] = dp
    segs[0, 7:13] = v0_high
    segs[0, 13:19] = v1_high
    segs[1, 0] = 4000
    segs[1, 1:7] = [-x for x in dp]
    segs[1, 7:13] = v1_high
    segs[1, 13:19] = [0.0] * 6
    segs[2, 0] = 8000
    segs[2, 1:7] = [0] * 6

    frames = protocol.pack_pvt_frames_batch(segs, start_seq=10)
    assert len(frames) == 3
    assert all(len(f) == 60 for f in frames)

    dec = protocol.Decoder()
    # Feed split chunks mixed with backward-compatible ROBOT_MOVE (0x04) frame
    move_frame = protocol.frame(protocol.MOVE, 9, protocol.move_payload(20000, [100, -200, 300, 0, 50, -50]))
    stream = b"".join(frames) + move_frame
    parsed = dec.feed(stream[:97]) + dec.feed(stream[97:], final=True)
    assert dec.bad == 0
    assert dec.crc_errors == 0
    assert dec.bad_length == 0
    assert len(parsed) == 4
    for idx in range(3):
        kind, seq, payload = parsed[idx]
        assert kind == 0x26
        assert seq == (10 + idx) & 0xFF
        assert len(payload) == 52
    assert parsed[3][0] == protocol.MOVE

    for bad_val in (float("nan"), float("inf"), float("-inf")):
        bad_segs = np.zeros((1, 19), dtype=np.float64)
        bad_segs[0, 0] = 2000.0
        bad_segs[0, 7] = bad_val
        with pytest.raises(ValueError):
            protocol.pack_pvt_frames_batch(bad_segs)


def test_linker_script_d2_sram1_sram2_and_dtcm():
    """Verify STM32H723ZGTX_FLASH.ld defines SRAM1_D2, SRAM2_D2, .d2_sram1, .d2_sram2, .dtcm."""
    text = _LD_PATH.read_text(encoding="utf-8", errors="ignore")
    assert re.search(r"SRAM1_D2\s*\(xrw\)\s*:\s*ORIGIN\s*=\s*0x30000000,\s*LENGTH\s*=\s*16K", text)
    assert re.search(r"SRAM2_D2\s*\(xrw\)\s*:\s*ORIGIN\s*=\s*0x30004000,\s*LENGTH\s*=\s*16K", text)
    assert re.search(r"\.d2_sram1\s*\(NOLOAD\).*?>\s*SRAM1_D2", text, flags=re.S)
    assert re.search(r"\.d2_sram2\s*\(NOLOAD\).*?>\s*SRAM2_D2", text, flags=re.S)
    assert re.search(r"\.dtcm\s*\(NOLOAD\).*?>\s*DTCMRAM", text, flags=re.S)


def test_ik_dls_step_smooth_through_wrist_singularity():
    """Verify ik_dls_step damps wrist singularity (q5 -> 0) and projects nullspace safely."""
    from modules import dh_nghich, dh_thuan, thong_so_robot as ts

    q_near = np.radians([10.0, 82.0, -8.0, 15.0, 0.25, -15.0])
    T_cur = dh_thuan.fk_all(q_near)[6]
    P_target = T_cur[:3, 3] + np.array([2.0, -1.5, 0.5], dtype=np.float64)
    R_target = T_cur[:3, :3]

    res = dh_nghich.ik_dls_step(q_near, P_target, R_target)
    assert res["near_singularity"] is True
    assert res["lambda_val"] > 0.0
    assert np.all(np.isfinite(res["q_rad"]))
    assert float(np.max(np.abs(res["dq"]))) <= 0.35 + 1e-12
    assert float(np.linalg.norm(res["dq_null"])) > 0.0
    q_min = np.radians(ts.Q_MIN_DO)
    q_max = np.radians(ts.Q_MAX_DO)
    assert np.all(res["q_rad"] >= q_min - 1e-12)
    assert np.all(res["q_rad"] <= q_max + 1e-12)


def test_importtime_cold_parse_budgets():
    """Verify cold-parse importtime limits: protocol < 5ms, trajectory/dh_nghich < 150ms."""
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    for mod, limit_ms in (
        ("modules.protocol", 5.0),
        ("modules.thong_so_robot", 25.0),
        ("modules.dh_nghich", 150.0),
        ("modules.trajectory", 150.0),
    ):
        samples = []
        for _ in range(3):
            proc = subprocess.run(
                [sys.executable, "-B", "-X", "importtime", "-c", f"import {mod}"],
                cwd=str(_PYTHON_DIR),
                env=env,
                capture_output=True,
                text=True,
                timeout=15,
                check=True,
            )
            m = re.search(rf"import time:\s+\d+\s+\|\s+(\d+)\s+\|\s+{re.escape(mod)}\b", proc.stderr)
            assert m is not None, f"Could not find importtime for {mod} in:\n{proc.stderr}"
            samples.append(int(m.group(1)) / 1000.0)
        cum_ms = min(samples)
        assert cum_ms < limit_ms, f"{mod} min cold importtime {cum_ms:.2f} ms >= {limit_ms} ms (runs={samples})"


def _pvt_round_i64(x: float) -> int:
    return int(x + 0.5) if x >= 0.0 else int(x - 0.5)


def _pvt_compute_cubic_q46_main_c(dp: int, v0_q: int, v1_q: int, dt_slots: int, vel_scale: float = 0.16, slots_per_sec: float = 400000.0):
    """Mirror main.c pvt_compute_cubic_q46 exactly (Q17.46 forward differences)."""
    q46_one = 1 << 46
    inv_rate = 1.0 / (vel_scale * slots_per_sec)
    v0s = float(v0_q) * inv_rate
    v1s = float(v1_q) * inv_rate
    d_dp = float(dp)
    inv_t = 1.0 / float(dt_slots if dt_slots > 0 else 1)
    inv_t2 = inv_t * inv_t
    inv_t3 = inv_t2 * inv_t
    a = (v0s + v1s) * inv_t2 - 2.0 * d_dp * inv_t3
    b = 3.0 * d_dp * inv_t2 - (2.0 * v0s + v1s) * inv_t
    c = v0s
    q_scale = float(q46_one)
    return (
        _pvt_round_i64((a + b + c) * q_scale),
        _pvt_round_i64((6.0 * a + 2.0 * b) * q_scale),
        _pvt_round_i64((6.0 * a) * q_scale),
    )


def _sim_main_c_pvt_slot_engine(segs, start_pulses):
    """Bit-exact mirror of main.c dma_fill_half_pvt slot state machine (pos_q46, pending_pulses, hold, cooldown, dir_guard)."""
    q46_one = 1 << 46
    q46_half = 1 << 45
    q46_quarter = q46_one // 4
    q46_third = q46_one // 3

    cur_pulses = np.asarray(start_pulses, dtype=np.int64).copy()
    pending_pulses = [0] * 6
    step_hold_slots = [0] * 6
    step_cooldown = [0] * 6
    dir_guard = [0] * 6
    cur_dir = [0] * 6
    dir_flips = [0] * 6
    abs_emitted = [0] * 6

    intra_times = []
    intra_pulses = []
    global_slot = 0

    for dt_slots, dp_t, v0_t, v1_t in segs:
        dt_i = int(dt_slots)
        vel_q46 = [0] * 6
        acc_q46 = [0] * 6
        jrk_q46 = [0] * 6
        emitted_in_seg = [0] * 6
        pos_q46 = [0] * 6
        for ax in range(6):
            vel_q46[ax], acc_q46[ax], jrk_q46[ax] = _pvt_compute_cubic_q46_main_c(
                int(dp_t[ax]), int(v0_t[ax]), int(v1_t[ax]), dt_i
            )
        for k in range(dt_i):
            is_last = k == dt_i - 1
            held = [False] * 6
            cooling = [False] * 6
            dguard_slot = [False] * 6
            for ax in range(6):
                if step_hold_slots[ax] > 0:
                    step_hold_slots[ax] -= 1
                    held[ax] = True
                elif step_cooldown[ax] > 0:
                    step_cooldown[ax] -= 1
                    cooling[ax] = True
                if dir_guard[ax] > 0:
                    dir_guard[ax] -= 1
                    dguard_slot[ax] = True

            for ax in range(6):
                pos_q46[ax] += vel_q46[ax]
                vel_q46[ax] += acc_q46[ax]
                acc_q46[ax] += jrk_q46[ax]
                while pos_q46[ax] >= q46_half:
                    pos_q46[ax] -= q46_one
                    pending_pulses[ax] += 1
                    emitted_in_seg[ax] += 1
                while pos_q46[ax] <= -q46_half:
                    pos_q46[ax] += q46_one
                    pending_pulses[ax] -= 1
                    emitted_in_seg[ax] -= 1
                if is_last:
                    diff = int(dp_t[ax]) - emitted_in_seg[ax]
                    if diff != 0:
                        pending_pulses[ax] += diff
                        emitted_in_seg[ax] += diff
                    pos_q46[ax] = 0

            for ax in range(6):
                if (
                    not held[ax]
                    and not cooling[ax]
                    and step_hold_slots[ax] == 0
                    and step_cooldown[ax] == 0
                    and pending_pulses[ax] != 0
                ):
                    want_dir = 1 if pending_pulses[ax] > 0 else -1
                    if cur_dir[ax] != want_dir:
                        if cur_dir[ax] != 0:
                            dir_flips[ax] += 1
                        cur_dir[ax] = want_dir
                        dir_guard[ax] = 2
                    elif not dguard_slot[ax] and dir_guard[ax] == 0:
                        abs_p = abs(pending_pulses[ax])
                        abs_v = abs(vel_q46[ax])
                        if abs_v <= q46_quarter and abs_p <= 1:
                            step_hold_slots[ax] = 1
                            step_cooldown[ax] = 2
                        elif abs_v <= q46_third and abs_p <= 1:
                            step_hold_slots[ax] = 1
                            step_cooldown[ax] = 1
                        else:
                            step_hold_slots[ax] = 0
                            step_cooldown[ax] = 1
                        pending_pulses[ax] -= want_dir
                        cur_pulses[ax] += want_dir
                        abs_emitted[ax] += 1

            global_slot += 1
            if 0 < k < dt_i - 1 and (k % 400) == 0:
                intra_times.append(global_slot / 400000.0)
                intra_pulses.append(cur_pulses.copy())

    return {
        "end_pulses": cur_pulses,
        "pending_pulses": pending_pulses,
        "dir_flips": dir_flips,
        "abs_emitted": abs_emitted,
        "intra_times": np.asarray(intra_times, dtype=np.float64),
        "intra_pulses": np.asarray(intra_pulses, dtype=np.int64),
    }


def test_cubic_hermite_q1746_4000_vs_400_ppr_precision_and_zero_drift():
    """Verify 4000 PPR Q17.46 intra-segment bit-exact TCP RMS < 20 um, beats 400 PPR, and 0 pulse drift."""
    from scipy.interpolate import CubicSpline
    from modules import dh_nghich, dh_thuan, thong_so_robot as ts, trajectory

    T_home = dh_thuan.fk_all(ts.Q_HOME_RAD)[6]
    p_home = T_home[:3, 3].copy()
    R_home = T_home[:3, :3].copy()

    # Smooth closed-loop calligraphy stroke out and back to Home (t in [0, 1.2s], dt=0.01s)
    dt = 0.01
    n_pts = 121
    t = np.arange(n_pts, dtype=np.float64) * dt
    u = t / t[-1]
    s = 0.5 * (1.0 - np.cos(2.0 * math.pi * u))  # C^infinity 0 -> 1 -> 0
    theta = 2.0 * math.pi * u
    # Smooth figure-leaf curve on calligraphy plane returning strictly to p_home
    P_mm = np.zeros((n_pts, 3), dtype=np.float64)
    P_mm[:, 0] = p_home[0] + 35.0 * s * np.cos(theta)
    P_mm[:, 1] = p_home[1] + 45.0 * np.sin(theta) * np.sin(math.pi * u)
    P_mm[:, 2] = p_home[2] - 12.0 * s

    Rs = np.broadcast_to(R_home, (n_pts, 3, 3)).copy()
    Q_all, valid = dh_nghich.ik_batch_6dof((Rs, P_mm), q_ref=ts.Q_HOME_RAD)
    Q_rad, _, _ = dh_nghich.viterbi_ik_branch_select(Q_all, valid, q0=ts.Q_HOME_RAD)
    # Close loop strictly at Q_HOME_DO
    Q_deg = np.degrees(Q_rad)
    Q_deg[0] = ts.Q_HOME_DO
    Q_deg[-1] = ts.Q_HOME_DO
    pts = np.column_stack((t, Q_deg))

    spd_4000 = np.asarray(ts.steps_per_degree_for_ppr(4000.0), dtype=np.float64)
    spd_400 = np.asarray(ts.steps_per_degree_for_ppr(400.0), dtype=np.float64)

    segs_4000 = trajectory.to_pvt_segments(pts, spd_4000)
    stream_res = trajectory.encode_pvt_stream(pts, spd_4000)
    assert len(stream_res["frames"]) == len(segs_4000) == n_pts - 1
    assert all(len(f) == 60 for f in stream_res["frames"])

    # Verify zero pulse drift across closed loop
    dp_sum_4000 = np.sum([np.asarray(seg[1], dtype=np.int64) for seg in segs_4000], axis=0)
    assert np.array_equal(dp_sum_4000, np.zeros(6, dtype=np.int64))

    # Bit-exact intra-segment Q17.46 slot simulation mirroring main.c over every 2.5 us slot
    start_pulses = np.rint(Q_deg[0] * spd_4000).astype(np.int64)
    sim_res = _sim_main_c_pvt_slot_engine(segs_4000, start_pulses)
    assert np.array_equal(sim_res["end_pulses"], start_pulses)
    assert sim_res["pending_pulses"] == [0] * 6
    # Stationary axis J4 (dp == 0 across all segments) must have 0 spurious pulses/reversals
    assert all(seg[1][3] == 0 for seg in segs_4000)
    assert sim_res["abs_emitted"][3] == 0 and sim_res["dir_flips"][3] == 0

    # Zero-pulse dp==0 stationary segment check
    zero_sim = _sim_main_c_pvt_slot_engine([(4000, (0,) * 6, (0,) * 6, (0,) * 6)], np.zeros(6, dtype=np.int64))
    assert zero_sim["abs_emitted"] == [0] * 6 and zero_sim["dir_flips"] == [0] * 6

    # Intra-frame samples (every 400 slots = 1.0 ms, u = 0.1..0.9) vs continuous 3D TCP spline
    assert len(sim_res["intra_times"]) >= 1000
    cs_P = CubicSpline(t, P_mm, bc_type="clamped")
    P_ref_intra = cs_P(sim_res["intra_times"])
    P_sim_intra = dh_thuan.fk_batch(np.radians(sim_res["intra_pulses"] / spd_4000[None, :]))
    rms_4000_um = float(np.sqrt(np.mean(np.sum((P_sim_intra - P_ref_intra) ** 2, axis=1)))) * 1000.0

    # Linear/quantized 400 PPR baseline: chord quantization error
    q400_quant = np.rint(Q_deg * spd_400[None, :]) / spd_400[None, :]
    P_400_quant = dh_thuan.fk_batch(np.radians(q400_quant))
    rms_400_um = float(np.sqrt(np.mean(np.sum((P_400_quant - P_mm) ** 2, axis=1)))) * 1000.0
    assert rms_4000_um < 20.0, f"4000 PPR Q17.46 intra-frame TCP RMS error {rms_4000_um:.2f} um >= 20 um"
    assert rms_4000_um < rms_400_um * 0.25, f"4000 PPR ({rms_4000_um:.2f} um) should beat 400 PPR ({rms_400_um:.2f} um)"


def _simulate_2nd_order_vibration(cmd_deg: np.ndarray, dt_s: float, freq_hz: float, zeta: float = 0.035) -> float:
    """Exact sub-stepped 2nd-order lightly damped plant response -> peak-to-peak residual oscillation after stop."""
    wn = 2.0 * math.pi * freq_hz
    sub = 20
    h = dt_s / sub
    x = float(cmd_deg[0])
    v = 0.0
    n_cmd = len(cmd_deg)
    # Append 0.35 s hold at final target to measure free residual vibration
    hold_steps = int(round(0.35 / dt_s))
    res_samples = []
    for k in range(n_cmd + hold_steps):
        u0 = float(cmd_deg[k]) if k < n_cmd else float(cmd_deg[-1])
        u1 = float(cmd_deg[k + 1]) if k + 1 < n_cmd else float(cmd_deg[-1])
        for s in range(sub):
            frac = (s + 0.5) / sub
            u = u0 + frac * (u1 - u0)
            a = wn * wn * (u - x) - 2.0 * zeta * wn * v
            v += a * h
            x += v * h
        if k >= n_cmd:
            res_samples.append(x - float(cmd_deg[-1]))
    arr = np.asarray(res_samples, dtype=np.float64)
    return float(np.max(arr) - np.min(arr))


def test_unified_zvd_shaper_suppresses_vibration_over_80pct_and_keeps_geometry():
    """Verify ZVD shaper suppresses >=80% residual oscillation at 16.60 Hz and +-15% detuning."""
    from modules import dh_nghich, dh_thuan, thong_so_robot as ts, trajectory

    dt = 0.005
    # Fast 0.18 s ramp-step on Joint 2 to excite 16.60 Hz mode
    n_ramp = 36
    q_ramp = np.linspace(0.0, 25.0, n_ramp + 1, dtype=np.float64)
    q_hold = np.full(20, 25.0, dtype=np.float64)
    q_cmd = np.concatenate((q_ramp, q_hold))

    q_zvd = trajectory.apply_unified_zvd_shaper(q_cmd, dt, f_nom_hz=16.60, zeta=0.035)
    assert q_zvd[0] == pytest.approx(q_cmd[0])
    assert q_zvd[-1] == pytest.approx(q_cmd[-1])

    for test_f in (16.60, 16.60 * 0.85, 16.60 * 1.15):
        vib_raw = _simulate_2nd_order_vibration(q_cmd, dt, test_f, zeta=0.035)
        vib_zvd = _simulate_2nd_order_vibration(q_zvd, dt, test_f, zeta=0.035)
        atten = 1.0 - (vib_zvd / max(vib_raw, 1e-12))
        assert atten >= 0.80, f"ZVD attenuation at {test_f:.2f} Hz was {atten*100:.1f}% < 80%"

    # 3D straight-line TCP trajectory through ZVD should stay strictly collinear on XY line
    T_home = dh_thuan.fk_all(ts.Q_HOME_RAD)[6]
    p0 = T_home[:3, 3].copy()
    p1 = p0 + np.array([60.0, -40.0, 0.0])
    s = np.linspace(0.0, 1.0, 81)
    P_line = p0[None, :] + s[:, None] * (p1 - p0)[None, :]
    Rs = np.broadcast_to(T_home[:3, :3], (81, 3, 3)).copy()
    Q_all, valid = dh_nghich.ik_batch_6dof((Rs, P_line), q_ref=ts.Q_HOME_RAD)
    Q_line, _, _ = dh_nghich.viterbi_ik_branch_select(Q_all, valid, q0=ts.Q_HOME_RAD)
    Q_zvd = trajectory.apply_unified_zvd_shaper(np.degrees(Q_line), dt, f_nom_hz=16.60, zeta=0.035)
    P_zvd = dh_thuan.fk_batch(np.radians(Q_zvd))
    line_dir = (p1 - p0) / np.linalg.norm(p1 - p0)
    perp = np.cross(P_zvd - p0[None, :], line_dir[None, :])
    max_perp_mm = float(np.max(np.linalg.norm(perp, axis=1)))
    assert max_perp_mm < 0.05, f"Unified 6-axis ZVD distorted straight line by {max_perp_mm:.4f} mm"


def test_toppra_nema23_45v_and_brush_lag_compensation():
    """Verify NEMA23 45V torque curve, TOPP-RA feasibility, and brush lag XY offset."""
    from modules import thong_so_robot as ts, trajectory

    t0 = trajectory.nema23_torque_avail_45v(0.0)
    t5 = trajectory.nema23_torque_avail_45v(5.0)
    t10 = trajectory.nema23_torque_avail_45v(10.0)
    assert t0 == pytest.approx(0.75 * 2.20)
    assert t5 >= t10 >= 0.0
    assert t0 >= t5 > 0.0

    # TOPP-RA over a smooth multi-axis sweep
    u = np.linspace(0.0, 1.0, 41)
    q_path = np.tile(np.asarray(ts.Q_HOME_DO, dtype=np.float64), (len(u), 1))
    q_path[:, 0] += 30.0 * np.sin(math.pi * u)
    q_path[:, 1] += -15.0 * (1.0 - np.cos(math.pi * u)) * 0.5
    q_path[:, 2] += 18.0 * np.sin(math.pi * u)

    toppra = trajectory.toppra_time_parameterize(q_path, dt_s=0.01)
    assert toppra["duration_s"] > 0.05
    assert toppra["q_deg"][0] == pytest.approx(q_path[0])
    assert toppra["q_deg"][-1] == pytest.approx(q_path[-1])
    max_rps = np.max(np.abs(toppra["motor_rps"]), axis=0)
    assert np.all(max_rps <= np.asarray(ts.SAFE_MOTOR_RPS_45V) * 1.05 + 1e-3)
    motor_acc_rps2 = np.gradient(toppra["motor_rps"], toppra["t"], axis=0)
    assert np.all(np.max(np.abs(motor_acc_rps2), axis=0) <= np.asarray(ts.SAFE_MOTOR_ACCEL_RPS2_45V) * 1.05 + 1e-3)

    # 180-deg reversal vertex & 2-point path in TOPP-RA
    q_rev = np.tile(np.asarray(ts.Q_HOME_DO, dtype=np.float64), (3, 1))
    q_rev[1, 0] += 20.0
    t_rev = trajectory.toppra_time_parameterize(q_rev, dt_s=0.01)
    assert t_rev["duration_s"] > 0.05 and t_rev["sd"][0] == pytest.approx(0.0) and t_rev["sd"][-1] == pytest.approx(0.0)
    q_2pt = np.tile(np.asarray(ts.Q_HOME_DO, dtype=np.float64), (2, 1))
    q_2pt[1, 2] += 12.0
    t_2pt = trajectory.toppra_time_parameterize(q_2pt, dt_s=0.01)
    assert t_2pt["duration_s"] > 0.05 and len(t_2pt["q_deg"]) >= 2

    # Brush lag compensation
    P_stroke = np.column_stack((
        np.linspace(300.0, 360.0, 21),
        np.linspace(-20.0, 20.0, 21),
        np.full(21, 50.0),
    ))
    P_comp = trajectory.apply_brush_lag_compensation(P_stroke, lag_mm=3.5)
    assert P_comp.shape == P_stroke.shape
    assert np.allclose(P_comp[:, 2], P_stroke[:, 2])
    assert P_comp[0] == pytest.approx(P_stroke[0])
    assert P_comp[-1] == pytest.approx(P_stroke[-1])
    mid_shift = np.linalg.norm(P_comp[10, :2] - P_stroke[10, :2])
    assert 0.5 < mid_shift <= 3.5 + 1e-9

    # Brush lag on Z=15mm air travel + vertical plunge/lift (dXY == 0 at air & first paper touch)
    P_air = np.array([
        [350.0, 0.0, 15.0],
        [350.0, 0.0, 15.0],
        [350.0, 0.0, 0.0],
        [370.0, 0.0, 0.0],
        [390.0, 0.0, 0.0],
        [410.0, 0.0, 0.0],
        [410.0, 0.0, 15.0],
    ], dtype=np.float64)
    P_air_comp = trajectory.apply_brush_lag_compensation(P_air, lag_mm=3.0)
    assert np.allclose(P_air_comp[:3, :2], P_air[:3, :2], atol=1e-12)
    assert np.allclose(P_air_comp[6, :2], P_air[6, :2], atol=1e-12)
    assert np.linalg.norm(P_air_comp[4, :2] - P_air[4, :2]) == pytest.approx(3.0, abs=1e-6)

    # 2-point straight Excel stroke via excel_cycle with brush_lag_mm
    raw_2pt = {
        "worksheet": "Straight2",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array([[370.0, -20.0, 290.0], [400.0, 20.0, 290.0]], dtype=np.float64),
        "input_RPY": np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 0.0]], dtype=np.float64),
        "input_rows": np.array([2, 3], dtype=np.int64),
    }
    info_2 = {}
    pts_2 = trajectory.excel_cycle(
        "", spacing_mm=2.0, steps_per_degree=ts.steps_per_degree_for_ppr(4000.0),
        info=info_2, raw_data=raw_2pt, enable_zvd=True, brush_lag_mm=2.5, pulses_per_rev=4000.0,
    )
    assert len(pts_2) > 20 and "q_raw" in info_2
    with pytest.raises(ValueError):
        trajectory.apply_brush_lag_compensation(P_stroke, lag_mm=-0.5)


def test_excel_cycle_toppra_zvd_brush_lag_4000ppr_e2e():
    """Verify excel_cycle E2E with TOPP-RA + ZVD + brush lag + 4000 PPR + encode_pvt_stream."""
    from modules import protocol, thong_so_robot as ts, trajectory

    spd_4000 = ts.steps_per_degree_for_ppr(4000.0)
    raw_stroke = {
        "worksheet": "TestStroke",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array(
            [
                [380.0, -30.0, 290.0],
                [400.0, 0.0, 290.0],
                [410.0, 30.0, 290.0],
                [390.0, 45.0, 295.0],
            ],
            dtype=np.float64,
        ),
        "input_RPY": np.array(
            [
                [180.0, 0.0, 0.0],
                [180.0, 0.0, 0.0],
                [180.0, 0.0, 0.0],
                [180.0, 0.0, 0.0],
            ],
            dtype=np.float64,
        ),
        "input_rows": np.array([2, 3, 4, 5], dtype=np.int64),
    }
    info = {}
    pts = trajectory.excel_cycle(
        "",
        spacing_mm=2.0,
        dt_s=0.01,
        steps_per_degree=spd_4000,
        info=info,
        raw_data=raw_stroke,
        enable_toppra=True,
        enable_zvd=True,
        zvd_f_hz=16.60,
        zvd_zeta=0.035,
        brush_lag_mm=2.5,
        pulses_per_rev=4000.0,
    )
    arr = np.asarray(pts, dtype=np.float64)
    assert arr.ndim == 2 and arr.shape[1] == 7 and len(arr) > 20
    assert arr[0, 1:7] == pytest.approx(ts.Q_HOME_DO, abs=1e-6)
    assert arr[-1, 1:7] == pytest.approx(ts.Q_HOME_DO, abs=1e-6)

    encoded = trajectory.encode_pvt_stream(arr, spd_4000, apply_zvd=False)
    frames = encoded["frames"]
    assert len(frames) == len(arr) - 1
    assert all(len(f) == 60 for f in frames)

    dec = protocol.Decoder()
    parsed = dec.feed(b"".join(frames), final=True)
    assert dec.bad == 0 and dec.crc_errors == 0
    assert len(parsed) == len(frames)

    dp_sum = np.zeros(6, dtype=np.int64)
    for dt_sl, dp_t, _, _ in encoded["pvt_segments"]:
        assert 800 <= dt_sl <= 24000
        dp_sum += np.asarray(dp_t, dtype=np.int64)
    assert np.array_equal(dp_sum, np.zeros(6, dtype=np.int64))

    assert "q_raw" in info
    durs = info["optimized_durations"]
    req_durs = tuple(round(x * 1.1, 3) for x in durs)
    rates_4k = [r * 4000.0 for r in ts.SAFE_MOTOR_RPS_45V]
    accels_4k = [a * 4000.0 for a in ts.SAFE_MOTOR_ACCEL_RPS2_45V]
    ret_pts, ret_segs, _ = trajectory.retime_phases(
        pts, durs, req_durs, spd_4000, max_rate=rates_4k, max_accel=accels_4k, allow_above_hardware=True,
    )
    chk = trajectory.verify_cycle_closure_and_duration_determinism_fast(
        ret_pts, segments=ret_segs, steps_per_degree=spd_4000,
        target_duration_s=sum(req_durs), max_rate=rates_4k, max_accel=accels_4k,
    )
    assert chk["all_deterministic_ok"] is True and chk["cyclic_zero_pulse_ok"] is True


def test_main_c_d2_sram_mpu_pvt_exti0_and_dma_priority_invariants():
    """Verify main.c places DMA buffers in D2 SRAM1/2, inits MPU, sets PL=VeryHigh, handles 0x26 & EXTI0."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")

    # D2 SRAM1/2 & DTCM section placement macros and buffer attributes
    assert re.search(r'#define\s+ROBOT_SEC_D2_SRAM1\s+__attribute__\(\(section\("\.d2_sram1"\),\s*aligned\(32\)\)\)', src)
    assert re.search(r'#define\s+ROBOT_SEC_D2_SRAM2\s+__attribute__\(\(section\("\.d2_sram2"\),\s*aligned\(32\)\)\)', src)
    assert re.search(r'#define\s+ROBOT_SEC_DTCM\s+__attribute__\(\(section\("\.dtcm(?:\.hot)?"\),\s*aligned\(8\)\)\)', src)
    for buf_pat in (
        r"step_wave\[STEP_DMA_PORTS\]\[PVT_DMA_SLOTS\]\s+ROBOT_SEC_D2_SRAM1",
        r"dma_reset\[8\]\s+ROBOT_SEC_D2_SRAM1",
        r"rx_ring\[(?:2048|8192)\]\s+ROBOT_SEC_D2_SRAM2",
        r"tx_ring\[2048\]\s+ROBOT_SEC_D2_SRAM2",
        r"ctrl_tx_ring\[256\]\s+ROBOT_SEC_D2_SRAM2",
        r"pvt_axes\[AXES\]\s+ROBOT_SEC_DTCM",
    ):
        assert re.search(buf_pat, src), f"Missing section placement: {buf_pat}"

    # D2 SRAM1/2 clocks, MPU TEX Level 1 Non-Cacheable 32KB at 0x30000000, and call from main()
    assert "RCC_AHB2ENR_SRAM1EN" in src
    assert "RCC_AHB2ENR_SRAM2EN" in src
    assert "MPU_TEX_LEVEL1" in src
    assert "0x30000000U" in src
    assert "MPU_REGION_SIZE_32KB" in src
    assert re.search(r"int\s+main\s*\(\s*void\s*\).*?Motion_Init_D2_Memory_And_MPU\(\s*\)\s*;", src, flags=re.S)

    # DMA1 STEP streams use Very High priority (DMA_SxCR_PL -> PL[1:0]=11b) & NVIC hierarchy
    assert "DMA_SxCR_PSIZE_1|DMA_SxCR_MSIZE_1|DMA_SxCR_PL;" in src
    assert "NVIC_SetPriority(DMA1_Stream4_IRQn,0);" in src
    assert "NVIC_SetPriority(EXTI0_IRQn, 0);" in src
    assert "NVIC_SetPriority(TIM6_DAC_IRQn,1);" in src

    # ROBOT_PVT (0x26) Q17.46 Cubic Hermite handler + 2.5 us slot ARR + EXTI0 E-STOP ISR
    assert "ROBOT_PVT=0x26u" in src
    assert "if(type == ROBOT_PVT) return (size == 52u);" in src
    assert "#define TIM8_PVT_SLOT_ARR 686u" in src
    assert "pvt_compute_cubic_q46" in src
    assert "case ROBOT_PVT:" in src
    assert "dma_fill_half_pvt" in src
    assert re.search(
        r"void\s+EXTI0_IRQHandler\s*\(\s*void\s*\).*?EXTI->PR1\s*=\s*EXTI_PR1_PR0;.*?TIM8->BDTR\s*&=\s*~TIM_BDTR_MOE;.*?stop_now\(\);",
        src,
        flags=re.S,
    )


def test_main_c_arm_none_eabi_gcc_compile_zero_warnings():
    """Compile STM32 main.c using arm-none-eabi-gcc (-O2 -Wall -Wextra) with 0 errors and 0 warnings."""
    import shutil
    import tempfile

    bat_text = (_ENCODER_DIR / "build_stm32.bat").read_text(encoding="utf-8", errors="ignore")
    m_gcc = re.search(r'set\s+"GCC_DIR=([^"]+)"', bat_text)
    gcc_exe = Path(m_gcc.group(1)) / "arm-none-eabi-gcc.exe" if m_gcc else None
    if gcc_exe is None or not gcc_exe.is_file():
        found = shutil.which("arm-none-eabi-gcc.exe") or shutil.which("arm-none-eabi-gcc")
        assert found, "arm-none-eabi-gcc not found"
        gcc_exe = Path(found)

    with tempfile.TemporaryDirectory() as td:
        out_obj = Path(td) / "main.o"
        cmd = [
            str(gcc_exe),
            str(_MAIN_C_PATH),
            "-mcpu=cortex-m7",
            "-std=gnu11",
            "-g3",
            "-DDEBUG",
            "-DUSE_PWR_LDO_SUPPLY",
            "-DUSE_HAL_DRIVER",
            "-DSTM32H723xx",
            "-c",
            f"-I{_ENCODER_DIR / 'Core' / 'Inc'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'STM32H7xx_HAL_Driver' / 'Inc'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'STM32H7xx_HAL_Driver' / 'Inc' / 'Legacy'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'CMSIS' / 'Device' / 'ST' / 'STM32H7xx' / 'Include'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'CMSIS' / 'Include'}",
            "-O2",
            "-Wall",
            "-Wextra",
            "-ffunction-sections",
            "-fdata-sections",
            "--specs=nano.specs",
            "-mfpu=fpv5-d16",
            "-mfloat-abi=hard",
            "-mthumb",
            "-o",
            str(out_obj),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
        assert res.returncode == 0, f"GCC compile failed (rc={res.returncode}):\n{res.stderr}"
        assert res.stderr.strip() == "", f"Expected 0 warnings, got:\n{res.stderr}"
        assert out_obj.is_file() and out_obj.stat().st_size > 0


@pytest.fixture(scope="module")
def headless_app():
    import realtime

    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        yield app
    finally:
        try:
            app._close()
        except Exception:
            try:
                root.destroy()
            except Exception:
                pass


def test_realtime_headless_controls_ppr_nema23_zvd_toppra_lag_baud(headless_app):
    """Verify headless GUI widgets, 400/4000 PPR switch, NEMA23 45V preset, ZVD/TOPP-RA/PVT/lag/baud."""
    from modules import thong_so_robot as ts

    app = headless_app
    # Defaults & widget existence (Mục 17.4: HBS57 400..6400 + K6 riêng)
    assert app.motor_ppr_var.get() == "400"
    assert app.k6_ppr_var.get() == "Theo chung"
    assert tuple(app.motor_ppr_selector.cget("values")) == (
        "400", "800", "1000", "1600", "3200", "4000", "6400"
    )
    assert tuple(app.k6_ppr_selector.cget("values")) == (
        "Theo chung", "400", "800", "1000", "1600", "3200", "4000", "6400"
    )
    assert app.use_pvt_var.get() is True
    assert app.use_host_q46_var.get() is True
    assert app.use_adaptive_pvt_var.get() is True
    assert app.use_zvd_var.get() is False
    assert app.use_toppra_var.get() is False
    assert app.brush_lag_var.get() == "0.0"
    assert app.baud_rate.get() == "460800"
    assert tuple(app.baud_selector.cget("values")) == ("460800", "921600", "2000000")
    assert app.btn_preset_safe_45v is not None
    assert app.chk_use_pvt is not None
    assert app.chk_use_zvd is not None
    assert app.chk_use_toppra is not None
    assert app.entry_brush_lag is not None

    # 400 -> 4000 -> 400 PPR switching updates step_entry scales exactly 10x and back
    spd_4000 = app.set_motor_ppr("4000")
    assert app.motor_ppr_var.get() == "4000"
    assert spd_4000 == pytest.approx(ts.steps_per_degree_for_ppr(4000.0), rel=1e-9)
    for idx, sv in enumerate(app.step_entry):
        assert float(sv.get()) == pytest.approx(spd_4000[idx], abs=1e-5)

    spd_1600 = app.set_motor_ppr("1600")
    assert app.motor_ppr_var.get() == "1600"
    assert spd_1600 == pytest.approx(ts.steps_per_degree_for_ppr(1600.0), rel=1e-9)

    spd_400 = app.set_motor_ppr("400")
    assert app.motor_ppr_var.get() == "400"
    assert spd_400 == pytest.approx(ts.steps_per_degree_for_ppr(400.0), rel=1e-9)
    app.set_k6_motor_ppr("3200")
    assert app._get_axis_pprs() == (400.0, 400.0, 400.0, 400.0, 400.0, 3200.0)
    app.set_k6_motor_ppr("Theo chung")
    with pytest.raises(ValueError):
        app.set_motor_ppr("1500")

    # NEMA23 45V preset fills Vmax & Amax entries
    v_lim, a_lim = app.apply_safe_nema23_45v_limits(validate_now=False)
    assert tuple(v_lim) == pytest.approx(ts.SAFE_MOTOR_RPS_45V)
    assert [float(e.get()) for e in app.trajectory_vmax_entries] == pytest.approx(list(ts.SAFE_MOTOR_RPS_45V))
    assert [float(e.get()) for e in app.trajectory_amax_entries] == pytest.approx(list(ts.SAFE_MOTOR_ACCEL_RPS2_45V))

    # Brush lag validation, motion options, baud 921600, and excel_cycle option forwarding
    app.brush_lag_var.set("2.75")
    assert app._get_brush_lag_mm() == pytest.approx(2.75)
    app.brush_lag_var.set("-0.1")
    with pytest.raises(ValueError):
        app._get_brush_lag_mm()
    app.brush_lag_var.set("7.0")
    with pytest.raises(ValueError):
        app._get_brush_lag_mm()
    app.brush_lag_var.set("2.5")

    app.use_pvt_var.set(True)
    app.use_zvd_var.set(True)
    app.use_toppra_var.set(True)
    app.baud_rate.set("921600")
    app._on_baud_selected()
    assert app.baud_rate.get() == "921600"

    opts = app._get_motion_options()
    assert opts == (400, True, True, True, 2.5)
    mi = app._build_motion_mode_info(ppr=4000, use_pvt=True, use_zvd=True, use_toppra=True, lag_mm=2.5)
    assert mi["mode"] == "PVT Q17.46 (0x26)"
    assert mi["shaper"] == "ZVD 16.6Hz"
    assert mi["planner"] == "TOPP-RA"
    assert mi["slot_us"] == pytest.approx(2.5)
    summary = app._format_motion_mode_summary(mi)
    assert "PVT Q17.46 (0x26)" in summary and "4000 PPR" in summary and "ZVD 16.6Hz" in summary and "TOPP-RA" in summary

    # Restore clean defaults on shared module-scoped app
    app.use_pvt_var.set(False)
    app.use_zvd_var.set(False)
    app.use_toppra_var.set(False)
    app.brush_lag_var.set("0.0")
    app.baud_rate.set("460800")


def test_realtime_pvt_no_double_016_scale_and_no_high_speed_clip(headless_app):
    """Verify realtime.py applies 0.16 velocity scale once and preserves >32767 steps/s at 4000 PPR."""
    from modules import thong_so_robot as ts, trajectory

    app = headless_app
    # 1) Moderate speed (<= 32767 steps/s): 0.16 must NOT be applied twice
    spd_400 = ts.steps_per_degree_for_ppr(400.0)
    # Joint 3 (1000/9 steps/deg): 90 deg/s = 10,000 steps/s -> wire v_q must be round(10000 * 0.16) = 1600
    pts_mod = [
        [0.00, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0],
        [0.01, 0.0, 90.0, 0.9, 0.0, -90.0, 0.0],
        [0.02, 0.0, 90.0, 1.8, 0.0, -90.0, 0.0],
    ]
    segs_mod = app._call_to_pvt_segments(trajectory.to_pvt_segments, pts_mod, spd_400, (50000.0,) * 6)
    pl_mod = app._prepack_pvt_payloads(segs_mod)
    assert len(pl_mod) == len(segs_mod) * 52
    unpacked_mod = struct.unpack("<I6i6h6h", pl_mod[:52])
    assert unpacked_mod[0] == 4000
    assert unpacked_mod[1 + 2] == 100
    # 10,000 * 0.16 = 1600 (if 0.16 were applied twice it would be ~256!)
    assert unpacked_mod[13 + 2] == 1600

    # 2) High speed 4000 PPR (100,000 steps/s < 200,000 Hz): wire v_q must be round(100000 * 0.16) = 16000
    spd_4000 = ts.steps_per_degree_for_ppr(4000.0)
    segs_hi = app._call_to_pvt_segments(trajectory.to_pvt_segments, pts_mod, spd_4000, (200000.0,) * 6)
    pl_hi = app._prepack_pvt_payloads(segs_hi)
    unpacked_hi = struct.unpack("<I6i6h6h", pl_hi[:52])
    assert unpacked_hi[1 + 2] == 1000
    assert unpacked_hi[13 + 2] == 16000


def test_realtime_excel_cycle_options_and_tk_cleanup():
    """Verify _call_excel_cycle_with_options forwarding and zero leaked Tk windows on close."""
    import tkinter as tk
    import realtime
    from modules import thong_so_robot as ts

    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        spd_4000 = app.set_motor_ppr("4000")
        rates = tuple(r * 4000.0 for r in ts.SAFE_MOTOR_RPS_45V)
        accels = tuple(a * 4000.0 for a in ts.SAFE_MOTOR_ACCEL_RPS2_45V)
        raw_stroke = {
            "worksheet": "GuiOpt",
            "xyz_columns": ("X", "Y", "Z"),
            "removed_duplicate_rows": [],
            "input_P": np.array([[380.0, -25.0, 290.0], [400.0, 0.0, 290.0], [390.0, 25.0, 292.0]], dtype=np.float64),
            "input_RPY": np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 0.0], [180.0, 0.0, 0.0]], dtype=np.float64),
            "input_rows": np.array([2, 3, 4], dtype=np.int64),
        }
        info = {}
        pts = app._call_excel_cycle_with_options(
            "", 2.5, spd_4000, info, rates, accels, raw_stroke,
            ppr=4000, use_pvt=True, use_zvd=True, use_toppra=True, lag_mm=2.0,
        )
        assert len(pts) > 20
        assert info.get("zvd_enabled") is True
        assert info.get("toppra_enabled") is True
        assert info.get("brush_lag_mm") == pytest.approx(2.0)
    finally:
        app._close()
    with pytest.raises(tk.TclError):
        root.winfo_exists()


def test_realtime_cold_importtime_under_650ms():
    """Verify cold-parse importtime for realtime.py is strictly < 650 ms (min of 3 runs)."""
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    samples = []
    for _ in range(3):
        proc = subprocess.run(
            [sys.executable, "-B", "-X", "importtime", "-c", "import realtime"],
            cwd=str(_PYTHON_DIR),
            env=env,
            capture_output=True,
            text=True,
            timeout=15,
            check=True,
        )
        m = re.search(r"import time:\s+\d+\s+\|\s+(\d+)\s+\|\s+realtime\b", proc.stderr)
        assert m is not None, f"Missing importtime for realtime in:\n{proc.stderr}"
        samples.append(int(m.group(1)) / 1000.0)
    assert min(samples) < 650.0, f"realtime min cold importtime {min(samples):.2f} ms >= 650 ms (runs={samples})"


def test_plot_data_motion_mode_badge_formatting():
    """Verify plot_data.format_motion_mode_badge & views transfer helpers handle PVT/ZVD/TOPP-RA telemetry metadata."""
    from modules import plot_data

    assert plot_data.format_motion_mode_badge(None) == ""
    badge = plot_data.format_motion_mode_badge(
        {"mode": "PVT Q17.46 (0x26)", "shaper": "ZVD 16.6 Hz", "planner": "TOPP-RA", "ppr": 4000, "slot_us": 2.5}
    )
    assert "PVT Q17.46" in badge
    assert "ZVD 16.6 Hz" in badge
    assert "TOPP-RA" in badge
    assert "4000 PPR" in badge
    assert "2.5" in badge


def test_pause_high_speed_4000ppr_payload_firmware_and_no_auto_resume_after_1200ms(headless_app):
    """Verify high-speed PAUSE payload (100k+ step/s^2), main.c PVT_MAX_ACCEL_HZ_S, and >1.2s pause hold."""
    import time
    from modules import protocol

    pl = protocol.pause_payload([100000] * 6)
    assert len(pl) == 24
    assert struct.unpack("<6I", pl) == (100000,) * 6
    assert len(protocol.pause_payload([200000] * 6)) == 24
    with pytest.raises(ValueError):
        protocol.pause_payload([200001] * 6)

    main_src = _MAIN_C_PATH.read_text(encoding="utf-8")
    assert "uint32_t max_pause_cap = dma_pvt_mode ? PVT_MAX_ACCEL_HZ_S : ACCEL_LIMIT_HZ_S;" in main_src

    app = headless_app
    sent_cmds = []
    orig_send = app._send
    orig_ping = app._is_ping_link_active
    saved_state = {
        k: app.__dict__.get(k)
        for k in (
            "app_version", "faults", "running", "paused", "pausing", "_pause_ack_seq",
            "on", "last_status", "run_motor_accels", "_pause_cmd_latch_until",
            "pending", "_resume_seq", "_paused_stream_index", "_host_pause_latched",
            "queue_estimate", "firmware_moving", "t_paused", "_pause_started_at",
            "_pause_duration_accum", "_pause_mcu_started_at", "_pause_mcu_accum",
        )
    }
    orig_link_latched = app.link.__dict__.get("_host_pause_latched", False)
    try:
        app.app_version = 31
        app.faults = 0
        app.running = True
        app.paused = False
        app.pausing = False
        app._pause_ack_seq = None
        app.on = True
        now = time.monotonic()
        app.last_status = now
        app.run_motor_accels = (100000, 100000, 100000, 100000, 100000, 100000)
        app._is_ping_link_active = lambda: True

        def _fake_send(kind, payload=b""):
            sent_cmds.append((kind, payload))
            return len(sent_cmds)

        app._send = _fake_send
        app._pause()
        assert len(sent_cmds) == 1 and sent_cmds[0][0] == protocol.PAUSE
        assert struct.unpack("<6I", sent_cmds[0][1]) == (100000,) * 6
        assert app.pausing is True
        assert app._host_pause_latched is True and app.link._host_pause_latched is True

        # Even if STM32 STATUS omits flags 64/128 past >1.2s, Link/host pause latch stays held without RESUME
        st_no_flag = {
            "uptime_ms": 4900, "flags": 8 | 1, "faults": 0,
            "encoder": (0,) * 6, "commanded": (0,) * 6, "queued": 2,
            "firmware_version": 31, "brake_released": True,
        }
        app.link.stream_segments = [(10000, (0,) * 6)]
        app.link.stream_paused = False
        app.link.stream_pausing = True
        status_raw = struct.pack("<IBB6i6iHB", 4900, 9, 0, *(0,) * 6, *(0,) * 6, 2, 31)
        app.link.observe_packet(protocol.STATUS, 0, status_raw, now + 1.5)
        assert app.link.stream_pausing is True
        assert app._host_pause_latched is True

        # STM32 confirms PAUSE (flags bit 6 = 64) and >1.2s elapses without RESUME
        st_paused = {**st_no_flag, "uptime_ms": 5000, "flags": 64 | 1}
        app._status(st_paused, now + 0.1)
        assert app.paused is True and app.pausing is False
        app._status({**st_paused, "uptime_ms": 6500}, now + 1.5)
        assert app.paused is True
        assert all(c[0] != protocol.RESUME for c in sent_cmds)

        # Explicit _resume clears host pause latch
        app._resume()
        assert app._host_pause_latched is False and app.link._host_pause_latched is False
        assert any(c[0] == protocol.RESUME for c in sent_cmds)
    finally:
        app.link.stream_segments = None
        app.link.stream_pausing = False
        app.link.stream_paused = False
        app.link._host_pause_latched = orig_link_latched
        app._send = orig_send
        app._is_ping_link_active = orig_ping
        for k, v in saved_state.items():
            setattr(app, k, v)


def test_4000ppr_retime_phases_and_manual_allow_above_hardware():
    """Verify retime_phases and manual.plan_manual accept 4000 PPR + 100,000 step/s^2 with allow_above_hardware=True."""
    from modules import manual, thong_so_robot as ts, trajectory

    spd_4000 = ts.steps_per_degree_for_ppr(4000.0)
    rates = [r * 4000.0 for r in ts.SAFE_MOTOR_RPS_45V]
    accels = [100000.0] * 6
    raw_stroke = {
        "worksheet": "Ret4000",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array([[380.0, -25.0, 290.0], [400.0, 0.0, 290.0], [390.0, 25.0, 292.0]], dtype=np.float64),
        "input_RPY": np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 0.0], [180.0, 0.0, 0.0]], dtype=np.float64),
        "input_rows": np.array([2, 3, 4], dtype=np.int64),
    }
    info = {}
    pts = trajectory.excel_cycle(
        "", 2.5, steps_per_degree=spd_4000, info=info,
        max_rate=rates, max_accel=accels, allow_above_hardware=True,
        raw_data=raw_stroke, enable_zvd=False, pulses_per_rev=4000.0,
    )
    durs = info["optimized_durations"]
    req_durs = tuple(round(x * 1.1, 3) for x in durs)
    ret_pts, ret_segs, counts = trajectory.retime_phases(
        pts, durs, req_durs, spd_4000, max_rate=rates, max_accel=accels, allow_above_hardware=True,
    )
    assert len(ret_pts) >= 10 and len(ret_segs) == len(ret_pts) - 1
    assert sum(counts) == len(ret_segs)
    assert ret_pts[-1][0] == pytest.approx(sum(req_durs), abs=1e-6)

    q_start = [0.0, 90.0, 0.0, 0.0, -90.0, 0.0]
    q_end = [0.0, 90.0, 10.0, 0.0, -90.0, 0.0]
    m_pts, m_segs = manual.plan_manual(
        q_start, q_end, spd_4000, [100.0] * 6, [400.0] * 6,
        motor_rate_steps=100000.0, motor_accel_steps=100000.0,
        pulses_per_rev=4000.0, allow_above_hardware=True,
    )
    assert len(m_pts) >= 2 and len(m_segs) == len(m_pts) - 1
    with pytest.raises(ValueError):
        manual.plan_manual(
            q_start, q_end, spd_4000, [100.0] * 6, [400.0] * 6,
            motor_rate_steps=100000.0, motor_accel_steps=100000.0,
            pulses_per_rev=4000.0, allow_above_hardware=False,
        )


def test_robot_set_baud_0x27_roundtrip_and_pre_zvd_points_comparison():
    """Verify ROBOT_SET_BAUD (0x27) Decoder round-trip (460800/921600) and pre_zvd_points vs post-ZVD."""
    import realtime
    from modules import protocol, thong_so_robot as ts, trajectory

    assert protocol.ROBOT_SET_BAUD == 0x27
    dec = protocol.Decoder()
    for baud in (460800, 921600):
        frame_bytes = protocol.pack_set_baud(baud, seq=11)
        decoded = dec.feed(frame_bytes)
        assert len(decoded) == 1
        kind, seq, payload = decoded[0]
        assert kind == 0x27 and seq == 11
        assert struct.unpack("<I", payload)[0] == baud
    with pytest.raises(ValueError):
        protocol.pack_set_baud(115200)

    spd_4000 = ts.steps_per_degree_for_ppr(4000.0)
    rates = [r * 4000.0 for r in ts.SAFE_MOTOR_RPS_45V]
    accels = [a * 4000.0 for a in ts.SAFE_MOTOR_ACCEL_RPS2_45V]
    raw_stroke = {
        "worksheet": "ZvdCmp",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array([[380.0, -25.0, 290.0], [400.0, 0.0, 290.0], [390.0, 25.0, 292.0]], dtype=np.float64),
        "input_RPY": np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 0.0], [180.0, 0.0, 0.0]], dtype=np.float64),
        "input_rows": np.array([2, 3, 4], dtype=np.int64),
    }
    info = {}
    pts_zvd = trajectory.excel_cycle(
        "", 2.5, steps_per_degree=spd_4000, info=info,
        max_rate=rates, max_accel=accels, allow_above_hardware=True,
        raw_data=raw_stroke, enable_zvd=True, pulses_per_rev=4000.0,
    )
    assert "pre_zvd_points" in info
    pre_q = realtime.App._extract_pre_zvd_from_info(info)
    post_q = np.asarray(pts_zvd, dtype=np.float64)[:, 1:7]
    assert pre_q is not None and pre_q.ndim == 2 and pre_q.shape[1] == 6
    assert post_q.shape[0] >= pre_q.shape[0]
    assert np.max(np.abs(pre_q - post_q[: pre_q.shape[0]])) > 1e-3
    assert np.allclose(pre_q[0], post_q[0], atol=1e-9)
    assert np.allclose(pre_q[-1], post_q[-1], atol=1e-9)


def test_plot_data_dothikhop_decimation_over_1500_with_q_raw():
    """Verify DoThiKhop('vi_tri').set_data with n=2000 (>1500) populates plotted lines & q_raw."""
    import realtime
    from modules import plot_data

    root = realtime.create_root()
    root.withdraw()
    try:
        dk = plot_data.DoThiKhop("vi_tri", master=root)
        t_arr = np.linspace(0.0, 2.0, 2000)
        qc = np.column_stack([np.sin(t_arr + i) for i in range(6)])
        qr = np.column_stack([np.cos(t_arr + i) for i in range(6)])
        dk.set_data(t_arr, q_calc=qc, q_raw=qr, raw_times=t_arr)
        for i in range(6):
            assert len(dk.lines[i]["calc"].get_xdata()) > 0
            assert len(dk.raw_lines[i].get_xdata()) > 0
            assert dk.raw_lines[i].get_visible() is True
    finally:
        root.destroy()


def test_realtime_headless_fallback_peak_kinematics_ppr_lock_and_calc_state(headless_app):
    """Verify _fallback_pvt_to_move clamp, _calc_peak_kinematics 4000 PPR, manual 4000 PPR MOVE, PPR lock & calc_time_click_state."""
    import time
    import realtime
    from modules import protocol, thong_so_robot as ts

    app = headless_app
    # (b) _calc_peak_kinematics at 4000 PPR vs 400 PPR: 38,000 step/s -> 9.50 rps at 4000 PPR
    segs_38k = [(10000, (380, 0, 0, 0, 0, 0))]
    pk_rps_4k, _ = app._calc_peak_kinematics(segs_38k, ppr=4000)
    pk_rps_400, _ = app._calc_peak_kinematics(segs_38k, ppr=400)
    assert pk_rps_4k == pytest.approx(9.5, abs=1e-9)
    assert pk_rps_400 == pytest.approx(95.0, abs=1e-9)

    saved_running = app.running
    saved_ppr = app.motor_ppr_var.get()
    saved_pvt = app.use_pvt_var.get()
    saved_zvd = app.use_zvd_var.get()
    saved_supports_pvt = app.supports_pvt
    orig_start_stream = app.link.start_stream
    orig_pump = app._pump
    orig_ping = app._is_ping_link_active
    try:
        # (e) set_motor_ppr blocked while running=True
        app.running = False
        app.set_motor_ppr("400")
        app.running = True
        kept_scales = app.set_motor_ppr("4000")
        assert app.motor_ppr_var.get() == "400"
        assert kept_scales == pytest.approx(ts.steps_per_degree_for_ppr(400.0), abs=1e-5)
        app.running = False

        # (f) calc_time_click_state == 0 reset when toggling PVT / ZVD / PPR
        app.calc_time_click_state = 1
        app.use_pvt_var.set(not app.use_pvt_var.get())
        app._limits_edited()
        assert app.calc_time_click_state == 0

        app.calc_time_click_state = 1
        app.use_zvd_var.set(not app.use_zvd_var.get())
        app._limits_edited()
        assert app.calc_time_click_state == 0

        app.calc_time_click_state = 1
        app.set_motor_ppr("4000")
        assert app.calc_time_click_state == 0

        # (a) _fallback_pvt_to_move clamps rates/accels to <= 50,000 / 20,000 for ROBOT_MOVE
        app.use_pvt_var.set(True)
        for e, v in zip(app.trajectory_vmax_entries, ts.SAFE_MOTOR_RPS_45V):
            e.delete(0, "end")
            e.insert(0, str(v * 2.0))
        for e in app.trajectory_amax_entries:
            e.delete(0, "end")
            e.insert(0, "25.0")
        app.raw_d2 = {
            "worksheet": "FB",
            "xyz_columns": ("X", "Y", "Z"),
            "removed_duplicate_rows": [],
            "input_P": np.array([[380.0, -25.0, 290.0], [400.0, 0.0, 290.0], [390.0, 25.0, 292.0]], dtype=np.float64),
            "input_RPY": np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 0.0], [180.0, 0.0, 0.0]], dtype=np.float64),
            "input_rows": np.array([2, 3, 4], dtype=np.int64),
        }
        fb_calls = []
        app.link.start_stream = lambda segs, prepacked_payloads=None, cmd_kind=None: fb_calls.append((list(segs), cmd_kind))
        app._pump = lambda: None
        assert app._fallback_pvt_to_move(seq=12) is True
        assert app.supports_pvt is False and app.use_pvt_var.get() is False
        assert len(fb_calls) == 1 and fb_calls[0][1] == protocol.MOVE
        assert max(app.run_motor_accels) <= 20000
        fb_segs = fb_calls[0][0]
        home_steps = [round(a * s) for a, s in zip(ts.Q_HOME_DO, ts.steps_per_degree_for_ppr(4000.0))]
        fb_pk_rps, fb_pk_acc = app._calc_peak_kinematics(fb_segs, ppr=4000, start_steps=home_steps)
        assert fb_pk_rps * 4000.0 <= 50000.0 + 100.0
        # 1-step integer rounding at 10ms grid allows +1/dt^2 = 10,000 step/s^2 over 20,000
        assert fb_pk_acc * 4000.0 <= 20000.0 + 10000.0 + 1.0
        from modules import trajectory as _traj_chk
        _traj_chk.to_segments(app.points, ts.steps_per_degree_for_ppr(4000.0), max_rate=50000, max_accel=20000, allow_above_hardware=False)

        # (d) 4000 PPR + use_pvt=False manual/home planning checks
        app.running = False
        app.paused = False
        app.pausing = False
        app.firmware_version = realtime.FIRMWARE_VERSION
        app.last_status = time.monotonic()
        app._is_ping_link_active = lambda: True
        app.on = True
        app.faults = 0
        spd_4000 = ts.steps_per_degree_for_ppr(4000.0)
        app.commanded = [round(a * s) for a, s in zip(ts.Q_HOME_DO, spd_4000)]
        app._plan_to([0.0, 90.0, 5.0, 0.0, -90.0, 0.0])
        deadline = time.monotonic() + 3.0
        man_ev = None
        while time.monotonic() < deadline:
            try:
                ev = app.events.get(timeout=0.05)
                if ev[0] == "manual_plan":
                    man_ev = ev
                    break
            except Exception:
                pass
        assert man_ev is not None and man_ev[8] is None and len(man_ev[7]) > 0
    finally:
        app.running = saved_running
        app.supports_pvt = saved_supports_pvt
        app.link.start_stream = orig_start_stream
        app._pump = orig_pump
        app._is_ping_link_active = orig_ping
        app.raw_d2 = None
        app.manual_plan_token = None
        app.set_motor_ppr(saved_ppr)
        app.use_pvt_var.set(saved_pvt)
        app.use_zvd_var.set(saved_zvd)


def test_realtime_headless_pump_stream_done_unlocks_motor_ppr_selector():
    """Verify motor_ppr_selector returns to 'readonly' after _pump() finishes naturally (stream_done=True)."""
    import realtime

    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        app.points = [
            (0.0, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0),
            (0.05, 1.0, 90.0, 0.0, 0.0, -90.0, 0.0),
        ]
        app.segments = [(5000, (10, 0, 0, 0, 0, 0))]
        app.running = True
        app._update_control_buttons_interlock()
        assert str(app.motor_ppr_selector.cget("state")) == "disabled"

        app.link.stream_index = 1
        app.link.stream_done = True
        app.link.stream_error = None
        app._pump()

        assert app.running is False
        assert str(app.motor_ppr_selector.cget("state")) == "readonly", (
            "motor_ppr_selector stuck disabled after _pump() completed (missing _update_control_buttons_interlock())"
        )
    finally:
        app._close()


def test_realtime_headless_extra_graph_window_renders_pre_zvd_q_raw():
    """Verify _open_extra_graph_window renders 'Trước lọc ZVD' (q_raw) when _last_pre_zvd_points has data."""
    import realtime

    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        t_vals = np.linspace(0.0, 0.4, 5)
        q_post = np.column_stack([t_vals * (i + 1) for i in range(6)])
        q_pre = q_post + 2.5
        app.points = [(float(t_vals[k]), *q_post[k]) for k in range(len(t_vals))]
        app._last_pre_zvd_points = q_pre
        app.use_zvd_var.set(True)

        win = app._open_extra_graph_window(initial_mode="Góc", initial_joint="Tất cả 6 khớp")
        axes = list({
            ln.axes
            for row in getattr(win, "_extra_lines_ref", ())
            for ln in row
            if getattr(ln, "axes", None) is not None
        })
        assert len(axes) == 6
        zvd_lines = [
            ln
            for ax in axes
            for ln in ax.get_lines()
            if ("Trước lọc ZVD" in str(ln.get_label()) or "Trước ZVD" in str(ln.get_label()))
            and ln.get_visible()
            and len(ln.get_xdata()) >= len(t_vals)
        ]
        assert len(zvd_lines) == 6, (
            f"_open_extra_graph_window did not render 'Trước lọc ZVD' (q_raw) lines (found {len(zvd_lines)}/6)"
        )
    finally:
        app._close()


def test_brush_lag_compensation_straight_stroke_no_overshoot_snapback():
    """Lock down @Code2: straight 2-point stroke subdivided at 2.0mm with lag=3.5mm has monotonic projection."""
    from modules import trajectory

    for p0, p1 in (
        (np.array([380.0, -10.0, 290.0]), np.array([380.0, 10.0, 290.0])),
        (np.array([370.0, -6.0, 290.0]), np.array([382.0, 6.0, 290.0])),
    ):
        dist = float(np.linalg.norm(p1[:2] - p0[:2]))
        n_pts = int(round(dist / 2.0)) + 1
        P = np.column_stack([np.linspace(p0[j], p1[j], n_pts) for j in range(3)])
        P_lag = trajectory.apply_brush_lag_compensation(P, lag_mm=3.5)
        u_dir = (p1[:2] - p0[:2]) / dist
        proj = (P_lag[:, :2] - p0[:2]) @ u_dir
        assert np.all(np.diff(proj) >= -1e-9), f"Overshoot/snapback detected: diff={np.diff(proj)}"
        assert np.allclose(P_lag[0], p0, atol=1e-9)
        assert np.allclose(P_lag[-1], p1, atol=1e-9)
        assert proj[n_pts // 2] > ((P[n_pts // 2, :2] - p0[:2]) @ u_dir) + 0.5


def test_zvd_20ms_robust_suppression_and_50ms_60ms_internal_upsampling():
    """Lock down @Code2: ZVD suppresses >=80% residual vibration at dt=20ms across 16.60Hz+-15% & upsamples 50-60ms."""
    from modules import thong_so_robot as ts, trajectory

    def _sim_sdof_ptp(q_seq, dt_s, f_hz, zeta=0.035):
        sub = 20
        h = dt_s / sub
        wn = 2.0 * math.pi * f_hz
        n_hold = int(round(0.5 / h))
        u = np.concatenate([np.repeat(q_seq, sub), np.full(n_hold, q_seq[-1])])
        x = 0.0
        v = 0.0
        xs = np.empty(len(u), dtype=np.float64)
        for k, uk in enumerate(u):
            a = wn * wn * (uk - x) - 2.0 * zeta * wn * v
            v += a * h
            x += v * h
            xs[k] = x
        return float(np.ptp(xs[-n_hold:]))

    dt = 0.020
    q_step = np.concatenate([np.zeros(5), np.linspace(0.0, 10.0, 11), np.full(15, 10.0)])
    q_zvd = trajectory.apply_unified_zvd_shaper(q_step, dt, f_nom_hz=16.60, zeta=0.035, preserve_endpoints=True)
    for factor in (0.85, 1.0, 1.15):
        f_test = 16.60 * factor
        r_raw = _sim_sdof_ptp(q_step, dt, f_test)
        r_zvd = _sim_sdof_ptp(q_zvd, dt, f_test)
        assert r_raw > 0.1
        assert (r_zvd / r_raw) <= 0.20, f"Insufficient ZVD suppression at {f_test:.2f}Hz: {r_zvd}/{r_raw}"

    raw_stroke = {
        "worksheet": "Zvd50ms",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array([[380.0, -20.0, 290.0], [380.0, 20.0, 290.0]], dtype=np.float64),
        "input_RPY": np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 0.0]], dtype=np.float64),
        "input_rows": np.array([2, 3], dtype=np.int64),
    }
    spd_400 = ts.steps_per_degree_for_ppr(400.0)
    for coarse_dt in (0.05, 0.06):
        info = {}
        pts_coarse = trajectory.excel_cycle(
            "", 2.0, dt_s=coarse_dt, steps_per_degree=spd_400, info=info,
            raw_data=raw_stroke, enable_zvd=True,
        )
        assert info.get("zvd_enabled") is True and "pre_zvd_points" in info
        dt_arr = np.diff(np.asarray(pts_coarse, dtype=np.float64)[:, 0])
        assert float(np.max(dt_arr)) <= 0.010 + 1e-9, f"Coarse dt={coarse_dt} ZVD output not upsampled: max_dt={np.max(dt_arr)}"


def test_pack_pvt_frames_batch_direct_no_double_scale_and_rest_endpoints():
    """Lock down @Code3: pack_pvt_frames_batch(to_pvt_segments(...)) avoids 0.16*0.16 double-scale & enforces rest endpoints."""
    from modules import protocol, thong_so_robot as ts, trajectory

    spd_400 = ts.steps_per_degree_for_ppr(400.0)
    pts = [
        (0.00, 0.0, 90.0, 0.0, 0.0, -90.0, 0.0),
        (0.02, 2.0, 90.0, 0.0, 0.0, -90.0, 0.0),
        (0.04, 6.0, 90.0, 0.0, 0.0, -90.0, 0.0),
        (0.06, 8.0, 90.0, 0.0, 0.0, -90.0, 0.0),
    ]
    segs = trajectory.to_pvt_segments(pts, spd_400)
    assert segs[0][2] == (0,) * 6
    assert segs[-1][3] == (0,) * 6
    assert any(v != 0 for v in segs[1][2])

    frames = protocol.pack_pvt_frames_batch(segs)
    assert len(frames) == len(segs)
    dec = protocol.Decoder()
    for k, fr in enumerate(frames):
        decoded = dec.feed(fr)
        assert len(decoded) == 1 and decoded[0][0] == protocol.ROBOT_PVT
        vals = struct.unpack("<I6i6h6h", decoded[0][2])
        assert vals[0] == segs[k][0]
        assert vals[1:7] == segs[k][1]
        assert vals[7:13] == segs[k][2]
        assert vals[13:19] == segs[k][3]


def test_main_c_pvt_hermite_peak_ok_and_resume_bench_reset():
    """Lock down @Code3: pvt_hermite_peak_ok rejects invalid v0/v1/dp & ROBOT_RESUME resets bench_dma_irq_last_cycles."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")
    m_pk = re.search(r"static\s+inline\s+int\s+pvt_hermite_peak_ok\s*\([^)]*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_pk is not None, "pvt_hermite_peak_ok missing in main.c"
    pk_body = m_pk.group(0)
    assert "if(dp == 0 && (v0_q != 0 || v1_q != 0)) return 0;" in pk_body
    assert "if(dp > 0 && (v0_q < 0 || v1_q < 0)) return 0;" in pk_body
    assert "if(dp < 0 && (v0_q > 0 || v1_q > 0)) return 0;" in pk_body
    assert "if(pvt_abs_d(v0) > max_peak_hz || pvt_abs_d(v1) > max_peak_hz || pvt_abs_d(v_avg) > max_peak_hz) return 0;" in pk_body
    assert "if((dp > 0 && v_ext < -1e-6) || (dp < 0 && v_ext > 1e-6)) return 0;" in pk_body
    assert "!pvt_hermite_peak_ok(dp_i, v0_i, v1_i, dt_slots, PVT_PEAK_STEP_HZ)" in src

    def _mirror_pvt_hermite_peak_ok(dp: int, v0_q: int, v1_q: int, dt_slots: int, max_peak_hz: float = 200000.0) -> int:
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

    assert _mirror_pvt_hermite_peak_ok(0, 8000, 8000, 4000) == 0
    assert _mirror_pvt_hermite_peak_ok(100, -50, 100, 4000) == 0
    assert _mirror_pvt_hermite_peak_ok(-100, 50, -100, 4000) == 0
    assert _mirror_pvt_hermite_peak_ok(100, 50, 50, 4000) == 1

    m_res = re.search(r"case\s+ROBOT_RESUME:(.*?)break;", src, flags=re.S)
    assert m_res is not None
    assert re.search(r"bench_dma_irq_last_cycles\s*=\s*0u\s*;.*?moving\s*=\s*1\s*;", m_res.group(1), flags=re.S)

    from modules import thong_so_robot as ts, trajectory

    spd_4000 = ts.steps_per_degree_for_ppr(4000.0)
    raw_stroke = {
        "worksheet": "CrossChk",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array(
            [
                [380.0, -30.0, 290.0],
                [400.0, 0.0, 290.0],
                [410.0, 30.0, 290.0],
                [390.0, 45.0, 295.0],
            ],
            dtype=np.float64,
        ),
        "input_RPY": np.array([[180.0, 0.0, 0.0]] * 4, dtype=np.float64),
        "input_rows": np.array([2, 3, 4, 5], dtype=np.int64),
    }
    for use_zvd in (False, True):
        pts = trajectory.excel_cycle(
            "",
            spacing_mm=2.0,
            dt_s=0.01,
            steps_per_degree=spd_4000,
            raw_data=raw_stroke,
            enable_toppra=True,
            enable_zvd=use_zvd,
            brush_lag_mm=2.5,
            pulses_per_rev=4000.0,
        )
        segs = trajectory.to_pvt_segments(pts, spd_4000)
        assert len(segs) > 10
        for seg_idx, (dt_sl, dp_t, v0_t, v1_t) in enumerate(segs):
            for ax in range(6):
                ok = _mirror_pvt_hermite_peak_ok(int(dp_t[ax]), int(v0_t[ax]), int(v1_t[ax]), int(dt_sl))
                assert ok == 1, (
                    f"use_zvd={use_zvd} seg={seg_idx} ax={ax}: main.c pvt_hermite_peak_ok REJECTED "
                    f"(dt={dt_sl}, dp={dp_t[ax]}, v0={v0_t[ax]}, v1={v1_t[ax]})"
                )

    # Synthetic micro-step ramp-up mimicking (dp=1, v0=0, v1>3*v_avg) edge case caught by @Critic
    t_micro = np.arange(8, dtype=np.float64) * 0.01
    q_micro = np.zeros((8, 6), dtype=np.float64)
    # 0, 1, 5, 13, 25, 39, 50, 50 pulses on J1 (spd_4000[0] = 200.0 step/deg) -> dp0=1, dp1=4 -> v1=650 step/s
    q_micro[:, 0] = np.array([0, 1, 5, 13, 25, 39, 50, 50], dtype=np.float64) / spd_4000[0]
    pts_micro = np.column_stack((t_micro, q_micro))
    for seg_idx, (dt_sl, dp_t, v0_t, v1_t) in enumerate(trajectory.to_pvt_segments(pts_micro, spd_4000)):
        for ax in range(6):
            ok = _mirror_pvt_hermite_peak_ok(int(dp_t[ax]), int(v0_t[ax]), int(v1_t[ax]), int(dt_sl))
            assert ok == 1, (
                f"micro-step seg={seg_idx} ax={ax}: main.c pvt_hermite_peak_ok REJECTED "
                f"(dt={dt_sl}, dp={dp_t[ax]}, v0={v0_t[ax]}, v1={v1_t[ax]})"
            )


def test_plot_data_dothikhop_clear_resets_t_end_limit():
    """Lock down @Code3: DoThiKhop.clear() resets t_end_limit=None so subsequent set_data() is not truncated."""
    import realtime
    from modules import plot_data

    root = realtime.create_root()
    root.withdraw()
    try:
        dk = plot_data.DoThiKhop("vi_tri", master=root)
        t1 = np.linspace(0.0, 2.0, 21)
        q1 = np.column_stack([t1 + i for i in range(6)])
        dk.set_data(t1, q_calc=q1, t_end=0.5)
        assert dk.t_end_limit == pytest.approx(0.5)
        assert float(np.max(dk.lines[0]["calc"].get_xdata())) <= 0.5 + 1e-9

        dk.clear()
        assert dk.t_end_limit is None

        t2 = np.linspace(0.0, 2.0, 21)
        q2 = np.column_stack([t2 * 2.0 + i for i in range(6)])
        dk.set_data(t2, q_calc=q2)
        assert dk.t_end_limit is None
        assert float(np.max(dk.lines[0]["calc"].get_xdata())) >= 1.99
    finally:
        root.destroy()


def test_ik_lien_tuc_dls_rescue_no_nameerror_at_wrist_singularity():
    """Lock down @Code2 fix: ik_lien_tuc DLS rescue when _ung_vien_fn returns None at q5=0 raises no NameError (_all)."""
    from modules import dh_nghich, dh_thuan

    q0 = np.radians([10.0, 82.0, -8.0, 15.0, 0.0, -15.0])
    T0 = dh_thuan.fk_all(q0)[6]
    P0 = T0[:3, 3].copy()
    P1 = P0 + np.array([2.0, -1.5, 0.5], dtype=np.float64)
    Rs = np.stack([T0[:3, :3], T0[:3, :3]], axis=0)
    Ps = np.stack([P0, P1], axis=0)

    Q_out, loi, nhay = dh_nghich.ik_lien_tuc(Rs, Ps, q0, _ung_vien_fn=lambda *a: (None, "force_dls"))
    assert Q_out.shape == (2, 6)
    assert loi == []
    assert nhay == []
    for idx in range(2):
        P_fk = dh_thuan.fk_all(Q_out[idx])[6][:3, 3]
        assert float(np.linalg.norm(P_fk - Ps[idx])) < 0.05







