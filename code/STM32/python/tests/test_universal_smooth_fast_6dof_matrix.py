# -*- coding: utf-8 -*-
"""Universal 6-DOF Smooth & Fast Combinatorial Verification Matrix (Section 6).

Covers 72 deterministic matrix scenarios (seed=20261206) across 9 geometric families,
6 SO(3) orientations, 5 workspace regions (+ all 4 +-Y quadrants), 6 timescales
(2..60 ms), retime_phases (1.0x, 1.35x, 3.5x), 400/4000 PPR, PVT 0x26 / MOVE 0x04,
TOPP-RA/ZVD ON/OFF, manual.plan_manual (0.05..180 deg), bit-exact dma_fill_half_pvt
C mirror simulation (0-slot gap), S-curve speed proof, time-invariant ZVD, and HMI Muc 6.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

_PY_ROOT = Path(__file__).resolve().parents[1]
if str(_PY_ROOT) not in sys.path:
    sys.path.insert(0, str(_PY_ROOT))

from modules import dh_nghich, dh_thuan, manual, thong_so_robot as ts, trajectory, trajectory_legacy as old

SEED = 20261206

_GEOM_FAMILIES = (
    "micro_step_0p3mm",
    "sparse_260mm",
    "sharp_corners_30_60_90_135_175",
    "tilted_3d_ellipse",
    "helix_3d",
    "lissajous_3d",
    "multi_stroke_air_plunge_lift",
    "pure_so3_in_place_spin",
    "wrist_singularity_q5_zero",
)

_ORIENTATION_MODES = (
    "flat_180_0_0",
    "tilted_155_25_m40",
    "slerp_3axis",
    "wrap_179",
    "wall_pitch_pm60",
    "wide_j6_pm300",
)

_WORKSPACE_REGIONS = (
    # (label, center_xyz_mm, radius_scale_mm, outward_pitch_sign)
    ("R210_Q1_posX_posY", np.array([150.0, 148.0, 260.0], dtype=np.float64), 22.0, -1.0),
    ("R380_Q4_posX_negY", np.array([270.0, -268.0, 250.0], dtype=np.float64), 22.0, -1.0),
    ("R530_Q2_negX_posY", np.array([-375.0, 375.0, 260.0], dtype=np.float64), 22.0, 1.0),
    ("Z90_Q3_negX_negY", np.array([-220.0, -220.0, 90.0], dtype=np.float64), 16.0, 1.0),
    ("Z450_Q1_highZ", np.array([275.0, 110.0, 440.0], dtype=np.float64), 12.0, -1.0),
)

_DT_CHOICES_S = (0.002, 0.005, 0.010, 0.020, 0.030, 0.060)


def _mirror_pvt_hermite_peak_ok(
    dp: int, v0_q: int, v1_q: int, dt_slots: int, max_peak_hz: float = 200000.0
) -> int:
    """Exact Python mirror of pvt_hermite_peak_ok in main.c."""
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


def _assert_all_pvt_hermite_peak_ok_batch(
    pvt_segs: list[tuple[int, tuple[int, ...], tuple[int, ...], tuple[int, ...]]],
    label: str,
    max_peak_hz: float = 200000.0,
) -> np.ndarray:
    """Vectorized 100%-segment verification mirroring main.c pvt_hermite_peak_ok; returns sum(dp) shape (6,)."""
    n_seg = len(pvt_segs)
    assert n_seg >= 1, f"{label}: empty pvt_segs"
    dt_sl = np.fromiter((s[0] for s in pvt_segs), dtype=np.int64, count=n_seg)
    assert np.all((dt_sl >= 800) & (dt_sl <= 24000)), f"{label}: dt_slots out of [800, 24000]"
    dp = np.asarray([s[1] for s in pvt_segs], dtype=np.int64)
    v0_q = np.asarray([s[2] for s in pvt_segs], dtype=np.int64)
    v1_q = np.asarray([s[3] for s in pvt_segs], dtype=np.int64)

    assert not np.any((dp == 0) & ((v0_q != 0) | (v1_q != 0))), f"{label}: dp==0 with nonzero vel"
    assert not np.any((dp > 0) & ((v0_q < 0) | (v1_q < 0))), f"{label}: dp>0 with negative vel"
    assert not np.any((dp < 0) & ((v0_q > 0) | (v1_q > 0))), f"{label}: dp<0 with positive vel"

    dt_s = np.maximum(dt_sl, 1).astype(np.float64)[:, None] / 400000.0
    v0 = v0_q.astype(np.float64) / 0.16
    v1 = v1_q.astype(np.float64) / 0.16
    v_avg = dp.astype(np.float64) / dt_s
    assert not np.any((np.abs(v0) > max_peak_hz) | (np.abs(v1) > max_peak_hz) | (np.abs(v_avg) > max_peak_hz)), (
        f"{label}: endpoint/avg velocity > {max_peak_hz}"
    )

    c1 = v0
    c2 = 3.0 * v_avg - 2.0 * v0 - v1
    c3 = v0 + v1 - 2.0 * v_avg
    nz_c3 = np.abs(c3) > 1e-9
    safe_c3 = np.where(nz_c3, c3, 1.0)
    u_star = np.where(nz_c3, -c2 / (3.0 * safe_c3), -1.0)
    in_int = nz_c3 & (u_star > 0.0) & (u_star < 1.0)
    v_ext = np.where(in_int, c1 - (c2 * c2) / (3.0 * safe_c3), v_avg)
    assert not np.any(in_int & (np.abs(v_ext) > max_peak_hz)), f"{label}: interior v_ext > {max_peak_hz}"
    assert not np.any(in_int & (((dp > 0) & (v_ext < -1e-6)) | ((dp < 0) & (v_ext > 1e-6)))), (
        f"{label}: interior Hermite reversal"
    )
    return np.sum(dp, axis=0, dtype=np.int64)


def _pvt_round_i64(x: float) -> int:
    return int(x + 0.5) if x >= 0.0 else int(x - 0.5)


def _pvt_compute_cubic_q46(dp: int, v0_q: int, v1_q: int, dt_slots: int) -> tuple[int, int, int]:
    """Exact Python mirror of pvt_compute_cubic_q46 in main.c."""
    inv_rate = 1.0 / (0.16 * 400000.0)
    v0s = float(v0_q) * inv_rate
    v1s = float(v1_q) * inv_rate
    d_dp = float(dp)
    inv_t = 1.0 / float(dt_slots if dt_slots > 0 else 1)
    inv_t2 = inv_t * inv_t
    inv_t3 = inv_t2 * inv_t
    a = (v0s + v1s) * inv_t2 - 2.0 * d_dp * inv_t3
    b = 3.0 * d_dp * inv_t2 - (2.0 * v0s + v1s) * inv_t
    c = v0s
    q_scale = float(1 << 46)
    vel_q46 = _pvt_round_i64((a + b + c) * q_scale)
    acc_q46 = _pvt_round_i64((6.0 * a + 2.0 * b) * q_scale)
    jrk_q46 = _pvt_round_i64((6.0 * a) * q_scale)
    return vel_q46, acc_q46, jrk_q46


def _simulate_dma_fill_half_pvt(
    segments: list[tuple[int, tuple[int, ...], tuple[int, ...], tuple[int, ...]]],
    *,
    drain_tail_slots: int = 16,
) -> dict:
    """Bit-exact slot-level simulation of dma_fill_half_pvt (main.c lines 2090-2260).

    Tracks exact execution slot count (0-slot gap when !pvt_rev_conflict),
    Q17.46 forward-difference accumulator, step_hold/cooldown/dir_guard timing,
    and emitted pulses per axis.
    """
    Q46_ONE = 1 << 46
    Q46_HALF = 1 << 45
    Q46_QUARTER = Q46_ONE // 4
    Q46_THIRD = Q46_ONE // 3

    precomputed = []
    for dt_sl, dp_t, v0_t, v1_t in segments:
        coeffs = [_pvt_compute_cubic_q46(int(dp_t[i]), int(v0_t[i]), int(v1_t[i]), int(dt_sl)) for i in range(6)]
        precomputed.append((int(dt_sl), [int(x) for x in dp_t], coeffs))

    idx = 0
    n_seg = len(precomputed)
    dma_generating = False
    seg_slots_rem = 0
    active_dp = [0] * 6

    pos_q46 = [0] * 6
    vel_q46 = [0] * 6
    acc_q46 = [0] * 6
    jrk_q46 = [0] * 6
    emitted_in_seg = [0] * 6
    target_dp_seg = [0] * 6
    pending = [0] * 6
    step_hold = [0] * 6
    step_cool = [0] * 6
    dir_guard = [0] * 6
    cur_dir = [1] * 6
    producer_pos = [0] * 6

    total_feed_slots = 0
    rev_conflict_stalls = 0
    first_loaded_slot = None
    last_gen_slot = None

    max_slots = sum(s[0] for s in precomputed) + drain_tail_slots + 2000
    slot = 0
    while slot < max_slots:
        if idx >= n_seg and not dma_generating and all(p == 0 and h == 0 and c == 0 and g == 0 for p, h, c, g in zip(pending, step_hold, step_cool, dir_guard)):
            break

        held_this = [False] * 6
        cool_this = [False] * 6
        dguard_this = [False] * 6
        for i in range(6):
            if step_hold[i] > 0:
                step_hold[i] -= 1
                held_this[i] = True
            elif step_cool[i] > 0:
                step_cool[i] -= 1
                cool_this[i] = True
            if dir_guard[i] > 0:
                dir_guard[i] -= 1
                dguard_this[i] = True

        # Load next segment if !dma_generating and !pvt_rev_conflict (0-slot gap)
        if not dma_generating and idx < n_seg:
            _, next_dp, next_coeffs = precomputed[idx]
            conflict = False
            for i in range(6):
                p_i = pending[i]
                ndp = next_dp[i]
                if (p_i > 0 and ndp < 0) or (p_i < 0 and ndp > 0):
                    conflict = True
                    break
            if conflict:
                rev_conflict_stalls += 1
            else:
                dt_sl = precomputed[idx][0]
                idx += 1
                if dt_sl > 0:
                    seg_slots_rem = dt_sl
                    dma_generating = True
                    if first_loaded_slot is None:
                        first_loaded_slot = slot
                    for i in range(6):
                        active_dp[i] = next_dp[i]
                        pos_q46[i] = 0
                        vel_q46[i], acc_q46[i], jrk_q46[i] = next_coeffs[i]
                        emitted_in_seg[i] = 0
                        target_dp_seg[i] = next_dp[i]

        if dma_generating and seg_slots_rem > 0:
            total_feed_slots += 1
            last_gen_slot = slot
            is_last = seg_slots_rem == 1
            for i in range(6):
                p_q = pos_q46[i] + vel_q46[i]
                v_q = vel_q46[i] + acc_q46[i]
                a_q = acc_q46[i] + jrk_q46[i]
                vel_q46[i] = v_q
                acc_q46[i] = a_q
                if p_q >= Q46_HALF:
                    n_emit = (p_q - Q46_HALF) // Q46_ONE + 1
                    p_q -= n_emit * Q46_ONE
                    pending[i] += n_emit
                    emitted_in_seg[i] += n_emit
                elif p_q <= -Q46_HALF:
                    n_emit = (-p_q - Q46_HALF) // Q46_ONE + 1
                    p_q += n_emit * Q46_ONE
                    pending[i] -= n_emit
                    emitted_in_seg[i] -= n_emit
                pos_q46[i] = p_q
                if is_last:
                    diff = target_dp_seg[i] - emitted_in_seg[i]
                    if diff != 0:
                        pending[i] += diff
                        emitted_in_seg[i] += diff
                    pos_q46[i] = 0
            seg_slots_rem -= 1
            if seg_slots_rem == 0:
                dma_generating = False

        for i in range(6):
            if not held_this[i] and not cool_this[i] and step_hold[i] == 0 and step_cool[i] == 0 and pending[i] != 0:
                want_dir = 1 if pending[i] > 0 else -1
                if cur_dir[i] != want_dir:
                    cur_dir[i] = want_dir
                    dir_guard[i] = 2
                elif not dguard_this[i] and dir_guard[i] == 0:
                    abs_pend = abs(pending[i])
                    abs_vel = abs(vel_q46[i])
                    if abs_vel <= Q46_QUARTER and abs_pend <= 1:
                        step_hold[i] = 1
                        step_cool[i] = 2
                    elif abs_vel <= Q46_THIRD and abs_pend <= 1:
                        step_hold[i] = 1
                        step_cool[i] = 1
                    else:
                        step_hold[i] = 0
                        step_cool[i] = 1
                    pending[i] -= want_dir
                    producer_pos[i] += want_dir
        slot += 1

    gen_span = (last_gen_slot - first_loaded_slot + 1) if (first_loaded_slot is not None and last_gen_slot is not None) else 0
    return {
        "total_feed_slots": total_feed_slots,
        "gen_span_slots": gen_span,
        "rev_conflict_stalls": rev_conflict_stalls,
        "producer_pos": tuple(producer_pos),
        "pending_rem": tuple(pending),
    }


def _orientation_rpy(ori_mode: str, n_pts: int, outward_pitch_sign: float, reg_label: str) -> np.ndarray:
    """Build deterministic (N, 3) RPY array in degrees for the requested SO(3) mode."""
    if ori_mode == "flat_180_0_0":
        return np.tile([180.0, 0.0, 0.0], (n_pts, 1))
    if ori_mode == "tilted_155_25_m40":
        if reg_label == "Z450_Q1_highZ":
            # High-Z edge stays reachable with moderate tilt
            return np.tile([172.0, -12.0, 18.0], (n_pts, 1))
        return np.tile([155.0, 25.0, -40.0], (n_pts, 1))
    if ori_mode == "slerp_3axis":
        t = np.linspace(0.0, 1.0, n_pts, dtype=np.float64)
        if reg_label == "Z450_Q1_highZ":
            return np.column_stack([176.0 + 8.0 * t, -5.0 + 10.0 * t, -12.0 + 24.0 * t])
        return np.column_stack([165.0 + 25.0 * t, -15.0 + 30.0 * t, -35.0 + 70.0 * t])
    if ori_mode == "wrap_179":
        # Cross +-180 roll wrap boundary cleanly via shortest-arc SLERP
        t = np.linspace(0.0, 1.0, n_pts, dtype=np.float64)
        roll = np.where(t < 0.5, 179.0 - 1.5 * t, -179.0 + 1.5 * (1.0 - t))
        return np.column_stack([roll, np.full(n_pts, 4.0), np.full(n_pts, 8.0)])
    if ori_mode == "wall_pitch_pm60":
        # Outward-facing wall pitch +-60 deg reachable at R380/R530, +-45 deg at inner/extreme Z bounds
        p_deg = 60.0 * outward_pitch_sign
        if reg_label in ("R210_Q1_posX_posY", "Z90_Q3_negX_negY", "Z450_Q1_highZ"):
            p_deg = 45.0 * outward_pitch_sign
        return np.tile([180.0, p_deg, 0.0], (n_pts, 1))
    if ori_mode == "wide_j6_pm300":
        # Wide multi-turn yaw sweeping J6 across [-300, +300] deg
        yaw = np.linspace(-300.0, 300.0, n_pts, dtype=np.float64) if n_pts >= 2 else np.array([0.0])
        return np.column_stack([np.full(n_pts, 180.0), np.zeros(n_pts), yaw])
    raise ValueError(ori_mode)


def _build_case_raw_data(geom: str, ori_mode: str, reg_idx: int, rng: np.random.Generator) -> tuple[dict, float]:
    """Generate reachable (raw_data, spacing_mm) for any (geom, ori_mode, workspace_region)."""
    reg_label, center, rad, pitch_sign = _WORKSPACE_REGIONS[reg_idx]

    if geom == "wrist_singularity_q5_zero":
        # Exact linear Cartesian cut passing straight through wrist singularity q5 = 0.0 deg
        q1_by_reg = (35.0, -40.0, 130.0, -135.0, 20.0)
        q1_d = q1_by_reg[reg_idx]
        q_sing_deg = np.array([q1_d, 68.0, 22.0, 12.0, 0.0, -24.0], dtype=np.float64)
        T_mid = dh_thuan.fk_all(np.radians(q_sing_deg))[6]
        p_mid = T_mid[:3, 3]
        R_mid = T_mid[:3, :3]
        sy = -R_mid[2, 0]
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, sy))))
        roll = math.degrees(math.atan2(R_mid[2, 1], R_mid[2, 2]))
        yaw = math.degrees(math.atan2(R_mid[1, 0], R_mid[0, 0]))
        s_vals = np.linspace(-1.0, 1.0, 11, dtype=np.float64)
        P_arr = p_mid[None, :] + np.column_stack([np.zeros(11), 1.5 * s_vals, 42.0 * s_vals])
        RPY_arr = np.tile([roll, pitch, yaw], (11, 1))
        spacing = 8.0
    elif geom == "micro_step_0p3mm":
        P_arr = np.vstack([center, center + np.array([0.3, 0.0, 0.0], dtype=np.float64)])
        RPY_arr = _orientation_rpy(ori_mode, 2, pitch_sign, reg_label)
        if ori_mode == "wide_j6_pm300":
            RPY_arr = np.array([[180.0, 0.0, -300.0], [180.0, 0.0, -299.5]], dtype=np.float64)
        spacing = 0.15
    elif geom == "sparse_260mm":
        # 260 mm sparse 2-pt straight line staying comfortably inside workspace annulus
        r_xy = math.hypot(center[0], center[1])
        ux, uy = -center[1] / r_xy, center[0] / r_xy
        # For Z450 or R530, keep chord inward slightly so both endpoints stay inside reach sphere
        p_mid = center.copy()
        if reg_label == "Z450_Q1_highZ":
            p_mid[2] = 430.0
        elif reg_label == "R530_Q2_negX_posY":
            p_mid[:2] *= 0.85
        elif reg_label == "R210_Q1_posX_posY":
            p_mid[:2] *= 1.35
        tang = np.array([ux, uy, 0.0], dtype=np.float64)
        P_arr = np.vstack([p_mid - 130.0 * tang, p_mid + 130.0 * tang])
        RPY_arr = _orientation_rpy(ori_mode, 2, pitch_sign, reg_label)
        spacing = 15.0
    elif geom == "sharp_corners_30_60_90_135_175":
        # Zigzag with explicit turning angles 30, 60, 90, 135, 175 deg
        turn_degs = (30.0, 60.0, 90.0, 135.0, 175.0)
        pts = [np.array([0.0, 0.0, 0.0], dtype=np.float64)]
        heading = 0.0
        seg_len = max(7.0, rad * 0.48)
        pts.append(pts[-1] + np.array([seg_len, 0.0, 0.0]))
        for idx_t, td in enumerate(turn_degs):
            sign = 1.0 if idx_t % 2 == 0 else -1.0
            heading += sign * math.radians(td)
            pts.append(pts[-1] + np.array([seg_len * math.cos(heading), seg_len * math.sin(heading), 1.5 * sign]))
        local_p = np.vstack(pts)
        local_p -= np.mean(local_p, axis=0)
        P_arr = center[None, :] + local_p
        RPY_arr = _orientation_rpy(ori_mode, len(P_arr), pitch_sign, reg_label)
        spacing = 8.0
    elif geom == "tilted_3d_ellipse":
        th = np.linspace(0.0, 2.0 * math.pi, 9, dtype=np.float64)
        P_arr = center[None, :] + np.column_stack([
            rad * np.cos(th),
            0.75 * rad * np.sin(th),
            0.35 * rad * np.sin(th + 0.5),
        ])
        RPY_arr = _orientation_rpy(ori_mode, len(P_arr), pitch_sign, reg_label)
        spacing = 20.0
    elif geom == "helix_3d":
        th = np.linspace(0.0, 1.75 * math.pi, 10, dtype=np.float64)
        z_span = 18.0 if reg_label != "Z450_Q1_highZ" else -18.0
        P_arr = center[None, :] + np.column_stack([
            0.75 * rad * np.cos(th),
            0.75 * rad * np.sin(th),
            np.linspace(0.0, z_span, len(th)),
        ])
        RPY_arr = _orientation_rpy(ori_mode, len(P_arr), pitch_sign, reg_label)
        spacing = 20.0
    elif geom == "lissajous_3d":
        th = np.linspace(0.0, 2.0 * math.pi, 11, dtype=np.float64)
        P_arr = center[None, :] + np.column_stack([
            0.75 * rad * np.sin(2.0 * th),
            0.75 * rad * np.sin(3.0 * th + 0.3),
            0.30 * rad * np.sin(th),
        ])
        RPY_arr = _orientation_rpy(ori_mode, len(P_arr), pitch_sign, reg_label)
        spacing = 20.0
    elif geom == "multi_stroke_air_plunge_lift":
        z_air = 22.0 if reg_label != "Z450_Q1_highZ" else -22.0
        c = center
        P_arr = np.array([
            [c[0] - rad * 0.6, c[1] - rad * 0.4, c[2] + z_air],
            [c[0] - rad * 0.6, c[1] - rad * 0.4, c[2]],
            [c[0] + rad * 0.2, c[1] - rad * 0.4, c[2]],
            [c[0] + rad * 0.2, c[1] - rad * 0.4, c[2] + z_air],
            [c[0] - rad * 0.2, c[1] + rad * 0.5, c[2] + z_air],
            [c[0] - rad * 0.2, c[1] + rad * 0.5, c[2]],
            [c[0] + rad * 0.6, c[1] + rad * 0.5, c[2]],
            [c[0] + rad * 0.6, c[1] + rad * 0.5, c[2] + z_air],
        ], dtype=np.float64)
        RPY_arr = _orientation_rpy(ori_mode, len(P_arr), pitch_sign, reg_label)
        spacing = 10.0
    elif geom == "pure_so3_in_place_spin":
        # dXYZ = 0, dRPY = 60..120 deg
        spin_deg = float(rng.choice([60.0, 90.0, 120.0]))
        P_arr = np.tile(center, (3, 1))
        if ori_mode == "wrap_179":
            RPY_arr = np.array([[179.0, 5.0, -30.0], [-179.0, 5.0, 15.0], [-179.0, 5.0, 60.0]], dtype=np.float64)
        elif ori_mode == "wide_j6_pm300":
            RPY_arr = np.array([[180.0, 0.0, -120.0], [180.0, 0.0, 0.0], [180.0, 0.0, 120.0]], dtype=np.float64)
        else:
            base = _orientation_rpy(ori_mode, 1, pitch_sign, reg_label)[0]
            RPY_arr = np.vstack([
                base - np.array([0.0, 0.0, 0.5 * spin_deg]),
                base,
                base + np.array([0.0, 0.0, 0.5 * spin_deg]),
            ])
        spacing = 8.0
    else:
        raise ValueError(geom)

    raw = {
        "worksheet": f"M_{geom}_{ori_mode}",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.ascontiguousarray(P_arr, dtype=np.float64),
        "input_RPY": np.ascontiguousarray(RPY_arr, dtype=np.float64),
        "input_rows": np.arange(2, len(P_arr) + 2, dtype=np.int64),
    }
    return raw, float(spacing)


def _generate_72_matrix_cases() -> list[tuple]:
    """Deterministically generate 72 combinatorial test specs covering all dimensions."""
    rng = np.random.default_rng(SEED)
    cases = []
    # 9 geometries * 8 variants = 72 cases, Latin-cycled across 6 orientations, 5 regions, 6 dt_s, PPR, modes
    for idx in range(72):
        g_idx = idx // 8
        v_idx = idx % 8
        geom = _GEOM_FAMILIES[g_idx]
        ori = _ORIENTATION_MODES[(idx + g_idx) % len(_ORIENTATION_MODES)]
        reg_idx = (idx + 2 * v_idx) % len(_WORKSPACE_REGIONS)
        dt_s = _DT_CHOICES_S[(idx + 3 * g_idx) % len(_DT_CHOICES_S)]
        ppr = 400.0 if (idx % 2 == 0) else 4000.0
        use_pvt = bool((idx // 2) % 2 == 1)
        enable_toppra = bool((idx // 4) % 2 == 1)
        enable_zvd = bool((idx // 8 + v_idx) % 2 == 1)
        retime_mult = (1.0, 1.35, 3.5)[idx % 3]
        raw_data, spacing_mm = _build_case_raw_data(geom, ori, reg_idx, rng)
        case_id = f"c{idx:02d}_{geom}__{ori}__R{reg_idx}_dt{int(round(dt_s*1000))}ms_{int(ppr)}ppr_{'PVT' if use_pvt else 'MOVE'}"
        cases.append((
            case_id,
            geom,
            ori,
            _WORKSPACE_REGIONS[reg_idx][0],
            dt_s,
            ppr,
            use_pvt,
            enable_toppra,
            enable_zvd,
            retime_mult,
            raw_data,
            spacing_mm,
        ))
    return cases


_MATRIX_72_CASES = _generate_72_matrix_cases()
assert len(_MATRIX_72_CASES) >= 72


@pytest.mark.parametrize(
    "case_id,geom,ori,reg_label,dt_s,ppr,use_pvt,enable_toppra,enable_zvd,retime_mult,raw_data,spacing_mm",
    _MATRIX_72_CASES,
    ids=[c[0] for c in _MATRIX_72_CASES],
)
def test_universal_72_matrix_e2e(
    case_id, geom, ori, reg_label, dt_s, ppr, use_pvt, enable_toppra, enable_zvd, retime_mult, raw_data, spacing_mm
):
    """Verify FK-IK precision/singularity, 0-drift home return, PVT Hermite peak ok, and retime_phases."""
    # 1. FK-IK precision & singularity regularization check on dense path
    data = old.tao_d1_theo_buoc(raw_data["input_P"], raw_data["input_RPY"], raw_data["input_rows"], spacing_mm)
    q_rad, errs, jumps = old.giai_ik(data["P"], data["RPY"], old.Q_NHA)
    assert not errs, f"{case_id}: IK errors {errs[:2]}"
    assert not jumps, f"{case_id}: branch jumps {jumps}"

    p_fk = dh_thuan.fk_batch(q_rad)
    max_pos_err_m = float(np.max(np.linalg.norm(p_fk - data["P"], axis=1))) * 1e-3
    assert max_pos_err_m < 1e-12, f"{case_id}: FK-IK pos err {max_pos_err_m:.3e} m >= 1e-12 m"

    q_deg_ik = np.degrees(q_rad)
    if geom == "wrist_singularity_q5_zero":
        # Must cross q5=0 smoothly with 0 shoulder/elbow jump and NO +-180 deg wrist flip
        assert float(np.min(q_deg_ik[:, 4])) < -2.0 and float(np.max(q_deg_ik[:, 4])) > 2.0
        dq_abs = np.abs(np.diff(q_deg_ik, axis=0))
        assert float(np.max(dq_abs[:, :3])) < 10.0, f"{case_id}: shoulder/elbow jump {np.max(dq_abs[:, :3]):.2f} deg"
        assert float(np.max(dq_abs[:, 3])) < 15.0, f"{case_id}: q4 wrist flip {np.max(dq_abs[:, 3]):.2f} deg"
        assert float(np.max(dq_abs[:, 5])) < 15.0, f"{case_id}: q6 wrist flip {np.max(dq_abs[:, 5]):.2f} deg"

    # 2. Full 3-phase trajectory scheduling (home -> path -> home)
    spd = ts.steps_per_degree_for_ppr(ppr)
    max_rate = (200000.0,) * 6 if use_pvt else (50000.0,) * 6
    max_accel = (200000.0,) * 6 if use_pvt else (20000.0,) * 6
    info = {}
    pts = trajectory.excel_cycle(
        "",
        spacing_mm=spacing_mm,
        dt_s=dt_s,
        steps_per_degree=spd,
        info=info,
        max_rate=max_rate,
        max_accel=max_accel,
        allow_above_hardware=use_pvt,
        raw_data=raw_data,
        enable_toppra=enable_toppra,
        enable_zvd=enable_zvd,
        pulses_per_rev=ppr,
    )
    pts_arr = np.asarray(pts, dtype=np.float64)
    home = np.asarray(ts.Q_HOME_DO, dtype=np.float64)
    assert np.allclose(pts_arr[0, 1:], home, atol=1e-9), f"{case_id}: start != Q_HOME_DO"
    assert np.allclose(pts_arr[-1, 1:], home, atol=1e-9), f"{case_id}: end != Q_HOME_DO"

    # MOVE 0x04 segments store absolute int32 target steps: verify return to home_steps & 0 net drift
    home_steps = np.rint(home * np.asarray(spd, dtype=np.float64)).astype(np.int64)
    move_segs = info["segments"]
    move_targets = np.asarray([seg[1] for seg in move_segs], dtype=np.int64)
    assert np.array_equal(move_targets[-1], home_steps), f"{case_id}: MOVE final target != home_steps"
    move_dp_sum = (move_targets[0] - home_steps) + np.sum(np.diff(move_targets, axis=0), axis=0, dtype=np.int64)
    assert np.all(move_dp_sum == 0), f"{case_id}: MOVE closed-loop drift {move_dp_sum.tolist()}"

    # PVT 0x26 peak check & zero pulse drift
    if use_pvt:
        pvt_segs = trajectory.to_pvt_segments(pts, spd, max_rate=max_rate[0])
        dp_pvt_sum = _assert_all_pvt_hermite_peak_ok_batch(pvt_segs, case_id)
        assert np.all(dp_pvt_sum == 0), f"{case_id}: PVT closed-loop drift {dp_pvt_sum.tolist()}"

    # 3. retime_phases (1.0x, 1.35x, 3.5x T_min) preserves 0 pulse drift & PVT validity
    if retime_mult != 1.0 or (enable_zvd and "pre_zvd_points" in info):
        orig_durs = tuple(info["optimized_durations"])
        req_durs = tuple(max(0.002, round(d * retime_mult * 100000.0) / 100000.0) for d in orig_durs)
        r_pts, r_move_segs, _ = trajectory.retime_phases(
            pts,
            orig_durs,
            req_durs,
            spd,
            max_rate,
            max_accel,
            allow_above_hardware=use_pvt,
            pulses_per_rev=ppr,
            pre_zvd_points=info.get("pre_zvd_points"),
            enable_zvd=enable_zvd,
            dt_s=dt_s,
        )
        r_arr = np.asarray(r_pts, dtype=np.float64)
        assert np.allclose(r_arr[0, 1:], home, atol=1e-9)
        assert np.allclose(r_arr[-1, 1:], home, atol=1e-9)
        r_move_targets = np.asarray([seg[1] for seg in r_move_segs], dtype=np.int64)
        assert np.array_equal(r_move_targets[-1], home_steps), f"{case_id} retime({retime_mult}x): MOVE final != home"
        r_dp_sum = (r_move_targets[0] - home_steps) + np.sum(np.diff(r_move_targets, axis=0), axis=0, dtype=np.int64)
        assert np.all(r_dp_sum == 0), f"{case_id} retime({retime_mult}x): MOVE drift {r_dp_sum.tolist()}"
        if use_pvt:
            r_pvt = trajectory.to_pvt_segments(r_pts, spd, max_rate=max_rate[0])
            r_pvt_sum = _assert_all_pvt_hermite_peak_ok_batch(r_pvt, f"{case_id}_retime")
            assert np.all(r_pvt_sum == 0), f"{case_id} retime({retime_mult}x): PVT drift {r_pvt_sum.tolist()}"


def test_bit_exact_dma_fill_half_pvt_zero_slot_gap_and_closed_loop():
    """Verify bit-exact dma_fill_half_pvt 0-slot gap on mixed dt_slots (800..24000) & closed-loop E2E."""
    # A. Mixed variable dt_slots in [800..24000] on same-sign multi-axis run -> exec_slots == sum(dt_slots)
    dt_list = [800, 1200, 2000, 3600, 4000, 8000, 12000, 24000, 2000, 800]
    vel_profile = [0, 4000, 9000, 14000, 16000, 16000, 12000, 6000, 3000, 2000, 0]
    ax_ratios = (1.0, 0.5, -1.0, 0.5, -0.5, 1.0)
    mixed_segs = []
    expected_dp = np.zeros(6, dtype=np.int64)
    for k, dt_sl in enumerate(dt_list):
        dt_s = dt_sl / 400000.0
        v0_base = float(vel_profile[k])
        v1_base = float(vel_profile[k + 1])
        dp_base = max(2, int(round(0.5 * (v0_base + v1_base) * dt_s)))
        dp_t = tuple(int(round(dp_base * sc)) for sc in ax_ratios)
        v0_t = tuple(0 if dp_t[ax] == 0 else int(round(v0_base * ax_ratios[ax] * 0.16)) for ax in range(6))
        v1_t = tuple(0 if dp_t[ax] == 0 else int(round(v1_base * ax_ratios[ax] * 0.16)) for ax in range(6))
        for ax in range(6):
            assert _mirror_pvt_hermite_peak_ok(dp_t[ax], v0_t[ax], v1_t[ax], dt_sl) == 1
        mixed_segs.append((dt_sl, dp_t, v0_t, v1_t))
        expected_dp += np.asarray(dp_t, dtype=np.int64)

    sim_mix = _simulate_dma_fill_half_pvt(mixed_segs)
    expected_slots = sum(dt_list)
    assert sim_mix["rev_conflict_stalls"] == 0
    assert sim_mix["total_feed_slots"] == expected_slots
    assert sim_mix["gen_span_slots"] == expected_slots, "0-slot gap violated on same-sign mixed dt_slots"
    assert sim_mix["producer_pos"] == tuple(expected_dp.tolist())

    # B. Real closed-loop 4000 PPR excel_cycle -> to_pvt_segments -> bit-exact C simulator ends at 0 drift
    spd_4000 = ts.steps_per_degree_for_ppr(4000.0)
    raw = {
        "worksheet": "SimPvt",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array([[380.0, -4.0, 260.0], [380.0, 4.0, 260.0]], dtype=np.float64),
        "input_RPY": np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 0.0]], dtype=np.float64),
        "input_rows": np.array([2, 3], dtype=np.int64),
    }
    pts = trajectory.excel_cycle(
        "",
        spacing_mm=8.0,
        dt_s=0.03,
        steps_per_degree=spd_4000,
        max_rate=(200000.0,) * 6,
        max_accel=(200000.0,) * 6,
        allow_above_hardware=True,
        raw_data=raw,
        enable_toppra=False,
        enable_zvd=False,
        pulses_per_rev=4000.0,
    )
    pvt_segs = trajectory.to_pvt_segments(pts, spd_4000, max_rate=200000.0)
    sim_e2e = _simulate_dma_fill_half_pvt(pvt_segs)
    assert sim_e2e["producer_pos"] == (0, 0, 0, 0, 0, 0), f"Bit-exact PVT sim non-zero drift: {sim_e2e['producer_pos']}"
    assert sim_e2e["pending_rem"] == (0, 0, 0, 0, 0, 0)


def test_scurve_speed_proof_quintic_transition_and_manual():
    """Verify >=20% speedup vs pure quintic (1.875*dq/vmax) / legacy ta=0.18*T with C2 zero endpoints."""
    # 1. Normalized _scurve_cruise_u boundary conditions: u(0)=0, u(1)=1, v(0)=a(0)=v(1)=a(1)=0
    u_grid = np.linspace(0.0, 1.0, 10001, dtype=np.float64)
    du = u_grid[1] - u_grid[0]
    for r_frac in (0.06, 0.12, 0.18, 0.50):
        s_val = trajectory._scurve_cruise_u(u_grid, ramp_frac=r_frac)
        assert s_val[0] == 0.0 and s_val[-1] == 1.0
        vel = np.diff(s_val) / du
        acc = np.diff(vel) / du
        assert abs(vel[0]) < 1e-6 and abs(vel[-1]) < 1e-6
        assert abs(acc[0]) < 2e-2 and abs(acc[-1]) < 2e-2

    # 2. _quintic_transition speedup >= 20% vs pure quintic (1.875 * dq / vmax)
    spd_400 = ts.steps_per_degree_for_ppr(400.0)
    spd_4000 = ts.steps_per_degree_for_ppr(4000.0)
    start = np.array(ts.Q_HOME_DO, dtype=np.float64)
    target = np.array([150.0, 15.0, 75.0, -150.0, 75.0, 300.0], dtype=np.float64)

    for spd, r_cap, a_cap, allow_hw in (
        (spd_400, (3000.0,) * 6, (20000.0,) * 6, False),
        (spd_4000, (12000.0,) * 6, (80000.0,) * 6, True),
    ):
        pts, segs = trajectory._quintic_transition(
            start, target, spd, r_cap, a_cap, interval_us=10000, allow_above_hardware=allow_hw
        )
        t_actual = pts[-1][0]
        dq_steps = np.abs(np.rint(target * spd) - np.rint(start * spd))
        t_pure_quintic = float(np.max(1.875 * dq_steps / np.asarray(r_cap, dtype=np.float64)))
        speedup = (t_pure_quintic - t_actual) / t_pure_quintic
        assert speedup >= 0.20, f"Expected >=20% speedup vs pure quintic, got {speedup*100:.2f}%"

        # Compare against legacy ta=0.18*T quintic-ramp peak factor (1/(1-0.18) = 1.2195 vs ramp_frac<=0.10)
        p_arr = np.asarray(pts, dtype=np.float64)
        v_steps = np.diff(p_arr[:, 1:] * np.asarray(spd)[None, :], axis=0) / np.diff(p_arr[:, 0])[:, None]
        assert float(np.max(np.abs(v_steps[0]))) < r_cap[0] * 0.10
        assert float(np.max(np.abs(v_steps[-1]))) < r_cap[0] * 0.10
        assert float(np.max(np.abs(v_steps))) <= r_cap[0] + 1e-6

    # 3. manual.plan_manual speedup >= 20% vs pure quintic & sweep 0.05..180 deg across 400/4000 PPR
    m_pts, m_segs = manual.plan_manual(start, target, spd_400, (20.0,) * 6, (250.0,) * 6)
    t_manual = m_pts[-1][0]
    t_m_quintic = float(np.max(1.875 * np.abs(target - start) / 20.0))
    m_speedup = (t_m_quintic - t_manual) / t_m_quintic
    assert m_speedup >= 0.20, f"manual speedup {m_speedup*100:.2f}% < 20%"
    t_legacy_018 = float(np.max((1.0 / (1.0 - 0.18)) * np.abs(target - start) / 20.0))
    assert t_manual < t_legacy_018, f"manual ({t_manual:.3f}s) should beat legacy ta=0.18*T ({t_legacy_018:.3f}s)"

    for ppr in (400.0, 4000.0):
        spd_p = ts.steps_per_degree_for_ppr(ppr)
        for deg in (0.05, 0.5, 5.0, 45.0, 180.0):
            cur = np.array(ts.Q_HOME_DO, dtype=np.float64)
            tgt = cur.copy()
            if deg > 160.0:
                cur[0] = -90.0
                tgt[0] = -90.0 + deg
            else:
                tgt[0] += deg
            tgt[5] += min(deg, 180.0)
            pts_m, segs_m = manual.plan_manual(
                cur, tgt, spd_p, (120.0,) * 6, (400.0,) * 6, pulses_per_rev=ppr
            )
            start_steps = np.rint(cur * spd_p).astype(np.int64)
            end_steps = np.rint(tgt * spd_p).astype(np.int64)
            exp_steps = end_steps - start_steps
            m_targets = np.asarray([s[1] for s in segs_m], dtype=np.int64)
            got_steps = (m_targets[0] - start_steps) + np.sum(np.diff(m_targets, axis=0), axis=0, dtype=np.int64)
            assert np.array_equal(m_targets[-1], end_steps), f"manual ppr={ppr} deg={deg} end mismatch"
            assert np.array_equal(got_steps, exp_steps), f"manual ppr={ppr} deg={deg} pulse drift"
            assert np.allclose(pts_m[0][1:], start_steps / spd_p, atol=1e-9)
            assert np.allclose(pts_m[-1][1:], end_steps / spd_p, atol=1e-9)


def _simulate_2nd_order_vib(cmd_deg: np.ndarray, dt_s: float, freq_hz: float = 16.60, zeta: float = 0.035) -> float:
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


def test_zvd_time_invariant_all_dt_and_retime_scaling():
    """Verify >=80% residual vibration reduction at 16.60 Hz across dt={5,10,20,30,60} ms & retime 1.5x/3.0x."""
    spd_4000 = ts.steps_per_degree_for_ppr(4000.0)

    # 1. All dt in {5, 10, 20, 30, 60} ms via encode_pvt_stream(apply_zvd=True)
    for dt_ms in (5, 10, 20, 30, 60):
        dt = dt_ms * 1e-3
        n_ramp = max(2, int(round(0.18 / dt)))
        n_hold = max(2, int(round(0.10 / dt)))
        q_mat = np.zeros((n_ramp + n_hold + 1, 6), dtype=np.float64)
        q_mat[:, 1] = 90.0
        q_mat[:, 4] = -90.0
        q_mat[:, 0] = np.concatenate([np.linspace(0.0, 25.0, n_ramp + 1), np.full(n_hold, 25.0)])
        res = trajectory.encode_pvt_stream(q_mat, spd_4000, dt_frame=dt, apply_zvd=True)
        pts = np.asarray(res["points"], dtype=np.float64)
        dt_out = float(np.median(np.diff(pts[:, 0])))
        t_raw = np.arange(len(q_mat), dtype=np.float64) * dt
        t_u = np.arange(round(t_raw[-1] / dt_out) + 1, dtype=np.float64) * dt_out
        q_raw_u = np.interp(t_u, t_raw, q_mat[:, 0])
        vib_raw = _simulate_2nd_order_vib(q_raw_u, dt_out, freq_hz=16.60, zeta=0.035)
        vib_zvd = _simulate_2nd_order_vib(pts[:, 1], dt_out, freq_hz=16.60, zeta=0.035)
        atten = 1.0 - vib_zvd / max(vib_raw, 1e-12)
        assert atten >= 0.80, f"ZVD attenuation at dt={dt_ms} ms was {atten*100:.2f}% < 80%"

    # 2. Direct apply_unified_zvd_shaper at {2, 5, 10, 20, 30, 45, 60} ms
    for dt_ms in (2, 5, 10, 20, 30, 45, 60):
        dt = dt_ms * 1e-3
        n_ramp = max(2, int(round(0.15 / dt)))
        n_hold = max(4, int(round(0.15 / dt)))
        q_cmd = np.concatenate([np.linspace(0.0, 25.0, n_ramp + 1), np.full(n_hold, 25.0)])
        q_zvd = trajectory.apply_unified_zvd_shaper(q_cmd, dt, f_nom_hz=16.60, zeta=0.035)
        vr = _simulate_2nd_order_vib(q_cmd, dt, freq_hz=16.60, zeta=0.035)
        vz = _simulate_2nd_order_vib(q_zvd, dt, freq_hz=16.60, zeta=0.035)
        atten = 1.0 - vz / max(vr, 1e-12)
        assert atten >= 0.80, f"apply_unified_zvd_shaper attenuation at dt={dt_ms} ms was {atten*100:.2f}% < 80%"

    # 3. retime_phases(..., pre_zvd_points=..., enable_zvd=True) scaling 1.5x and 3.0x
    raw = {
        "worksheet": "ZvdRetime",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array([[360.0, -40.0, 250.0], [360.0, 40.0, 250.0]], dtype=np.float64),
        "input_RPY": np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 0.0]], dtype=np.float64),
        "input_rows": np.array([2, 3], dtype=np.int64),
    }
    info = {}
    pts_base = trajectory.excel_cycle(
        "",
        spacing_mm=4.0,
        dt_s=0.01,
        steps_per_degree=spd_4000,
        info=info,
        max_rate=(200000.0,) * 6,
        max_accel=(200000.0,) * 6,
        allow_above_hardware=True,
        raw_data=raw,
        enable_zvd=True,
        pulses_per_rev=4000.0,
    )
    orig_durs = info["optimized_durations"]
    pre_zvd = info["pre_zvd_points"]
    for mult in (1.5, 3.0):
        req_durs = tuple(round(d * mult * 100000.0) / 100000.0 for d in orig_durs)
        rinfo = {}
        rpts, _, _ = trajectory.retime_phases(
            pts_base,
            orig_durs,
            req_durs,
            spd_4000,
            (200000.0,) * 6,
            (200000.0,) * 6,
            allow_above_hardware=True,
            pulses_per_rev=4000.0,
            pre_zvd_points=pre_zvd,
            enable_zvd=True,
            dt_s=0.01,
            info=rinfo,
        )
        rarr = np.asarray(rpts, dtype=np.float64)
        pz_r = np.asarray(rinfo["pre_zvd_points"], dtype=np.float64)
        dt_r = float(np.median(np.diff(rarr[:, 0])))
        ax = int(np.argmax(np.ptp(rarr[:, 1:], axis=0)))
        t_u = np.arange(round(rarr[-1, 0] / dt_r) + 1, dtype=np.float64) * dt_r
        q_pz_u = np.interp(t_u, pz_r[:, 0], pz_r[:, 1 + ax])
        q_rz_u = np.interp(t_u, rarr[:, 0], rarr[:, 1 + ax])
        vr = _simulate_2nd_order_vib(q_pz_u, dt_r, freq_hz=16.60, zeta=0.035)
        vz = _simulate_2nd_order_vib(q_rz_u, dt_r, freq_hz=16.60, zeta=0.035)
        atten = 1.0 - vz / max(vr, 1e-12)
        assert atten >= 0.80, f"retime({mult}x) ZVD attenuation {atten*100:.2f}% < 80%"


def test_hmi_muc6_pvt_dt_selector_auto_baud_and_manual_timing_forwarding(monkeypatch):
    """Verify headless realtime.App pvt_dt_selector, Auto baud choice, and _apply_manual_timing ZVD forwarding."""
    import realtime

    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        # 1. Selector choices
        assert tuple(app.pvt_dt_selector.cget("values")) == (
            "Tự động (Auto)",
            "4 ms (250 Hz)",
            "5 ms (200 Hz)",
            "10 ms (100 Hz)",
            "20 ms (50 Hz)",
        )
        app.set_pvt_dt_ms("Tự động (Auto)")
        assert app.pvt_dt_ms_var.get() == "Tự động (Auto)"

        # 2. Auto dt selection vs baud on normal straight path
        raw_straight = {
            "worksheet": "AutoDt",
            "xyz_columns": ("X", "Y", "Z"),
            "removed_duplicate_rows": [],
            "input_P": np.array([[360.0, -30.0, 260.0], [360.0, 30.0, 260.0]], dtype=np.float64),
            "input_RPY": np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 0.0]], dtype=np.float64),
            "input_rows": np.array([2, 3], dtype=np.int64),
        }
        assert app._get_pvt_dt_s(raw_data=raw_straight, baud=2000000) == pytest.approx(0.005)
        assert app._get_pvt_dt_s(raw_data=raw_straight, baud=921600) == pytest.approx(0.005)
        assert app._get_pvt_dt_s(raw_data=raw_straight, baud=460800) == pytest.approx(0.010)

        # 3. Real UI flow _calculate_trajectory_time() -> _apply_manual_timing() with ZVD ON (2.0x uniform & 1x/3x/1x asymmetric)
        app.set_motor_ppr("4000")
        app.apply_safe_nema23_45v_limits(validate_now=False)
        app.use_pvt_var.set(True)
        app.use_zvd_var.set(True)
        app.use_toppra_var.set(False)
        app.set_pvt_dt_ms("10 ms (100 Hz)")
        app.raw_d2 = raw_straight
        app.excel_path = None
        if hasattr(app, "timing_entries") and "Bước d1 mm" in app.timing_entries:
            app.timing_entries["Bước d1 mm"].delete(0, "end")
            app.timing_entries["Bước d1 mm"].insert(0, "8.0")

        app.calc_time_click_state = 0
        app._calculate_trajectory_time()
        assert app.points is not None and len(app.points) >= 2
        assert app.pvt_segments is not None and len(app.pvt_segments) >= 2
        base_durs = tuple(app.plan_phase_durations)
        assert len(base_durs) == 3 and all(dv > 0.0 for dv in base_durs)
        assert app._last_pre_zvd_points is not None and len(app._last_pre_zvd_points) >= 2

        captured_calls = []
        real_retime = trajectory.retime_phases

        def _spy_retime(*args, **kwargs):
            r_res = real_retime(*args, **kwargs)
            captured_calls.append((dict(kwargs), kwargs.get("info")))
            return r_res

        monkeypatch.setattr(realtime, "retime_phases", _spy_retime, raising=False)
        monkeypatch.setattr(trajectory, "retime_phases", _spy_retime)

        for idx_scale, scale_tuple in enumerate(((2.0, 2.0, 2.0), (1.0, 3.0, 1.0))):
            req_durs = tuple(round(dv * sc * 100.0) / 100.0 for dv, sc in zip(base_durs, scale_tuple))
            for entry_name, req_val in zip(("entry_t_d1", "entry_t_d2", "entry_t_d3"), req_durs):
                ent = getattr(app, entry_name)
                ent.delete(0, "end")
                ent.insert(0, f"{req_val:.2f}")

            app._apply_manual_timing()

            assert len(captured_calls) == idx_scale + 1, f"Expected call #{idx_scale + 1}, got {len(captured_calls)}"
            kw, r_info = captured_calls[-1]
            assert kw.get("enable_zvd") is True
            assert kw.get("pre_zvd_points") is not None and len(kw["pre_zvd_points"]) >= 2
            assert tuple(app.plan_phase_durations) == pytest.approx(req_durs, abs=1e-5)
            assert app.pvt_segments is not None and len(app.pvt_segments) >= 2
            assert app.points is not None and len(app.points) >= 2

            arr_out = np.asarray(app.points, dtype=np.float64)
            assert abs(float(arr_out[-1, 0]) - sum(req_durs)) <= 1e-4
            assert np.allclose(arr_out[0, 1:], ts.Q_HOME_DO, atol=1e-9)
            assert np.allclose(arr_out[-1, 1:], ts.Q_HOME_DO, atol=1e-9)

            t_d1_end = req_durs[0]
            t_d2_end = req_durs[0] + req_durs[1]
            idx_d1 = int(np.argmin(np.abs(arr_out[:, 0] - t_d1_end)))
            idx_d2 = int(np.argmin(np.abs(arr_out[:, 0] - t_d2_end)))
            assert 0 < idx_d1 < idx_d2 < len(arr_out) - 1

            pz_arr = np.asarray(r_info["pre_zvd_points"], dtype=np.float64)
            dt_r = float(np.median(np.diff(arr_out[:, 0])))
            ax = int(np.argmax(np.ptp(arr_out[:, 1:], axis=0)))
            t_u = np.arange(round(arr_out[-1, 0] / dt_r) + 1, dtype=np.float64) * dt_r
            q_pz_u = np.interp(t_u, pz_arr[:, 0], pz_arr[:, 1 + ax])
            q_rz_u = np.interp(t_u, arr_out[:, 0], arr_out[:, 1 + ax])
            vr = _simulate_2nd_order_vib(q_pz_u, dt_r, freq_hz=16.60, zeta=0.035)
            vz = _simulate_2nd_order_vib(q_rz_u, dt_r, freq_hz=16.60, zeta=0.035)
            atten = 1.0 - vz / max(vr, 1e-12)
            assert atten >= 0.80, f"UI manual timing {scale_tuple} ZVD attenuation {atten*100:.2f}% < 80%"
    finally:
        try:
            app._close()
        except Exception:
            try:
                root.destroy()
            except Exception:
                pass


def test_cartesian_line_grazing_wrist_singularity_q5_0p2_deg_spacing_3mm():
    """Verify smooth 0-LoiNhap, 0-jump Cartesian straight line grazing wrist singularity q5~0.2 deg (spacing=3mm)."""
    T_mat = dh_thuan.fk_tcp_batch(np.deg2rad(np.array([[10.0, 40.0, 20.0, 0.0, 0.2, 15.0]])), return_full=True)[0]
    P_mid, R_mid = T_mat[:3, 3], T_mat[:3, :3]
    pitch = float(np.degrees(-np.arcsin(np.clip(R_mid[2, 0], -1.0, 1.0))))
    roll = float(np.degrees(np.arctan2(R_mid[2, 1], R_mid[2, 2])))
    yaw = float(np.degrees(np.arctan2(R_mid[1, 0], R_mid[0, 0])))

    p0 = P_mid - np.array([0.0, 15.0, 0.0], dtype=np.float64)
    p1 = P_mid + np.array([0.0, 15.0, 0.0], dtype=np.float64)
    P_line = p0 + np.linspace(0.0, 1.0, 11)[:, None] * (p1 - p0)
    R_line = np.tile(R_mid, (11, 1, 1))

    Q_ik, loi, nhay = dh_nghich.ik_lien_tuc(R_line, P_line, np.deg2rad(ts.Q_HOME_DO))
    assert not loi, f"Unexpected IK errors near q5~0.2 deg: {loi}"
    assert not nhay, f"Unexpected branch jumps near q5~0.2 deg: {nhay}"
    P_fk = dh_thuan.fk_tcp_batch(Q_ik)
    fk_ik_err_m = float(np.max(np.linalg.norm(P_fk - P_line, axis=1))) * 1e-3
    assert fk_ik_err_m < 1e-12, f"FK-IK error {fk_ik_err_m:.3e} m >= 1e-12 m"
    assert 0.05 <= float(np.min(np.abs(np.degrees(Q_ik[:, 4])))) <= 0.35

    raw = {
        "worksheet": "Sing02",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.vstack([p0, p1]),
        "input_RPY": np.tile([roll, pitch, yaw], (2, 1)),
        "input_rows": np.array([2, 3], dtype=np.int64),
    }
    spd_4000 = np.asarray(ts.steps_per_degree_for_ppr(4000.0), dtype=np.float64)
    rates = [r * 4000.0 for r in ts.SAFE_MOTOR_RPS_45V]
    accels = [a * 4000.0 for a in ts.SAFE_MOTOR_ACCEL_RPS2_45V]
    info = {}
    pts = np.asarray(
        trajectory.excel_cycle(
            "",
            spacing_mm=3.0,
            dt_s=0.005,
            steps_per_degree=spd_4000,
            info=info,
            max_rate=rates,
            max_accel=accels,
            allow_above_hardware=True,
            raw_data=raw,
            enable_toppra=True,
            enable_zvd=True,
            pulses_per_rev=4000.0,
        ),
        dtype=np.float64,
    )
    assert info.get("near_wrist_singularity") is True
    assert float(info.get("min_abs_sin_q5", 1.0)) < 0.01
    assert np.allclose(pts[0, 1:], ts.Q_HOME_DO, atol=1e-9)
    assert np.allclose(pts[-1, 1:], ts.Q_HOME_DO, atol=1e-9)

    pz = np.asarray(info["pre_zvd_points"], dtype=np.float64)
    d1, d2, _ = info["optimized_durations"]
    d2_mask = (pz[:, 0] >= d1 - 1e-6) & (pz[:, 0] <= d1 + d2 + 1e-6)
    q_d2 = pz[d2_mask, 1:]
    P_d2_fk = dh_thuan.fk_tcp_batch(np.deg2rad(q_d2))
    assert float(np.linalg.norm(P_d2_fk[0] - p0)) * 1e-3 < 1e-12
    assert float(np.linalg.norm(P_d2_fk[-1] - p1)) * 1e-3 < 1e-12
    v = p1 - p0
    vu = v / np.linalg.norm(v)
    proj = np.clip((P_d2_fk - p0) @ vu, 0.0, np.linalg.norm(v))[:, None] * vu + p0
    assert float(np.max(np.linalg.norm(P_d2_fk - proj, axis=1))) * 1e-3 < 5e-5

    pvt_segs = trajectory.to_pvt_segments(pts, spd_4000, max_rate=rates)
    dp_sum = _assert_all_pvt_hermite_peak_ok_batch(pvt_segs, "Sing02_3mm", max_peak_hz=200000.0)
    assert np.array_equal(dp_sum, np.zeros(6, dtype=np.int64))
