# v13.12 — Atomic stop() b"X\n" serialization + fit_five_samples mid-window evaluation reducing quantized acceleration noise + t_end_limit & break_gaps NaN packet-drop segmentation
"""Giao diện và bộ lập kế hoạch COM cho firmware chay_quy_dao_chinh_xac.ino v2_3."""
import math
import os

# Keep native BLAS workspace/thread allocation small in this GUI process.
# This must run before importing NumPy (or anything that imports it).
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import bisect
import queue
import re
import struct
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

import numpy as np

from tinh_quy_dao import (Q_NHA, LoiNhap, giai_ik, _bao_loi_ik,
                          doc_d1_realtime_excel, tao_d1_di_qua_diem, tao_d1_theo_buoc)
import dh_thuan as thuan


def offline_firmware_info():
    """Thông số tham chiếu từ sketch trong dự án; COM sẽ xác nhận lại trước khi chạy."""
    return {"spr": 400.0, "ti": np.array([18, 70, 100, 33, 21, 1], dtype=float),
            "vmax": 4000.0, "amax": 1200.0, "fmax": 10000.0, "synth_pps": math.inf, "eventstream": False,
            "maxseg": 128.0, "tick": 20000.0, "home": np.zeros(6, dtype=np.int64),
            "stream": True, "timing": True, "moveplan": True, "linkstop": True, "subpulse": 256, "homed": False}


def parse_info(line):
    if not line.startswith("INFO 2 "):
        raise LoiNhap("Firmware không đúng phiên bản realtime v2: " + line)
    fields = dict(re.findall(r"(\w+)=([^ ]+)", line))
    try:
        result = {k: float(fields[k]) for k in ("spr", "vmax", "amax", "fmax", "maxseg", "tick")}
        result["eventcapacity"] = int(fields.get("eventcapacity", "63"))
        result["eventbatch"] = int(fields.get("eventbatch", "16"))
        if not (1 <= result["eventbatch"] <= 32 and result["eventbatch"] <= result["eventcapacity"] <= 127):
            raise ValueError("invalid event buffer capacity")
        result["eventstream"] = fields.get("eventstream") == "1"
        result["synth_pps"] = float(fields.get("synth_pps", "inf"))
        if result["synth_pps"] <= 0 or math.isnan(result["synth_pps"]):
            raise ValueError("invalid synth_pps")
        result["ti"] = np.array([float(x) for x in fields["ti"].split(",")])
        result["home"] = np.array([int(x) for x in fields["home"].split(",")])
        result["pos"] = np.array([int(x) for x in fields["pos"].split(",")])
        if "homed" not in fields:
            raise LoiNhap("Firmware chưa hỗ trợ Set gốc. Nạp bản chay_quy_dao_chinh_xac.ino mới một lần.")
        result["homed"] = fields["homed"] == "1"
        result["timing"] = fields.get("timing") == "1"
        result["fast"] = fields.get("fast") == "1"
        result["stream"] = fields.get("stream") == "1"
        result["moveplan"] = fields.get("moveplan") == "1"
        result["donefix"] = fields.get("donefix") == "1"
        result["linkstop"] = fields.get("linkstop") == "1"
        result['subpulse'] = int(fields.get('subpulse','1'))
        if len(result["ti"]) != 6 or len(result["home"]) != 6 or len(result["pos"]) != 6:
            raise ValueError("6 axes required")
        return result
    except (KeyError, ValueError) as e:
        raise LoiNhap("Dòng INFO không đầy đủ: " + str(e)) from e


def pulse_angles(p, info):
    return (np.asarray(p) - info["home"]) * 360 / (info["spr"] * info["ti"]) + Q_NHA


def angle_pulses(q, info):
    return np.rint((np.asarray(q) - Q_NHA) * info["spr"] * info["ti"] / 360).astype(np.int64) + info["home"]


def crc16_ccitt(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def pack_fast_segments(ticks, blend, delta):
    """Firmware Y payload: 16 bytes/segment plus CRC16, independent of line endings.

    The packet body is a flat struct of [T, w, n1..n6]; keeping the packing
    in a single Python loop avoids the per-axis generator overhead while staying
    compatible with the AST-based unit tests used in this repo.
    """
    packet = bytearray(len(ticks) * 16 + 2)
    offset = 0
    for i, duration in enumerate(ticks):
        struct.pack_into("<HH", packet, offset, int(duration), int(blend[i]))
        offset += 4
        row = delta[i]
        for value in row:
            struct.pack_into("<h", packet, offset, int(value))
            offset += 2
    struct.pack_into("<H", packet, len(packet) - 2, crc16_ccitt(packet[:-2]))
    return bytes(packet)


def travel_minimum(delta, vmax, amax):
    d = abs(float(delta))
    if d == 0:
        return 0.0
    if d <= vmax * vmax / amax:
        return 2 * math.sqrt(d / amax)
    return d / vmax + vmax / amax


def travel_speed(delta, duration, vmax, amax):
    """Speed for a rest-to-rest trapezoid with fixed acceleration and requested duration."""
    d = abs(float(delta))
    if d == 0:
        return 1
    if duration + 1e-9 < travel_minimum(d, vmax, amax):
        raise LoiNhap("Thời gian d hoặc d2 quá ngắn so với giới hạn chạy tay")
    disc = duration * duration - 4 * d / amax
    v = amax * (duration - math.sqrt(max(0, disc))) / 2
    candidates = {max(1, min(int(vmax), int(v))), max(1, min(int(vmax), math.ceil(v)))}
    return min(candidates, key=lambda candidate: abs(travel_minimum(d, candidate, amax) - duration))


def plan_transfer(start, target, duration, info, vmax, amax):
    """Plan a synchronized d/d2 rest-to-rest move in integer firmware ticks.

    Each axis has its own symmetric acceleration window. Python checks the
    quantized peak velocity and acceleration before sending command M.
    """
    tick_hz = int(info["tick"])
    D = round(float(duration) * tick_hz)
    if not 1 <= D <= 40000000:
        raise LoiNhap("Thời gian d/d2 vượt giới hạn tick của Arduino")
    start = np.asarray(start, dtype=np.int64)
    target = np.asarray(target, dtype=np.int64)
    delta = target - start
    if np.any(target < -(1 << 31)) or np.any(target > (1 << 31)-1) or \
            np.any(delta < -(1 << 31)) or np.any(delta > (1 << 31)-1):
        raise LoiNhap("Vị trí hoặc độ dời d/d2 vượt giới hạn xung 32 bit")
    ramps = []
    peaks = []
    accelerations = []
    for axis, displacement in enumerate(delta):
        distance = abs(int(displacement))
        if distance == 0:
            ramps.append(0); peaks.append(0.0); accelerations.append(0.0)
            continue
        max_v, max_a = int(vmax[axis]), int(amax[axis])
        if max_v < 1 or max_a < 1:
            raise LoiNhap(f"d/d2 khớp {axis+1}: V/A phải dương")
        max_w = min(D // 4, (D - (distance * tick_hz + max_v - 1) // max_v) // 2)
        if max_w < 1 or 2 * max_w * (D - 2 * max_w) * max_a < distance * tick_hz**2:
            raise LoiNhap(f"d/d2 khớp {axis+1}: thời gian quá ngắn với V/A max")
        lo, hi = 1, max_w
        while lo < hi:
            mid = (lo + hi) // 2
            if 2 * mid * (D - 2 * mid) * max_a >= distance * tick_hz**2:
                hi = mid
            else:
                lo = mid + 1
        w = max(lo, min((D + 19) // 20, max_w))
        T = D - 2*w
        peak = distance * tick_hz / T
        accel = peak * tick_hz / (2*w)
        ramps.append(w); peaks.append(peak); accelerations.append(accel)
    return D, tuple(ramps), tuple(peaks), tuple(accelerations)


class TransferProfile:
    """Continuous position/V/A for firmware command M, from the sent ticks."""
    def __init__(self, start, target, D, ramps, tick_hz):
        self.start = np.asarray(start, dtype=np.float64)
        self.target = np.asarray(target, dtype=np.float64)
        self.delta = self.target - self.start
        self.D = int(D)
        self.ramps = tuple(int(w) for w in ramps)
        self.tick_hz = int(tick_hz)
        self.duration = self.D / self.tick_hz

    def sample(self, elapsed):
        x = min(self.D, max(0.0, float(elapsed) * self.tick_hz))
        position, velocity, acceleration = [], [], []
        for p0, distance, w in zip(self.start, self.delta, self.ramps):
            if w == 0:
                position.append(float(p0)); velocity.append(0.0); acceleration.append(0.0)
                continue
            u = distance / (self.D - 2*w)  # xung/tick ở vùng đều
            if x <= 0:
                moved, v, a = 0.0, 0.0, 0.0
            elif x < 2*w:
                moved = u*x*x/(4*w)
                v, a = u*x/(2*w), u/(2*w)
            elif x < self.D - 2*w:
                moved = u*(x-w)
                v, a = u, 0.0
            elif x < self.D:
                remaining = self.D-x
                moved = distance-u*remaining*remaining/(4*w)
                v, a = u*remaining/(2*w), -u/(2*w)
            else:
                moved, v, a = distance, 0.0, 0.0
            position.append(float(p0+moved))
            velocity.append(float(v*self.tick_hz))
            acceleration.append(float(a*self.tick_hz**2))
        return position, velocity, acceleration


def travel_fraction(delta, elapsed, speed, accel):
    """Rest-to-rest fraction for AccelStepper speed/acceleration limits."""
    distance = abs(float(delta))
    if distance == 0:
        return 1.0
    speed = min(float(speed), math.sqrt(distance * accel))
    ramp = speed / accel
    cruise = max(0.0, distance / speed - ramp)
    t = max(0.0, elapsed)
    if t < ramp:
        moved = .5 * accel * t * t
    elif t < ramp + cruise:
        moved = .5 * speed * ramp + speed * (t-ramp)
    elif t < 2*ramp + cruise:
        remaining = 2*ramp + cruise - t
        moved = distance - .5 * accel * remaining * remaining
    else:
        moved = distance
    return min(1.0, max(0.0, moved / distance))


def sample_j_move(start, target, speeds, accelerations, elapsed):
    """Continuous command model for J; output position, velocity, acceleration in pulses."""
    positions, velocities, accelerations_out = [], [], []
    for p0, p1, limit_v, limit_a in zip(start, target, speeds, accelerations):
        distance = abs(float(p1 - p0))
        if distance == 0:
            positions.append(float(p0)); velocities.append(0.0); accelerations_out.append(0.0)
            continue
        sign = 1 if p1 > p0 else -1
        v = min(float(limit_v), math.sqrt(distance * limit_a))
        ramp = v / limit_a
        cruise = max(0.0, distance / v - ramp)
        t = max(0.0, elapsed)
        if t < ramp:
            moved, velocity, acceleration = .5*limit_a*t*t, limit_a*t, limit_a
        elif t < ramp + cruise:
            moved, velocity, acceleration = .5*v*ramp + v*(t-ramp), v, 0.0
        elif t < 2*ramp + cruise:
            remaining = 2*ramp + cruise - t
            moved, velocity, acceleration = distance-.5*limit_a*remaining*remaining, limit_a*remaining, -limit_a
        else:
            moved, velocity, acceleration = distance, 0.0, 0.0
        positions.append(float(p0) + sign*moved)
        velocities.append(sign*velocity)
        accelerations_out.append(sign*acceleration)
    return positions, velocities, accelerations_out


class D1Profile:
    """The unrounded LSPB pieces in firmware datManh(), with lech_ms=0 and NQ=1."""
    def __init__(self, points, ticks, blend, tick_hz):
        self.starts, self.pieces = [], []
        self.initial = [float(x) for x in points[0]]
        self.final = [float(x) for x in points[-1]]
        n = len(ticks)
        velocity = [[(points[i+1][j]-points[i][j])*tick_hz/ticks[i] for j in range(6)] for i in range(n)]
        clock = 0.0

        def add(duration_ticks, origin, initial_velocity, acceleration):
            nonlocal clock
            if duration_ticks <= 0:
                return
            duration = duration_ticks/tick_hz
            self.starts.append(clock)
            self.pieces.append((duration, list(origin), list(initial_velocity), list(acceleration)))
            clock += duration

        w0 = blend[0]/tick_hz
        if blend[0]:
            add(blend[0], self.initial, [0.0]*6, [v/(2*w0) for v in velocity[0]])
        for i, segment_ticks in enumerate(ticks):
            base = [float(x) for x in points[i]]
            v = velocity[i]
            previous = velocity[i-1] if i else [0.0]*6
            following = velocity[i+1] if i+1 < n else [0.0]*6
            w_left, w_right = blend[i]/tick_hz, blend[i+1]/tick_hz
            if blend[i]:
                enter = [base[j] + blend[i]*(v[j]-previous[j])/(4*tick_hz) for j in range(6)]
                add(blend[i], enter, [(previous[j]+v[j])/2 for j in range(6)],
                    [(v[j]-previous[j])/(2*w_left) for j in range(6)])
            constant = [base[j] + v[j]*w_left for j in range(6)]
            add(segment_ticks-blend[i]-blend[i+1], constant, v, [0.0]*6)
            if blend[i+1]:
                exit_origin = [base[j] + v[j]*(segment_ticks/tick_hz-w_right) for j in range(6)]
                add(blend[i+1], exit_origin, v, [(following[j]-v[j])/(2*w_right) for j in range(6)])
        if blend[-1]:
            last_v = velocity[-1]
            w_last = blend[-1]/tick_hz
            tail_origin = [self.final[j] - w_last*last_v[j]/4 for j in range(6)]
            add(blend[-1], tail_origin, [v/2 for v in last_v], [-v/(2*w_last) for v in last_v])
        self.duration = clock

    def sample(self, elapsed):
        if elapsed <= 0 or not self.pieces:
            return self.initial[:], [0.0]*6, [0.0]*6
        if elapsed >= self.duration:
            return self.final[:], [0.0]*6, [0.0]*6
        index = bisect.bisect_right(self.starts, elapsed)-1
        duration, origin, velocity, acceleration = self.pieces[index]
        tau = min(duration, elapsed-self.starts[index])
        return ([origin[j]+velocity[j]*tau+.5*acceleration[j]*tau*tau for j in range(6)],
                [velocity[j]+acceleration[j]*tau for j in range(6)], acceleration[:])


def chart_series(history, joint, mode, smoothed=True):
    """Split by phase/gaps, then estimate derivatives without bridging stopped intervals."""
    groups, current = [], []
    for phase, stamp, angles in history:
        if current and (phase != current[-1][0] or stamp-current[-1][1] > .2):
            groups.append(current); current = []
        if current and stamp <= current[-1][1]:
            if stamp == current[-1][1]:
                current[-1] = (phase, stamp, angles)
            continue
        current.append((phase, stamp, angles))
    if current:
        groups.append(current)
    result = []
    for group in groups:
        times, values = [], []
        for i, (_, stamp, angles) in enumerate(group):
            if mode == "q":
                value = float(angles[joint])
            elif smoothed:
                if i < 4:
                    continue
                try:
                    velocity, acceleration = fit_five_samples(group[i-4:i+1], joint)
                except ValueError:
                    continue
                value = velocity if mode == "v" else acceleration
            else:
                if i < (1 if mode == "v" else 2):
                    continue
                t0, t1 = group[i-1][1], stamp
                v1 = (group[i][2][joint]-group[i-1][2][joint])/(t1-t0)
                if mode == "v":
                    value = v1
                else:
                    v0 = (group[i-1][2][joint]-group[i-2][2][joint])/(t0-group[i-2][1])
                    value = 2*(v1-v0)/(stamp-group[i-2][1])
            times.append(stamp); values.append(value)
        if times:
            result.append((times, values))
    return result


def fit_five_samples(window, joint):
    """Quadratic least-squares derivative evaluated near the window center with scaled time.

    Evaluating the quadratic fit near the center of the 5-sample window (instead of the
    trailing endpoint) suppresses quantization staircase oscillation in velocity and
    acceleration while keeping causal 5-sample sliding updates.
    """
    newest = window[-1][1]
    oldest = window[0][1]
    span = newest - oldest
    if span <= 0:
        raise ValueError("Thời gian mẫu phải tăng")
    center = 0.5 * (oldest + newest)
    x = [(row[1] - center) / span for row in window]
    y = [float(row[2][joint]) for row in window]
    s1 = sum(x); s2 = sum(v*v for v in x); s3 = sum(v*v*v for v in x); s4 = sum(v*v*v*v for v in x)
    sy = sum(y); sxy = sum(v * yi for v, yi in zip(x, y)); s2y = sum(v * v * yi for v, yi in zip(x, y))
    A = [[s4, s3, s2], [s3, s2, s1], [s2, s1, len(x)]]
    b = [s2y, sxy, sy]
    for col in range(3):
        pivot = max(range(col, 3), key=lambda row: abs(A[row][col]))
        if abs(A[pivot][col]) < 1e-12:
            raise ValueError("Các mốc thời gian quá gần nhau để tính đạo hàm")
        A[col], A[pivot] = A[pivot], A[col]
        b[col], b[pivot] = b[pivot], b[col]
        divisor = A[col][col]
        A[col] = [value / divisor for value in A[col]]
        b[col] /= divisor
        for row in range(3):
            if row == col:
                continue
            factor = A[row][col]
            if factor == 0:
                continue
            A[row] = [A[row][k] - factor * A[col][k] for k in range(3)]
            b[row] -= factor * b[col]
    quadratic, linear, _ = b
    return linear / span, 2.0 * quadratic / (span * span)


def _scurve_cruise_u(tau, ramp_frac=0.18):
    """Normalized C2 S-Curve with constant-speed cruise phase: u(0)=0, u(1)=1, v(0)=a(0)=v(1)=a(1)=0."""
    w = np.clip(np.asarray(tau, dtype=float), 0.0, 1.0)
    r = float(np.clip(ramp_frac, 0.05, 0.5))
    if r >= 0.499999:
        u = w * w * w * (10.0 + w * (-15.0 + 6.0 * w))
    else:
        inv_r = 1.0 / r
        xi_a = np.clip(w * inv_r, 0.0, 1.0)
        xi_d = np.clip((1.0 - w) * inv_r, 0.0, 1.0)
        int_a = r * (xi_a ** 4) * (2.5 + xi_a * (-3.0 + xi_a))
        int_c = 0.5 * r + (w - r)
        int_d = (1.0 - r) - r * (xi_d ** 4) * (2.5 + xi_d * (-3.0 + xi_d))
        u = np.where(w < r, int_a, np.where(w <= 1.0 - r, int_c, int_d)) / (1.0 - r)
    return np.clip(u, 0.0, 1.0)


def _scurve_cruise_lookahead_u(tau, knot_u, p_d1, ramp_frac=0.18, v_floor=0.28, scale=None):
    """Curvature & sharp-corner velocity look-ahead combined with C2 S-Curve cruise profile for d1."""
    w = np.clip(np.asarray(tau, dtype=float), 0.0, 1.0)
    p_arr = np.asarray(p_d1, dtype=float)
    n_knots = len(p_arr)
    if n_knots < 3 or len(w) < 3:
        return _scurve_cruise_u(w, ramp_frac=ramp_frac)
    if scale is not None:
        p_norm = p_arr / np.maximum(np.asarray(scale, dtype=float), 1e-9)
    else:
        p_norm = p_arr
    v_cap = np.ones(n_knots, dtype=float)
    du_knot = np.maximum(np.diff(knot_u), 1e-6)
    dp_knot = np.diff(p_norm, axis=0)
    dp_norm = np.maximum(np.linalg.norm(dp_knot, axis=1), 1e-9)
    u_vec = dp_knot / dp_norm[:, None]
    cos_th = np.clip(np.sum(u_vec[:-1] * u_vec[1:], axis=1), -1.0, 1.0)
    slope_p = dp_knot / du_knot[:, None]
    d_slope = np.abs(np.diff(slope_p, axis=0))
    ds_mid = 0.5 * (du_knot[:-1] + du_knot[1:])
    kappa_p = np.max(d_slope, axis=1) / np.maximum(ds_mid, 1e-6)
    med_kappa = float(np.median(kappa_p)) if len(kappa_p) else 0.0
    ref_kappa = max(med_kappa * 4.0, 15.0)
    for k in range(1, n_knots - 1):
        c_val = float(cos_th[k - 1])
        kp_val = float(kappa_p[k - 1])
        f_corner = 1.0
        if c_val < 0.92:
            turn_severity = min(1.0, max(0.0, (0.92 - c_val) / 0.92))
            f_corner = max(v_floor, 1.0 - (1.0 - v_floor) * (turn_severity ** 0.85))
        f_curv = 1.0 / math.sqrt(1.0 + max(0.0, kp_val / ref_kappa) ** 2)
        v_cap[k] = max(v_floor, min(1.0, f_corner, max(v_floor, f_curv)))
    if np.all(v_cap >= 0.995):
        return _scurve_cruise_u(w, ramp_frac=ramp_frac)
    a_lat = 1.8
    for k in range(1, n_knots):
        v_cap[k] = min(v_cap[k], math.sqrt(v_cap[k - 1] ** 2 + 2.0 * a_lat * du_knot[k - 1]))
    for k in range(n_knots - 2, -1, -1):
        v_cap[k] = min(v_cap[k], math.sqrt(v_cap[k + 1] ** 2 + 2.0 * a_lat * du_knot[k]))
    r = float(np.clip(ramp_frac, 0.05, 0.5))
    u_grid = np.unique(np.concatenate([np.linspace(0.0, 1.0, max(512, n_knots * 16), dtype=float), np.clip(np.asarray(knot_u, dtype=float), 0.0, 1.0)]))
    v_grid = np.maximum(np.interp(u_grid, knot_u, v_cap), max(float(v_floor), 1e-6))
    du_grid = np.diff(u_grid)
    inv_v = 1.0 / v_grid
    g_cum = np.empty(len(u_grid), dtype=float)
    g_cum[0] = 0.0
    np.cumsum(0.5 * (inv_v[:-1] + inv_v[1:]) * du_grid, out=g_cum[1:])
    g_norm = g_cum / max(float(g_cum[-1]), 1e-300)
    g_norm[0], g_norm[-1] = 0.0, 1.0
    s_target = _scurve_cruise_u(w, ramp_frac=r)
    u_out = np.clip(np.interp(s_target, g_norm, u_grid), 0.0, 1.0)
    if w[0] <= 0.0:
        u_out[0] = 0.0
    if w[-1] >= 1.0:
        u_out[-1] = 1.0
    return u_out


def plan_d1(q, times, info, vp=None, ap=None):
    """Quantize the Python IK path into firmware segments; check pulse speed and blend acceleration."""
    tick = int(info["tick"])
    q_arr = np.asarray(q, dtype=float)
    t_arr = np.asarray(times, dtype=float)
    if len(q_arr) >= 4 and len(t_arr) == len(q_arr) and np.all(np.diff(t_arr) > 0):
        dt_in = np.diff(t_arr)
        if float(np.ptp(dt_in)) <= 1e-6 * max(float(np.mean(dt_in)), 1e-6):
            dq_in = np.diff(q_arr, axis=0)
            dq_norm = np.maximum(np.linalg.norm(dq_in, axis=1), 1e-9)
            u_in = dq_in / dq_norm[:, None]
            cos_in = np.clip(np.sum(u_in[:-1] * u_in[1:], axis=1), -1.0, 1.0)
            if np.any(cos_in < 0.85):
                w_seg = np.ones(len(dt_in), dtype=float)
                for k_c in range(len(cos_in)):
                    if cos_in[k_c] < 0.85:
                        stretch = 1.0 + 0.65 * ((0.85 - float(cos_in[k_c])) / 0.85)
                        w_seg[k_c] = max(w_seg[k_c], stretch)
                        w_seg[k_c + 1] = max(w_seg[k_c + 1], stretch)
                dt_warped = dt_in * w_seg
                dt_warped *= float(t_arr[-1] - t_arr[0]) / max(float(np.sum(dt_warped)), 1e-12)
                times = np.r_[float(t_arr[0]), float(t_arr[0]) + np.cumsum(dt_warped)]
    pts = [angle_pulses(q[0], info)]
    ts = [0.0]
    for k in range(1, len(q)):
        dt = float(times[k] - times[k - 1])
        if dt <= 0:
            raise LoiNhap("Thời gian d1 phải tăng nghiêm ngặt")
        p = angle_pulses(q[k], info)
        divisions = max(1, math.ceil(dt * tick / 60000), int(np.max(np.abs(p - pts[-1])) // 30000) + 1)
        start = pts[-1].copy()
        for j in range(1, divisions + 1):
            pts.append(np.rint(start + (p - start) * j / divisions).astype(np.int64))
            ts.append(float(times[k - 1] - times[0] + dt * j / divisions))
    if len(pts) - 1 > int(info["maxseg"]) and not info.get("stream"):
        raise LoiNhap(f"d1 cần {len(pts)-1} đoạn, firmware hiện chỉ giữ tối đa {int(info['maxseg'])} đoạn trong RAM. "
                      "Cần truyền theo bộ đệm khi đang chạy để giữ nguyên đủ điểm; giảm số mẫu sẽ làm đổi quỹ đạo.")
    ticks = np.diff(np.rint(np.array(ts) * tick).astype(np.int64))
    if np.any(ticks < 1) or np.any(ticks > 65535):
        raise LoiNhap("Đoạn d1 không nằm trong 1..65535 tick; chỉnh Số mẫu hoặc thời gian")
    delta = np.diff(np.array(pts), axis=0)
    if np.any(np.abs(delta) > 32000):
        raise LoiNhap("Độ dời của đoạn vượt 32000 xung")
    velocity = delta / (ticks[:, None] / tick)
    vmax = np.minimum(np.asarray(vp if vp is not None else [info["vmax"]]*6), min(info["vmax"], info["fmax"]))
    exceeded = np.argwhere(np.abs(velocity) > vmax[None, :])
    if len(exceeded):
        i, axis = exceeded[0]
        raise LoiNhap(f"d1 đoạn {i+1}, khớp {axis+1}: {abs(velocity[i,axis]):.0f} xung/s > {vmax[axis]:.0f}. Tăng thời gian d1 hoặc V max.")
    # At a joint, the firmware blends two constant speeds over 2*w ticks.
    blend = []
    for i in range(len(ticks) + 1):
        before = velocity[i - 1] if i else np.zeros(6)
        after = velocity[i] if i < len(ticks) else np.zeros(6)
        limit_a = np.minimum(np.asarray(ap if ap is not None else [info["amax"]]*6), info["amax"])
        required = np.max(np.abs(after - before) / limit_a)
        w = math.ceil(required * tick * 1.05)
        available = min(int(ticks[i-1]) if i else 65535, int(ticks[i]) if i < len(ticks) else 65535) // 2
        if w > available:
            raise LoiNhap(f"d1 gần điểm {i+1}: gia tốc vượt giới hạn. Tăng thời gian d1 hoặc giảm Số mẫu.")
        blend.append(w)
    return pts, ticks, delta, blend


def plan_auto_cycle(q_d1, info, start=None, durations=None):
    """C2 spline through control knots; stream a subpulse LSPB approximation.

    d/d2 have two control points. Internal samples are pulse scheduling data,
    independent of the number of Cartesian input points. d1 knots are uniform
    in time. Limits are checked on the actual quantized firmware profile.
    """
    try:
        from scipy.interpolate import make_interp_spline
    except ImportError as e:
        raise LoiNhap('Cần cài scipy vào Python đang chạy chương trình: python -m pip install scipy') from e
    q = np.asarray(q_d1, dtype=float)
    initial = np.asarray(Q_NHA if start is None else start, dtype=float)
    home = np.asarray(Q_NHA, dtype=float)
    scale = info['spr']*np.asarray(info['ti'])/360
    knots = np.vstack((initial, q, home))
    pulse_knots = (knots-Q_NHA)*scale+info['home']
    vp, ap = min(info['vmax'], info['fmax']), info['amax']
    n1 = len(q)-1
    minimum = np.array([.05, max(1,n1)*.01, .05])
    if durations is None:
        d = np.abs(np.diff(pulse_knots, axis=0))
        td = max(travel_minimum(x,vp,ap) for x in d[0])
        t2 = max(travel_minimum(x,vp,ap) for x in d[-1])
        dt = max(.01, float(np.max(d[1:-1]/vp)) if n1 else .01)
        if n1 > 1:
            dt = max(dt, math.sqrt(float(np.max(np.abs(np.diff(pulse_knots[1:-1],n=2,axis=0))))/ap))
        times = np.maximum(minimum, [td,dt*max(1,n1),t2])
    else:
        times = np.array([float(durations[k]) for k in ('d','d1','d2')])
        if not np.all(np.isfinite(times)) or np.any(times < minimum):
            raise LoiNhap('T nhập quá ngắn hoặc không hữu hạn; tăng T hoặc chọn tự động')

    def build(T, enforce_cpu=True):
        # Fill each segment completely with its two acceleration halves.
        # Leaving even a 1-tick cruise gap creates artificial thin zero-A spikes.
        block_ticks = max(2, round(.02*info['tick']))
        total_target = round(T.sum()*info['tick'])
        count = max(2, total_target//block_ticks)
        last_ticks = round((total_target-(count-1)*block_ticks)/2)
        if last_ticks <= block_ticks//2 and count > 2:
            count -= 1
            last_ticks = round((total_target-(count-1)*block_ticks)/2)
        if count > 30000 or total_target > 39000000:
            raise LoiNhap(f"Time-scaled plan requires {count} segments / {total_target/info['tick']:.3f}s; protocol limit is 30000 segments / {39000000/info['tick']:.0f}s. CPU budget={info.get('synth_pps', math.inf)} pulses/s.")
        ticks = np.full(count,block_ticks,dtype=np.int64); ticks[-1] = last_ticks
        blend = np.empty(count+1,dtype=np.int64); blend[0] = block_ticks//2
        for j in range(count):
            blend[j+1] = ticks[j]-blend[j]
        if blend.min() < 0:
            raise LoiNhap('T quá ngắn cho vùng nối')
        content = T.copy()
        content[0] -= blend[0]/info['tick']
        content[2] -= blend[-1]/info['tick']
        total_ticks = int(ticks.sum())
        if count > 30000 or total_ticks > 39000000:
            raise LoiNhap('Kế hoạch vượt giới hạn truyền; tăng bước d1 hoặc giảm phạm vi đường')
        clock = np.r_[0,np.cumsum(ticks)]
        ct = clock/info['tick']
        t_scale = (total_ticks/info['tick'])/content.sum()
        t_d_end = content[0] * t_scale
        t_d1_end = (content[0] + content[1]) * t_scale
        t_total = content.sum() * t_scale

        def _quintic_u(tau):
            u = np.clip(tau, 0.0, 1.0)
            return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))

        if not n1:
            u_all = _quintic_u(ct / max(t_total, 1e-12))
            pts_eval = pulse_knots[0] + u_all[:, None] * (pulse_knots[-1] - pulse_knots[0])
        else:
            p_start = pulse_knots[0]
            p_d1 = pulse_knots[1:-1]
            p_home = pulse_knots[-1]
            d1_chords = np.linalg.norm(np.diff(p_d1 / np.maximum(scale, 1e-9), axis=0), axis=1)
            seg_ds = np.maximum(d1_chords, 1e-6)
            knot_s = np.r_[0.0, np.cumsum(seg_ds)]
            knot_u = knot_s / max(float(knot_s[-1]), 1e-12)
            knot_u[-1] = 1.0
            k_deg = min(3, len(p_d1) - 1)
            d1_spline = make_interp_spline(knot_u, p_d1, k=k_deg, axis=0)
            pts_eval = np.empty((len(ct), 6), dtype=float)
            m_d = ct <= t_d_end
            m_d1 = (ct > t_d_end) & (ct < t_d1_end)
            m_d2 = ct >= t_d1_end
            if np.any(m_d):
                u_d = _quintic_u(ct[m_d] / max(t_d_end, 1e-12))
                pts_eval[m_d] = p_start + u_d[:, None] * (p_d1[0] - p_start)
            if np.any(m_d1):
                tau_d1 = (ct[m_d1] - t_d_end) / max(t_d1_end - t_d_end, 1e-12)
                ramp_d1 = 0.2 if len(p_d1) >= 8 else 0.32 if len(p_d1) >= 4 else 0.5
                u_d1 = _scurve_cruise_lookahead_u(tau_d1, knot_u, p_d1, ramp_frac=ramp_d1, scale=scale)
                q_d1_eval = d1_spline(u_d1)
                p_lo = np.min(p_d1, axis=0) - 8.0
                p_hi = np.max(p_d1, axis=0) + 8.0
                bad_ax = np.flatnonzero((np.min(q_d1_eval, axis=0) < p_lo) | (np.max(q_d1_eval, axis=0) > p_hi))
                if len(bad_ax) and len(p_d1) >= 3:
                    from scipy.interpolate import PchipInterpolator
                    for ax_i in bad_ax:
                        q_d1_eval[:, int(ax_i)] = PchipInterpolator(knot_u, p_d1[:, int(ax_i)])(u_d1)
                pts_eval[m_d1] = q_d1_eval
            if np.any(m_d2):
                u_d2 = _quintic_u((ct[m_d2] - t_d1_end) / max(t_total - t_d1_end, 1e-12))
                pts_eval[m_d2] = p_d1[-1] + u_d2[:, None] * (p_home - p_d1[-1])
        if ticks.min() < 1 or ticks.max() > 65535:
            raise LoiNhap('Khoảng tick kế hoạch không hợp lệ')
        quantum = 256
        units = np.rint(pts_eval*quantum).astype(np.int64)
        units[0] = np.rint(pulse_knots[0]).astype(np.int64)*quantum
        units[-1] = np.rint(pulse_knots[-1]).astype(np.int64)*quantum
        delta = np.diff(units,axis=0)
        if np.max(np.abs(delta)) > 32000:
            raise LoiNhap('Độ dời gói vượt giới hạn 16 bit')
        velocity = delta/quantum/(ticks[:,None]/info['tick'])
        changes = np.abs(np.diff(np.vstack((np.zeros(6),velocity,np.zeros(6))),axis=0))
        acc = changes/np.maximum(2*blend[:,None]/info['tick'],1e-12)
        ratios = np.ones(3)
        limits = [0.,content[0],content[0]+content[1],content.sum()+.0001]
        ct = clock/info['tick']
        for j in range(3):
            vm = (ct[:-1] >= limits[j]-.021)&(ct[:-1] <= limits[j+1]+.021)
            am = (ct >= limits[j]-.021)&(ct <= limits[j+1]+.021)
            ratios[j] = max(np.max(np.abs(velocity[vm]))/vp if vm.any() else 0,
                            math.sqrt(np.max(acc[am])/ap) if am.any() else 0)
        # CPU budget is separate from driver V/A and electrical pulse limits.
        # Blend velocity is a convex interpolation, so segment endpoint sums
        # bound the sum of absolute axis speeds throughout each blend.
        synthesis_limit = (math.inf if info.get('eventstream') else float(info.get('synth_pps', math.inf)))
        if synthesis_limit <= 0 or math.isnan(synthesis_limit):
            raise LoiNhap('Invalid aggregate pulse-generation limit')
        aggregate = np.sum(np.abs(velocity), axis=1)
        for j in range(3):
            vm = (ct[:-1] >= limits[j]-.021)&(ct[:-1] <= limits[j+1]+.021)
            if enforce_cpu and vm.any():
                ratios[j] = max(ratios[j], float(np.max(aggregate[vm]))/synthesis_limit)
        phase_times = [content[0]+blend[0]/info['tick'],content[1],content[2]+blend[-1]/info['tick']]
        if n1 == 0:
            t_d1_knots = np.array([0.0], dtype=float)
        else:
            ramp_d1_k = 0.2 if len(p_d1) >= 8 else 0.32 if len(p_d1) >= 4 else 0.5
            tau_dense = np.linspace(0.0, 1.0, max(256, len(p_d1) * 8), dtype=float)
            u_dense = _scurve_cruise_lookahead_u(tau_dense, knot_u, p_d1, ramp_frac=ramp_d1_k, scale=scale)
            tau_knots = np.interp(knot_u, u_dense, tau_dense)
            t_d1_knots = tau_knots * float(phase_times[1])
            t_d1_knots[0] = 0.0
            t_d1_knots[-1] = float(phase_times[1])
        plan = dict(pts=units/quantum,ticks=ticks,delta=delta,blend=blend,q=knots,
                    counts=(2,len(q),2),phase_times=phase_times,d1_dt=content[1]/max(1,n1),t_d1=t_d1_knots,
                    duration=(sum(ticks)+blend[0]+blend[-1])/info['tick'],
                    vmax=np.max(np.abs(velocity),axis=0),amax=np.max(acc,axis=0),quantum=quantum,eventstream=bool(info.get('eventstream')),synth_pps_peak=float(np.max(aggregate)),synth_pps_limit=synthesis_limit,
                    interpolation='scurve_c2_cruise_corner_lookahead; firmware subpulse LSPB approximation')
        return plan, ratios

    for _ in range(60):
        plan, ratios = build(times, enforce_cpu=durations is not None)
        if ratios.max() <= 1+1e-9:
            break
        if durations is not None:
            raise LoiNhap('T nhập vượt V/A sau lượng tử xung; tăng T hoặc chọn tự động')
        times *= np.where(ratios > 1, ratios*1.04, 1.)
    else:
        raise LoiNhap('Chưa tìm được nhịp V/A khả thi cho đường này')
    if durations is None:
        # Coordinate search changes each phase separately; a difficult d1 must
        # not stretch the entire approach/return by the same factor.
        for j in range(3):
            lo, hi = minimum[j], times[j]
            for _ in range(9):
                trial = times.copy(); trial[j] = (lo+hi)/2
                candidate, ratios = build(trial, enforce_cpu=False)
                if ratios.max() <= 1+1e-9:
                    hi = trial[j]; plan = candidate; times = trial
                else:
                    lo = trial[j]
    if durations is None:
        # CPU limits must not independently stretch spline phases: changing
        # their relative durations can amplify boundary overshoot indefinitely.
        # Uniform dilation preserves the continuous spline shape and reduces
        # all pulse velocities by the same factor (A scales quadratically).
        plan, ratios = build(times)
        for _ in range(12):
            factor = float(ratios.max())
            if factor <= 1 + 1e-9:
                break
            times *= factor * 1.04
            plan, ratios = build(times)
        else:
            raise LoiNhap('Cannot converge within the pulse-generation budget')
    return plan


class CuaSoRealtime:
    def __init__(self, gui=None, master=None):
        self.standalone = gui is None
        self.gui = self if self.standalone else gui
        self.win = tk.Toplevel(master if self.standalone else gui.root)
        self.win.title("Realtime - robot 6 khớp")
        width = min(1250, self.win.winfo_screenwidth() - 40)
        height = min(900, self.win.winfo_screenheight() - 80)
        self.win.geometry(f"{width}x{height}+20+20")
        self.win.protocol("WM_DELETE_WINDOW", self.close)
        self.serial = None
        self.info = None
        self.busy = False
        self.events = queue.Queue()
        self.plan = None
        self.plan_key = None
        self.actual = None
        self.start_clock = None
        self.running = False
        self.history_sim = []
        self.history_com = []
        self.active_models = {}
        self.last_sample_host = None
        self.last_sample_global = 0.0
        self.phase_offset = 0.0
        self.graphs = {}
        self.graph_views = {}
        self.graph_window = None
        self.graph_panels = {}
        self.graph_switches = {}
        self.chart_cache = {}
        self.run_start = None
        self.cancel = threading.Event()
        self.start_tool = None
        self.trajectory_revision = 0
        self.trajectory_pending = None
        self.trajectory_rows = None
        self.trajectory_validated = None
        self.trajectory_ik = None
        self.auto_plan = None
        self.resume_path = None
        self.paused = False
        self.t_paused = None
        self.pause_duration = 0.0
        self._serial_tx_lock = threading.RLock()
        self._pause_cmd_lock = threading.RLock()
        self._stream_tx_active = False
        self._pending_pause_cmd = None
        self._pause_cmd_unsent = False
        self.pause_pending = False
        self.win.after(40, self.poll)
        self._build()

    def con_song(self):
        return self.win.winfo_exists()

    def nang_len(self):
        self.win.lift()

    def _build(self):
        top = ttk.Frame(self.win, padding=8)
        top.pack(fill="x")
        ttk.Label(top, text="Cổng COM").grid(row=0, column=0)
        self.port = ttk.Combobox(top, width=18)
        self.port.grid(row=0, column=1, padx=5)
        ttk.Button(top, text="Quét cổng", command=self.scan).grid(row=0, column=2)
        ttk.Button(top, text="Test COM", command=self.test_com).grid(row=0, column=3, padx=5)
        self.state = ttk.Label(top, text="Chưa kết nối")
        self.state.grid(row=0, column=4, padx=8)
        self.scan()

        if self.standalone:
            self._build_trajectory_input()

        cfg = ttk.LabelFrame(self.win, text="Chạy tay — V/A ở đây chỉ áp dụng cho chạy tay", padding=8)
        cfg.pack(fill="x", padx=8, pady=4)
        self.duration = {}
        for col, (key, label, default) in enumerate((("d", "Gốc → đầu d1 (s)", "8"), ("d1", "Hoàn thành d1 (s)", "20"), ("d2", "Cuối d1 → gốc (s)", "8"))):
            ttk.Label(cfg, text=label).grid(row=0, column=2*col, sticky="w")
            e = ttk.Entry(cfg, width=9)
            e.insert(0, default)
            e.grid(row=0, column=2*col+1, padx=(3, 14))
            self.duration[key] = e
            if self.standalone:
                e.grid_remove()
        if self.standalone:
            for child in cfg.grid_slaves(row=0):
                child.grid_remove()
        ttk.Label(cfg, text="Khớp").grid(row=1, column=0)
        if self.standalone:
            timing_cfg = ttk.LabelFrame(self.win, text='Thời gian tự động / nhập riêng từng đoạn', padding=5)
            timing_cfg.pack(fill='x', padx=8, before=cfg)
            self.auto_time_mode = tk.StringVar(value='auto')
            ttk.Radiobutton(timing_cfg, text='T tự động', variable=self.auto_time_mode, value='auto').pack(side='left')
            ttk.Radiobutton(timing_cfg, text='Nhập T từng đoạn', variable=self.auto_time_mode, value='fixed').pack(side='left')
            for name, default in (('d','8'), ('d1','20'), ('d2','8')):
                ttk.Label(timing_cfg, text=f'T {name} (s):').pack(side='left', padx=(8,2))
                entry = ttk.Entry(timing_cfg, width=8)
                entry.insert(0,default); entry.pack(side='left')
                self.duration[name] = entry
        ttk.Label(cfg, text="Góc quay tay tương đối (°)").grid(row=1, column=1, columnspan=2)
        ttk.Label(cfg, text="V max (°/s)").grid(row=1, column=3)
        ttk.Label(cfg, text="A max (°/s²)").grid(row=1, column=4)
        ttk.Label(cfg, text="Chỉ áp dụng chạy tay.\nTự động lấy giới hạn V/A từ firmware\nvà tính nhịp cho toàn chuỗi.", wraplength=280).grid(row=2, column=5, rowspan=5, sticky="nw", padx=8)
        self.jog, self.vmax, self.amax = [], [], []
        for i in range(6):
            ttk.Label(cfg, text=str(i+1)).grid(row=i+2, column=0)
            for col, default, target in ((1, "0", self.jog), (3, "20", self.vmax), (4, "30", self.amax)):
                e = ttk.Entry(cfg, width=12)
                e.insert(0, default)
                e.grid(row=i+2, column=col, sticky="w", pady=2)
                target.append(e)
        actions = ttk.Frame(self.win, padding=8)
        actions.pack(fill="x")
        ttk.Button(actions, text="Kiểm tra khả thi", command=self.check).pack(side="left", padx=4)
        ttk.Button(actions, text="Bắt đầu: d → d1 → d2", command=self.start).pack(side="left", padx=4)
        ttk.Button(actions, text="Chạy tay tương đối", command=self.manual).pack(side="left", padx=4)
        self.home_button = ttk.Button(actions, text="Set gốc tại vị trí hiện tại", command=self.set_home)
        self.home_button.pack(side="left", padx=4)
        ttk.Button(actions, text="Dừng khẩn X", command=self.stop).pack(side="left", padx=4)
        self.pause_button = ttk.Button(actions, text="Tạm dừng", command=self.pause_auto)
        self.pause_button.pack(side="left", padx=4)
        ttk.Button(actions, text="Chạy tiếp", command=self.resume_auto).pack(side="left", padx=4)
        ttk.Button(actions, text="Về gốc", command=self.return_home).pack(side="left", padx=4)
        chart_buttons = ttk.Frame(self.win, padding=(8, 0))
        chart_buttons.pack(fill="x")
        ttk.Button(chart_buttons, text='Mô phỏng d → d1 → d2', command=self.simulate_cycle).pack(side='left', padx=4)
        for mode, label in (("q", "Đồ thị góc"), ("v", "Đồ thị vận tốc"), ("a", "Đồ thị gia tốc")):
            ttk.Button(chart_buttons, text=label, command=lambda m=mode: self.show_graph(m)).pack(side="left", padx=4)
        self.timing_rows = {}
        self.timing = ttk.Treeview(self.win, columns=("phase", "request", "sim", "actual", "diff", "wait", "status"), show="headings", height=4)
        for key, title, width in (("phase", "Đoạn", 55), ("request", "Thời gian nhập (s)", 125), ("sim", "Tính toán chuyển động (s)", 175), ("actual", "Arduino đo (s)", 115), ("diff", "Thực − tính (s)", 115), ("wait", "Chờ sau chạy (s)", 125), ("status", "Trạng thái", 150)):
            self.timing.heading(key, text=title)
            self.timing.column(key, width=width, anchor="center")
        self.timing.pack(fill="x", padx=8, pady=3)
        for name in ("d", "d1", "d2", "tay", "chuỗi"):
            self.timing.insert("", "end", iid=name, values=(name, "—", "—", "—", "—", "—", "Chưa chạy"))
        report_box = ttk.LabelFrame(self.win, text="Nhật ký / điểm IK không hợp lệ")
        report_box.pack(fill="x", padx=8, pady=3)
        report_controls = ttk.Frame(report_box)
        report_controls.pack(fill="x")
        self.report_toggle = ttk.Button(report_controls, text="Ẩn nhật ký", command=self._toggle_report)
        self.report_toggle.pack(side="left", padx=3)
        ttk.Button(report_controls, text="Xóa nhật ký", command=self.clear_report).pack(side="left", padx=3)
        ttk.Button(report_controls, text="Lên đầu", command=lambda: self.report.see("1.0")).pack(side="left", padx=3)
        ttk.Button(report_controls, text="Xuống cuối", command=lambda: self.report.see("end")).pack(side="left", padx=3)
        self.report_body = ttk.Frame(report_box)
        self.report_body.pack(fill="x")
        self.report = tk.Text(self.report_body, height=5, wrap="word")
        report_scroll = ttk.Scrollbar(self.report_body, orient="vertical", command=self.report.yview)
        self.report.configure(yscrollcommand=report_scroll.set)
        self.report.pack(side="left", fill="both", expand=True)
        report_scroll.pack(side="right", fill="y")
        plots = ttk.Frame(self.win)
        plots.pack(fill="both", expand=True, padx=8, pady=5)
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        self.fig = Figure(figsize=(10, 4), dpi=100)
        self.axes = [self.fig.add_subplot(121, projection="3d"), self.fig.add_subplot(122, projection="3d")]
        self.axes[0].set_title("Robot theo tính toán")
        self.axes[1].set_title("Vị trí xung Arduino qua COM (không encoder)")
        self.canvas = FigureCanvasTkAgg(self.fig, master=plots)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self.draw_robot(self.axes[0], Q_NHA)
        self.draw_robot(self.axes[1], Q_NHA)
        self._build_visibility(plots)

    def _build_visibility(self, plots):
        toolbar = ttk.Frame(self.win, padding=3)
        toolbar.pack(fill='x', before=self.win.winfo_children()[0])
        ttk.Label(toolbar, text='Hiện khung:').pack(side='left')
        self.frame_switches = []
        children = [w for w in self.win.winfo_children() if w not in (toolbar, plots) and w.winfo_manager() == 'pack']
        names = ['COM', 'Quỹ đạo', 'Nhập T', 'Chạy tay', 'Điều khiển', 'Mở đồ thị', 'Thời gian', 'Nhật ký']
        for i, child in enumerate(children):
            variable = tk.BooleanVar(value=True)
            settings = child.pack_info()
            def toggle(w=child, v=variable, settings=settings):
                if v.get():
                    w.pack(**{k: value for k, value in settings.items() if k != 'in'}, before=plots)
                else:
                    w.pack_forget()
                self.fig.subplots_adjust(left=.01, right=.99, bottom=.02, top=.94, wspace=.02)
                self.canvas.draw_idle()
            ttk.Checkbutton(toolbar, text=names[i] if i < len(names) else f'Khung {i+1}',
                            variable=variable, command=toggle).pack(side='left')
            self.frame_switches.append((variable, toggle))
        def all_frames(show):
            for v, fn in self.frame_switches:
                v.set(show); fn()
        ttk.Button(toolbar, text='Chỉ robot', command=lambda: all_frames(False)).pack(side='left')
        ttk.Button(toolbar, text='Hiện hết', command=lambda: all_frames(True)).pack(side='left')
        ttk.Button(toolbar, text='DỪNG X', command=self.stop).pack(side='right')

    def _build_trajectory_input(self):
        box = ttk.LabelFrame(self.win, text="Quỹ đạo d1 (Excel: XYZ; RPY tùy chọn, mặc định 180°, 0°, 0°; không cần cột t)", padding=6)
        box.pack(fill="x", padx=8, pady=4)
        ttk.Label(box, text="1. Chọn Excel và bước mm → 2. Test IK → 3. Kiểm tra khả thi → "
                            "4. Test COM, Set gốc → 5. Bắt đầu", foreground="#23527c").pack(anchor="w", pady=(0, 4))
        buttons = ttk.Frame(box)
        buttons.pack(fill="x")
        ttk.Label(buttons, text="Khoảng cách hai điểm d1 (mm):").pack(side="left", padx=(0, 3))
        self.d1_spacing = ttk.Entry(buttons, width=8)
        self.d1_spacing.insert(0, "2")
        self.d1_spacing.pack(side="left", padx=(0, 8))
        self.d1_sample_count = ttk.Entry(buttons, width=8)
        self.d1_sample_count.bind("<KeyRelease>", lambda _e: self.trajectory_status.config(
            text="Số điểm đã đổi — nhấn Test quỹ đạo / IK lại"))
        ttk.Button(buttons, text="Nhập quỹ đạo từ Excel", command=self.import_trajectory_excel).pack(side="left", padx=3)
        ttk.Button(buttons, text="Test quỹ đạo / IK", command=self.test_trajectory).pack(side="left", padx=3)
        self.trajectory_status = ttk.Label(buttons, text="Chưa có quỹ đạo được kiểm tra")
        self.trajectory_status.pack(side="left", padx=10)
        self.transfer_status = ttk.Label(box, text="Bộ đệm Arduino: chưa nạp")
        self.transfer_status.pack(anchor="w", pady=(4, 0))

    def trajectory_key(self):
        if not self.standalone:
            return self.gui.trajectory_key()
        return (self.trajectory_revision, self.d1_spacing.get().strip() if hasattr(self, 'd1_spacing') else self.d1_sample_count.get().strip())

    def _requested_d1_count(self):
        raw = self.d1_sample_count.get().strip()
        if not raw:
            return None  # tự chọn gần 200 điểm nếu để trống
        if not raw.isdecimal() or not 2 <= int(raw) <= 30001:
            raise LoiNhap("Tổng điểm d1 phải là số nguyên từ 2 đến 30001; để trống để tự chọn")
        return int(raw)

    def quy_dao_da_kiem_tra(self):
        if self.trajectory_validated is None or self.trajectory_validated[0] != self.trajectory_key():
            raise LoiNhap("Chưa Test quỹ đạo / IK hoặc dữ liệu đã đổi. Kiểm tra lại ngay trên cửa sổ Realtime.")
        return self.trajectory_validated[1:]

    def _set_trajectory_source(self, data, rows, description):
        self.trajectory_revision += 1
        self.trajectory_pending = data
        self.trajectory_rows = rows
        self.trajectory_validated = None
        self.trajectory_ik = None
        self.plan = None
        self.plan_key = None
        self.trajectory_status.config(text=description + " — nhấn Test quỹ đạo / IK")
        self.transfer_status.config(text="Bộ đệm Arduino: chưa nạp quỹ đạo mới")

    def import_trajectory_excel(self):
        if self.busy:
            self.log("Đợi chuyển động hiện tại kết thúc trước khi nhập quỹ đạo mới")
            return
        try:
            count = self._requested_d1_count()
        except LoiNhap as e:
            self.log(e)
            return
        path = filedialog.askopenfilename(parent=self.win, title="Chọn Excel điểm d1: x, y, z; rx, ry, rz tùy chọn",
                                          filetypes=[("Excel", "*.xlsx *.xlsm"), ("Tất cả", "*.*")])
        if not path:
            return
        try:
            data = doc_d1_realtime_excel(path, sample_count=count)
        except Exception as e:
            self.trajectory_status.config(text="File Excel không hợp lệ; quỹ đạo trước vẫn được giữ" if
                                          self.trajectory_pending is not None else "File Excel không hợp lệ")
            self.log("Không nhập được Excel: " + str(e))
            return
        self._set_trajectory_source(data, data["labels"],
                                    f"{os.path.basename(path)}: {len(data['input_P'])} → {len(data['P'])} điểm")
        self.log(f"Đã nhập {len(data['input_P'])} điểm từ {os.path.basename(path)}; "
                 "Các điểm này xác định đường nguồn; Test IK sẽ tái lấy mẫu toàn đường. "
                  "Test IK sẽ chia lại theo bước mm; Kiểm tra khả thi tự tính nhịp toàn chuỗi.")

    def _report_ik_failure(self, errors, jumps, P, rows, stage):
        label = "điểm Excel" if stage == "đầu vào" else "điểm d1 sau chia đều"
        if errors:
            self.trajectory_status.config(text=f"IK lỗi {len(errors)}/{len(P)} {label}")
            self.log(f"IK KHÔNG HỢP LỆ ở {stage}: {len(errors)}/{len(P)} điểm không giải được:")
            for k, reason in errors:
                self.log(f"{label} {k+1} (Excel hàng {rows[k]}, XYZ={P[k,0]:.2f}, "
                         f"{P[k,1]:.2f}, {P[k,2]:.2f} mm): {reason}")
        elif jumps:
            self.trajectory_status.config(text=f"IK đứt nhánh ở {len(jumps)} {label}")
            self.log(f"IK không liên tục ở {stage}: {len(jumps)} điểm:")
            for k, joint, before, after, _ in jumps:
                self.log(f"{label} {k+1} (Excel hàng {rows[k]}): khớp {joint+1} "
                         f"nhảy {math.degrees(before):.1f}° → {math.degrees(after):.1f}°")
        else:
            return False
        self._show_report(True)
        return True

    def test_trajectory(self):
        if self.busy:
            self.log("Đợi chuyển động hiện tại kết thúc trước khi thay quỹ đạo")
            return False
        self.trajectory_validated = None
        self.trajectory_ik = None
        self.plan = None
        self.plan_key = None
        try:
            if self.trajectory_pending is None:
                raise LoiNhap("Nhập Excel điểm d1 (ít nhất x, y, z) trước")
            old = self.trajectory_pending
            if hasattr(self, 'd1_spacing'):
                data = tao_d1_theo_buoc(old['input_P'], old['input_RPY'], old['input_rows'], float(self.d1_spacing.get()))
            else:
                data = tao_d1_di_qua_diem(old["input_P"], old["input_RPY"],
                                          old["input_rows"], self._requested_d1_count())
            self.trajectory_pending = data
            self.trajectory_rows = data["labels"]
            P_input, RPY_input = data["input_P"], data["input_RPY"]
            _, errors, jumps = giai_ik(P_input, RPY_input, Q_NHA)
            if self._report_ik_failure(errors, jumps, P_input, data["input_rows"], "đầu vào"):
                return False
            t, P, RPY = data["t"], data["P"], data["RPY"]
            Q, errors, jumps = giai_ik(P, RPY, Q_NHA)
            if self._report_ik_failure(errors, jumps, P, self.trajectory_rows, "sau chia đều"):
                return False
            if not np.all(np.isfinite(Q)):
                raise LoiNhap("IK trả về góc không hữu hạn")
        except (LoiNhap, ValueError, TypeError, OverflowError) as e:
            self.trajectory_status.config(text="Quỹ đạo chưa hợp lệ")
            self.log("Test quỹ đạo / IK: " + str(e))
            return False
        self.trajectory_validated = (self.trajectory_key(), t.copy(), P.copy(), RPY.copy())
        self.trajectory_ik = Q.copy()
        spacing = data["distances"]
        spread = 100*np.ptp(spacing)/spacing.mean()
        self.trajectory_status.config(text=f"IK hợp lệ: {len(P)} điểm d1")
        self.log(f"IK hợp lệ: tái lấy mẫu đường từ {len(P_input)} điểm Excel thành {len(P)} điểm d1, giữ hai đầu. "
                 f"Khoảng cách XYZ mỗi bước trung bình {spacing.mean():.4f} mm, "
                 f"lệch max-min {np.ptp(spacing):.4f} mm "
                 f"({spread:.2f}%). "
                  "Kiểm tra khả thi sẽ tự tính nhịp theo giới hạn V/A firmware.")
        if 'remainder' in data:
            self.log(f"Bước XYZ đặt {float(self.d1_spacing.get()):g} mm; "
                     f"bước dư ở {data['remainder_end']}: {data['remainder']:.6f} mm "
                     "(0 nghĩa là không có bước dư). Các điểm Excel bên trong xác định đường, không bắt buộc trùng điểm chia.")
        self.log("Góc khớp đầu (°): " + ", ".join(f"{angle:.2f}" for angle in np.degrees(Q[0])))
        self.log("Góc khớp cuối (°): " + ", ".join(f"{angle:.2f}" for angle in np.degrees(Q[-1])))
        return True

    def log(self, msg):
        at_bottom = self.report.yview()[1] >= 0.999
        self.report.insert("end", str(msg) + "\n")
        if at_bottom:
            self.report.see("end")

    def clear_report(self):
        self.report.delete("1.0", "end")

    def _show_report(self, show):
        if show and not self.report_body.winfo_manager():
            self.report_body.pack(fill="x")
        elif not show and self.report_body.winfo_manager():
            self.report_body.pack_forget()
        self.report_toggle.config(text="Ẩn nhật ký" if show else "Hiện nhật ký")

    def _toggle_report(self):
        self._show_report(not bool(self.report_body.winfo_manager()))

    def scan(self):
        try:
            from serial.tools import list_ports
            ports = [p.device for p in list_ports.comports()]
            self.port["values"] = ports
            if ports and not self.port.get():
                self.port.set(ports[0])
        except ImportError:
            self.log("Cần cài pyserial: pip install pyserial") if hasattr(self, "report") else None

    def test_com(self):
        if self.busy:
            return
        port = self.port.get().strip()
        self._worker(lambda: self._connect(port))

    def _connect(self, port):
        import serial
        if not port:
            raise LoiNhap("Chọn cổng COM trước")
        self.info = None
        self.plan = None
        self.plan_key = None
        if self.serial is not None:
            self.serial.close()
        self.serial = serial.Serial(port, 250000, timeout=.01, write_timeout=2)
        time.sleep(2.2)  # Mega reset khi mở COM
        self.serial.reset_input_buffer()
        self._serial_rx = bytearray()
        self.info = parse_info(self.command("?", "INFO", 4))
        if not self.info["donefix"]:
            raise LoiNhap("Arduino đang chạy firmware cũ: cần nạp lại chay_quy_dao_chinh_xac.ino "
                          "có donefix=1, rồi Test COM lại")
        if not self.info["moveplan"]:
            raise LoiNhap("Arduino chưa có lệnh M cho d/d2: nạp lại chay_quy_dao_chinh_xac.ino, rồi Test COM lại")
        if not self.info["linkstop"]:
            raise LoiNhap("Arduino chưa tự dừng khi gói K lỗi: nạp lại chay_quy_dao_chinh_xac.ino, rồi Test COM lại")
        self.events.put(("info", self.info))
        self.events.put(("log", "Firmware eventstream=" + str(int(self.info["eventstream"])) +
                         (f"; eventcapacity={self.info['eventcapacity']}; eventbatch={self.info['eventbatch']}." if self.info["eventstream"] else
                          "; upload chay_quy_dao_chinh_xac.ino v10 to enable host pulse timing.")))

    def command(self, line, expected, timeout=3):
        self._write_serial((line + "\n").encode("ascii"), "lệnh COM")
        return self._reply(expected, timeout)

    def _write_serial(self, payload, context):
        lock = getattr(self, "_serial_tx_lock", None)
        if lock is not None:
            with lock:
                written = self.serial.write(payload)
        else:
            written = self.serial.write(payload)
        if written != len(payload):
            raise LoiNhap(f"COM chỉ gửi {written}/{len(payload)} byte ({context})")

    def _serial_line(self):
        # Serial timeouts are polling intervals, never message delimiters.
        incoming = getattr(self, '_serial_rx', bytearray())
        if b'\n' not in incoming:
            incoming.extend(self.serial.readline())
        if len(incoming) > 4096:
            raise LoiNhap('COM response exceeds maximum line size')
        if b'\n' not in incoming:
            self._serial_rx = incoming
            return ''
        raw, _, remainder = incoming.partition(b'\n')
        self._serial_rx = bytearray(remainder)
        return raw.decode('ascii', 'replace').strip()

    def _reply(self, expected, timeout=3):
        deadline = time.monotonic() + timeout
        unexpected = []
        while time.monotonic() < deadline:
            answer = self._serial_line()
            if answer.startswith("ERR"):
                raise LoiNhap("Arduino: " + answer)
            if answer == expected or (not expected.startswith("OK K ") and answer.startswith(expected)):
                return answer
            if answer:
                unexpected.append(answer[:100])
                unexpected = unexpected[-3:]
        raise LoiNhap("Arduino không trả lời " + expected +
                      ("; phản hồi cuối: " + " | ".join(unexpected) if unexpected else "; không nhận được dòng nào"))

    def _inputs_key(self):
        g = self.gui
        return (g.trajectory_key(),
                *(e.get() for e in self.duration.values()),
                *(e.get() for e in self.vmax), *(e.get() for e in self.amax),
                self.port.get())

    def _read_inputs(self):
        self.gui.quy_dao_da_kiem_tra()
        durations, vp, ap, jog = self._read_motion_inputs(with_duration=True)
        return durations, vp, ap, jog

    def _read_motion_inputs(self, with_duration=False, info_override=None):
        info = info_override if info_override is not None else self.info
        if info is None:
            raise LoiNhap("Nhấn Test COM trước")
        if not info.get("timing"):
            raise LoiNhap("Nạp bản Arduino mới có timing=1 để đo thời gian d/d2/chạy tay, rồi Test COM lại")
        durations = {k: float(e.get()) for k, e in self.duration.items()} if with_duration else None
        if with_duration and any(not math.isfinite(x) or x <= 0 for x in durations.values()):
            raise LoiNhap("Ba thời gian phải là số dương")
        v = np.array([float(e.get()) for e in self.vmax])
        a = np.array([float(e.get()) for e in self.amax])
        jog = np.array([float(e.get()) for e in self.jog])
        if not np.all(np.isfinite(v)) or not np.all(np.isfinite(a)) or not np.all(np.isfinite(jog)) or np.any(v <= 0) or np.any(a <= 0):
            raise LoiNhap("Góc, V max, A max phải là số hữu hạn; V và A phải dương")
        scale = info["spr"] * info["ti"] / 360
        vp = np.floor(np.minimum(v * scale, min(info["vmax"], info["fmax"]))).astype(int)
        ap = np.floor(np.minimum(a * scale, info["amax"])).astype(int)
        if np.any(vp < 1) or np.any(ap < 1):
            raise LoiNhap("V/A max quá nhỏ: dưới 1 xung/s hoặc xung/s²")
        self.log("V max dùng (°/s): " + ", ".join(f"{x:.2f}" for x in vp/scale) + "; A max dùng (°/s²): " + ", ".join(f"{x:.2f}" for x in ap/scale))
        return durations, vp, ap, jog

    def _check_auto(self):
        if self.busy:
            return False
        try:
            self.quy_dao_da_kiem_tra()
            if self.auto_plan is not None and self.plan_key == self._auto_key():
                return True
            info = self.info or offline_firmware_info()
            requested = {k: float(v.get()) for k,v in self.duration.items()} if self.auto_time_mode.get() == 'fixed' else None
            plan = plan_auto_cycle(np.degrees(self.trajectory_ik), info, durations=requested)
            self.auto_plan = plan
            self.plan_key = self._auto_key()
            for name, value in zip(('d','d1','d2'), plan['phase_times']):
                self.update_timing(name, request=requested[name] if requested else None, sim=value, status='Đã tính')
            self.log('T tính được: ' + '; '.join(f'{k}={v:.6f} s' for k,v in zip(('d','d1','d2'),plan['phase_times'])) +
                     f"; mỗi khoảng d1 = {plan['d1_dt']:.6f} s (đều nhau).")
            scale = info['spr']*info['ti']/360
            self.log(f"Tự động: d={plan['counts'][0]} điểm; d1={plan['counts'][1]} điểm; "
                     f"d2={plan['counts'][2]} điểm. Toàn chuỗi {plan['duration']:.3f} s, "
                     f"{len(plan['ticks'])} đoạn, một lần G liên tục.")
            self.log("V đỉnh tự động (°/s): " + ', '.join(f'{v:.2f}' for v in plan['vmax']/scale) +
                     "; A đỉnh (°/s²): " + ', '.join(format(a, '.2f') for a in plan['amax']/scale))
            self.log('d/d2: mỗi đoạn 2 mốc điều khiển; dữ liệu phát xung bên trong được tự sinh riêng. '
                     'Nội suy spline C2, tối ưu T từng phần; d1 giữ nhịp đều. '
                     'Đã kiểm V/A của kế hoạch lượng tử; chưa kiểm va chạm.')
            self.update_timing('chuỗi', sim=plan['duration'], status='Đã tính' if self.info else 'Sơ bộ, chưa COM')
            return True
        except (LoiNhap, ValueError, OverflowError) as e:
            self.auto_plan = None
            self.log('Chưa khả thi: '+str(e))
            return False

    def _start_auto(self):
        if self.busy:
            return
        if self.info is None or not self.info['homed']:
            return self.log('Test COM và Set gốc trước khi chạy tự động')
        if self.auto_plan is None or self.plan_key != self._auto_key():
            if not self._check_auto():
                return
        self._run_auto(self.auto_plan, require_home=True)

    def _auto_key(self):
        return (self.trajectory_key(), self.auto_time_mode.get(), *(self.duration[k].get() for k in ('d','d1','d2')))

    def simulate_cycle(self):
        if self.busy:
            return self.log('Đang chạy; dừng trước khi mở mô phỏng mới')
        if not self._check_auto():
            return
        plan = self.auto_plan
        self.simulation_info = self.info or offline_firmware_info()
        self.simulation_model = D1Profile(plan['pts'], plan['ticks'], plan['blend'], self.simulation_info['tick'])
        self.simulation_clock = time.monotonic()
        self.simulation_next_sample = 0
        self.sim_kinematics = {}
        self.simulation_active = True
        self.busy = True
        self.history_sim.clear()
        self.chart_cache.clear()
        self.log('Mô phỏng toàn chuỗi trên robot bên trái; T d1 chia đều cho mọi khoảng điểm.')

    def _run_auto(self, plan, require_home=False):
        if math.isfinite(plan.get('synth_pps_limit', math.inf)):
            self.log(f"CPU pulse budget: {plan['synth_pps_peak']:.1f}/{plan['synth_pps_limit']:.0f} pulses/s total; phase times include this provisional limit.")
        self.stream_phase = 'chuỗi'
        self.stream_quantum = plan.get('quantum',1)
        self.active_models = {'chuỗi': D1Profile(plan['pts'], plan['ticks'], plan['blend'], self.info['tick'])}
        self.history_sim.clear(); self.history_com.clear()
        self.sim_kinematics = {}
        self.last_sample_host = None
        self.last_sample_global = 0.
        self.last_motion_elapsed = 0.
        self.paused = False
        self.t_paused = None
        self.pause_duration = 0.0
        self._stream_tx_active = False
        self._pending_pause_cmd = None
        self._pause_cmd_unsent = False
        self.pause_pending = False
        if hasattr(self, 'pause_button'):
            self.pause_button.config(text="Tạm dừng")
        self.resume_path = plan
        def run():
            fresh = parse_info(self.command('?', 'INFO'))
            if fresh.get('subpulse',1) < self.stream_quantum:
                raise LoiNhap('Cần nạp lại chay_quy_dao_chinh_xac.ino có subpulse=256 trước khi chạy tự động')
            if not fresh['homed'] or not fresh['linkstop']:
                raise LoiNhap('Arduino reset/chưa Set gốc hoặc firmware cũ; Test COM lại')
            if require_home and not np.array_equal(fresh['pos'], fresh['home']):
                raise LoiNhap('Robot chưa ở gốc theo bộ đếm; dùng Về gốc trước')
            if not np.array_equal(fresh['pos'], plan['pts'][0]):
                raise LoiNhap('Vị trí đã đổi sau khi lập kế hoạch; tính lại trước khi chạy')
            self.info = fresh
            if plan.get('eventstream') and not fresh['eventstream']:
                raise LoiNhap('Firmware needs eventstream=1; upload chay_quy_dao_chinh_xac.ino v10')
            if fresh['eventstream']:
                self._send_event_stream(plan, self.active_models['chuỗi'])
            else:
                self._send_d1_stream(plan['pts'], plan['ticks'], plan['delta'], plan['blend'])
            self.resume_path = None
            self.events.put(('log', 'Hoàn thành liên tục d → d1 → d2, đã về gốc theo bộ đếm xung'))
        self._worker(run)

    def pause_auto(self):
        if getattr(self, 'simulation_active', False):
            if not getattr(self, 'paused', False):
                self.paused = True
                self.t_paused = time.monotonic()
                if hasattr(self, 'pause_button'):
                    self.pause_button.config(text="Đang tạm dừng")
                self.log('Đã tạm dừng mô phỏng tại chỗ; nhấn Chạy tiếp để tiếp tục')
            return
        if not self.busy or not self.serial or not self.serial.is_open:
            return self.log('Robot không trong trạng thái đang chạy để tạm dừng')
        p_lock = getattr(self, '_pause_cmd_lock', None) or getattr(self, '_serial_tx_lock', None)
        if p_lock is None:
            p_lock = threading.RLock()
            self._pause_cmd_lock = p_lock
        already_paused = False
        try:
            with p_lock:
                if (getattr(self, 'cancel', None) is not None and self.cancel.is_set()) or getattr(self, '_pending_pause_cmd', None) == b"X\n":
                    return
                cancel_pending_c = bool(
                    getattr(self, '_stream_tx_active', False)
                    and getattr(self, '_pause_cmd_unsent', False)
                    and getattr(self, '_pending_pause_cmd', None) == b"C\n"
                )
                if not self.busy or ((getattr(self, 'paused', False) or getattr(self, 'pause_pending', False)) and not cancel_pending_c):
                    already_paused = True
                else:
                    self.paused = True
                    if getattr(self, 't_paused', None) is None or not cancel_pending_c:
                        self.t_paused = time.monotonic()
                    if getattr(self, '_stream_tx_active', False):
                        if cancel_pending_c:
                            self._pending_pause_cmd = None
                            self._pause_cmd_unsent = False
                            self.pause_pending = False
                        else:
                            self._pending_pause_cmd = b"P\n"
                            self._pause_cmd_unsent = True
                            self.pause_pending = True
                    else:
                        self._pause_cmd_unsent = False
                        self.pause_pending = False
                        self._write_serial(b"P\n", "lệnh tạm dừng P")
            if already_paused:
                return self.log('Robot đang ở trạng thái tạm dừng; nhấn Chạy tiếp để tiếp tục')
            if hasattr(self, 'pause_button'):
                self.pause_button.config(text="Đang tạm dừng")
            self.log('Đã gửi P (PAUSE); giữ nguyên ENA và hàng đợi xung tại chỗ')
        except Exception as e:
            with p_lock:
                self.paused = False
                self.t_paused = None
                self._pause_cmd_unsent = False
                self.pause_pending = False
            self.log(e)

    def _flush_pending_pause_cmd(self):
        p_lock = getattr(self, '_pause_cmd_lock', None) or getattr(self, '_serial_tx_lock', None)
        if p_lock is None:
            p_lock = threading.RLock()
            self._pause_cmd_lock = p_lock
        with p_lock:
            cmd_pc = getattr(self, '_pending_pause_cmd', None)
            if cmd_pc is not None:
                self._pending_pause_cmd = None
                self._pause_cmd_unsent = False
                self.pause_pending = False
        if cmd_pc is not None:
            self._write_serial(cmd_pc, "lệnh tạm dừng / tiếp tục / dừng P/C/X")
            if cmd_pc == b"X\n":
                self.log("Đã gửi X; chờ Arduino xác nhận dừng")
            elif cmd_pc == b"C\n":
                with p_lock:
                    dt_p = max(0.0, time.monotonic() - (self.t_paused or time.monotonic()))
                    self.pause_duration = getattr(self, 'pause_duration', 0.0) + dt_p
                    if getattr(self, 'phase_clock', None) is not None:
                        self.phase_clock += dt_p
                    self.paused = False
                    self.t_paused = None

    def resume_auto(self):
        if getattr(self, 'paused', False) or getattr(self, 'pause_pending', False):
            p_lock = getattr(self, '_pause_cmd_lock', None) or getattr(self, '_serial_tx_lock', None)
            if p_lock is None:
                p_lock = threading.RLock()
                self._pause_cmd_lock = p_lock
            if getattr(self, 'simulation_active', False):
                dt_pause = max(0.0, time.monotonic() - (self.t_paused or time.monotonic()))
                self.pause_duration = getattr(self, 'pause_duration', 0.0) + dt_pause
                self.paused = False
                self.pause_pending = False
                self.t_paused = None
                if hasattr(self, 'pause_button'):
                    self.pause_button.config(text="Tạm dừng")
                self.simulation_clock += dt_pause
                return self.log('Tiếp tục mô phỏng từ vị trí tạm dừng')
            with p_lock:
                if getattr(self, '_stream_tx_active', False) and (
                    getattr(self, '_pause_cmd_unsent', False) and getattr(self, '_pending_pause_cmd', None) == b"P\n"
                ):
                    self._pending_pause_cmd = None
                    self._pause_cmd_unsent = False
                    self.pause_pending = False
                    self.paused = False
                    self.t_paused = None
                    if hasattr(self, 'pause_button'):
                        self.pause_button.config(text="Tạm dừng")
                    return self.log('Đã hủy lệnh P chưa gửi; giữ nguyên nhịp chạy không cần bù thời gian tạm dừng')
                if getattr(self, '_stream_tx_active', False):
                    self._pending_pause_cmd = b"C\n"
                    self._pause_cmd_unsent = True
                    self.pause_pending = False
                    if hasattr(self, 'pause_button'):
                        self.pause_button.config(text="Tạm dừng")
                    return self.log('Đã xếp hàng C (RESUME); sẽ tiếp tục phát xung và bù thời gian ngay sau gói hiện hành')
                dt_pause = max(0.0, time.monotonic() - (self.t_paused or time.monotonic()))
                self.pause_duration = getattr(self, 'pause_duration', 0.0) + dt_pause
                self.paused = False
                self.pause_pending = False
                self.t_paused = None
                if getattr(self, 'phase_clock', None) is not None:
                    self.phase_clock += dt_pause
                if hasattr(self, 'pause_button'):
                    self.pause_button.config(text="Tạm dừng")
                if self.serial and self.serial.is_open:
                    try:
                        self._write_serial(b"C\n", "lệnh chạy tiếp C")
                        return self.log('Đã gửi C (RESUME); tiếp tục phát xung từ đúng vị trí tạm dừng')
                    except Exception as e:
                        return self.log(e)
        if self.busy:
            return self.log('Chờ Arduino xác nhận dừng trước khi chạy tiếp')
        if self.info is None or self.resume_path is None:
            return self.log('Không có chuỗi đã dừng để chạy tiếp')
        old = self.resume_path
        # Resume using original control knots, never the 20-ms pulse samples.
        elapsed = max(0., getattr(self, 'last_motion_elapsed', 0.))
        td, t1, _ = old['phase_times']
        source = np.asarray(old['q'][1:-1], dtype=float)
        if elapsed >= td + t1:
            remaining = np.array([Q_NHA], dtype=float)
        else:
            if elapsed < td:
                index = 0
            elif 't_d1' in old and len(old['t_d1']) == len(source):
                index = min(len(source) - 1, max(1, int(np.searchsorted(np.asarray(old['t_d1'], dtype=float), elapsed - td, side='right'))))
            else:
                index = min(len(source) - 1, int((elapsed - td) / old['d1_dt']) + 1)
            remaining = source[index:]
        try:
            plan = plan_auto_cycle(remaining, self.info, start=pulse_angles(self.info['pos'], self.info))
        except (LoiNhap, ValueError) as e:
            return self.log(str(e))
        self.log('Chạy tiếp: lập lại nhịp từ số xung đã dừng; cần vị trí cơ khí vẫn khớp bộ đếm xung.')
        self._run_auto(plan)

    def return_home(self):
        if self.busy or self.info is None:
            return self.log('Chờ robot dừng và Test COM trước khi về gốc')
        if not self.info['homed']:
            return self.log('Chưa Set gốc sau reset')
        try:
            _, vp, ap, _ = self._read_motion_inputs()
        except (LoiNhap, ValueError) as e:
            return self.log(str(e))
        # Use AccelStepper J for recovery, independent of the streamed queue.
        def run():
            self.info = parse_info(self.command('?', 'INFO'))
            if not self.info['homed']:
                raise LoiNhap('Arduino reset; Test COM / Set goc truoc khi ve goc')
            current = self.info['pos'].copy()
            target = self.info['home'].copy()
            if np.array_equal(current, target):
                self.events.put(('log', 'Da o goc theo bo dem xung Arduino; khong gui chuyen dong rong.'))
                return
            duration = max(travel_minimum(target[i]-current[i], vp[i], ap[i]) for i in range(6)) + .1
            self._jog_to(target, duration, vp, ap, phase='d2')
            if not np.array_equal(self.info['pos'], target):
                raise LoiNhap('Ve goc chua khop bo dem xung; khong bao hoan thanh')
            self.resume_path = None
            self.events.put(('log', 'Da ve goc theo bo dem xung Arduino (J).'))
        self._worker(run)

    def check(self):
        if self.standalone:
            return self._check_auto()
        if self.busy:
            self.log("Đợi hoàn thành hoặc dừng chuỗi trước khi lập lại kế hoạch")
            return False
        try:
            self.gui.quy_dao_da_kiem_tra()
            offline = self.info is None
            info = offline_firmware_info() if offline else self.info
            if offline:
                self.log("Kiểm tra ngoại tuyến theo thông số sketch trong dự án; cần Test COM và kiểm tra lại trước khi chạy.")
            durations, vp, ap, _ = self._read_motion_inputs(with_duration=True, info_override=info)
            t, P, RPY = self.gui.quy_dao_da_kiem_tra()
            if self.standalone and self.trajectory_ik is not None:
                Q = self.trajectory_ik.copy()  # IK đã được kiểm tra với đúng dữ liệu đầu vào
            else:
                Q, err, jump = giai_ik(P, RPY, Q_NHA)
                _bao_loi_ik(t, P, err, jump)
            q = np.degrees(Q)
            self.start_tool = thuan.fk_all(np.radians(q[0]))[-1, :3, 3].copy()
            if self.standalone:
                ticks_per_interval = round(durations["d1"] * info["tick"] / (len(P) - 1))
                if ticks_per_interval < 1:
                    raise LoiNhap("Thời gian d1 quá ngắn: mỗi khoảng điểm cần ít nhất 1 tick Arduino")
                scaled = np.arange(len(P), dtype=np.float64) * (ticks_per_interval / info["tick"])
                distances = self.trajectory_pending["distances"]
                self.log(f"d1 chia đều: {len(P)} điểm, {len(P)-1} khoảng; "
                         f"mỗi khoảng {ticks_per_interval/info['tick']:.6f} s "
                         f"({ticks_per_interval} tick); tổng {scaled[-1]:.6f} s "
                         f"(lệch thời gian đặt {scaled[-1]-durations['d1']:+.6f} s); "
                         f"quãng XYZ trung bình {distances.mean():.4f} mm, "
                         f"lệch max-min {np.ptp(distances):.4f} mm.")
            else:
                scaled = t * durations["d1"] / t[-1]
            pts, ticks, delta, blend = plan_d1(q, scaled, info, vp, ap)
            if info.get("stream") and len(ticks) > 30000:
                raise LoiNhap(f"d1 cần {len(ticks)} đoạn xung sau chia nhỏ; Arduino chỉ nhận "
                              "tối đa 30000 đoạn mỗi lượt. Giảm số điểm d1 hoặc thời gian mỗi khoảng.")
            home = info["home"]
            first, last = pts[0], pts[-1]
            transfers = {}
            for label, p0, p1 in (("d", home, first), ("d2", last, home)):
                D, ramps, peaks, accelerations = plan_transfer(
                    p0, p1, durations[label], info, vp, ap)
                transfers[label] = (D, ramps)
                actual_plan = D / info["tick"]
                self.update_timing(label, request=durations[label], sim=actual_plan,
                                   actual=None, wait=None, status="Sơ bộ" if offline else "Đã tính")
                self.log(f"{label}: kế hoạch M {actual_plan:.4f} s (lệch lượng tử "
                         f"{actual_plan-durations[label]:+.4f} s).")
                scale = info["spr"] * info["ti"] / 360
                self.log(f"{label} V đỉnh (°/s): " + ", ".join(f"{peaks[i]/scale[i]:.2f}" for i in range(6)) +
                         "; A đỉnh (°/s²): " + ", ".join(f"{accelerations[i]/scale[i]:.2f}" for i in range(6)))
            self.plan = None if offline else (pts, ticks, delta, blend, q, scaled, durations, vp, ap, transfers)
            self.log(f"Hợp lệ: {len(P)} điểm quỹ đạo, {len(ticks)} đoạn Arduino; d={durations['d']:g}s, d1={durations['d1']:g}s, d2={durations['d2']:g}s. V đỉnh d1={np.max(np.abs(delta/(ticks[:,None]/info['tick']))):.0f} xung/s.")
            self.update_timing("d1", request=durations["d1"], sim=(sum(ticks)+blend[0]+blend[-1])/info["tick"], actual=None, wait=None, status="Sơ bộ" if offline else "Đã tính")
            self.log("V/A max áp dụng cho d, d1, d2 và chạy tay; sửa trước khi Bắt đầu. "
                     "d/d2 phát xung theo kế hoạch M cùng Timer4 với d1; d1 có thể dài thêm do vùng nối. "
                     "Gia tốc COM suy ra từ bộ đếm xung 25 Hz, không phải encoder.")
            self.plan_key = None if offline else self._inputs_key()
            return True
        except (LoiNhap, ValueError, OverflowError) as e:
            self.plan = None
            self.plan_key = None
            self.log("Chưa khả thi: " + str(e))
            return False

    def _worker(self, fn):
        if self.busy:
            self.log("Arduino đang bận")
            return
        self.busy = True
        self.cancel.clear()
        for entry in list(self.duration.values()) + self.jog + self.vmax + self.amax:
            entry.config(state="disabled")
        def run():
            try:
                fn()
            except Exception as e:
                self.events.put(("error", str(e)))
            finally:
                self.events.put(("idle", None))
        threading.Thread(target=run, daemon=True).start()

    def _jog_to(self, target, duration, vp, ap, phase="tay"):
        started = time.monotonic()
        pause_before = getattr(self, "pause_duration", 0.0)
        current = self.info["pos"]
        speeds = [travel_speed(target[i]-current[i], duration, vp[i], ap[i]) for i in range(6)]
        self.events.put(("model", (phase, (current.copy(), target.copy(), list(speeds), ap.copy()))))
        estimate = max(travel_minimum(target[i]-current[i], speeds[i], ap[i]) for i in range(6))
        self.events.put(("timing", (phase, dict(request=duration, sim=estimate, actual=None, wait=None, status="Chuẩn bị"))))
        self._check_cancel()
        values = list(target) + speeds + list(ap)
        self._write_serial(("J " + " ".join(map(str, values)) + "\n").encode("ascii"), "lệnh chạy tay")
        self._stream("BAT DAU J", ("XONG J", "STOP J"), duration + 30, phase)
        if not np.array_equal(self.info["pos"], target):
            raise LoiNhap("Chạy tay kết thúc sai vị trí; đã dừng chuỗi")
        paused_in_jog = max(0.0, getattr(self, "pause_duration", 0.0) - pause_before)
        if getattr(self, "paused", False) and getattr(self, "t_paused", None) is not None:
            paused_in_jog += max(0.0, time.monotonic() - self.t_paused)
        remaining = duration - max(0.0, (time.monotonic() - started) - paused_in_jog)
        if remaining > 0:
            self.events.put(("timing", (phase, dict(wait=remaining, status="Chờ hết mốc"))))
            if self.cancel.wait(remaining):
                raise LoiNhap("Đã hủy chuỗi trong thời gian chờ")
        else:
            self.events.put(("log", f"Lệnh J thực tế trễ {abs(remaining):.2f} s so với thời gian đặt"))
        self._check_cancel()
        self.events.put(("timing", (phase, dict(status="Hoàn thành"))))

    def _move_planned(self, start, target, D, ramps, phase, requested):
        """Send the checked Python pulse plan for d/d2 to the Timer4 engine."""
        self._check_cancel()
        if not np.array_equal(self.info["pos"], start):
            raise LoiNhap(f"{phase}: vị trí Arduino đã đổi từ lúc kiểm tra kế hoạch")
        model = TransferProfile(start, target, D, ramps, self.info["tick"])
        self.events.put(("model", (phase, model)))
        self.events.put(("timing", (phase, dict(request=requested, sim=model.duration,
                                                actual=None, wait=None, status="Chuẩn bị"))))
        numbers = [D] + [int(x) for x in target] + list(ramps)
        body = " ".join(map(str, numbers)).encode("ascii")
        self._write_serial(b"M " + body + f" *{crc16_ccitt(body)}\n".encode("ascii"), "kế hoạch M")
        self._stream("BAT DAU G", ("DONE", "STOP"), model.duration + 30, phase)
        if not np.array_equal(self.info["pos"], target):
            raise LoiNhap(f"{phase}: Arduino kết thúc sai vị trí; đã dừng chuỗi")

    def _stream(self, start, ends, timeout, phase, feed=None):
        deadline = time.monotonic() + timeout
        began = False
        motion_ended = False
        start_deadline = min(deadline, time.monotonic()+5.)
        incoming = bytearray()
        start_trace = []
        try:
            while time.monotonic() < deadline:
                if not began and time.monotonic() >= start_deadline:
                    raise LoiNhap('Arduino did not confirm motion start within 5 s; stopped; last RX=' + repr(start_trace[-3:]) + '; partial=' + repr(bytes(incoming)))
                # A short serial timeout can return only PART of a line.
                # Preserve it until the newline instead of losing the start/ACK.
                if getattr(self, 'paused', False):
                    deadline += 0.02
                    if not began:
                        start_deadline += 0.02
                if b'\n' not in incoming:
                    incoming.extend(self.serial.readline())
                if len(incoming) > 4096:
                    raise LoiNhap('COM response exceeds maximum line size')
                if b'\n' not in incoming:
                    if began and feed is not None:
                        feed(None, None)
                    continue
                raw, _, remainder = incoming.partition(b'\n')
                incoming = bytearray(remainder)
                line = raw.decode("ascii", "replace").strip()
                if not began and line:
                    start_trace.append(line[:160])
                    start_trace = start_trace[-3:]
                if line in ("OK PAUSE", "OK RESUME"):
                    self.events.put(("log", f"Arduino: {line}"))
                    continue
                if feed is not None and feed(line, None):
                    continue
                if line.startswith("ERR"):
                    raise LoiNhap("Arduino: " + line)
                if line.startswith(start):
                    began = True
                    self.events.put(("phase", (phase, time.monotonic(), self.info["pos"].copy())))
                    if feed is not None:
                        feed(None, 0.0)
                if line.startswith(("T,", "J,")):
                    parts = line.split(",")
                    if len(parts) == 8:
                        self.info["pos"] = np.array([int(x) for x in parts[2:]])
                        self.events.put(("position", (phase, int(parts[1])/1000, self.info["pos"].copy(), time.monotonic())))
                        self.events.put(("timing", (phase, dict(actual=int(parts[1])/1000, status="Đang chạy"))))
                        if feed is not None:
                            feed(None, int(parts[1])/1000)
                if any(line.startswith(x) for x in ends):
                    motion_ended = True
                    fields = line.split()
                    measured = float(fields[2])/1000  # DONE planned_ms actual_ms / XONG J actual_ms
                    self.last_motion_elapsed = measured
                    if line.startswith("DONE ") and len(fields) >= 7:
                        delayed = int(fields[4])
                        if delayed:
                            self.events.put(("log", f"CẢNH BÁO: Arduino phải dời {delayed} mốc hẹn ngắt; "
                                                     "số xung cuối vẫn khớp. Kiểm tra giới hạn thời gian xung khi thử tải."))
                    self.events.put(("timing", (phase, dict(actual=measured, status="Đã dừng" if line.startswith("STOP") else "Hoàn thành"))))
                    tail = line.split()[-1]
                    if "," in tail:
                        self.info["pos"] = np.array([int(x) for x in tail.split(",")])
                        self.events.put(("position", (phase, measured, self.info["pos"].copy(), time.monotonic())))
                    self.events.put(("phase_end", phase))
                    self.events.put(("log", line))
                    if line.startswith("STOP"):
                        if "reason=LINK" in line:
                            self.events.put(("log", "Lỗi gói K/CRC hoặc quá 500 ms không nhận đủ dữ liệu; "
                                                     "Arduino đã tự dừng. Kiểm tra cáp COM và Test COM lại."))
                        elif "reason=QUEUE" in line:
                            self.events.put(("log", "Hàng đợi xung cạn khi đang phát; tăng thời gian d1 "
                                                     "hoặc giảm số điểm rồi kiểm tra khả thi lại."))
                        raise LoiNhap("Arduino đã dừng: " + line)
                    return
            raise LoiNhap("Hết thời gian chờ dữ liệu từ Arduino" + (" sau khi chạy" if began else " trước khi chạy"))
        except Exception:
            # Gói lỗi hoặc mất COM trong lúc chạy phải gửi X ngay; không chờ cạn đệm.
            if not motion_ended:
                self.cancel.set()
                try:
                    self.serial.write(b"X\n")
                except Exception:
                    pass
                self.events.put(("log", f"Đã gửi X do lỗi giao tiếp {phase}; Test COM lại trước khi chạy tiếp."))
            raise

    def _send_d1(self, pts, ticks, delta, blend):
        self._check_cancel()
        if self.info.get("stream"):
            return self._send_d1_stream(pts, ticks, delta, blend)
        n = len(ticks)
        self.command("B " + " ".join(map(str, [n, 1, 0] + list(pts[0]))), "OK B")
        if self.info.get("fast"):
            self.command(f"Y {n}", "OK Y")
            payload = pack_fast_segments(ticks, blend, delta)
            self._write_serial(payload, "dữ liệu nhanh Y")
            self._reply(f"OK Y {n}", timeout=max(3, len(payload)/10000 + 2))
            self.events.put(("log", f"Đã nạp nhanh {n} đoạn: {len(payload)} byte, CRC16 hợp lệ"))
        else:
            for i in range(n):
                self._check_cancel()
                numbers = [i, int(ticks[i]), int(blend[i])] + [int(x) for x in delta[i]]
                cs = sum(numbers) & 255
                self.command("S " + " ".join(map(str, numbers)) + f" *{cs}", f"OK S {i}")
        cs = (n + blend[-1]) & 255
        self._write_serial(f"E {blend[-1]} *{cs}\n".encode("ascii"), "kết thúc nạp E")
        self._await_ready()
        self._check_cancel()
        self._write_serial(b"G\n", "bắt đầu stream K")
        self._stream("BAT DAU G", ("DONE", "STOP"), sum(ticks)/self.info["tick"] + 30, "d1")
        if not np.array_equal(self.info["pos"], pts[-1]):
            raise LoiNhap("d1 kết thúc sai vị trí; không chạy d2")

    def _send_event_stream(self, plan, profile=None):
        from lich_xung import compile_events, pack_events
        if profile is None:
            profile = D1Profile(plan['pts'], plan['ticks'], plan['blend'], self.info['tick'])
        total, events = compile_events(profile)
        counts = [len(axis) for axis in events]
        if total != round(plan['duration']*2_000_000):
            raise LoiNhap('Pulse-event duration differs from the checked plan')
        start = [int(round(x)) for x in profile.initial]
        final = [int(round(x)) for x in profile.final]
        self.command('V ' + ' '.join(map(str, [round(total/100), *start, *final, *counts])), 'OK V')
        capacity = int(self.info.get('eventcapacity',63))
        packet_limit = int(self.info.get('eventbatch',16))
        event_times = [
            np.cumsum(np.fromiter((delta for delta, _ in axis), dtype=np.int64, count=len(axis)))
            for axis in events
        ]
        loaded = [0]*6
        p_lock = getattr(self, '_pause_cmd_lock', None) or getattr(self, '_serial_tx_lock', None)
        if p_lock is None:
            p_lock = threading.RLock()
            self._pause_cmd_lock = p_lock
        with p_lock:
            self._stream_tx_active = True
            self._in_k_burst = False
            self._pending_pause_cmd = None
            self._pause_cmd_unsent = False
            self.pause_pending = False
        try:
            for axis in range(6):
                preload = min(capacity, counts[axis])
                while loaded[axis] < preload:
                    count = min(packet_limit, preload-loaded[axis])
                    start_index = loaded[axis]
                    with p_lock:
                        self._in_k_burst = True
                    self.command(f'L {axis} {start_index} {count}', f'OK L {axis} {start_index}')
                    payload = pack_events(events[axis][start_index:start_index+count])
                    self._write_serial(payload, 'lịch xung nạp trước')
                    with p_lock:
                        self._in_k_burst = False
                    expected = f'OK L {axis} {start_index+count}'
                    if self._reply(expected, 4) != expected:
                        raise LoiNhap('Unexpected event preload ACK')
                    loaded[axis] += count
                    if getattr(self, '_pending_pause_cmd', None) == b"X\n":
                        with p_lock:
                            self._pending_pause_cmd = None
                        self._write_serial(b"X\n", "lệnh dừng khẩn X")
                        self.log("Đã gửi X; chờ Arduino xác nhận dừng")
                        self._check_cancel()
            self.events.put(('log', f'Da nap truoc lich xung 6 truc: {sum(loaded)} su kien.'))
            pending = None
            blocked = [0.]*6
            pending_since = 0.

            def _flush_pending_pause_cmd():
                with p_lock:
                    cmd_pc = getattr(self, '_pending_pause_cmd', None)
                    if cmd_pc is not None:
                        self._pending_pause_cmd = None
                        self._pause_cmd_unsent = False
                        self.pause_pending = False
                if cmd_pc is not None:
                    self._write_serial(cmd_pc, 'lệnh tạm dừng / tiếp tục / dừng P/C/X')
                    if cmd_pc == b"X\n":
                        self.log("Đã gửi X; chờ Arduino xác nhận dừng")
                    elif cmd_pc == b"C\n":
                        with p_lock:
                            dt_p = max(0.0, time.monotonic() - (self.t_paused or time.monotonic()))
                            self.pause_duration = getattr(self, 'pause_duration', 0.0) + dt_p
                            if getattr(self, 'phase_clock', None) is not None:
                                self.phase_clock += dt_p
                            self.paused = False
                            self.t_paused = None

            def send_next():
                nonlocal pending, pending_since
                if pending is None:
                    _flush_pending_pause_cmd()
                if self.cancel.is_set():
                    return
                if getattr(self, 'paused', False):
                    return
                if pending is not None:
                    if time.monotonic()-pending_since > .4:
                        raise LoiNhap("Pulse-event ACK timeout (400 ms); stopped")
                    return
                now = time.monotonic()
                candidates = [axis for axis in range(6)
                              if loaded[axis] < counts[axis] and now >= blocked[axis]]
                if not candidates:
                    return
                # Earliest acknowledged schedule end is the axis closest to empty.
                # Round-robin wasted USB exchanges on slow axes whose queues were full.
                axis = min(candidates, key=lambda m: int(event_times[m][loaded[m]-1]))
                count = min(packet_limit, counts[axis]-loaded[axis])
                with p_lock:
                    self._in_k_burst = True
                self._write_serial(f'L {axis} {loaded[axis]} {count}\n'.encode('ascii'), 'header sự kiện L')
                pending = (axis, count, 'header')
                pending_since = time.monotonic()

            def feed(line, elapsed):
                nonlocal pending, pending_since
                if line is None or not line:
                    send_next()
                    return False
                if line.startswith('ERR L'):
                    with p_lock:
                        self._in_k_burst = False
                    raise LoiNhap('Arduino pulse-event transfer: '+line)
                if line.startswith('FULL L '):
                    if pending is None or pending[2] != 'header':
                        raise LoiNhap('Unexpected FULL L response')
                    with p_lock:
                        self._in_k_burst = False
                    axis = pending[0]
                    blocked[axis] = time.monotonic()+.005
                    pending = None
                    _flush_pending_pause_cmd()
                    send_next()
                    return True
                if line.startswith('OK L '):
                    if pending is None:
                        raise LoiNhap('Unexpected pulse-event ACK')
                    axis,count,phase = pending
                    expected = f'OK L {axis} {loaded[axis]+(count if phase == "payload" else 0)}'
                    if line != expected:
                        raise LoiNhap('Pulse-event ACK order mismatch: '+line)
                    if phase == 'header':
                        payload = pack_events(events[axis][loaded[axis]:loaded[axis]+count])
                        self._write_serial(payload, 'dữ liệu sự kiện L')
                        with p_lock:
                            self._in_k_burst = False
                        pending = (axis,count,'payload')
                        pending_since = time.monotonic()
                        _flush_pending_pause_cmd()
                    else:
                        loaded[axis] += count
                        pending = None
                        _flush_pending_pause_cmd()
                        send_next()
                    return True
                return False

            # Do not reconfigure a live Windows COM port here: changing timeout
            # calls SetCommState and rewrites the USB adapter's DTR/RTS state.
            self._check_cancel()
            self._write_serial(b'R\n', 'bắt đầu event stream')
            _flush_pending_pause_cmd()
            self.events.put(('log', 'Da gui R; cho Arduino xac nhan BAT DAU G (toi da 5 giay).'))
            self._stream('BAT DAU G', ('DONE','STOP'), profile.duration+30,
                         getattr(self, 'stream_phase', 'd1'), feed=feed)
            if getattr(self, '_pending_pause_cmd', None) in (b"C\n", b"X\n"):
                _flush_pending_pause_cmd()
        finally:
            with p_lock:
                self._in_k_burst = False
            if getattr(self, '_pending_pause_cmd', None) == b"X\n":
                try:
                    with p_lock:
                        self._pending_pause_cmd = None
                        self._pause_cmd_unsent = False
                        self.pause_pending = False
                    self._write_serial(b"X\n", "lệnh dừng khẩn X")
                    self.log("Đã gửi X; chờ Arduino xác nhận dừng")
                except Exception:
                    pass
            with p_lock:
                self._stream_tx_active = False
                self._pending_pause_cmd = None
                self._pause_cmd_unsent = False
                self.pause_pending = False
        if loaded != counts or not np.array_equal(self.info['pos'], final):
            raise LoiNhap('Pulse-event stream ended before all events/target position')

    def _send_d1_stream(self, pts, ticks, delta, blend):
        n = len(ticks)
        if n > 30000:
            raise LoiNhap("Chế độ truyền vòng đệm hỗ trợ tối đa 30000 đoạn mỗi lượt")
        prefix = np.concatenate(([0], np.cumsum(ticks, dtype=np.int64)))
        if n >= 64 and np.min(prefix[64:] - prefix[:-64]) / self.info["tick"] < 0.128:
            raise LoiNhap("Các đoạn quá ngắn để truyền liên tục qua COM 250000 baud với dư địa an toàn; "
                          "giảm số mẫu hoặc tăng thời gian d1")
        header = [n, int(prefix[-1]), int(blend[-1])] + [int(x) for x in pts[0]]
        if getattr(self,'stream_quantum',1) != 1:
            header.append(self.stream_quantum)
        self.command("U " + " ".join(map(str, header)), "OK U")
        max_buffer = int(self.info["maxseg"]) - 2
        # Bộ sinh xung có thể nhìn trước nhiều đoạn nhanh hơn thời gian robot
        # chạy, đặc biệt các trục đứng yên. Luôn nạp trước ít nhất một cửa sổ
        # đoạn; sau G gửi tiếp ngay, không chờ thời gian đệm xuống dưới 2 s.
        preload = min(n, max_buffer, 64)
        loaded = 0
        def write_packet(start, count):
            payload = pack_fast_segments(ticks[start:start+count],
                                         blend[start:start+count+1], delta[start:start+count])
            self._write_serial(payload, f"gói K từ đoạn {start}")

        p_lock = getattr(self, '_pause_cmd_lock', None) or getattr(self, '_serial_tx_lock', None)
        if p_lock is None:
            p_lock = threading.RLock()
            self._pause_cmd_lock = p_lock
        with p_lock:
            self._stream_tx_active = True
            self._in_k_burst = False
            self._pending_pause_cmd = None
            self._pause_cmd_unsent = False
            self.pause_pending = False
        try:
            while loaded < preload:
                count = min(8, preload - loaded)
                with p_lock:
                    self._in_k_burst = True
                self.command(f"K {loaded} {count}", f"OK K {loaded}")
                write_packet(loaded, count)
                with p_lock:
                    self._in_k_burst = False
                self._reply(f"OK K {loaded+count}", timeout=4)
                loaded += count
                if getattr(self, '_pending_pause_cmd', None) == b"X\n":
                    with p_lock:
                        self._pending_pause_cmd = None
                    self._write_serial(b"X\n", "lệnh dừng khẩn X")
                    self.log("Đã gửi X; chờ Arduino xác nhận dừng")
                    self._check_cancel()
            self.events.put(("log", f"Đã nạp trước {loaded}/{n} đoạn; tiếp tục nạp khi robot chạy"))
            self.events.put(("transfer", (loaded, n)))
            pending = None
            batch_count = 0

            def _flush_pending_pause_cmd_k():
                with p_lock:
                    cmd_pc = getattr(self, '_pending_pause_cmd', None)
                    if cmd_pc is not None:
                        self._pending_pause_cmd = None
                        self._pause_cmd_unsent = False
                        self.pause_pending = False
                if cmd_pc is not None:
                    self._write_serial(cmd_pc, "lệnh tạm dừng / tiếp tục / dừng P/C/X")
                    if cmd_pc == b"X\n":
                        self.log("Đã gửi X; chờ Arduino xác nhận dừng")
                    elif cmd_pc == b"C\n":
                        with p_lock:
                            dt_p = max(0.0, time.monotonic() - (self.t_paused or time.monotonic()))
                            self.pause_duration = getattr(self, 'pause_duration', 0.0) + dt_p
                            if getattr(self, 'phase_clock', None) is not None:
                                self.phase_clock += dt_p
                            self.paused = False
                            self.t_paused = None

            def feed(line, elapsed):
                nonlocal loaded, pending, batch_count
                if line is not None:
                    if line.startswith("FULL K "):
                        if pending != "header":
                            raise LoiNhap("Phản hồi FULL K sai thời điểm; dừng để tránh lệch gói")
                        with p_lock:
                            self._in_k_burst = False
                        pending = None
                        _flush_pending_pause_cmd_k()
                        return True
                    if line.startswith("ERR K"):
                        with p_lock:
                            self._in_k_burst = False
                        raise LoiNhap("Arduino từ chối gói quỹ đạo: " + line)
                    if pending == "header" and line == f"OK K {loaded}":
                        write_packet(loaded, batch_count)
                        with p_lock:
                            self._in_k_burst = False
                        pending = "payload"
                        _flush_pending_pause_cmd_k()
                        return True
                    if pending == "payload" and line == f"OK K {loaded+batch_count}":
                        loaded += batch_count
                        pending = None
                        if loaded == n or loaded % 64 < batch_count:
                            self.events.put(("transfer", (loaded, n)))
                        _flush_pending_pause_cmd_k()
                        return True
                    if line.startswith("OK K "):
                        raise LoiNhap("Arduino xác nhận sai thứ tự gói: " + line)
                    return False
                if pending is None:
                    _flush_pending_pause_cmd_k()
                if getattr(self, 'paused', False):
                    return False
                if pending is None and loaded < n:
                    if getattr(self, 'cancel', None) is not None and self.cancel.is_set():
                        return False  # tiếp tục đọc STOP để lấy vị trí dừng cho Chạy tiếp
                    batch_count = min(8, n-loaded)  # 8 đoạn/lượt (130 byte) giúp vòng đệm 128 đoạn trên Mega luôn đầy, không bị cạn giữa các điểm d1
                    with p_lock:
                        self._in_k_burst = True
                    self._write_serial(f"K {loaded} {batch_count}\n".encode("ascii"), "header gói K")
                    pending = "header"
                return False

            self._write_serial(b"G\n", "bắt đầu G")
            _flush_pending_pause_cmd_k()
            self._stream("BAT DAU G", ("DONE", "STOP"), prefix[-1]/self.info["tick"] + 30,
                         getattr(self, 'stream_phase', 'd1'), feed=feed)
            if getattr(self, '_pending_pause_cmd', None) in (b"C\n", b"X\n"):
                _flush_pending_pause_cmd_k()
        finally:
            with p_lock:
                self._in_k_burst = False
            if getattr(self, '_pending_pause_cmd', None) == b"X\n":
                try:
                    with p_lock:
                        self._pending_pause_cmd = None
                        self._pause_cmd_unsent = False
                        self.pause_pending = False
                    self._write_serial(b"X\n", "lệnh dừng khẩn X")
                    self.log("Đã gửi X; chờ Arduino xác nhận dừng")
                except Exception:
                    pass
            with p_lock:
                self._stream_tx_active = False
                self._pending_pause_cmd = None
                self._pause_cmd_unsent = False
                self.pause_pending = False
        if loaded != n or not np.array_equal(self.info["pos"], pts[-1]):
            raise LoiNhap("d1 kết thúc khi chưa nhận đủ đoạn hoặc sai vị trí; không chạy d2")

    def _await_ready(self):
        deadline = time.monotonic() + 120
        while time.monotonic() < deadline:
            line = self._serial_line()
            if line.startswith("ERR"):
                raise LoiNhap("Arduino: " + line)
            if line.startswith("READY"):
                return
        raise LoiNhap("Arduino không xác nhận READY")

    def start(self):
        if self.standalone:
            return self._start_auto()
        if self.busy:
            return
        if self.info is None:
            self.log("Kiểm tra ngoại tuyến chỉ là sơ bộ. Test COM để đọc thông số Arduino, rồi Kiểm tra khả thi lại trước khi Bắt đầu.")
            return
        if not self.info["homed"]:
            self.log("Chưa Set gốc sau khi bật/reset Arduino")
            return
        if (self.plan is None or self.plan_key != self._inputs_key()) and not self.check():
            return
        self.log("Dùng kế hoạch đã kiểm tra; không giải IK lại")
        pts, ticks, delta, blend, q, scaled, durations, vp, ap, transfers = self.plan
        self.active_models = {"d1": D1Profile(pts, ticks, blend, self.info["tick"])}
        for name, p0, p1 in (("d", self.info["home"], pts[0]), ("d2", pts[-1], self.info["home"])):
            D, ramps = transfers[name]
            self.active_models[name] = TransferProfile(p0, p1, D, ramps, self.info["tick"])
        self.history_sim.clear()
        self.history_com.clear()
        self.last_sample_host = None
        self.last_sample_global = 0.0
        self.run_start = None
        self.paused = False
        self.t_paused = None
        self.pause_duration = 0.0
        if hasattr(self, 'pause_button'):
            self.pause_button.config(text="Tạm dừng")
        self.sim = (np.vstack((Q_NHA, q, Q_NHA)), np.concatenate(([0], scaled+durations["d"],
                    [durations["d"]+scaled[-1]+durations["d2"]])))
        def run():
            self.info = parse_info(self.command("?", "INFO"))
            if not self.info["donefix"]:
                raise LoiNhap("Arduino đang chạy firmware cũ; nạp lại chay_quy_dao_chinh_xac.ino "
                              "có donefix=1 trước khi Bắt đầu")
            if not self.info["moveplan"]:
                raise LoiNhap("Arduino chưa hỗ trợ kế hoạch M cho d/d2; nạp lại firmware rồi Test COM")
            if not self.info["linkstop"]:
                raise LoiNhap("Firmware chưa có linkstop=1; nạp lại sketch rồi Test COM")
            if not self.info["homed"]:
                raise LoiNhap("Arduino đã reset hoặc chưa Set gốc; dừng trước khi chạy đường d")
            if not np.array_equal(self.info["pos"], self.info["home"]):
                raise LoiNhap("Robot chưa ở gốc theo bộ đếm Arduino. Không thể chạy d; kiểm tra/homing trước.")
            self._move_planned(self.info["home"], pts[0], *transfers["d"], "d", durations["d"])
            self._send_d1(pts, ticks, delta, blend)
            self._move_planned(pts[-1], self.info["home"], *transfers["d2"], "d2", durations["d2"])
            self.events.put(("log", "Hoàn thành d → d1 → d2"))
        self._worker(run)

    def manual(self):
        if self.busy:
            self.log("Đợi hoàn thành hoặc dừng chuyển động hiện tại")
            return
        try:
            _, vp, ap, jog = self._read_motion_inputs()
        except (LoiNhap, ValueError) as e:
            self.log(e)
            return
        self.history_sim.clear()
        self.history_com.clear()
        self.active_models = {}
        self.last_sample_host = None
        self.last_sample_global = 0.0
        self.run_start = None
        self.paused = False
        self.t_paused = None
        self.pause_duration = 0.0
        if hasattr(self, 'pause_button'):
            self.pause_button.config(text="Tạm dừng")
        def run():
            self.info["pos"] = np.array([int(x) for x in self.command("P", "POS").split()[1].split(",")])
            target = angle_pulses(pulse_angles(self.info["pos"], self.info) + jog, self.info)
            duration = max(travel_minimum(target[i]-self.info["pos"][i], vp[i], ap[i]) for i in range(6)) + .1
            self._jog_to(target, duration, vp, ap)
        self._worker(run)

    def hien_set_goc(self):
        self.nang_len()
        self.home_button.focus_set()
        self.log("Set gốc: Test COM → nhập góc tương đối/V/A → Chạy tay; khi robot đã dừng đúng tư thế (0,90,0,0,-90,0), nhấn 'Set gốc tại vị trí hiện tại'.")

    def set_home(self):
        if self.info is None:
            self.log("Nhấn Test COM trước")
            return
        if self.busy:
            self.log("Đợi robot dừng hẳn rồi mới Set gốc")
            return
        def run():
            answer = self.command("H", "OK H")
            self.info = parse_info(self.command("?", "INFO"))
            if not self.info["homed"] or not np.array_equal(self.info["pos"], self.info["home"]):
                raise LoiNhap("Arduino chưa xác nhận vị trí gốc")
            self.plan = None
            self.events.put(("home", answer))
        self._worker(run)

    def stop(self):
        p_lock = getattr(self, '_pause_cmd_lock', None) or getattr(self, '_serial_tx_lock', None)
        if p_lock is None:
            p_lock = threading.RLock()
            self._pause_cmd_lock = p_lock
        tx_lock = getattr(self, '_serial_tx_lock', None) or p_lock
        with p_lock:
            self.paused = False
            self.t_paused = None
            self._pause_cmd_unsent = False
            self.pause_pending = False
        if hasattr(self, 'pause_button'):
            self.pause_button.config(text="Tạm dừng")
        if getattr(self, 'simulation_active', False):
            with p_lock:
                self._pending_pause_cmd = None
            self.simulation_active = False
            self.busy = False
            self.log('Đã dừng mô phỏng')
            return
        self.cancel.set()
        if self.serial and self.serial.is_open:
            try:
                deferred_stop = False
                with p_lock:
                    with tx_lock:
                        self._pause_cmd_unsent = False
                        self.pause_pending = False
                        if getattr(self, '_stream_tx_active', False) and getattr(self, '_in_k_burst', False):
                            self._pending_pause_cmd = b"X\n"
                            deferred_stop = True
                        else:
                            self._pending_pause_cmd = None
                            self._write_serial(b"X\n", "lệnh dừng khẩn X")
                if not deferred_stop:
                    self.log("Đã gửi X; chờ Arduino xác nhận dừng")
            except Exception as e:
                self.log(e)
        else:
            with p_lock:
                self._pending_pause_cmd = None

    def _check_cancel(self):
        if self.cancel.is_set():
            raise LoiNhap("Đã hủy chuỗi; không chạy đoạn tiếp theo")

    def update_timing(self, name, **values):
        row = self.timing_rows.setdefault(name, {})
        row.update(values)
        actual, sim = row.get("actual"), row.get("sim")
        difference = actual-sim if actual is not None and sim is not None else None
        def fmt(value):
            return "—" if value is None else f"{value:.3f}"
        self.timing.item(name, values=(name, fmt(row.get("request")), fmt(sim), fmt(actual), fmt(difference), fmt(row.get("wait")), row.get("status", "")))

    def draw_robot(self, ax, q):
        frames = thuan.fk_all(np.radians(q))
        xyz = np.array([np.asarray(frame)[:3, 3] for frame in frames])
        if not hasattr(self, '_robot_artists'):
            self._robot_artists = {}
            self._robot_background = None
            self.canvas.mpl_connect('draw_event', self._robot_full_draw)
        if ax not in self._robot_artists:
            line, = ax.plot([], [], [], 'o-', linewidth=3, animated=True)
            marker, = ax.plot([], [], [], 'r*', markersize=10, animated=True)
            self._robot_background = None
            self._robot_artists[ax] = (line, marker)
            ax.set_title("Robot theo tính toán" if ax is self.axes[0] else "Vị trí xung Arduino qua COM (không encoder)")
            center = (xyz.min(axis=0)+xyz.max(axis=0))/2
            radius = max(150., np.ptp(xyz, axis=0).max()*.58)
            ax.set(xlim=(center[0]-radius,center[0]+radius),
                   ylim=(center[1]-radius,center[1]+radius), zlim=(center[2]-radius,center[2]+radius),
                   xlabel='X mm', ylabel='Y mm', zlabel='Z mm')
            ax.set_box_aspect((1,1,1))
        line, marker = self._robot_artists[ax]
        line.set_data_3d(xyz[:,0], xyz[:,1], xyz[:,2])
        p = self.start_tool
        marker.set_data_3d([], [], []) if p is None else marker.set_data_3d([p[0]], [p[1]], [p[2]])
        for k, (get_limit, set_limit) in enumerate(((ax.get_xlim3d, ax.set_xlim3d),
                                                   (ax.get_ylim3d, ax.set_ylim3d), (ax.get_zlim3d, ax.set_zlim3d))):
            low, high = get_limit()
            if xyz[:,k].min() < low or xyz[:,k].max() > high:
                set_limit(min(low, xyz[:,k].min()-30), max(high, xyz[:,k].max()+30))
                self._robot_background = None
        if self._robot_background is None:
            self.canvas.draw_idle()
        else:
            self.canvas.restore_region(self._robot_background)
            self._paint_robot_artists()

    def _paint_robot_artists(self):
        for ax, artists in self._robot_artists.items():
            for artist in artists:
                ax.draw_artist(artist)
        self.canvas.blit(self.fig.bbox)

    def _robot_full_draw(self, _event):
        self._robot_background = self.canvas.copy_from_bbox(self.fig.bbox)
        self._paint_robot_artists()

    def _record_sample(self, phase, elapsed, pulses, host_stamp):
        if phase not in self.active_models or phase != getattr(self, "phase", None):
            return
        elapsed = max(0.0, float(elapsed))
        global_stamp = self.phase_offset + elapsed
        if self.history_com and global_stamp < self.history_com[-1][1]:
            return
        actual_angles = pulse_angles(pulses, self.info)
        sample = (phase, global_stamp, np.array(actual_angles))
        if self.history_com and self.history_com[-1][0] == phase and global_stamp == self.history_com[-1][1]:
            self.history_com[-1] = sample
        else:
            self.history_com.append(sample)
        self.last_sample_host = host_stamp
        self.last_sample_global = global_stamp
        self.draw_robot(self.axes[1], actual_angles)

    def _record_model_sample(self, elapsed):
        phase = getattr(self, "phase", None)
        if phase not in self.active_models:
            return
        elapsed = max(0.0, float(elapsed))
        model = self.active_models[phase]
        pulses, velocity, acceleration = model.sample(elapsed) if hasattr(model, "sample") else sample_j_move(*model, elapsed)
        angles = pulse_angles(pulses, self.info)
        stamp = self.phase_offset + elapsed
        if not self.history_sim or stamp > self.history_sim[-1][1]:
            self.history_sim.append((phase, stamp, np.array(angles)))
            if not hasattr(self, 'sim_kinematics'):
                self.sim_kinematics = {}
            scale = [360/(self.info['spr']*ratio) for ratio in self.info['ti']]
            self.sim_kinematics[(phase, stamp)] = ([v*s for v,s in zip(velocity,scale)],
                                                  [a*s for a,s in zip(acceleration,scale)])
        self.draw_robot(self.axes[0], angles)

    def _advance_simulation(self, elapsed):
        """50 Hz model samples independent of how often Tk can paint a frame."""
        model, info = self.simulation_model, self.simulation_info
        elapsed = min(max(0., elapsed), model.duration)
        scale = 360/(info['spr']*info['ti'])
        def record(stamp):
            p, v, a = model.sample(stamp)
            self.history_sim.append(('chuỗi', stamp, pulse_angles(p, info)))
            self.sim_kinematics[('chuỗi', stamp)] = (np.asarray(v)*scale, np.asarray(a)*scale)
        budget = 2000
        while self.simulation_next_sample*.02 <= elapsed and budget:
            record(self.simulation_next_sample*.02)
            self.simulation_next_sample += 1
            budget -= 1
        caught_up = self.simulation_next_sample*.02 > elapsed
        if caught_up and elapsed >= model.duration and self.history_sim[-1][1] < model.duration:
            record(model.duration)
        return caught_up

    def poll(self):
        if not self.con_song():
            return
        try:
            while True:
                kind, value = self.events.get_nowait()
                if kind == "info":
                    self.state.config(text=f"{self.port.get()} / " + ("đã Set gốc" if value["homed"] else "chưa Set gốc"))
                    self.draw_robot(self.axes[1], pulse_angles(value["pos"], value))
                    self.log("Test COM thành công; số xung Arduino (không có encoder): " + ",".join(map(str, value["pos"])))
                elif kind == "transfer":
                    if self.standalone:
                        self.transfer_status.config(text=f"Bộ đệm Arduino: đã xác nhận {value[0]}/{value[1]} đoạn d1 (CRC16)")
                elif kind == "position":
                    self._record_sample(*value)
                elif kind == "home":
                    self.state.config(text=f"{self.port.get()} / đã Set gốc")
                    self.start_tool = None
                    self.active_models.clear()
                    self.history_sim.clear()
                    self.history_com.clear()
                    self.chart_cache.clear()
                    self.history_sim.append(("home", 0.0, Q_NHA.copy()))
                    self.history_com.append(("home", 0.0, Q_NHA.copy()))
                    self.draw_robot(self.axes[0], Q_NHA)
                    self.draw_robot(self.axes[1], Q_NHA)
                    self.log("Đã đặt bộ đếm Arduino tại tư thế gốc (0, 90, 0, 0, -90, 0)°. Hai hình tính toán/COM đã về cùng tư thế gốc. Lệnh H không tự di chuyển robot.")
                elif kind == "phase":
                    self.phase, self.phase_clock, initial_pulses = value
                    self.running = True
                    self.phase_offset = (self.last_sample_global + max(0.0, self.phase_clock-self.last_sample_host)
                                         if self.last_sample_host is not None else 0.0)
                    self._record_sample(self.phase, 0.0, initial_pulses, self.phase_clock)
                    self._record_model_sample(0.0)
                    self.log("Đang chạy " + self.phase)
                elif kind == "model":
                    self.active_models[value[0]] = value[1]
                elif kind == "phase_end":
                    self._record_model_sample(time.monotonic() - self.phase_clock)
                    self.running = False
                elif kind == "timing":
                    self.update_timing(value[0], **value[1])
                elif kind == "running":
                    pass
                elif kind == "error":
                    self.log("Lỗi: " + value)
                    if getattr(self, "phase", None) in self.timing_rows and (self.running or self.cancel.is_set()):
                        self.update_timing(self.phase, status="Đã hủy" if self.cancel.is_set() else "Lỗi / mất phản hồi")
                elif kind == "log":
                    self.log(value)
                elif kind == "idle":
                    self.busy = False
                    self.running = False
                    for entry in list(self.duration.values()) + self.jog + self.vmax + self.amax:
                        entry.config(state="normal")
        except queue.Empty:
            pass
        if self.running and not getattr(self, "paused", False) and getattr(self, "phase", None) in self.active_models:
            self._record_model_sample(time.monotonic() - self.phase_clock)
        if getattr(self, 'simulation_active', False) and not getattr(self, 'paused', False):
            elapsed = min(time.monotonic()-self.simulation_clock, self.simulation_model.duration)
            caught_up = self._advance_simulation(elapsed)
            angles = pulse_angles(self.simulation_model.sample(elapsed)[0], self.simulation_info)
            self.draw_robot(self.axes[0], angles)
            if caught_up and elapsed >= self.simulation_model.duration:
                self.simulation_active = False
                self.busy = False
                self.log('Mô phỏng hoàn thành')
        for mode in tuple(self.graphs):
            self._refresh_graph(mode)
        self.win.after(80, self.poll)

    def show_graph(self, mode):
        if self.graph_window is None or not self.graph_window.winfo_exists():
            self._build_graph_window()
        if mode not in self.graphs:
            self._create_graph_panel(mode)
        self.graph_switches[mode].set(True)
        self._toggle_graph_mode(mode)
        self.graph_window.lift()

    def _build_graph_window(self):
        self.graph_window = tk.Toplevel(self.win)
        self.graph_window.title("Đồ thị góc / vận tốc / gia tốc")
        self.graph_window.geometry("1100x800")
        controls = ttk.Frame(self.graph_window, padding=5)
        controls.pack(fill="x")
        for key, title in (("q", "Góc"), ("v", "Vận tốc"), ("a", "Gia tốc")):
            variable = tk.BooleanVar(value=False)
            self.graph_switches[key] = variable
            ttk.Checkbutton(controls, text=title, variable=variable,
                            command=lambda m=key: self._toggle_graph_mode(m)).pack(side="left", padx=7)
        ttk.Label(controls, text="Bật nhiều loại và cuộn dọc để xem; mỗi loại có nút Gộp/Tách 6 khớp.").pack(side="left", padx=12)
        outer = ttk.Frame(self.graph_window)
        outer.pack(fill="both", expand=True)
        self.graph_scroll_canvas = tk.Canvas(outer, highlightthickness=0)
        scroll = ttk.Scrollbar(outer, orient="vertical", command=self.graph_scroll_canvas.yview)
        self.graph_scroll_canvas.configure(yscrollcommand=scroll.set)
        self.graph_scroll_canvas.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")
        self.graph_content = ttk.Frame(self.graph_scroll_canvas)
        item = self.graph_scroll_canvas.create_window((0, 0), window=self.graph_content, anchor="nw")
        self.graph_content.bind("<Configure>", lambda _e: self.graph_scroll_canvas.configure(
            scrollregion=self.graph_scroll_canvas.bbox("all")))
        self.graph_scroll_canvas.bind("<Configure>", lambda e: self.graph_scroll_canvas.itemconfigure(item, width=e.width))
        self.graphs.clear()
        self.graph_views.clear()
        self.graph_panels.clear()

    def _toggle_graph_mode(self, mode):
        if self.graph_switches[mode].get():
            if mode not in self.graphs:
                self._create_graph_panel(mode)
            self.graph_panels[mode].pack(fill="both", expand=True, padx=6, pady=5)
            self._refresh_graph(mode, force=True)
        elif mode in self.graph_panels:
            self.graph_panels[mode].pack_forget()

    def _create_graph_panel(self, mode):
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        w = self.graph_window
        panel = ttk.LabelFrame(self.graph_content, text={"q": "Góc", "v": "Vận tốc", "a": "Gia tốc"}[mode])
        self.graph_panels[mode] = panel
        controls = ttk.Frame(panel, padding=5)
        controls.pack(fill="x")
        toggle = ttk.Button(controls, text="Gộp 6 khớp", command=lambda: self.toggle_graph_layout(mode))
        toggle.pack(side="left", padx=3)
        ttk.Label(panel, text="Trỏ vào từng ô: cuộn = phóng/thu; Ctrl+cuộn = X; Shift+cuộn = Y; kéo trái = dịch; nhấp đúp = đặt lại.").pack(anchor="w", padx=8)
        fig = Figure(figsize=(10, 8), dpi=100)
        method = tk.StringVar(value="Ước lượng từ 5 mẫu gần nhất")
        if mode != "q":
            ttk.Label(controls, text="Cách tính:").pack(side="left", padx=(8, 2))
            ttk.Combobox(controls, textvariable=method, state="readonly", width=30,
                         values=("Ước lượng từ 5 mẫu gần nhất", "Hiệu số mẫu liên tiếp")).pack(side="left")
            ttk.Label(panel, text="Mô phỏng: V/A trực tiếp từ mô hình. Arduino COM: ước lượng từ vị trí xung theo cách đã chọn.").pack(anchor="w", padx=8)
        method.trace_add("write", lambda *_: self._refresh_graph(mode, force=True))
        axes = fig.subplots(3, 2)
        canvas = FigureCanvasTkAgg(fig, master=panel)
        canvas.get_tk_widget().pack(fill="both", expand=True)
        self.graphs[mode] = (w, fig, axes, canvas, 0.0)
        self.graph_views[mode] = {"method": method, "combined": False, "toggle": toggle,
                                  "x": [None]*6, "y": [None]*6, "combined_limits": {"x": None, "y": None}, "drag": None}
        switches = [tk.BooleanVar(value=True) for _ in range(6)]
        self.graph_views[mode]['joints'] = switches
        for i, variable in enumerate(switches):
            ttk.Checkbutton(controls, text=f'K{i+1}', variable=variable,
                            command=lambda m=mode: self._refresh_graph(m, force=True)).pack(side='left')
        def select_all(value):
            for variable in switches:
                variable.set(value)
            self._refresh_graph(mode, force=True)
        ttk.Button(controls, text='Bật hết', command=lambda: select_all(True)).pack(side='left')
        ttk.Button(controls, text='Tắt hết', command=lambda: select_all(False)).pack(side='left')
        canvas.mpl_connect("scroll_event", lambda event: self._graph_scroll(mode, event))
        canvas.mpl_connect("button_press_event", lambda event: self._graph_press(mode, event))
        canvas.mpl_connect("motion_notify_event", lambda event: self._graph_drag(mode, event))
        canvas.mpl_connect("button_release_event", lambda event: self._graph_release(mode, event))
        self._refresh_graph(mode, force=True)

    def toggle_graph_layout(self, mode):
        w, fig, _, canvas, _ = self.graphs[mode]
        view = self.graph_views[mode]
        view["combined"] = not view["combined"]
        view["drag"] = None
        fig.clear()
        axes = np.asarray(fig.subplots(1, 2)).reshape(1, 2) if view["combined"] else fig.subplots(3, 2)
        view["toggle"].config(text="Tách 6 khớp" if view["combined"] else "Gộp 6 khớp")
        self.graphs[mode] = (w, fig, axes, canvas, 0.0)
        self._refresh_graph(mode, force=True)

    def _graph_target(self, mode, ax):
        if ax is None or mode not in self.graphs:
            return None
        view = self.graph_views[mode]
        axes = list(self.graphs[mode][2].flat)
        if ax not in axes:
            return None
        return (view["combined_limits"], None) if view["combined"] else (view, axes.index(ax))

    def _graph_scroll(self, mode, event):
        target = self._graph_target(mode, event.inaxes)
        if target is None or event.xdata is None or event.ydata is None:
            return
        holder, index = target
        factor = .8 if event.button == "up" or getattr(event, "step", 0) > 0 else 1.25
        key = (event.key or "").lower()
        directions = ("x",) if "ctrl" in key or "control" in key else (("y",) if "shift" in key else ("x", "y"))
        for direction in directions:
            low, high = event.inaxes.get_xlim() if direction == "x" else event.inaxes.get_ylim()
            center = event.xdata if direction == "x" else event.ydata
            new = (center+(low-center)*factor, center+(high-center)*factor)
            if index is None:
                holder[direction] = new
            else:
                holder[direction][index] = new
            (event.inaxes.set_xlim if direction == "x" else event.inaxes.set_ylim)(*new)
        self.graphs[mode][3].draw_idle()

    def _graph_press(self, mode, event):
        target = self._graph_target(mode, event.inaxes)
        if target is None or event.xdata is None or event.ydata is None:
            return
        holder, index = target
        if getattr(event, "dblclick", False):
            for direction in ("x", "y"):
                if index is None:
                    holder[direction] = None
                else:
                    holder[direction][index] = None
            self._refresh_graph(mode, force=True)
            return
        if event.button == 1:
            self.graph_views[mode]["drag"] = (event.inaxes, holder, index, event.x, event.y,
                                               event.inaxes.get_xlim(), event.inaxes.get_ylim())

    def _graph_drag(self, mode, event):
        drag = self.graph_views.get(mode, {}).get("drag")
        if drag is None or event.inaxes is not drag[0] or event.xdata is None or event.ydata is None:
            return
        ax, holder, index, start_x, start_y, initial_x, initial_y = drag
        for direction, limits, difference in (("x", initial_x, (start_x-event.x)*(initial_x[1]-initial_x[0])/max(ax.bbox.width, 1)),
                                               ("y", initial_y, (start_y-event.y)*(initial_y[1]-initial_y[0])/max(ax.bbox.height, 1))):
            new = (limits[0]+difference, limits[1]+difference)
            if index is None:
                holder[direction] = new
            else:
                holder[direction][index] = new
            (ax.set_xlim if direction == "x" else ax.set_ylim)(*new)
        self.graphs[mode][3].draw_idle()

    def _graph_release(self, mode, _event):
        if mode in self.graph_views:
            self.graph_views[mode]["drag"] = None

    def zoom_graph(self, mode, direction, factor, shift=0):
        view = self.graph_views[mode]
        selected = view["selection"].get() if "selection" in view else "Cả 6 khớp"
        indices = range(6) if selected == "Cả 6 khớp" else [int(selected.split()[-1])-1]
        axes = self.graphs[mode][2]
        if view.get("combined"):
            indices = (0,)
        for i in indices:
            holder = view["combined_limits"] if view.get("combined") else view
            if direction == "reset":
                if view.get("combined"):
                    holder["x"] = holder["y"] = None
                else:
                    holder["x"][i] = holder["y"][i] = None
            else:
                ax = axes.flat[i]
                low, high = ax.get_xlim() if direction == "x" else ax.get_ylim()
                width = max(high-low, 1e-9)
                center = (low+high)/2 + shift*width*.2
                if view.get("combined"):
                    holder[direction] = (center-width*factor/2, center+width*factor/2)
                else:
                    holder[direction][i] = (center-width*factor/2, center+width*factor/2)
        self._refresh_graph(mode, force=True)

    def _refresh_graph(self, mode, force=False):
        w, fig, axes, canvas, last = self.graphs[mode]
        if not w.winfo_exists():
            del self.graphs[mode]
            self.graph_views.pop(mode, None)
            return
        if hasattr(self, "graph_panels") and mode in self.graph_panels and not self.graph_panels[mode].winfo_manager():
            return
        if not force and time.monotonic()-last < .5:
            return
        view = self.graph_views[mode]
        if 'joints' in view:
            def fingerprint(history):
                return (len(history), history[-1][0], history[-1][1], tuple(history[-1][2])) if history else (0,)
            signature = (fingerprint(self.history_sim), fingerprint(self.history_com),
                         view['combined'], tuple(v.get() for v in view['joints']), view['method'].get())
            if not force and view.get('render_signature') == signature:
                return
            if hasattr(w, 'winfo_viewable') and not w.winfo_viewable():
                return
            self._refresh_live_graph(mode, force)
            view['render_signature'] = signature
            return
        unit = {"q": "°", "v": "°/s", "a": "°/s²"}[mode]
        view = self.graph_views[mode]
        colors = ("#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd", "#8c564b")
        for panel, ax in enumerate(axes.flat):
            ax.clear()
            selected = [i for i in range(6) if 'joints' not in view or view['joints'][i].get()]
            visible = bool(selected) if view['combined'] else panel in selected
            if 'joints' in view:
                ax.set_visible(visible)
            if not visible:
                continue
            joints = range(6) if view["combined"] else (panel,)
            used = set()
            for i in joints:
                if i not in selected:
                    continue
                sources = (((self.history_sim, "Mô phỏng", "-"),) if panel == 0 else
                           ((self.history_com, "Arduino COM", "--"),)) if view["combined"] else (
                               (self.history_sim, "Mô phỏng", "-"),
                               (self.history_com, "Arduino COM", "--"))
                for history, source, style in sources:
                    smooth = view["method"].get() != "Hiệu số mẫu liên tiếp"
                    label = f"Khớp {i+1}" if view["combined"] else source
                    for t, y in self._chart_series_cached(history, i, mode, smooth):
                        ax.plot(t, y, color=colors[i], linestyle=style, label=label if label not in used else None)
                        used.add(label)
            ax.set_title(("Mô phỏng · 6 khớp" if panel == 0 else "Arduino COM · 6 khớp")
                         if view["combined"] else f"Khớp {panel+1}")
            ax.set_xlabel("Thời gian (s)")
            ax.set_ylabel(unit)
            ax.grid(True, alpha=.3)
            if ax.lines:
                ax.legend(fontsize=7, ncol=2 if view["combined"] else 1, loc="best")
            limits = view["combined_limits"] if view["combined"] else {"x": view["x"][panel], "y": view["y"][panel]}
            if limits["x"] is not None:
                ax.set_xlim(*limits["x"])
            if limits["y"] is not None:
                ax.set_ylim(*limits["y"])
        fig.tight_layout()
        canvas.draw_idle()
        self.graphs[mode] = (w, fig, axes, canvas, time.monotonic())

    def _refresh_live_graph(self, mode, force=False):
        """Reuse axes/lines; no repeated clear(), tight_layout() or idle redraw."""
        w, fig, axes, canvas, _ = self.graphs[mode]
        view = self.graph_views[mode]
        selected = [i for i, v in enumerate(view['joints']) if v.get()]
        if (force or view.get('artist_axes') is not axes
                or view.get('layout_joints') != tuple(selected)):
            for ax in axes.flat:
                ax.clear()
            view['artists'] = {}
            view['artist_axes'] = axes
            if not view['combined'] and selected:
                # Keep each Axes tied to its joint so zoom/pan limits still apply.
                # Reclaim hidden cells; up to three joints use the full width.
                columns = 1 if len(selected) <= 3 else 2
                rows = (len(selected) + columns - 1) // columns
                grid = fig.add_gridspec(rows, columns)
                for slot, joint in enumerate(selected):
                    row, column = divmod(slot, columns)
                    spec = (grid[row, :] if slot == len(selected) - 1 and len(selected) % columns
                            else grid[row, column])
                    axes.flat[joint].set_subplotspec(spec)
            view['layout_joints'] = tuple(selected)
            view['drag'] = None
            fig.subplots_adjust(left=.08, right=.98, bottom=.07, top=.94, hspace=.65, wspace=.28)
        artists = view['artists']
        colors = ('#1f77b4','#ff7f0e','#2ca02c','#d62728','#9467bd','#8c564b')
        active = set()
        unit = {'q':'°', 'v':'°/s', 'a':'°/s²'}[mode]
        for panel, ax in enumerate(axes.flat):
            ax.set_visible(bool(selected) if view['combined'] else panel in selected)
            if not ax.get_visible():
                continue
            used = set()
            legend_changed = force
            for joint in (selected if view['combined'] else [panel]):
                sources = ([(self.history_sim, 'Mô phỏng', '-')] if panel == 0 else
                           [(self.history_com, 'Arduino COM', '--')]) if view['combined'] else [
                               (self.history_sim, 'Mô phỏng', '-'), (self.history_com, 'Arduino COM', '--')]
                for history, source, style in sources:
                    label = f'Khớp {joint+1}' if view['combined'] else source
                    for seg, (t,y) in enumerate(self._chart_series_cached(history, joint, mode, view['method'].get() != 'Hiệu số mẫu liên tiếp')):
                        key = (panel, joint, source, seg)
                        active.add(key)
                        if key not in artists:
                            artists[key], = ax.plot([], [], color=colors[joint], linestyle=style,
                                                    label=label if label not in used else '_nolegend_')
                            legend_changed = True
                        used.add(label)
                        # Preserve extrema when bounding the number of points drawn.
                        if len(t) > 4000:
                            yy = np.asarray(y); step = math.ceil(len(y)/1800)
                            n = len(y)//step
                            blocks = yy[:n*step].reshape(n,step)
                            starts = np.arange(n)*step
                            idx = np.unique(np.r_[0, starts+blocks.argmin(axis=1), starts+blocks.argmax(axis=1), len(y)-1])
                            artists[key].set_data(np.asarray(t)[idx], yy[idx])
                        else:
                            artists[key].set_data(t,y)
            ax.set_title(('Mô phỏng · 6 khớp' if panel == 0 else 'Arduino COM · 6 khớp')
                         if view['combined'] else f'Khớp {panel+1}')
            ax.set_xlabel('Thời gian (s)'); ax.set_ylabel(unit); ax.grid(True, alpha=.3)
            limits = view['combined_limits'] if view['combined'] else {'x':view['x'][panel], 'y':view['y'][panel]}
            ax.relim()
            ax.autoscale(enable=True, axis='both')
            if limits['x'] is not None:
                ax.set_xlim(*limits['x'])
            if limits['y'] is not None:
                ax.set_ylim(*limits['y'])
            if legend_changed and ax.lines:
                ax.legend(fontsize=7, ncol=2 if view['combined'] else 1, loc='upper right')
        for key in list(artists):
            if key not in active:
                artists.pop(key).remove()
        canvas.draw_idle()
        self.graphs[mode] = (w, fig, axes, canvas, time.monotonic())

    def _chart_series_cached(self, history, joint, mode, smoothed):
        """Compute derivatives only for new COM/model samples; reset on a replaced final sample."""
        cache = getattr(self, "chart_cache", None)
        if cache is None:
            cache = self.chart_cache = {}
        key = (id(history), joint, mode, smoothed)
        state = cache.get(key)
        previous_changed = (state is not None and state["count"] and len(history) == state["count"]
                            and (history[-1][0], history[-1][1], float(history[-1][2][joint])) != state["last"])
        if state is None or len(history) < state["count"] or previous_changed:
            state = {"count": 0, "last": None, "window": [], "series": []}
            cache[key] = state
        for phase, stamp, angles in history[state["count"]:]:
            window = state["window"]
            analytical = getattr(self, 'sim_kinematics', {}).get((phase, stamp)) if history is getattr(self, 'history_sim', None) else None
            if window and (phase != window[-1][0] or (analytical is None and stamp-window[-1][1] > .2)):
                window = state["window"] = []
                state["series"].append(([], []))
            if not state["series"]:
                state["series"].append(([], []))
            window.append((phase, stamp, angles))
            if len(window) > 5:
                window.pop(0)
            if mode == "q":
                value = float(angles[joint])
            elif analytical is not None:
                value = float(analytical[0 if mode == 'v' else 1][joint])
            elif smoothed:
                if len(window) < 5:
                    continue
                try:
                    velocity, acceleration = fit_five_samples(window, joint)
                except ValueError:
                    continue
                value = velocity if mode == "v" else acceleration
            else:
                required = 2 if mode == "v" else 3
                if len(window) < required:
                    continue
                t0, t1 = window[-2][1], stamp
                v1 = (angles[joint]-window[-2][2][joint])/(t1-t0)
                if mode == "v":
                    value = v1
                else:
                    v0 = (window[-2][2][joint]-window[-3][2][joint])/(t0-window[-3][1])
                    value = 2*(v1-v0)/(stamp-window[-3][1])
            state["series"][-1][0].append(stamp)
            state["series"][-1][1].append(value)
        state["count"] = len(history)
        if history:
            phase, stamp, angles = history[-1]
            state["last"] = (phase, stamp, float(angles[joint]))
        return [segment for segment in state["series"] if segment[0]]

    def close(self):
        if self.busy:
            messagebox.showwarning("Realtime", "Robot đang chạy. Nhấn Dừng khẩn và đợi xác nhận trước khi đóng.", parent=self.win)
            return
        if self.serial:
            self.serial.close()
        self.win.destroy()
