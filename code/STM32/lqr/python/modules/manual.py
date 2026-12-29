# v513-slim
"""Bounded manual-motion planning, called by a worker without Tk access."""
import math
from itertools import repeat as _repeat
from .thong_so_robot import (MICRO_JOG_MIN_DO, MANUAL_GRID_DT_S, MANUAL_GRID_US, FIRMWARE_MAX_STEP_HZ, FIRMWARE_MAX_ACCEL_HZ_S, MOTOR_PULSES_PER_REV, normalize_motor_ppr, step_scales, infer_ppr_vec_from_scales, make_lazy_np, get_q_limit_arrays,)
np = make_lazy_np(globals())
_infer_manual_ppr_vec_from_scales = infer_ppr_vec_from_scales
_Q_MIN_ARR = _Q_MAX_ARR = _Q_MIN_TOL_ARR = _Q_MAX_TOL_ARR = None
_DT_GRID_S = float(MANUAL_GRID_DT_S)
_INTERVAL_US = int(MANUAL_GRID_US)
_RAW_REJECT_TYPES = (bool, str, bytes)
_SIX_TUPLE = (6,)
def _get_manual_limit_arrays():
    global _Q_MIN_ARR, _Q_MAX_ARR, _Q_MIN_TOL_ARR, _Q_MAX_TOL_ARR
    if _Q_MIN_ARR is None:
        _Q_MIN_ARR, _Q_MAX_ARR = get_q_limit_arrays(np)
        _Q_MIN_TOL_ARR, _Q_MAX_TOL_ARR = _Q_MIN_ARR - 1e-12, _Q_MAX_ARR + 1e-12
        for arr in (_Q_MIN_TOL_ARR, _Q_MAX_TOL_ARR): arr.setflags(write=False)
    return _Q_MIN_ARR, _Q_MAX_ARR, _Q_MIN_TOL_ARR, _Q_MAX_TOL_ARR
def _as_vec6(val, msg, *, allow_scalar=False, positive=False):
    if val is None or isinstance(val, _RAW_REJECT_TYPES): raise ValueError(msg)
    if allow_scalar and isinstance(val, (int, float)): arr = np.full(6, float(val), dtype=np.float64)
    else:
        try:
            arr = val if (isinstance(val, np.ndarray) and val.dtype == np.float64) else np.asarray(val, dtype=np.float64)
            if allow_scalar and arr.ndim == 0: arr = np.broadcast_to(arr, _SIX_TUPLE)
        except (TypeError, ValueError) as exc: raise ValueError(msg) from exc
    if arr.shape != _SIX_TUPLE or not np.isfinite(arr).all() or (positive and np.any(arr <= 0.0)): raise ValueError(msg)
    return arr
def __getattr__(name):
    if name in ("_Q_MIN_ARR", "_Q_MAX_ARR", "_Q_MIN_TOL_ARR", "_Q_MAX_TOL_ARR"):
        _get_manual_limit_arrays()
        return globals()[name]
    if name == "to_segments":
        from .trajectory import to_segments
        return to_segments
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
def _scurve_cruise_u(w_norm, ramp_frac=0.18):
    """Normalized C2 S-Curve with constant-speed cruise phase: u(0)=0, u(1)=1, v(0)=a(0)=v(1)=a(1)=0."""
    w_c = np.clip(np.asarray(w_norm, dtype=np.float64), 0.0, 1.0)
    r = float(np.clip(ramp_frac, 0.05, 0.5))
    if r >= 0.499999: u = w_c * w_c * w_c * (10.0 + w_c * (-15.0 + 6.0 * w_c))
    else:
        inv_r = 1.0 / r
        xi_a, xi_d = np.clip(w_c * inv_r, 0.0, 1.0), np.clip((1.0 - w_c) * inv_r, 0.0, 1.0)
        int_a = r * (xi_a ** 4) * (2.5 + xi_a * (-3.0 + xi_a))
        int_d = (1.0 - r) - r * (xi_d ** 4) * (2.5 + xi_d * (-3.0 + xi_d))
        u = np.where(w_c < r, int_a, np.where(w_c <= 1.0 - r, 0.5 * r + (w_c - r), int_d)) / (1.0 - r)
    u = np.clip(u, 0.0, 1.0)
    if u.ndim >= 1 and len(u) >= 2:
        if w_c[0] <= 0.0: u[0] = 0.0
        if w_c[-1] >= 1.0: u[-1] = 1.0
    return u
def _adaptive_scurve_min_dur_and_ramp(delta, rate, accel, floor_dur=0.04, *, active_mask=None, _sqrt=math.sqrt):
    """Compute analytical minimum C2 S-Curve Cruise duration & optimal ramp_frac in [0.06, 0.50] across 6 axes."""
    active = (delta > 0) if active_mask is None else active_mask
    if not np.any(active): return (float(floor_dur), lambda _t: 0.50)
    d_a = delta[active].astype(np.float64)
    r_a = np.maximum(rate[active].astype(np.float64), 1e-09)
    a_a = np.maximum(accel[active].astype(np.float64), 1e-09)
    t_q = float(np.maximum(1.875 * d_a / r_a, np.sqrt(5.7735026919 * d_a / a_a)).max())
    t_c = float(np.maximum(d_a / (0.94 * r_a), d_a / r_a + 1.875 * (r_a / a_a)).max())
    t_opt = max(float(floor_dur), min(t_q, t_c))
    def _ramp_at(T_cur):
        t_use = max(float(T_cur), 1e-09)
        r_hi_v = min(0.50, float((1.0 - d_a / (r_a * t_use)).min()))
        c_q_a = float((5.7735026919 * d_a / (a_a * t_use * t_use)).max())
        if r_hi_v >= 0.499999 and c_q_a <= 1.0 + 1e-09: return 0.50
        c_a = float((1.875 * d_a / (a_a * t_use * t_use)).max())
        if c_a <= 0.25:
            r_lo_a = max(0.06, 0.5 * (1.0 - _sqrt(max(0.0, 1.0 - 4.0 * c_a))))
            r_up = min(0.50, max(0.06, r_hi_v))
            return 0.5 * (r_lo_a + r_up) if r_lo_a <= r_up else min(0.50, r_lo_a)
        return 0.50
    return (t_opt, _ramp_at)
def _raise_hw_cap_error(ax, val, cap, ppr, inv_ppr, allow_above_hardware, kind_vi, unit_rps, unit_step):
    desc = f'trần PVT {ppr:g} PPR ({cap * inv_ppr:.6g} {unit_rps}, {cap:.0f} {unit_step})' if allow_above_hardware else f'trần firmware {cap * inv_ppr:.6g} {unit_rps} ({cap:.0f} {unit_step})'
    raise ValueError(f'Trục {ax + 1}: giới hạn {kind_vi} nhập {val * inv_ppr:.6g} {unit_rps} ({val:.6g} {unit_step}) vượt {desc} (Firmware STM32H7 limits); không lập lịch hoặc gửi quỹ đạo. Trần này là giới hạn phần mềm, chưa phải giới hạn driver đã đo.')
def _check_manual_step_limits(rates, rate_tol_2d, al_first, al_last, al_mid):
    """Kiểm tra tốc độ bước và độ nhảy gia tốc bước biên/giữa."""
    abs_r = np.abs(rates)
    if np.any(abs_r > rate_tol_2d) or np.any(abs_r[0] > al_first) or np.any(abs_r[-1] > al_last): return False
    return len(rates) <= 1 or not np.any(np.abs(np.diff(rates, axis=0)) > al_mid)
def _eval_manual_grid_bounds(dt_grid, interval_us, delta, d_steps_cont, abs_step_span, scales, vmax, amax, rate_limits, accel_limits):
    inv_dt = 1000000.0 / interval_us
    allowance = accel_limits * (interval_us * 1e-6) + inv_dt
    allowance_tol = allowance + 1e-9
    min_dur = 2.0 * dt_grid
    eff_d1 = np.maximum(0.25, np.floor(rate_limits * dt_grid + 1e-9) - 0.02)
    eff_d2 = np.maximum(0.18, np.floor(allowance + 1e-9) - 1.02)
    active_axes = abs_step_span > 0
    v_lim_deg = np.where(active_axes, np.minimum(vmax, eff_d1 / (dt_grid * scales)), vmax)
    a_lim_deg = np.where(active_axes, np.minimum(amax, eff_d2 / (dt_grid * dt_grid * scales)), amax)
    t_deg, ramp_deg = _adaptive_scurve_min_dur_and_ramp(delta, v_lim_deg, a_lim_deg, min_dur, active_mask=delta > 1e-12)
    t_st, _ = _adaptive_scurve_min_dur_and_ramp(d_steps_cont, eff_d1 / dt_grid, eff_d2 / (dt_grid * dt_grid), min_dur, active_mask=active_axes)
    return inv_dt, allowance_tol, v_lim_deg, a_lim_deg, max(min_dur, t_deg, t_st), ramp_deg
def _check_var_dt_step_limits(targ_m, us_arr, accel_limits, rate_tol_2d):
    inv_u = 1000000.0 / us_arr[:, None]
    al_u = accel_limits[None, :] * (us_arr[:, None] * 1e-6) + inv_u + 1e-9
    return _check_manual_step_limits(np.diff(targ_m, axis=0) * inv_u, rate_tol_2d, al_u[0], al_u[-1], al_u[1:])
def _pack_manual_out(t_arr, q_arr, targets_arr, us_iter):
    q_cols = q_arr.T.tolist()
    s_cols = targets_arr[1:].T.tolist()
    return list(zip(t_arr.tolist(), *q_cols)), list(zip(us_iter, zip(*s_cols)))
def _scurve_cruise_pos_vel_fast(t, duration, ta, td=None):
    """Normalized C2 S-Curve position s(t) in [0, 1] and exact analytical derivative ds/dt (1/s)."""
    dur = float(duration)
    t_arr = t if (isinstance(t, np.ndarray) and t.dtype == np.float64) else np.asarray(t, dtype=np.float64)
    if dur <= 0.0:
        s = np.ones_like(t_arr, dtype=np.float64)
        if s.ndim >= 1 and len(s) >= 2: s[0] = 0.0
        return s, np.zeros_like(t_arr, dtype=np.float64)
    t_clip = np.clip(t_arr, 0.0, dur)
    ta_c = max(0.0, min(float(ta), 0.5 * dur))
    td_c = max(0.0, min(float(ta if td is None else td), 0.5 * dur))
    out_mask = (t_arr <= 0.0) | (t_arr >= dur)
    if ta_c >= 0.499999 * dur and td_c >= 0.499999 * dur:
        u = t_clip / dur
        s = np.clip(u * u * u * (10.0 + u * (-15.0 + 6.0 * u)), 0.0, 1.0)
        one_m_u = 1.0 - u
        ds_dt = (30.0 / dur) * (u * u) * (one_m_u * one_m_u)
        if out_mask.ndim >= 1: ds_dt[out_mask] = 0.0
        elif bool(out_mask): ds_dt = np.zeros_like(t_arr, dtype=np.float64)
    else:
        vm = 1.0 / max(dur - 0.5 * (ta_c + td_c), 1e-300)
        xi_a = np.clip(t_clip / max(ta_c, 1e-300), 0.0, 1.0)
        xi_d = np.clip((dur - t_clip) / max(td_c, 1e-300), 0.0, 1.0)
        s_acc = (vm * ta_c) * (xi_a ** 4) * (2.5 + xi_a * (-3.0 + xi_a))
        s_cru = vm * (t_clip - 0.5 * ta_c)
        s_dec = 1.0 - (vm * td_c) * (xi_d ** 4) * (2.5 + xi_d * (-3.0 + xi_d))
        s = np.clip(np.where(t_clip < ta_c, s_acc, np.where(t_clip <= dur - td_c, s_cru, s_dec)), 0.0, 1.0)
        v_acc = vm * (xi_a ** 3) * (10.0 + xi_a * (-15.0 + 6.0 * xi_a))
        v_dec = vm * (xi_d ** 3) * (10.0 + xi_d * (-15.0 + 6.0 * xi_d))
        ds_dt = np.where(t_clip < ta_c, v_acc, np.where(t_clip <= dur - td_c, vm, v_dec))
        zero_e = ((t_arr < 0.0) | ((t_arr == 0.0) & (ta_c > 0.0))) | ((t_arr > dur) | ((t_arr == dur) & (td_c > 0.0)))
        if ds_dt.ndim >= 1: ds_dt[zero_e] = 0.0
        elif bool(zero_e): ds_dt = np.zeros_like(t_arr, dtype=np.float64)
    if s.ndim >= 1 and len(s) >= 2:
        if t_clip[0] <= 0.0: s[0] = 0.0
        if t_clip[-1] >= dur: s[-1] = 1.0
    return s, ds_dt
def _relax_manual_pvt_targets(targets, q_cont, vel_k, h_seg, lo_s, hi_s, rate_limits, expected_signs):
    """Drift-free +-1 step interior target relaxation (endpoints fixed) to eliminate Hermite quantization overshoot."""
    n_k = len(h_seg)
    if n_k < 2: return targets
    t_out = targets.copy()
    inv_h = 1.0 / h_seg[:, None]
    for _ in range(6):
        any_chg = False
        for parity in (1, 2):
            ks = np.arange(parity, n_k, 2)
            if len(ks) == 0: continue
            t_cur, t_prev, t_next, q_c = t_out[ks], t_out[ks - 1], t_out[ks + 1], q_cont[ks]
            ihl, ihr = inv_h[ks - 1], inv_h[ks]
            v0l, v1l = vel_k[ks - 1], vel_k[ks]
            v0r, v1r = vel_k[ks], vel_k[ks + 1]
            hi_vl, lo_vl, lin_l = np.maximum(v0l, v1l), np.minimum(v0l, v1l), 0.5 * (v0l + v1l)
            hi_vr, lo_vr, lin_r = np.maximum(v0r, v1r), np.minimum(v0r, v1r), 0.5 * (v0r + v1r)
            nz_vl = (np.abs(v0l) > 15.0) | (np.abs(v1l) > 15.0)
            nz_vr = (np.abs(v0r) > 15.0) | (np.abs(v1r) > 15.0)
            best_t, best_c = t_cur.copy(), np.full(t_cur.shape, np.inf, dtype=np.float64)
            for di in (0, -1, 1):
                cand = t_cur + di
                dl, dr = cand - t_prev, t_next - cand
                valid = (cand >= lo_s[None, :]) & (cand <= hi_s[None, :]) & (np.abs(cand - q_c) <= 1.05)
                valid &= (dl * expected_signs >= 0) & (dr * expected_signs >= 0)
                valid &= (np.abs(dl) <= 32767) & (np.abs(dr) <= 32767)
                valid &= (np.abs(dl) * ihl <= rate_limits[None, :] - 1e-6) & (np.abs(dr) * ihr <= rate_limits[None, :] - 1e-6)
                vml, vmr = 1.5 * (dl * ihl) - 0.5 * lin_l, 1.5 * (dr * ihr) - 0.5 * lin_r
                ovl = np.maximum(0.0, np.maximum(vml - hi_vl, lo_vl - vml))
                ovr = np.maximum(0.0, np.maximum(vmr - hi_vr, lo_vr - vmr))
                pen = np.where((dl == 0) & nz_vl, 1e12, 0.0) + np.where((dr == 0) & nz_vr, 1e12, 0.0)
                cost = np.where(valid | (di == 0), np.maximum(ovl, ovr) + 0.25 * (ovl + ovr) + 0.05 * (np.abs(vml - lin_l) + np.abs(vmr - lin_r)) + pen, np.inf)
                better = cost < best_c - 1e-6
                best_c, best_t = np.where(better, cost, best_c), np.where(better, cand, best_t)
            if not np.array_equal(best_t, t_cur):
                t_out[ks] = best_t
                any_chg = True
        if not any_chg: break
    # Cancel any distant (-1, +1) step rounding pair across constant-speed cruise plateaus (0 drift: endpoints fixed)
    ideal_dp = 0.5 * (vel_k[:-1] + vel_k[1:]) * h_seg[:, None]
    for j in range(6):
        if int(t_out[-1, j] - t_out[0, j]) == 0: continue
        for _ in range(24):
            res = np.diff(t_out[:, j]).astype(np.float64) - ideal_dp[:, j]
            i_lo, i_hi = int(np.argmin(res)), int(np.argmax(res))
            if res[i_lo] > -0.52 or res[i_hi] < 0.52 or i_lo == i_hi: break
            a, b, sgn_sh = (i_lo + 1, i_hi + 1, 1) if i_lo < i_hi else (i_hi + 1, i_lo + 1, -1)
            cand_slice = t_out[a:b, j] + sgn_sh
            if np.any(cand_slice < lo_s[j]) or np.any(cand_slice > hi_s[j]) or np.any(np.abs(cand_slice - q_cont[a:b, j]) > 1.15): break
            cand_all = t_out[:, j].copy()
            cand_all[a:b] = cand_slice
            dp_c = np.diff(cand_all)
            if np.any(dp_c * expected_signs[0, j] < 0) or np.any(np.abs(dp_c) > 32767) or np.any(np.abs(dp_c) / h_seg > rate_limits[j] - 1e-6): break
            t_out[:, j] = cand_all
    return t_out
def plan_manual_pvt(current, target, scales=None, vmax=(30.0, 30.0, 30.0, 45.0, 45.0, 60.0), amax=(120.0, 120.0, 120.0, 180.0, 180.0, 240.0), *, motor_rate_steps=50000, motor_accel_steps=20000, pulses_per_rev=None, motor_ppr=None, dt_s=0.010, allow_above_hardware=False, clamp_to_hardware: bool = True, allow_recovery_from_oob: bool = False, enable_zvd=False, shaper_mode='zvd', zvd_mode=None, f_nom_hz=12.252, zeta=0.035, adaptive_coalesce=True):
    """Lập lịch Chạy tay / Jog / Về Home trực tiếp ra (points, pvt_segs) C2 giải tích, lưới chẵn ~40-50 ms, 0 drift & 0 răng cưa."""
    from . import trajectory as _tr
    from .thong_so_robot import PVT_SLOT_US as _TS_PVT_SLOT_US, PVT_VEL_SCALE as _TS_PVT_VEL_SCALE
    _q_min_arr, _q_max_arr, _q_min_tol, _q_max_tol = _get_manual_limit_arrays()
    if scales is None: scales = step_scales(motor_ppr if motor_ppr is not None else pulses_per_rev)
    dt_val = float(dt_s)
    if not math.isfinite(dt_val) or not (0.002 - 1e-12 <= dt_val <= 0.060 + 1e-12) or abs((dt_val * 1000000.0) % 10.0) > 1e-3:
        raise ValueError(f'dt_s chạy tay PVT phải nằm trong [0.002, 0.060] s theo lưới 10 µs, nhận được {dt_s!r}')
    slot_us, ws = float(_TS_PVT_SLOT_US), float(_TS_PVT_VEL_SCALE)
    vel_scale = 1.0
    dt_slots_i = int(round((dt_val * 1000000.0) / slot_us))
    eff_grid_dt_s = float(dt_slots_i) * slot_us * 1e-6
    _m6 = 'Chạy tay PVT cần 6 giá trị hữu hạn cho mỗi tham số'
    cur_a, tgt_a, sc_a = (_as_vec6(v, _m6) for v in (current, target, scales))
    vm_a, am_a = (_as_vec6(v, _m6, allow_scalar=True) for v in (vmax, amax))
    if np.any(sc_a <= 0.0): raise ValueError('Tỉ số STEP/độ chạy tay PVT phải dương cho cả 6 trục')
    if len(bad_va := np.flatnonzero((vm_a <= 0.0) | (vm_a > 720.0) | (am_a <= 0.0) | (am_a > 2000.0))):
        raise ValueError(f"V/A chạy tay PVT ngoài giới hạn (Trục {', '.join(str(int(a) + 1) for a in bad_va)})")
    oob_cur_mask = (cur_a < _q_min_tol) | (cur_a > _q_max_tol)
    if len(bad_q := np.flatnonzero((tgt_a < _q_min_tol) | (tgt_a > _q_max_tol) | (False if allow_recovery_from_oob else oob_cur_mask))):
        raise ValueError(f"Vị trí chạy tay PVT vượt giới hạn mô hình kế thừa (Trục {', '.join(str(int(a) + 1) for a in bad_q)})")
    oob_rec_mask = oob_cur_mask if allow_recovery_from_oob else np.zeros(6, dtype=bool)
    cur_q, tgt_q = np.where(oob_rec_mask, cur_a, np.clip(cur_a, _q_min_arr, _q_max_arr)), np.clip(tgt_a, _q_min_arr, _q_max_arr)
    delta = np.abs(tgt_q - cur_q)
    max_delta = float(delta.max())
    lo_steps, hi_steps = np.ceil(_q_min_arr * sc_a - 1e-9).astype(np.int64), np.floor(_q_max_arr * sc_a + 1e-9).astype(np.int64)
    raw_start_steps = np.rint(cur_q * sc_a).astype(np.int64)
    start_steps = np.where(oob_rec_mask, raw_start_steps, np.clip(raw_start_steps, lo_steps, hi_steps))
    end_steps = np.clip(np.rint(tgt_q * sc_a).astype(np.int64), lo_steps, hi_steps)
    lo_steps_eff, hi_steps_eff = np.minimum(lo_steps, start_steps), np.maximum(hi_steps, start_steps)
    expected_total_steps = end_steps - start_steps
    abs_step_span = np.abs(expected_total_steps)
    if 0.0 < max_delta < MICRO_JOG_MIN_DO and int(abs_step_span.max()) == 0:
        if not (max_delta <= 1e-6 or (not np.any(np.abs(cur_q * sc_a - start_steps) > 1e-9) and not np.any(np.abs(tgt_q * sc_a - end_steps) > 1e-9))):
            raise ValueError('Đích quá gần')
    _mm = 'Giới hạn motor chạy tay PVT phải là số dương hữu hạn'
    rate_limits, accel_limits = (_as_vec6(v, _mm, allow_scalar=True, positive=True) for v in (motor_rate_steps, motor_accel_steps))
    ppr_vec = normalize_motor_ppr(motor_ppr, name='motor_ppr chạy tay PVT') if motor_ppr is not None else (_infer_manual_ppr_vec_from_scales(sc_a, MOTOR_PULSES_PER_REV) if pulses_per_rev is None else normalize_motor_ppr(pulses_per_rev, name='pulses_per_rev chạy tay PVT'))
    ppr_arr = np.asarray(ppr_vec, dtype=np.float64)
    inv_ppr_arr = 1.0 / ppr_arr
    hw_max_rate, hw_max_accel = (200000.0, 200000.0) if allow_above_hardware else (float(FIRMWARE_MAX_STEP_HZ), float(FIRMWARE_MAX_ACCEL_HZ_S))
    bad_rate_cap, bad_acc_cap = np.flatnonzero(rate_limits > hw_max_rate), np.flatnonzero(accel_limits > hw_max_accel)
    if len(bad_rate_cap) or len(bad_acc_cap):
        if clamp_to_hardware:
            import warnings
            rate_limits, accel_limits = np.minimum(rate_limits, hw_max_rate), np.minimum(accel_limits, hw_max_accel)
            warnings.warn(f'plan_manual_pvt: giới hạn motor vượt trần ({hw_max_rate:.0f} STEP/s, {hw_max_accel:.0f} STEP/s²), đã kẹp về trần an toàn (truyền clamp_to_hardware=False để báo lỗi cứng).', RuntimeWarning, stacklevel=2)
        else:
            b_idx, b_arr, b_cap, k_vi, u_rps, u_st = (int(bad_rate_cap[0]), rate_limits, hw_max_rate, 'vận tốc', 'vòng/s', 'STEP/s') if len(bad_rate_cap) else (int(bad_acc_cap[0]), accel_limits, hw_max_accel, 'gia tốc', 'vòng/s²', 'STEP/s²')
            _raise_hw_cap_error(b_idx, float(b_arr[b_idx]), b_cap, float(ppr_arr[b_idx]), float(inv_ppr_arr[b_idx]), allow_above_hardware, k_vi, u_rps, u_st)
    q_start_raw = start_steps.astype(np.float64) / sc_a
    q_start_quant = np.where(oob_rec_mask, q_start_raw, np.clip(q_start_raw, _q_min_arr, _q_max_arr))
    q_end_quant = np.clip(end_steps.astype(np.float64) / sc_a, _q_min_arr, _q_max_arr)
    q_lo_eff, q_hi_eff = np.minimum(_q_min_arr, q_start_quant), np.maximum(_q_max_arr, q_start_quant)
    if max_delta == 0.0 or int(abs_step_span.max()) == 0:
        cur_t = tuple(q_end_quant.tolist())
        segs0 = _tr._pvt_arrays_to_segments(np.array([dt_slots_i], dtype=np.int64), np.zeros((1, 6), dtype=np.int64), np.zeros((1, 6), dtype=np.int64), np.zeros((1, 6), dtype=np.int64), vel_scale)
        return [(0.0, *cur_t), (eff_grid_dt_s, *cur_t)], segs0
    active_axes = abs_step_span > 0
    plan_rates = rate_limits * 0.992
    v_lim_deg = np.where(active_axes, np.minimum(vm_a, plan_rates / sc_a), vm_a)
    a_lim_deg = np.where(active_axes, np.minimum(am_a, accel_limits / sc_a), am_a)
    d_steps_cont = np.maximum(delta * sc_a, abs_step_span.astype(np.float64))
    min_dur = max(2.0 * eff_grid_dt_s, 0.040 if (adaptive_coalesce and not enable_zvd) else 0.020)
    t_deg, ramp_deg = _adaptive_scurve_min_dur_and_ramp(delta, v_lim_deg, a_lim_deg, min_dur, active_mask=(delta > 1e-12))
    t_st, _ = _adaptive_scurve_min_dur_and_ramp(d_steps_cont, plan_rates, accel_limits, min_dur, active_mask=active_axes)
    duration = max(min_dur, t_deg, t_st)
    delta_steps_f, q_span_deg = expected_total_steps.astype(np.float64), q_end_quant - q_start_quant
    stationary_mask, has_stationary = (expected_total_steps == 0), bool(np.any(expected_total_steps == 0))
    expected_signs_2d, rate_tol_2d, vmax_tol, amax_tol = np.sign(expected_total_steps)[None, :], (rate_limits + 1e-6)[None, :], vm_a + 1e-3, am_a + 0.1
    use_macro_grid = bool(adaptive_coalesce) and (not enable_zvd)
    target_macro_dt = 0.052
    t_final = q_final = targets_final = ds_dt_final = dt_slots_final = None
    extra_even_segs = 0
    for attempt in range(36):
        if use_macro_grid:
            n_seg = max(2, 2 * int(math.ceil(duration / target_macro_dt / 2.0))) + extra_even_segs
            if n_seg == 2 and int(abs_step_span.max()) >= 20: n_seg = 4
            dt_seg_us = max(2000, min(60000, int(round((duration * 1000000.0) / n_seg / 10.0)) * 10))
            if (n_seg * dt_seg_us) < int(round(duration * 1000000.0)) - 50:
                if dt_seg_us + 10 <= 60000: dt_seg_us = min(60000, int(math.ceil((duration * 1000000.0) / n_seg / 10.0)) * 10)
                else:
                    n_seg += 2
                    dt_seg_us = max(2000, min(60000, int(math.ceil((duration * 1000000.0) / n_seg / 10.0)) * 10))
            seg_slots = int(round(dt_seg_us / slot_us))
            dt_seg_exact = float(seg_slots) * slot_us * 1e-6
            duration = n_seg * dt_seg_exact
            dt_slots_vec = np.full(n_seg, seg_slots, dtype=np.int64)
            t_grid = np.rint(np.arange(n_seg + 1, dtype=np.float64) * dt_seg_us) * 1e-6
        else:
            n_seg = max(2, int(round(duration / eff_grid_dt_s)))
            if n_seg % 2 != 0: n_seg += 1
            if n_seg > 100000: raise ValueError('Kế hoạch chạy tay PVT vượt 100000 mẫu; chia thành hành trình nhỏ hơn')
            duration = n_seg * eff_grid_dt_s
            dt_slots_vec = np.full(n_seg, dt_slots_i, dtype=np.int64)
            t_grid = np.rint(np.arange(n_seg + 1, dtype=np.float64) * (eff_grid_dt_s * 1000000.0)) * 1e-6
        r_opt = ramp_deg(duration)
        if r_opt < 0.499 and use_macro_grid:
            dom_ax = int(np.argmax(abs_step_span))
            d_dom = float(abs_step_span[dom_ax])
            if d_dom >= float(n_seg):
                dp_c0 = d_dom / ((1.0 - r_opt) * float(n_seg))
                c_a_dom = 1.875 * d_dom / max(accel_limits[dom_ax] * duration * duration, 1e-9)
                best_r, best_dr = r_opt, 1e9
                for k_c in (int(math.floor(dp_c0)), int(math.ceil(dp_c0)), int(math.floor(dp_c0)) - 1):
                    if k_c >= 1:
                        r_cand = 1.0 - d_dom / (float(k_c) * float(n_seg))
                        if 0.06 <= r_cand <= 0.499 and c_a_dom <= r_cand * (1.0 - r_cand) + 1e-6:
                            v_c_cand = float(k_c) / (dt_slots_vec[0] * slot_us * 1e-6)
                            if v_c_cand <= rate_limits[dom_ax] * 0.996 and abs(r_cand - r_opt) < best_dr:
                                best_r, best_dr = r_cand, abs(r_cand - r_opt)
                r_opt = best_r
        ta_td = duration * r_opt
        s_ratio, ds_dt = _scurve_cruise_pos_vel_fast(t_grid, duration, ta_td, ta_td)
        q_arr = np.clip(q_start_quant[None, :] + s_ratio[:, None] * q_span_deg[None, :], q_lo_eff, q_hi_eff)
        if has_stationary: q_arr[:, stationary_mask] = q_start_quant[stationary_mask]
        q_arr[0], q_arr[-1] = q_start_quant, q_end_quant
        dt_seg_s = dt_slots_vec.astype(np.float64) * (slot_us * 1e-6)
        speed_deg = np.diff(q_arr, axis=0) / dt_seg_s[:, None]
        grow = 1.15 if attempt < 4 else 1.25
        next_dur = max(duration + eff_grid_dt_s, duration * grow)
        if bool(np.any(np.abs(speed_deg) > vmax_tol)):
            duration = next_dur
            continue
        if len(speed_deg) > 1:
            dt_mid = 0.5 * (dt_seg_s[:-1] + dt_seg_s[1:])
            if bool(np.any(np.abs(np.diff(speed_deg, axis=0) / dt_mid[:, None]) > amax_tol)):
                duration = next_dur
                continue
        targets_f = start_steps[None, :].astype(np.float64) + np.rint(s_ratio[:, None] * delta_steps_f[None, :])
        if bool(np.any(targets_f < -2147483648.0) or np.any(targets_f > 2147483647.0)): raise ValueError('STEP target outside int32')
        targets = np.clip(targets_f.astype(np.int64), lo_steps_eff[None, :], hi_steps_eff[None, :])
        targets[0], targets[-1] = start_steps, end_steps
        step_deltas = np.diff(targets, axis=0)
        if bool(np.any(np.abs(step_deltas) > 32767)):
            if use_macro_grid:
                extra_even_segs += max(2, 2 * int(math.ceil(float(np.abs(step_deltas).max()) / 30000.0)))
            else: duration = next_dur
            continue
        if bool(np.any(step_deltas * expected_signs_2d < 0)) or not np.array_equal(np.sum(step_deltas, axis=0), expected_total_steps):
            duration = next_dur
            continue
        if bool(np.any(np.abs(step_deltas / dt_seg_s[:, None]) > rate_tol_2d)):
            duration = next_dur
            continue
        t_final, q_final, targets_final, ds_dt_final, dt_slots_final = t_grid, q_arr, targets, ds_dt, dt_slots_vec
        break
    if t_final is None: raise ValueError('Không tìm được lịch chạy tay PVT trong giới hạn')
    if enable_zvd:
        eff_mode = str(zvd_mode if zvd_mode is not None else shaper_mode or 'zvd').strip().upper()
        zvd_dt_s = min(eff_grid_dt_s, 0.010)
        n_z = max(2, int(round(float(t_final[-1]) / zvd_dt_s)))
        zvd_slots_i = int(round((zvd_dt_s * 1000000.0) / slot_us))
        zvd_dt_exact = float(zvd_slots_i) * slot_us * 1e-6
        t_u = np.rint(np.arange(n_z + 1, dtype=np.float64) * (zvd_dt_exact * 1000000.0)) * 1e-6
        q_u = np.column_stack([np.interp(t_u, t_final, q_final[:, j]) for j in range(6)])
        q_u[0], q_u[-1] = q_start_quant, q_end_quant
        q_sh = _tr.apply_ei_shaper(q_u, dt=zvd_dt_exact, f_nom_hz=float(f_nom_hz), zeta=float(zeta), preserve_endpoints=True) if eff_mode == 'EI' else _tr.apply_unified_zvd_shaper(q_u, dt=zvd_dt_exact, f_nom_hz=float(f_nom_hz), zeta=float(zeta), preserve_endpoints=True, mode='ZVD')
        q_sh[0], q_sh[-1] = q_start_quant, q_end_quant
        t_sh = np.rint(np.arange(len(q_sh), dtype=np.float64) * (zvd_dt_exact * 1000000.0)) * 1e-6
        pts_arr = np.column_stack((t_sh, q_sh))
        pvt_segs = _tr.to_pvt_segments(pts_arr, sc_a, dt_s=zvd_dt_exact, max_rate=rate_limits, slot_us=slot_us, vel_scale=vel_scale, rest_endpoints=True, adaptive_coalesce=bool(adaptive_coalesce))
        return list(zip(pts_arr[:, 0].tolist(), *pts_arr[:, 1:].T.tolist())), pvt_segs
    dp_raw = np.diff(targets_final, axis=0)
    nz_segs = np.any(dp_raw != 0, axis=1)
    if len(dp_raw) >= 2 and not bool(nz_segs.all()):
        nz_idx = np.flatnonzero(nz_segs)
        if len(nz_idx) > 0:
            i0, i1 = int(nz_idx[0]), int(nz_idx[-1]) + 1
            if i0 > 0 or i1 < len(targets_final) - 1:
                t_final = t_final[i0:i1 + 1] - t_final[i0]
                q_final, targets_final, ds_dt_final, dt_slots_final = q_final[i0:i1 + 1], targets_final[i0:i1 + 1], ds_dt_final[i0:i1 + 1], dt_slots_final[i0:i1]
    dt_seg_final_s = dt_slots_final.astype(np.float64) * (slot_us * 1e-6)
    v_nodes = ds_dt_final[:, None] * delta_steps_f[None, :]
    v_nodes[0], v_nodes[-1] = 0.0, 0.0
    v_nodes = np.clip(v_nodes, -rate_limits[None, :], rate_limits[None, :])
    targets_final = _relax_manual_pvt_targets(targets_final, q_final * sc_a[None, :], v_nodes, dt_seg_final_s, lo_steps_eff, hi_steps_eff, rate_limits, expected_signs_2d)
    dp = np.diff(targets_final, axis=0)
    v_avg = dp.astype(np.float64) / dt_seg_final_s[:, None]
    zdp = (dp == 0)
    z_node = np.zeros((len(dp) + 1, 6), dtype=bool)
    z_node[0] = z_node[-1] = True
    z_node[:-1] |= zdp
    z_node[1:] |= zdp
    v_nodes = np.where(z_node, 0.0, v_nodes)
    cap_w = np.minimum(32000.0, np.floor(rate_limits * ws + 1e-9))[None, :]
    cap_r = np.floor(cap_w / ws + 1e-9)
    lim_2d = rate_limits[None, :]
    lim_safe = np.maximum(1.0, lim_2d * 0.996 - 8.0)
    # C1 node-scale shrink (both continuous and wire-quantized ws=0.16) so seam == 0 and bad_q never fires!
    for _ in range(8):
        v_n_r = np.clip(np.rint(v_nodes * vel_scale), -cap_r, cap_r).astype(np.int64)
        v_n_r = np.where(z_node, 0, v_n_r)
        v0_raw, v1_raw = v_n_r[:-1].copy(), v_n_r[1:].copy()
        v0_wire = np.clip(np.rint(v0_raw * ws), -cap_w, cap_w).astype(np.int64)
        v1_wire = np.clip(np.rint(v1_raw * ws), -cap_w, cap_w).astype(np.int64)
        v0_chk, v1_chk = v0_wire.astype(np.float64) / ws, v1_wire.astype(np.float64) / ws
        v0_f, v1_f = v0_raw.astype(np.float64), v1_raw.astype(np.float64)
        _, _, in_q, vs_q, bad_ext_q = _tr._hermite_v_extrema_mask(v0_chk, v1_chk, v_avg, dp, lim_2d)
        _, _, in_r, vs_r, bad_ext_r = _tr._hermite_v_extrema_mask(v0_f, v1_f, v_avg, dp, lim_2d)
        bad_q = (((dp == 0) & ((v0_wire != 0) | (v1_wire != 0) | (v0_raw != 0) | (v1_raw != 0))) | ((dp > 0) & ((v0_wire < 0) | (v1_wire < 0) | (v0_raw < 0) | (v1_raw < 0))) | ((dp < 0) & ((v0_wire > 0) | (v1_wire > 0) | (v0_raw > 0) | (v1_raw > 0))) | (np.abs(v0_chk) > lim_2d) | (np.abs(v1_chk) > lim_2d) | (np.abs(v0_f) > lim_2d) | (np.abs(v1_f) > lim_2d) | (np.abs(v_avg) > lim_2d) | bad_ext_q | bad_ext_r)
        if not bool(np.any(bad_q)): break
        exc_seg = (in_q & (np.abs(vs_q) > lim_2d)) | (in_r & (np.abs(vs_r) > lim_2d))
        rev_seg = bad_q & (~exc_seg)
        if bool(np.any(rev_seg)):
            rad_q = np.hypot(v0_f, v1_f)
            gam_fc = np.where(rev_seg & (rad_q > 1e-6), np.clip((2.80 * np.abs(v_avg)) / np.maximum(rad_q, 1e-6), 0.0, 0.90), 1.0)
            nsc = np.ones_like(v_nodes)
            np.minimum(nsc[:-1], gam_fc, out=nsc[:-1])
            np.minimum(nsc[1:], gam_fc, out=nsc[1:])
            v_nodes = np.where(z_node, 0.0, v_nodes * nsc)
        if bool(np.any(exc_seg)):
            # Excess peak (|v_star| > lim): pull endpoint nodes TOWARD v_avg (not toward 0!) to flatten bulge
            va_n = np.zeros_like(v_nodes)
            va_cnt = np.zeros_like(v_nodes)
            va_n[:-1] += np.where(exc_seg, v_avg, 0.0); va_cnt[:-1] += exc_seg.astype(np.float64)
            va_n[1:] += np.where(exc_seg, v_avg, 0.0); va_cnt[1:] += exc_seg.astype(np.float64)
            has_e = (va_cnt > 0.0) & (~z_node)
            va_tgt = np.where(has_e, va_n / np.maximum(va_cnt, 1.0), v_nodes)
            v_nodes = np.where(has_e, 0.5 * v_nodes + 0.5 * va_tgt, v_nodes)
    if bool(np.any(bad_q)):
        avg_fix_raw = np.clip(np.rint(v_avg * vel_scale), -cap_r, cap_r).astype(np.int64)
        v0_raw = np.where(zdp, 0, np.where(bad_q, avg_fix_raw, v0_raw))
        v1_raw = np.where(zdp, 0, np.where(bad_q, avg_fix_raw, v1_raw))
    pvt_segs = _tr._pvt_arrays_to_segments(dt_slots_final, dp, v0_raw, v1_raw, vel_scale)
    points = list(zip(t_final.tolist(), *q_final.T.tolist()))
    return points, pvt_segs
def plan_manual(current, target, scales=None, vmax=(30.0, 30.0, 30.0, 45.0, 45.0, 60.0), amax=(120.0, 120.0, 120.0, 180.0, 180.0, 240.0), *, motor_rate_steps=50000, motor_accel_steps=20000, pulses_per_rev=None, motor_ppr=None, allow_above_hardware=False, fine_pvt_grid=False, clamp_to_hardware: bool = True, allow_recovery_from_oob: bool = False):
    """Plan bounded 6-axis manual motion on a 20 ms grid with micro-jog safety and 0 pulse drift."""
    _q_min_arr, _q_max_arr, _q_min_tol, _q_max_tol = _get_manual_limit_arrays()
    if scales is None: scales = step_scales(motor_ppr if motor_ppr is not None else pulses_per_rev)
    _m6 = 'Chạy tay cần 6 giá trị hữu hạn cho mỗi tham số'
    current, target, scales = (_as_vec6(v, _m6) for v in (current, target, scales))
    vmax, amax = (_as_vec6(v, _m6, allow_scalar=True) for v in (vmax, amax))
    if np.any(scales <= 0.0): raise ValueError('Tỉ số STEP/độ chạy tay phải dương cho cả 6 trục')
    if len(bad_va := np.flatnonzero((vmax <= 0.0) | (vmax > 720.0) | (amax <= 0.0) | (amax > 2000.0))): raise ValueError(f"V/A chạy tay ngoài giới hạn (Trục {', '.join(str(int(a) + 1) for a in bad_va)})")
    oob_cur_mask = (current < _q_min_tol) | (current > _q_max_tol)
    if len(bad_q := np.flatnonzero((target < _q_min_tol) | (target > _q_max_tol) | (False if allow_recovery_from_oob else oob_cur_mask))): raise ValueError(f"Vị trí chạy tay vượt giới hạn mô hình kế thừa (Trục {', '.join(str(int(a) + 1) for a in bad_q)})")
    oob_rec_mask = oob_cur_mask if allow_recovery_from_oob else np.zeros(6, dtype=bool)
    current, target = np.where(oob_rec_mask, current, np.clip(current, _q_min_arr, _q_max_arr)), np.clip(target, _q_min_arr, _q_max_arr)
    delta = np.abs(target - current)
    max_delta = float(delta.max())
    lo_steps, hi_steps = np.ceil(_q_min_arr * scales - 1e-9).astype(np.int64), np.floor(_q_max_arr * scales + 1e-9).astype(np.int64)
    raw_start_steps = np.rint(current * scales).astype(np.int64)
    start_steps = np.where(oob_rec_mask, raw_start_steps, np.clip(raw_start_steps, lo_steps, hi_steps))
    end_steps = np.clip(np.rint(target * scales).astype(np.int64), lo_steps, hi_steps)
    lo_steps_eff, hi_steps_eff = np.minimum(lo_steps, start_steps), np.maximum(hi_steps, start_steps)
    expected_total_steps = end_steps - start_steps
    abs_step_span = np.abs(expected_total_steps)
    if 0.0 < max_delta < MICRO_JOG_MIN_DO and int(abs_step_span.max()) == 0:
        if not (max_delta <= 1e-6 or (not np.any(np.abs(current * scales - start_steps) > 1e-9) and not np.any(np.abs(target * scales - end_steps) > 1e-9))): raise ValueError('Đích quá gần')
    _mm = 'Giới hạn motor chạy tay phải là số dương hữu hạn'
    rate_limits, accel_limits = (_as_vec6(v, _mm, allow_scalar=True, positive=True) for v in (motor_rate_steps, motor_accel_steps))
    ppr_vec = normalize_motor_ppr(motor_ppr, name='motor_ppr chạy tay') if motor_ppr is not None else (_infer_manual_ppr_vec_from_scales(scales, MOTOR_PULSES_PER_REV) if pulses_per_rev is None else normalize_motor_ppr(pulses_per_rev, name='pulses_per_rev chạy tay'))
    ppr_arr = np.asarray(ppr_vec, dtype=np.float64)
    inv_ppr_arr = 1.0 / ppr_arr
    hw_max_rate, hw_max_accel = (200000.0, 200000.0) if allow_above_hardware else (float(FIRMWARE_MAX_STEP_HZ), float(FIRMWARE_MAX_ACCEL_HZ_S))
    bad_rate_cap, bad_acc_cap = np.flatnonzero(rate_limits > hw_max_rate), np.flatnonzero(accel_limits > hw_max_accel)
    if len(bad_rate_cap) or len(bad_acc_cap):
        if clamp_to_hardware:
            import warnings
            rate_limits, accel_limits = np.minimum(rate_limits, hw_max_rate), np.minimum(accel_limits, hw_max_accel)
            warnings.warn(f'plan_manual: giới hạn motor vượt trần ({hw_max_rate:.0f} STEP/s, {hw_max_accel:.0f} STEP/s²), đã kẹp về trần an toàn (truyền clamp_to_hardware=False để báo lỗi cứng).', RuntimeWarning, stacklevel=2)
        else:
            b_idx, b_arr, b_cap, k_vi, u_rps, u_st = (int(bad_rate_cap[0]), rate_limits, hw_max_rate, 'vận tốc', 'vòng/s', 'STEP/s') if len(bad_rate_cap) else (int(bad_acc_cap[0]), accel_limits, hw_max_accel, 'gia tốc', 'vòng/s²', 'STEP/s²')
            _raise_hw_cap_error(b_idx, float(b_arr[b_idx]), b_cap, float(ppr_arr[b_idx]), float(inv_ppr_arr[b_idx]), allow_above_hardware, k_vi, u_rps, u_st)
    q_start_raw = start_steps.astype(np.float64) / scales
    q_start_quant = np.where(oob_rec_mask, q_start_raw, np.clip(q_start_raw, _q_min_arr, _q_max_arr))
    q_end_quant = np.clip(end_steps.astype(np.float64) / scales, _q_min_arr, _q_max_arr)
    q_lo_eff, q_hi_eff, use_fine_pvt = np.minimum(_q_min_arr, q_start_quant), np.maximum(_q_max_arr, q_start_quant), bool(fine_pvt_grid)
    if max_delta == 0.0 or int(abs_step_span.max()) == 0:
        cur_t, end_s = tuple(q_end_quant.tolist()), tuple(end_steps.tolist())
        return ([(0.0, *cur_t), (0.01 if use_fine_pvt else _DT_GRID_S, *cur_t)], [(10000 if use_fine_pvt else _INTERVAL_US, end_s)])
    step_active_mask = abs_step_span >= 1
    peak_req_rate = float(np.where(step_active_mask, scales * vmax, 0.0).max())
    min_active_rate_lim = float(rate_limits[step_active_mask].min()) if np.any(step_active_mask) else 50000.0
    if use_fine_pvt:
        interval_us = min(60000, max(10000, int(math.ceil(1000000.0 / max(min_active_rate_lim, 1e-9) / 10.0)) * 10)) if min_active_rate_lim < 100.0 - 1e-9 else 10000
        dt_grid = interval_us * 1e-6
    elif peak_req_rate <= 45.0: dt_grid, interval_us = 0.06, 60000
    elif min_active_rate_lim >= 2000.0 and peak_req_rate >= 2000.0: dt_grid, interval_us = 0.005, 5000
    elif min_active_rate_lim >= 400.0 and peak_req_rate >= 400.0: dt_grid, interval_us = 0.01, 10000
    else: dt_grid, interval_us = _DT_GRID_S, _INTERVAL_US
    min_rate_for_grid = 1000000.0 / 60000.0
    if len(low_rate := np.flatnonzero(step_active_mask & (rate_limits < min_rate_for_grid - 1e-9))): raise ValueError(f"Trục {', '.join(str(int(a) + 1) for a in low_rate)}: giới hạn motor quá thấp cho lưới chạy tay 60 ms: một STEP/đoạn cần ít nhất {min_rate_for_grid:.0f} STEP/s")
    d_steps_cont = np.maximum(delta * scales, abs_step_span.astype(np.float64))
    _grid_bounds = lambda dg, iu: _eval_manual_grid_bounds(dg, iu, delta, d_steps_cont, abs_step_span, scales, vmax, amax, rate_limits, accel_limits)
    inv_dt, allowance_tol, v_lim_deg, a_lim_deg, duration, ramp_deg = _grid_bounds(dt_grid, interval_us)
    rate_tol, vmax_tol, amax_tol = rate_limits + 1e-9, vmax + 0.001, amax + 0.1
    mid_q_2d, half_delta_2d = (0.5 * (q_start_quant + q_end_quant))[None, :], (0.5 * (q_end_quant - q_start_quant))[None, :]
    stationary_mask, expected_signs_2d = expected_total_steps == 0, np.sign(expected_total_steps)[None, :]
    scales_2d, rate_tol_2d, allowance_tol_2d, has_stationary = scales[None, :], rate_tol[None, :], allowance_tol[None, :], bool(np.any(stationary_mask))
    for attempt in range(36):
        steps = max(2, round(duration * inv_dt))
        if steps > 100000: raise ValueError('Kế hoạch chạy tay vượt 100000 mẫu; chia thành hành trình nhỏ hơn')
        duration = steps * dt_grid
        t = np.arange(steps + 1, dtype=np.float64) * dt_grid
        ratio = _scurve_cruise_u(t / duration, ramp_frac=ramp_deg(duration))
        q = np.clip(np.multiply((ratio - ratio[::-1])[:, None], half_delta_2d) + mid_q_2d, q_lo_eff, q_hi_eff)
        if has_stationary: q[:, stationary_mask] = q_start_quant[stationary_mask]
        q[0], q[-1] = q_start_quant, q_end_quant
        speed = np.diff(q, axis=0) * inv_dt
        next_dur = max((steps + 1) * dt_grid, duration * (1.15 if attempt < 4 else 1.25))
        if np.any(np.abs(speed) > vmax_tol) or np.any(np.abs(np.diff(speed, axis=0) * inv_dt) > amax_tol):
            duration = next_dur
            continue
        targets_f = np.rint(q * scales_2d)
        if np.any(targets_f < -2147483648.0) or np.any(targets_f > 2147483647.0): raise ValueError('STEP target outside int32')
        targets = np.clip(targets_f.astype(np.int64), lo_steps_eff[None, :], hi_steps_eff[None, :])
        targets[0], targets[-1] = start_steps, end_steps
        step_deltas = np.diff(targets, axis=0)
        step_rates = step_deltas * inv_dt
        need_sub50_coalesce = bool(min_active_rate_lim < inv_dt - 1e-9 and steps > 2 and interval_us < 60000)
        fast_mask = (rate_limits >= inv_dt - 1e-9) if need_sub50_coalesce else None
        step_ok = (_check_manual_step_limits(step_rates, rate_tol_2d, allowance_tol, allowance_tol, allowance_tol_2d) if fast_mask is None else (not np.any(fast_mask) or _check_manual_step_limits(step_rates[:, fast_mask], rate_tol_2d[:, fast_mask], allowance_tol[fast_mask], allowance_tol[fast_mask], allowance_tol_2d[:, fast_mask],)))
        if (not step_ok) or np.any(step_deltas * expected_signs_2d < 0) or not np.array_equal(np.sum(step_deltas, axis=0), expected_total_steps):
            duration = next_dur
            continue
        nz_segs = np.any(step_deltas != 0, axis=1)
        has_zero_seg = not bool(nz_segs.all())
        if steps >= 2 and (has_zero_seg or need_sub50_coalesce):
            nz_idx = np.flatnonzero(nz_segs)
            if len(nz_idx) == 0:
                duration = next_dur
                continue
            i0, i1 = int(nz_idx[0]), int(nz_idx[-1]) + 1
            q_tr, targ_tr = q[i0:i1 + 1], targets[i0:i1 + 1]
            n_tr = len(targ_tr) - 1
            sub50_axes = np.flatnonzero(step_active_mask & (rate_limits < inv_dt - 1e-9)) if need_sub50_coalesce else ()
            keep, us_list, acc_us, last_t = [0], [], 0, targ_tr[0]
            for idx_s in range(1, n_tr + 1):
                dt_cand, d_cand = acc_us + interval_us, np.abs(targ_tr[idx_s] - last_t)
                if int(d_cand.max()) == 0:
                    acc_us = min(60000 - interval_us, dt_cand)
                    continue
                if idx_s < n_tr and dt_cand < 60000 and need_sub50_coalesce and len(sub50_axes):
                    if bool(np.any(d_cand[sub50_axes] * (1000000.0 / dt_cand) > rate_tol[sub50_axes]) or (len(keep) >= 2 and acc_us == 0 and np.any(np.abs(targ_tr[min(n_tr, idx_s + 1)] - targ_tr[idx_s])[sub50_axes] * inv_dt > rate_tol[sub50_axes]))):
                        acc_us = dt_cand
                        continue
                us_seg = max(2000, min(60000, (int(dt_cand) // 10) * 10))
                keep.append(idx_s)
                us_list.append(us_seg)
                acc_us, last_t = 0, targ_tr[idx_s]
            if len(keep) >= 2 and len(us_list) == len(keep) - 1:
                q_m, targ_m = q_tr[keep], targ_tr[keep]
                us_m = np.asarray(us_list, dtype=np.int64)
                if len(us_m) >= 3 and (not need_sub50_coalesce) and int(us_m.min()) != int(us_m.max()):
                    us_smooth = us_m.copy()
                    for _ in range(12):
                        changed_us = False
                        for k_u in range(1, len(us_smooth)):
                            u_a, u_b = int(us_smooth[k_u - 1]), int(us_smooth[k_u])
                            if max(u_a, u_b) > 1.35 * min(u_a, u_b):
                                u_h1 = ((u_a + u_b) // 2 // 10) * 10
                                u_h2 = u_a + u_b - u_h1
                                if 2000 <= u_h1 <= 60000 and 2000 <= u_h2 <= 60000:
                                    lo_u, hi_u = (u_h1, u_h2) if u_h1 <= u_h2 else (u_h2, u_h1)
                                    us_smooth[k_u - 1], us_smooth[k_u] = (lo_u, hi_u) if u_a < u_b else (hi_u, lo_u)
                                    changed_us = True
                        if not changed_us: break
                    if _check_var_dt_step_limits(targ_m, us_smooth, accel_limits, rate_tol_2d): us_m = us_smooth
                t_m = np.empty(len(keep), dtype=np.float64)
                t_m[0] = 0.0
                t_m[1:] = np.cumsum(us_m, dtype=np.float64) * 1e-6
                if bool((us_m >= 2000).all() and (us_m <= 60000).all() and (us_m % 10 == 0).all()) and bool(np.any(np.diff(targ_m, axis=0) != 0, axis=1).all()) and np.array_equal(targ_m[-1] - targ_m[0], expected_total_steps) and _check_var_dt_step_limits(targ_m, us_m, accel_limits, rate_tol_2d):
                    return _pack_manual_out(t_m, q_m, targ_m, (int(u) for u in us_m.tolist()))
            if not need_sub50_coalesce:
                duration = next_dur
                continue
        if need_sub50_coalesce:
            if (not use_fine_pvt) and interval_us < 60000:
                dt_grid, interval_us = 0.06, 60000
                inv_dt, allowance_tol, v_lim_deg, a_lim_deg, duration, ramp_deg = _grid_bounds(dt_grid, interval_us)
                allowance_tol_2d = allowance_tol[None, :]
            else: duration = next_dur
            continue
        return _pack_manual_out(t, q, targets, _repeat(interval_us, steps))
    raise ValueError('Không tìm được lịch chạy tay trong giới hạn')
