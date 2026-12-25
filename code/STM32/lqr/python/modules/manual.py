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
