# v359
"""Bounded manual-motion planning, called by a worker without Tk access."""
import math
from itertools import repeat as _repeat
from .thong_so_robot import (
    Q_MIN_DO,
    Q_MAX_DO,
    Q_HOME_DO,
    MICRO_JOG_MIN_DO,
    MANUAL_GRID_DT_S,
    MANUAL_GRID_US,
    FIRMWARE_MAX_STEP_HZ,
    FIRMWARE_MAX_ACCEL_HZ_S,
    GEAR_RATIOS as _MAN_GEAR_RATIOS,
    MOTOR_PULSES_PER_REV,
    STEP_LIMIT_HZ,
    normalize_motor_ppr,
    step_scales,
)


class _LazyNumpy:
    def __getattr__(self, item):
        import numpy as _np
        globals()["np"] = _np
        return getattr(_np, item)


np = _LazyNumpy()
_Q_MIN_ARR = None
_Q_MAX_ARR = None
_Q_MIN_TOL_ARR = None
_Q_MAX_TOL_ARR = None
_DT_GRID_S = float(MANUAL_GRID_DT_S)
_INTERVAL_US = int(MANUAL_GRID_US)
_INV_DT_GRID = 1000000.0 / _INTERVAL_US
_ALLOWANCE_SCALE = _INTERVAL_US / 1000000.0
_INV_PULSES_PER_REV = 1.0 / float(MOTOR_PULSES_PER_REV)
_RAW_REJECT_TYPES = (bool, str, bytes)
_SIX_TUPLE = (6,)
_INV_09 = 1.0 / 0.9
_INV_009 = 1.0 / 0.09
_INV_089 = 1.0 / 0.89
_INV_0088 = 1.0 / 0.088


def _get_manual_limit_arrays():
    global _Q_MIN_ARR, _Q_MAX_ARR, _Q_MIN_TOL_ARR, _Q_MAX_TOL_ARR
    if _Q_MIN_ARR is None:
        _Q_MIN_ARR = np.asarray(Q_MIN_DO, dtype=np.float64)
        _Q_MAX_ARR = np.asarray(Q_MAX_DO, dtype=np.float64)
        _Q_MIN_ARR.setflags(write=False)
        _Q_MAX_ARR.setflags(write=False)
        _Q_MIN_TOL_ARR = _Q_MIN_ARR - 1e-12
        _Q_MAX_TOL_ARR = _Q_MAX_ARR + 1e-12
        _Q_MIN_TOL_ARR.setflags(write=False)
        _Q_MAX_TOL_ARR.setflags(write=False)
    return _Q_MIN_ARR, _Q_MAX_ARR, _Q_MIN_TOL_ARR, _Q_MAX_TOL_ARR


def __getattr__(name):
    if name in ("_Q_MIN_ARR", "_Q_MAX_ARR", "_Q_MIN_TOL_ARR", "_Q_MAX_TOL_ARR"):
        _get_manual_limit_arrays()
        return globals()[name]
    if name == "to_segments":
        from .trajectory import to_segments
        return to_segments
    if name == "hinh_thang":
        from .trajectory_legacy import hinh_thang
        return hinh_thang
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def _scurve_cruise_pos_vel_fast(t, duration, ta, td=None, _max=max, _min=min, _float=float, _len=len, _isinstance=isinstance):
    """Normalized C2 S-Curve position s(t) in [0, 1] and exact analytical derivative ds/dt (1/s)."""
    _asarray, _f64, _where, _clip, _ones_like, _zeros_like = np.asarray, np.float64, np.where, np.clip, np.ones_like, np.zeros_like
    dur = _float(duration)
    t_arr = t if _isinstance(t, np.ndarray) and t.dtype == _f64 else _asarray(t, dtype=_f64)
    if dur <= 0.0:
        s = _ones_like(t_arr, dtype=_f64)
        if s.ndim >= 1 and _len(s) >= 2:
            s[0] = 0.0
        return s, _zeros_like(t_arr, dtype=_f64)
    t_clip = _clip(t_arr, 0.0, dur)
    ta_in = _float(ta)
    td_in = ta_in if td is None else _float(td)
    ta_c = _max(0.0, _min(ta_in, 0.5 * dur))
    td_c = _max(0.0, _min(td_in, 0.5 * dur))
    out_mask = (t_arr <= 0.0) | (t_arr >= dur)
    if ta_c >= 0.499999 * dur and td_c >= 0.499999 * dur:
        u = t_clip / dur
        s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
        _clip(s, 0.0, 1.0, out=s)
        one_m_u = 1.0 - u
        ds_dt = (30.0 / dur) * (u * u) * (one_m_u * one_m_u)
        if out_mask.ndim >= 1:
            ds_dt[out_mask] = 0.0
        elif bool(out_mask):
            ds_dt = _zeros_like(t_arr, dtype=_f64)
        if s.ndim >= 1 and _len(s) >= 2:
            if t_clip[0] <= 0.0:
                s[0] = 0.0
            if t_clip[-1] >= dur:
                s[-1] = 1.0
        return s, ds_dt
    denom = _max(dur - 0.5 * (ta_c + td_c), 1e-300)
    vm = 1.0 / denom
    inv_ta = 1.0 / _max(ta_c, 1e-300)
    inv_td = 1.0 / _max(td_c, 1e-300)
    xi_a = _clip(t_clip * inv_ta, 0.0, 1.0)
    xi_d = _clip((dur - t_clip) * inv_td, 0.0, 1.0)
    s_acc = (vm * ta_c) * (xi_a * xi_a * xi_a * xi_a) * (2.5 + xi_a * (-3.0 + xi_a))
    s_cru = vm * (t_clip - 0.5 * ta_c)
    s_dec = 1.0 - (vm * td_c) * (xi_d * xi_d * xi_d * xi_d) * (2.5 + xi_d * (-3.0 + xi_d))
    s = _where(
        t_clip < ta_c,
        s_acc,
        _where(
            t_clip <= dur - td_c,
            s_cru,
            s_dec,
        ),
    )
    _clip(s, 0.0, 1.0, out=s)
    v_acc = vm * (xi_a * xi_a * xi_a) * (10.0 + xi_a * (-15.0 + 6.0 * xi_a))
    v_dec = vm * (xi_d * xi_d * xi_d) * (10.0 + xi_d * (-15.0 + 6.0 * xi_d))
    ds_dt = _where(
        t_clip < ta_c,
        v_acc,
        _where(
            t_clip <= dur - td_c,
            vm,
            v_dec,
        ),
    )
    zero_lo = (t_arr < 0.0) | ((t_arr == 0.0) & (ta_c > 0.0))
    zero_hi = (t_arr > dur) | ((t_arr == dur) & (td_c > 0.0))
    if ds_dt.ndim >= 1:
        ds_dt[zero_lo | zero_hi] = 0.0
    elif bool(zero_lo | zero_hi):
        ds_dt = _zeros_like(t_arr, dtype=_f64)
    if s.ndim >= 1 and _len(s) >= 2:
        if t_clip[0] <= 0.0:
            s[0] = 0.0
        if t_clip[-1] >= dur:
            s[-1] = 1.0
    return s, ds_dt


def _scurve_cruise_ratio_fast(t, duration, ta, td=None, _max=max, _min=min, _float=float, _len=len, _isinstance=isinstance):
    """Normalized C2 S-Curve cruise s(t) in [0, 1] with exact synchronized endpoints s(0)=0, s(T)=1 and v(0)=a(0)=v(T)=a(T)=0."""
    return _scurve_cruise_pos_vel_fast(t, duration, ta, td=td, _max=_max, _min=_min, _float=_float, _len=_len, _isinstance=_isinstance)[0]


_trapezoid_ratio_fast = _scurve_cruise_ratio_fast


def _infer_manual_ppr_vec_from_scales(scales, fallback_ppr=MOTOR_PULSES_PER_REV):
    """Suy ra bộ 6 giá trị PPR STEP của Driver từ mảng 6 hệ số STEP/độ."""
    fb_tup = normalize_motor_ppr(fallback_ppr, name='fallback_ppr')
    try:
        vals = [float(x) for x in scales]
    except (TypeError, ValueError):
        return fb_tup
    if len(vals) != 6 or any((not math.isfinite(x)) or x <= 0.0 for x in vals):
        return fb_tup
    return tuple(round(v * 360.0 / float(gr), 6) for v, gr in zip(vals, _MAN_GEAR_RATIOS))


def _infer_manual_ppr_from_scales(scales, fallback_ppr=MOTOR_PULSES_PER_REV):
    """Suy ra PPR STEP vô hướng của Driver HBS57 từ mảng 6 hệ số STEP/độ (hỗ trợ 400..6400 PPR)."""
    pprs = sorted(_infer_manual_ppr_vec_from_scales(scales, fallback_ppr))
    med = pprs[2]
    if max(abs(p - med) for p in pprs) <= max(1e-3, 1e-3 * med):
        return float(round(med, 6))
    fb = normalize_motor_ppr(fallback_ppr, name='fallback_ppr')
    return float(fb[0])


def plan_manual(current, target, scales=None, vmax=(30.0, 30.0, 30.0, 45.0, 45.0, 60.0), amax=(120.0, 120.0, 120.0, 180.0, 180.0, 240.0), *, motor_rate_steps=50000, motor_accel_steps=20000, pulses_per_rev=None, motor_ppr=None, allow_above_hardware=False, fine_pvt_grid=False, _trap_ratio=_scurve_cruise_ratio_fast, _len=len, _int=int, _float=float, _max=max, _min=min, _round=round, _tuple=tuple, _list=list, _zip=zip, _any_py=any, _isinstance=isinstance, _bool=bool, _range=range, _reject_types=_RAW_REJECT_TYPES, _six_tup=_SIX_TUPLE, _inv_09=_INV_09, _inv_009=_INV_009, _inv_089=_INV_089, _inv_0088=_INV_0088):
    """Plan bounded 6-axis manual motion on a 20 ms grid with micro-jog safety and 0 pulse drift."""
    _asarray, _f64, _isfinite, _flatnonzero, _broadcast_to, _clip, _abs, _rint, _int64, _maximum, _minimum, _floor, _where, _sqrt, _sign, _any, _arange, _array_equal, _diff, _multiply, _sum = (
        np.asarray, np.float64, np.isfinite, np.flatnonzero, np.broadcast_to, np.clip, np.abs, np.rint, np.int64, np.maximum, np.minimum, np.floor, np.where, np.sqrt, np.sign, np.any, np.arange, np.array_equal, np.diff, np.multiply, np.sum
    )
    _q_min_arr, _q_max_arr, _q_min_tol, _q_max_tol = _get_manual_limit_arrays()
    if scales is None:
        scales = step_scales(motor_ppr if motor_ppr is not None else pulses_per_rev)
    if _isinstance(vmax, (int, float)) and not _isinstance(vmax, _bool):
        vmax = (_float(vmax),) * 6
    if _isinstance(amax, (int, float)) and not _isinstance(amax, _bool):
        amax = (_float(amax),) * 6
    raw_inputs = (current, target, scales, vmax, amax)
    if _any_py(v is None or _isinstance(v, _reject_types) for v in raw_inputs):
        raise ValueError('Chạy tay cần 6 giá trị hữu hạn cho mỗi tham số')
    try:
        arrays = [v if _isinstance(v, np.ndarray) and v.dtype == _f64 else _asarray(v, dtype=_f64) for v in raw_inputs]
    except (TypeError, ValueError) as exc:
        raise ValueError('Chạy tay cần 6 giá trị hữu hạn cho mỗi tham số') from exc
    if _any_py(v.shape != _six_tup or not _isfinite(v).all() for v in arrays):
        raise ValueError('Chạy tay cần 6 giá trị hữu hạn cho mỗi tham số')
    current, target, scales, vmax, amax = arrays
    if _any(scales <= 0.0):
        raise ValueError('Tỉ số STEP/độ chạy tay phải dương cho cả 6 trục')
    bad_va = _flatnonzero((vmax <= 0.0) | (vmax > 720.0) | (amax <= 0.0) | (amax > 2000.0))
    if _len(bad_va):
        axes_va = ', '.join(str(_int(a) + 1) for a in bad_va)
        raise ValueError(f'V/A chạy tay ngoài giới hạn (Trục {axes_va})')
    bad_q = _flatnonzero((target < _q_min_tol) | (target > _q_max_tol) | (current < _q_min_tol) | (current > _q_max_tol))
    if _len(bad_q):
        axes_q = ', '.join(str(_int(a) + 1) for a in bad_q)
        raise ValueError(f'Vị trí chạy tay vượt giới hạn mô hình kế thừa (Trục {axes_q})')
    current = _clip(current, _q_min_arr, _q_max_arr)
    target = _clip(target, _q_min_arr, _q_max_arr)
    delta_vec = target - current
    delta = _abs(delta_vec)
    max_delta = _float(delta.max())
    start_steps = _rint(current * scales).astype(_int64)
    end_steps = _rint(target * scales).astype(_int64)
    expected_total_steps = end_steps - start_steps
    abs_step_span = _abs(expected_total_steps)
    if 0.0 < max_delta < MICRO_JOG_MIN_DO and _int(abs_step_span.max()) == 0:
        if not (
            max_delta <= 1e-6
            or (
                not _any(_abs(current * scales - start_steps) > 1e-9)
                and not _any(_abs(target * scales - end_steps) > 1e-9)
            )
        ):
            raise ValueError('Đích quá gần')
    if motor_rate_steps is None or motor_accel_steps is None or _isinstance(motor_rate_steps, _bool) or _isinstance(motor_accel_steps, _bool):
        raise ValueError('Giới hạn motor chạy tay phải là số dương hữu hạn')
    try:
        r_arr = motor_rate_steps if _isinstance(motor_rate_steps, np.ndarray) and motor_rate_steps.dtype == _f64 else _asarray(motor_rate_steps, dtype=_f64)
        a_arr = motor_accel_steps if _isinstance(motor_accel_steps, np.ndarray) and motor_accel_steps.dtype == _f64 else _asarray(motor_accel_steps, dtype=_f64)
        rate_limits = r_arr if r_arr.shape == _six_tup else _broadcast_to(r_arr, _six_tup)
        accel_limits = a_arr if a_arr.shape == _six_tup else _broadcast_to(a_arr, _six_tup)
    except (TypeError, ValueError) as exc:
        raise ValueError('Giới hạn motor chạy tay phải là số dương hữu hạn') from exc
    if not (_isfinite(rate_limits).all() and _isfinite(accel_limits).all()) or _any(rate_limits <= 0.0) or _any(accel_limits <= 0.0):
        raise ValueError('Giới hạn motor chạy tay phải hữu hạn')
    if motor_ppr is not None:
        ppr_vec = normalize_motor_ppr(motor_ppr, name='motor_ppr chạy tay')
    elif pulses_per_rev is None:
        ppr_vec = _infer_manual_ppr_vec_from_scales(scales, MOTOR_PULSES_PER_REV)
    else:
        ppr_vec = normalize_motor_ppr(pulses_per_rev, name='pulses_per_rev chạy tay')
    ppr_arr = _asarray(ppr_vec, dtype=_f64)
    inv_ppr_arr = 1.0 / ppr_arr
    if allow_above_hardware:
        hw_max_rate = 200000.0
        hw_max_accel = 200000.0
    else:
        hw_max_rate = _float(FIRMWARE_MAX_STEP_HZ)
        hw_max_accel = _float(FIRMWARE_MAX_ACCEL_HZ_S)
    if motor_ppr is not None or _float(ppr_arr.max()) > 400.0 + 1e-6:
        rate_limits = _minimum(rate_limits, hw_max_rate)
        accel_limits = _minimum(accel_limits, hw_max_accel)
    bad_rate_cap = _flatnonzero(rate_limits > hw_max_rate)
    if _len(bad_rate_cap):
        ax_r = _int(bad_rate_cap[0])
        val_r = _float(rate_limits[ax_r])
        p_r = _float(ppr_arr[ax_r])
        ip_r = _float(inv_ppr_arr[ax_r])
        desc_r = f'trần PVT {p_r:g} PPR ({hw_max_rate * ip_r:.6g} vòng/s, {hw_max_rate:.0f} STEP/s)' if allow_above_hardware else f'trần firmware {hw_max_rate * ip_r:.6g} vòng/s ({hw_max_rate:.0f} STEP/s)'
        raise ValueError(f'Trục {ax_r + 1}: giới hạn vận tốc nhập {val_r * ip_r:.6g} vòng/s ({val_r:.6g} STEP/s) vượt {desc_r} (Firmware v31 limits); không lập lịch hoặc gửi quỹ đạo. Trần này là giới hạn phần mềm, chưa phải giới hạn driver đã đo.')
    bad_acc_cap = _flatnonzero(accel_limits > hw_max_accel)
    if _len(bad_acc_cap):
        ax_a = _int(bad_acc_cap[0])
        val_a = _float(accel_limits[ax_a])
        p_a = _float(ppr_arr[ax_a])
        ip_a = _float(inv_ppr_arr[ax_a])
        desc_a = f'trần PVT {p_a:g} PPR ({hw_max_accel * ip_a:.6g} vòng/s², {hw_max_accel:.0f} STEP/s²)' if allow_above_hardware else f'trần firmware {hw_max_accel * ip_a:.6g} vòng/s² ({hw_max_accel:.0f} STEP/s²)'
        raise ValueError(f'Trục {ax_a + 1}: giới hạn gia tốc nhập {val_a * ip_a:.6g} vòng/s² ({val_a:.6g} STEP/s²) vượt {desc_a} (Firmware v31 limits); không lập lịch hoặc gửi quỹ đạo. Trần này là giới hạn phần mềm, chưa phải giới hạn driver đã đo.')
    q_start_quant = _clip(start_steps.astype(_f64) / scales, _q_min_arr, _q_max_arr)
    q_end_quant = _clip(end_steps.astype(_f64) / scales, _q_min_arr, _q_max_arr)
    use_fine_pvt = _bool(fine_pvt_grid)
    if max_delta == 0.0 or _int(abs_step_span.max()) == 0:
        cur_t = _tuple(q_end_quant.tolist())
        end_s = _tuple(end_steps.tolist())
        dt0_s = 0.01 if use_fine_pvt else _DT_GRID_S
        us0_i = 10000 if use_fine_pvt else _INTERVAL_US
        return ([(0.0, *cur_t), (dt0_s, *cur_t)], [(us0_i, end_s)])
    d_steps_scaled = delta * scales
    step_active_mask = abs_step_span >= 1
    peak_req_rate = _float(_where(step_active_mask, scales * vmax, 0.0).max())
    active_rate_mask = step_active_mask
    min_active_rate_lim = _float(rate_limits[active_rate_mask].min()) if _any(active_rate_mask) else 50000.0
    if use_fine_pvt:
        if min_active_rate_lim < 100.0 - 1e-9:
            interval_us = _min(60000, _max(10000, _int(math.ceil(1000000.0 / _max(min_active_rate_lim, 1e-9) / 10.0)) * 10))
            dt_grid = interval_us * 1e-6
        else:
            dt_grid = 0.01
            interval_us = 10000
    elif peak_req_rate <= 45.0 and _int(abs_step_span.max()) >= 1:
        dt_grid = 0.06
        interval_us = 60000
    else:
        dt_grid = _DT_GRID_S
        interval_us = _INTERVAL_US
    inv_dt = 1000000.0 / interval_us
    allowance_scale = interval_us / 1000000.0
    min_rate_for_grid = 1000000.0 / 60000.0
    low_rate = _flatnonzero(active_rate_mask & (rate_limits < min_rate_for_grid - 1e-9))
    if _len(low_rate):
        axes_lr = ', '.join(str(_int(a) + 1) for a in low_rate)
        raise ValueError(f'Trục {axes_lr}: giới hạn motor quá thấp cho lưới chạy tay 60 ms: một STEP/đoạn cần ít nhất {min_rate_for_grid:.0f} STEP/s')

    allowance = accel_limits * allowance_scale + inv_dt
    allowance_tol = allowance + 1e-9
    rate_tol = rate_limits + 1e-9
    vmax_tol = vmax + 0.001
    amax_tol = amax + 0.1
    min_dur = 2.0 * dt_grid
    d_steps_cont = _maximum(d_steps_scaled, abs_step_span.astype(_f64))
    max_d1_steps = _floor(rate_limits * dt_grid + 1e-9)
    max_d2_steps = _floor(allowance + 1e-9)
    eff_d1 = _maximum(0.25, max_d1_steps - 0.02)
    eff_d2 = _maximum(0.18, max_d2_steps - 1.02)
    active_axes = abs_step_span > 0
    v_lim_deg = _where(active_axes, _minimum(vmax, eff_d1 / (dt_grid * scales)), vmax)
    a_lim_deg = _where(active_axes, _minimum(amax, eff_d2 / (dt_grid * dt_grid * scales)), amax)
    nz_deg = delta > 1e-12
    if _any(nz_deg):
        d_nz = delta[nz_deg]
        v_nz = v_lim_deg[nz_deg]
        a_nz = a_lim_deg[nz_deg]
        t_q_deg = float(_maximum(1.875 * d_nz / v_nz, _sqrt(5.7735026919 * d_nz / a_nz)).max())
        t_acc_v = 1.875 * (v_nz / a_nz)
        t_c_deg = float(_maximum(d_nz / (0.94 * v_nz), d_nz / v_nz + t_acc_v).max())
        t_deg_opt = min(t_q_deg, t_c_deg)
    else:
        t_deg_opt = min_dur
    if _any(active_axes):
        d_st = d_steps_cont[active_axes]
        vs_nz = eff_d1[active_axes] / dt_grid
        as_nz = eff_d2[active_axes] / (dt_grid * dt_grid)
        t_q_st = float(_maximum(1.875 * d_st / vs_nz, _sqrt(5.7735026919 * d_st / as_nz)).max())
        t_c_st = float(_maximum(d_st / (0.94 * vs_nz), d_st / vs_nz + 1.875 * (vs_nz / as_nz)).max())
        t_st_opt = min(t_q_st, t_c_st)
    else:
        t_st_opt = min_dur
    duration = _max(min_dur, t_deg_opt, t_st_opt)
    mid_q = 0.5 * (q_start_quant + q_end_quant)
    mid_q_2d = mid_q[None, :]
    half_delta = 0.5 * (q_end_quant - q_start_quant)
    half_delta_2d = half_delta[None, :]
    stationary_mask = expected_total_steps == 0
    expected_signs = _sign(expected_total_steps)
    expected_signs_2d = expected_signs[None, :]
    scales_2d = scales[None, :]
    rate_tol_2d = rate_tol[None, :]
    allowance_tol_2d = allowance_tol[None, :]
    has_stationary = _bool(_any(stationary_mask))
    for attempt in _range(36):
        steps = _max(2, _round(duration * inv_dt))
        if steps > 100000:
            raise ValueError('Kế hoạch chạy tay vượt 100000 mẫu; chia thành hành trình nhỏ hơn')
        duration = steps * dt_grid
        t = _arange(steps + 1, dtype=_f64) * dt_grid
        if _any(nz_deg):
            r_hi_v = float(min(0.50, float((1.0 - delta[nz_deg] / (v_lim_deg[nz_deg] * duration)).min())))
            c_q_a = float((5.7735026919 * delta[nz_deg] / (a_lim_deg[nz_deg] * duration * duration)).max())
            if r_hi_v >= 0.499999 and c_q_a <= 1.0 + 1e-9:
                r_opt = 0.50
            else:
                c_a = float((1.875 * delta[nz_deg] / (a_lim_deg[nz_deg] * duration * duration)).max())
                if c_a <= 0.25:
                    r_lo_a = max(0.06, 0.5 * (1.0 - math.sqrt(_max(0.0, 1.0 - 4.0 * c_a))))
                    r_up = min(0.50, max(0.06, r_hi_v))
                    r_opt = 0.5 * (r_lo_a + r_up) if r_lo_a <= r_up else min(0.50, r_lo_a)
                else:
                    r_opt = 0.50
        else:
            r_opt = 0.50
        ta_td = duration * r_opt
        ratio = _trap_ratio(t, duration, ta_td, ta_td)
        bipolar = ratio - ratio[::-1]
        q = _multiply(bipolar[:, None], half_delta_2d)
        q += mid_q_2d
        _clip(q, _q_min_arr, _q_max_arr, out=q)
        if has_stationary:
            q[:, stationary_mask] = q_start_quant[stationary_mask]
        q[0], q[-1] = q_start_quant, q_end_quant
        speed = _diff(q, axis=0) * inv_dt
        grow = 1.15 if attempt < 4 else 1.25
        if _any(_abs(speed) > vmax_tol) or _any(_abs(_diff(speed, axis=0) * inv_dt) > amax_tol):
            duration = _max((steps + 1) * dt_grid, duration * grow)
            continue
        targets_f = _rint(q * scales_2d)
        if _any(targets_f < -2147483648.0) or _any(targets_f > 2147483647.0):
            raise ValueError('STEP target outside int32')
        targets = targets_f.astype(_int64)
        targets[0], targets[-1] = start_steps, end_steps
        step_deltas = _diff(targets, axis=0)
        step_rates = step_deltas * inv_dt
        abs_step_rates = _abs(step_rates)
        if _any(step_deltas * expected_signs_2d < 0) or not _array_equal(_sum(step_deltas, axis=0), expected_total_steps):
            duration = _max((steps + 1) * dt_grid, duration * grow)
            continue
        need_sub50_coalesce = _bool(min_active_rate_lim < inv_dt - 1e-9 and steps > 2 and interval_us < 60000)
        if not need_sub50_coalesce:
            if _any(abs_step_rates > rate_tol_2d):
                duration = _max((steps + 1) * dt_grid, duration * grow)
                continue
            if (
                _any(abs_step_rates[0] > allowance_tol)
                or _any(abs_step_rates[-1] > allowance_tol)
                or (_len(step_rates) > 1 and _any(_abs(_diff(step_rates, axis=0)) > allowance_tol_2d))
            ):
                duration = _max((steps + 1) * dt_grid, duration * grow)
                continue
        else:
            fast_mask = rate_limits >= inv_dt - 1e-9
            if _any(fast_mask):
                sr_fast = step_rates[:, fast_mask]
                asr_fast = abs_step_rates[:, fast_mask]
                rt_fast = rate_tol_2d[:, fast_mask]
                al_fast = allowance_tol[fast_mask]
                al2_fast = allowance_tol_2d[:, fast_mask]
                if (
                    _any(asr_fast > rt_fast)
                    or _any(asr_fast[0] > al_fast)
                    or _any(asr_fast[-1] > al_fast)
                    or (_len(sr_fast) > 1 and _any(_abs(_diff(sr_fast, axis=0)) > al2_fast))
                ):
                    duration = _max((steps + 1) * dt_grid, duration * grow)
                    continue
        if (not use_fine_pvt) and steps > 2 and interval_us < 60000 and (_int(_abs(step_deltas).max()) <= 1 or need_sub50_coalesce):
            sub50_axes = _flatnonzero(active_rate_mask & (rate_limits < inv_dt - 1e-9))
            keep = [0]
            acc_us = 0
            last_t = targets[0]
            for idx_s in _range(1, steps + 1):
                dt_cand = acc_us + interval_us
                d_cand = _abs(targets[idx_s] - last_t)
                if need_sub50_coalesce and _len(sub50_axes):
                    if idx_s < steps and dt_cand < 60000:
                        if _any(d_cand[sub50_axes] * (1000000.0 / dt_cand) > rate_tol[sub50_axes]):
                            acc_us = dt_cand
                            continue
                        if _len(keep) >= 2 and acc_us == 0:
                            next_d = _abs(targets[_min(steps, idx_s + 1)] - targets[idx_s])
                            if _any(next_d[sub50_axes] * inv_dt > rate_tol[sub50_axes]):
                                acc_us = dt_cand
                                continue
                elif idx_s < steps and dt_cand <= 60000 and _int(d_cand.max()) <= 1:
                    if dt_cand < 60000 and _int(d_cand.max()) == 0:
                        acc_us = dt_cand
                        continue
                keep.append(idx_s)
                acc_us = 0
                last_t = targets[idx_s]
            if _len(keep) >= 3 and _len(keep) < steps + 1:
                t_m = t[keep].copy()
                q_m = q[keep]
                targ_m = targets[keep]
                us_m = _rint(_diff(t_m) * 1000000.0).astype(_int64)
                if _len(us_m) >= 3 and not need_sub50_coalesce:
                    us_smooth = us_m.copy()
                    for _sm_it in _range(12):
                        changed_us = False
                        for _k_u in _range(1, _len(us_smooth)):
                            u_a = _int(us_smooth[_k_u - 1])
                            u_b = _int(us_smooth[_k_u])
                            if _max(u_a, u_b) > 1.35 * _min(u_a, u_b):
                                u_sum = u_a + u_b
                                u_half1 = ((u_sum // 2) // 10) * 10
                                u_half2 = u_sum - u_half1
                                if 2000 <= u_half1 <= 60000 and 2000 <= u_half2 <= 60000:
                                    if u_a < u_b:
                                        us_smooth[_k_u - 1] = _min(u_half1, u_half2)
                                        us_smooth[_k_u] = _max(u_half1, u_half2)
                                    else:
                                        us_smooth[_k_u - 1] = _max(u_half1, u_half2)
                                        us_smooth[_k_u] = _min(u_half1, u_half2)
                                    changed_us = True
                        if not changed_us:
                            break
                    inv_us_sm = 1000000.0 / us_smooth[:, None]
                    r_sm = _diff(targ_m, axis=0) * inv_us_sm
                    al_sm = accel_limits[None, :] * (us_smooth[:, None] * 1e-6) + inv_us_sm + 1e-9
                    dr_sm = _diff(r_sm, axis=0) if _len(r_sm) > 1 else r_sm[:0]
                    if (
                        not _any(_abs(r_sm) > rate_tol_2d)
                        and not _any(_abs(r_sm[0]) > al_sm[0])
                        and not _any(_abs(r_sm[-1]) > al_sm[-1])
                        and (_len(dr_sm) == 0 or not _any(_abs(dr_sm) > al_sm[1:]))
                    ):
                        us_m = us_smooth
                        t_m[1:] = t_m[0] + np.cumsum(us_m, dtype=_f64) * 1e-6
                if _bool((us_m >= 2000).all() and (us_m <= 60000).all() and (us_m % 10 == 0).all()):
                    inv_us_m = 1000000.0 / us_m[:, None]
                    r_m = _diff(targ_m, axis=0) * inv_us_m
                    al_m = accel_limits[None, :] * (us_m[:, None] * 1e-6) + inv_us_m + 1e-9
                    dr_m = _diff(r_m, axis=0) if _len(r_m) > 1 else r_m[:0]
                    if (
                        not _any(_abs(r_m) > rate_tol_2d)
                        and not _any(_abs(r_m[0]) > al_m[0])
                        and not _any(_abs(r_m[-1]) > al_m[-1])
                        and (_len(dr_m) == 0 or not _any(_abs(dr_m) > al_m[1:]))
                    ):
                        q0_l, q1_l, q2_l, q3_l, q4_l, q5_l = q_m.T.tolist()
                        points = _list(_zip(t_m.tolist(), q0_l, q1_l, q2_l, q3_l, q4_l, q5_l))
                        s0_l, s1_l, s2_l, s3_l, s4_l, s5_l = targ_m[1:].T.tolist()
                        segments = _list(_zip((_int(u) for u in us_m.tolist()), _zip(s0_l, s1_l, s2_l, s3_l, s4_l, s5_l)))
                        return points, segments
        if need_sub50_coalesce:
            duration = _max((steps + 1) * dt_grid, duration * grow)
            continue
        q0_l, q1_l, q2_l, q3_l, q4_l, q5_l = q.T.tolist()
        points = _list(_zip(t.tolist(), q0_l, q1_l, q2_l, q3_l, q4_l, q5_l))
        s0_l, s1_l, s2_l, s3_l, s4_l, s5_l = targets[1:].T.tolist()
        segments = _list(_zip(_repeat(interval_us, steps), _zip(s0_l, s1_l, s2_l, s3_l, s4_l, s5_l)))
        return points, segments
    raise ValueError('Không tìm được lịch chạy tay trong giới hạn')


def plan_manual_pvt(
    current,
    target,
    scales=None,
    vmax=(30.0, 30.0, 30.0, 45.0, 45.0, 60.0),
    amax=(120.0, 120.0, 120.0, 180.0, 180.0, 240.0),
    *,
    motor_rate_steps=200000,
    motor_accel_steps=200000,
    pulses_per_rev=None,
    motor_ppr=None,
    dt_s=0.010,
    allow_above_hardware=True,
    enable_zvd=False,
    shaper_mode='zvd',
    zvd_mode=None,
    f_nom_hz=16.60,
    zeta=0.035,
    adaptive_coalesce=True,
):
    """Lập lịch Chạy tay / Jog / Về Home trực tiếp ra (points, pvt_segs) với đạo hàm C2 giải tích & gom đoạn PVT."""
    from . import trajectory as _tr
    from .thong_so_robot import PVT_SLOT_US as _TS_PVT_SLOT_US, PVT_VEL_SCALE as _TS_PVT_VEL_SCALE

    if scales is None:
        scales = step_scales(motor_ppr if motor_ppr is not None else pulses_per_rev)

    dt_val = float(dt_s)
    if not math.isfinite(dt_val) or not (0.002 - 1e-12 <= dt_val <= 0.060 + 1e-12) or abs((dt_val * 1000000.0) % 10.0) > 1e-3:
        raise ValueError(f'dt_s chạy tay PVT phải nằm trong [0.002, 0.060] s theo lưới 10 µs, nhận được {dt_s!r}')
    slot_us = float(_TS_PVT_SLOT_US)
    vel_scale = float(_TS_PVT_VEL_SCALE)
    dt_slots_i = int(round((dt_val * 1000000.0) / slot_us))
    eff_grid_dt_s = float(dt_slots_i) * slot_us * 1e-6

    _q_min_arr, _q_max_arr, _q_min_tol, _q_max_tol = _get_manual_limit_arrays()
    raw_inputs = (current, target, scales, vmax, amax)
    if any(v is None or isinstance(v, _RAW_REJECT_TYPES) for v in raw_inputs):
        raise ValueError('Chạy tay PVT cần 6 giá trị hữu hạn cho mỗi tham số')
    try:
        cur_a, tgt_a, sc_a, vm_a, am_a = [v if isinstance(v, np.ndarray) and v.dtype == np.float64 else np.asarray(v, dtype=np.float64) for v in raw_inputs]
    except (TypeError, ValueError) as exc:
        raise ValueError('Chạy tay PVT cần 6 giá trị hữu hạn cho mỗi tham số') from exc
    if any(v.shape != (6,) or not bool(np.isfinite(v).all()) for v in (cur_a, tgt_a, sc_a, vm_a, am_a)):
        raise ValueError('Chạy tay PVT cần 6 giá trị hữu hạn cho mỗi tham số')
    if bool(np.any(sc_a <= 0.0)):
        raise ValueError('Tỉ số STEP/độ chạy tay PVT phải dương cho cả 6 trục')
    bad_va = np.flatnonzero((vm_a <= 0.0) | (vm_a > 360.0) | (am_a <= 0.0) | (am_a > 1000.0))
    if len(bad_va):
        raise ValueError(f'V/A chạy tay PVT ngoài giới hạn (Trục {int(bad_va[0]) + 1})')
    bad_q = np.flatnonzero((tgt_a < _q_min_tol) | (tgt_a > _q_max_tol) | (cur_a < _q_min_tol) | (cur_a > _q_max_tol))
    if len(bad_q):
        raise ValueError(f'Vị trí chạy tay PVT vượt giới hạn (Trục {int(bad_q[0]) + 1})')

    cur_q = np.clip(cur_a, _q_min_arr, _q_max_arr)
    tgt_q = np.clip(tgt_a, _q_min_arr, _q_max_arr)
    start_steps = np.rint(cur_q * sc_a).astype(np.int64)
    end_steps = np.rint(tgt_q * sc_a).astype(np.int64)
    expected_total_steps = end_steps - start_steps
    abs_step_span = np.abs(expected_total_steps)
    delta = np.abs(tgt_q - cur_q)
    max_delta = float(delta.max())

    r_arr = np.asarray(motor_rate_steps, dtype=np.float64)
    a_arr = np.asarray(motor_accel_steps, dtype=np.float64)
    rate_limits = r_arr if r_arr.shape == (6,) else np.broadcast_to(r_arr, (6,)).copy()
    accel_limits = a_arr if a_arr.shape == (6,) else np.broadcast_to(a_arr, (6,)).copy()
    if not bool(np.isfinite(rate_limits).all() and np.isfinite(accel_limits).all()) or bool(np.any(rate_limits <= 0.0)) or bool(np.any(accel_limits <= 0.0)):
        raise ValueError('Giới hạn motor chạy tay PVT phải dương hữu hạn')
    if motor_ppr is not None:
        _ppr_vec_pvt = normalize_motor_ppr(motor_ppr, name='motor_ppr chạy tay PVT')
    elif pulses_per_rev is None:
        _ppr_vec_pvt = _infer_manual_ppr_vec_from_scales(sc_a, MOTOR_PULSES_PER_REV)
    else:
        _ppr_vec_pvt = normalize_motor_ppr(pulses_per_rev, name='pulses_per_rev chạy tay PVT')
    _ = _ppr_vec_pvt
    if not allow_above_hardware:
        if motor_ppr is not None:
            rate_limits = np.minimum(rate_limits, float(FIRMWARE_MAX_STEP_HZ))
            accel_limits = np.minimum(accel_limits, float(FIRMWARE_MAX_ACCEL_HZ_S))
        bad_r = np.flatnonzero(rate_limits > float(FIRMWARE_MAX_STEP_HZ))
        if len(bad_r):
            raise ValueError(f'Trục {int(bad_r[0]) + 1}: vượt trần vận tốc firmware')
        bad_a = np.flatnonzero(accel_limits > float(FIRMWARE_MAX_ACCEL_HZ_S))
        if len(bad_a):
            raise ValueError(f'Trục {int(bad_a[0]) + 1}: vượt trần gia tốc firmware')
    else:
        rate_limits = np.minimum(rate_limits, 200000.0)

    q_start_quant = np.clip(start_steps.astype(np.float64) / sc_a, _q_min_arr, _q_max_arr)
    q_end_quant = np.clip(end_steps.astype(np.float64) / sc_a, _q_min_arr, _q_max_arr)

    if max_delta == 0.0 or int(abs_step_span.max()) == 0:
        cur_t = tuple(q_end_quant.tolist())
        zero6 = (0, 0, 0, 0, 0, 0)
        pts0 = [(0.0, *cur_t), (eff_grid_dt_s, *cur_t)]
        segs0 = _tr._pvt_arrays_to_segments(
            np.array([dt_slots_i], dtype=np.int64),
            np.zeros((1, 6), dtype=np.int64),
            np.zeros((1, 6), dtype=np.int64),
            np.zeros((1, 6), dtype=np.int64),
            vel_scale,
        )
        return pts0, segs0

    active_axes = abs_step_span > 0
    v_lim_deg = np.where(active_axes, np.minimum(vm_a, rate_limits / sc_a), vm_a)
    a_lim_deg = np.where(active_axes, np.minimum(am_a, accel_limits / sc_a), am_a)
    nz_deg = delta > 1e-12
    min_dur = max(2.0 * eff_grid_dt_s, 0.004)
    if bool(np.any(nz_deg)):
        d_nz = delta[nz_deg]
        v_nz = v_lim_deg[nz_deg]
        a_nz = a_lim_deg[nz_deg]
        t_q = float(np.maximum(1.875 * d_nz / v_nz, np.sqrt(5.7735026919 * d_nz / a_nz)).max())
        t_c = float(np.maximum(d_nz / (0.94 * v_nz), d_nz / v_nz + 1.875 * (v_nz / a_nz)).max())
        duration = max(min_dur, min(t_q, t_c))
    else:
        duration = min_dur

    delta_steps_f = expected_total_steps.astype(np.float64)
    inv_dt = 1.0 / eff_grid_dt_s
    q_span_deg = q_end_quant - q_start_quant
    stationary_mask = expected_total_steps == 0
    has_stationary = bool(np.any(stationary_mask))
    rate_tol_2d = (rate_limits + 1e-6)[None, :]
    vmax_tol = vm_a + 1e-3
    amax_tol = am_a + 0.1
    t_final = None
    q_final = None
    targets_final = None
    ds_dt_final = None
    dt_slots_final = None

    use_macro_grid = bool(adaptive_coalesce) and (not enable_zvd)
    max_k_stride = max(1, 24000 // dt_slots_i) if use_macro_grid else 1

    for attempt in range(28):
        steps = max(2, int(round(duration * inv_dt)))
        if steps > 100000:
            raise ValueError('Kế hoạch chạy tay PVT vượt 100000 mẫu; chia thành hành trình nhỏ hơn')
        duration = steps * eff_grid_dt_s
        if bool(np.any(nz_deg)):
            r_hi_v = float(min(0.50, float((1.0 - delta[nz_deg] / (v_lim_deg[nz_deg] * duration)).min())))
            c_q_a = float((5.7735026919 * delta[nz_deg] / (a_lim_deg[nz_deg] * duration * duration)).max())
            if r_hi_v >= 0.499999 and c_q_a <= 1.0 + 1e-9:
                r_opt = 0.50
            else:
                c_a = float((1.875 * delta[nz_deg] / (a_lim_deg[nz_deg] * duration * duration)).max())
                if c_a <= 0.25:
                    r_lo_a = max(0.06, 0.5 * (1.0 - math.sqrt(max(0.0, 1.0 - 4.0 * c_a))))
                    r_up = min(0.50, max(0.06, r_hi_v))
                    r_opt = 0.5 * (r_lo_a + r_up) if r_lo_a <= r_up else min(0.50, r_lo_a)
                else:
                    r_opt = 0.50
        else:
            r_opt = 0.50
        ta_td = duration * r_opt

        if use_macro_grid and steps > 28 and max_k_stride > 1:
            k_stride = max(1, min(max_k_stride, (steps + 23) // 24))
            idx_list = list(range(0, steps, k_stride))
            if idx_list[-1] != steps:
                rem = steps - idx_list[-1]
                if len(idx_list) >= 2 and (rem * dt_slots_i) < 800:
                    idx_list[-1] = steps
                else:
                    idx_list.append(steps)
            idx_arr = np.asarray(idx_list, dtype=np.int64)
            dt_slots_vec = np.diff(idx_arr) * dt_slots_i
            if int(dt_slots_vec.max()) > 24000 or int(dt_slots_vec.min()) < 800:
                idx_arr = np.arange(steps + 1, dtype=np.int64)
                dt_slots_vec = np.full(steps, dt_slots_i, dtype=np.int64)
        else:
            idx_arr = np.arange(steps + 1, dtype=np.int64)
            dt_slots_vec = np.full(steps, dt_slots_i, dtype=np.int64)

        dt_seg_s = dt_slots_vec.astype(np.float64) * (slot_us * 1e-6)
        t_grid = np.rint(idx_arr.astype(np.float64) * (eff_grid_dt_s * 1000000.0)) * 1e-6
        s_ratio, ds_dt = _scurve_cruise_pos_vel_fast(t_grid, duration, ta_td, ta_td)
        q_arr = q_start_quant[None, :] + s_ratio[:, None] * q_span_deg[None, :]
        np.clip(q_arr, _q_min_arr, _q_max_arr, out=q_arr)
        if has_stationary:
            q_arr[:, stationary_mask] = q_start_quant[stationary_mask]
        q_arr[0], q_arr[-1] = q_start_quant, q_end_quant

        speed_deg = np.diff(q_arr, axis=0) / dt_seg_s[:, None]
        grow = 1.15 if attempt < 4 else 1.25
        if bool(np.any(np.abs(speed_deg) > vmax_tol)):
            duration = max((steps + 1) * eff_grid_dt_s, duration * grow)
            continue
        if len(speed_deg) > 1:
            dt_mid = 0.5 * (dt_seg_s[:-1] + dt_seg_s[1:])
            if bool(np.any(np.abs(np.diff(speed_deg, axis=0) / dt_mid[:, None]) > amax_tol)):
                duration = max((steps + 1) * eff_grid_dt_s, duration * grow)
                continue

        targets = np.rint(q_arr * sc_a[None, :]).astype(np.int64)
        targets[0], targets[-1] = start_steps, end_steps
        step_deltas = np.diff(targets, axis=0)
        if bool(np.any(step_deltas * np.sign(expected_total_steps)[None, :] < 0)) or not np.array_equal(np.sum(step_deltas, axis=0), expected_total_steps):
            duration = max((steps + 1) * eff_grid_dt_s, duration * grow)
            continue
        if bool(np.any(np.abs(step_deltas) > 32767)):
            max_k_stride = max(1, max_k_stride // 2)
            continue
        if bool(np.any(np.abs(step_deltas / dt_seg_s[:, None]) > rate_tol_2d)):
            duration = max((steps + 1) * eff_grid_dt_s, duration * grow)
            continue
        t_final = t_grid
        q_final = q_arr
        targets_final = targets
        ds_dt_final = ds_dt
        dt_slots_final = dt_slots_vec
        break

    if t_final is None:
        raise ValueError('Không tìm được lịch chạy tay PVT trong giới hạn')

    if enable_zvd:
        eff_mode = str(zvd_mode if zvd_mode is not None else shaper_mode or 'zvd').strip().upper()
        zvd_dt_s = min(eff_grid_dt_s, 0.010)
        n_z = max(2, int(round(float(t_final[-1]) / zvd_dt_s)))
        zvd_slots_i = int(round((zvd_dt_s * 1000000.0) / slot_us))
        zvd_dt_exact = float(zvd_slots_i) * slot_us * 1e-6
        t_u = np.rint(np.arange(n_z + 1, dtype=np.float64) * (zvd_dt_exact * 1000000.0)) * 1e-6
        q_u = np.column_stack([np.interp(t_u, t_final, q_final[:, j]) for j in range(6)])
        q_u[0], q_u[-1] = q_start_quant, q_end_quant
        if eff_mode == 'EI':
            q_sh = _tr.apply_ei_shaper(q_u, dt=zvd_dt_exact, f_nom_hz=float(f_nom_hz), zeta=float(zeta), preserve_endpoints=True)
        else:
            q_sh = _tr.apply_unified_zvd_shaper(q_u, dt=zvd_dt_exact, f_nom_hz=float(f_nom_hz), zeta=float(zeta), preserve_endpoints=True, mode='ZVD')
        q_sh[0], q_sh[-1] = q_start_quant, q_end_quant
        t_sh = np.rint(np.arange(len(q_sh), dtype=np.float64) * (zvd_dt_exact * 1000000.0)) * 1e-6
        pts_arr = np.column_stack((t_sh, q_sh))
        pvt_segs = _tr.to_pvt_segments(
            pts_arr,
            sc_a,
            dt_s=zvd_dt_exact,
            max_rate=rate_limits,
            slot_us=slot_us,
            vel_scale=vel_scale,
            rest_endpoints=True,
            adaptive_coalesce=bool(adaptive_coalesce),
        )
        points = list(zip(pts_arr[:, 0].tolist(), *pts_arr[:, 1:].T.tolist()))
        return points, pvt_segs

    dp = np.diff(targets_final, axis=0)
    v_nodes = ds_dt_final[:, None] * delta_steps_f[None, :]
    v_nodes[0] = 0.0
    v_nodes[-1] = 0.0
    v0_phys = v_nodes[:-1].copy()
    v1_phys = v_nodes[1:].copy()

    cap_wire = np.minimum(32000.0, np.floor(rate_limits * vel_scale + 1e-9))[None, :]
    cap_wire_lo = np.maximum(-32000.0, -cap_wire)
    v0_raw = np.clip(np.rint(v0_phys * vel_scale), cap_wire_lo, cap_wire).astype(np.int64)
    v1_raw = np.clip(np.rint(v1_phys * vel_scale), cap_wire_lo, cap_wire).astype(np.int64)

    # Guarantee MCU pvt_hermite_peak_ok() 100% on quantized step bins with exact 0 pulse drift.
    dt_seg_final_s = dt_slots_final.astype(np.float64) * (slot_us * 1e-6)
    v0_chk = v0_raw.astype(np.float64) / vel_scale
    v1_chk = v1_raw.astype(np.float64) / vel_scale
    v_avg = dp.astype(np.float64) / dt_seg_final_s[:, None]
    lim_2d = rate_limits[None, :] + 1e-9
    c2 = 3.0 * v_avg - 2.0 * v0_chk - v1_chk
    c3 = v0_chk + v1_chk - 2.0 * v_avg
    safe_c3 = np.where(np.abs(c3) > 1e-9, c3, 1.0)
    u_star = np.where(np.abs(c3) > 1e-9, -c2 / (3.0 * safe_c3), -1.0)
    in_ext = (np.abs(c3) > 1e-9) & (u_star > 0.0) & (u_star < 1.0)
    v_ext = np.where(in_ext, v0_chk - (c2 * c2) / (3.0 * safe_c3), v_avg)
    bad_q = (
        ((dp == 0) & ((v0_raw != 0) | (v1_raw != 0)))
        | ((dp > 0) & ((v0_raw < 0) | (v1_raw < 0)))
        | ((dp < 0) & ((v0_raw > 0) | (v1_raw > 0)))
        | (np.abs(v0_chk) > lim_2d)
        | (np.abs(v1_chk) > lim_2d)
        | (np.abs(v_avg) > lim_2d)
        | (in_ext & ((np.abs(v_ext) > lim_2d) | ((dp > 0) & (v_ext < -1e-6)) | ((dp < 0) & (v_ext > 1e-6))))
    )
    if bool(np.any(bad_q)):
        avg_fix_raw = np.clip(np.rint(v_avg * vel_scale), cap_wire_lo, cap_wire).astype(np.int64)
        zero_dp_m = dp == 0
        v0_raw = np.where(zero_dp_m, 0, np.where(bad_q, avg_fix_raw, v0_raw))
        v1_raw = np.where(zero_dp_m, 0, np.where(bad_q, avg_fix_raw, v1_raw))

    pvt_segs = _tr._pvt_arrays_to_segments(dt_slots_final, dp, v0_raw, v1_raw, vel_scale)
    if adaptive_coalesce and len(pvt_segs) > 45:
        rate_coal = np.minimum(rate_limits, np.asarray(_tr._COALESCE_DEFAULT_MAX_RATE_HZ, dtype=np.float64))
        pvt_segs = _tr.coalesce_collinear_pvt_segments(pvt_segs, max_rate=rate_coal, slot_us=slot_us, vel_scale=vel_scale)
    points = list(zip(t_final.tolist(), *q_final.T.tolist()))
    return points, pvt_segs


def plan_cartesian_jog(
    current_q_deg,
    delta_xyz_mm=(0.0, 0.0, 0.0),
    delta_rpy_deg=(0.0, 0.0, 0.0),
    *,
    scales=None,
    vmax_deg_s=(30.0, 30.0, 30.0, 45.0, 45.0, 60.0),
    amax_deg_s2=(120.0, 120.0, 120.0, 180.0, 180.0, 240.0),
    motor_rate_steps=200000.0,
    motor_accel_steps=200000.0,
    pulses_per_rev=None,
    motor_ppr=None,
    allow_above_hardware=True,
    fine_pvt_grid=True,
):
    """Open-loop Cartesian & Brush-Tilt (XYZ/RPY) micro-jog planner via analytical/DLS IK + C2 S-Curve."""
    import numpy as np
    from . import dh_nghich, dh_thuan

    if scales is None:
        scales = step_scales(motor_ppr if motor_ppr is not None else pulses_per_rev)

    q0_deg = [float(x) for x in current_q_deg]
    if len(q0_deg) != 6:
        raise ValueError("current_q_deg phải đủ 6 góc khớp (độ)")
    dxyz = np.asarray(delta_xyz_mm, dtype=np.float64).reshape(3)
    drpy = np.asarray(delta_rpy_deg, dtype=np.float64).reshape(3)
    if not (np.all(np.isfinite(dxyz)) and np.all(np.isfinite(drpy))):
        raise ValueError("Bước dịch chuyển XYZ/RPY phải hữu hạn")
    q0_rad = np.radians(np.asarray(q0_deg, dtype=np.float64))
    T0 = dh_thuan.fk_all(q0_rad)[-1]
    p_target = T0[:3, 3] + dxyz
    if np.any(np.abs(drpy) > 1e-9):
        R_delta = dh_nghich.rpy_sang_R(
            math.radians(float(drpy[0])),
            math.radians(float(drpy[1])),
            math.radians(float(drpy[2])),
        )
        R_target = T0[:3, :3] @ R_delta
    else:
        R_target = T0[:3, :3].copy()
    q_path, ik_errs, ik_jumps = dh_nghich.ik_lien_tuc(
        [T0[:3, :3], R_target],
        np.vstack((T0[:3, 3], p_target)),
        q0_rad,
    )
    if ik_errs or ik_jumps or len(q_path) < 2:
        raise ValueError("Bước Jog Descartes vượt vùng làm việc hoặc chạm giới hạn khớp")
    target_q_deg = np.degrees(q_path[-1]).tolist()
    pts, segs = plan_manual(
        q0_deg,
        target_q_deg,
        scales,
        vmax_deg_s,
        amax_deg_s2,
        motor_rate_steps=motor_rate_steps,
        motor_accel_steps=motor_accel_steps,
        pulses_per_rev=pulses_per_rev,
        motor_ppr=motor_ppr,
        allow_above_hardware=allow_above_hardware,
        fine_pvt_grid=fine_pvt_grid,
    )
    return target_q_deg, pts, segs
