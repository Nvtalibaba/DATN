# v541
"""6-DOF real-robot trajectory planner, RAM-cached D2/d/d2/d1/d3 scheduler, 0 drift."""
import math
import struct
import zlib
from _blake2 import blake2b as _blake2b
from collections import OrderedDict
from _sha1 import sha1 as _sha1
from .thong_so_robot import (
    Q_MIN_DO as _TS_Q_MIN_DO,
    Q_MAX_DO as _TS_Q_MAX_DO,
    Q_HOME_DO as _TS_Q_HOME_DO,
    GEAR_RATIOS as _TS_GEAR_RATIOS,
    MOTOR_PULSES_PER_REV as _TS_MOTOR_PULSES_PER_REV,
    DEFAULT_MOTOR_RPS as _TS_DEFAULT_MOTOR_RPS,
    DEFAULT_MOTOR_ACCEL_RPS2 as _TS_DEFAULT_MOTOR_ACCEL_RPS2,
    SAFE_MOTOR_RPS_45V as _TS_SAFE_MOTOR_RPS_45V,
    SAFE_MOTOR_ACCEL_RPS2_45V as _TS_SAFE_MOTOR_ACCEL_RPS2_45V,
    JOINT_REF_INERTIA_KGM2 as _TS_JOINT_REF_INERTIA_KGM2,
    GEARBOX_TORQUE_LIMITS_NM as _TS_GEARBOX_TORQUE_LIMITS_NM,
    HARMONIC_F_NOM_HZ as _TS_HARMONIC_F_NOM_HZ,
    HARMONIC_ZETA as _TS_HARMONIC_ZETA,
    PVT_MAX_STEP_HZ as _TS_PVT_MAX_STEP_HZ,
    PVT_SLOT_US as _TS_PVT_SLOT_US,
    PVT_VEL_SCALE as _TS_PVT_VEL_SCALE,
    STEP_LIMIT_HZ,
    clamp_motor_rps_for_ppr,
    copy_k1_limits,
    get_limit_preset,
    normalize_motor_ppr,
    step_scales,
    steps_per_degree_for_ppr,
    TRAJ_LIMIT_PRESETS,
)


class _LazyNumpy:
 def __getattr__(self, item):
  import numpy as _np
  globals()['np'] = _np
  return getattr(_np, item)


np = _LazyNumpy()
_Q_MIN_DO_ARR = None
_Q_MAX_DO_ARR = None
_Q_MIN_DO_TOL = None
_Q_MAX_DO_TOL = None
_MOVE_STRUCT_DTYPE = None


def _get_q_limit_arrays():
 global _Q_MIN_DO_ARR, _Q_MAX_DO_ARR, _Q_MIN_DO_TOL, _Q_MAX_DO_TOL
 if _Q_MIN_DO_ARR is None:
  _Q_MIN_DO_ARR = np.asarray(_TS_Q_MIN_DO, dtype=np.float64)
  _Q_MAX_DO_ARR = np.asarray(_TS_Q_MAX_DO, dtype=np.float64)
  _Q_MIN_DO_ARR.setflags(write=False)
  _Q_MAX_DO_ARR.setflags(write=False)
  _Q_MIN_DO_TOL = _Q_MIN_DO_ARR - 1e-12
  _Q_MAX_DO_TOL = _Q_MAX_DO_ARR + 1e-12
  _Q_MIN_DO_TOL.setflags(write=False)
  _Q_MAX_DO_TOL.setflags(write=False)
 return (_Q_MIN_DO_ARR, _Q_MAX_DO_ARR, _Q_MIN_DO_TOL, _Q_MAX_DO_TOL)


def _get_move_struct_dtype():
 global _MOVE_STRUCT_DTYPE
 if _MOVE_STRUCT_DTYPE is None:
  _MOVE_STRUCT_DTYPE = np.dtype([('interval_us', '<u4'), ('steps', '<i4', (6,))])
 return _MOVE_STRUCT_DTYPE


_CACHE_EXCEL_RAW_IK_OK = {}
_IK_GEOM_LRU_CACHE = OrderedDict()
_MAX_IK_GEOM_CACHE = 8
_MAX_EXCEL_KINEMATICS_CACHE = 16
_Q46_DEFAULT_CAPS_1000 = None
_PACK_BLAKE_HDR = struct.Struct('<BQQ').pack
def _digest_arrays_blake2b(*arrays, extra=(), _pack_hdr=_PACK_BLAKE_HDR):
 """Zero-copy 16-byte BLAKE2b digest over co"""
 h = _blake2b(digest_size=16)
 _ascontig = np.ascontiguousarray
 for arr in arrays:
  c_arr = _ascontig(arr)
  h.update(_pack_hdr(c_arr.ndim, c_arr.shape[0], c_arr.shape[1] if c_arr.ndim > 1 else 1))
  h.update(memoryview(c_arr).cast('B'))
 for val in extra:
  h.update(repr(val).encode('utf-8'))
  h.update(b'|')
 return h.digest()
class MotionLimitError(ValueError):
 def __init__(self, kind, axis, stamp, actual, limit, *, phase=None, detail=None, violated_axes=None, violated_phases=None, phase_violations=None):
  self.kind = kind
  self.axis = int(axis)
  self.stamp = float(stamp)
  self.actual = float(actual)
  self.limit = float(limit)
  self.phase = phase
  self.violated_axes = tuple(violated_axes) if violated_axes is not None else (self.axis,)
  self.violated_phases = tuple(violated_phases) if violated_phases is not None else (phase,) if phase else ()
  self.phase_violations = dict(phase_violations) if phase_violations else {}
  label = 'Tốc độ STEP' if kind == 'rate' else 'Độ đổi tốc độ STEP giữa hai đoạn'
  unit = 'STEP/s'
  prefix = f'{detail} — ' if detail else ''
  phase_tag = f', đoạn {phase}' if phase else ''
  super().__init__(f'{prefix}Trục {axis}{phase_tag}, t={stamp:.3f} s: {label} {actual:.0f} {unit} vượt mức {limit:.0f}. Kiểm tra giới hạn motor đã nhập và bước lấy mẫu d1.')
PLANNING_ACCEL_LIMIT = 20000
MOTOR_STEP_PULSES_PER_REV = float(_TS_MOTOR_PULSES_PER_REV)
_INV_MOTOR_STEP_PULSES_PER_REV = 1.0 / MOTOR_STEP_PULSES_PER_REV
MAX_MOTOR_RPS = 50000.0 * _INV_MOTOR_STEP_PULSES_PER_REV
MAX_MOTOR_ACCEL_RPS2 = PLANNING_ACCEL_LIMIT * _INV_MOTOR_STEP_PULSES_PER_REV
def _check_firmware_caps(rate_limits, accel_limits, _inv_pulses=_INV_MOTOR_STEP_PULSES_PER_REV, _accel_lim=PLANNING_ACCEL_LIMIT):
 """Reject requests the MOVE firmware cannot"""
 for axis, value in enumerate(rate_limits, 1):
  if value > 50000.0:
   raise ValueError(f'Trục {axis}: giới hạn vận tốc nhập {value * _inv_pulses:.6g} vòng/s ({value:.6g} STEP/s) vượt trần firmware {50000.0 * _inv_pulses:.6g} vòng/s (50000 STEP/s) (Firmware v31 limits); không lập lịch hoặc gửi quỹ đạo. Trần này là giới hạn phần mềm, chưa phải giới hạn driver đã đo.')
 for axis, value in enumerate(accel_limits, 1):
  if value > _accel_lim:
   raise ValueError(f'Trục {axis}: giới hạn gia tốc nhập {value * _inv_pulses:.6g} vòng/s² ({value:.6g} STEP/s²) vượt trần firmware {_accel_lim * _inv_pulses:.6g} vòng/s² ({_accel_lim} STEP/s²) (Firmware v31 limits); không lập lịch hoặc gửi quỹ đạo. Trần này là giới hạn phần mềm, chưa phải giới hạn driver đã đo.')
def _axis_limits(values, name):
 _f64 = np.float64
 limits = values if isinstance(values, np.ndarray) and values.dtype == _f64 else np.asarray(values, dtype=_f64)
 if limits.ndim == 0:
  limits = np.full(6, float(limits), dtype=_f64)
 if limits.shape != (6,) or not np.all(np.isfinite(limits)) or np.any(limits <= 0):
  raise ValueError(f'{name} cần là số dương hoặc đủ 6 trục')
 return limits
def motor_limits_to_steps(max_motor_rps, max_motor_accel_rps2, _pulses=MOTOR_STEP_PULSES_PER_REV, *, ppr=None, motor_ppr=None):
 """Convert motor-shaft revolutions per second to STEP/s for scalar or 6-axis motor_ppr."""
 eff_ppr = motor_ppr if motor_ppr is not None else ppr
 pulses = np.asarray(normalize_motor_ppr(eff_ppr, name='motor_ppr'), dtype=np.float64) if eff_ppr is not None else float(_pulses)
 rps = _axis_limits(max_motor_rps, 'Vận tốc motor')
 accel = _axis_limits(max_motor_accel_rps2, 'Gia tốc motor')
 return (rps * pulses, accel * pulses)
def load_csv(path, _isfinite=math.isfinite):
 """Load 6-DOF joint trajectory CSV with str"""
 import csv
 points = []
 with open(path, newline='', encoding='utf-8-sig') as stream:
  reader = csv.DictReader(stream)
  required = ('t_s', 'q1_deg', 'q2_deg', 'q3_deg', 'q4_deg', 'q5_deg', 'q6_deg')
  if not set(required).issubset(reader.fieldnames or ()):
   raise ValueError('Cần cột: CSV needs t_s,q1_deg,...,q6_deg')
  for row in reader:
   values = tuple((float(row[name]) for name in required))
   if not all((_isfinite(x) for x in values)):
    raise ValueError('nonfinite trajectory')
   if points and values[0] <= points[-1][0]:
    raise ValueError('time must increase')
   points.append(values)
 if len(points) < 2 or points[0][0] != 0:
  raise ValueError('need >=2 points, starting at t=0')
 return points
def to_segments(points, steps_per_degree, max_rate=50000, max_accel=20000, *, allow_above_hardware=False, _isfinite=math.isfinite):
 """Convert joint-space trajectory to firmwa"""
 from .thong_so_robot import Q_MAX_DO, Q_MIN_DO
 _asarray, _f64, _clip, _rint, _diff, _abs, _any, _all, _where, _int64 = (np.asarray, np.float64, np.clip, np.rint, np.diff, np.abs, np.any, np.all, np.where, np.int64)
 _q_min_arr_c, _q_max_arr_c, _q_min_tol_c, _q_max_tol_c = _get_q_limit_arrays()
 if len(steps_per_degree) != 6 or any((not _isfinite(x) or x <= 0 for x in steps_per_degree)):
  raise ValueError('calibration required')
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 if not allow_above_hardware:
  _check_firmware_caps(rate_limits, accel_limits)
 try:
  pts = _asarray(points, dtype=_f64)
 except (ValueError, TypeError):
  pts = None
 if pts is not None and pts.ndim == 2 and (pts.shape[1] == 7) and (len(pts) >= 2):
  if not _all(np.isfinite(pts)):
   raise ValueError('need time and six finite joint angles')
  if pts[0, 0] != 0:
   raise ValueError('trajectory must start at t=0')
  q_min_arr = _q_min_arr_c if (Q_MIN_DO is _TS_Q_MIN_DO) else _asarray(Q_MIN_DO, dtype=_f64)
  q_max_arr = _q_max_arr_c if (Q_MAX_DO is _TS_Q_MAX_DO) else _asarray(Q_MAX_DO, dtype=_f64)
  q_min_tol = _q_min_tol_c if (Q_MIN_DO is _TS_Q_MIN_DO) else q_min_arr - 1e-12
  q_max_tol = _q_max_tol_c if (Q_MAX_DO is _TS_Q_MAX_DO) else q_max_arr + 1e-12
  if _any(pts[:, 1:] < q_min_tol) or _any(pts[:, 1:] > q_max_tol):
   raise ValueError('joint limit exceeded in source model')
  q_clamped = _clip(pts[:, 1:], q_min_arr, q_max_arr)
  scales = steps_per_degree if isinstance(steps_per_degree, np.ndarray) and steps_per_degree.dtype == _f64 else _asarray(steps_per_degree, dtype=_f64)
  targets_f = _rint(q_clamped * scales)
  if _any(targets_f < -2147483648.0) or _any(targets_f > 2147483647.0):
   raise ValueError('STEP target outside int32')
  targets = targets_f.astype(_int64)
  dt_s = _diff(pts[:, 0])
  intervals_f = _rint(dt_s * 1000000.0)
  if _any(intervals_f < 2000.0) or _any(intervals_f > 60000.0) or _any(intervals_f % 10.0 != 0.0):
   raise ValueError('segment duration must be 2..60 ms on a 10 us grid')
  intervals = intervals_f.astype(_int64)
  intervals_col = intervals[:, None]
  diff_targets = _diff(targets, axis=0)
  inv_intervals_us = 1000000.0 / intervals_col
  rates = diff_targets * inv_intervals_us
  abs_rates = _abs(rates)
  rate_tol = rate_limits + 1e-09
  if _any(abs_rates > rate_tol):
   idx, ax = _where(abs_rates > rate_tol)
   k, a = (int(idx[0]), int(ax[0]))
   raise MotionLimitError('rate', a + 1, pts[k + 1, 0], float(abs_rates[k, a]), rate_limits[a])
  allowance = accel_limits * (intervals_col * 1e-06) + (1000000.0 / intervals_col)
  allowance_tol = allowance + 1e-09
  delta_rates = np.empty_like(rates)
  delta_rates[0] = rates[0]
  delta_rates[1:] = _diff(rates, axis=0)
  abs_delta_rates = _abs(delta_rates)
  if _any(abs_delta_rates > allowance_tol):
   idx, ax = _where(abs_delta_rates > allowance_tol)
   k, a = (int(idx[0]), int(ax[0]))
   raise MotionLimitError('acceleration', a + 1, pts[k + 1, 0], float(abs_delta_rates[k, a]), allowance[k, a])
  if _any(abs_rates[-1] > allowance_tol[-1]):
   ax = int(_where(abs_rates[-1] > allowance_tol[-1])[0][0])
   raise MotionLimitError('acceleration', ax + 1, pts[-1, 0], float(abs_rates[-1, ax]), allowance[-1, ax])
  for i in range(len(intervals)):
   yield (int(intervals[i]), tuple(targets[i + 1].tolist()))
  return
 previous = None
 previous_rate = (0,) * 6
 for point in points:
  if len(point) != 7 or not all((math.isfinite(x) for x in point)):
   raise ValueError('need time and six finite joint angles')
  if previous is None and point[0] != 0:
   raise ValueError('trajectory must start at t=0')
  if any((not lo - 1e-12 <= angle <= hi + 1e-12 for angle, lo, hi in zip(point[1:], Q_MIN_DO, Q_MAX_DO))):
   raise ValueError('joint limit exceeded in source model')
  clamped_angles = tuple((min(hi, max(lo, float(angle))) for angle, lo, hi in zip(point[1:], Q_MIN_DO, Q_MAX_DO)))
  target = tuple((round(clamped_angles[i] * steps_per_degree[i]) for i in range(6)))
  if any((not -2147483648 <= x <= 2147483647 for x in target)):
   raise ValueError('STEP target outside int32')
  if previous is not None:
   interval = round((point[0] - previous[0]) * 1000000)
   if not 2000 <= interval <= 60000 or interval % 10:
    raise ValueError('segment duration must be 2..60 ms on a 10 us grid')
   for axis, (a, b) in enumerate(zip(target, previous[1]), 1):
    if abs(a - b) * 1000000 / interval > rate_limits[axis - 1] + 1e-09:
     raise MotionLimitError('rate', axis, point[0], abs(a - b) * 1000000 / interval, rate_limits[axis - 1])
   rates = tuple(((a - b) * 1000000 / interval for a, b in zip(target, previous[1])))
   allowance = accel_limits * interval / 1000000 + 1000000.0 / interval
   for axis, (a, b) in enumerate(zip(rates, previous_rate), 1):
    if abs(a - b) > allowance[axis - 1] + 1e-09:
     raise MotionLimitError('acceleration', axis, point[0], abs(a - b), allowance[axis - 1])
   previous_rate = rates
   yield (interval, target)
  previous = (point[0], target)
 if previous is not None and any(previous_rate):
  for axis, rate in enumerate(previous_rate, 1):
   if abs(rate) > allowance[axis - 1] + 1e-09:
    raise MotionLimitError('acceleration', axis, previous[0], abs(rate), allowance[axis - 1])
def preflight_jerk_accel_feasibility_check(points, scales, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, max_jerk=None, interval_us=30000):
 """Bộ tiền lọc khả thi giải tích jerk-RMS &"""
 _asarray, _f64, _diff, _maximum, _abs, _max, _sqrt, _mean = (np.asarray, np.float64, np.diff, np.maximum, np.abs, np.max, np.sqrt, np.mean)
 source = points if isinstance(points, np.ndarray) and points.dtype == _f64 else _asarray(points, dtype=_f64)
 if source.ndim != 2 or source.shape[1] != 7 or len(source) < 2:
  raise ValueError('Quỹ đạo cần ít nhất 2 điểm và có 7 cột (t, q1..q6)')
 scales_array = scales if isinstance(scales, np.ndarray) and scales.dtype == _f64 else _asarray(scales, dtype=_f64)
 t = source[:, 0]
 dt = _diff(t)
 dt_pos = _maximum(dt, 1e-06)
 T_orig = float(t[-1] - t[0])
 if T_orig <= 0.0:
  raise ValueError('Thời gian quỹ đạo t phải tăng đơn điệu')
 angles = source[:, 1:7]
 d_angles = _diff(angles, axis=0)
 v_deg = d_angles / dt_pos[:, None]
 v_step = v_deg * scales_array[None, :]
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 max_rate_ratios = _max(_abs(v_step), axis=0) / _maximum(rate_limits, 1e-06)
 scale_factor_rate = float(_max(max_rate_ratios))
 if len(v_step) > 1:
  dt_mid = 0.5 * (dt_pos[:-1] + dt_pos[1:])
  a_step = _diff(v_step, axis=0) / dt_mid[:, None]
  abs_a_step = _abs(a_step)
  max_accel_ratios = _max(abs_a_step, axis=0) / _maximum(accel_limits, 1e-06)
  scale_factor_accel = float(_sqrt(_max(max_accel_ratios)))
  peak_accel = float(_max(abs_a_step))
  if len(a_step) > 1:
   dt_jerk = _maximum(dt_pos[1:-1], 1e-06)
   jerk = _diff(a_step, axis=0) / dt_jerk[:, None]
   rms_jerk = float(_sqrt(_mean(jerk * jerk)))
  else:
   rms_jerk = 0.0
 else:
  scale_factor_accel = 1.0
  peak_accel = 0.0
  rms_jerk = 0.0
 scale_factor = max(1.0, scale_factor_rate, scale_factor_accel)
 t_min = T_orig * scale_factor
 n_min = max(1, math.ceil(t_min * 1000000 / interval_us))
 return {'t_min_s': t_min, 'n_min_segments': n_min, 'scale_factor': scale_factor, 'peak_accel_step_s2': peak_accel, 'rms_jerk_step_s3': rms_jerk, 'is_immediately_feasible': bool(scale_factor <= 1.0 + 1e-06)}
def _repair_quantized_axis_dp(q_c, y_in, inv_dt, allow, rate_tol, ymin, ymax):
 """Repair integer quantization spikes on one joint axis with zero endpoint drift."""
 N = len(y_in)
 if N < 3:
  return (y_in, True)
 y = y_in.copy()
 def _find_bad(arr):
  dr = np.diff(arr) * inv_dt
  bad = set(int(k) for k in np.flatnonzero(np.abs(dr) > rate_tol))
  if abs(float(dr[0])) > float(allow[0]):
   bad.add(1)
  if abs(float(dr[-1])) > float(allow[-1]):
   bad.add(N - 2)
  if N > 2:
   for k in np.flatnonzero(np.abs(np.diff(dr)) > allow[1:]):
    kk = int(k) + 1
    if 1 <= kk <= N - 2:
     bad.add(kk)
  return sorted(bad)
 bad_init = _find_bad(y)
 if not bad_init:
  return (y, True)
 for max_off, pad in ((1, 12), (2, 16)):
  bad_now = _find_bad(y)
  if not bad_now:
   return (y, True)
  windows = []
  for b in bad_now:
   lo = max(1, b - pad)
   hi = min(N - 2, b + pad)
   if windows and lo <= windows[-1][1] + 2:
    windows[-1][1] = hi
   else:
    windows.append([lo, hi])
  offs = range(-max_off, max_off + 1)
  for lo, hi in windows:
   if not any(lo - 2 <= b <= hi + 2 for b in _find_bad(y)):
    continue
   states = {(0, 0): (0.0, ())}
   for k in range(lo, hi + 1):
    new_states = {}
    yk_base = int(y[k])
    cands = []
    for o in offs:
     yk = yk_base + o
     if ymin <= yk <= ymax:
      dc = yk - float(q_c[k])
      cands.append((o, yk, dc * dc))
    inv_k_prev = float(inv_dt[k - 1])
    inv_k_prev2 = float(inv_dt[k - 2]) if k >= 2 else 0.0
    al_prev = float(allow[k - 1])
    al_k = float(allow[k])
    is_last = (k == hi)
    for (o2, o1), (csf, pth) in states.items():
     yk1 = int(y[k - 1]) + o1
     rp = (yk1 - (int(y[k - 2]) + o2)) * inv_k_prev2 if k >= 2 else 0.0
     for o, yk, dc in cands:
      rc = (yk - yk1) * inv_k_prev
      if abs(rc) > rate_tol:
       continue
      if k == 1:
       if abs(rc) > float(allow[0]):
        continue
      elif abs(rc - rp) > al_prev:
       continue
      if is_last:
       yp1 = int(y[k + 1])
       rn = (yp1 - yk) * float(inv_dt[k])
       if abs(rn) > rate_tol or abs(rn - rc) > al_k:
        continue
       if k + 1 == N - 1:
        if abs(rn) > float(allow[N - 2]):
         continue
       else:
        rn2 = (int(y[k + 2]) - yp1) * float(inv_dt[k + 1])
        if abs(rn2 - rn) > float(allow[k + 1]):
         continue
      nc = csf + dc + 0.05 * (o * o)
      key = (o1, o)
      if key not in new_states or nc < new_states[key][0]:
       new_states[key] = (nc, pth + (o,))
    states = new_states
    if not states:
     break
   if states:
    _, bp = min(states.values(), key=lambda item: item[0])
    for idx_p, o in enumerate(bp):
     if o:
      y[lo + idx_p] += o
 return (y, not _find_bad(y))
def _repair_quantized_targets_and_angles(angles, scales_arr, intervals_us, rate_limits, accel_limits, *, cont_steps=None, targets=None, update_angles=True, check_cont_after=False):
 """Repair quantized second-difference spikes across violating axes while preserving endpoints (0 pulse drift)."""
 _asarray, _f64, _int64, _rint, _diff, _abs, _any, _clip, _flatnonzero = (np.asarray, np.float64, np.int64, np.rint, np.diff, np.abs, np.any, np.clip, np.flatnonzero)
 cont = cont_steps if cont_steps is not None else _asarray(angles, dtype=_f64) * scales_arr
 N = len(cont)
 if N < 3:
  targ_s = targets if targets is not None else _rint(cont).astype(_int64)
  return (angles, targ_s, True)
 targ_orig = targets if targets is not None else _rint(cont).astype(_int64)
 if isinstance(intervals_us, (int, float, np.integer, np.floating)):
  dt_arr = np.full(N - 1, float(intervals_us) * 1e-06, dtype=_f64)
 else:
  dt_arr = _asarray(intervals_us, dtype=_f64) * 1e-06
 inv_dt = 1.0 / dt_arr
 deltas = _diff(targ_orig, axis=0)
 rates = deltas * inv_dt[:, None]
 rate_tol = rate_limits + 1e-09
 allow_mat = accel_limits[None, :] * dt_arr[:, None] + inv_dt[:, None] + 1e-09
 bad_rate = _any(_abs(rates) > rate_tol[None, :], axis=0)
 bad_start = _abs(rates[0]) > allow_mat[0]
 bad_stop = _abs(rates[-1]) > allow_mat[-1]
 bad_acc = _any(_abs(_diff(rates, axis=0)) > allow_mat[1:], axis=0)
 bad_axes = _flatnonzero(bad_rate | bad_start | bad_stop | bad_acc)
 if len(bad_axes) == 0:
  return (angles, targ_orig, True)
 q_min_arr, q_max_arr, _, _ = _get_q_limit_arrays()
 from .thong_so_robot import Q_MIN_DO, Q_MAX_DO
 q_min_use = q_min_arr if (Q_MIN_DO is _TS_Q_MIN_DO) else _asarray(Q_MIN_DO, dtype=_f64)
 q_max_use = q_max_arr if (Q_MAX_DO is _TS_Q_MAX_DO) else _asarray(Q_MAX_DO, dtype=_f64)
 targ_rep = targ_orig.copy()
 ang_out = _asarray(angles, dtype=_f64).copy() if (update_angles and angles is not None) else angles
 for ax_raw in bad_axes:
  ax = int(ax_raw)
  ymin = math.ceil(float(q_min_use[ax]) * float(scales_arr[ax]) - 1e-12)
  ymax = math.floor(float(q_max_use[ax]) * float(scales_arr[ax]) + 1e-12)
  y_ax, ok = _repair_quantized_axis_dp(cont[:, ax], targ_orig[:, ax], inv_dt, allow_mat[:, ax], float(rate_tol[ax]), ymin, ymax)
  if not ok:
   return (angles, targ_orig, False)
  targ_rep[:, ax] = y_ax
  if update_angles and ang_out is not None:
   diff_idx = _flatnonzero(y_ax != targ_orig[:, ax])
   if len(diff_idx):
    y_f_all = y_ax.astype(_f64)
    y_f = y_f_all[diff_idx]
    q_min_step = _clip(cont[diff_idx, ax], y_f - 0.499, y_f + 0.499)
    if N >= 12 and len(diff_idx) < N // 3:
     kern = (0.06, 0.22, 0.50, 0.80, 1.00, 0.80, 0.50, 0.22, 0.06)
     shift_ax = np.zeros(N, dtype=_f64)
     for _di, _qms in zip(diff_idx, q_min_step):
      _sh = float(_qms - cont[int(_di), ax])
      for _off, _w in zip(range(-4, 5), kern):
       _jj = int(_di) + _off
       if 1 <= _jj <= N - 2 and abs(_w * _sh) > abs(shift_ax[_jj]):
        shift_ax[_jj] = _w * _sh
     cont_sm = _clip(cont[:, ax] + shift_ax, y_f_all - 0.499, y_f_all + 0.499)
     cont_sm[diff_idx] = q_min_step
     cont_sm[0], cont_sm[-1] = cont[0, ax], cont[-1, ax]
     cr_sm = _diff(cont_sm) * inv_dt
     ok_sm = not (_any(_abs(cr_sm[0]) > allow_mat[0, ax]) or _any(_abs(cr_sm[-1]) > allow_mat[-1, ax]) or (len(cr_sm) > 1 and _any(_abs(_diff(cr_sm)) > allow_mat[1:, ax])))
     if ok_sm:
      ang_out[:, ax] = _clip(cont_sm / float(scales_arr[ax]), float(q_min_use[ax]), float(q_max_use[ax]))
      continue
    ang_out[diff_idx, ax] = _clip(q_min_step / float(scales_arr[ax]), float(q_min_use[ax]), float(q_max_use[ax]))
 if check_cont_after:
  cont_chk = cont.copy()
  changed_mask = targ_rep != targ_orig
  if _any(changed_mask):
   tf = targ_rep.astype(_f64)
   cont_chk[changed_mask] = _clip(cont[changed_mask], tf[changed_mask] - 0.499, tf[changed_mask] + 0.499)
  cr_chk = _diff(cont_chk, axis=0) * inv_dt[:, None]
  if _any(_abs(cr_chk[0]) > allow_mat[0]) or _any(_abs(cr_chk[-1]) > allow_mat[-1]) or (len(cr_chk) > 1 and _any(_abs(_diff(cr_chk, axis=0)) > allow_mat[1:])):
   return (angles, targ_orig, False)
 return (ang_out, targ_rep, True)
def fit_timing(points, scales=None, max_points=100000, interval_us=30000, max_duration_s=None, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, *, allow_above_hardware=False, motor_ppr=None, pulses_per_rev=None, v_max_rps=None, a_max_rps2=None, max_step_hz=None, _ceil=math.ceil):
 """Find the first feasible uniform timing of a trajectory."""
 _asarray, _f64, _all, _any, _isfinite, _diff, _ptp, _rint, _flatnonzero, _ascontig = (np.asarray, np.float64, np.all, np.any, np.isfinite, np.diff, np.ptp, np.rint, np.flatnonzero, np.ascontiguousarray)
 _q_min_arr_c, _q_max_arr_c, _, _ = _get_q_limit_arrays()
 source = points if isinstance(points, np.ndarray) and points.dtype == _f64 else _asarray(points, dtype=_f64)
 if source.ndim != 2 or source.shape[1] != 7 or len(source) < 2 or (not _all(_isfinite(source))) or (source[0, 0] != 0) or _any(_diff(source[:, 0]) <= 0):
  raise ValueError('Quỹ đạo cần ít nhất hai điểm và thời gian tăng từ 0')
 if not 2000 <= interval_us <= 60000 or interval_us % 10:
  raise ValueError('Bước lấy mẫu phải từ 2 đến 60 ms và chia hết cho 10 us')
 minimum_segments = max(1, _ceil(source[-1, 0] * 1000000 / interval_us))
 if scales is None:
  scales = step_scales(motor_ppr if motor_ppr is not None else pulses_per_rev)
 scales_array = scales if isinstance(scales, np.ndarray) and scales.dtype == _f64 else _asarray(scales, dtype=_f64)
 if scales_array.shape != (6,) or not _all(_isfinite(scales_array)) or _any(scales_array <= 0):
  raise ValueError('calibration required')
 from .thong_so_robot import Q_MIN_DO, Q_MAX_DO
 q_min_fit = _q_min_arr_c if (Q_MIN_DO is _TS_Q_MIN_DO) else Q_MIN_DO
 q_max_fit = _q_max_arr_c if (Q_MAX_DO is _TS_Q_MAX_DO) else Q_MAX_DO
 if _any(source[:, 1:] < q_min_fit) or _any(source[:, 1:] > q_max_fit):
  raise ValueError('joint limit exceeded in source model')
 rate_limits, accel_limits, _, _, allow_above_hardware = _resolve_effective_limits_and_ppr(
  max_rate, max_accel, scales=scales_array, pulses_per_rev=pulses_per_rev, motor_ppr=motor_ppr,
  allow_above_hardware=allow_above_hardware, v_max_rps=v_max_rps, a_max_rps2=a_max_rps2, max_step_hz=max_step_hz,
 )
 allowance = accel_limits * interval_us / 1000000 + 1000000.0 / interval_us
 src_t = _ascontig(source[:, 0], dtype=_f64)
 src_q = _ascontig(source[:, 1:], dtype=_f64)
 inv_dt_src = 1.0 / _diff(src_t)
 dq_src = _diff(src_q, axis=0)
 n_seg_src = len(src_t) - 2
 src_t_end = float(src_t[-1])
 dt_s = interval_us / 1000000
 rate_step_cap = rate_limits * interval_us
 allowance_tol = allowance + 1e-09
 cont_allowance_tol = allowance_tol[None, :]
 def candidate_for(segment_count):
  _arange, _clip, _searchsorted, _int64 = (np.arange, np.clip, np.searchsorted, np.int64)
  if segment_count + 1 > max_points:
   raise ValueError('Tự tính T cần quá 100000 mẫu; kiểm tra lại đường đi hoặc tỉ số STEP/độ')
  total = segment_count * dt_s
  times = _arange(segment_count + 1, dtype=_f64) * dt_s
  if abs(total - src_t_end) <= 1e-09 and len(src_t) == segment_count + 1 and float(np.max(np.abs(src_t - times))) <= 1e-09:
   angles = src_q.copy()
  elif abs(total - src_t_end) <= 1e-09 and segment_count >= 12 and len(src_t) >= 4:
   angles = _resample_pchip_6ch(src_t, src_q, times)
  else:
   original_times = times * (src_t_end / total)
   idx = _clip(_searchsorted(src_t, original_times, side='right') - 1, 0, n_seg_src)
   alpha = _clip((original_times - src_t[idx]) * inv_dt_src[idx], 0.0, 1.0)
   angles = src_q[idx] + alpha[:, None] * dq_src[idx]
   angles[0], angles[-1] = (src_q[0], src_q[-1])
  steps_float = _rint(angles * scales_array)
  if _any(steps_float < -2147483648.0) or _any(steps_float > 2147483647.0):
   raise ValueError('STEP target outside int32')
  targets = steps_float.astype(_int64)
  return (times, angles, targets)
 def checked_candidate(segment_count):
  _arange, _clip, _searchsorted, _abs, _int64 = (np.arange, np.clip, np.searchsorted, np.abs, np.int64)
  if segment_count + 1 > max_points:
   raise ValueError('Tự tính T cần quá 100000 mẫu; kiểm tra lại đường đi hoặc tỉ số STEP/độ')
  total = segment_count * dt_s
  original_times = _arange(segment_count + 1, dtype=_f64)
  original_times *= dt_s
  original_times *= src_t_end / total
  idx = _clip(_searchsorted(src_t, original_times, side='right') - 1, 0, n_seg_src)
  alpha = _clip((original_times - src_t[idx]) * inv_dt_src[idx], 0.0, 1.0)
  buf = src_q[idx] + alpha[:, None] * dq_src[idx]
  buf[0], buf[-1] = (src_q[0], src_q[-1])
  buf *= scales_array
  cont_rates = _diff(buf, axis=0) / dt_s
  if _any(_abs(cont_rates[0]) > cont_allowance_tol) or _any(_abs(cont_rates[-1]) > cont_allowance_tol):
   return False
  if len(cont_rates) > 1 and _any(_abs(_diff(cont_rates, axis=0)) > cont_allowance_tol):
   return False
  targets = _rint(buf).astype(_int64)
  deltas = _diff(targets, axis=0)
  rates = deltas * (1000000 / interval_us)
  if _any(_abs(deltas) * 1000000 > rate_step_cap) or _any(_abs(rates[0]) > allowance_tol) or _any(_abs(rates[-1]) > allowance_tol) or (len(rates) > 1 and _any(_abs(_diff(rates, axis=0)) > allowance_tol)):
   if _any(_abs(cont_rates) > (rate_limits + 1000000.0 / interval_us + 1e-09)[None, :]):
    return False
   _, _, repaired_ok = _repair_quantized_targets_and_angles(None, scales_array, interval_us, rate_limits, accel_limits, cont_steps=buf, targets=targets, update_angles=False, check_cont_after=True)
   return repaired_ok
  return True
 est_bounds = estimate_phase_bottleneck_bounds_fast(source, scales_array, max_rate=rate_limits, max_accel=accel_limits, interval_us=interval_us, safety_factor=0.75)
 smart_start = max(minimum_segments, est_bounds['min_segments_safe'])
 if max_duration_s is not None:
  if not math.isfinite(max_duration_s) or max_duration_s <= 0:
   raise ValueError('Giới hạn thời gian tìm lịch phải dương')
  upper = min(max_points - 1, math.floor(max_duration_s * 1000000 / interval_us))
  if upper < minimum_segments:
   raise ValueError('Không có lịch ngắn hơn ứng viên hiện tại')
  if not checked_candidate(upper):
   raise ValueError('Không có lịch ngắn hơn ứng viên hiện tại')
  if smart_start > upper or checked_candidate(smart_start):
   smart_start = minimum_segments
 else:
  if smart_start > minimum_segments and smart_start < max_points and checked_candidate(smart_start):
   smart_start = minimum_segments
  elif smart_start >= max_points:
   smart_start = minimum_segments
  upper = smart_start
  step = 1
  while not checked_candidate(upper):
   if upper >= max_points - 1:
    raise ValueError('Tự tính T cần quá 100000 mẫu; kiểm tra lại đường đi hoặc tỉ số STEP/độ')
   smart_start = upper + 1
   upper = min(max_points - 1, max(upper + 1, upper + step))
   step = min(step * 2, 4096)
 lo_b, hi_b = (smart_start, upper)
 while lo_b < hi_b:
  mid_b = (lo_b + hi_b) // 2
  if checked_candidate(mid_b):
   hi_b = mid_b
  else:
   lo_b = mid_b + 1
 best = hi_b
 for count in range(max(smart_start, best - 4), best):
  if checked_candidate(count):
   best = count
   break
 upper = best
 times, angles, _ = candidate_for(upper)
 angles, _, _ = _repair_quantized_targets_and_angles(angles, scales_array, interval_us, rate_limits, accel_limits, check_cont_after=True)
 points = list(zip(times.tolist(), *angles.T.tolist()))
 return (points, list(to_segments(points, scales, max_rate=rate_limits, max_accel=accel_limits, allow_above_hardware=allow_above_hardware)))
def _adaptive_scurve_min_dur_and_ramp(delta, rate, accel, floor_dur=0.04, _sqrt=math.sqrt):
 """Compute analytical minimum C2 S-Curve Cruise duration & optimal ramp_frac in [0.06, 0.50] for synchronization across 6 axes."""
 active = delta > 0
 if not np.any(active):
  def _const_ramp(_t):
   return 0.50
  return (float(floor_dur), _const_ramp)
 d_a = delta[active].astype(np.float64)
 r_a = np.maximum(rate[active].astype(np.float64), 1e-09)
 a_a = np.maximum(accel[active].astype(np.float64), 1e-09)
 t_q = float(np.maximum(1.875 * d_a / r_a, np.sqrt(5.7735026919 * d_a / a_a)).max())
 t_acc_v = 1.875 * (r_a / a_a)
 t_c = float(np.maximum(d_a / (0.94 * r_a), d_a / r_a + t_acc_v).max())
 t_opt = max(float(floor_dur), min(t_q, t_c))
 def _ramp_at(T_cur):
  t_use = max(float(T_cur), 1e-09)
  r_hi_v = min(0.50, float((1.0 - d_a / (r_a * t_use)).min()))
  c_q_a = float((5.7735026919 * d_a / (a_a * t_use * t_use)).max())
  if r_hi_v >= 0.499999 and c_q_a <= 1.0 + 1e-09:
   return 0.50
  c_a = float((1.875 * d_a / (a_a * t_use * t_use)).max())
  if c_a <= 0.25:
   r_lo_a = max(0.06, 0.5 * (1.0 - _sqrt(max(0.0, 1.0 - 4.0 * c_a))))
   r_up = min(0.50, max(0.06, r_hi_v))
   return 0.5 * (r_lo_a + r_up) if r_lo_a <= r_up else min(0.50, r_lo_a)
  return 0.50
 return (t_opt, _ramp_at)


def _quintic_transition(start, target, scales, max_rate, max_accel, interval_us=30000, *, allow_above_hardware=False, _ceil=math.ceil):
 """Build the quickest quantized, zero-veloc"""
 _asarray, _f64, _int64, _abs, _rint, _flatnonzero, _all, _any, _max, _sqrt, _zeros, _arange, _diff, _maximum, _where = (np.asarray, np.float64, np.int64, np.abs, np.rint, np.flatnonzero, np.all, np.any, np.max, np.sqrt, np.zeros, np.arange, np.diff, np.maximum, np.where)
 start_arr = start if isinstance(start, np.ndarray) and start.dtype == _f64 else _asarray(start, dtype=_f64)
 target_arr = target if isinstance(target, np.ndarray) and target.dtype == _f64 else _asarray(target, dtype=_f64)
 scales_arr = scales if isinstance(scales, np.ndarray) and scales.dtype == _f64 else _asarray(scales, dtype=_f64)
 delta_steps = _abs(_rint(target_arr * scales_arr) - _rint(start_arr * scales_arr))
 rate = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 if not allow_above_hardware:
  _check_firmware_caps(rate, accel)
 allowance = accel * interval_us / 1000000 + 1000000.0 / interval_us
 if _all(delta_steps == 0):
  points = [(0.0, *map(float, start_arr)), (0.002, *map(float, target_arr))]
  segments = list(to_segments(points, scales, max_rate=rate, max_accel=accel, allow_above_hardware=allow_above_hardware))
  return (points, segments)
 min_rate_for_grid = 1000000.0 / 60000.0
 low_rate = _flatnonzero((delta_steps >= 1) & (rate < min_rate_for_grid - 1e-09))
 if len(low_rate):
  axes_lr = ', '.join(str(int(a) + 1) for a in low_rate)
  raise ValueError(f'Trục {axes_lr}: giới hạn motor quá thấp cho lưới chuyển tiếp 60 ms: một STEP/đoạn cần ít nhất {min_rate_for_grid:.2f} STEP/s')
 if float(np.min(rate[delta_steps >= 1])) < 1000000.0 / interval_us - 1e-09:
  req_us = int(math.ceil(1000000.0 / max(float(np.min(rate[delta_steps >= 1])), 1e-09) / 10.0)) * 10
  interval_us = min(60000, max(interval_us, req_us))
  allowance = accel * interval_us / 1000000 + 1000000.0 / interval_us
 duration, _ramp_at = _adaptive_scurve_min_dur_and_ramp(delta_steps, rate, accel, floor_dur=max(0.04, 2.0 * interval_us / 1000000.0))
 ticks_lo = max(2, _ceil(duration * 1000000 / interval_us))
 dq = target_arr - start_arr
 dt_s = interval_us / 1000000
 inv_dt = 1000000.0 / interval_us
 rate_step_cap = rate * interval_us + 1e-09
 rate_step_cap_2d = rate_step_cap[None, :]
 cont_rate_tol_2d = (rate + 1e-09)[None, :]
 allowance_tol = allowance + 1e-09
 allowance_tol_2d = allowance_tol[None, :]
 cont_allowance_tol = allowance_tol
 cont_allowance_tol_2d = cont_allowance_tol[None, :]
 start_2d = start_arr[None, :]
 dq_2d = dq[None, :]
 zero_row = _zeros((1, 6), dtype=_f64)
 zero_row_i = _zeros((1, 6), dtype=_int64)
 rate_i_2d = np.floor(rate + 1e-09).astype(_int64)[None, :]
 accel_i = np.floor(accel + 1e-09).astype(_int64)
 allow_c_i = (accel_i * interval_us) // 1000000 + (1000000 // interval_us)
 allow_c_2d = allow_c_i[None, :]
 def _eval_ticks(tk):
  times = _arange(tk + 1, dtype=_f64) * dt_s
  u = times / times[-1]
  blend = _scurve_cruise_u(u, ramp_frac=_ramp_at(times[-1]))
  angles = start_2d + blend[:, None] * dq_2d
  angles[0], angles[-1] = (start_arr, target_arr)
  cont_steps = angles * scales_arr
  cont_rates = _diff(cont_steps, axis=0) * inv_dt
  if _any(_abs(cont_rates) > cont_rate_tol_2d):
   return None
  cont_changes = _diff(cont_rates, axis=0, prepend=zero_row)
  if _any(_abs(cont_changes) > cont_allowance_tol_2d) or _any(_abs(cont_rates[-1]) > cont_allowance_tol):
   return None
  targets = _rint(cont_steps).astype(_int64)
  deltas = _diff(targets, axis=0)
  abs_deltas = _abs(deltas)
  if _any(abs_deltas * 1000000 > rate_step_cap_2d):
   return None
  rates_step = deltas * inv_dt
  changes = _diff(rates_step, axis=0, prepend=zero_row)
  if _any(_abs(changes) > allowance_tol_2d) or _any(_abs(rates_step[-1]) > allowance_tol):
   return None
  abs_rate_c_i = (abs_deltas * 1000000) // interval_us
  if _any(abs_rate_c_i > rate_i_2d):
   return None
  rate_c_i = np.sign(deltas) * abs_rate_c_i
  changes_c_i = _diff(rate_c_i, axis=0, prepend=zero_row_i)
  if _any(_abs(changes_c_i) > allow_c_2d) or _any(_abs(rate_c_i[-1]) > allow_c_i):
   return None
  return (times, angles)
 lo = ticks_lo
 hi = lo
 step = 1
 res_hi = _eval_ticks(hi)
 while res_hi is None and hi < ticks_lo + 10000:
  lo = hi + 1
  hi = min(ticks_lo + 10000, hi + step)
  step = min(step * 2, 1024)
  res_hi = _eval_ticks(hi)
 if res_hi is not None:
  while lo < hi:
   mid = (lo + hi) // 2
   res_mid = _eval_ticks(mid)
   if res_mid is not None:
    hi = mid
    res_hi = res_mid
   else:
    lo = mid + 1
  for tk_check in range(max(ticks_lo, hi - 3), hi):
   res_c = _eval_ticks(tk_check)
   if res_c is not None:
    hi = tk_check
    res_hi = res_c
    break
  for tk in range(hi, ticks_lo + 10001):
   res_cur = res_hi if tk == hi else _eval_ticks(tk)
   if res_cur is None:
    continue
   times, angles = res_cur
   points = list(zip(times.tolist(), *angles.T.tolist()))
   try:
    segments = list(to_segments(points, scales, max_rate=rate, max_accel=accel, allow_above_hardware=allow_above_hardware))
    return (points, segments)
   except MotionLimitError:
    continue
 raise ValueError('Không tìm được đoạn chuyển tiếp d/d2 thỏa giới hạn sáu trục')
def _scurve_cruise_u(w_norm, ramp_frac=0.18):
 """Normalized C2 S-Curve with constant-speed cruise phase: u(0)=0, u(1)=1, v(0)=a(0)=v(1)=a(1)=0."""
 _asarray, _f64, _clip, _where = (np.asarray, np.float64, np.clip, np.where)
 w = w_norm if isinstance(w_norm, np.ndarray) and w_norm.dtype == _f64 else _asarray(w_norm, dtype=_f64)
 w_c = _clip(w, 0.0, 1.0)
 r = float(_clip(ramp_frac, 0.05, 0.5))
 if r >= 0.499999:
  u = w_c * w_c * w_c * (10.0 + w_c * (-15.0 + 6.0 * w_c))
 else:
  inv_r = 1.0 / r
  xi_a = _clip(w_c * inv_r, 0.0, 1.0)
  xi_d = _clip((1.0 - w_c) * inv_r, 0.0, 1.0)
  int_a = r * (xi_a * xi_a * xi_a * xi_a) * (2.5 + xi_a * (-3.0 + xi_a))
  int_c = 0.5 * r + (w_c - r)
  int_d = (1.0 - r) - r * (xi_d * xi_d * xi_d * xi_d) * (2.5 + xi_d * (-3.0 + xi_d))
  u = _where(w_c < r, int_a, _where(w_c <= 1.0 - r, int_c, int_d)) / (1.0 - r)
 u = _clip(u, 0.0, 1.0)
 if u.ndim >= 1 and len(u) >= 2:
  if w_c[0] <= 0.0:
   u[0] = 0.0
  if w_c[-1] >= 1.0:
   u[-1] = 1.0
 return u
def _build_lookahead_arclength_u(w_norm, knot_u, q_deg, p_xyz=None, ramp_frac=0.18, v_floor=0.28):
 """Curvature & sharp-corner velocity look-ahead combined with C2 S-Curve cruise profile."""
 u_span = float(len(q_deg) - 1)
 if len(q_deg) < 3 or len(w_norm) < 3:
  u_out = u_span * _scurve_cruise_u(w_norm, ramp_frac=ramp_frac)
  u_out[0], u_out[-1] = (0.0, u_span)
  return u_out
 n_knots = len(q_deg)
 v_cap = np.ones(n_knots, dtype=np.float64)
 du_knot = np.maximum(np.diff(knot_u), 1e-06)
 dq_knot = np.diff(q_deg, axis=0)
 slope_q = dq_knot / du_knot[:, None]
 d_slope = np.abs(np.diff(slope_q, axis=0))
 ds_mid = 0.5 * (du_knot[:-1] + du_knot[1:])
 kappa_q = np.max(d_slope, axis=1) / np.maximum(ds_mid, 1e-06)
 med_kappa = float(np.median(kappa_q)) if len(kappa_q) else 0.0
 ref_kappa = max(med_kappa * 4.0, 12.0)
 dq_norm = np.maximum(np.linalg.norm(dq_knot, axis=1), 1e-09)
 u_q = dq_knot / dq_norm[:, None]
 cos_th_joint = np.clip(np.sum(u_q[:-1] * u_q[1:], axis=1), -1.0, 1.0)
 if p_xyz is not None and len(p_xyz) == n_knots:
  dp = np.diff(p_xyz, axis=0)
  dp_len = np.linalg.norm(dp, axis=1)
  dp_norm = np.maximum(dp_len, 1e-09)
  u_vec = dp / dp_norm[:, None]
  cos_th_xyz = np.clip(np.sum(u_vec[:-1] * u_vec[1:], axis=1), -1.0, 1.0)
  has_xyz = (dp_len[:-1] > 1e-06) & (dp_len[1:] > 1e-06)
  cos_th = np.where(has_xyz, np.minimum(cos_th_xyz, cos_th_joint), cos_th_joint)
 else:
  cos_th = cos_th_joint
 for k in range(1, n_knots - 1):
  c_val = float(cos_th[k - 1])
  kq_val = float(kappa_q[k - 1])
  f_corner = 1.0
  if c_val <= 0.15:
   v_sharp = max(0.03, min(float(v_floor) * 0.14, 0.04))
   t_sharp = min(1.0, max(0.0, (0.15 - c_val) / 0.15))
   f_corner = v_sharp + (max(0.08, float(v_floor) * 0.45) - v_sharp) * (1.0 - t_sharp)
  elif c_val < 0.92:
   turn_severity = min(1.0, max(0.0, (0.92 - c_val) / 0.77))
   v_mid_floor = max(0.08, min(float(v_floor), 0.18))
   f_corner = max(v_mid_floor, 1.0 - (1.0 - v_mid_floor) * (turn_severity * turn_severity * (3.0 - 2.0 * turn_severity)))
  f_curv = 1.0 / math.sqrt(1.0 + max(0.0, kq_val / ref_kappa) ** 2)
  v_cap[k] = min(1.0, f_corner, max(min(float(v_floor), f_corner), f_curv))
 if p_xyz is not None and len(p_xyz) == n_knots:
  dp_xy = np.hypot(dp[:, 0], dp[:, 1])
  dp_z = np.abs(dp[:, 2])
  for k in range(1, n_knots - 1):
   if (dp_len[k - 1] > 1e-06) != (dp_len[k] > 1e-06):
    v_cap[k] = min(v_cap[k], 0.12)
   z_to_xy = (dp_z[k - 1] > 1.8 * dp_xy[k - 1]) and (dp_xy[k] > 1.8 * dp_z[k])
   xy_to_z = (dp_xy[k - 1] > 1.8 * dp_z[k - 1]) and (dp_z[k] > 1.8 * dp_xy[k])
   if z_to_xy or xy_to_z:
    v_cap[k] = min(v_cap[k], 0.032)
    if k - 1 >= 1:
     v_cap[k - 1] = min(v_cap[k - 1], 0.08)
    if k + 1 < n_knots - 1:
     v_cap[k + 1] = min(v_cap[k + 1], 0.08)
  for k in range(1, n_knots - 2):
   z_to_xy_2 = (dp_z[k - 1] > 1.8 * dp_xy[k - 1]) and (dp_xy[k + 1] > 1.8 * dp_z[k + 1])
   xy_to_z_2 = (dp_xy[k - 1] > 1.8 * dp_z[k - 1]) and (dp_z[k + 1] > 1.8 * dp_xy[k + 1])
   c_2step = float(np.sum(u_vec[k - 1] * u_vec[k + 1])) if (dp_len[k - 1] > 1e-06 and dp_len[k + 1] > 1e-06) else float(np.sum(u_q[k - 1] * u_q[k + 1]))
   if z_to_xy_2 or xy_to_z_2 or (c_2step <= 0.15 and min(float(cos_th[k - 1]), float(cos_th[k])) <= 0.35):
    v_cap[k] = min(v_cap[k], 0.032)
    v_cap[k + 1] = min(v_cap[k + 1], 0.032)
    if k - 1 >= 1:
     v_cap[k - 1] = min(v_cap[k - 1], 0.09)
    if k + 2 < n_knots - 1:
     v_cap[k + 2] = min(v_cap[k + 2], 0.09)
 if np.all(v_cap >= 0.995):
  u_out = u_span * _scurve_cruise_u(w_norm, ramp_frac=ramp_frac)
  u_out[0], u_out[-1] = (0.0, u_span)
  return u_out
 a_lat = 0.08 + 2.4 / max(u_span, 4.0)
 for k in range(1, n_knots):
  v_cap[k] = min(v_cap[k], math.sqrt(v_cap[k - 1] * v_cap[k - 1] + 2.0 * a_lat * du_knot[k - 1]))
 for k in range(n_knots - 2, -1, -1):
  v_cap[k] = min(v_cap[k], math.sqrt(v_cap[k + 1] * v_cap[k + 1] + 2.0 * a_lat * du_knot[k]))
 if n_knots >= 5:
  v_smooth = v_cap.copy()
  n_sp = 6 if n_knots >= 80 else 4
  for _sp in range(n_sp):
   v_nb = 0.25 * v_smooth[:-2] + 0.50 * v_smooth[1:-1] + 0.25 * v_smooth[2:]
   v_smooth[1:-1] = np.where(v_cap[1:-1] < 0.06, np.minimum(v_smooth[1:-1], v_nb), np.minimum(v_cap[1:-1], 0.45 * v_smooth[1:-1] + 0.55 * v_nb))
  v_cap = np.clip(v_smooth, 0.025, 1.0)
 w_c = np.clip(np.asarray(w_norm, dtype=np.float64), 0.0, 1.0)
 r = float(np.clip(ramp_frac, 0.05, 0.5))
 u_grid = np.unique(np.concatenate([np.linspace(0.0, u_span, max(512, n_knots * 16), dtype=np.float64), np.clip(np.asarray(knot_u, dtype=np.float64), 0.0, u_span)]))
 if n_knots >= 3 and np.all(np.diff(knot_u) > 0.0):
  try:
   from scipy.interpolate import PchipInterpolator
   v_grid_raw = PchipInterpolator(knot_u, v_cap)(u_grid)
  except Exception:
   v_grid_raw = np.interp(u_grid, knot_u, v_cap)
 else:
  v_grid_raw = np.interp(u_grid, knot_u, v_cap)
 v_grid = np.maximum(v_grid_raw, 0.025)
 du_grid = np.diff(u_grid)
 inv_v = 1.0 / v_grid
 g_cum = np.empty(len(u_grid), dtype=np.float64)
 g_cum[0] = 0.0
 np.cumsum(0.5 * (inv_v[:-1] + inv_v[1:]) * du_grid, out=g_cum[1:])
 g_norm = g_cum / max(float(g_cum[-1]), 1e-300)
 g_norm[0], g_norm[-1] = (0.0, 1.0)
 s_target = _scurve_cruise_u(w_c, ramp_frac=r)
 u_out = np.interp(s_target, g_norm, u_grid)
 np.clip(u_out, 0.0, u_span, out=u_out)
 u_out[0], u_out[-1] = (0.0, u_span)
 return u_out
def _subdivide_blended_stroke(p_blend, rpy_blend, rows_blend, spacing_mm, old):
 """Chia min cac doan thang > spacing_mm ma van giu nguyen cac diem cong G2."""
 p_in = np.asarray(p_blend, dtype=np.float64)
 r_in = np.asarray(rpy_blend, dtype=np.float64)
 n_in = len(p_in)
 if n_in <= 2:
  return old.tao_d1_theo_buoc(p_in, r_in, rows_blend, spacing_mm)
 rot_rad = old._so3_segment_angles_rad(r_in)
 rot_deg = np.degrees(rot_rad)
 dp = np.diff(p_in, axis=0)
 seg_eu = np.linalg.norm(dp, axis=1)
 seg_se3 = np.hypot(seg_eu, rot_deg)
 step_lim = max(float(spacing_mm), 0.25)
 const_rpy = bool(np.all(rot_deg <= 1e-09))
 pts_out = [p_in[0]]
 rpy_out = [r_in[0]]
 for i in range(n_in - 1):
  if seg_se3[i] <= 1e-09:
   continue
  n_sub = max(1, int(math.ceil(float(seg_se3[i]) / step_lim)))
  if n_sub == 1:
   pts_out.append(p_in[i + 1])
   rpy_out.append(r_in[i + 1])
  else:
   fracs = np.arange(1, n_sub, dtype=np.float64) / float(n_sub)
   for tf in fracs:
    pts_out.append(p_in[i] * (1.0 - tf) + p_in[i + 1] * tf)
   if const_rpy:
    for _tf in fracs:
     rpy_out.append(r_in[i])
   else:
    r_subs = _slerp_pair_seq(r_in[i], r_in[i + 1], fracs, False, old)
    for r_sub in r_subs:
     rpy_out.append(r_sub)
   pts_out.append(p_in[i + 1])
   rpy_out.append(r_in[i + 1])
 p_arr = np.ascontiguousarray(pts_out, dtype=np.float64)
 r_arr = np.ascontiguousarray(rpy_out, dtype=np.float64)
 dists = np.linalg.norm(np.diff(p_arr, axis=0), axis=1) if len(p_arr) > 1 else np.zeros(0, dtype=np.float64)
 d_se3 = np.hypot(dists, np.degrees(old._so3_segment_angles_rad(r_arr))) if len(p_arr) > 1 else np.zeros(0, dtype=np.float64)
 s_cum = np.zeros(len(p_arr), dtype=np.float64)
 if len(dists):
  np.cumsum(dists, out=s_cum[1:])
 return {
  'P': p_arr,
  'RPY': r_arr,
  'distances': dists,
  'distances_se3': d_se3,
  's_mm': s_cum,
  't': s_cum / max(float(s_cum[-1]), 1e-12),
  'input_P': p_in,
  'input_RPY': r_in,
  'input_rows': list(rows_blend) if rows_blend is not None else list(range(2, 2 + n_in)),
  'labels': [f'B{k + 1}' for k in range(len(p_arr))],
  'waypoint_indices': list(range(len(p_arr))),
  'remainder': 0.0,
  'remainder_end': '',
 }


def _smooth_boxcar_c3_ends(arr, k_end=10):
 """Cascade interior edge-padded boxcars with raised-cosine^1.5 zero-vel/accel endpoint taper preserving sum."""
 out = np.asarray(arr, dtype=np.float64).copy()
 m = len(out)
 if m < 4:
  return out
 tot = float(np.sum(out))
 for w in (7, 5, 3):
  if w >= m:
   continue
  pl = w // 2
  pr = w - 1 - pl
  padded = np.pad(out, (pl, pr), mode='edge')
  cs = np.empty(m + w, dtype=np.float64)
  cs[0] = 0.0
  np.cumsum(padded, out=cs[1:])
  out = (cs[w:] - cs[:-w]) / float(w)
 kr = min(int(k_end), max(4, m // 3))
 u = (np.arange(kr, dtype=np.float64) + 0.5) / float(kr)
 ramp = (0.5 * (1.0 - np.cos(math.pi * u))) ** 1.5
 out[:kr] *= ramp
 out[-kr:] *= ramp[::-1]
 s_sum = float(np.sum(out))
 if s_sum > 1e-12 and tot > 0.0:
  out *= (tot / s_sum)
 return out


def _round_corners_dual_g2_d2(pts, rpys):
 """Universal dual-regime G2 quintic Bezier corner rounding: smooth airborne arches + micro paper corner conditioning."""
 n = len(pts)
 if n < 3:
  return pts, rpys
 z_lo = float(np.min(pts[:, 2]))
 z_hi = float(np.max(pts[:, 2]))
 z_air_thresh = z_lo + max(2.0, 0.35 * max(0.0, z_hi - z_lo))
 out_p = [pts[0].copy()]
 out_r = [rpys[0].copy()]
 for k in range(1, n - 1):
  p0, p1, p2 = pts[k - 1], pts[k], pts[k + 1]
  v1 = p1 - p0
  v2 = p2 - p1
  l1 = float(math.sqrt(float(v1[0] * v1[0] + v1[1] * v1[1] + v1[2] * v1[2])))
  l2 = float(math.sqrt(float(v2[0] * v2[0] + v2[1] * v2[1] + v2[2] * v2[2])))
  if l1 < 1e-06 or l2 < 1e-06 or float(np.max(np.abs(rpys[k - 1] - rpys[k]))) > 1e-06 or float(np.max(np.abs(rpys[k] - rpys[k + 1]))) > 1e-06:
   out_p.append(p1.copy())
   out_r.append(rpys[k].copy())
   continue
  cos_th = max(-1.0, min(1.0, float(v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2]) / (l1 * l2)))
  z_min_nbr = min(float(p0[2]), float(p1[2]), float(p2[2]))
  dp1_xy = math.hypot(float(v1[0]), float(v1[1]))
  dp2_xy = math.hypot(float(v2[0]), float(v2[1]))
  z_turn = (abs(float(v1[2])) > 2.0 * dp1_xy and dp2_xy > 2.0 * abs(float(v2[2]))) or (dp1_xy > 2.0 * abs(float(v1[2])) and abs(float(v2[2])) > 2.0 * dp2_xy)
  is_air = (float(p1[2]) >= z_air_thresh and z_min_nbr >= z_lo + 1.5)
  if z_turn and not is_air:
   out_p.append(p1.copy())
   out_r.append(rpys[k].copy())
   continue
  if is_air and cos_th < 0.80:
   max_dev = 2.5
   n_sub = 9
  elif (not is_air) and (0.20 <= cos_th < 0.94):
   max_dev = 0.055
   n_sub = 5
  else:
   out_p.append(p1.copy())
   out_r.append(rpys[k].copy())
   continue
  sin_half = math.sqrt(max(1e-06, 0.5 * (1.0 - cos_th)))
  d = min(0.35 * l1, 0.35 * l2, max_dev / max(1e-06, 0.375 * sin_half), 4.5 if is_air else 1.2)
  if d < (0.4 if is_air else 0.08):
   out_p.append(p1.copy())
   out_r.append(rpys[k].copy())
   continue
  t1 = v1 / l1
  t2 = v2 / l2
  pa = p1 - t1 * d
  pb = p1 + t2 * d
  c0, c1, c2 = pa, pa + 0.4 * d * t1, pa + 0.8 * d * t1
  c3, c4, c5 = pb - 0.8 * d * t2, pb - 0.4 * d * t2, pb
  out_p.append(pa.copy())
  out_r.append(rpys[k].copy())
  for u in np.linspace(0.0, 1.0, n_sub)[1:-1]:
   om = 1.0 - u
   b = (om ** 5) * c0 + 5.0 * (om ** 4) * u * c1 + 10.0 * (om ** 3) * (u ** 2) * c2 + 10.0 * (om ** 2) * (u ** 3) * c3 + 5.0 * om * (u ** 4) * c4 + (u ** 5) * c5
   out_p.append(b)
   out_r.append(rpys[k].copy())
  out_p.append(pb.copy())
  out_r.append(rpys[k].copy())
 out_p.append(pts[-1].copy())
 out_r.append(rpys[-1].copy())
 return np.asarray(out_p, dtype=np.float64), np.asarray(out_r, dtype=np.float64)


def _vertex_preserving_subdivide_d2(pts, rpys, spacing_mm=2.0, old_mod=None):
 """Subdivide long Cartesian segments while keeping every exact input vertex and G2 corner knot."""
 n = len(pts)
 dp = np.diff(pts, axis=0)
 dl = np.linalg.norm(dp, axis=1)
 out_p = [pts[0]]
 out_r = [rpys[0]]
 z_lo = float(np.min(pts[:, 2]))
 z_air = z_lo + max(0.5, 0.25 if z_lo >= -0.05 else 3.2)
 for i in range(n - 1):
  d = float(dl[i])
  step = spacing_mm if (pts[i, 2] > z_air or pts[i + 1, 2] > z_air) else min(spacing_mm, 0.75)
  m = max(1, int(math.ceil(d / max(step, 0.2))))
  if m > 1:
   t_u = np.linspace(0.0, 1.0, m + 1)[1:]
   out_p.extend(pts[i] + t_u[:, None] * (pts[i + 1] - pts[i]))
   out_r.extend(rpys[i] + t_u[:, None] * (rpys[i + 1] - rpys[i]))
  else:
   out_p.append(pts[i + 1])
   out_r.append(rpys[i + 1])
 P = np.ascontiguousarray(out_p, dtype=np.float64)
 RPY = np.ascontiguousarray(out_r, dtype=np.float64)
 dists = np.linalg.norm(np.diff(P, axis=0), axis=1) if len(P) > 1 else np.zeros(0, dtype=np.float64)
 d_se3 = old_mod._se3_segment_lengths_and_arc(P, RPY)[0] if (old_mod is not None and len(P) > 1) else dists
 return {'P': P, 'RPY': RPY, 'distances': dists, 'distances_se3': d_se3}


def _build_phase_plane_blended_d1(p_pts, q_deg, scales, rates, accels, dt_us, q_min_do, q_max_do, *, allow_above_hardware=False, comfort_c23_caps=None):
 """Build C2/C3 jerk-bounded arc-time parameterized d1 trajectory with sub-stroke CubicSpline and local time polish."""
 pts = np.asarray(p_pts, dtype=np.float64)
 q_arr = np.asarray(q_deg, dtype=np.float64)
 n = len(pts)
 if n < 3 or len(q_arr) != n:
  return None
 dp = np.diff(pts, axis=0)
 dl = np.maximum(np.linalg.norm(dp, axis=1), 1e-06)
 if float(np.sum(dl)) <= 1e-06:
  return None
 u_dp = dp / dl[:, None]
 dp_xy = np.hypot(dp[:, 0], dp[:, 1])
 dp_z = np.abs(dp[:, 2])
 stops = [0]
 for k in range(1, n - 1):
  z_turn = (dp_z[k - 1] > 2.0 * dp_xy[k - 1] and dp_xy[k] > 2.0 * dp_z[k]) or (dp_xy[k - 1] > 2.0 * dp_z[k - 1] and dp_z[k] > 2.0 * dp_xy[k])
  if z_turn or float(np.dot(u_dp[k - 1], u_dp[k])) < 0.35:
   stops.append(k)
 stops.append(n - 1)
 scales_arr = np.asarray(scales, dtype=np.float64)
 rates_arr = np.asarray(rates, dtype=np.float64)
 accels_arr = np.asarray(accels, dtype=np.float64)
 eff_comfort = (not bool(allow_above_hardware)) if comfort_c23_caps is None else bool(comfort_c23_caps)
 if eff_comfort:
  a_joint_cap = np.minimum(accels_arr * 0.65 / scales_arr, 34.0)
  j_joint_cap = 340.0
 else:
  a_joint_cap = accels_arr * 0.65 / scales_arr
  j_joint_cap = max(340.0, float(np.median(accels_arr / scales_arr)) * 12.0)
 v_joint_cap = rates_arr * 0.90 / scales_arr
 t_blocks = []
 q_blocks = []
 t_cursor = 0.0
 dt_step = min(max(float(dt_us) * 1e-06, 0.005), 0.01)
 from scipy.interpolate import CubicSpline
 for b_idx in range(len(stops) - 1):
  i0, i1 = stops[b_idx], stops[b_idx + 1]
  if i1 <= i0:
   continue
  p_sub = pts[i0:i1 + 1]
  q_sub = q_arr[i0:i1 + 1]
  dl_s = np.maximum(np.linalg.norm(np.diff(p_sub, axis=0), axis=1), 1e-06)
  s_raw = np.zeros(len(p_sub), dtype=np.float64)
  np.cumsum(dl_s, out=s_raw[1:])
  L_sub = float(s_raw[-1])
  if len(p_sub) == 2 or L_sub < 0.05:
   dq = np.abs(q_sub[-1] - q_sub[0])
   t_req = max(
    0.08,
    float(np.max(1.875 * dq / np.maximum(v_joint_cap, 1e-06))),
    float(np.max(np.sqrt(5.77350269 * dq / np.maximum(a_joint_cap, 1e-06)))),
    float(np.max(np.cbrt(60.0 * dq / j_joint_cap))),
   )
   m_st = max(8, int(math.ceil(t_req / dt_step)))
   T_b = m_st * dt_step
   tau = np.linspace(0.0, 1.0, m_st + 1)
   qb = q_sub[0] + (tau ** 3 * (10.0 - 15.0 * tau + 6.0 * tau ** 2))[:, None] * (q_sub[-1] - q_sub[0])
   tb = t_cursor + np.linspace(0.0, T_b, m_st + 1)
   t_blocks.append(tb if b_idx == 0 else tb[1:])
   q_blocks.append(qb if b_idx == 0 else qb[1:])
   t_cursor += T_b
   continue
  keep_s = [0]
  for kk in range(1, len(s_raw) - 1):
   if s_raw[kk] - s_raw[keep_s[-1]] >= 0.30:
    keep_s.append(kk)
  keep_s.append(len(s_raw) - 1)
  if len(keep_s) > 2 and s_raw[keep_s[-1]] - s_raw[keep_s[-2]] < 0.15:
   keep_s.pop(-2)
  s_clean = s_raw[keep_s]
  q_clean = q_sub[keep_s]
  if len(s_clean) == 2:
   dq = np.abs(q_sub[-1] - q_sub[0])
   t_req = max(
    0.08,
    float(np.max(1.875 * dq / np.maximum(v_joint_cap, 1e-06))),
    float(np.max(np.sqrt(5.77350269 * dq / np.maximum(a_joint_cap, 1e-06)))),
    float(np.max(np.cbrt(60.0 * dq / j_joint_cap))),
   )
   m_st = max(8, int(math.ceil(t_req / dt_step)))
   T_b = m_st * dt_step
   tau = np.linspace(0.0, 1.0, m_st + 1)
   qb = q_sub[0] + (tau ** 3 * (10.0 - 15.0 * tau + 6.0 * tau ** 2))[:, None] * (q_sub[-1] - q_sub[0])
   tb = t_cursor + np.linspace(0.0, T_b, m_st + 1)
   t_blocks.append(tb if b_idx == 0 else tb[1:])
   q_blocks.append(qb if b_idx == 0 else qb[1:])
   t_cursor += T_b
   continue
  cs_q = CubicSpline(s_clean, q_clean, axis=0, bc_type='not-a-knot')
  n_uni = max(len(s_clean), min(2000, int(math.ceil(L_sub / 0.35)) + 1))
  s_uni = np.linspace(0.0, L_sub, n_uni)
  qp_u = cs_q(s_uni, 1)
  qpp_u = cs_q(s_uni, 2)
  qppp_u = cs_q(s_uni, 3)
  v_s = np.minimum(
   np.min(v_joint_cap[None, :] / np.maximum(np.abs(qp_u), 1e-06), axis=1),
   np.minimum(
    np.min(np.sqrt(a_joint_cap[None, :] / np.maximum(np.abs(qpp_u), 1e-06)), axis=1),
    np.min(np.cbrt(j_joint_cap / np.maximum(np.abs(qppp_u), 1e-06)), axis=1),
   ),
  )
  v_s[0] = 0.0
  v_s[-1] = 0.0
  ds_u = float(s_uni[1] - s_uni[0])
  a_tan = np.min((a_joint_cap[None, :] * 0.90) / np.maximum(np.abs(qp_u), 1e-05), axis=1)
  for k in range(1, n_uni):
   v_s[k] = min(v_s[k], math.sqrt(max(0.0, v_s[k - 1] * v_s[k - 1] + 2.0 * min(a_tan[k - 1], a_tan[k]) * ds_u)))
  for k in range(n_uni - 2, -1, -1):
   v_s[k] = min(v_s[k], math.sqrt(max(0.0, v_s[k + 1] * v_s[k + 1] + 2.0 * min(a_tan[k], a_tan[k + 1]) * ds_u)))
  t_k = np.zeros(n_uni, dtype=np.float64)
  np.cumsum(ds_u / np.maximum(0.5 * (v_s[:-1] + v_s[1:]), 0.5), out=t_k[1:])
  T_est = max(float(t_k[-1]), 0.16)
  m_st = max(16, int(math.ceil(T_est / dt_step)))
  t_grid = np.linspace(0.0, m_st * dt_step, m_st + 1)
  s_raw_t = np.interp(t_grid, t_k * ((m_st * dt_step) / float(t_k[-1])), s_uni)
  ds_sm = _smooth_boxcar_c3_ends(np.maximum(np.diff(s_raw_t), 0.0), k_end=min(10, max(5, m_st // 3)))
  s_sm = np.zeros_like(t_grid)
  np.cumsum(ds_sm, out=s_sm[1:])
  s_sm[-1] = L_sub
  qb = cs_q(s_sm)
  for _it in range(10):
   vb = np.diff(qb, axis=0) / dt_step
   ab = np.diff(vb, axis=0) / dt_step
   jb = np.diff(ab, axis=0) / dt_step
   r_a_arr = np.max(np.abs(ab) / a_joint_cap[None, :], axis=1) if len(ab) else np.zeros(0)
   r_j_arr = np.max(np.abs(jb), axis=1) / j_joint_cap if len(jb) else np.zeros(0)
   max_ra = float(np.max(r_a_arr)) if len(r_a_arr) else 0.0
   max_rj = float(np.max(r_j_arr)) if len(r_j_arr) else 0.0
   if max_ra <= 1.01 and max_rj <= 1.01:
    break
   w_loc = np.ones(m_st, dtype=np.float64)
   if len(r_a_arr):
    ba = np.where(r_a_arr > 1.0, np.sqrt(np.maximum(r_a_arr, 1.0)), 1.0)
    w_loc[1:] = np.maximum(w_loc[1:], ba)
    w_loc[:-1] = np.maximum(w_loc[:-1], ba)
   if len(r_j_arr):
    bj = np.where(r_j_arr > 1.0, np.cbrt(np.maximum(r_j_arr, 1.0)), 1.0)
    w_loc[2:] = np.maximum(w_loc[2:], bj)
    w_loc[1:-1] = np.maximum(w_loc[1:-1], bj)
    w_loc[:-2] = np.maximum(w_loc[:-2], bj)
   for _ in range(5):
    wp = np.pad(w_loc, (2, 2), mode='edge')
    w_loc = (wp[:-4] + 2.0 * wp[1:-3] + 3.0 * wp[2:-2] + 2.0 * wp[3:-1] + wp[4:]) / 9.0
   t_stretch = np.zeros(m_st + 1, dtype=np.float64)
   np.cumsum(dt_step * w_loc, out=t_stretch[1:])
   T_new = float(t_stretch[-1])
   m_new = max(m_st + 1, int(math.ceil(T_new / dt_step)))
   t_new_grid = np.linspace(0.0, m_new * dt_step, m_new + 1)
   t_stretch_sc = t_stretch * ((m_new * dt_step) / T_new)
   s_interp = np.clip(CubicSpline(t_stretch_sc, s_sm, bc_type='clamped')(t_new_grid), 0.0, L_sub)
   s_interp[0], s_interp[-1] = 0.0, L_sub
   ds_sm = _smooth_boxcar_c3_ends(np.maximum(np.diff(s_interp), 0.0), k_end=min(10, max(5, m_new // 3)))
   s_sm = np.zeros(m_new + 1, dtype=np.float64)
   np.cumsum(ds_sm, out=s_sm[1:])
   s_sm[-1] = L_sub
   qb = cs_q(s_sm)
   t_grid = t_new_grid
   m_st = m_new
  T_b = float(t_grid[-1])
  tb = t_cursor + t_grid
  t_blocks.append(tb if b_idx == 0 else tb[1:])
  q_blocks.append(qb if b_idx == 0 else qb[1:])
  t_cursor += T_b
 if not t_blocks:
  return None
 t_all = np.concatenate(t_blocks)
 q_all = np.vstack(q_blocks)
 if np.all((q_arr >= q_min_do) & (q_arr <= q_max_do)):
  q_all = np.clip(q_all, q_min_do, q_max_do)
 q_all[0], q_all[-1] = (q_arr[0], q_arr[-1])
 return np.column_stack((np.rint(t_all * 1000000.0) * 1e-06, q_all))


def _infer_ppr_vec_from_scales(scales, fallback_ppr=MOTOR_STEP_PULSES_PER_REV):
 """Suy ra 6 giá trị STEP/vòng của Driver từ mảng 6 hệ số STEP/độ."""
 fb_tup = normalize_motor_ppr(fallback_ppr, name='fallback_ppr')
 if scales is None:
  return fb_tup
 try:
  sc_vals = [float(x) for x in scales]
 except (TypeError, ValueError):
  return fb_tup
 if len(sc_vals) != 6 or any((not math.isfinite(x)) or x <= 0.0 for x in sc_vals):
  return fb_tup
 return tuple(round(sc * 360.0 / float(gr), 6) for sc, gr in zip(sc_vals, _TS_GEAR_RATIOS))


def _infer_ppr_from_scales(scales, fallback_ppr=MOTOR_STEP_PULSES_PER_REV):
 """Suy ra độ phân giải STEP/vòng vô hướng của Driver HBS57 từ mảng 6 hệ số STEP/độ."""
 pprs = sorted(_infer_ppr_vec_from_scales(scales, fallback_ppr))
 med = pprs[2]
 if max(abs(p - med) for p in pprs) <= max(1e-03, 1e-03 * med):
  return float(round(med, 6))
 fb = normalize_motor_ppr(fallback_ppr, name='fallback_ppr')
 return float(fb[0])


def _resolve_ppr_hardware_caps(rates, accels, pulses_per_rev, allow_above_hardware, *, scales=None):
 """Kiểm tra trần vận tốc/gia tốc theo pulses_per_rev (vô hướng hoặc 6 trục) và trả về (ppr_val, eff_allow_hw)."""
 if pulses_per_rev is None:
  ppr_vec = _infer_ppr_vec_from_scales(scales, MOTOR_STEP_PULSES_PER_REV)
 else:
  ppr_vec = normalize_motor_ppr(pulses_per_rev, name='pulses_per_rev')
 ppr_val = float(max(ppr_vec))
 eff_allow_hw = bool(allow_above_hardware)
 if not eff_allow_hw:
  if ppr_val > 400.0:
   max_hw_rate = _TS_PVT_MAX_STEP_HZ
   for ax_i, (v_r, p_i) in enumerate(zip(rates, ppr_vec), 1):
    if v_r > max_hw_rate:
     raise ValueError(f'Trục {ax_i}: vận tốc {v_r:.0f} STEP/s vượt trần PVT {max_hw_rate:.0f} STEP/s ở {p_i:.0f} PPR')
   for ax_i, (v_a, p_i) in enumerate(zip(accels, ppr_vec), 1):
    max_hw_acc_i = PLANNING_ACCEL_LIMIT * (p_i / 400.0)
    if v_a > max_hw_acc_i:
     raise ValueError(f'Trục {ax_i}: gia tốc {v_a:.0f} STEP/s² vượt trần {max_hw_acc_i:.0f} STEP/s² ở {p_i:.0f} PPR')
   eff_allow_hw = True
  else:
   _check_firmware_caps(rates, accels)
 return (ppr_val, eff_allow_hw)


def _resolve_effective_limits_and_ppr(
 max_rate,
 max_accel,
 *,
 scales=None,
 pulses_per_rev=None,
 motor_ppr=None,
 allow_above_hardware=False,
 v_max_rps=None,
 a_max_rps2=None,
 max_step_hz=None,
):
 """Chuẩn hóa motor_ppr (vô hướng hoặc 6 trục) và tự động kẹp v_eff_rps[i] = min(v_max[i], max_step_hz / ppr_i)."""
 raw_rates = _axis_limits(max_rate, 'Giới hạn tốc độ STEP').copy()
 raw_accels = _axis_limits(max_accel, 'Giới hạn gia tốc STEP').copy()
 explicit_clamp = (motor_ppr is not None) or (v_max_rps is not None) or (a_max_rps2 is not None) or (max_step_hz is not None)
 if motor_ppr is not None:
  ppr_vec = normalize_motor_ppr(motor_ppr, name='motor_ppr')
 elif pulses_per_rev is not None:
  ppr_vec = normalize_motor_ppr(pulses_per_rev, name='pulses_per_rev')
 else:
  ppr_vec = _infer_ppr_vec_from_scales(scales, MOTOR_STEP_PULSES_PER_REV)
 ppr_arr = np.asarray(ppr_vec, dtype=np.float64)
 mixed_axes = (max(ppr_vec) - min(ppr_vec)) > max(1e-03, 1e-03 * min(ppr_vec))
 seq_ppr_kw = (pulses_per_rev is not None and not isinstance(pulses_per_rev, (int, float, str, bool)))
 if v_max_rps is not None:
  v_rps_arr = np.asarray(normalize_motor_ppr(v_max_rps, name='v_max_rps'), dtype=np.float64)
  raw_rates = v_rps_arr * ppr_arr
 if a_max_rps2 is not None:
  a_rps2_arr = np.asarray(normalize_motor_ppr(a_max_rps2, name='a_max_rps2'), dtype=np.float64)
  raw_accels = a_rps2_arr * ppr_arr
 if explicit_clamp or mixed_axes or seq_ppr_kw:
  if max_step_hz is not None:
   cap_rate = np.asarray(normalize_motor_ppr(max_step_hz, name='max_step_hz'), dtype=np.float64)
  elif not allow_above_hardware:
   cap_rate = np.full(6, float(STEP_LIMIT_HZ), dtype=np.float64)
  else:
   cap_rate = np.full(6, float(_TS_PVT_MAX_STEP_HZ), dtype=np.float64)
  v_rps_in = raw_rates / ppr_arr
  v_eff_rps = np.minimum(v_rps_in, cap_rate / ppr_arr)
  rates = np.minimum(raw_rates, v_eff_rps * ppr_arr)
  if not allow_above_hardware:
   accels = np.minimum(raw_accels, float(PLANNING_ACCEL_LIMIT))
   _check_firmware_caps(rates, accels)
   eff_allow_hw = False
  else:
   acc_cap = np.maximum(float(PLANNING_ACCEL_LIMIT), np.minimum(float(_TS_PVT_MAX_STEP_HZ), float(PLANNING_ACCEL_LIMIT) * (ppr_arr / 400.0)))
   accels = np.minimum(raw_accels, acc_cap)
   eff_allow_hw = True
  return (rates, accels, ppr_arr, float(np.max(ppr_arr)), eff_allow_hw)
 ppr_val, eff_allow_hw = _resolve_ppr_hardware_caps(raw_rates, raw_accels, pulses_per_rev, allow_above_hardware, scales=scales)
 return (raw_rates, raw_accels, ppr_arr, ppr_val, eff_allow_hw)


_SHAPER_ID_TO_MODE = {0: 'OFF', 1: 'ZV', 2: 'ZVD', 3: 'EI', 4: '2-MODE', 5: 'NOTCH'}
_SHAPER_MODE_TO_ID = {'OFF': 0, 'ZV': 1, 'ZVD': 2, 'EI': 3, '2-MODE': 4, 'NOTCH': 5}
_SHAPER_ALIAS_MAP = {
 'OFF': 'OFF', 'NONE': 'OFF', '0': 'OFF', 'ZV': 'ZV', 'ZV_SHAPER': 'ZV', '1': 'ZV',
 'ZVD': 'ZVD', 'ZVD_SHAPER': 'ZVD', '2': 'ZVD', 'EI': 'EI', 'EI_SHAPER': 'EI', '3': 'EI',
 '2-MODE': '2-MODE', '2MODE': '2-MODE', '2_MODE': '2-MODE', 'TWO_MODE': '2-MODE', 'TWO-MODE': '2-MODE',
 'TWO_MODE_ZVD': '2-MODE', 'TWO-MODE-ZVD': '2-MODE', '2MODE_ZVD': '2-MODE', '2-MODE-ZVD': '2-MODE', '4': '2-MODE',
 'NOTCH': 'NOTCH', 'NOTCH_ONLY': 'NOTCH', 'NOTCH-ONLY': 'NOTCH', 'BIQUAD': 'NOTCH', '5': 'NOTCH',
}


def _resolve_shaper_mode(enable_zvd, shaper_mode='ZVD'):
 """Chuẩn hóa cờ bật lọc & chế độ bộ lọc ('OFF'/'ZV'/'ZVD'/'EI'/'2-MODE'/'NOTCH' hoặc 0..5) tương thích ngược 100%."""
 is_int = isinstance(shaper_mode, int) and not isinstance(shaper_mode, bool)
 if is_int:
  if shaper_mode not in _SHAPER_ID_TO_MODE:
   raise ValueError(f'shaper_mode số nguyên phải nằm trong 0..5, nhận được {shaper_mode!r}')
  mode_up = _SHAPER_ID_TO_MODE[shaper_mode]
 else:
  raw_s = ('ZVD' if shaper_mode is None else str(shaper_mode).strip().upper()) or 'ZVD'
  mode_up = _SHAPER_ALIAS_MAP.get(raw_s)
  if mode_up is None:
   raise ValueError(f"shaper_mode phải là 'OFF', 'ZV', 'ZVD', 'EI', '2-MODE', 'NOTCH' (hoặc 0..5), nhận được {shaper_mode!r}")
 if mode_up == 'OFF':
  return (False, 'OFF')
 eff_on = (is_int or mode_up in ('ZV', 'EI', '2-MODE', 'NOTCH')) if enable_zvd is None else bool(enable_zvd)
 return (eff_on, mode_up if eff_on else 'OFF')


# Độ cứng xoắn tương đương tại đầu ra hộp số (Nm/rad) của 6 trục (18:70:100:33:21:1)
DEFAULT_TORSIONAL_STIFFNESS_NM_RAD = (9500.0, 7200.0, 5600.0, 2800.0, 2100.0, 1600.0)


def compute_gravity_torque_nm_batch(q_deg, *, payload_mass_kg=0.50, g_m_s2=9.80665):
 """Tính vector mô-men trọng trường giải tích 6-DOF chính xác khớp tuyệt đối dU/dq (<= 1.1e-7 N·m) theo khối lượng CAD SSOT."""
 from . import dh_thuan as _dht, thong_so_robot as _ts
 q_arr = np.asarray(q_deg, dtype=np.float64)
 is_1d = q_arr.ndim == 1
 if is_1d:
  if q_arr.shape != (6,):
   raise ValueError(f'q_deg 1D phải có shape (6,), nhận {q_arr.shape}')
  q_in = q_arr[None, :]
 elif q_arr.ndim == 2 and q_arr.shape[1] == 6:
  q_in = q_arr
 else:
  raise ValueError(f'q_deg phải có shape (N, 6) hoặc (6,), nhận {q_arr.shape}')
 if q_in.size == 0:
  return np.zeros((0, 6), dtype=np.float64)
 if not np.all(np.isfinite(q_in)):
  raise ValueError('q_deg chứa NaN hoặc Inf')
 q_rad = np.radians(q_in)
 pts_m = _dht.fk_all_joints_batch(q_rad, return_transforms=False) * 0.001
 o1_g, o2_g, o4_g, o6_g = (pts_m[:, 1], pts_m[:, 2], pts_m[:, 4], pts_m[:, 6])
 q1_g = q_rad[:, 0]
 q23_g = q_rad[:, 1] + q_rad[:, 2]
 q4_g = q_rad[:, 3]
 c1_g, s1_g = (np.cos(q1_g), np.sin(q1_g))
 c23_g, s23_g = (np.cos(q23_g), np.sin(q23_g))
 c4_g, s4_g = (np.cos(q4_g), np.sin(q4_g))
 # Trục khớp z_1 = z_2, z_3 (xoắn cẳng tay J4), z_4 (gập cổ tay J5) trong hệ quy chiếu đế
 z1x, z1y = (s1_g, -c1_g)
 z3x, z3y = (c1_g * s23_g, s1_g * s23_g)
 z4x = c4_g * s1_g - s4_g * (c1_g * c23_g)
 z4y = -c4_g * c1_g - s4_g * (s1_g * c23_g)
 # Khối lượng từng khâu theo bảng new5.json (Đế tĩnh Link 0 = 1.2641 kg; Link 1..6 = 16.7291 kg; Tổng = 17.9933 kg):
 # [0]=Đế/Vai quay (7.5041 kg), [1]=Thân cánh tay trên (1.0470 kg tại trung điểm o1..o2),
 # [2]=Cụm hộp số sóng + động cơ khuỷu (4.7463 kg tại o2), [3]=Ống cẳng tay (2.3141 kg tại trung điểm o2..o4),
 # [4]=Cụm cổ tay cầu (1.0767 kg tại o4), [5]=Mặt bích + gá bút/tải (0.0409 + payload_mass_kg tại trung điểm o4..o6)
 masses = _ts.CAD_LINK_MASSES_KG
 m_u = float(masses[1])
 m_e = float(masses[2])
 m_f = float(masses[3])
 m_w4 = float(masses[4])
 m_w5 = float(masses[5]) + max(0.0, float(payload_mass_kg))
 com_u = 0.5 * (o1_g + o2_g)
 com_e = o2_g
 com_f = 0.5 * (o2_g + o4_g)
 com_w4 = o4_g
 com_w5 = 0.5 * (o4_g + o6_g)
 g_val = float(g_m_s2)
 tau_grav = np.zeros_like(q_in)
 tau_grav[:, 1] = g_val * (
  m_u * ((com_u[:, 1] - o1_g[:, 1]) * z1x - (com_u[:, 0] - o1_g[:, 0]) * z1y)
  + m_e * ((com_e[:, 1] - o1_g[:, 1]) * z1x - (com_e[:, 0] - o1_g[:, 0]) * z1y)
  + m_f * ((com_f[:, 1] - o1_g[:, 1]) * z1x - (com_f[:, 0] - o1_g[:, 0]) * z1y)
  + m_w4 * ((com_w4[:, 1] - o1_g[:, 1]) * z1x - (com_w4[:, 0] - o1_g[:, 0]) * z1y)
  + m_w5 * ((com_w5[:, 1] - o1_g[:, 1]) * z1x - (com_w5[:, 0] - o1_g[:, 0]) * z1y)
 )
 tau_grav[:, 2] = g_val * (
  m_f * ((com_f[:, 1] - o2_g[:, 1]) * z1x - (com_f[:, 0] - o2_g[:, 0]) * z1y)
  + m_w4 * ((com_w4[:, 1] - o2_g[:, 1]) * z1x - (com_w4[:, 0] - o2_g[:, 0]) * z1y)
  + m_w5 * ((com_w5[:, 1] - o2_g[:, 1]) * z1x - (com_w5[:, 0] - o2_g[:, 0]) * z1y)
 )
 tau_grav[:, 3] = g_val * m_w5 * ((com_w5[:, 1] - o4_g[:, 1]) * z3x - (com_w5[:, 0] - o4_g[:, 0]) * z3y)
 tau_grav[:, 4] = g_val * m_w5 * ((com_w5[:, 1] - o4_g[:, 1]) * z4x - (com_w5[:, 0] - o4_g[:, 0]) * z4y)
 return tau_grav[0] if is_1d else tau_grav


def compute_openloop_harmonic_deflection_deg(
 q_deg,
 qdd_deg_s2=None,
 *,
 q_ref_deg=None,
 torsional_stiffness_nm_rad=DEFAULT_TORSIONAL_STIFFNESS_NM_RAD,
 eff_inertia_kg_m2=None,
 payload_mass_kg=0.35,
):
 """Tính độ võng đàn hồi xoắn hộp số sóng + đai răng (độ) thuần vòng hở theo (q_cmd, q_ddot_cmd) từ mô-men giải tích CAD SSOT."""
 from . import thong_so_robot as _ts
 q_arr = np.asarray(q_deg, dtype=np.float64)
 is_1d = q_arr.ndim == 1
 if is_1d:
  if q_arr.shape != (6,):
   raise ValueError(f'q_deg 1D phải có shape (6,), nhận {q_arr.shape}')
  q_in = q_arr[None, :]
 elif q_arr.ndim == 2 and q_arr.shape[1] == 6:
  q_in = q_arr
 else:
  raise ValueError(f'q_deg phải có shape (N, 6) hoặc (6,), nhận {q_arr.shape}')
 if not np.all(np.isfinite(q_in)):
  raise ValueError('q_deg chứa NaN hoặc Inf')
 k_stiff = np.maximum(np.asarray(torsional_stiffness_nm_rad, dtype=np.float64).reshape(6), 100.0)
 j_src = _TS_JOINT_REF_INERTIA_KGM2 if eff_inertia_kg_m2 is None else eff_inertia_kg_m2
 j_inert = np.maximum(np.asarray(j_src, dtype=np.float64).reshape(6), 0.0)
 q0 = np.asarray(_ts.Q_HOME_DO if q_ref_deg is None else q_ref_deg, dtype=np.float64).reshape(6)
 tau_cur = compute_gravity_torque_nm_batch(q_in, payload_mass_kg=payload_mass_kg)
 tau_ref = compute_gravity_torque_nm_batch(q0, payload_mass_kg=payload_mass_kg)
 tau_ff = tau_cur - tau_ref[None, :]
 if qdd_deg_s2 is not None:
  qdd_arr = np.asarray(qdd_deg_s2, dtype=np.float64)
  if is_1d and qdd_arr.ndim == 1:
   qdd_arr = qdd_arr[None, :]
  if qdd_arr.shape == q_in.shape and np.all(np.isfinite(qdd_arr)):
   tau_ff = tau_ff + np.radians(qdd_arr) * j_inert[None, :]
 dq_deg = np.degrees(tau_ff / k_stiff[None, :])
 return dq_deg[0] if is_1d else dq_deg


def apply_openloop_torsional_compliance_ff(
 q_traj_deg,
 dt_s=0.010,
 *,
 scale=1.0,
 q_ref_deg=None,
 preserve_endpoints=True,
 payload_mass_kg=0.35,
 max_comp_deg=0.45,
):
 """Bù trước 2 bước (2-step predictor-corrector feedforward) độ võng đàn hồi hộp số sóng thuần vòng hở, khóa biên bậc 5 C2 (0 trôi xung)."""
 from . import thong_so_robot as _ts
 q_in = np.asarray(q_traj_deg, dtype=np.float64)
 if q_in.ndim != 2 or q_in.shape[1] != 6:
  raise ValueError(f'q_traj_deg phải có shape (N, 6), nhận {q_in.shape}')
 k_gain = float(scale)
 if not math.isfinite(k_gain) or k_gain < 0.0:
  raise ValueError(f'scale phải >= 0 hữu hạn, nhận {scale!r}')
 n_pts = len(q_in)
 if k_gain == 0.0 or n_pts < 3:
  return q_in.copy()
 dt_v = max(1e-04, float(dt_s))
 qdd = np.zeros_like(q_in)
 qdd[1:-1] = (q_in[2:] - 2.0 * q_in[1:-1] + q_in[:-2]) / (dt_v * dt_v)
 q_ref = q_in[0] if q_ref_deg is None else q_ref_deg
 dq_1 = k_gain * compute_openloop_harmonic_deflection_deg(
  q_in, qdd_deg_s2=qdd, q_ref_deg=q_ref, payload_mass_kg=payload_mass_kg
 )
 dq_comp = k_gain * compute_openloop_harmonic_deflection_deg(
  q_in + dq_1, qdd_deg_s2=qdd, q_ref_deg=q_ref, payload_mass_kg=payload_mass_kg
 )
 cap_d = max(0.01, float(max_comp_deg))
 dq_comp = np.clip(dq_comp, -cap_d, cap_d)
 if preserve_endpoints:
  m_ramp = min(max(2, int(round(0.06 / dt_v))), n_pts // 2)
  env = np.ones(n_pts, dtype=np.float64)
  u_r = np.linspace(0.0, 1.0, m_ramp, dtype=np.float64)
  s_r = u_r * u_r * u_r * (10.0 + u_r * (-15.0 + 6.0 * u_r))
  env[:m_ramp] = s_r
  env[-m_ramp:] = np.minimum(env[-m_ramp:], s_r[::-1])
  env[0] = 0.0
  env[-1] = 0.0
  dq_comp *= env[:, None]
 q_min = np.asarray(_ts.Q_MIN_DO, dtype=np.float64)[None, :]
 q_max = np.asarray(_ts.Q_MAX_DO, dtype=np.float64)[None, :]
 q_out = np.clip(q_in + dq_comp, q_min, q_max)
 if preserve_endpoints:
  q_out[0] = q_in[0]
  q_out[-1] = q_in[-1]
 return q_out


def compute_trajectory_safe_feed_override_max_pct(pts, *, pulses_per_rev=MOTOR_STEP_PULSES_PER_REV, motor_ppr=None, max_pct=150.0):
 """Tính ngưỡng Feed Override (%) tối đa không vượt trần vận tốc (v_cap/v_pk) lẫn trần gia tốc bậc hai sqrt(a_cap/a_pk) @ 45V."""
 arr = np.asarray(pts, dtype=np.float64)
 if arr.ndim != 2 or arr.shape[1] < 7 or len(arr) < 3:
  return float(max_pct)
 t = arr[:, 0]
 q_deg = arr[:, 1:7]
 dt = np.diff(t)
 valid_dt = dt > 1e-06
 if not np.any(valid_dt):
  return float(max_pct)
 ratios = np.asarray(_TS_GEAR_RATIOS, dtype=np.float64).reshape(6)
 eff_ppr = motor_ppr if motor_ppr is not None else pulses_per_rev
 ppr_arr = np.maximum(200.0, np.asarray(normalize_motor_ppr(eff_ppr, name='pulses_per_rev'), dtype=np.float64))
 safe_rps = np.minimum(
  np.asarray(_TS_SAFE_MOTOR_RPS_45V, dtype=np.float64),
  np.array([200000.0, 200000.0, 200000.0, 50000.0, 50000.0, 50000.0], dtype=np.float64) / ppr_arr,
 )
 safe_acc_rps2 = np.minimum(
  np.asarray(_TS_SAFE_MOTOR_ACCEL_RPS2_45V, dtype=np.float64),
  200000.0 / ppr_arr,
 )
 dq = np.diff(q_deg, axis=0)
 v_rps = np.zeros_like(dq)
 v_rps[valid_dt] = np.abs(dq[valid_dt] / dt[valid_dt, None]) * (ratios[None, :] / 360.0)
 pk_rps = np.max(v_rps, axis=0)
 dt_mid = 0.5 * (dt[:-1] + dt[1:])
 valid_mid = (dt[:-1] > 1e-06) & (dt[1:] > 1e-06) & (dt_mid > 1e-06)
 pk_acc_rps2 = np.zeros(6, dtype=np.float64)
 if np.any(valid_mid):
  dv_deg = (dq[1:][valid_mid] / dt[1:][valid_mid, None]) - (dq[:-1][valid_mid] / dt[:-1][valid_mid, None])
  a_rps2 = np.abs(dv_deg / dt_mid[valid_mid, None]) * (ratios[None, :] / 360.0)
  pk_acc_rps2 = np.max(a_rps2, axis=0)
 alpha_max = float(max_pct) * 0.01
 for j in range(6):
  if pk_rps[j] > 1e-06:
   alpha_max = min(alpha_max, float(safe_rps[j] / pk_rps[j]))
  if pk_acc_rps2[j] > 1e-06:
   alpha_max = min(alpha_max, math.sqrt(float(safe_acc_rps2[j] / pk_acc_rps2[j])))
 return float(max(5.0, min(float(max_pct), alpha_max * 100.0)))


def _resample_pchip_6ch(t_src, q_src, t_dst):
 """Pure-NumPy vectorized Fritsch-Carlson C1 monotone cubic Hermite resampler with exact-grid fast path."""
 ts_a = np.asarray(t_src, dtype=np.float64)
 qs_a = np.asarray(q_src, dtype=np.float64)
 td_a = np.asarray(t_dst, dtype=np.float64)
 if len(td_a) == len(ts_a) and np.allclose(td_a, ts_a, atol=1e-09, rtol=0.0):
  return qs_a.copy()
 n_s = len(ts_a)
 if n_s < 2:
  return np.repeat(qs_a[:1], len(td_a), axis=0)
 h = np.diff(ts_a)
 pos_h = h > 1e-12
 if not np.all(pos_h):
  keep = np.r_[True, pos_h]
  ts_a = ts_a[keep]
  qs_a = qs_a[keep]
  n_s = len(ts_a)
  if n_s < 2:
   return np.repeat(qs_a[:1], len(td_a), axis=0)
  h = np.diff(ts_a)
 delta = np.diff(qs_a, axis=0) / h[:, None]
 if n_s == 2:
  m = np.vstack((delta, delta))
 else:
  m = np.zeros_like(qs_a)
  d0, d1 = (delta[:-1], delta[1:])
  same = (d0 * d1) > 0.0
  w1 = 2.0 * h[1:, None] + h[:-1, None]
  w2 = h[1:, None] + 2.0 * h[:-1, None]
  denom = np.where(same, w1 / np.where(same, d0, 1.0) + w2 / np.where(same, d1, 1.0), 1.0)
  m[1:-1] = np.where(same, (w1 + w2) / np.maximum(np.abs(denom), 1e-30) * np.sign(denom), 0.0)
  for end_i, h0, h1, del0, del1 in ((0, h[0], h[1], delta[0], delta[1]), (-1, h[-1], h[-2], delta[-1], delta[-2])):
   me = ((2.0 * h0 + h1) * del0 - h0 * del1) / (h0 + h1)
   me = np.where((me * del0) <= 0.0, 0.0, np.where(((del0 * del1) <= 0.0) & (np.abs(me) > 3.0 * np.abs(del0)), 3.0 * del0, me))
   m[end_i] = me
 idx = np.clip(np.searchsorted(ts_a, td_a, side='right') - 1, 0, n_s - 2)
 hk = h[idx]
 u = np.clip((td_a - ts_a[idx]) / hk, 0.0, 1.0)
 u2 = u * u
 u3 = u2 * u
 q_out = (
  (2.0 * u3 - 3.0 * u2 + 1.0)[:, None] * qs_a[idx]
  + ((u3 - 2.0 * u2 + u) * hk)[:, None] * m[idx]
  + (-2.0 * u3 + 3.0 * u2)[:, None] * qs_a[idx + 1]
  + ((u3 - u2) * hk)[:, None] * m[idx + 1]
 )
 if len(td_a) >= 1 and abs(float(td_a[0] - ts_a[0])) <= 1e-12:
  q_out[0] = qs_a[0]
 if len(td_a) >= 2 and abs(float(td_a[-1] - ts_a[-1])) <= 1e-12:
  q_out[-1] = qs_a[-1]
 return q_out


def _clear_dh_dependent_caches():
 _IK_GEOM_LRU_CACHE.clear()
 _CACHE_EXCEL_RAW_IK_OK.clear()


def excel_cycle(path, spacing_mm=2.0, dt_s=0.03, *, steps_per_degree=None, info=None, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, allow_above_hardware=False, raw_data=None, enable_toppra=False, enable_zvd=None, zvd_f_hz=_TS_HARMONIC_F_NOM_HZ, zvd_zeta=_TS_HARMONIC_ZETA, brush_lag_mm=0.0, pulses_per_rev=None, motor_ppr=None, v_max_rps=None, a_max_rps2=None, max_step_hz=None, corner_blend_mm=0.0, shaper_mode='ZVD', compliance_ff_scale=0.0, use_ik_cache: bool = True, shaper_fn1_hz=None, shaper_zeta1=None, shaper_fn2_hz=None, shaper_zeta2=None, notch_enable: bool = False, notch_q: float = 4.5, lqr_mode=None, lqr_flags: int = 0xFF, lqr_gain_scale: float = 1.0, lqr_axis_kp_scale=None, _isfinite=math.isfinite):
 """Plan home→Excel path→home; supports scalar & per-axis motor_ppr with automatic STEP_LIMIT_HZ velocity clamping."""
 from . import trajectory_legacy as old
 _ascontig, _f64, _int64, _all, _any, _diff, _allclose, _degrees, _clip = (np.ascontiguousarray, np.float64, np.int64, np.all, np.any, np.diff, np.allclose, np.degrees, np.clip)
 _q_min_arr_c, _q_max_arr_c, _, _ = _get_q_limit_arrays()
 eff_zvd_on, eff_shaper_mode = _resolve_shaper_mode(enable_zvd, shaper_mode)
 eff_fn1_hz = float(zvd_f_hz) if shaper_fn1_hz is None else max(1.5, min(250.0, float(shaper_fn1_hz)))
 eff_zeta1 = float(zvd_zeta) if shaper_zeta1 is None else max(0.0, min(0.85, float(shaper_zeta1)))
 eff_fn2_hz = 14.539 if shaper_fn2_hz is None else max(1.5, min(250.0, float(shaper_fn2_hz)))
 eff_zeta2 = 0.035 if shaper_zeta2 is None else max(0.0, min(0.85, float(shaper_zeta2)))
 eff_notch_en = bool(notch_enable) or (eff_shaper_mode == 'NOTCH')
 eff_notch_q = max(1.0, min(20.0, float(notch_q)))
 if (not eff_zvd_on) and eff_notch_en:
  eff_zvd_on = True
  eff_shaper_mode = 'NOTCH'
 use_ext_shaper = (
  eff_shaper_mode in ('ZV', '2-MODE', 'NOTCH')
  or eff_notch_en
  or (shaper_fn1_hz is not None and abs(eff_fn1_hz - float(_TS_HARMONIC_F_NOM_HZ)) > 1e-06)
 )
 blend_val = float(corner_blend_mm)
 if not _isfinite(blend_val) or blend_val < 0.0:
  raise ValueError(f'corner_blend_mm phải >= 0, nhận được {corner_blend_mm!r}')
 lag_val = float(brush_lag_mm)
 if not _isfinite(lag_val) or lag_val < 0.0:
  raise ValueError(f'brush_lag_mm phải >= 0, nhận được {brush_lag_mm!r}')
 if dt_s is None or isinstance(dt_s, bool):
  raise ValueError('Chu kỳ lấy mẫu phải từ 2 đến 60 ms, theo lưới 10 µs')
 try:
  dt_s = float(dt_s.strip().replace(',', '.')) if isinstance(dt_s, str) else float(dt_s)
 except (TypeError, ValueError, OverflowError) as exc:
  raise ValueError('Chu kỳ lấy mẫu phải từ 2 đến 60 ms, theo lưới 10 µs') from exc
 if not _isfinite(dt_s) or not 0.002 <= dt_s <= 0.06 or abs(dt_s * 1000000 % 10) > 1e-06:
  raise ValueError('Chu kỳ lấy mẫu phải từ 2 đến 60 ms, theo lưới 10 µs')
 if spacing_mm is None or isinstance(spacing_mm, bool):
  raise ValueError('Bước d1 phải là số mm dương')
 try:
  spacing_mm = float(spacing_mm.strip().replace(',', '.')) if isinstance(spacing_mm, str) else float(spacing_mm)
 except (TypeError, ValueError, OverflowError) as exc:
  raise ValueError('Bước d1 phải là số mm dương') from exc
 if spacing_mm <= 0 or not _isfinite(spacing_mm):
  raise ValueError('Bước d1 phải là số mm dương')
 if steps_per_degree is None:
  eff_ppr_sc = motor_ppr if motor_ppr is not None else pulses_per_rev
  steps_per_degree = step_scales(eff_ppr_sc)
 rates, accels, ppr_arr, ppr_val, eff_allow_hw = _resolve_effective_limits_and_ppr(
  max_rate, max_accel, scales=steps_per_degree, pulses_per_rev=pulses_per_rev, motor_ppr=motor_ppr,
  allow_above_hardware=allow_above_hardware, v_max_rps=v_max_rps, a_max_rps2=a_max_rps2, max_step_hz=max_step_hz,
 )
 _v_max_in = max(normalize_motor_ppr(v_max_rps, name='v_max_rps')) if v_max_rps is not None else 0.0
 _a_max_in = max(normalize_motor_ppr(a_max_rps2, name='a_max_rps2')) if a_max_rps2 is not None else 0.0
 eff_v_rps_max = max(float(_v_max_in), float(np.max(rates / ppr_arr)))
 eff_a_rps2_max = max(float(_a_max_in), float(np.max(accels / ppr_arr)))
 use_comfort_c23 = (not bool(enable_toppra)) and (eff_v_rps_max <= 60.0 + 1e-06) and (eff_a_rps2_max <= 20.0 + 1e-06)
 if raw_data is not None and (isinstance(raw_data, dict) and ('csv_points' in raw_data or 'points' in raw_data) or ((isinstance(raw_data, (list, tuple, np.ndarray)) or hasattr(raw_data, '__array__') or type(raw_data).__name__ == 'TrajectoryPoints') and hasattr(raw_data, '__len__') and (len(raw_data) > 0) and hasattr(raw_data[0], '__len__') and (len(raw_data[0]) >= 7))):
  pts = raw_data.get('csv_points', raw_data.get('points')) if isinstance(raw_data, dict) else raw_data
  raw = old._csv_points_to_raw(pts)
 elif raw_data is not None:
  raw = raw_data
 elif path and str(path).lower().endswith('.csv'):
  pts = load_csv(path)
  raw = old._csv_points_to_raw(pts)
 else:
  raw = old.doc_d1_realtime_excel(path)
 if info is not None:
  info.update(worksheet=raw['worksheet'], xyz_columns=raw['xyz_columns'], removed_duplicate_rows=raw['removed_duplicate_rows'], input_points=len(raw['input_P']))
 raw_p_arr = _ascontig(raw['input_P'], dtype=_f64)
 raw_rpy_arr = _ascontig(raw['input_RPY'], dtype=_f64)
 _raw_rows_in = raw.get('input_rows')
 if isinstance(_raw_rows_in, (int, np.integer)) or _raw_rows_in is None:
  raw_rows_arr = np.arange(2, 2 + len(raw_p_arr), dtype=_int64)
 else:
  raw_rows_arr = _ascontig(_raw_rows_in, dtype=_int64)
 if raw_p_arr.ndim != 2 or raw_p_arr.shape[1] != 3 or raw_rpy_arr.shape != raw_p_arr.shape or len(raw_p_arr) < 2:
  raise old.LoiNhap('Quỹ đạo D2 cần ít nhất 2 điểm XYZ/RPY phân biệt hợp lệ')
 if not _all(np.isfinite(raw_p_arr)) or not _all(np.isfinite(raw_rpy_arr)):
  raise old.LoiNhap('Dữ liệu quỹ đạo D2 chứa giá trị NaN hoặc Inf không hợp lệ')
 _dp_raw = _diff(raw_p_arr, axis=0)
 _dsq_raw = _dp_raw[:, 0] ** 2 + _dp_raw[:, 1] ** 2 + _dp_raw[:, 2] ** 2
 if _any(_dsq_raw < 1e-18):
  _keep_idx = [0]
  _dup_raw_in = raw.get('removed_duplicate_rows', [])
  _dup_rows = list(_dup_raw_in) if isinstance(_dup_raw_in, (list, tuple, np.ndarray)) else []
  for _k in range(1, len(raw_p_arr)):
   _d2k = (raw_p_arr[_k, 0] - raw_p_arr[_keep_idx[-1], 0]) ** 2 + (raw_p_arr[_k, 1] - raw_p_arr[_keep_idx[-1], 1]) ** 2 + (raw_p_arr[_k, 2] - raw_p_arr[_keep_idx[-1], 2]) ** 2
   if _d2k < 1e-18:
    if float(old._so3_segment_angles_rad(np.vstack((raw_rpy_arr[_keep_idx[-1]], raw_rpy_arr[_k])))[0]) <= 1e-07:
     _dup_rows.append(int(raw_rows_arr[_k]))
    else:
     _keep_idx.append(_k)
   else:
    _keep_idx.append(_k)
  raw_p_arr = _ascontig(raw_p_arr[_keep_idx], dtype=_f64)
  raw_rpy_arr = _ascontig(raw_rpy_arr[_keep_idx], dtype=_f64)
  raw_rows_arr = _ascontig(raw_rows_arr[_keep_idx], dtype=_int64)
  if len(raw_p_arr) < 2:
   raise old.LoiNhap('Quỹ đạo D2 sau khi lọc điểm trùng chỉ còn ít hơn 2 điểm phân biệt')
  raw = dict(raw)
  raw['input_P'] = raw_p_arr
  raw['input_RPY'] = raw_rpy_arr
  raw['input_rows'] = raw_rows_arr.tolist()
  raw['removed_duplicate_rows'] = _dup_rows
  if info is not None:
   info['removed_duplicate_rows'] = _dup_rows
   info['input_points'] = len(raw_p_arr)
 if len(raw_p_arr) >= 20:
  _k_micro = [0]
  _n_rp = len(raw_p_arr)
  _last_keep = raw_p_arr[0]
  _last_rpy = raw_rpy_arr[0]
  for _km in range(1, _n_rp - 1):
   _cur_p = raw_p_arr[_km]
   _nxt_p = raw_p_arr[_km + 1]
   _cur_r = raw_rpy_arr[_km]
   if float(np.max(np.abs(_cur_r - _last_rpy))) > 1e-06 or float(np.max(np.abs(raw_rpy_arr[_km + 1] - _cur_r))) > 1e-06:
    _k_micro.append(_km)
    _last_keep = _cur_p
    _last_rpy = _cur_r
    continue
   _v1 = _cur_p - _last_keep
   _d1 = float(math.sqrt(float(_v1[0] * _v1[0] + _v1[1] * _v1[1] + _v1[2] * _v1[2])))
   _v2 = _nxt_p - _cur_p
   _d2 = float(math.sqrt(float(_v2[0] * _v2[0] + _v2[1] * _v2[1] + _v2[2] * _v2[2])))
   _dz1 = float(_v1[2])
   _dz2 = float(_v2[2])
   _z_turn = (_dz1 * _dz2 <= 0.0 and max(abs(_dz1), abs(_dz2)) > 0.04) or (abs(_dz1) > 0.15 and abs(_dz2) < 0.03) or (abs(_dz1) < 0.03 and abs(_dz2) > 0.15)
   if _z_turn or _d1 >= 0.18 or _d1 < 1e-09 or _d2 < 1e-09:
    _k_micro.append(_km)
    _last_keep = _cur_p
    _last_rpy = _cur_r
    continue
   _cos_m = float(_v1[0] * _v2[0] + _v1[1] * _v2[1] + _v1[2] * _v2[2]) / (_d1 * _d2)
   _vx = _nxt_p - _last_keep
   _dx_span = float(math.sqrt(float(_vx[0] * _vx[0] + _vx[1] * _vx[1] + _vx[2] * _vx[2])))
   if _dx_span > 1e-09:
    _cx = _v1[1] * _vx[2] - _v1[2] * _vx[1]
    _cy = _v1[2] * _vx[0] - _v1[0] * _vx[2]
    _cz = _v1[0] * _vx[1] - _v1[1] * _vx[0]
    _perp = float(math.sqrt(float(_cx * _cx + _cy * _cy + _cz * _cz))) / _dx_span
   else:
    _perp = _d1
   if _cos_m < 0.98 or _perp > 0.015:
    _k_micro.append(_km)
    _last_keep = _cur_p
    _last_rpy = _cur_r
  _k_micro.append(_n_rp - 1)
  if len(_k_micro) < _n_rp and len(_k_micro) >= 2:
   raw_p_arr = _ascontig(raw_p_arr[_k_micro], dtype=_f64)
   raw_rpy_arr = _ascontig(raw_rpy_arr[_k_micro], dtype=_f64)
   raw_rows_arr = _ascontig(raw_rows_arr[_k_micro], dtype=_int64)
   raw = dict(raw)
   raw['input_P'] = raw_p_arr
   raw['input_RPY'] = raw_rpy_arr
   raw['input_rows'] = raw_rows_arr.tolist()
   if info is not None:
    info['input_points'] = len(raw_p_arr)
 q_nha_tuple = tuple((float(x) for x in old.Q_NHA))
 from .thong_so_robot import Q_MAX_DO as _QMAX_CUR, Q_MIN_DO as _QMIN_CUR
 q_lim_sig = (tuple((float(x) for x in _QMIN_CUR)), tuple((float(x) for x in _QMAX_CUR)))
 bool_is_6d_orient = bool(not _allclose(raw_rpy_arr, raw_rpy_arr[0], atol=1e-09, rtol=0.0))
 _h_d2 = _sha1()
 _h_d2.update(memoryview(_ascontig(raw_p_arr)).cast('B'))
 _h_d2.update(memoryview(_ascontig(raw_rpy_arr)).cast('B'))
 _h_d2.update(memoryview(_ascontig(raw_rows_arr)).cast('B'))
 sha1_d2 = _h_d2.digest()
 from . import thong_so_robot as _ts_dh_k
 _dh_sig_k = (tuple(float(v) for v in _ts_dh_k.A_MM), tuple(float(v) for v in _ts_dh_k.D_MM))
 geom_key = (sha1_d2, float(spacing_mm), float(round(lag_val, 9)), float(round(blend_val, 9)), q_nha_tuple, bool_is_6d_orient, q_lim_sig, _dh_sig_k)
 ik_cache_hit = False
 if use_ik_cache and geom_key in _IK_GEOM_LRU_CACHE:
  _IK_GEOM_LRU_CACHE.move_to_end(geom_key)
  _p_c, _q_c, _du_c, _sq_c, _qg_c = _IK_GEOM_LRU_CACHE[geom_key]
  data = {'P': _p_c.copy()}
  q_deg = _q_c.copy()
  dense_u = _du_c.copy()
  smooth_q = _sq_c.copy()
  q_geom = _qg_c.copy()
  ik_cache_hit = True
 else:
  raw_ik_key = _digest_arrays_blake2b(raw_p_arr, raw_rpy_arr, extra=(q_nha_tuple, _dh_sig_k))
  if use_ik_cache and raw_ik_key in _CACHE_EXCEL_RAW_IK_OK:
   _CACHE_EXCEL_RAW_IK_OK[raw_ik_key] = _CACHE_EXCEL_RAW_IK_OK.pop(raw_ik_key)
  else:
   _, raw_errors, _ = old.giai_ik(raw['input_P'], raw['input_RPY'], old.Q_NHA)
   old._bao_loi_ik(None, raw['input_P'], raw_errors, [])
   if use_ik_cache:
    while len(_CACHE_EXCEL_RAW_IK_OK) >= _MAX_EXCEL_KINEMATICS_CACHE:
     del _CACHE_EXCEL_RAW_IK_OK[next(iter(_CACHE_EXCEL_RAW_IK_OK))]
    _CACHE_EXCEL_RAW_IK_OK[raw_ik_key] = True
  if blend_val > 0.0 and len(raw['input_P']) >= 3:
   p_blend, rpy_blend = blend_corners_g2_bounded(raw['input_P'], raw['input_RPY'], max_dev_mm=0.92 * blend_val)
   rows_blend = raw['input_rows'] if len(p_blend) == len(raw['input_rows']) else np.arange(2, 2 + len(p_blend), dtype=_int64)
   data = _subdivide_blended_stroke(p_blend, rpy_blend, rows_blend, spacing_mm, old)
  elif len(raw['input_P']) >= 12:
   p_g2, rpy_g2 = _round_corners_dual_g2_d2(raw['input_P'], raw['input_RPY'])
   data = _vertex_preserving_subdivide_d2(p_g2, rpy_g2, spacing_mm=spacing_mm, old_mod=old)
  else:
   data = old.tao_d1_theo_buoc(raw['input_P'], raw['input_RPY'], raw['input_rows'], spacing_mm)
  if lag_val > 0.0:
   data = dict(data)
   data['P'] = _ascontig(apply_brush_lag_compensation(data['P'], lag_mm=lag_val), dtype=_f64)
   if len(data['P']) > 1:
    data['distances'] = np.linalg.norm(np.diff(data['P'], axis=0), axis=1)
  q, errors, jumps = old.giai_ik(data['P'], data['RPY'], old.Q_NHA)
  old._bao_loi_ik(None, data['P'], errors, jumps)
  q_deg = _degrees(q)
  if len(q_deg) < 2 or not _all(np.isfinite(q_deg)):
   raise ValueError('Đoạn Excel d1 cần ít nhất hai điểm IK hữu hạn')
  from .thong_so_robot import Q_MAX_DO, Q_MIN_DO
  q_min_do_arr = _q_min_arr_c if (Q_MIN_DO is _TS_Q_MIN_DO) else np.asarray(Q_MIN_DO, dtype=_f64)
  q_max_do_arr = _q_max_arr_c if (Q_MAX_DO is _TS_Q_MAX_DO) else np.asarray(Q_MAX_DO, dtype=_f64)
  if _all((q_deg >= q_min_do_arr - 1e-09) & (q_deg <= q_max_do_arr + 1e-09)):
   q_deg = _clip(q_deg, q_min_do_arr, q_max_do_arr)
  d2_dists_arr = data.get('distances_se3')
  if d2_dists_arr is None:
   d2_dists_arr = data.get('distances')
  if d2_dists_arr is None and len(data['P']) > 1:
   d2_dists_arr = np.linalg.norm(np.diff(data['P'], axis=0), axis=1)
  if d2_dists_arr is not None and len(d2_dists_arr) == len(q_deg) - 1:
   q_chords = np.linalg.norm(np.diff(q_deg, axis=0), axis=1)
   seg_ds = np.maximum(np.asarray(d2_dists_arr, dtype=float), np.maximum(q_chords * 1e-03, 1e-06))
   knot_s = np.empty(len(q_deg), dtype=float)
   knot_s[0] = 0.0
   np.cumsum(seg_ds, out=knot_s[1:])
   knot_u = knot_s * ((len(q_deg) - 1) / max(float(knot_s[-1]), 1e-12))
   knot_u[-1] = float(len(q_deg) - 1)
  else:
   knot_u = np.arange(len(q_deg), dtype=float)
  sub_k = max(1, min(10, 99999 // max(1, len(q_deg) - 1)))
  dense_count = (len(q_deg) - 1) * sub_k + 1
  if dense_count > 100000:
   raise ValueError('Đường d1 cần quá 100000 điểm trung gian; tăng bước d1 mm')
  dense_u = np.linspace(0.0, len(q_deg) - 1, dense_count)
  u_span = float(len(q_deg) - 1)
  w_norm = dense_u / max(u_span, 1.0)
  ramp_frac_d2 = 0.2 if len(q_deg) >= 8 else 0.32 if len(q_deg) >= 4 else 0.5
  u_c2 = _build_lookahead_arclength_u(w_norm, knot_u, q_deg, p_xyz=data.get('P'), ramp_frac=ramp_frac_d2)
  u_c2[0], u_c2[-1] = (0.0, u_span)
  if len(q_deg) >= 3:
   has_sharp_corner = False
   _dq_c = np.diff(q_deg, axis=0)
   _dqn_c = np.maximum(np.linalg.norm(_dq_c, axis=1), 1e-09)
   _uq_c = _dq_c / _dqn_c[:, None]
   _cth_q = np.sum(_uq_c[:-1] * _uq_c[1:], axis=1)
   if data.get('P') is not None and len(data['P']) == len(q_deg):
    _dp_c = np.diff(data['P'], axis=0)
    _dpl_c = np.linalg.norm(_dp_c, axis=1)
    _dn_c = np.maximum(_dpl_c, 1e-09)
    _uv_c = _dp_c / _dn_c[:, None]
    _cth_x = np.sum(_uv_c[:-1] * _uv_c[1:], axis=1)
    _has_x = (_dpl_c[:-1] > 1e-06) & (_dpl_c[1:] > 1e-06)
    _cth_c = np.where(_has_x, np.minimum(_cth_x, _cth_q), _cth_q)
    has_sharp_corner = bool(np.any(_cth_c < 0.75))
   else:
    has_sharp_corner = bool(np.any(_cth_q < 0.75))
   if has_sharp_corner and np.all(np.diff(knot_u) > 0.0):
    from scipy.interpolate import PchipInterpolator
    _sp_main = PchipInterpolator(knot_u, q_deg, axis=0)
   else:
    from scipy.interpolate import make_interp_spline
    _sp_main = make_interp_spline(knot_u, q_deg, k=min(3, len(q_deg) - 1), axis=0)
   def _eval_clamped_stroke(u_eval_arr):
    q_ev = _sp_main(u_eval_arr)
    q_ev[0], q_ev[-1] = (q_deg[0], q_deg[-1])
    if np.all((q_deg >= q_min_do_arr) & (q_deg <= q_max_do_arr)):
     lim_over = (np.min(q_ev, axis=0) < q_min_do_arr) | (np.max(q_ev, axis=0) > q_max_do_arr)
     q_lo = np.min(q_deg, axis=0) - 0.5
     q_hi = np.max(q_deg, axis=0) + 0.5
     runge_over = (np.min(q_ev, axis=0) < q_lo) | (np.max(q_ev, axis=0) > q_hi)
     if not np.any(runge_over):
      idx_seg = np.clip(np.searchsorted(knot_u, u_eval_arr, side='right') - 1, 0, len(q_deg) - 2)
      seg_lo = np.minimum(q_deg[idx_seg], q_deg[idx_seg + 1]) - 0.5
      seg_hi = np.maximum(q_deg[idx_seg], q_deg[idx_seg + 1]) + 0.5
      runge_over = np.any((q_ev < seg_lo) | (q_ev > seg_hi), axis=0)
     bad_axes = np.flatnonzero(lim_over | runge_over)
     if len(bad_axes):
      from scipy.interpolate import PchipInterpolator
      for ax_j in bad_axes:
       j_int = int(ax_j)
       q_ev[:, j_int] = np.clip(PchipInterpolator(knot_u, q_deg[:, j_int])(u_eval_arr), q_min_do_arr[j_int], q_max_do_arr[j_int])
      q_ev[0], q_ev[-1] = (q_deg[0], q_deg[-1])
    return q_ev
   smooth_q = _eval_clamped_stroke(u_c2)
   q_geom = _eval_clamped_stroke(dense_u)
  else:
   smooth_q = q_deg[0] + (u_c2 / max(u_span, 1.0))[:, None] * (q_deg[-1] - q_deg[0])
   q_geom = q_deg[0] + (dense_u / max(u_span, 1.0))[:, None] * (q_deg[-1] - q_deg[0])
  if use_ik_cache:
   while len(_IK_GEOM_LRU_CACHE) >= _MAX_IK_GEOM_CACHE:
    _IK_GEOM_LRU_CACHE.popitem(last=False)
   _ro_entry = (
    data['P'].copy(),
    q_deg.copy(),
    dense_u.copy(),
    smooth_q.copy(),
    q_geom.copy(),
   )
   for _ro_arr in _ro_entry:
    _ro_arr.setflags(write=False)
   _IK_GEOM_LRU_CACHE[geom_key] = _ro_entry
 home = np.asarray(old.Q_NHA, dtype=float)
 scales = np.asarray(steps_per_degree, dtype=float)
 if scales.shape != (6,) or not np.all(np.isfinite(scales)) or np.any(scales <= 0):
  raise ValueError('Cần hệ số STEP/độ của 6 trục để lập lịch')
 dt_us = round(dt_s * 1000000)
 dt_min_q_us = min(60000, max(10000, int(math.ceil(100000.0 / math.sqrt(max(1.0, float(np.min(accels)))))) * 10))
 if dt_us >= 20000 and float(np.min(rates)) >= 15000.0 and float(np.min(accels)) >= 3000.0 and len(q_deg) >= 3:
  _dq_dt = np.diff(q_deg, axis=0)
  _dqn_dt = np.maximum(np.linalg.norm(_dq_dt, axis=1), 1e-09)
  _uq_dt = _dq_dt / _dqn_dt[:, None]
  _cth_q_dt = np.sum(_uq_dt[:-1] * _uq_dt[1:], axis=1)
  _dp_dt = np.diff(data['P'], axis=0) if data.get('P') is not None and len(data['P']) == len(q_deg) else None
  if _dp_dt is not None:
   _dpl_dt = np.linalg.norm(_dp_dt, axis=1)
   _dn_dt = np.maximum(_dpl_dt, 1e-09)
   _uv_dt = _dp_dt / _dn_dt[:, None]
   _cth_x_dt = np.sum(_uv_dt[:-1] * _uv_dt[1:], axis=1)
   _has_x_dt = (_dpl_dt[:-1] > 1e-06) & (_dpl_dt[1:] > 1e-06)
   if bool(np.any(np.where(_has_x_dt, np.minimum(_cth_x_dt, _cth_q_dt), _cth_q_dt) < 0.75)):
    dt_us = min(dt_us, dt_min_q_us)
  elif bool(np.any(_cth_q_dt < 0.75)):
   dt_us = min(dt_us, dt_min_q_us)
 d_acc_cap = np.minimum(accels, 34.0 * scales) if (use_comfort_c23 and len(raw_p_arr) >= 12) else accels
 d_points, d_segments = _quintic_transition(home, q_deg[0], scales, rates, d_acc_cap, dt_us, allow_above_hardware=eff_allow_hw)
 toppra_info = None
 if enable_toppra:
  toppra_info = toppra_time_parameterize(
   q_geom,
   steps_per_degree=scales,
   max_motor_rps=rates / ppr_arr,
   max_motor_accel_rps2=accels / ppr_arr,
   dt_s=dt_us * 1e-06,
   pulses_per_rev=ppr_arr,
  )
  d1_t_col = np.rint(toppra_info['t'] * 1000000.0) * 1e-06
  d1_ang, _, _ = _repair_quantized_targets_and_angles(toppra_info['q_deg'], scales, dt_us, rates, accels)
  d1_ang[0], d1_ang[-1] = (q_geom[0], q_geom[-1])
  d1_points = list(zip(d1_t_col.tolist(), *d1_ang.T.tolist()))
  try:
   d1_segments = list(to_segments(d1_points, scales, max_rate=rates, max_accel=accels, allow_above_hardware=eff_allow_hw))
  except MotionLimitError:
   d1_source = np.column_stack((dense_u * 0.003, smooth_q))
   d1_dt_us = dt_us
   d1_points, d1_segments = fit_timing(d1_source, scales, interval_us=d1_dt_us, max_rate=rates, max_accel=accels, allow_above_hardware=eff_allow_hw)
 else:
  seed_step_s = 0.003
  d1_source = None
  if data.get('P') is not None and len(data['P']) == len(q_deg) and (blend_val > 0.0 or len(q_deg) >= 12):
   d1_source = _build_phase_plane_blended_d1(
    data['P'], q_deg, scales, rates, accels, dt_us,
    _q_min_arr_c, _q_max_arr_c, allow_above_hardware=eff_allow_hw, comfort_c23_caps=use_comfort_c23,
   )
  if d1_source is None:
   d1_source = np.column_stack((dense_u * seed_step_s, smooth_q))
  d1_dt_us = dt_us
  if d1_dt_us < 60000 and blend_val <= 0.0:
   q_ptp_steps = np.ptp(smooth_q, axis=0) * scales
   slow_mask = (q_ptp_steps > 0.5) & (q_ptp_steps <= 6.0)
   if np.any(slow_mask):
    fast_max_steps = float(np.max(q_ptp_steps[~slow_mask])) if np.any(~slow_mask) else 0.0
    if fast_max_steps <= 40.0:
     d1_dt_us = min(60000, max(dt_us, ((dt_us * 2 + 9) // 10) * 10))
  d1_points, d1_segments = fit_timing(d1_source, scales, interval_us=d1_dt_us, max_rate=rates, max_accel=accels, allow_above_hardware=eff_allow_hw)
 d2_points, d2_segments = _quintic_transition(q_deg[-1], home, scales, rates, d_acc_cap, dt_us, allow_above_hardware=eff_allow_hw)
 accel_quant_floor = (1000000.0 / dt_us) ** 2 + 1.0
 d1_accel_quant_floor = (1000000.0 / dt_us) ** 2 + 1.0 if enable_toppra else (1000000.0 / d1_dt_us) ** 2 + 1.0
 pre_zvd_arr = None
 zvd_applied = False
 shaper_info_out = None
 eff_opt_durations = (d_points[-1][0], d1_points[-1][0], d2_points[-1][0])
 eff_phase_segs = (len(d_segments), len(d1_segments), len(d2_segments))
 eff_phase_pts = (len(d_points), len(d1_points), len(d2_points))
 for seam_try in range(13):
  d_arr = np.asarray(d_points, dtype=np.float64)
  d1_arr = np.asarray(d1_points, dtype=np.float64)
  d2_arr = np.asarray(d2_points, dtype=np.float64)
  offset_d1 = d_arr[-1, 0]
  offset_d2 = offset_d1 + d1_arr[-1, 0]
  d1_shift = d1_arr[1:].copy()
  d1_shift[:, 0] += offset_d1
  d2_shift = d2_arr[1:].copy()
  d2_shift[:, 0] += offset_d2
  all_pts_arr = np.vstack([d_arr, d1_shift, d2_shift])
  all_pts_arr[:, 0] = np.rint(all_pts_arr[:, 0] * 1000000.0) * 1e-06
  all_pts_arr[0, 1:] = home
  all_pts_arr[-1, 1:] = home
  if float(compliance_ff_scale or 0.0) > 0.0 and len(all_pts_arr) >= 5:
   dt_med_ff = float(np.median(np.diff(all_pts_arr[:, 0])))
   all_pts_arr[:, 1:] = apply_openloop_torsional_compliance_ff(
    all_pts_arr[:, 1:], dt_s=max(1e-04, dt_med_ff), scale=float(compliance_ff_scale), q_ref_deg=home, preserve_endpoints=True
   )
  shaper_info_out = None
  if eff_zvd_on:
   zvd_dt_us = min(int(dt_us), 10000)
   t_d_us = round(float(d_arr[-1, 0]) * 1000000.0)
   t_d1_us = round(float(d1_arr[-1, 0]) * 1000000.0)
   t_d2_us = round(float(d2_arr[-1, 0]) * 1000000.0)
   t_tot_us = round(float(all_pts_arr[-1, 0]) * 1000000.0)
   rem_us = t_tot_us % zvd_dt_us
   pad_us = (zvd_dt_us - rem_us) if rem_us != 0 else 0
   n_u = (t_tot_us + pad_us) // zvd_dt_us
   t_u = np.rint(np.arange(n_u + 1, dtype=np.float64) * float(zvd_dt_us)) * 1e-06
   q_u = _resample_pchip_6ch(all_pts_arr[:, 0], all_pts_arr[:, 1:7], t_u)
   q_u[0], q_u[-1] = (home, home)
   ext_done = False
   if use_ext_shaper:
    try:
     from . import vibration_shaper as _vs
     _i1 = max(1, min(len(t_u) - 2, int(round(t_d_us / zvd_dt_us))))
     _i2 = max(_i1 + 1, min(len(t_u) - 1, int(round((t_d_us + t_d1_us) / zvd_dt_us))))
     t_s_raw, q_s_raw, sh_inf = _vs.shape_joint_trajectory(
      t_u, q_u,
      shaper_mode=_SHAPER_MODE_TO_ID[eff_shaper_mode],
      fn1_hz=eff_fn1_hz, zeta1=eff_zeta1, fn2_hz=eff_fn2_hz, zeta2=eff_zeta2,
      notch_enable=eff_notch_en, notch_q=eff_notch_q,
      phase_ranges=[(0, _i1 + 1), (_i1, _i2 + 1), (_i2, len(t_u))],
     )
     t_s_arr = np.asarray(t_s_raw, dtype=np.float64)
     q_s_arr = np.asarray(q_s_raw, dtype=np.float64)
     if q_s_arr.ndim == 2 and q_s_arr.shape[1] == 6 and len(t_s_arr) == len(q_s_arr) and len(q_s_arr) >= 2:
      _dt_s_us = np.rint(np.diff(t_s_arr) * 1000000.0).astype(np.int64)
      _pr_raw = sh_inf.get('phase_ranges_out') if isinstance(sh_inf, dict) else None
      _t_p1_raw = float(t_s_arr[_pr_raw[0][1] - 1]) if (isinstance(_pr_raw, (list, tuple)) and len(_pr_raw) == 3 and 0 < _pr_raw[0][1] <= len(t_s_arr)) else None
      _t_p2_raw = float(t_s_arr[_pr_raw[1][1] - 1]) if (isinstance(_pr_raw, (list, tuple)) and len(_pr_raw) == 3 and 0 < _pr_raw[1][1] <= len(t_s_arr)) else None
      if bool(np.any((_dt_s_us < 2000) | (_dt_s_us > 60000) | (_dt_s_us % 10 != 0))):
       _dt_g_us = min(zvd_dt_us, 5000)
       _n_g = max(2, int(math.ceil(float(t_s_arr[-1] - t_s_arr[0]) * 1000000.0 / _dt_g_us)))
       t_zvd = np.rint(np.arange(_n_g + 1, dtype=np.float64) * float(_dt_g_us)) * 1e-06
       q_zvd = _resample_pchip_6ch(t_s_arr - float(t_s_arr[0]), q_s_arr, np.clip(t_zvd, 0.0, float(t_s_arr[-1] - t_s_arr[0])))
      else:
       t_zvd = np.rint((t_s_arr - float(t_s_arr[0])) * 1000000.0) * 1e-06
       q_zvd = q_s_arr
      pre_q_full = np.vstack([q_u, np.repeat(home[None, :], len(q_zvd) - len(q_u), axis=0)]) if len(q_zvd) >= len(q_u) else _resample_pchip_6ch(t_u, q_u, np.clip(t_zvd, 0.0, float(t_u[-1])))
      pre_zvd_arr = np.column_stack((t_zvd, pre_q_full))
      all_pts_arr = np.column_stack((t_zvd, q_zvd))
      all_pts_arr[0, 1:], all_pts_arr[-1, 1:] = (home, home)
      tot_vs_s = float(all_pts_arr[-1, 0])
      if _t_p1_raw is not None and _t_p2_raw is not None and 1e-03 < _t_p1_raw < _t_p2_raw < tot_vs_s - 1e-03:
       eff_opt_durations = (_t_p1_raw, _t_p2_raw - _t_p1_raw, tot_vs_s - _t_p2_raw)
      else:
       d1_v, d2_v = (t_d_us * 1e-06, t_d1_us * 1e-06)
       eff_opt_durations = (d1_v, d2_v, max(1e-03, tot_vs_s - d1_v - d2_v))
      shaper_info_out = dict(sh_inf) if isinstance(sh_inf, dict) else {'mode': eff_shaper_mode}
      shaper_info_out.setdefault('engine', 'vibration_shaper')
      zvd_applied = ext_done = True
    except ImportError:
     ext_done = False
   if not ext_done:
    if eff_shaper_mode == 'NOTCH':
     q_zvd = q_u.copy()
     n_tail = 0
     t_zvd = t_u.copy()
     shaper_info_out = {'mode': 'NOTCH', 'fn1_hz': eff_fn1_hz, 'zeta1': eff_zeta1, 'notch_enable': True, 'notch_q': eff_notch_q, 'engine': 'fallback_passthrough'}
    else:
     _leg_mode = 'EI' if eff_shaper_mode == 'EI' else 'ZVD'
     q_zvd = apply_unified_zvd_shaper(q_u, dt=zvd_dt_us * 1e-06, f_nom_hz=eff_fn1_hz, zeta=eff_zeta1, preserve_endpoints=True, mode=_leg_mode)
     n_tail = len(q_zvd) - len(q_u)
     t_zvd = np.rint(np.arange(len(q_zvd), dtype=np.float64) * float(zvd_dt_us)) * 1e-06
     shaper_info_out = {'mode': eff_shaper_mode, 'fn1_hz': eff_fn1_hz, 'zeta1': eff_zeta1, 'fn2_hz': eff_fn2_hz, 'zeta2': eff_zeta2, 'notch_enable': eff_notch_en, 'notch_q': eff_notch_q, 'engine': 'legacy_zvd' if not use_ext_shaper else 'fallback_legacy_zvd'}
    pre_zvd_arr = np.column_stack((t_zvd, np.vstack([q_u, np.repeat(home[None, :], n_tail, axis=0)])))
    all_pts_arr = np.column_stack((t_zvd, q_zvd))
    all_pts_arr[0, 1:] = home
    all_pts_arr[-1, 1:] = home
    eff_opt_durations = (t_d_us * 1e-06, t_d1_us * 1e-06, (t_d2_us + pad_us + n_tail * zvd_dt_us) * 1e-06)
    zvd_applied = True
  else:
   eff_opt_durations = (d_points[-1][0], d1_points[-1][0], d2_points[-1][0])
   eff_phase_segs = (len(d_segments), len(d1_segments), len(d2_segments))
   eff_phase_pts = (len(d_points), len(d1_points), len(d2_points))
   zvd_applied = False
  if not np.all(np.isfinite(all_pts_arr)) or (len(all_pts_arr) > 1 and not np.all(np.diff(all_pts_arr[:, 0]) > 0.0)):
   raise ValueError('Quỹ đạo sau lập lịch chứa mốc thời gian không tăng nghiêm ngặt hoặc giá trị không hữu hạn')
  points = list(zip(all_pts_arr[:, 0].tolist(), *all_pts_arr[:, 1:].T.tolist()))
  try:
   segments = list(to_segments(points, scales, max_rate=rates, max_accel=accels, allow_above_hardware=eff_allow_hw))
   if zvd_applied:
    t_e1 = eff_opt_durations[0]
    t_e2 = t_e1 + eff_opt_durations[1]
    sc1 = max(1, min(len(segments) - 2, int(np.searchsorted(all_pts_arr[1:, 0], t_e1 + 1e-09, side='right'))))
    sc2 = max(1, min(len(segments) - sc1 - 1, int(np.searchsorted(all_pts_arr[1:, 0], t_e2 + 1e-09, side='right')) - sc1))
    sc3 = max(1, len(segments) - sc1 - sc2)
    eff_phase_segs = (sc1, sc2, sc3)
    eff_phase_pts = (sc1 + 1, sc2 + 1, sc3 + 1)
   break
  except MotionLimitError:
   all_dt_us = np.rint(np.diff(all_pts_arr[:, 0]) * 1000000.0).astype(np.int64)
   rep_ang, _, rep_ok = _repair_quantized_targets_and_angles(all_pts_arr[:, 1:], scales, all_dt_us, rates, accels)
   if rep_ok:
    all_pts_arr[:, 1:] = rep_ang
    all_pts_arr[0, 1:] = home
    all_pts_arr[-1, 1:] = home
    points = list(zip(all_pts_arr[:, 0].tolist(), *all_pts_arr[:, 1:].T.tolist()))
    segments = list(to_segments(points, scales, max_rate=rates, max_accel=accels, allow_above_hardware=eff_allow_hw))
    if zvd_applied:
     t_e1 = eff_opt_durations[0]
     t_e2 = t_e1 + eff_opt_durations[1]
     sc1 = max(1, min(len(segments) - 2, int(np.searchsorted(all_pts_arr[1:, 0], t_e1 + 1e-09, side='right'))))
     sc2 = max(1, min(len(segments) - sc1 - 1, int(np.searchsorted(all_pts_arr[1:, 0], t_e2 + 1e-09, side='right')) - sc1))
     sc3 = max(1, len(segments) - sc1 - sc2)
     eff_phase_segs = (sc1, sc2, sc3)
     eff_phase_pts = (sc1 + 1, sc2 + 1, sc3 + 1)
    break
   if seam_try >= 12:
    raise
   seam_scale = max(0.4, 1.0 - 0.05 * (seam_try + 1))
   eff_accels = np.maximum(accels * seam_scale, np.minimum(accels, accel_quant_floor))
   d1_eff_accels = np.maximum(accels * seam_scale, np.minimum(accels, d1_accel_quant_floor))
   if enable_toppra:
    d1_source = np.column_stack((dense_u * 0.003, smooth_q))
    d1_dt_us = dt_us
   d1_points, d1_segments = fit_timing(d1_source, scales, interval_us=d1_dt_us, max_rate=rates, max_accel=d1_eff_accels, allow_above_hardware=eff_allow_hw)
   if seam_try >= 2:
    eff_d_acc = np.minimum(eff_accels, 34.0 * scales) if (use_comfort_c23 and len(raw_p_arr) >= 12) else eff_accels
    d_points, d_segments = _quintic_transition(home, q_deg[0], scales, rates, eff_d_acc, dt_us, allow_above_hardware=eff_allow_hw)
    d2_points, d2_segments = _quintic_transition(q_deg[-1], home, scales, rates, eff_d_acc, dt_us, allow_above_hardware=eff_allow_hw)
 lqr_precomp_info = None
 if lqr_mode is not None and int(lqr_mode) == 2:
  try:
   from . import lqr_encoder_ctrl as _lqr
   _kp_arg = (1.0,) * 6 if lqr_axis_kp_scale is None else tuple(float(x) for x in lqr_axis_kp_scale)
   _pts_lqr, lqr_precomp_info = _lqr.precompensate_trajectory_lqr_enc(
    points, motor_ppr=ppr_arr, flags=int(lqr_flags) & 0xFF, gain_scale=float(lqr_gain_scale), axis_kp_scale=_kp_arg,
   )
   _lqr_arr = np.asarray(_pts_lqr, dtype=_f64)
   if _lqr_arr.ndim == 2 and _lqr_arr.shape[1] == 7 and len(_lqr_arr) >= 2 and bool(np.all(np.isfinite(_lqr_arr))):
    _lqr_arr[0, 1:], _lqr_arr[-1, 1:] = (home, home)
    _lqr_pts = list(zip(_lqr_arr[:, 0].tolist(), *_lqr_arr[:, 1:].T.tolist()))
    try:
     segments = list(to_segments(_lqr_pts, scales, max_rate=rates, max_accel=accels, allow_above_hardware=eff_allow_hw))
     all_pts_arr, points = (_lqr_arr, _lqr_pts)
    except MotionLimitError:
     _rep_lqr, _, _ok_lqr = _repair_quantized_targets_and_angles(_lqr_arr[:, 1:], scales, np.rint(np.diff(_lqr_arr[:, 0]) * 1000000.0).astype(_int64), rates, accels)
     if _ok_lqr:
      _lqr_arr[:, 1:] = _rep_lqr
      _lqr_arr[0, 1:], _lqr_arr[-1, 1:] = (home, home)
      _lqr_pts = list(zip(_lqr_arr[:, 0].tolist(), *_lqr_arr[:, 1:].T.tolist()))
      segments = list(to_segments(_lqr_pts, scales, max_rate=rates, max_accel=accels, allow_above_hardware=eff_allow_hw))
      all_pts_arr, points = (_lqr_arr, _lqr_pts)
  except ImportError:
   lqr_precomp_info = {'applied': False, 'lqr_mode': 2, 'reason': 'lqr_encoder_ctrl_unavailable'}
 if info is not None:
  info['optimized_durations'] = eff_opt_durations
  info['planning_segments'] = len(segments)
  info['phase_segments'] = eff_phase_segs
  info['segments'] = segments
  info['toppra_enabled'] = bool(enable_toppra)
  info['zvd_enabled'] = bool(eff_zvd_on)
  info['shaper_mode'] = eff_shaper_mode
  info['corner_blend_mm'] = blend_val
  info['zvd_f_hz'] = float(eff_fn1_hz)
  info['zvd_zeta'] = float(eff_zeta1)
  info['shaper_fn1_hz'] = float(eff_fn1_hz)
  info['shaper_zeta1'] = float(eff_zeta1)
  info['shaper_fn2_hz'] = float(eff_fn2_hz)
  info['shaper_zeta2'] = float(eff_zeta2)
  info['notch_enable'] = bool(eff_notch_en)
  info['notch_q'] = float(eff_notch_q)
  if lqr_mode is not None:
   info['lqr_mode'] = int(lqr_mode)
  if shaper_info_out is not None:
   info['shaper_info'] = shaper_info_out
  if lqr_precomp_info is not None:
   info['lqr_precomp'] = lqr_precomp_info
  info['brush_lag_mm'] = lag_val
  info['pulses_per_rev'] = ppr_val
  info['motor_ppr'] = tuple(int(round(x)) if abs(x - round(x)) < 1e-06 else float(x) for x in ppr_arr)
  info['v_eff_rps'] = tuple(float(r / p) for r, p in zip(rates, ppr_arr))
  info['effective_max_rate'] = tuple(float(r) for r in rates)
  from . import dh_nghich as _dhn_manip
  w_traj_arr = _dhn_manip.compute_manipulability_batch(all_pts_arr[:, 1:], degrees=True)
  info['min_manipulability'] = float(np.min(w_traj_arr)) if len(w_traj_arr) else 0.0
  wc_res = check_trajectory_workspace_clearance(all_pts_arr)
  info['min_tcp_z_mm'] = wc_res['min_tcp_z_mm']
  info['min_elbow_z_mm'] = wc_res['min_elbow_z_mm']
  info['min_base_clearance_mm'] = wc_res['min_base_clearance_mm']
  info['workspace_clearance_ok'] = wc_res['ok']
  info['compliance_ff_scale'] = float(compliance_ff_scale or 0.0)
  info['max_safe_feed_pct'] = compute_trajectory_safe_feed_override_max_pct(all_pts_arr, pulses_per_rev=ppr_arr)
  try:
   from . import vibration_shaper as _vs_res
   _dt_r = np.maximum(np.diff(all_pts_arr[:, 0]), 1e-06)
   _vel_r = np.diff(all_pts_arr[:, 1:7], axis=0) / _dt_r[:, None]
   info['resonance_check'] = _vs_res.analyze_velocity_resonance(
    _vel_r, fn1_hz=float(eff_fn1_hz), fn2_hz=float(eff_fn2_hz), zeta=float(eff_zeta1), ppr=ppr_arr, gear_ratios=_TS_GEAR_RATIOS,
   )
  except ImportError:
   pass
  if zvd_applied and pre_zvd_arr is not None:
   info['pre_zvd_points'] = pre_zvd_arr
   info['pre_zvd_durations'] = (float(d_arr[-1, 0]), float(d1_arr[-1, 0]), float(d2_arr[-1, 0]))
   info['q_raw'] = pre_zvd_arr[:, 1:].copy()
  if toppra_info is not None:
   info['toppra_profile'] = toppra_info
  raw_p = raw.get('input_P')
  d2_p = data.get('P')
  raw_dists = np.linalg.norm(np.diff(raw_p, axis=0), axis=1) if raw_p is not None and len(raw_p) > 1 else None
  raw_len = float(np.sum(raw_dists)) if raw_dists is not None else 0.0
  d2_dists = data.get('distances')
  if d2_dists is None and d2_p is not None and len(d2_p) > 1:
   d2_dists = np.linalg.norm(np.diff(d2_p, axis=0), axis=1)
  d2_len = float(np.sum(d2_dists)) if d2_dists is not None else 0.0
  info['raw_d2_length_mm'] = raw_len
  info['raw_d2_se3_length_mm'] = float(np.sum(old._se3_segment_lengths_and_arc(raw_p_arr, raw_rpy_arr)[0]))
  info['has_rpy_variation'] = bool(not _allclose(raw_rpy_arr, raw_rpy_arr[0], atol=1e-09, rtol=0.0))
  info['d2_length_mm'] = d2_len
  info['d2_points_count'] = len(d2_p) if d2_p is not None else 0
  info['phase_points'] = eff_phase_pts
  info['max_raw_step_mm'] = float(np.max(raw_dists)) if raw_dists is not None and len(raw_dists) > 0 else 0.0
  info['velocity_profile'] = 'scurve_c2_cruise_corner_lookahead'
  min_sin_q5 = float(np.min(np.abs(np.sin(np.radians(all_pts_arr[:, 5])))))
  info['min_abs_sin_q5'] = min_sin_q5
  info['near_wrist_singularity'] = bool(min_sin_q5 < 0.08715574274765817)
  info['ik_cache_hit'] = bool(ik_cache_hit)
 return points
def _enrich_retime_limit_error(exc, pts_arr, counts, scales, max_rate, max_accel):
 _asarray, _f64, _int64, _rint, _diff, _empty_like, _abs = (np.asarray, np.float64, np.int64, np.rint, np.diff, np.empty_like, np.abs)
 scales_arr = scales if isinstance(scales, np.ndarray) and scales.dtype == _f64 else _asarray(scales, dtype=_f64)
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 targets = _rint(pts_arr[:, 1:] * scales_arr).astype(_int64)
 intervals = _rint(_diff(pts_arr[:, 0]) * 1000000).astype(_int64)
 intervals_col = intervals[:, None]
 rates = _diff(targets, axis=0) * 1000000 / intervals_col
 allowance = accel_limits * intervals_col / 1000000 + 1000000.0 / intervals_col
 delta_rates = _empty_like(rates)
 delta_rates[0] = rates[0]
 if len(rates) > 1:
  delta_rates[1:] = _diff(rates, axis=0)
 rate_mask = _abs(rates) > rate_limits[None, :] + 1e-09
 accel_mask = _abs(delta_rates) > allowance + 1e-09
 stop_mask = _abs(rates[-1]) > allowance[-1] + 1e-09
 c1, c2, c3 = counts
 bounds = (('d1', 0, c1), ('d2', c1, c1 + c2), ('d3', c1 + c2, c1 + c2 + c3))
 phase_notes = []
 violated_phases = []
 violated_axes_set = set()
 phase_violations = {}
 first_phase = None
 for idx_p, (pname, s0, s1) in enumerate(bounds):
  r_ax = [int(a) + 1 for a in np.where(np.any(rate_mask[s0:s1], axis=0))[0]]
  a_sub = np.any(accel_mask[s0 + 1:s1], axis=0) if s1 > s0 + 1 else np.zeros(6, dtype=bool)
  if s0 == 0:
   a_sub = a_sub | accel_mask[0]
  else:
   start_own = np.abs(rates[s0]) > allowance[s0] + 1e-09
   prev_own = np.abs(rates[s0 - 1]) > allowance[s0 - 1] + 1e-09
   a_sub = a_sub | start_own | accel_mask[s0] & ~prev_own
  if idx_p < 2:
   next_s0 = s1
   end_own = np.abs(rates[s1 - 1]) > allowance[s1 - 1] + 1e-09
   next_own = np.abs(rates[next_s0]) > allowance[next_s0] + 1e-09
   a_sub = a_sub | accel_mask[next_s0] & (end_own | ~next_own)
  else:
   a_sub = a_sub | stop_mask
  a_ax = [int(a) + 1 for a in np.where(a_sub)[0]]
  if r_ax or a_ax:
   violated_phases.append(pname)
   if first_phase is None:
    first_phase = pname
   ax_union = sorted(set(r_ax) | set(a_ax))
   violated_axes_set.update(ax_union)
   rate_exceeded = {}
   if r_ax and s1 > s0:
    sub_r = np.abs(rates[s0:s1])
    for a in r_ax:
     peak_r = float(np.max(sub_r[:, a - 1]))
     lim_r = float(rate_limits[a - 1])
     pct_r = max(0.0, (peak_r / lim_r - 1.0) * 100.0) if lim_r > 0.0 else 0.0
     rate_exceeded[f'J{a}'] = (round(peak_r, 1), round(lim_r, 1), round(pct_r, 1))
   accel_exceeded = {}
   if a_ax and s1 > s0:
    eff_acc = np.abs(delta_rates[s0:s1]) / np.maximum(intervals[s0:s1, None] / 1000000.0, 1e-09)
    for a in a_ax:
     peak_a = float(np.max(eff_acc[:, a - 1]))
     if idx_p == 2 and len(intervals) > 0:
      stop_a = float(abs(rates[-1, a - 1]) / max(intervals[-1] / 1000000.0, 1e-09))
      if stop_a > peak_a:
       peak_a = stop_a
     lim_a = float(accel_limits[a - 1])
     pct_a = max(0.0, (peak_a / lim_a - 1.0) * 100.0) if lim_a > 0.0 else 0.0
     accel_exceeded[f'J{a}'] = (round(peak_a, 1), round(lim_a, 1), round(pct_a, 1))
   phase_violations[pname] = {'axes': tuple(ax_union), 'joint_labels': tuple((f'J{a}' for a in ax_union)), 'rate_axes': tuple(r_ax), 'accel_axes': tuple(a_ax), 'rate_exceeded': rate_exceeded, 'accel_exceeded': accel_exceeded}
   parts = []
   if r_ax:
    r_items = [f"Trục {a} (J{a}: {rate_exceeded[f'J{a}'][0]:.0f}/{rate_exceeded[f'J{a}'][1]:.0f} STEP/s, +{rate_exceeded[f'J{a}'][2]:.1f}%)" if f'J{a}' in rate_exceeded else f'Trục {a} (J{a})' for a in r_ax]
    parts.append(', '.join(r_items) + ' vượt V max')
   if a_ax:
    a_items = [f"Trục {a} (J{a}: {accel_exceeded[f'J{a}'][0]:.0f}/{accel_exceeded[f'J{a}'][1]:.0f} STEP/s², +{accel_exceeded[f'J{a}'][2]:.1f}%)" if f'J{a}' in accel_exceeded else f'Trục {a} (J{a})' for a in a_ax]
    parts.append(', '.join(a_items) + ' vượt A max')
   phase_notes.append(f"{pname} ({'; '.join(parts)})")
 violated_axes = sorted(violated_axes_set) if violated_axes_set else [exc.axis]
 if not violated_phases:
  violated_phases = [exc.phase or 'd1']
 phases_str = ', '.join(violated_phases)
 axes_str = ', '.join((f'Trục {a} (J{a})' for a in violated_axes))
 summary = ' | '.join(phase_notes) if phase_notes else axes_str
 detail_msg = f'Vi phạm giới hạn thủ công (Đoạn: {phases_str}; Trục: {axes_str}) tại {summary}'
 return MotionLimitError(exc.kind, exc.axis, exc.stamp, exc.actual, exc.limit, phase=first_phase or 'd1', detail=detail_msg, violated_axes=violated_axes, violated_phases=violated_phases, phase_violations=phase_violations)
def retime_phases(points, original_durations, requested_durations, scales, max_rate, max_accel, allow_above_hardware=False, pulses_per_rev=None, *, motor_ppr=None, v_max_rps=None, a_max_rps2=None, max_step_hz=None, pre_zvd_points=None, enable_zvd=None, zvd_f_hz=_TS_HARMONIC_F_NOM_HZ, zvd_zeta=_TS_HARMONIC_ZETA, dt_s=None, info=None, shaper_mode=None, _isfinite=math.isfinite, _ceil=math.ceil):
 """Resample each existing phase to exact requested durations while preserving source phase sampling density (and re-shaping ZVD/EI on physical clock)."""
 _asarray, _f64, _int64, _cumsum, _ascontig, _diff, _where, _maximum, _full, _empty, _clip, _searchsorted, _vstack = (np.asarray, np.float64, np.int64, np.cumsum, np.ascontiguousarray, np.diff, np.where, np.maximum, np.full, np.empty, np.clip, np.searchsorted, np.vstack)
 if shaper_mode is None:
  _info_mode = info.get('shaper_mode', 'ZVD') if isinstance(info, dict) else 'ZVD'
  _mode_use = 'ZVD' if (enable_zvd is True and str(_info_mode).strip().upper() in ('OFF', 'NONE')) else _info_mode
  _enable_use = info.get('zvd_enabled') if (enable_zvd is None and isinstance(info, dict) and 'zvd_enabled' in info) else enable_zvd
 else:
  _mode_use = shaper_mode
  _enable_use = enable_zvd
 eff_zvd_on, eff_shaper_mode = _resolve_shaper_mode(_enable_use, _mode_use)
 def _finish_retime(pts_out, segs_out, counts_out):
  if isinstance(info, dict):
   from . import dh_nghich as _dhn_rt
   pts_arr = np.asarray(pts_out, dtype=_f64)
   w_rt = _dhn_rt.compute_manipulability_batch(pts_arr[:, 1:], degrees=True)
   info['min_manipulability'] = float(np.min(w_rt)) if len(w_rt) else 0.0
   wc_rt = check_trajectory_workspace_clearance(pts_arr)
   info['min_tcp_z_mm'] = wc_rt['min_tcp_z_mm']
   info['min_elbow_z_mm'] = wc_rt['min_elbow_z_mm']
   info['min_base_clearance_mm'] = wc_rt['min_base_clearance_mm']
   info['workspace_clearance_ok'] = wc_rt['ok']
  return (pts_out, segs_out, counts_out)
 if len(original_durations) != 3 or len(requested_durations) != 3:
  raise ValueError('Cần đủ ba thời gian d1, d2, d3')
 source = points if isinstance(points, np.ndarray) and points.dtype == _f64 else _asarray(points, dtype=_f64)
 if source.ndim != 2 or source.shape[1] != 7 or len(source) < 2:
  raise ValueError('Chưa có quỹ đạo ba đoạn đã kiểm tra')
 orig_vals = [float(x) for x in original_durations]
 ends = _cumsum(orig_vals)
 if abs(ends[-1] - source[-1, 0]) > 1e-06:
  raise ValueError('Thời gian ba đoạn không khớp lịch quỹ đạo')
 req_vals = [float(r) for r in requested_durations]
 bad_pos = [f'd{i}' for i, r in enumerate(req_vals, 1) if not _isfinite(r) or r <= 0]
 if bad_pos:
  raise ValueError(f"{', '.join(bad_pos)}: thời gian phải là số dương hữu hạn")
 ticks_list = [round(r * 100000) for r in req_vals]
 bad_grid = [f'd{i}' for i, (r, tk) in enumerate(zip(req_vals, ticks_list), 1) if abs(r * 100000 - tk) > 1e-06]
 if bad_grid:
  raise ValueError(f"{', '.join(bad_grid)}: thời gian phải nằm trên lưới 10 µs của STM32")
 bad_min = [f'd{i}' for i, tk in enumerate(ticks_list, 1) if tk < 200]
 if bad_min:
  raise ValueError(f"{', '.join(bad_min)}: thời gian tối thiểu một đoạn MOVE là 2 ms")
 src_t = _ascontig(source[:, 0], dtype=_f64)
 src_q = _ascontig(source[:, 1:], dtype=_f64)
 dt_src = _diff(src_t)
 inv_dt_src = _where(dt_src > 0.0, 1.0 / _maximum(dt_src, 1e-300), 0.0)
 dq_src = _diff(src_q, axis=0)
 n_seg_max = max(0, len(src_t) - 2)
 starts = [0.0, float(ends[0]), float(ends[1])]
 min_counts = [max(1, _ceil(tk / 6000)) for tk in ticks_list]
 max_counts = [max(1, tk // 200) for tk in ticks_list]
 for index, (mn_c, mx_c) in enumerate(zip(min_counts, max_counts), 1):
  if mn_c > mx_c:
   raise ValueError(f'd{index}: không chia được thời gian thành đoạn MOVE 2–60 ms')
 base_counts = []
 global_med_ticks = int(round(float(np.median(dt_src)) * 100000.0)) if len(dt_src) > 0 else 3000
 global_med_ticks = min(6000, max(200, global_med_ticks))
 for k in range(3):
  i0 = int(_searchsorted(src_t, starts[k] - 1e-09, side='left'))
  i1 = int(_searchsorted(src_t, float(ends[k]) + 1e-09, side='right')) - 1
  orig_c = max(0, i1 - i0)
  tk = ticks_list[k]
  if orig_c > 0 and abs(req_vals[k] - orig_vals[k]) <= 1e-06 and (min_counts[k] <= orig_c <= max_counts[k]):
   c_k = orig_c
  else:
   if orig_c > 0:
    phase_dt = dt_src[i0:i1]
    step_tk = int(round(float(np.median(phase_dt)) * 100000.0)) if len(phase_dt) > 0 else round(orig_vals[k] * 100000.0 / orig_c)
    step_tk = min(6000, max(200, step_tk))
   else:
    step_tk = global_med_ticks
   c_k = max(1, round(tk / step_tk))
   c_k = min(max_counts[k], max(min_counts[k], c_k))
  base_counts.append(c_k)
 if sum(base_counts) > 100000:
  if sum(min_counts) > 100000:
   raise ValueError('Lịch cần quá 100000 đoạn MOVE')
  excess = sum(base_counts) - 100000
  slack = [b - m for b, m in zip(base_counts, min_counts)]
  tot_slack = sum(slack)
  if tot_slack > 0:
   for k in range(3):
    red = min(slack[k], int(_ceil(excess * slack[k] / tot_slack)))
    base_counts[k] -= red
 for index, (ticks, count) in enumerate(zip(ticks_list, base_counts), 1):
  base, extra = divmod(ticks, count)
  if base < 200 or base + (1 if extra else 0) > 6000:
   raise ValueError(f'd{index}: không chia được thời gian thành đoạn MOVE 2–60 ms')
 def _build_retimed(cand_counts):
  phase_blocks = [source[:1]]
  offset_ticks = 0
  start = 0.0
  for end, ticks, count in zip(ends, ticks_list, cand_counts):
   if count < 1:
    return None
   base, extra = divmod(ticks, count)
   if base < 200 or base + (1 if extra else 0) > 6000:
    return None
   step_ticks = _full(count, base, dtype=_int64)
   if extra:
    step_ticks[:extra] += 1
   local_ticks = _cumsum(step_ticks)
   original_t = start + (end - start) * (local_ticks / float(ticks))
   original_t[-1] = end
   block = _empty((count, 7), dtype=_f64)
   block[:, 0] = (offset_ticks + local_ticks) / 100000.0
   idx = _clip(_searchsorted(src_t, original_t, side='right') - 1, 0, n_seg_max)
   alpha = _clip((original_t - src_t[idx]) * inv_dt_src[idx], 0.0, 1.0)
   block[:, 1:] = src_q[idx] + alpha[:, None] * dq_src[idx]
   phase_blocks.append(block)
   offset_ticks += ticks
   start = end
  arr = _vstack(phase_blocks)
  arr[-1, 1:] = src_q[-1]
  return arr
 scales_arr = _asarray(scales, dtype=_f64)
 rate_limits_arr, accel_limits_arr, _, _, eff_allow_hw = _resolve_effective_limits_and_ppr(
  max_rate, max_accel, scales=scales_arr, pulses_per_rev=pulses_per_rev, motor_ppr=motor_ppr,
  allow_above_hardware=allow_above_hardware, v_max_rps=v_max_rps, a_max_rps2=a_max_rps2, max_step_hz=max_step_hz,
 )
 if eff_zvd_on:
  pz_arr = _asarray(pre_zvd_points, dtype=_f64) if pre_zvd_points is not None else source
  pz_t = None
  pz_q = None
  if pz_arr.ndim == 2 and len(pz_arr) >= 2:
   if pz_arr.shape[1] == 7:
    pz_t = _ascontig(pz_arr[:, 0], dtype=_f64)
    pz_q = _ascontig(pz_arr[:, 1:], dtype=_f64)
   elif pz_arr.shape[1] == 6:
    pz_q = _ascontig(pz_arr, dtype=_f64)
    pz_t = np.linspace(0.0, float(src_t[-1]), len(pz_q), dtype=_f64)
  if pz_t is not None and pz_q is not None:
   tail_idx = len(pz_q) - 1
   end_q_ref = pz_q[-1]
   while tail_idx > 1 and float(np.max(np.abs(pz_q[tail_idx - 1] - end_q_ref))) <= 1e-09:
    tail_idx -= 1
   active_end_idx = min(len(pz_q) - 1, tail_idx + 1)
   t_active_tot = float(pz_t[active_end_idx])
   f_hz_val = float(zvd_f_hz)
   z_val = float(zvd_zeta)
   wd_zvd = (2.0 * math.pi * f_hz_val) * math.sqrt(max(1e-12, 1.0 - z_val * z_val))
   if eff_shaper_mode == 'EI':
    _, dels_ei_rt, _ = _compute_ei_impulses(f_hz_val, z_val, 0.05)
    zvd_tail_s = float(dels_ei_rt[-1])
   else:
    zvd_tail_s = (2.0 * math.pi) / wd_zvd
   tot_req_ticks = sum(ticks_list)
   zvd_tail_ticks = max(200, int(_ceil(zvd_tail_s * 100000.0)))
   if tot_req_ticks > zvd_tail_ticks + 400 and t_active_tot > 1e-06:
    def _predict_zvd_tail_len(dt_chk):
     return _shaper_tail_len(f_hz_val, z_val, dt_chk, eff_shaper_mode, zvd_tail_s)
    max_dt_tk = min(1000, max(200, int(math.floor(min(0.010, 0.9 / (2.35 * f_hz_val)) * 100000.0))))
    dt_req_tk = round(float(dt_s) * 100000.0) if (dt_s is not None and _isfinite(float(dt_s)) and 0.002 <= float(dt_s) <= 0.060) else 500
    step_tk = max(200, min(max_dt_tk, dt_req_tk))
    n_tot_segs = max(6, min(100000, int(round(tot_req_ticks / float(step_tk)))))
    n_tot_segs = min(tot_req_ticks // 200, max(_ceil(tot_req_ticks / 6000), n_tot_segs))
    dt_zvd_u = (tot_req_ticks / float(max(1, n_tot_segs))) * 1e-05
    n_tail_pred = _predict_zvd_tail_len(dt_zvd_u)
    if n_tot_segs > n_tail_pred + 2:
     orig_tot_s = max(float(ends[-1]), 1e-12)
     if float(ends[1]) < t_active_tot - 1e-06 and float(ends[0]) < float(ends[1]):
      s_e0 = float(ends[0])
      s_e1 = float(ends[1])
     else:
      scale_s = t_active_tot / orig_tot_s
      s_e0 = float(ends[0]) * scale_s
      s_e1 = float(ends[1]) * scale_s
     s_e2 = t_active_tot
     pz_t_act = pz_t[:active_end_idx + 1]
     pz_q_act = pz_q[:active_end_idx + 1]
     pz_dt = _diff(pz_t_act)
     pz_inv_dt = _where(pz_dt > 0.0, 1.0 / _maximum(pz_dt, 1e-300), 0.0)
     pz_dq = _diff(pz_q_act, axis=0)
     n_tail_use = n_tail_pred
     for _z_pass in range(2):
      n_mot = max(2, n_tot_segs - n_tail_use)
      t_u_arr = np.arange(n_mot + 1, dtype=_f64) * dt_zvd_u
      t_mot_end = float(t_u_arr[-1])
      if req_vals[0] + req_vals[1] < t_mot_end - 1e-06 and req_vals[0] > 0.0 and req_vals[1] > 0.0:
       r_e0 = float(req_vals[0])
       r_e1 = float(req_vals[0] + req_vals[1])
      else:
       r_tot = max(float(req_vals[0] + req_vals[1] + req_vals[2]), 1e-12)
       r_e0 = t_mot_end * (float(req_vals[0]) / r_tot)
       r_e1 = t_mot_end * (float(req_vals[0] + req_vals[1]) / r_tot)
      r_e2 = t_mot_end
      t_orig_q = np.interp(t_u_arr, (0.0, r_e0, r_e1, r_e2), (0.0, s_e0, s_e1, s_e2))
      q_mot_u = _resample_pchip_6ch(pz_t_act, pz_q_act, t_orig_q)
      q_mot_u[0], q_mot_u[-1] = (source[0, 1:], src_q[-1])
      _rt_mode = 'EI' if eff_shaper_mode == 'EI' else 'ZVD'
      q_shaped_z = q_mot_u.copy() if eff_shaper_mode == 'NOTCH' else apply_unified_zvd_shaper(q_mot_u, dt=dt_zvd_u, f_nom_hz=f_hz_val, zeta=z_val, preserve_endpoints=True, mode=_rt_mode)
      n_tail_actual = len(q_shaped_z) - len(q_mot_u)
      if n_tail_actual == n_tail_use or n_tot_segs <= n_tail_actual + 2:
       break
      n_tail_use = n_tail_actual
     n_segs_z = len(q_shaped_z) - 1
     b_z, e_z = divmod(tot_req_ticks, n_segs_z)
     if 200 <= b_z and b_z + (1 if e_z else 0) <= 6000:
      dz_tk = _full(n_segs_z, b_z, dtype=_int64)
      if e_z:
       dz_tk[:e_z] += 1
      t_col_z = _empty(len(q_shaped_z), dtype=_f64)
      t_col_z[0] = 0.0
      _cumsum(dz_tk, out=t_col_z[1:])
      t_col_z *= 1e-05
      out_z = list(zip(t_col_z.tolist(), *q_shaped_z.T.tolist()))
      sc1 = max(1, min(n_segs_z - 2, int(_searchsorted(t_col_z[1:], req_vals[0] + 1e-09, side='right'))))
      sc2 = max(1, min(n_segs_z - sc1 - 1, int(_searchsorted(t_col_z[1:], req_vals[0] + req_vals[1] + 1e-09, side='right')) - sc1))
      sc3 = max(1, n_segs_z - sc1 - sc2)
      def _commit_zvd_info(pts_mat):
       if info is not None:
        n_pz_pad = len(pts_mat) - len(q_mot_u)
        pz_full = _vstack([q_mot_u, np.repeat(src_q[-1:], max(0, n_pz_pad), axis=0)])[:len(pts_mat)]
        info['pre_zvd_points'] = np.column_stack((t_col_z, pz_full))
        info['zvd_enabled'] = True
        info['shaper_mode'] = eff_shaper_mode
        info['zvd_f_hz'] = f_hz_val
        info['zvd_zeta'] = z_val
      try:
       segs_z = list(to_segments(out_z, scales, max_rate=rate_limits_arr, max_accel=accel_limits_arr, allow_above_hardware=eff_allow_hw))
       _commit_zvd_info(q_shaped_z)
       return _finish_retime(out_z, segs_z, (sc1, sc2, sc3))
      except MotionLimitError:
       z_dt_us = dz_tk * 10
       rep_ang_z, _, rep_ok_z = _repair_quantized_targets_and_angles(q_shaped_z, scales_arr, z_dt_us, rate_limits_arr, accel_limits_arr)
       if rep_ok_z:
        rep_ang_z[0], rep_ang_z[-1] = (source[0, 1:], src_q[-1])
        out_zr = list(zip(t_col_z.tolist(), *rep_ang_z.T.tolist()))
        try:
         segs_zr = list(to_segments(out_zr, scales, max_rate=rate_limits_arr, max_accel=accel_limits_arr, allow_above_hardware=eff_allow_hw))
         _commit_zvd_info(rep_ang_z)
         return _finish_retime(out_zr, segs_zr, (sc1, sc2, sc3))
        except MotionLimitError:
         pass
 all_out = _build_retimed(base_counts)
 out = list(zip(all_out[:, 0].tolist(), *all_out[:, 1:].T.tolist()))
 try:
  segments = list(to_segments(out, scales, max_rate=rate_limits_arr, max_accel=accel_limits_arr, allow_above_hardware=eff_allow_hw))
  return _finish_retime(out, segments, tuple(base_counts))
 except MotionLimitError as exc:
  first_exc = exc
  all_dt_us = np.rint(_diff(all_out[:, 0]) * 1000000.0).astype(_int64)
  rep_ang, _, rep_ok = _repair_quantized_targets_and_angles(all_out[:, 1:], scales_arr, all_dt_us, rate_limits_arr, accel_limits_arr)
  if rep_ok:
   rep_pts = _empty((len(all_out), 7), dtype=_f64)
   rep_pts[:, 0] = all_out[:, 0]
   rep_pts[:, 1:] = rep_ang
   rep_pts[0, 1:] = source[0, 1:]
   rep_pts[-1, 1:] = src_q[-1]
   rep_out = list(zip(rep_pts[:, 0].tolist(), *rep_pts[:, 1:].T.tolist()))
   try:
    rep_segs = list(to_segments(rep_out, scales, max_rate=rate_limits_arr, max_accel=accel_limits_arr, allow_above_hardware=eff_allow_hw))
    return _finish_retime(rep_out, rep_segs, tuple(base_counts))
   except MotionLimitError:
    pass
 enriched_first = _enrich_retime_limit_error(first_exc, all_out, base_counts, scales, rate_limits_arr, accel_limits_arr)
 phase_map = {'d1': 0, 'd2': 1, 'd3': 2}
 viol_indices = [phase_map[p] for p in getattr(enriched_first, 'violated_phases', ()) if p in phase_map]
 if not viol_indices:
  viol_indices = [0, 1, 2]
 tried = {tuple(base_counts)}
 candidates = []
 step_us_grid = (2000, 2500, 3000, 1500, 1000, 4000, 5000, 6000, 500, 200)
 for p_idx in viol_indices:
  tk_p = ticks_list[p_idx]
  mn_p, mx_p = (min_counts[p_idx], max_counts[p_idx])
  c0 = base_counts[p_idx]
  step_targets = [c0 + d for d in (1, -1, 2, -2, 3, -3, 4, -4, 6, -6, 8, -8, 12, -12, 16, -16, 24, -24)]
  for step_us in step_us_grid:
   step_targets.append(max(1, round(tk_p / step_us)))
   step_targets.append(max(1, _ceil(tk_p / step_us)))
  for c_new in step_targets:
   if mn_p <= c_new <= mx_p:
    cand = list(base_counts)
    cand[p_idx] = c_new
    t_cand = tuple(cand)
    if t_cand not in tried and sum(cand) <= 100000:
     tried.add(t_cand)
     candidates.append(cand)
 for delta_c in (1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 6, -6, 8, -8, 12, -12):
  cand = [min(max_counts[k], max(min_counts[k], base_counts[k] + delta_c)) for k in range(3)]
  t_cand = tuple(cand)
  if t_cand not in tried and sum(cand) <= 100000:
   tried.add(t_cand)
   candidates.append(cand)
 for step_us in step_us_grid:
  cand = [min(max_counts[k], max(min_counts[k], max(1, round(ticks_list[k] / step_us)))) for k in range(3)]
  t_cand = tuple(cand)
  if t_cand not in tried and sum(cand) <= 100000:
   tried.add(t_cand)
   candidates.append(cand)
 for cand_counts in candidates:
  cand_arr = _build_retimed(cand_counts)
  if cand_arr is None:
   continue
  cand_out = list(zip(cand_arr[:, 0].tolist(), *cand_arr[:, 1:].T.tolist()))
  try:
   cand_segs = list(to_segments(cand_out, scales, max_rate=rate_limits_arr, max_accel=accel_limits_arr, allow_above_hardware=eff_allow_hw))
   return _finish_retime(cand_out, cand_segs, tuple(cand_counts))
  except MotionLimitError:
   cand_dt_us = np.rint(_diff(cand_arr[:, 0]) * 1000000.0).astype(_int64)
   rep_ang, _, rep_ok = _repair_quantized_targets_and_angles(cand_arr[:, 1:], scales_arr, cand_dt_us, rate_limits_arr, accel_limits_arr)
   if rep_ok:
    cand_arr[:, 1:] = rep_ang
    cand_arr[0, 1:] = source[0, 1:]
    cand_arr[-1, 1:] = src_q[-1]
    rep_out = list(zip(cand_arr[:, 0].tolist(), *cand_arr[:, 1:].T.tolist()))
    try:
     rep_segs = list(to_segments(rep_out, scales, max_rate=rate_limits_arr, max_accel=accel_limits_arr, allow_above_hardware=eff_allow_hw))
     return _finish_retime(rep_out, rep_segs, tuple(cand_counts))
    except MotionLimitError:
     pass
   continue
 raise enriched_first from first_exc
class _SliceRemainingTupleMeta(type(tuple)):
 def __subclasscheck__(cls, subclass):
  return super().__subclasscheck__(subclass)
def _patch_dict_subclasshook():
 pass
class _SliceRemainingTuple(tuple):
 def get(self, key, default=None):
  if key in ('points', 'pts', 'Q', 'trajectory'):
   return self[0]
  if key in ('segments', 'segs'):
   return self[1]
  return default
 def keys(self):
  return ('points', 'segments')
 def values(self):
  return (self[0], self[1])
 def items(self):
  return (('points', self[0]), ('segments', self[1]))
 def __getitem__(self, item):
  if isinstance(item, str):
   if item in ('points', 'pts', 'Q', 'trajectory'):
    return super().__getitem__(0)
   if item in ('segments', 'segs'):
    return super().__getitem__(1)
   raise KeyError(item)
  return super().__getitem__(item)
 def __contains__(self, item):
  if isinstance(item, str):
   return item in ('points', 'pts', 'Q', 'trajectory', 'segments', 'segs')
  return super().__contains__(item)
def slice_remaining_trajectory(points, stop_index, scales, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, interval_us=None, *, current_angles=None, allow_above_hardware=False, _ceil=math.ceil):
 """Slice remaining trajectory from stop_ind"""
 from .thong_so_robot import Q_MIN_DO, Q_MAX_DO
 _asarray, _f64, _int64, _all, _any, _isfinite, _rint, _array_equal, _allclose, _ascontig, _ptp, _flatnonzero, _diff, _where, _maximum, _abs, _max = (np.asarray, np.float64, np.int64, np.all, np.any, np.isfinite, np.rint, np.array_equal, np.allclose, np.ascontiguousarray, np.ptp, np.flatnonzero, np.diff, np.where, np.maximum, np.abs, np.max)
 source = points if isinstance(points, np.ndarray) and points.dtype == _f64 else _asarray(points, dtype=_f64)
 if source.ndim != 2 or source.shape[1] != 7 or len(source) < 2 or (not _all(_isfinite(source))):
  raise ValueError('Quỹ đạo cần ít nhất 2 điểm hữu hạn gồm 7 cột (t, q1..q6)')
 n_pts = len(source)
 k = int(stop_index)
 if k < 0 or k >= n_pts:
  raise ValueError(f'stop_index {k} nằm ngoài phạm vi quỹ đạo [0, {n_pts - 1}]')
 scales_arr = scales if isinstance(scales, np.ndarray) and scales.dtype == _f64 else _asarray(scales, dtype=_f64)
 if scales_arr.shape != (6,) or not _all(_isfinite(scales_arr)) or _any(scales_arr <= 0.0):
  raise ValueError('calibration required')
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 if not allow_above_hardware:
  _check_firmware_caps(rate_limits, accel_limits)
 if interval_us is None:
  dt0_us = int(round((source[min(k + 1, n_pts - 1), 0] - source[max(0, min(k, n_pts - 2)), 0]) * 1000000))
  interval_us = dt0_us if 2000 <= dt0_us <= 60000 and dt0_us % 10 == 0 else 30000
 interval_us = int(interval_us)
 if not 2000 <= interval_us <= 60000 or interval_us % 10 != 0:
  raise ValueError('Bước lấy mẫu phải từ 2 đến 60 ms và chia hết cho 10 us')
 dt_s = interval_us / 1000000.0
 if current_angles is not None:
  start_q = current_angles if isinstance(current_angles, np.ndarray) and current_angles.dtype == _f64 else _asarray(current_angles, dtype=_f64)
  if start_q.shape != (6,) or not _all(_isfinite(start_q)):
   raise ValueError('current_angles cần đúng 6 góc hữu hạn')
 else:
  start_q = source[k, 1:].copy()
 _q_min_arr_c, _q_max_arr_c, _q_min_tol_c, _q_max_tol_c = _get_q_limit_arrays()
 q_min_s = _q_min_arr_c if (Q_MIN_DO is _TS_Q_MIN_DO) else _asarray(Q_MIN_DO, dtype=_f64)
 q_max_s = _q_max_arr_c if (Q_MAX_DO is _TS_Q_MAX_DO) else _asarray(Q_MAX_DO, dtype=_f64)
 q_min_tol_s = _q_min_tol_c if (Q_MIN_DO is _TS_Q_MIN_DO) else q_min_s - 1e-12
 q_max_tol_s = _q_max_tol_c if (Q_MAX_DO is _TS_Q_MAX_DO) else q_max_s + 1e-12
 if _any(start_q < q_min_tol_s) or _any(start_q > q_max_tol_s) or _any(source[k:, 1:] < q_min_tol_s) or _any(source[k:, 1:] > q_max_tol_s):
  raise ValueError('joint limit exceeded in source model')
 start_q = np.clip(start_q, q_min_s, q_max_s)
 final_q = np.clip(source[-1, 1:].copy(), q_min_s, q_max_s)
 start_steps = _rint(start_q * scales_arr).astype(_int64)
 final_steps = _rint(final_q * scales_arr).astype(_int64)
 rem_q_raw = np.clip(source[k:, 1:], q_min_s, q_max_s)
 rem_steps_raw = _rint(rem_q_raw * scales_arr[None, :]).astype(_int64)
 active_axes = (_ptp(rem_steps_raw, axis=0) >= 1) | (_abs(final_steps - start_steps) >= 1)
 min_rate_for_grid = 1000000.0 / 60000.0
 low_rate = _flatnonzero(active_axes & (rate_limits < min_rate_for_grid - 1e-09))
 if len(low_rate):
  axes_lr = ', '.join(str(int(a) + 1) for a in low_rate)
  raise ValueError(f'Trục {axes_lr}: giới hạn motor quá thấp cho lưới quỹ đạo 60 ms: một STEP/đoạn cần ít nhất {min_rate_for_grid:.2f} STEP/s')
 min_req_rate = float(np.min(rate_limits[active_axes])) if _any(active_axes) else float(np.min(rate_limits))
 if min_req_rate < 1000000.0 / interval_us - 1e-09:
  req_us = int(math.ceil(1000000.0 / max(min_req_rate, 1e-09) / 10.0)) * 10
  interval_us = min(60000, max(interval_us, req_us))
  dt_s = interval_us / 1000000.0
 if k == n_pts - 1:
  if _array_equal(start_steps, final_steps):
   pts_hold = [(0.0, *map(float, final_q)), (dt_s, *map(float, final_q))]
   segs_hold = list(to_segments(pts_hold, scales_arr, max_rate=rate_limits, max_accel=accel_limits, allow_above_hardware=allow_above_hardware))
   return _SliceRemainingTuple((pts_hold, segs_hold))
  return _SliceRemainingTuple(_quintic_transition(start_q, final_q, scales_arr, rate_limits, accel_limits, interval_us, allow_above_hardware=allow_above_hardware))
 lead_pts = None
 if current_angles is not None and (not _allclose(start_q, source[k, 1:], atol=1e-12)):
  lead_pts, _ = _quintic_transition(start_q, np.clip(source[k, 1:], q_min_s, q_max_s), scales_arr, rate_limits, accel_limits, interval_us, allow_above_hardware=allow_above_hardware)
 rem_t = _ascontig(source[k:, 0] - source[k, 0], dtype=_f64)
 rem_q = _ascontig(np.clip(source[k:, 1:], q_min_s, q_max_s), dtype=_f64)
 if lead_pts is None:
  rem_q[0] = start_q
 rem_steps = _rint(rem_q * scales_arr[None, :]).astype(_int64)
 if lead_pts is None and _all(rem_steps == final_steps[None, :]):
  pts_zero = [(0.0, *map(float, final_q)), (dt_s, *map(float, final_q))]
  segs_zero = list(to_segments(pts_zero, scales_arr, max_rate=rate_limits, max_accel=accel_limits, allow_above_hardware=allow_above_hardware))
  return _SliceRemainingTuple((pts_zero, segs_zero))
 allowance = accel_limits * interval_us / 1000000.0 + 1000000.0 / interval_us
 allowance_tol = allowance + 1e-09
 cont_allowance_tol = allowance_tol
 seg_rate_limits = _maximum(rate_limits, _where(active_axes, 1000000.0 / interval_us + 1e-06, rate_limits))
 rate_step_cap = seg_rate_limits * interval_us + 1e-09
 cont_rate_tol_2d = (rate_limits + 1e-09)[None, :]
 if lead_pts is None and k == 0:
  cand0 = [(float(t), *map(float, q)) for t, q in zip(rem_t, rem_q)]
  try:
   segs0 = list(to_segments(cand0, scales_arr, max_rate=rate_limits, max_accel=accel_limits, allow_above_hardware=allow_above_hardware))
   return _SliceRemainingTuple((cand0, segs0))
  except (ValueError, MotionLimitError):
   pass
 t_end = float(rem_t[-1])
 if t_end <= 0.0:
  return _SliceRemainingTuple(_quintic_transition(start_q, final_q, scales_arr, rate_limits, accel_limits, interval_us, allow_above_hardware=allow_above_hardware))
 dt_src = _diff(rem_t)
 inv_dt_src = _where(dt_src > 0.0, 1.0 / _maximum(dt_src, 1e-300), 0.0)
 dq_src = _diff(rem_q, axis=0)
 n_seg_src = max(0, len(rem_t) - 2)
 pchip_interp = None
 if len(rem_t) >= 3 and _all(dt_src > 0.0):
  try:
   from scipy.interpolate import PchipInterpolator
   pchip_interp = PchipInterpolator(rem_t, rem_q, axis=0)
  except Exception:
   pchip_interp = None
 v_src_step = _abs(dq_src * scales_arr[None, :]) * inv_dt_src[:, None]
 path_steps_rem = np.sum(_abs(dq_src), axis=0) * scales_arr
 v_tri_max = np.sqrt(_maximum(0.0, 1.5 * path_steps_rem * accel_limits))
 v_floor = 1000000.0 / interval_us
 v0_eff = np.minimum(np.minimum(v_src_step[0], rate_limits), _maximum(v_tri_max, v_floor))
 vend_eff = np.minimum(np.minimum(v_src_step[-1], rate_limits), _maximum(v_tri_max, v_floor))
 t_need_rate = float(_max(path_steps_rem / _maximum(rate_limits, 1e-09)))
 t_need_accel = float(_max(np.sqrt(5.8 * path_steps_rem / _maximum(accel_limits, 1e-09))))
 t_phys_bound = max(t_end, t_need_rate, t_need_accel, 2.0 * dt_s)
 max_ramp_samples = max(2, _ceil(0.65 * t_phys_bound / dt_s))
 v0_ratio = float(_max(v0_eff / accel_limits))
 vend_ratio = float(_max(vend_eff / accel_limits))
 ramp_s = min(max_ramp_samples, max(2, _ceil(2.2 * v0_ratio / dt_s)))
 ramp_e = min(max_ramp_samples, max(2, _ceil(2.2 * vend_ratio / dt_s))) if _any(vend_eff > allowance * 0.9) else 0
 req_cruise_dur = max(t_end, t_need_rate * 1.05, 0.5 * t_need_accel)
 cruise_dur = max(dt_s, req_cruise_dur - 0.5 * (ramp_s + ramp_e) * dt_s)
 cruise_n = max(1, _ceil(cruise_dur / dt_s))
 _t_rem_min, _ = _adaptive_scurve_min_dur_and_ramp(path_steps_rem, rate_limits, accel_limits, floor_dur=2.0 * dt_s)
 tk_quintic = max(2, _ceil(_t_rem_min / dt_s))
 def _eval_warped(ms, mc, me, full_quintic=False):
  _arange, _ones, _linspace, _minimum, _zeros, _cumsum, _clip, _searchsorted = (np.arange, np.ones, np.linspace, np.minimum, np.zeros, np.cumsum, np.clip, np.searchsorted)
  m_tot = ms + mc + me
  if m_tot < 2:
   m_tot = 2
  if m_tot + 1 > 100000:
   raise ValueError('Tiếp tục quỹ đạo cần quá 100000 mẫu; kiểm tra giới hạn motor')
  t_grid = _arange(m_tot + 1, dtype=_f64) * dt_s
  if full_quintic:
   u_q = t_grid / t_grid[-1]
   _, _ramp_q = _adaptive_scurve_min_dur_and_ramp(np.abs(np.rint(final_q * scales_arr) - np.rint(rem_q[0] * scales_arr)), rate_limits, accel_limits, floor_dur=2.0 * dt_s)
   tau = t_end * _scurve_cruise_u(u_q, ramp_frac=_ramp_q(t_grid[-1]))
  else:
   v_prof = _ones(m_tot + 1, dtype=_f64)
   if ms > 0:
    us = _linspace(0.0, 1.0, ms + 1, dtype=_f64)
    v_prof[:ms + 1] = us * us * us * (10.0 + us * (-15.0 + 6.0 * us))
   if me > 0:
    ue = _linspace(1.0, 0.0, me + 1, dtype=_f64)
    v_prof[m_tot - me:] = _minimum(v_prof[m_tot - me:], ue * ue * ue * (10.0 + ue * (-15.0 + 6.0 * ue)))
   area = _zeros(m_tot + 1, dtype=_f64)
   area[1:] = _cumsum(0.5 * (v_prof[:-1] + v_prof[1:]))
   tau = area / max(float(area[-1]), 1e-300) * t_end
  tau[0], tau[-1] = (0.0, t_end)
  if pchip_interp is not None:
   angles = _clip(pchip_interp(tau), q_min_s, q_max_s)
  else:
   idx = _clip(_searchsorted(rem_t, tau, side='right') - 1, 0, n_seg_src)
   alpha = _clip((tau - rem_t[idx]) * inv_dt_src[idx], 0.0, 1.0)
   angles = rem_q[idx] + alpha[:, None] * dq_src[idx]
  angles[0] = rem_q[0]
  angles[-1] = rem_q[-1]
  cont_steps = angles * scales_arr[None, :]
  cont_rates = _diff(cont_steps, axis=0) * (1000000.0 / interval_us)
  if _any(_abs(cont_rates) > cont_rate_tol_2d):
   return None
  if _any(_abs(cont_rates[0]) > cont_allowance_tol) or _any(_abs(cont_rates[-1]) > cont_allowance_tol):
   return None
  if len(cont_rates) > 1 and _any(_abs(_diff(cont_rates, axis=0)) > cont_allowance_tol[None, :]):
   return None
  targets = _rint(cont_steps).astype(_int64)
  deltas = _diff(targets, axis=0)
  if _any(_abs(deltas) * 1000000 > rate_step_cap[None, :]):
   return None
  rates = deltas * 1000000.0 / interval_us
  if _any(_abs(rates[0]) > allowance_tol) or _any(_abs(rates[-1]) > allowance_tol):
   return None
  if len(rates) > 1 and _any(_abs(_diff(rates, axis=0)) > allowance_tol[None, :]):
   return None
  return (t_grid, angles)
 res_warp = None
 ms, mc, me = (ramp_s, cruise_n, ramp_e)
 res_quintic_fast = None
 if float(rem_t[-1]) <= tk_quintic * dt_s + 2.0 * dt_s and (len(rem_q) == 2 or (ms + mc + me) >= tk_quintic):
  q_tk = max(2, tk_quintic - 2)
  for q_try in range(24):
   res_q_cand = _eval_warped(q_tk, 0, 0, full_quintic=True)
   if res_q_cand is not None:
    while q_tk > 2:
     prev_q = _eval_warped(q_tk - 1, 0, 0, full_quintic=True)
     if prev_q is None:
      break
     res_q_cand = prev_q
     q_tk -= 1
    res_quintic_fast = res_q_cand
    break
   q_tk = q_tk + 1 if q_try < 6 else max(q_tk + 2, int(math.ceil(q_tk * 1.15)))
 for attempt in range(36):
  if res_quintic_fast is not None and (ms + mc + max(me, 2 if attempt >= 4 else me)) >= len(res_quintic_fast[0]) - 1:
   res_warp = res_quintic_fast
   break
  res_warp = _eval_warped(ms, mc, max(me, 2 if attempt >= 4 else me), full_quintic=attempt >= 18)
  if res_warp is not None:
   if res_quintic_fast is not None and len(res_quintic_fast[0]) < len(res_warp[0]):
    res_warp = res_quintic_fast
   break
  ms = max(ms + 2, int(math.ceil(ms * 1.25)))
  mc = max(mc + 2, int(math.ceil(mc * 1.25)))
  me = max(me + 2, int(math.ceil(max(me, 2) * 1.25)))
 if res_warp is None and res_quintic_fast is not None:
  res_warp = res_quintic_fast
 if res_warp is None:
  raise ValueError('Không tìm được lịch tiếp tục quỹ đạo thỏa giới hạn motor')
 t_grid, angles = res_warp
 angles[0] = rem_q[0]
 angles[-1] = final_q
 tail_pts = list(zip(t_grid.tolist(), *angles.T.tolist()))
 accel_quant_floor = (1000000.0 / interval_us) ** 2 + 1.0
 for seam_try in range(13):
  if lead_pts is not None:
   lead_arr = np.asarray(lead_pts, dtype=np.float64)
   tail_arr = np.asarray(tail_pts, dtype=np.float64)
   tail_shift = tail_arr[1:].copy()
   tail_shift[:, 0] += lead_arr[-1, 0]
   merged = np.vstack([lead_arr, tail_shift])
   merged[0, 1:] = start_q
   merged[-1, 1:] = final_q
   if not np.all(np.isfinite(merged)) or (len(merged) > 1 and not np.all(np.diff(merged[:, 0]) > 0.0)):
    raise ValueError('Quỹ đạo sau khi nối tiếp chứa mốc thời gian không hợp lệ hoặc không hữu hạn')
   out_pts = list(zip(merged[:, 0].tolist(), *merged[:, 1:].T.tolist()))
  else:
   out_pts = tail_pts
  try:
   out_segs = list(to_segments(out_pts, scales_arr, max_rate=seg_rate_limits, max_accel=accel_limits, allow_above_hardware=allow_above_hardware))
   return _SliceRemainingTuple((out_pts, out_segs))
  except MotionLimitError:
   if seam_try >= 12:
    raise
   ms = max(ms + 2, int(math.ceil(ms * 1.25)))
   me = max(me + 2, int(math.ceil(max(me, 2) * 1.25)))
   res_retry = _eval_warped(ms, mc, me, full_quintic=seam_try >= 4)
   if res_retry is not None:
    t_grid, angles = res_retry
    angles[-1] = final_q
    tail_pts = list(zip(t_grid.tolist(), *angles.T.tolist()))
   if lead_pts is not None and seam_try >= 1:
    seam_scale = max(0.4, 1.0 - 0.05 * (seam_try + 1))
    eff_accels = np.maximum(accel_limits * seam_scale, np.minimum(accel_limits, accel_quant_floor))
    lead_pts, _ = _quintic_transition(start_q, rem_q[0], scales_arr, rate_limits, eff_accels, interval_us, allow_above_hardware=allow_above_hardware)
def to_segments_array(points, steps_per_degree, max_rate=50000, max_accel=20000, *, allow_above_hardware=False, out=None):
 """Contiguous int32 pulse matrix pipeline ("""
 from .thong_so_robot import Q_MAX_DO, Q_MIN_DO
 _asarray, _f64, _int64, _int32, _all, _any, _isfinite, _clip, _rint, _diff, _abs, _where, _empty_like, _empty = (np.asarray, np.float64, np.int64, np.int32, np.all, np.any, np.isfinite, np.clip, np.rint, np.diff, np.abs, np.where, np.empty_like, np.empty)
 _q_min_arr_c, _q_max_arr_c, _q_min_tol_c, _q_max_tol_c = _get_q_limit_arrays()
 pts = points if isinstance(points, np.ndarray) and points.dtype == _f64 else _asarray(points, dtype=_f64)
 if pts.ndim != 2 or pts.shape[1] != 7 or len(pts) < 2 or (not _all(_isfinite(pts))):
  raise ValueError('need time and six finite joint angles')
 if pts[0, 0] != 0:
  raise ValueError('trajectory must start at t=0')
 if len(steps_per_degree) != 6 or any((not math.isfinite(x) or x <= 0 for x in steps_per_degree)):
  raise ValueError('calibration required')
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 if not allow_above_hardware:
  _check_firmware_caps(rate_limits, accel_limits)
 q_min_arr = _q_min_arr_c if (Q_MIN_DO is _TS_Q_MIN_DO) else _asarray(Q_MIN_DO, dtype=_f64)
 q_max_arr = _q_max_arr_c if (Q_MAX_DO is _TS_Q_MAX_DO) else _asarray(Q_MAX_DO, dtype=_f64)
 q_min_tol = _q_min_tol_c if (Q_MIN_DO is _TS_Q_MIN_DO) else q_min_arr - 1e-12
 q_max_tol = _q_max_tol_c if (Q_MAX_DO is _TS_Q_MAX_DO) else q_max_arr + 1e-12
 if _any(pts[:, 1:] < q_min_tol) or _any(pts[:, 1:] > q_max_tol):
  raise ValueError('joint limit exceeded in source model')
 q_clamped = _clip(pts[:, 1:], q_min_arr, q_max_arr)
 scales = steps_per_degree if isinstance(steps_per_degree, np.ndarray) and steps_per_degree.dtype == _f64 else _asarray(steps_per_degree, dtype=_f64)
 targets_f = _rint(q_clamped * scales)
 if _any(targets_f < -2147483648.0) or _any(targets_f > 2147483647.0):
  raise ValueError('STEP target outside int32')
 targets = targets_f.astype(_int64)
 dt_s = _diff(pts[:, 0])
 intervals_f = _rint(dt_s * 1000000.0)
 if _any(intervals_f < 2000.0) or _any(intervals_f > 60000.0) or _any(intervals_f % 10.0 != 0.0):
  raise ValueError('segment duration must be 2..60 ms on a 10 us grid')
 intervals = intervals_f.astype(_int64)
 intervals_col = intervals[:, None]
 diff_targets = _diff(targets, axis=0)
 rates = diff_targets * (1000000.0 / intervals_col)
 abs_rates = _abs(rates)
 rate_tol = rate_limits + 1e-09
 if _any(abs_rates > rate_tol):
  idx, ax = _where(abs_rates > rate_tol)
  k, a = (int(idx[0]), int(ax[0]))
  raise MotionLimitError('rate', a + 1, pts[k + 1, 0], float(abs_rates[k, a]), rate_limits[a])
 allowance = accel_limits * (intervals_col * 1e-06) + 1000000.0 / intervals_col
 allowance_tol = allowance + 1e-09
 delta_rates = _empty_like(rates)
 delta_rates[0] = rates[0]
 delta_rates[1:] = _diff(rates, axis=0)
 abs_delta_rates = _abs(delta_rates)
 if _any(abs_delta_rates > allowance_tol):
  idx, ax = _where(abs_delta_rates > allowance_tol)
  k, a = (int(idx[0]), int(ax[0]))
  raise MotionLimitError('acceleration', a + 1, pts[k + 1, 0], float(abs_delta_rates[k, a]), allowance[k, a])
 if _any(abs_rates[-1] > allowance_tol[-1]):
  ax = int(_where(abs_rates[-1] > allowance_tol[-1])[0][0])
  raise MotionLimitError('acceleration', ax + 1, pts[-1, 0], float(abs_rates[-1, ax]), allowance[-1, ax])
 M = len(intervals)
 out_arr = out if out is not None and out.shape == (M, 7) else _empty((M, 7), dtype=_int32)
 out_arr[:, 0] = intervals
 out_arr[:, 1:] = targets[1:]
 return out_arr
def segments_array_to_move_payloads(segments_array):
 """Zero-copy Direct Binary Stream Bridge (R"""
 raw = np.asarray(segments_array)
 if raw.ndim != 2 or raw.shape[1] != 7:
  raise ValueError('segments_array phải có shape (M, 7)')
 M = len(raw)
 if M == 0:
  return b''
 if raw.dtype == np.dtype('<i4') and np.all(raw[:, 0] >= 0):
  return np.ascontiguousarray(raw, dtype='<i4').tobytes()
 if not np.all(np.isfinite(raw)):
  raise ValueError('segments_array chứa giá trị không hữu hạn')
 us_col = raw[:, 0]
 st_col = raw[:, 1:7]
 if np.any(us_col < 0) or np.any(us_col > 4294967295) or np.any(st_col < -2147483648) or np.any(st_col > 2147483647):
  raise ValueError('STEP target hoặc interval_us vượt biên gói 28B MOVE (<I6i)')
 if np.all(us_col <= 2147483647):
  return np.ascontiguousarray(np.rint(raw) if np.issubdtype(raw.dtype, np.floating) else raw, dtype='<i4').tobytes()
 move_arr = np.empty(M, dtype=_get_move_struct_dtype())
 move_arr['interval_us'] = (np.rint(us_col) if np.issubdtype(raw.dtype, np.floating) else us_col).astype('<u4')
 move_arr['steps'] = (np.rint(st_col) if np.issubdtype(raw.dtype, np.floating) else st_col).astype('<i4')
 return move_arr.tobytes()
def preflight_check_batch(points, steps_per_degree, max_rate=50000, max_accel=20000, allow_above_hardware=False):
 """Unified Single-Pass Pre-Flight Kinematic"""
 _asarray, _f64, _int64, _all, _any, _isfinite, _clip, _diff, _rint, _maximum, _max, _abs, _empty_like = (np.asarray, np.float64, np.int64, np.all, np.any, np.isfinite, np.clip, np.diff, np.rint, np.maximum, np.max, np.abs, np.empty_like)
 _q_min_arr_c, _q_max_arr_c, _q_min_tol_c, _q_max_tol_c = _get_q_limit_arrays()
 pts = points if isinstance(points, np.ndarray) and points.dtype == _f64 else _asarray(points, dtype=_f64)
 errors = []
 if pts.ndim != 2 or pts.shape[1] != 7 or len(pts) < 2:
  return {'is_valid': False, 'errors': ['Cần mảng (N, 7) gồm thời gian và 6 góc khớp'], 'max_rate_seen': 0.0, 'max_accel_seen': 0.0, 'total_points': len(pts)}
 if not _all(_isfinite(pts)):
  return {'is_valid': False, 'errors': ['Quỹ đạo chứa giá trị không hữu hạn (NaN hoặc Inf)'], 'max_rate_seen': 0.0, 'max_accel_seen': 0.0, 'total_points': len(pts)}
 from .thong_so_robot import Q_MAX_DO, Q_MIN_DO
 q_min_arr = _q_min_arr_c if (Q_MIN_DO is _TS_Q_MIN_DO) else _asarray(Q_MIN_DO, dtype=_f64)
 q_max_arr = _q_max_arr_c if (Q_MAX_DO is _TS_Q_MAX_DO) else _asarray(Q_MAX_DO, dtype=_f64)
 q_min_tol = _q_min_tol_c if (Q_MIN_DO is _TS_Q_MIN_DO) else q_min_arr - 1e-12
 q_max_tol = _q_max_tol_c if (Q_MAX_DO is _TS_Q_MAX_DO) else q_max_arr + 1e-12
 if _any(pts[:, 1:] < q_min_tol) or _any(pts[:, 1:] > q_max_tol):
  errors.append('Có điểm vượt giới hạn hành trình góc khớp của robot')
 q_clamped = _clip(pts[:, 1:], q_min_arr, q_max_arr)
 dt_s = _diff(pts[:, 0])
 intervals_f = _rint(dt_s * 1000000.0)
 if _any(intervals_f < 2000.0) or _any(intervals_f > 60000.0) or _any(intervals_f % 10.0 != 0.0):
  errors.append('Thời gian phân đoạn phải từ 2..60 ms trên lưới 10 us')
 intervals = _clip(intervals_f, -9000000000000000.0, 9000000000000000.0).astype(_int64)
 scales = steps_per_degree if isinstance(steps_per_degree, np.ndarray) and steps_per_degree.dtype == _f64 else _asarray(steps_per_degree, dtype=_f64)
 targets_f = _rint(q_clamped * scales)
 if _any(targets_f < -2147483648.0) or _any(targets_f > 2147483647.0):
  errors.append('Mục tiêu STEP vượt giới hạn int32')
 targets = _clip(targets_f, -2147483648.0, 2147483647.0).astype(_int64)
 diff_targets = _diff(targets, axis=0)
 safe_intervals = _maximum(intervals, 1)[:, None]
 inv_safe_intervals = 1000000.0 / safe_intervals
 rates = diff_targets * inv_safe_intervals
 abs_rates = _abs(rates)
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 max_r = float(_max(abs_rates)) if len(rates) > 0 else 0.0
 if _any(abs_rates > rate_limits + 1e-09):
  errors.append(f'Vận tốc xung {max_r:.0f} STEP/s vượt giới hạn cho phép')
 allowance = accel_limits * (safe_intervals * 1e-06) + inv_safe_intervals
 delta_rates = _empty_like(rates)
 delta_rates[0] = rates[0]
 delta_rates[1:] = _diff(rates, axis=0)
 abs_delta_rates = _abs(delta_rates)
 max_a = float(_max(abs_delta_rates * inv_safe_intervals)) if len(delta_rates) > 0 else 0.0
 if _any(abs_delta_rates > allowance + 1e-09):
  errors.append(f'Gia tốc xung vượt giới hạn cho phép {max_accel} STEP/s²')
 if len(rates) > 0 and _any(abs_rates[-1] > allowance[-1] + 1e-09):
  errors.append('Điểm cuối chưa triệt tiêu vận tốc về 0 (chưa dừng an toàn)')
 return {'is_valid': len(errors) == 0, 'errors': errors, 'max_rate_seen': max_r, 'max_accel_seen': max_a, 'total_points': len(pts)}
def trajectory_digest(data):
 """Tính toán chữ ký digest O(1) kiểm tra nh"""
 import hashlib
 _ascontig, _asarray, _f64 = (np.ascontiguousarray, np.asarray, np.float64)
 if isinstance(data, dict):
  if 'segments_array' in data:
   target = data['segments_array']
  elif 'points' in data:
   target = data['points']
  elif 'discrete_steps' in data:
   target = data['discrete_steps']
  else:
   target = str(data)
 else:
  target = data
 h = hashlib.sha256()
 if isinstance(target, np.ndarray):
  arr = target if target.flags['C_CONTIGUOUS'] else _ascontig(target)
  h.update(str(arr.shape).encode('ascii'))
  h.update(arr.dtype.str.encode('ascii'))
  if arr.size > 0:
   h.update(memoryview(arr).cast('B'))
 elif isinstance(target, (list, tuple)):
  h.update(str(len(target)).encode('ascii'))
  if len(target) > 0 and isinstance(target[0], (list, tuple, np.ndarray)):
   arr = _asarray(target, dtype=_f64)
   h.update(memoryview(arr).cast('B'))
  else:
   h.update(repr(target).encode('utf-8'))
 else:
  h.update(str(target).encode('utf-8'))
 return h.hexdigest()[:16]
class TrajectoryPoints:
 """Wrapper chứa dữ liệu quỹ đạo (N, 7) [t,"""
 def __init__(self, data, metadata=None):
  if isinstance(data, TrajectoryPoints):
   self._data = data._data
   self.metadata = metadata if metadata is not None else dict(data.metadata)
  else:
   arr = np.asarray(data, dtype=np.float64)
   if arr.ndim != 2:
    raise ValueError(f'Dữ liệu quỹ đạo phải là ma trận 2D, nhận được shape: {arr.shape}')
   self._data = np.ascontiguousarray(arr)
   self.metadata = dict(metadata) if metadata else {}
  self._data.flags.writeable = False
  self._t_view = self._data[:, 0]
  self._t_view.flags.writeable = False
  if self._data.shape[1] > 1:
   self._q_view = self._data[:, 1:7] if self._data.shape[1] >= 7 else self._data[:, 1:]
   self._q_view.flags.writeable = False
   q_cols = []
   for i in range(1, min(self._data.shape[1], 7)):
    v = self._data[:, i]
    v.flags.writeable = False
    q_cols.append(v)
   self._q_views = tuple(q_cols)
  else:
   self._q_view = self._data[:, 0:0]
   self._q_views = ()
 @property
 def data(self):
  return self._data
 @property
 def points(self):
  return self._data
 @property
 def t(self):
  return self._t_view
 @property
 def q(self):
  return self._q_view
 @property
 def q1(self):
  return self._q_views[0] if len(self._q_views) > 0 else None
 @property
 def q2(self):
  return self._q_views[1] if len(self._q_views) > 1 else None
 @property
 def q3(self):
  return self._q_views[2] if len(self._q_views) > 2 else None
 @property
 def q4(self):
  return self._q_views[3] if len(self._q_views) > 3 else None
 @property
 def q5(self):
  return self._q_views[4] if len(self._q_views) > 4 else None
 @property
 def q6(self):
  return self._q_views[5] if len(self._q_views) > 5 else None
 @property
 def shape(self):
  return self._data.shape
 @property
 def dtype(self):
  return self._data.dtype
 def __len__(self):
  return len(self._data)
 def __getitem__(self, item):
  sub = self._data[item]
  if isinstance(sub, np.ndarray):
   sub.flags.writeable = False
  return sub
 def __array__(self, dtype=None):
  if dtype is None:
   return self._data
  return self._data.astype(dtype, copy=False)
 def __repr__(self):
  return f'<TrajectoryPoints shape={self._data.shape} dtype={self._data.dtype} read_only=True>'
MAGIC_TRAJ_BIN = b'AGYTRAJ\x01'
MAX_CACHE_BYTES = 512 * 1024 * 1024
_CACHE_DTYPE_KINDS = frozenset('fiub')


def _cache_array_spec(ndim, shape, dtype_raw, flags, version):
 """Kiểm tra cứng header AGYTRAJ: version, flags, ndim, dtype số, kích thước; lỗi -> ValueError."""
 if version < 1 or version > 49:
  raise ValueError(f'Phiên bản cache AGYTRAJ không hỗ trợ: {version}')
 if flags not in (0, 1):
  raise ValueError(f'Cờ cache AGYTRAJ không hợp lệ: {flags}')
 if not 1 <= ndim <= 3:
  raise ValueError(f'Số chiều mảng cache không hợp lệ: {ndim}')
 try:
  dtype = np.dtype(bytes(dtype_raw).rstrip(b'\x00').decode('ascii'))
 except (TypeError, ValueError, UnicodeDecodeError) as e:
  raise ValueError(f'Kiểu dữ liệu cache không hợp lệ: {bytes(dtype_raw)!r}') from e
 if dtype.kind not in _CACHE_DTYPE_KINDS or dtype.hasobject:
  raise ValueError(f'Kiểu dữ liệu cache không phải số: {dtype}')
 count = 1
 for s in shape:
  count *= int(s)
 nbytes = count * dtype.itemsize
 if nbytes > MAX_CACHE_BYTES:
  raise ValueError(f'Cache quá lớn ({nbytes} bytes > {MAX_CACHE_BYTES})')
 return dtype, nbytes


def _cache_inflate(arr_bytes, nbytes):
 """Giải nén zlib có trần max_length chống zip-bomb; sai kích thước -> ValueError."""
 try:
  d = zlib.decompressobj()
  raw = d.decompress(bytes(arr_bytes), nbytes + 1)
 except zlib.error as e:
  raise ValueError(f'Dữ liệu nén cache hỏng: {e}') from e
 if len(raw) != nbytes or d.unconsumed_tail:
  raise ValueError(f'Kích thước giải nén ({len(raw)}) không khớp kích thước khai báo ({nbytes})')
 return raw
_PACK_CACHE_HDR_FIXED = struct.Struct('<8sHHI').pack
_UNPACK_CACHE_HDR_FIXED = struct.Struct('<8sHHI').unpack
_PACK_U32 = struct.Struct('<I').pack
_UNPACK_U32 = struct.Struct('<I').unpack
_PACK_U64 = struct.Struct('<Q').pack


def save_trajectory_cache_bin(data, target=None, metadata=None, compress=False, compression_level=6, _pack_hdr=_PACK_CACHE_HDR_FIXED, _pack_u32=_PACK_U32, _pack_u64=_PACK_U64, _crc32=zlib.crc32):
 """Serialize dữ liệu quỹ đạo nhị phân siêu"""
 import json
 from pathlib import Path
 _asarray, _ascontig, _f64 = (np.asarray, np.ascontiguousarray, np.float64)
 if (isinstance(data, (str, Path)) or hasattr(data, 'write')) and target is not None and (not isinstance(target, (str, Path))) and (not hasattr(target, 'write')):
  data, target = (target, data)
 if isinstance(data, TrajectoryPoints):
  arr = data.data
  if metadata is None:
   metadata = data.metadata
 elif isinstance(data, dict):
  if 'points' in data:
   arr = _asarray(data['points'], dtype=_f64)
  elif 'segments_array' in data:
   arr = _asarray(data['segments_array'])
  else:
   raise ValueError("dict không chứa khóa 'points' hoặc 'segments_array'")
  if metadata is None:
   metadata = {k: v for k, v in data.items() if k not in ('points', 'segments_array')}
 else:
  arr = _asarray(data, dtype=_f64)
  if metadata is None:
   metadata = {}
 arr_c = arr if isinstance(arr, np.ndarray) and arr.flags['C_CONTIGUOUS'] else _ascontig(arr)
 meta_json = json.dumps(metadata, ensure_ascii=True).encode('ascii')
 meta_len = len(meta_json)
 dtype_str = arr_c.dtype.str.encode('ascii').ljust(8, b'\x00')[:8]
 shape = arr_c.shape
 ndim = len(shape)
 shape_bytes = struct.pack(f'<{ndim}I', *shape)
 raw_data_bytes = arr_c.tobytes()
 if compress:
  flags = 1
  payload_data_bytes = zlib.compress(raw_data_bytes, level=compression_level)
 else:
  flags = 0
  payload_data_bytes = raw_data_bytes
 data_len = len(payload_data_bytes)
 header_fixed = _pack_hdr(MAGIC_TRAJ_BIN, 49, flags, meta_len)
 array_header = _pack_u32(ndim) + shape_bytes + dtype_str + _pack_u64(data_len)
 packet_payload = header_fixed + meta_json + array_header + payload_data_bytes
 crc = _crc32(packet_payload)
 full_packet = packet_payload + _pack_u32(crc)
 if target is None:
  return full_packet
 elif hasattr(target, 'write'):
  target.write(full_packet)
  return len(full_packet)
 else:
  with open(target, 'wb') as f:
   f.write(full_packet)
  return len(full_packet)
def load_trajectory_cache_bin(source, as_trajectory_points=True, out=None, use_mmap=False):
 """Deserialize dữ liệu quỹ đạo nhị phân zer"""
 import json
 import mmap
 mm_file = None
 if isinstance(source, memoryview):
  raw = source
 elif isinstance(source, (bytes, bytearray)):
  raw = memoryview(source)
 elif hasattr(source, 'read'):
  data_read = source.read()
  raw = memoryview(data_read)
 elif use_mmap:
  with open(source, 'rb') as f:
   mm_file = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
  raw = memoryview(mm_file)
 else:
  with open(source, 'rb') as f:
   data_read = f.read()
  raw = memoryview(data_read)
 if len(raw) < 32:
  raise ValueError(f'Dữ liệu nhị phân quá ngắn ({len(raw)} bytes), không thể là trajectory cache bin.')
 payload = raw[:-4]
 expected_crc = struct.unpack('<I', raw[-4:])[0]
 actual_crc = zlib.crc32(payload)
 if actual_crc != expected_crc:
  raise ValueError(f'Lỗi CRC32 Checksum! Kỳ vọng {expected_crc:#010x}, thực tế {actual_crc:#010x}')
 try:
  magic, version, flags, meta_len = struct.unpack('<8sHHI', payload[:16])
  if magic != MAGIC_TRAJ_BIN:
   raise ValueError(f'Magic header không khớp! Kỳ vọng {MAGIC_TRAJ_BIN}, nhận được {magic}')
  offset = 16
  if offset + meta_len + 4 > len(payload):
   raise ValueError('Header cache bị cắt cụt (meta_len vượt độ dài dữ liệu)')
  meta_json = payload[offset:offset + meta_len]
  offset += meta_len
  metadata = json.loads(bytes(meta_json).decode('ascii')) if meta_len > 0 else {}
  ndim = struct.unpack('<I', payload[offset:offset + 4])[0]
  offset += 4
  if not 1 <= ndim <= 3:
   raise ValueError(f'Số chiều mảng cache không hợp lệ: {ndim}')
  shape = struct.unpack(f'<{ndim}I', payload[offset:offset + ndim * 4])
  offset += ndim * 4
  dtype_raw = payload[offset:offset + 8]
  offset += 8
  data_len = struct.unpack('<Q', payload[offset:offset + 8])[0]
  offset += 8
 except (struct.error, UnicodeDecodeError, json.JSONDecodeError, TypeError) as e:
  raise ValueError(f'Header cache AGYTRAJ hỏng hoặc bị cắt cụt: {e}') from e
 dtype, nbytes = _cache_array_spec(ndim, shape, dtype_raw, flags, version)
 dtype_str = dtype.str
 arr_bytes = payload[offset:offset + data_len]
 if len(arr_bytes) != data_len or offset + data_len != len(payload):
  raise ValueError(f'Độ dài arr_bytes ({len(arr_bytes)}) không khớp với data_len ({data_len})')
 if flags & 1:
  arr_view = np.frombuffer(_cache_inflate(arr_bytes, nbytes), dtype=dtype).reshape(shape)
 else:
  if data_len != nbytes:
   raise ValueError(f'data_len ({data_len}) không khớp kích thước mảng ({nbytes})')
  arr_view = np.frombuffer(arr_bytes, dtype=dtype).reshape(shape)
 if out is not None:
  out = np.asarray(out)
  if out.shape != shape or out.dtype != np.dtype(dtype_str):
   raise ValueError(f'Bộ đệm out có shape/dtype ({out.shape}, {out.dtype}) không khớp với ({shape}, {dtype_str})')
  out[:] = arr_view
  arr_final = out
 else:
  arr_final = arr_view
 if as_trajectory_points:
  return TrajectoryPoints(arr_final, metadata=metadata)
 return (arr_final, metadata)
def save_trajectory_cache_compressed_bin(data, target=None, metadata=None, compression_level=6):
 """Ghi cache quỹ đạo AGYTRAJ nén zlib kèm CRC32 (vỏ mỏng của save_trajectory_cache_bin)."""
 return save_trajectory_cache_bin(data, target=target, metadata=metadata, compress=True, compression_level=compression_level)
def load_trajectory_cache_compressed_bin(source, as_trajectory_points=True, out=None):
 """Đọc cache quỹ đạo AGYTRAJ nén zlib có kiểm tra CRC32 và chặn zip-bomb (vỏ mỏng của load)."""
 return load_trajectory_cache_bin(source, as_trajectory_points=as_trajectory_points, out=out)
def load_or_replan_trajectory_cache_bin(cache_path, *, path=None, spacing_mm=2.0, dt_s=0.03, steps_per_degree=None, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, allow_above_hardware=False, raw_data=None, info=None, expected_params=None, remove_corrupt=True, enable_toppra=False, enable_zvd=None, zvd_f_hz=_TS_HARMONIC_F_NOM_HZ, zvd_zeta=_TS_HARMONIC_ZETA, brush_lag_mm=0.0, pulses_per_rev=None, motor_ppr=None, corner_blend_mm=0.0, shaper_mode='ZVD'):
 """Nạp cache AGYTRAJ kèm kiểm CRC32/expected_params; tự động xóa tệp hỏng và tái lập lịch sạch từ D2 RAM."""
 import base64
 import os
 from pathlib import Path
 eff_zvd_on, eff_shaper_mode = _resolve_shaper_mode(enable_zvd, shaper_mode)
 if steps_per_degree is None:
  steps_per_degree = step_scales(motor_ppr if motor_ppr is not None else pulses_per_rev)
 eff_max_rate, eff_max_accel, ppr_arr, ppr_val, eff_allow_hw = _resolve_effective_limits_and_ppr(
  max_rate, max_accel, scales=steps_per_degree, pulses_per_rev=pulses_per_rev, motor_ppr=motor_ppr, allow_above_hardware=allow_above_hardware,
 )
 is_file_path = isinstance(cache_path, (str, Path))
 err_msg = None
 try:
  arr, meta = load_trajectory_cache_bin(cache_path, as_trajectory_points=False)
  arr = np.asarray(arr, dtype=np.float64)
  if arr.ndim != 2 or arr.shape[1] != 7 or len(arr) < 2 or (not np.all(np.isfinite(arr))):
   raise ValueError('Dữ liệu mảng quỹ đạo trong cache không hợp lệ')
  if expected_params:
   for k, v in expected_params.items():
    if k not in meta:
     raise ValueError(f'Cache thiếu tham số metadata bắt buộc: {k}')
    mv = meta[k]
    if isinstance(v, (int, float)) and not isinstance(v, bool) and isinstance(mv, (int, float)) and not isinstance(mv, bool):
     if not math.isclose(float(mv), float(v), rel_tol=1e-9, abs_tol=1e-9):
      raise ValueError(f'Cache lệch tham số {k}: {mv} != {v}')
    elif mv != v:
     raise ValueError(f'Cache lệch tham số {k}: {mv!r} != {v!r}')
  points = [tuple(row) for row in arr]
  segments = list(to_segments(points, steps_per_degree, max_rate=eff_max_rate, max_accel=eff_max_accel, allow_above_hardware=eff_allow_hw))
  if info is not None:
   info['segments'] = segments
   info['zvd_enabled'] = bool(meta.get('enable_zvd', eff_zvd_on))
   info['shaper_mode'] = str(meta.get('shaper_mode', eff_shaper_mode))
   info['corner_blend_mm'] = float(meta.get('corner_blend_mm', corner_blend_mm))
   if 'min_manipulability' in meta:
    info['min_manipulability'] = float(meta['min_manipulability'])
   if 'zvd_f_hz' in meta:
    info['zvd_f_hz'] = float(meta['zvd_f_hz'])
   if 'zvd_zeta' in meta:
    info['zvd_zeta'] = float(meta['zvd_zeta'])
   opt_d = meta.get('optimized_durations')
   if isinstance(opt_d, (list, tuple)) and len(opt_d) == 3:
    info['optimized_durations'] = (float(opt_d[0]), float(opt_d[1]), float(opt_d[2]))
   pz_b64 = meta.get('pre_zvd_points_z_b64')
   pz_shape = meta.get('pre_zvd_points_shape')
   if isinstance(pz_b64, str) and isinstance(pz_shape, (list, tuple)) and len(pz_shape) == 2:
    pz_r, pz_c = (int(pz_shape[0]), int(pz_shape[1]))
    if pz_r >= 2 and pz_c in (6, 7) and pz_r <= 200000:
     pz_raw = _cache_inflate(base64.b64decode(pz_b64.encode('ascii'), validate=True), pz_r * pz_c * 8)
     pz_restored = np.frombuffer(pz_raw, dtype='<f8').astype(np.float64).reshape((pz_r, pz_c))
     if np.all(np.isfinite(pz_restored)):
      info['pre_zvd_points'] = pz_restored
  return (points, segments, {'cache_hit': True, 'recovered_from_error': None, 'metadata': meta})
 except (OSError, ValueError, TypeError, struct.error, zlib.error, MemoryError) as exc:
  err_msg = str(exc)
  if remove_corrupt and is_file_path:
   try:
    if os.path.exists(cache_path):
     os.remove(cache_path)
   except OSError:
    pass
 local_info = info if info is not None else {}
 points = excel_cycle(path, spacing_mm=spacing_mm, dt_s=dt_s, steps_per_degree=steps_per_degree, info=local_info, max_rate=eff_max_rate, max_accel=eff_max_accel, allow_above_hardware=eff_allow_hw, raw_data=raw_data, enable_toppra=enable_toppra, enable_zvd=eff_zvd_on, zvd_f_hz=zvd_f_hz, zvd_zeta=zvd_zeta, brush_lag_mm=brush_lag_mm, pulses_per_rev=ppr_val, motor_ppr=motor_ppr, corner_blend_mm=corner_blend_mm, shaper_mode=eff_shaper_mode)
 segments = local_info.get('segments')
 if segments is None:
  segments = list(to_segments(points, steps_per_degree, max_rate=eff_max_rate, max_accel=eff_max_accel, allow_above_hardware=eff_allow_hw))
 new_meta = dict(expected_params) if expected_params else {}
 new_meta.setdefault('spacing_mm', float(spacing_mm))
 new_meta.setdefault('dt_s', float(dt_s))
 new_meta.setdefault('pulses_per_rev', float(ppr_val))
 new_meta.setdefault('enable_toppra', bool(enable_toppra))
 new_meta.setdefault('enable_zvd', bool(eff_zvd_on))
 new_meta.setdefault('shaper_mode', eff_shaper_mode)
 new_meta.setdefault('corner_blend_mm', float(corner_blend_mm))
 if 'min_manipulability' in local_info:
  new_meta.setdefault('min_manipulability', float(local_info['min_manipulability']))
 new_meta.setdefault('zvd_f_hz', float(local_info.get('zvd_f_hz', zvd_f_hz)))
 new_meta.setdefault('zvd_zeta', float(local_info.get('zvd_zeta', zvd_zeta)))
 new_meta.setdefault('brush_lag_mm', float(brush_lag_mm))
 opt_d_loc = local_info.get('optimized_durations')
 if opt_d_loc is not None and len(opt_d_loc) == 3:
  new_meta.setdefault('optimized_durations', [float(x) for x in opt_d_loc])
 pz_loc = local_info.get('pre_zvd_points')
 if pz_loc is not None:
  pz_save = np.ascontiguousarray(pz_loc, dtype='<f8')
  if pz_save.ndim == 2 and pz_save.shape[1] in (6, 7) and len(pz_save) >= 2:
   new_meta['pre_zvd_points_shape'] = [int(pz_save.shape[0]), int(pz_save.shape[1])]
   new_meta['pre_zvd_points_z_b64'] = base64.b64encode(zlib.compress(pz_save.tobytes(), level=6)).decode('ascii')
 if is_file_path:
  try:
   save_trajectory_cache_bin(np.asarray(points, dtype=np.float64), cache_path, metadata=new_meta)
  except OSError:
   pass
 return (points, segments, {'cache_hit': False, 'recovered_from_error': err_msg, 'metadata': new_meta})
class PingPongTrajectoryBuffers:
 """Bộ Đệm Đôi Ping-Pong (Double-Buffered Me"""
 __slots__ = ('max_points', 'cols', 'dtype', '_points_buffers', '_segments_buffers', '_active_idx', '_active_len', '_active_seg_len', '_swap_count')
 def __init__(self, max_points=50000, cols=7, dtype=None):
  if max_points <= 0 or cols <= 0:
   raise ValueError(f'max_points ({max_points}) và cols ({cols}) phải > 0')
  self.max_points = int(max_points)
  self.cols = int(cols)
  self.dtype = np.dtype(np.float64 if dtype is None else dtype)
  self._points_buffers = (np.zeros((self.max_points, self.cols), dtype=self.dtype), np.zeros((self.max_points, self.cols), dtype=self.dtype))
  self._segments_buffers = (np.zeros((self.max_points, 7), dtype=np.int32), np.zeros((self.max_points, 7), dtype=np.int32))
  self._active_idx = 0
  self._active_len = 0
  self._active_seg_len = 0
  self._swap_count = 0
 @property
 def active_index(self):
  return self._active_idx
 @property
 def standby_index(self):
  return 1 - self._active_idx
 @property
 def active_buffer(self):
  return self._points_buffers[self._active_idx]
 @property
 def standby_buffer(self):
  return self._points_buffers[1 - self._active_idx]
 @property
 def active_segments(self):
  return self._segments_buffers[self._active_idx]
 @property
 def standby_segments(self):
  return self._segments_buffers[1 - self._active_idx]
 @property
 def swap_count(self):
  return self._swap_count
 def acquire_write_buffer(self, n_points=None):
  """Lấy lát cắt bộ đệm ghi (`standby`) cho l"""
  buf = self._points_buffers[1 - self._active_idx]
  if n_points is None:
   return buf
  n = int(n_points)
  if n < 0 or n > self.max_points:
   raise ValueError(f'n_points={n} vượt quá dung lượng bộ đệm Ping-Pong ({self.max_points})')
  return buf[:n]
 def acquire_segments_buffer(self, n_segments=None):
  """Lấy lát cắt bộ đệm phân đoạn int32 (`sta"""
  buf = self._segments_buffers[1 - self._active_idx]
  if n_segments is None:
   return buf
  n = int(n_segments)
  if n < 0 or n > self.max_points:
   raise ValueError(f'n_segments={n} vượt quá dung lượng bộ đệm Ping-Pong ({self.max_points})')
  return buf[:n]
 def commit_swap(self, n_points=None, n_segments=None, _min=min, _int=int):
  """Hoán đổi nguyên tử O(1) bộ đệm `standby`"""
  self._active_idx = 1 - self._active_idx
  self._swap_count += 1
  if n_points is not None:
   self._active_len = _min(_int(n_points), self.max_points)
  elif self._active_len == 0:
   self._active_len = self.max_points
  if n_segments is not None:
   self._active_seg_len = _min(_int(n_segments), self.max_points)
  elif n_points is not None and _int(n_points) > 1:
   self._active_seg_len = _min(_int(n_points) - 1, self.max_points)
  return self.get_active_view()
 def swap(self, n_points=None, n_segments=None):
  """Bí danh của commit_swap. - Function swap"""
  return self.commit_swap(n_points=n_points, n_segments=n_segments)
 def get_active_view(self, n_points=None, _min=min, _int=int):
  """Trả về zero-copy view của quỹ đạo đang h"""
  n = self._active_len if n_points is None else _min(_int(n_points), self.max_points)
  if n <= 0:
   return self._points_buffers[self._active_idx]
  return self._points_buffers[self._active_idx][:n]
 def get_active_segments_view(self, n_segments=None, _min=min, _int=int):
  """Trả về zero-copy view của mảng phân đoạn"""
  n = self._active_seg_len if n_segments is None else _min(_int(n_segments), self.max_points)
  if n <= 0:
   return self._segments_buffers[self._active_idx]
  return self._segments_buffers[self._active_idx][:n]
 def reset(self):
  """Đặt lại trạng thái bộ đệm và xóa dữ liệu"""
  for b in self._points_buffers:
   b.fill(0)
  for s in self._segments_buffers:
   s.fill(0)
  self._active_idx = 0
  self._active_len = 0
  self._active_seg_len = 0
  self._swap_count = 0
 def __getitem__(self, key):
  if key == 'ping' or key == 0:
   return self._points_buffers[0]
  if key == 'pong' or key == 1:
   return self._points_buffers[1]
  if key == 'active':
   return self.get_active_view()
  if key == 'standby':
   return self.standby_buffer
  if key == 'segments_ping':
   return self._segments_buffers[0]
  if key == 'segments_pong':
   return self._segments_buffers[1]
  if key == 'active_segments':
   return self.get_active_segments_view()
  if key == 'standby_segments':
   return self.standby_segments
  if key == 'max_points':
   return self.max_points
  if key == 'cols':
   return self.cols
  if key == 'swap_count':
   return self._swap_count
  raise KeyError(f'Khóa không hợp lệ trong PingPongTrajectoryBuffers: {key}')
 def __contains__(self, key, _valid_keys=frozenset(('ping', 'pong', 0, 1, 'active', 'standby', 'segments_ping', 'segments_pong', 'active_segments', 'standby_segments', 'max_points', 'cols', 'swap_count'))):
  return key in _valid_keys
def build_pingpong_trajectory_buffers(max_points=50000, cols=7, dtype=None):
 """Khởi tạo bộ cấp phát đệm đôi Ping-Pong t"""
 return PingPongTrajectoryBuffers(max_points=max_points, cols=cols, dtype=dtype)
def estimate_phase_bottleneck_bounds_fast(points, scales=None, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, interval_us=30000, safety_factor=0.8, *, v_max=None, a_max=None, _isfinite=math.isfinite, _floor=math.floor):
 """Bộ Ước Lượng Cận Dưới Thời Gian Pha & Kh"""
 _asarray, _f64, _ones, _any, _diff, _max, _abs, _ptp, _maximum, _zeros, _sqrt, _argmax = (np.asarray, np.float64, np.ones, np.any, np.diff, np.max, np.abs, np.ptp, np.maximum, np.zeros, np.sqrt, np.argmax)
 if isinstance(points, TrajectoryPoints):
  src = points.data
 else:
  src = _asarray(points, dtype=_f64)
 if src.ndim != 2 or src.shape[1] != 7 or len(src) < 2:
  raise ValueError(f'points phải có shape (N>=2, 7), nhận được {src.shape}')
 if scales is None:
  scales_arr = _ones(6, dtype=_f64)
 else:
  scales_arr = _asarray(scales, dtype=_f64)
 if scales_arr.shape != (6,) or _any(scales_arr <= 0):
  raise ValueError('scales phải là mảng 6 số dương')
 eff_rate = v_max if v_max is not None else max_rate
 eff_accel = a_max if a_max is not None else max_accel
 rate_limits = _axis_limits(eff_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(eff_accel, 'Giới hạn gia tốc STEP')
 t = src[:, 0]
 T_src = float(t[-1] - t[0])
 if T_src <= 0.0 or not _isfinite(T_src):
  raise ValueError('Thời gian nguồn phải tăng dương hữu hạn')
 u = (t - t[0]) / T_src
 du = _diff(u)
 if _any(du <= 0.0):
  raise ValueError('Mốc thời gian nguồn phải tăng nghiêm ngặt')
 s_steps = src[:, 1:7] * scales_arr[None, :]
 ds = _diff(s_steps, axis=0)
 v_u = ds / du[:, None]
 peak_vu = _max(_abs(v_u), axis=0)
 ptp_steps = _ptp(s_steps, axis=0)
 t_vel = _maximum(peak_vu / rate_limits, ptp_steps / rate_limits)
 if len(src) >= 3:
  du_mid = 0.5 * (du[:-1] + du[1:])
  a_u = _diff(v_u, axis=0) / du_mid[:, None]
  peak_au = _max(_abs(a_u), axis=0)
 else:
  peak_au = _zeros(6, dtype=_f64)
 t_acc = _sqrt(_maximum(0.0, peak_au / accel_limits))
 t_joint = _maximum(t_vel, t_acc)
 bj_idx = int(_argmax(t_joint))
 t_lb = float(t_joint[bj_idx])
 b_type = 'rate' if t_vel[bj_idx] >= t_acc[bj_idx] else 'accel'
 dt_s = float(interval_us) * 1e-06
 sf = min(1.0, max(0.05, float(safety_factor)))
 min_seg_exact = max(1, int(_floor(t_lb / dt_s)))
 min_seg_safe = max(1, int(_floor(t_lb * sf / dt_s)))
 return {'t_vel_per_joint_s': t_vel, 't_acc_per_joint_s': t_acc, 't_joint_bounds_s': t_joint, 't_lower_bound_s': t_lb, 'bottleneck_joint': bj_idx + 1, 'bottleneck_type': b_type, 'min_segments_analytical': min_seg_exact, 'min_segments_safe': min_seg_safe}
def verify_cycle_closure_and_duration_determinism_fast(points, segments=None, steps_per_degree=None, target_duration_s=None, duration_tol_s=0.05, closure_tol_deg=0.0001, tick_grid_us=10, min_interval_us=2000, max_interval_us=60000, max_rate=50000, max_accel=20000, *, segment_mode='auto'):
 """Kiểm toán khép vòng chu trình, tổng xung, giới hạn V/A từng đoạn và lưới thời gian STM32."""
 if segments is None and steps_per_degree is None:
  raise ValueError('Phải cung cấp segments hoặc steps_per_degree để kiểm định khép vòng xung')
 if segment_mode not in ('auto', 'absolute', 'delta'):
  raise ValueError("segment_mode phải thuộc ('auto', 'absolute', 'delta')")
 if isinstance(points, TrajectoryPoints) or (hasattr(points, 'metadata') and hasattr(points, 'data')):
  pts = np.asarray(points.data, dtype=np.float64)
 else:
  pts = np.asarray(points, dtype=np.float64)
 if pts.ndim != 2 or pts.shape[1] != 7 or len(pts) < 2:
  raise ValueError(f'points phải có shape (N>=2, 7), nhận được {pts.shape}')
 finite_ok = bool(np.all(np.isfinite(pts)))
 t_col = pts[:, 0]
 strict_t_ok = bool(np.all(np.diff(t_col) > 0.0)) if finite_ok else False
 pts_dur = float(t_col[-1] - t_col[0]) if finite_ok else 0.0
 closure_err = np.abs(pts[-1, 1:7] - pts[0, 1:7])
 max_closure = float(np.max(closure_err))
 closure_ok = bool(finite_ok and strict_t_ok and (max_closure <= float(closure_tol_deg)))
 grid = int(tick_grid_us)
 min_us = int(min_interval_us)
 max_us = int(max_interval_us)
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 scales = None
 if steps_per_degree is not None:
  scales = steps_per_degree if isinstance(steps_per_degree, np.ndarray) and steps_per_degree.dtype == np.float64 else np.asarray(steps_per_degree, dtype=np.float64).reshape(6)
  if scales.shape != (6,) or not np.all(np.isfinite(scales)) or np.any(scales <= 0):
   raise ValueError('steps_per_degree phải gồm 6 số dương hữu hạn')
 if segments is not None:
  if isinstance(segments, np.ndarray):
   raw_seg = np.asarray(segments, dtype=np.int64)
  else:
   seg_list = list(segments)
   if len(seg_list) == 0:
    raise ValueError('segments không được rỗng')
   first_el = seg_list[0]
   if isinstance(first_el, (tuple, list)) and len(first_el) == 2 and isinstance(first_el[1], (tuple, list, np.ndarray)):
    raw_seg = np.array([[int(dt_u), *map(int, st)] for dt_u, st in seg_list], dtype=np.int64)
   else:
    raw_seg = np.asarray(seg_list, dtype=np.int64)
  if raw_seg.ndim != 2 or raw_seg.shape[1] != 7 or len(raw_seg) == 0:
   raise ValueError(f'segments phải có shape (M>=1, 7), nhận được {raw_seg.shape}')
  us_col = raw_seg[:, 0]
  cols_16 = raw_seg[:, 1:7]
  seg_dur = float(np.sum(us_col)) * 1e-06
  safe_us = np.maximum(us_col, 1)[:, None]
  allowance = accel_limits[None, :] * (safe_us * 1e-06) + (1000000.0 / safe_us)
  if scales is not None:
   q_start_steps = np.rint(pts[0, 1:7] * scales).astype(np.int64)
  else:
   q_start_steps = np.zeros(6, dtype=np.int64)
   for j in range(6):
    q0_j = float(pts[0, j + 1])
    if abs(q0_j) <= 1e-9:
     q_start_steps[j] = 0
    elif float(np.max(np.abs(pts[:, j + 1] - q0_j))) <= 1e-9:
     q_start_steps[j] = int(cols_16[0, j])
    elif len(cols_16) == len(pts) - 1:
     q1m = pts[1:, j + 1]
     denom_j = float(np.dot(q1m, q1m))
     if denom_j > 1e-12:
      sc_j = float(np.dot(q1m, cols_16[:, j].astype(np.float64))) / denom_j
      if sc_j > 0.0:
       q_start_steps[j] = int(round(q0_j * sc_j))
     else:
      q_start_steps[j] = int(cols_16[0, j])
    else:
     q_start_steps[j] = int(cols_16[0, j])
  if segment_mode == 'delta':
   is_delta = True
  elif segment_mode == 'absolute':
   is_delta = False
  elif scales is not None and len(cols_16) == len(pts) - 1:
   exp_targets = np.rint(pts[1:, 1:7] * scales[None, :]).astype(np.int64)
   exp_deltas = np.diff(np.rint(pts[:, 1:7] * scales[None, :]).astype(np.int64), axis=0)
   err_abs = int(np.max(np.abs(cols_16 - exp_targets)))
   err_del = int(np.max(np.abs(cols_16 - exp_deltas)))
   is_delta = err_del < err_abs
  else:
   if len(cols_16) != len(pts) - 1:
    is_delta = True
   else:
    nonzero_stationary_zero_col = any(
     abs(float(pts[0, j + 1])) > 1e-6 and np.all(cols_16[:, j] == 0)
     for j in range(6)
    )
    has_nonzero_stationary_anchor = any(
     abs(float(pts[0, j + 1])) > 1e-6
     and float(np.max(np.abs(pts[:, j + 1] - float(pts[0, j + 1])))) <= 1e-9
     and int(cols_16[0, j]) != 0
     and bool(np.all(cols_16[:, j] == cols_16[0, j]))
     and (float(pts[0, j + 1]) * float(cols_16[0, j]) > 0.0)
     for j in range(6)
    )
    if nonzero_stationary_zero_col:
     is_delta = True
    elif has_nonzero_stationary_anchor:
     is_delta = False
    else:
     geom_conflict_abs = False
     for j in range(6):
      q_all = pts[:, j + 1]
      q0_j = float(q_all[0])
      q1m = q_all[1:]
      dq1m = np.diff(q_all)
      c_j = cols_16[:, j].astype(np.float64)
      if not np.any(c_j != 0.0):
       continue
      q_ptp = float(np.ptp(q_all))
      if q_ptp <= 1e-9:
       if abs(q0_j) <= 1e-9 or not np.all(c_j == c_j[0]):
        geom_conflict_abs = True
        break
       continue
      if np.all(q1m >= -1e-9) and np.any(c_j < 0.0):
       geom_conflict_abs = True
       break
      if np.all(q1m <= 1e-9) and np.any(c_j > 0.0):
       geom_conflict_abs = True
       break
      zero_q_mask = np.abs(q1m) <= 1e-9
      if np.any(zero_q_mask) and np.any(np.abs(c_j[zero_q_mask]) > 0.5):
       geom_conflict_abs = True
       break
      denom_abs = float(np.dot(q1m, q1m))
      sc_abs = float(np.dot(q1m, c_j)) / denom_abs if denom_abs > 1e-12 else -1.0
      err_abs_g = float(np.max(np.abs(c_j - np.rint(q1m * sc_abs)))) if sc_abs > 0.0 else 1e18
      denom_del = float(np.dot(dq1m, dq1m))
      sc_del = float(np.dot(dq1m, c_j)) / denom_del if denom_del > 1e-12 else -1.0
      err_del_g = float(np.max(np.abs(c_j - np.rint(dq1m * sc_del)))) if sc_del > 0.0 else 1e18
      if sc_abs <= 0.0 or err_abs_g > 1.0:
       geom_conflict_abs = True
       break
      if err_del_g + 1e-9 < err_abs_g:
       geom_conflict_abs = True
       break
     is_delta = bool(geom_conflict_abs)
  if is_delta:
   step_deltas = cols_16
   pulse_sum = np.sum(step_deltas, axis=0, dtype=np.int64)
  else:
   targets_seg = cols_16
   pulse_sum = targets_seg[-1] - q_start_steps
   all_targets = np.vstack([q_start_steps[None, :], targets_seg])
   step_deltas = np.diff(all_targets, axis=0)
  grid_ok = bool(np.all(us_col % grid == 0) and np.all((us_col >= min_us) & (us_col <= max_us)))
  rates = step_deltas * (1000000.0 / safe_us)
  delta_rates = np.diff(rates, axis=0, prepend=np.zeros((1, 6), dtype=np.float64))
  limits_ok = bool(
   np.all(np.abs(rates) <= rate_limits[None, :] + 1e-09)
   and np.all(np.abs(delta_rates) <= allowance + 1e-09)
   and np.all(np.abs(rates[-1]) <= allowance[-1] + 1e-09)
  )
  grid_ok = bool(grid_ok and limits_ok)
 else:
  q_start_steps = np.rint(pts[0, 1:7] * scales).astype(np.int64)
  q_end_steps = np.rint(pts[-1, 1:7] * scales).astype(np.int64)
  pulse_sum = q_end_steps - q_start_steps
  seg_dur = pts_dur
  dt_us = np.rint(np.diff(t_col) * 1000000.0).astype(np.int64)
  all_targets = np.rint(pts[:, 1:7] * scales[None, :]).astype(np.int64)
  step_deltas = np.diff(all_targets, axis=0)
  safe_us = np.maximum(dt_us, 1)[:, None]
  rates = step_deltas * (1000000.0 / safe_us)
  allowance = accel_limits[None, :] * (safe_us * 1e-06) + (1000000.0 / safe_us)
  delta_rates = np.diff(rates, axis=0, prepend=np.zeros((1, 6), dtype=np.float64))
  limits_ok = bool(
   np.all(np.abs(rates) <= rate_limits[None, :] + 1e-09)
   and np.all(np.abs(delta_rates) <= allowance + 1e-09)
   and np.all(np.abs(rates[-1]) <= allowance[-1] + 1e-09)
  )
  grid_ok = bool(np.all(dt_us % grid == 0) and np.all((dt_us >= min_us) & (dt_us <= max_us)) and limits_ok)
 zero_pulse_ok = bool(np.all(pulse_sum == 0))
 if target_duration_s is not None:
  tgt = float(target_duration_s)
  dur_err = abs(seg_dur - tgt)
  dur_ok = bool(dur_err <= float(duration_tol_s) and abs(pts_dur - seg_dur) <= float(duration_tol_s))
 else:
  dur_err = abs(pts_dur - seg_dur)
  dur_ok = bool(dur_err <= float(duration_tol_s))
 all_ok = bool(closure_ok and zero_pulse_ok and dur_ok and grid_ok)
 return {'closure_err_deg': closure_err, 'max_closure_err_deg': max_closure, 'closure_ok': closure_ok, 'cyclic_pulse_sum': pulse_sum, 'cyclic_zero_pulse_ok': zero_pulse_ok, 'points_duration_s': pts_dur, 'segments_duration_s': seg_dur, 'duration_error_s': dur_err, 'duration_ok': dur_ok, 'grid_and_bounds_ok': grid_ok, 'all_deterministic_ok': all_ok, 'point_count': int(len(pts))}
def nema23_torque_avail_45v(motor_rps, t_hold=2.20):
 """Available NEMA 23 pull-out torque (N·m) vs motor speed (rps) at 45 VDC with 25% safety margin."""
 rps_arr = np.asarray(motor_rps, dtype=np.float64)
 is_scalar = rps_arr.ndim == 0
 rpm = np.abs(rps_arr) * 60.0
 excess = np.maximum(0.0, rpm - 320.0)
 factor = np.where(rpm <= 320.0, 1.0, np.maximum(0.0, 1.0 - (excess / 460.0) ** 1.35))
 res = 0.75 * float(t_hold) * factor
 return float(res) if is_scalar else res
def apply_brush_lag_compensation(P_mm, lag_mm=0.0, corner_cos_thresh=0.75):
 """Compensate brush bristle tangent lag (0..6 mm) along planar XY contact stroke with cosine end-ramp (zero overshoot)."""
 pts = np.asarray(P_mm, dtype=np.float64)
 lag = float(lag_mm)
 if not math.isfinite(lag) or lag < 0.0:
  raise ValueError(f'lag_mm phải >= 0, nhận được {lag_mm!r}')
 if lag == 0.0 or len(pts) < 2:
  return pts.copy()
 lag = min(lag, 6.0)
 if pts.ndim != 2 or pts.shape[1] != 3:
  raise ValueError(f'P_mm phải có shape (N, 3), nhận được {pts.shape}')
 N = len(pts)
 dp = np.diff(pts, axis=0)
 dp_xy = dp[:, :2]
 len_xy = np.hypot(dp_xy[:, 0], dp_xy[:, 1])
 len_3d = np.linalg.norm(dp, axis=1)
 seg_xy_ratio = np.where(len_3d > 1e-09, len_xy / np.maximum(len_3d, 1e-09), 0.0)
 z_ptp = float(np.ptp(pts[:, 2]))
 z_press_weight = np.ones(N, dtype=np.float64)
 if z_ptp > 2.0:
  z_low = float(np.percentile(pts[:, 2], 25))
  z_high = float(np.max(pts[:, 2]))
  if (z_high - z_low) >= 5.0:
   z_band = min(4.0, 0.38 * (z_high - z_low))
   z_contact_max = z_low + z_band
   pt_contact = pts[:, 2] <= z_contact_max
   dz_soft = max(1.5, 0.65 * z_band)
   u_z = np.clip((z_contact_max - pts[:, 2]) / dz_soft, 0.0, 1.0)
   z_press_weight = u_z * u_z * u_z * (10.0 + u_z * (-15.0 + 6.0 * u_z))
  else:
   pt_contact = np.ones(N, dtype=bool)
 else:
  pt_contact = np.ones(N, dtype=bool)
 seg_contact = pt_contact[:-1] & pt_contact[1:] & (seg_xy_ratio > 0.5) & (len_xy > 1e-06)
 unit_seg_xy = np.zeros((N - 1, 2), dtype=np.float64)
 valid_xy = len_xy > 1e-06
 unit_seg_xy[valid_xy] = dp_xy[valid_xy] / len_xy[valid_xy, None]
 tang_xy = np.zeros((N, 2), dtype=np.float64)
 v_weight = np.zeros(N, dtype=np.float64)
 w_end = np.zeros(N, dtype=np.float64)
 l_ramp = max(2.0 * lag, 1e-06)
 idx_r = 0
 while idx_r < N - 1:
  if seg_contact[idx_r]:
   end_r = idx_r
   while end_r + 1 < N - 1 and seg_contact[end_r + 1]:
    end_r += 1
   s_run = np.empty(end_r - idx_r + 2, dtype=np.float64)
   s_run[0] = 0.0
   np.cumsum(len_xy[idx_r:end_r + 1], out=s_run[1:])
   d_end = np.minimum(s_run, s_run[-1] - s_run)
   w_end[idx_r:end_r + 2] = 0.5 * (1.0 - np.cos(math.pi * np.minimum(1.0, d_end / l_ramp)))
   idx_r = end_r + 1
  else:
   idx_r += 1
 if N >= 3:
  blend = unit_seg_xy[:-1] + unit_seg_xy[1:]
  b_norm = np.hypot(blend[:, 0], blend[:, 1])
  both_contact = seg_contact[:-1] & seg_contact[1:]
  mid_valid = both_contact & (b_norm > 1e-09)
  tang_xy[1:-1] = np.where(mid_valid[:, None], blend / np.maximum(b_norm[:, None], 1e-09), 0.0)
  cos_v = np.sum(unit_seg_xy[:-1] * unit_seg_xy[1:], axis=1)
  corner_scale = np.where(cos_v >= corner_cos_thresh, 1.0, np.clip(0.5 * (1.0 + cos_v), 0.0, 1.0))
  xy_gate = np.minimum(seg_xy_ratio[:-1], seg_xy_ratio[1:])
  v_weight[1:-1] = np.where(mid_valid, corner_scale * xy_gate * w_end[1:-1] * z_press_weight[1:-1], 0.0)
  offsets_xy = tang_xy * (lag * v_weight[:, None])
  interior_contact = np.zeros(N, dtype=bool)
  interior_contact[1:-1] = mid_valid
  max_off = lag * w_end
  for _ in range(2):
   sm = offsets_xy.copy()
   run_sm = interior_contact[1:-1] & interior_contact[:-2] & interior_contact[2:]
   cand_sm = 0.25 * offsets_xy[:-2] + 0.50 * offsets_xy[1:-1] + 0.25 * offsets_xy[2:]
   sm[1:-1] = np.where(run_sm[:, None], cand_sm, offsets_xy[1:-1])
   sm[~interior_contact] = 0.0
   sm_norm = np.hypot(sm[:, 0], sm[:, 1])
   over_m = sm_norm > max_off + 1e-12
   if np.any(over_m):
    sm[over_m] *= (max_off[over_m] / np.maximum(sm_norm[over_m], 1e-12))[:, None]
   offsets_xy = sm
 else:
  offsets_xy = np.zeros((N, 2), dtype=np.float64)
 out = pts.copy()
 out[:, :2] += offsets_xy
 return out
def _slerp_pair_seq(ori0, ori1, fracs, is_rotmat, old_mod):
 """Nội suy SLERP geodesic SO(3) tại các tỷ lệ fracs in [0, 1] cho 1 cặp hướng (RPY độ hoặc ma trận 3x3)."""
 if np.allclose(ori0, ori1, atol=1e-12, rtol=0.0):
  return np.repeat(ori0[None, ...], len(fracs), axis=0)
 from scipy.spatial.transform import Rotation, Slerp
 f_arr = np.clip(np.asarray(fracs, dtype=np.float64), 0.0, 1.0)
 if is_rotmat:
  sl = Slerp([0.0, 1.0], Rotation.from_matrix(np.stack((ori0, ori1), axis=0)))
  return sl(f_arr).as_matrix()
 r0 = np.asarray(ori0, dtype=np.float64)
 r1 = np.asarray(ori1, dtype=np.float64)
 # Preserve explicit intentional multi-turn (>= 180 deg when endpoints aren't +-180 wraps)
 if np.max(np.abs(r1 - r0)) > 180.0 and np.max(np.abs(((r1 - r0 + 180.0) % 360.0) - 180.0)) < 1e-06:
  return np.repeat(r0[None, :], len(f_arr), axis=0)
 R_pair = Rotation.from_euler('xyz', np.vstack((r0, r1)), degrees=True)
 R_s = Slerp([0.0, 1.0], R_pair)(f_arr).as_matrix()
 out = np.empty((len(f_arr), 3), dtype=np.float64)
 prev_rad = np.radians(r0)
 two_pi = 2.0 * math.pi
 for k in range(len(f_arr)):
  Rm = R_s[k]
  r20 = float(Rm[2, 0])
  sy = max(-1.0, min(1.0, -r20))
  cy = math.hypot(float(Rm[0, 0]), float(Rm[1, 0]))
  if cy < 1e-06:
   p_c = math.atan2(-r20, cy)
   y_c = prev_rad[2]
   delta_s = math.atan2(float(Rm[0, 1]) if sy >= 0.0 else -float(Rm[0, 1]), float(Rm[1, 1]))
   r_raw = (y_c + delta_s) if sy >= 0.0 else (delta_s - y_c)
   p_k = prev_rad[1] + ((p_c - prev_rad[1] + math.pi) % two_pi - math.pi)
   r_k = prev_rad[0] + ((r_raw - prev_rad[0] + math.pi) % two_pi - math.pi)
   cur = np.array([r_k, p_k, y_c], dtype=np.float64)
  else:
   p1 = math.atan2(-r20, cy)
   r1_c = math.atan2(float(Rm[2, 1]), float(Rm[2, 2]))
   y1_c = math.atan2(float(Rm[1, 0]), float(Rm[0, 0]))
   p2 = (math.pi - p1) if p1 >= 0.0 else (-math.pi - p1)
   r2_c = math.atan2(-float(Rm[2, 1]), -float(Rm[2, 2]))
   y2_c = math.atan2(-float(Rm[1, 0]), -float(Rm[0, 0]))
   c1 = np.array([
    prev_rad[0] + ((r1_c - prev_rad[0] + math.pi) % two_pi - math.pi),
    prev_rad[1] + ((p1 - prev_rad[1] + math.pi) % two_pi - math.pi),
    prev_rad[2] + ((y1_c - prev_rad[2] + math.pi) % two_pi - math.pi),
   ], dtype=np.float64)
   c2 = np.array([
    prev_rad[0] + ((r2_c - prev_rad[0] + math.pi) % two_pi - math.pi),
    prev_rad[1] + ((p2 - prev_rad[1] + math.pi) % two_pi - math.pi),
    prev_rad[2] + ((y2_c - prev_rad[2] + math.pi) % two_pi - math.pi),
   ], dtype=np.float64)
   cur = c1 if float(np.sum((c1 - prev_rad) ** 2)) <= float(np.sum((c2 - prev_rad) ** 2)) else c2
  out[k] = np.degrees(cur)
  prev_rad = cur
 return out


def blend_corners_g2_bounded(P_mm, R_or_rpy=None, max_dev_mm=0.0, *, protect_vertical_z=True, samples_per_corner=9):
 """Bo góc liên tục độ cong G2 bằng cung Bézier bậc 5 đối xứng (k(0)=k(1)=0), khóa sai số hình học <= max_dev_mm và đồng bộ SLERP SO(3)."""
 P_arr = np.asarray(P_mm, dtype=np.float64)
 if P_arr.ndim != 2 or P_arr.shape[1] != 3 or len(P_arr) == 0 or not np.all(np.isfinite(P_arr)):
  raise ValueError(f'P_mm phải có shape (N>=1, 3) hữu hạn, nhận được {P_arr.shape}')
 dev_val = float(max_dev_mm)
 if not math.isfinite(dev_val) or dev_val < 0.0:
  raise ValueError(f'max_dev_mm phải >= 0, nhận được {max_dev_mm!r}')
 has_ori = R_or_rpy is not None
 is_rotmat = False
 ori_arr = None
 if has_ori:
  ori_arr = np.asarray(R_or_rpy, dtype=np.float64)
  if ori_arr.ndim == 2 and ori_arr.shape == (len(P_arr), 3):
   is_rotmat = False
  elif ori_arr.ndim == 3 and ori_arr.shape == (len(P_arr), 3, 3):
   is_rotmat = True
  else:
   raise ValueError(f'R_or_rpy phải có shape ({len(P_arr)}, 3) hoặc ({len(P_arr)}, 3, 3), nhận {ori_arr.shape}')
  if not np.all(np.isfinite(ori_arr)):
   raise ValueError('R_or_rpy chứa giá trị NaN hoặc Inf không hợp lệ')
 if dev_val == 0.0 or len(P_arr) < 3:
  p_copy = P_arr.copy()
  return (p_copy, ori_arr.copy()) if has_ori else p_copy
 # Gộp các điểm liên tiếp trùng vị trí & hướng để không bỏ qua góc vuông tiếp theo
 keep_idx = [0]
 for _i in range(1, len(P_arr)):
  if float(np.linalg.norm(P_arr[_i] - P_arr[keep_idx[-1]])) < 1e-09:
   if (not has_ori) or bool(np.allclose(ori_arr[_i], ori_arr[keep_idx[-1]], atol=1e-09, rtol=0.0)):
    continue
  keep_idx.append(_i)
 if len(keep_idx) < len(P_arr):
  P_arr = P_arr[keep_idx]
  if has_ori:
   ori_arr = ori_arr[keep_idx]
 if len(P_arr) < 3:
  p_copy = P_arr.copy()
  return (p_copy, ori_arr.copy()) if has_ori else p_copy
 from . import trajectory_legacy as old
 n_pts = len(P_arr)
 n_sub = max(5, int(samples_per_corner))
 if n_sub % 2 == 0:
  n_sub += 1
 t_b = np.linspace(0.0, 1.0, n_sub, dtype=np.float64)[:, None]
 omt = 1.0 - t_b
 basis5 = np.hstack((omt ** 5, 5.0 * (omt ** 4) * t_b, 10.0 * (omt ** 3) * (t_b ** 2), 10.0 * (omt ** 2) * (t_b ** 3), 5.0 * omt * (t_b ** 4), t_b ** 5))
 edges = np.diff(P_arr, axis=0)
 edge_lens = np.linalg.norm(edges, axis=1)
 unit_edges = np.where(edge_lens[:, None] > 1e-09, edges / np.maximum(edge_lens[:, None], 1e-12), 0.0)
 const_ori = has_ori and bool(np.allclose(ori_arr, ori_arr[0], atol=1e-12, rtol=0.0))
 p_chunks = [P_arr[0:1]]
 ori_chunks = [ori_arr[0:1]] if has_ori and not const_ori else []
 for k in range(1, n_pts - 1):
  l_in = float(edge_lens[k - 1])
  l_out = float(edge_lens[k])
  if l_in < 1e-09 or l_out < 1e-09:
   p_chunks.append(P_arr[k:k + 1])
   if has_ori and not const_ori:
    ori_chunks.append(ori_arr[k:k + 1])
   continue
  u_in = unit_edges[k - 1]
  u_out = unit_edges[k]
  cos_th = max(-1.0, min(1.0, float(np.dot(u_in, u_out))))
  if cos_th >= 0.9998476951563913 or cos_th <= -0.985:
   p_chunks.append(P_arr[k:k + 1])
   if has_ori and not const_ori:
    ori_chunks.append(ori_arr[k:k + 1])
   continue
  if protect_vertical_z:
   xy_in = math.hypot(float(u_in[0]), float(u_in[1]))
   xy_out = math.hypot(float(u_out[0]), float(u_out[1]))
   vert_in = abs(float(u_in[2])) >= 0.85 and xy_in <= 0.35
   vert_out = abs(float(u_out[2])) >= 0.85 and xy_out <= 0.35
   if vert_in != vert_out or (vert_in and vert_out and cos_th <= 0.0):
    p_chunks.append(P_arr[k:k + 1])
    if has_ori and not const_ori:
     ori_chunks.append(ori_arr[k:k + 1])
    continue
  sin_half = math.sqrt(max(0.0, 0.5 * (1.0 - cos_th)))
  d_cut = min(dev_val / max(0.53125 * sin_half, 1e-12), 0.45 * l_in, 0.45 * l_out)
  if d_cut <= 1e-09:
   p_chunks.append(P_arr[k:k + 1])
   if has_ori and not const_ori:
    ori_chunks.append(ori_arr[k:k + 1])
   continue
  p_k = P_arr[k]
  b_ctrl = np.vstack((p_k - d_cut * u_in, p_k - 0.70 * d_cut * u_in, p_k - 0.40 * d_cut * u_in, p_k + 0.40 * d_cut * u_out, p_k + 0.70 * d_cut * u_out, p_k + d_cut * u_out))
  arc_pts = basis5 @ b_ctrl
  arc_pts[0] = b_ctrl[0]
  arc_pts[-1] = b_ctrl[-1]
  p_chunks.append(arc_pts)
  if has_ori and not const_ori:
   ori_e0 = _slerp_pair_seq(ori_arr[k - 1], ori_arr[k], [1.0 - d_cut / l_in], is_rotmat, old)[0]
   ori_e1 = _slerp_pair_seq(ori_arr[k], ori_arr[k + 1], [d_cut / l_out], is_rotmat, old)[0]
   arc_ds = np.linalg.norm(np.diff(arc_pts, axis=0), axis=1)
   s_c = np.empty(n_sub, dtype=np.float64)
   s_c[0] = 0.0
   np.cumsum(arc_ds, out=s_c[1:])
   s_c /= max(float(s_c[-1]), 1e-12)
   ori_c = _slerp_pair_seq(ori_e0, ori_e1, s_c, is_rotmat, old)
   ori_c[0], ori_c[-1] = (ori_e0, ori_e1)
   ori_chunks.append(ori_c)
 p_chunks.append(P_arr[-1:])
 p_out = np.ascontiguousarray(np.vstack(p_chunks), dtype=np.float64)
 if not has_ori:
  return p_out
 if const_ori:
  ori_out = np.repeat(ori_arr[0:1], len(p_out), axis=0)
 else:
  ori_chunks.append(ori_arr[-1:])
  ori_out = np.ascontiguousarray(np.vstack(ori_chunks), dtype=np.float64)
 return (p_out, ori_out)


def _zv_pair(f_hz, z_val):
 wn_c = 2.0 * math.pi * f_hz
 sq_c = math.sqrt(max(1e-12, 1.0 - z_val * z_val))
 wd_c = wn_c * sq_c
 k_c = math.exp(-z_val * math.pi / sq_c)
 return ((1.0 / (1.0 + k_c), k_c / (1.0 + k_c)), (0.0, math.pi / wd_c))


_CACHE_EI_IMPULSES = {}


def _compute_ei_impulses(f_hz, z_val, v_tol=0.05):
 cache_k = (round(float(f_hz), 6), round(float(z_val), 6), round(float(v_tol), 6))
 cached_ei = _CACHE_EI_IMPULSES.get(cache_k)
 if cached_ei is not None:
  return cached_ei
 wn_nom = 2.0 * math.pi * f_hz
 sq_d = math.sqrt(max(1e-12, 1.0 - z_val * z_val))
 wd_nom = wn_nom * sq_d
 def _vib_amp(amps, dels):
  t_last = dels[-1]
  re = sum(a * math.exp(-z_val * wn_nom * (t_last - t)) * math.cos(wd_nom * t) for a, t in zip(amps, dels))
  im = sum(a * math.exp(-z_val * wn_nom * (t_last - t)) * math.sin(wd_nom * t) for a, t in zip(amps, dels))
  return math.hypot(re, im)
 lo, hi = (0.005, 0.35)
 for _ in range(28):
  mid = 0.5 * (lo + hi)
  a1, d1 = _zv_pair(f_hz * (1.0 - mid), z_val)
  a2, d2 = _zv_pair(f_hz * (1.0 + mid), z_val)
  amps_t = (a1[0] * a2[0], a1[0] * a2[1], a1[1] * a2[0], a1[1] * a2[1])
  dels_t = (d1[0] + d2[0], d1[0] + d2[1], d1[1] + d2[0], d1[1] + d2[1])
  if _vib_amp(amps_t, dels_t) < v_tol:
   lo = mid
  else:
   hi = mid
 d_opt = 0.5 * (lo + hi)
 a1, d1 = _zv_pair(f_hz * (1.0 - d_opt), z_val)
 a2, d2 = _zv_pair(f_hz * (1.0 + d_opt), z_val)
 amps = (a1[0] * a2[0], a1[0] * a2[1], a1[1] * a2[0], a1[1] * a2[1])
 dels = (d1[0] + d2[0], d1[0] + d2[1], d1[1] + d2[0], d1[1] + d2[1])
 res_ei = (amps, dels, d_opt)
 if len(_CACHE_EI_IMPULSES) < 64:
  _CACHE_EI_IMPULSES[cache_k] = res_ei
 return res_ei


def _apply_causal_taps(q_mat, taps, n_tail, stride=1):
 q_pad = np.vstack([q_mat, np.repeat(q_mat[-1:, :], n_tail, axis=0)])
 q_out = np.zeros_like(q_pad)
 for m_idx, w_m in enumerate(taps):
  shift_s = m_idx * stride
  if shift_s == 0:
   q_out += w_m * q_pad
  else:
   q_out[shift_s:] += w_m * q_pad[:-shift_s]
   q_out[:shift_s] += w_m * q_pad[:1]
 return q_out


def _ei_box_k(dt_chk):
 return max(10, min(16, int(math.ceil(0.55 / max(float(dt_chk), 1e-05)))))


def _shaper_tail_len(f_hz_val, z_val, dt_chk, mode_up, delays_last_s):
 wd_c = (2.0 * math.pi * f_hz_val) * math.sqrt(max(1e-12, 1.0 - z_val * z_val))
 th_c = wd_c * dt_chk
 if mode_up == 'EI':
  if th_c >= math.pi * 0.5:
   amps_ei, dels_ei, d_opt = _compute_ei_impulses(f_hz_val, z_val, v_tol=0.05)
   sq_d = math.sqrt(max(1e-12, 1.0 - z_val * z_val))
   th_lo = (2.0 * math.pi * f_hz_val * (1.0 - d_opt)) * sq_d * dt_chk
   th_hi = (2.0 * math.pi * f_hz_val * (1.0 + d_opt)) * sq_d * dt_chk
   if math.cos(th_lo) <= 0.0 and math.cos(th_hi) <= 0.0:
    return 6
  if dt_chk * (2.35 * f_hz_val) > 1.0:
   k_box = _ei_box_k(dt_chk)
   return (3 * k_box - 2) + 2
  return int(math.ceil(delays_last_s / dt_chk)) + 2
 if th_c >= math.pi * 0.5:
  for st_c in (1, 2, 3, 4):
   if math.cos(st_c * th_c) <= 0.0:
    return 5 * st_c
  if dt_chk * (2.35 * f_hz_val) > 1.0:
   k_box = max(12, min(24, int(math.ceil(0.88 / max(dt_chk, 1e-05)))))
   return (3 * k_box - 2) + 2
 return int(math.ceil(delays_last_s / dt_chk)) + 2


def apply_unified_zvd_shaper(q_deg, dt, f_nom_hz=_TS_HARMONIC_F_NOM_HZ, zeta=_TS_HARMONIC_ZETA, *, preserve_endpoints=True, mode='ZVD', v_tol=0.05):
 """3-impulse ZVD / 4-impulse EI (Extra-Insensitive ±28%) vibration shaper across dt in (0, 0.060 s]."""
 mode_up = str(mode or 'ZVD').strip().upper()
 if mode_up not in ('OFF', 'NONE', 'ZVD', 'EI'):
  raise ValueError(f"mode phải là 'OFF', 'ZVD' hoặc 'EI', nhận được {mode!r}")
 v_tol_val = float(v_tol)
 if not math.isfinite(v_tol_val) or not 0.0 < v_tol_val < 1.0:
  raise ValueError(f'v_tol phải nằm trong (0, 1), nhận được {v_tol!r}')
 dt_val = float(dt)
 f_hz = float(f_nom_hz)
 z_val = float(zeta)
 if not math.isfinite(dt_val) or dt_val <= 0.0 or dt_val > 0.060 + 1e-12:
  raise ValueError(f'dt phải nằm trong (0, 0.060] s, nhận được {dt!r}')
 if not math.isfinite(f_hz) or f_hz <= 0.0 or not math.isfinite(z_val) or not 0.0 <= z_val < 1.0:
  raise ValueError(f'Thông số ZVD/EI (f_nom_hz={f_nom_hz!r}, zeta={zeta!r}) không hợp lệ')
 q_in = np.asarray(q_deg, dtype=np.float64)
 if q_in.ndim not in (1, 2):
  raise ValueError(f'q_deg phải có ndim là 1 hoặc 2, nhận được shape {q_in.shape}')
 if not np.all(np.isfinite(q_in)):
  raise ValueError('q_deg chứa giá trị NaN hoặc Inf không hợp lệ')
 if mode_up in ('OFF', 'NONE') or len(q_in) == 0:
  return q_in.copy()
 is_1d = q_in.ndim == 1
 q_mat = q_in[:, None] if is_1d else q_in
 wn = 2.0 * math.pi * f_hz
 sq_d = math.sqrt(max(1e-12, 1.0 - z_val * z_val))
 wd = wn * sq_d
 theta = wd * dt_val
 if mode_up == 'EI':
  amps_ei, dels_ei, d_opt = _compute_ei_impulses(f_hz, z_val, v_tol=v_tol_val)
  f_lo, f_hi = (f_hz * (1.0 - d_opt), f_hz * (1.0 + d_opt))
  wn_lo, wn_hi = (2.0 * math.pi * f_lo, 2.0 * math.pi * f_hi)
  th_lo, th_hi = (wn_lo * sq_d * dt_val, wn_hi * sq_d * dt_val)
  if theta >= math.pi * 0.5 and math.cos(th_lo) <= 0.0 and math.cos(th_hi) <= 0.0:
   r_lo = math.exp(-z_val * wn_lo * dt_val)
   r_hi = math.exp(-z_val * wn_hi * dt_val)
   p_lo = np.array([1.0, -2.0 * r_lo * math.cos(th_lo), r_lo * r_lo], dtype=np.float64)
   p_hi = np.array([1.0, -2.0 * r_hi * math.cos(th_hi), r_hi * r_hi], dtype=np.float64)
   taps = np.convolve(p_lo / np.sum(p_lo), p_hi / np.sum(p_hi))
   taps /= np.sum(taps)
   q_out = _apply_causal_taps(q_mat, taps, len(taps) + 1)
  elif dt_val * (2.35 * f_hz) > 1.0:
   k_box = _ei_box_k(dt_val)
   box_1 = np.ones(k_box, dtype=np.float64) / float(k_box)
   taps = np.convolve(np.convolve(box_1, box_1), box_1)
   taps /= np.sum(taps)
   q_out = _apply_causal_taps(q_mat, taps, len(taps) + 2)
  else:
   amps, delays_s = (amps_ei, dels_ei)
   n_tail = int(math.ceil(delays_s[-1] / dt_val)) + 2
   q_pad = np.vstack([q_mat, np.repeat(q_mat[-1:, :], n_tail, axis=0)])
   t_grid = np.arange(q_pad.shape[0], dtype=np.float64) * dt_val
   q_out = np.zeros_like(q_pad)
   max_idx = q_pad.shape[0] - 2
   for a_k, d_k in zip(amps, delays_s):
    t_shift = np.clip(t_grid - d_k, 0.0, t_grid[-1])
    idx = np.clip(np.searchsorted(t_grid, t_shift, side='right') - 1, 0, max_idx)
    alpha_s = np.clip((t_shift - t_grid[idx]) / dt_val, 0.0, 1.0)
    q_out += a_k * (q_pad[idx] + alpha_s[:, None] * (q_pad[idx + 1] - q_pad[idx]))
 else:
  stride_chosen = None
  if theta >= math.pi * 0.5:
   for st in (1, 2, 3, 4):
    if math.cos(st * theta) <= 0.0:
     stride_chosen = st
     break
  if stride_chosen is not None:
   r_s = math.exp(-z_val * wn * dt_val * float(stride_chosen))
   p0, p1, p2 = (1.0, -2.0 * r_s * math.cos(stride_chosen * theta), r_s * r_s)
   taps = np.array([p0 * p0, 2.0 * p0 * p1, p1 * p1 + 2.0 * p0 * p2, 2.0 * p1 * p2, p2 * p2], dtype=np.float64)
   taps /= np.sum(taps)
   q_out = _apply_causal_taps(q_mat, taps, 5 * stride_chosen, stride=stride_chosen)
  elif dt_val * (2.35 * f_hz) > 1.0:
   k_box = max(12, min(24, int(math.ceil(0.88 / max(dt_val, 1e-05)))))
   box_1 = np.ones(k_box, dtype=np.float64) / float(k_box)
   taps = np.convolve(np.convolve(box_1, box_1), box_1)
   taps /= np.sum(taps)
   q_out = _apply_causal_taps(q_mat, taps, len(taps) + 2)
  else:
   K = math.exp(-z_val * math.pi / sq_d)
   denom = 1.0 + 2.0 * K + K * K
   amps = (1.0 / denom, (2.0 * K) / denom, (K * K) / denom)
   delays_s = (0.0, math.pi / wd, (2.0 * math.pi) / wd)
   n_tail = int(math.ceil(delays_s[-1] / dt_val)) + 2
   q_pad = np.vstack([q_mat, np.repeat(q_mat[-1:, :], n_tail, axis=0)])
   t_grid = np.arange(q_pad.shape[0], dtype=np.float64) * dt_val
   q_out = np.zeros_like(q_pad)
   max_idx = q_pad.shape[0] - 2
   for a_k, d_k in zip(amps, delays_s):
    t_shift = np.clip(t_grid - d_k, 0.0, t_grid[-1])
    idx = np.clip(np.searchsorted(t_grid, t_shift, side='right') - 1, 0, max_idx)
    alpha_s = np.clip((t_shift - t_grid[idx]) / dt_val, 0.0, 1.0)
    q_out += a_k * (q_pad[idx] + alpha_s[:, None] * (q_pad[idx + 1] - q_pad[idx]))
 if preserve_endpoints:
  q_out[0] = q_mat[0]
  q_out[-1] = q_mat[-1]
 return q_out[:, 0] if is_1d else q_out


def apply_ei_shaper(q_deg, dt, f_nom_hz=_TS_HARMONIC_F_NOM_HZ, zeta=_TS_HARMONIC_ZETA, *, preserve_endpoints=True, v_tol=0.05):
 """Bộ lọc giảm chấn 4 xung EI (Extra-Insensitive ±28%) cho bước lưới dt trong (0, 0.060] s."""
 return apply_unified_zvd_shaper(
  q_deg, dt, f_nom_hz=f_nom_hz, zeta=zeta, preserve_endpoints=preserve_endpoints, mode='EI', v_tol=v_tol,
 )
def compute_manipulability_batch(q_deg_arr, *, degrees=True, normalize=True, jacobian_batch=None, out=None):
 """Tính nhanh chỉ số khả thao tác Yoshikawa chuẩn hóa dùng Jacobian hình học giải tích đóng (dh_thuan.jacobian_6dof_batch)."""
 from . import dh_nghich as _dhn_m
 return _dhn_m.compute_manipulability_batch(
  q_deg_arr, degrees=degrees, normalize=normalize, jacobian_batch=jacobian_batch, out=out,
 )


def _seg_cyl_min_r2(pxA, pyA, pzA, pxB, pyB, pzB, base_h):
 """Bình phương khoảng cách xuyên tâm min tới trục Z trên đoạn [pA, pB] phần nằm dưới z < base_h."""
 dx = pxB - pxA
 dy = pyB - pyA
 dz = pzB - pzA
 denom = dx * dx + dy * dy
 valid_lo = pzA < base_h
 valid_hi = pzB < base_h
 seg_in = valid_lo | valid_hi
 t_lo = np.zeros_like(pzA)
 t_hi = np.ones_like(pzA)
 cross_mask = valid_lo ^ valid_hi
 if bool(np.any(cross_mask)):
  dz_c = dz[cross_mask]
  t_c = np.clip((base_h - pzA[cross_mask]) / np.where(np.abs(dz_c) > 1e-12, dz_c, 1e-12), 0.0, 1.0)
  lo_in = valid_lo[cross_mask]
  t_hi_c = np.where(lo_in, t_c, 1.0)
  t_lo_c = np.where(lo_in, 0.0, t_c)
  t_hi[cross_mask] = t_hi_c
  t_lo[cross_mask] = t_lo_c
 t_star = np.clip(-(pxA * dx + pyA * dy) / np.maximum(denom, 1e-12), t_lo, t_hi)
 cx = pxA + t_star * dx
 cy = pyA + t_star * dy
 return (seg_in, cx * cx + cy * cy)


def check_trajectory_workspace_clearance(q_deg_arr, min_z_mm: float = -15.0, base_radius_mm: float = 65.0, base_height_mm: float = 210.0) -> dict:
 """Gác cổng an toàn va chạm sàn/mặt bàn và thân khâu (o2->o4, o4->o6) cắt trụ đế J1 (< 1.5 ms cho 5,000 điểm)."""
 from . import dh_thuan as _dht_wc
 arr = q_deg_arr if isinstance(q_deg_arr, np.ndarray) and q_deg_arr.dtype == np.float64 else np.asarray(q_deg_arr, dtype=np.float64)
 if arr.ndim == 1:
  if arr.shape == (6,):
   q_deg = arr[None, :]
  elif arr.shape == (7,):
   q_deg = arr[None, 1:7]
  else:
   raise ValueError(f'q_deg_arr 1D phải có shape (6,) hoặc (7,), nhận {arr.shape}')
 elif arr.ndim == 2 and arr.shape[1] in (6, 7):
  q_deg = arr[:, :6] if arr.shape[1] == 6 else arr[:, 1:7]
 else:
  raise ValueError(f'q_deg_arr phải có shape (N, 6) hoặc (N, 7), nhận {arr.shape}')
 N = len(q_deg)
 if N == 0:
  return {
   'ok': True,
   'min_tcp_z_mm': 0.0,
   'min_elbow_z_mm': 0.0,
   'min_base_clearance_mm': 0.0,
   'violation_count': 0,
  }
 if not math.isfinite(float(np.sum(q_deg))) and not bool(np.all(np.isfinite(q_deg))):
  raise ValueError('q_deg_arr chứa giá trị NaN hoặc Inf không hợp lệ')
 min_z = float(min_z_mm)
 base_r = float(base_radius_mm)
 base_h = float(base_height_mm)
 if not (math.isfinite(min_z) and math.isfinite(base_r) and math.isfinite(base_h)) or base_r < 0.0:
  raise ValueError('Ngưỡng kiểm tra khoảng sáng phải là số hữu hạn hợp lệ')
 if _dht_wc._IS_STD_SPHERICAL_WRIST:
  qT = np.empty((5, N), dtype=np.float64)
  deg2rad = math.pi / 180.0
  qT[0] = q_deg[:, 0] * deg2rad
  qT[1] = q_deg[:, 1] * deg2rad
  qT[2] = q_deg[:, 3] * deg2rad
  qT[3] = q_deg[:, 4] * deg2rad
  np.add(q_deg[:, 1], q_deg[:, 2], out=qT[4])
  qT[4] *= deg2rad
  C = np.cos(qT)
  S = np.sin(qT)
  c1, c2, c4, c5, c23 = C[0], C[1], C[2], C[3], C[4]
  s1, s2, s4, s5, s23 = S[0], S[1], S[2], S[3], S[4]
  a1, a2, d1, d4, d6 = _dht_wc._A1_VAL, _dht_wc._A2_VAL, _dht_wc._D1_VAL, _dht_wc._D4_VAL, _dht_wc._D6_VAL
  r2 = a1 + a2 * c2
  o2x = c1 * r2
  o2y = s1 * r2
  o2z = d1 + a2 * s2
  o4x = o2x + d4 * (c1 * s23)
  o4y = o2y + d4 * (s1 * s23)
  o4z = o2z - d4 * c23
  x30 = c1 * c23
  x31 = s1 * c23
  z5x = s5 * (c4 * x30 + s4 * s1) + c5 * (c1 * s23)
  z5y = s5 * (c4 * x31 - s4 * c1) + c5 * (s1 * s23)
  z5z = s5 * (c4 * s23) - c5 * c23
  o6x = o4x + d6 * z5x
  o6y = o4y + d6 * z5y
  o6z = o4z + d6 * z5z
 else:
  pts_all = _dht_wc.fk_all_joints_batch(np.radians(q_deg), return_transforms=False)
  o2x, o2y, o2z = pts_all[:, 2, 0], pts_all[:, 2, 1], pts_all[:, 2, 2]
  o4x, o4y, o4z = pts_all[:, 4, 0], pts_all[:, 4, 1], pts_all[:, 4, 2]
  o6x, o6y, o6z = pts_all[:, 6, 0], pts_all[:, 6, 1], pts_all[:, 6, 2]
 min_tcp_z = float(np.min(o6z))
 min_elbow_z = float(np.min(o2z))
 floor_viol = (o2z < min_z) | (o4z < min_z) | (o6z < min_z)
 in24, r2_24 = _seg_cyl_min_r2(o2x, o2y, o2z, o4x, o4y, o4z, base_h)
 in46, r2_46 = _seg_cyl_min_r2(o4x, o4y, o4z, o6x, o6y, o6z, base_h)
 base_r2 = base_r * base_r
 base_viol = (in24 & (r2_24 < base_r2)) | (in46 & (r2_46 < base_r2))
 any_below = in24 | in46
 if bool(np.any(any_below)):
  min_r2_all = 1e+30
  if bool(np.any(in24)):
   min_r2_all = min(min_r2_all, float(np.min(r2_24[in24])))
  if bool(np.any(in46)):
   min_r2_all = min(min_r2_all, float(np.min(r2_46[in46])))
  min_base_clr = math.sqrt(max(0.0, min_r2_all)) - base_r
 else:
  min_r2_wt = min(float(np.min(o4x * o4x + o4y * o4y)), float(np.min(o6x * o6x + o6y * o6y)))
  min_base_clr = math.sqrt(max(0.0, min_r2_wt)) - base_r
 viol_count = int(np.sum(floor_viol | base_viol))
 return {
  'ok': bool(viol_count == 0),
  'min_tcp_z_mm': min_tcp_z,
  'min_elbow_z_mm': min_elbow_z,
  'min_base_clearance_mm': min_base_clr,
  'violation_count': viol_count,
 }


def toppra_time_parameterize(q_deg, *, steps_per_degree=None, t_hold=2.20, max_motor_rps=None, max_motor_accel_rps2=None, gear_ratios=None, ref_inertia_kgm2=None, dt_s=0.01, pulses_per_rev=400.0, gravity_comp: bool = True):
 """Forward-backward TOPP-RA time parameterization bounded by NEMA 23 @ 45V speed-dependent torque, gravity reserve & Taylor arc integration."""
 q_arr = np.asarray(q_deg, dtype=np.float64)
 if q_arr.ndim != 2 or q_arr.shape[1] != 6 or len(q_arr) < 2:
  raise ValueError(f'q_deg phải có shape (M>=2, 6), nhận được {q_arr.shape}')
 dt_use = float(dt_s)
 if not math.isfinite(dt_use) or not 0.002 <= dt_use <= 0.06:
  raise ValueError(f'dt_s phải nằm trong [0.002, 0.06], nhận được {dt_s!r}')
 ratios = np.asarray(_TS_GEAR_RATIOS if gear_ratios is None else gear_ratios, dtype=np.float64).reshape(6)
 j_ref = np.asarray(_TS_JOINT_REF_INERTIA_KGM2 if ref_inertia_kgm2 is None else ref_inertia_kgm2, dtype=np.float64).reshape(6)
 tau_gb_lim = np.asarray(_TS_GEARBOX_TORQUE_LIMITS_NM, dtype=np.float64)
 safe_rps = np.asarray(_TS_SAFE_MOTOR_RPS_45V, dtype=np.float64)
 if max_motor_rps is not None:
  rps_cap = np.minimum(_axis_limits(max_motor_rps, 'max_motor_rps'), safe_rps)
 else:
  rps_cap = safe_rps
 safe_acc_rps2 = np.asarray(_TS_SAFE_MOTOR_ACCEL_RPS2_45V, dtype=np.float64)
 acc_rps2_cap = _axis_limits(max_motor_accel_rps2, 'max_motor_accel_rps2') if max_motor_accel_rps2 is not None else safe_acc_rps2
 rps_to_rad_s = (2.0 * math.pi) / ratios
 q_dot_max = rps_cap * rps_to_rad_s
 q_ddot_kin_max = acc_rps2_cap * rps_to_rad_s
 q_rad_in = np.radians(q_arr)
 ds_raw = np.linalg.norm(np.diff(q_rad_in, axis=0), axis=1)
 tot_arc = float(np.sum(ds_raw))
 if tot_arc <= 1e-12:
  t_z = np.array([0.0, dt_use], dtype=np.float64)
  q_z = np.vstack([q_arr[:1], q_arr[-1:]])
  return {'t': t_z, 'q_deg': q_z, 'duration_s': dt_use, 's': np.array([0.0, 0.0]), 'sd': np.zeros(2), 'motor_rps': np.zeros((2, 6)), 'torque_avail_nm': np.full((2, 6), float(nema23_torque_avail_45v(0.0, t_hold=t_hold))), 'joint_torque_avail_nm': np.minimum(float(nema23_torque_avail_45v(0.0, t_hold=t_hold)) * ratios[None, :], tau_gb_lim[None, :]), 'gravity_torque_nm': np.zeros((2, 6)), 'gravity_comp': bool(gravity_comp), 'dt_s': dt_use}
 s_in = np.empty(len(q_arr), dtype=np.float64)
 s_in[0] = 0.0
 np.cumsum(np.maximum(ds_raw, 1e-09), out=s_in[1:])
 if len(s_in) < 64:
  s_grid = np.linspace(0.0, s_in[-1], 64, dtype=np.float64)
  q_work = np.column_stack([np.interp(s_grid, s_in, q_rad_in[:, j]) for j in range(6)])
 else:
  s_grid = s_in
  q_work = q_rad_in
 K = len(s_grid)
 ds = np.maximum(np.diff(s_grid), 1e-09)
 qp = np.gradient(q_work, s_grid, axis=0, edge_order=2 if K >= 3 else 1)
 qpp = np.gradient(qp, s_grid, axis=0, edge_order=2 if K >= 3 else 1)
 tau_grav = (
  compute_gravity_torque_nm_batch(np.degrees(q_work), payload_mass_kg=0.50, g_m_s2=9.80665)
  if bool(gravity_comp)
  else np.zeros((K, 6), dtype=np.float64)
 )
 tau_max_axis = np.minimum(0.75 * float(t_hold) * ratios, tau_gb_lim)
 inv_tau_max_axis = 1.0 / np.maximum(tau_max_axis, 1e-09)
 inv_j = 1.0 / np.maximum(j_ref, 1e-09)
 ratios_2pi = ratios / (2.0 * math.pi)
 dq_seg = np.diff(q_work, axis=0)
 qp_seg = dq_seg / ds[:, None]
 hi_x = np.min((q_dot_max[None, :] / np.maximum(np.abs(qp), 1e-12)) ** 2, axis=1)
 cusp_mid = np.zeros(max(K - 2, 0), dtype=bool)
 if K > 2:
  prod_seg = dq_seg[:-1] * dq_seg[1:]
  n_seg_q = np.maximum(np.linalg.norm(dq_seg, axis=1), 1e-12)
  cos_6d = np.sum(prod_seg, axis=1) / (n_seg_q[:-1] * n_seg_q[1:])
  cusp_mid = (np.sum(prod_seg, axis=1) <= 0.0) | (cos_6d < 0.25)
  ds_mid = np.maximum(0.5 * (ds[:-1] + ds[1:]), 1e-09)
  qpp_disc = (qp_seg[1:] - qp_seg[:-1]) / ds_mid[:, None]
  abs_qpp_disc = np.abs(qpp_disc)
  xv_disc = np.min(np.where(abs_qpp_disc > 1e-09, q_ddot_kin_max[None, :] / np.maximum(abs_qpp_disc, 1e-12), np.inf), axis=1)
  hi_x[1:-1] = np.where(cusp_mid, 0.0, np.minimum(hi_x[1:-1], xv_disc))
 hi_x[0] = 0.0
 hi_x[-1] = 0.0
 lo_x = np.zeros(K, dtype=np.float64)
 active_mask = np.abs(qp) > 1e-09
 denom_safe = np.where(active_mask, qp, 1.0)
 qp_pos = qp > 0.0
 for _ in range(20):
  mid_x = 0.5 * (lo_x + hi_x)
  sd_m = np.sqrt(np.maximum(mid_x, 0.0))
  motor_rps_m = (qp * sd_m[:, None]) * ratios_2pi[None, :]
  tau_m = nema23_torque_avail_45v(motor_rps_m, t_hold=t_hold)
  tau_j = np.minimum(tau_m * ratios[None, :], tau_gb_lim[None, :])
  if gravity_comp:
   tau_avail = np.maximum(0.25 * tau_max_axis[None, :], tau_j - np.abs(tau_grav))
   g_ratio = np.minimum(1.0, tau_avail * inv_tau_max_axis[None, :])
   a_lim_m = np.minimum(q_ddot_kin_max[None, :] * g_ratio, tau_avail * inv_j[None, :])
   lo_a = -a_lim_m
   hi_a = a_lim_m
  else:
   lo_a = np.maximum(-q_ddot_kin_max[None, :], -tau_j * inv_j[None, :])
   hi_a = np.minimum(q_ddot_kin_max[None, :], tau_j * inv_j[None, :])
  qpp_x = qpp * mid_x[:, None]
  static_ok = np.all(active_mask | ((qpp_x >= lo_a) & (qpp_x <= hi_a)), axis=1)
  a0 = (lo_a - qpp_x) / denom_safe
  a1 = (hi_a - qpp_x) / denom_safe
  lo_j = np.where(qp_pos, a0, a1)
  hi_j = np.where(qp_pos, a1, a0)
  u_lo_m = np.max(np.where(active_mask, lo_j, -1e+12), axis=1)
  u_hi_m = np.min(np.where(active_mask, hi_j, 1e+12), axis=1)
  ok_m = static_ok & (u_lo_m <= u_hi_m)
  lo_x = np.where(ok_m, mid_x, lo_x)
  hi_x = np.where(ok_m, hi_x, mid_x)
 x_mvc = np.maximum(0.0, lo_x)
 if K > 2:
  x_mvc[1:-1][cusp_mid] = 0.0
 x_mvc[0] = 0.0
 x_mvc[-1] = 0.0
 qp_peak_ax = np.max(np.abs(qp), axis=0)
 active_ax_m = qp_peak_ax > 1e-06
 if gravity_comp:
  g_ratio_nodes = np.minimum(1.0, np.maximum(0.25 * tau_max_axis[None, :], tau_max_axis[None, :] - np.abs(tau_grav)) * inv_tau_max_axis[None, :])
  q_ddot_eff_min = np.min(q_ddot_kin_max[None, :] * g_ratio_nodes, axis=0)
  a_path_max = float(np.min(q_ddot_eff_min[active_ax_m] / qp_peak_ax[active_ax_m])) if np.any(active_ax_m) else float(np.min(q_ddot_eff_min))
 else:
  g_ratio_nodes = np.ones((K, 6), dtype=np.float64)
  a_path_max = float(np.min(q_ddot_kin_max[active_ax_m] / qp_peak_ax[active_ax_m])) if np.any(active_ax_m) else float(np.min(q_ddot_kin_max))
 t_jerk_ramp = max(2.0 * dt_use, 0.030)
 j_path_max = max(a_path_max / t_jerk_ramp, 1e-03)
 zero_nodes = np.where(x_mvc <= 1e-12)[0]
 if len(zero_nodes) > 0:
  pos_z = np.searchsorted(s_grid[zero_nodes], s_grid)
  d_left = np.abs(s_grid - s_grid[zero_nodes[np.clip(pos_z - 1, 0, len(zero_nodes) - 1)]])
  d_right = np.abs(s_grid[zero_nodes[np.clip(pos_z, 0, len(zero_nodes) - 1)]] - s_grid)
  d_edge = np.minimum(d_left, d_right)
  x_jerk_cap = ((4.5 * j_path_max) ** (2.0 / 3.0)) * (d_edge ** (4.0 / 3.0))
  x_mvc = np.minimum(x_mvc, x_jerk_cap)
 tq_base = 0.75 * float(t_hold)
 _ratios_l = ratios.tolist()
 _ratios_2pi_l = ratios_2pi.tolist()
 _tau_gb_l = tau_gb_lim.tolist()
 _inv_j_l = inv_j.tolist()
 _q_ddot_m_l = q_ddot_kin_max.tolist()
 qp_rows = qp.tolist()
 qpp_rows = qpp.tolist()
 _tau_max_l = tau_max_axis.tolist()
 _inv_tau_max_l = inv_tau_max_axis.tolist()
 _grav_abs_rows = np.abs(tau_grav).tolist()
 _use_g_comp = bool(gravity_comp)
 x_mvc_l = x_mvc.tolist()
 ds_l = ds.tolist()
 def _u_bounds_fast(k_idx, x_val):
  sd_val = math.sqrt(x_val) if x_val > 0.0 else 0.0
  qp_k = qp_rows[k_idx]
  qpp_k = qpp_rows[k_idx]
  tg_abs_k = _grav_abs_rows[k_idx]
  u_lo = -1e+12
  u_hi = 1e+12
  for j in range(6):
   qp_j = qp_k[j]
   qpp_j = qpp_k[j]
   rpm_j = abs(qp_j * sd_val * _ratios_2pi_l[j]) * 60.0
   if rpm_j <= 320.0:
    tau_m_j = tq_base
   else:
    f_j = 1.0 - ((rpm_j - 320.0) / 460.0) ** 1.35
    tau_m_j = tq_base * f_j if f_j > 0.0 else 0.0
   tau_j = tau_m_j * _ratios_l[j]
   if tau_j > _tau_gb_l[j]:
    tau_j = _tau_gb_l[j]
   inv_jj = _inv_j_l[j]
   qm_j = _q_ddot_m_l[j]
   if _use_g_comp:
    tau_min_j = 0.25 * _tau_max_l[j]
    tau_av_j = tau_j - tg_abs_k[j]
    if tau_av_j < tau_min_j:
     tau_av_j = tau_min_j
    g_sc_j = tau_av_j * _inv_tau_max_l[j]
    if g_sc_j > 1.0:
     g_sc_j = 1.0
    a_dyn_j = tau_av_j * inv_jj
    a_kin_j = qm_j * g_sc_j
    h_j = a_kin_j if a_kin_j < a_dyn_j else a_dyn_j
    l_j = -h_j
   else:
    a_dyn_j = tau_j * inv_jj
    h_j = qm_j if qm_j < a_dyn_j else a_dyn_j
    l_j = -h_j
   if qp_j > 1e-09:
    a0 = (l_j - qpp_j * x_val) / qp_j
    a1 = (h_j - qpp_j * x_val) / qp_j
    if a0 > u_lo:
     u_lo = a0
    if a1 < u_hi:
     u_hi = a1
   elif qp_j < -1e-09:
    a1 = (l_j - qpp_j * x_val) / qp_j
    a0 = (h_j - qpp_j * x_val) / qp_j
    if a0 > u_lo:
     u_lo = a0
    if a1 < u_hi:
     u_hi = a1
   elif qpp_j * x_val < l_j or qpp_j * x_val > h_j:
    return (0.0, -1.0)
  return (u_lo, u_hi)
 def _feasible_x_at(k_idx, x_cand):
  xc = x_cand if x_cand < x_mvc_l[k_idx] else x_mvc_l[k_idx]
  ulo_c, uhi_c = _u_bounds_fast(k_idx, xc)
  if ulo_c <= uhi_c:
   return (xc, ulo_c, uhi_c)
  lo_f, hi_f = (0.0, xc)
  best_res = (0.0, *_u_bounds_fast(k_idx, 0.0))
  for _ in range(16):
   mid_f = 0.5 * (lo_f + hi_f)
   ul_f, uh_f = _u_bounds_fast(k_idx, mid_f)
   if ul_f <= uh_f:
    lo_f = mid_f
    best_res = (mid_f, ul_f, uh_f)
   else:
    hi_f = mid_f
  return best_res
 x_bwd_l = [0.0] * K
 for k in range(K - 2, -1, -1):
  xb, u_lo, _u_hi = _feasible_x_at(k + 1, x_bwd_l[k + 1])
  x_bwd_l[k + 1] = xb
  cand = xb - 2.0 * u_lo * ds_l[k]
  if cand < 0.0:
   cand = 0.0
  x_bwd_l[k] = x_mvc_l[k] if x_mvc_l[k] < cand else cand
 x_bwd_l[0] = 0.0
 x_fwd_l = [0.0] * K
 for k in range(K - 1):
  xf, _u_lo, u_hi = _feasible_x_at(k, x_fwd_l[k])
  x_fwd_l[k] = xf
  cand = xf + 2.0 * u_hi * ds_l[k]
  if cand < 0.0:
   cand = 0.0
  x_fwd_l[k + 1] = x_bwd_l[k + 1] if x_bwd_l[k + 1] < cand else cand
 x_fwd_l[-1] = 0.0
 x_fwd = np.asarray(x_fwd_l, dtype=np.float64)
 sd_knots = np.sqrt(np.maximum(x_fwd, 0.0))
 sd_pair = sd_knots[:-1] + sd_knots[1:]
 dt_knots = np.where(
  sd_pair > 1e-03,
  (2.0 * ds) / np.maximum(sd_pair, 1e-05),
  2.0 * np.sqrt(ds / max(float(a_path_max), 1.0)),
 )
 t_knots = np.empty(K, dtype=np.float64)
 t_knots[0] = 0.0
 np.cumsum(dt_knots, out=t_knots[1:])
 T_raw = max(float(t_knots[-1]), dt_use)
 n_steps_out = max(2, int(math.ceil(T_raw / dt_use)))
 T_grid = n_steps_out * dt_use
 try:
  from scipy.interpolate import PchipInterpolator
  _pchip_cls = PchipInterpolator
 except Exception:
  _pchip_cls = None
 for _pass in range(6):
  t_scaled = t_knots * (T_grid / max(float(t_knots[-1]), 1e-12))
  t_out = np.arange(n_steps_out + 1, dtype=np.float64) * dt_use
  if _pchip_cls is not None and K >= 4:
   s_out = np.clip(_pchip_cls(t_scaled, s_grid)(t_out), 0.0, s_grid[-1])
  else:
   s_out = np.interp(t_out, t_scaled, s_grid)
  s_out[0], s_out[-1] = (0.0, s_grid[-1])
  if _pchip_cls is not None:
   q_out_rad = _pchip_cls(s_grid, q_work, axis=0)(s_out)
  else:
   q_out_rad = np.column_stack([np.interp(s_out, s_grid, q_work[:, j]) for j in range(6)])
  q_out_rad[0], q_out_rad[-1] = (q_rad_in[0], q_rad_in[-1])
  v_step_rps = (np.diff(q_out_rad, axis=0) / dt_use) * (ratios[None, :] / (2.0 * math.pi))
  dv_all = np.vstack([v_step_rps[0:1], np.diff(v_step_rps, axis=0) if len(v_step_rps) > 1 else np.zeros((0, 6), dtype=np.float64), -v_step_rps[-1:]])
  a_step_rps2 = dv_all / dt_use
  q_dot_out = np.gradient(q_out_rad, t_out, axis=0, edge_order=2 if len(t_out) >= 3 else 1)
  m_rps_prof = q_dot_out * (ratios[None, :] / (2.0 * math.pi))
  m_acc_prof = np.gradient(m_rps_prof, t_out, axis=0, edge_order=2 if len(t_out) >= 3 else 1)
  max_v_r = max(float(np.max(np.abs(v_step_rps) / rps_cap[None, :])), float(np.max(np.abs(m_rps_prof) / rps_cap[None, :])))
  if gravity_comp:
   g_sc_out = np.column_stack([np.interp(s_out, s_grid, g_ratio_nodes[:, j]) for j in range(6)])
   acc_eff_step = acc_rps2_cap[None, :] * (0.5 * (g_sc_out[:-1] + g_sc_out[1:]))
   acc_eff_all = acc_rps2_cap[None, :] * g_sc_out
   acc_eff_dv = np.empty_like(acc_eff_all)
   acc_eff_dv[0] = acc_eff_step[0]
   if len(acc_eff_step) > 1:
    acc_eff_dv[1:-1] = np.minimum(acc_eff_step[:-1], acc_eff_step[1:])
   acc_eff_dv[-1] = acc_eff_step[-1]
   max_a_r = max(float(np.max(np.abs(a_step_rps2) / acc_eff_dv)), float(np.max(np.abs(m_acc_prof) / acc_eff_all)))
  else:
   max_a_r = max(float(np.max(np.abs(a_step_rps2) / acc_rps2_cap[None, :])), float(np.max(np.abs(m_acc_prof) / acc_rps2_cap[None, :])))
  if max_v_r <= 0.995 and max_a_r <= 0.995:
   break
  alpha = max(1.02, max_v_r / 0.95, math.sqrt(max(1.0, max_a_r) / 0.95))
  n_new = max(n_steps_out + 1, int(math.ceil((T_grid * alpha) / dt_use)))
  if n_new > 200000:
   break
  n_steps_out = n_new
  T_grid = n_steps_out * dt_use
 q_out_deg = np.degrees(q_out_rad)
 q_out_deg[0], q_out_deg[-1] = (q_arr[0], q_arr[-1])
 sd_out = np.interp(s_out, s_grid, sd_knots) * (T_raw / T_grid)
 tau_raw_prof = nema23_torque_avail_45v(m_rps_prof, t_hold=t_hold)
 tau_grav_out = np.column_stack([np.interp(s_out, s_grid, tau_grav[:, j]) for j in range(6)])
 if gravity_comp:
  tau_m_floor = 0.25 * tq_base
  tau_prof = np.maximum(tau_m_floor, tau_raw_prof - np.abs(tau_grav_out) / ratios[None, :])
  joint_tau_avail = np.maximum(0.25 * tau_max_axis[None, :], np.minimum(tau_raw_prof * ratios[None, :], tau_gb_lim[None, :]) - np.abs(tau_grav_out))
 else:
  tau_prof = tau_raw_prof
  joint_tau_avail = np.minimum(tau_raw_prof * ratios[None, :], tau_gb_lim[None, :])
 return {
  't': t_out,
  'q_deg': q_out_deg,
  'duration_s': float(t_out[-1]),
  's': s_out,
  'sd': sd_out,
  'motor_rps': m_rps_prof,
  'torque_avail_nm': tau_prof,
  'joint_torque_avail_nm': joint_tau_avail,
  'gravity_torque_nm': tau_grav_out,
  'gravity_comp': bool(gravity_comp),
  'dt_s': dt_use,
 }
class PvtSegment(tuple):
 """6-DOF PVT segment tuple (dt_slots, dp_6, v0_6, v1_6) carrying velocity quantization scale metadata."""
 __slots__ = ()
 _vel_scale = _TS_PVT_VEL_SCALE
_PVT_SEG_CLASSES = {_TS_PVT_VEL_SCALE: PvtSegment}
def _pvt_segment_class(vscale):
 key = round(float(vscale), 12)
 cls = _PVT_SEG_CLASSES.get(key)
 if cls is None:
  cls = type('PvtSegmentCustom', (PvtSegment,), {'__slots__': (), '_vel_scale': float(vscale)})
  _PVT_SEG_CLASSES[key] = cls
 return cls
def _solve_tridiagonal_6ch(tri_a, tri_b, tri_c, tri_rhs):
 """Giải hệ ba đường chéo O(N) cho 6 trục độc lập (banded LAPACK khi N>=129, Thomas vô hướng khi nhỏ)."""
 n_nodes = len(tri_rhs)
 if n_nodes >= 129:
  from scipy.linalg import solve_banded
  ab = np.zeros((3, 6 * n_nodes), dtype=np.float64)
  ab[0, 1:] = tri_c.T.reshape(-1)[:-1]
  ab[1, :] = tri_b.T.reshape(-1)
  ab[2, :-1] = tri_a.T.reshape(-1)[1:]
  b_flat = tri_rhs.T.reshape(-1).copy()
  sol = solve_banded((1, 1), ab, b_flat, overwrite_ab=True, overwrite_b=True, check_finite=False)
  return sol.reshape(6, n_nodes).T.copy()
 a_l = tri_a.T.tolist()
 b_l = tri_b.T.tolist()
 c_l = tri_c.T.tolist()
 d_l = tri_rhs.T.tolist()
 cp = [0.0] * n_nodes
 dp = [0.0] * n_nodes
 out_cols = []
 for ch in range(6):
  aa, bb, cc, dd = (a_l[ch], b_l[ch], c_l[ch], d_l[ch])
  b0 = bb[0]
  cp[0] = cc[0] / b0
  dp[0] = dd[0] / b0
  for k in range(1, n_nodes):
   den = bb[k] - aa[k] * cp[k - 1]
   if k < n_nodes - 1:
    cp[k] = cc[k] / den
   dp[k] = (dd[k] - aa[k] * dp[k - 1]) / den
  sol_c = [0.0] * n_nodes
  sol_c[-1] = dp[-1]
  for k in range(n_nodes - 2, -1, -1):
   sol_c[k] = dp[k] - cp[k] * sol_c[k + 1]
  out_cols.append(sol_c)
 return np.asarray(out_cols, dtype=np.float64).T.copy()


def _compute_pvt_arrays(points, steps_per_degree, *, max_rate=_TS_PVT_MAX_STEP_HZ, slot_us=_TS_PVT_SLOT_US, vel_scale=_TS_PVT_VEL_SCALE, rest_endpoints=True):
 """Chuẩn hóa mảng NumPy PVT (dt_slots, dp, v0_raw, v1_raw) dùng chung cho to_pvt_segments & encode_pvt_stream."""
 pts = np.asarray(points, dtype=np.float64)
 if pts.ndim != 2 or pts.shape[1] != 7 or len(pts) < 2 or not np.all(np.isfinite(pts)):
  raise ValueError('points phải có shape (N>=2, 7) chứa giá trị hữu hạn')
 scales = np.asarray(steps_per_degree, dtype=np.float64).reshape(6)
 if not np.all(np.isfinite(scales)) or np.any(scales <= 0.0):
  raise ValueError('steps_per_degree phải dương và hữu hạn cho cả 6 trục')
 t_col = pts[:, 0]
 dt_s = np.diff(t_col)
 if np.any(dt_s <= 0.0):
  raise ValueError('Thời gian points[:, 0] phải tăng nghiêm ngặt')
 dt_us = np.rint(dt_s * 1000000.0)
 if np.any(dt_us < 2000.0) or np.any(dt_us > 60000.0):
  raise ValueError('Chu kỳ mỗi đoạn PVT phải nằm trong 2..60 ms')
 sl_us = float(slot_us)
 dt_slots = np.rint((dt_s * 1000000.0) / sl_us).astype(np.int64)
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP PVT')
 eff_lim = np.minimum(rate_limits, _TS_PVT_MAX_STEP_HZ)
 q_deg = pts[:, 1:7]
 q_min_do_arr, q_max_do_arr, q_min_tol_arr, q_max_tol_arr = _get_q_limit_arrays()
 if np.any(q_deg < q_min_tol_arr[None, :]) or np.any(q_deg > q_max_tol_arr[None, :]):
  raise ValueError('Góc khớp vượt giới hạn hành trình cơ khí [Q_MIN_DO, Q_MAX_DO]')
 cont_steps = np.clip(q_deg, q_min_do_arr[None, :], q_max_do_arr[None, :]) * scales[None, :]
 targets_f = np.rint(cont_steps)
 if np.any(targets_f < -2147483648.0) or np.any(targets_f > 2147483647.0):
  raise ValueError('Mục tiêu STEP vượt phạm vi số nguyên int32 [-2147483648, 2147483647]')
 targets_int = targets_f.astype(np.int64)
 dp = np.diff(targets_int, axis=0)
 inv_slot_s = 1000000.0 / sl_us
 slot_hz_exact = int(round(inv_slot_s)) if abs(inv_slot_s - round(inv_slot_s)) <= 1e-06 else inv_slot_s
 dp_slot_rates = (np.abs(dp).astype(np.float64) * slot_hz_exact) / np.maximum(dt_slots, 1)[:, None]
 bad_rate = (np.abs(dp) * slot_hz_exact > eff_lim[None, :] * dt_slots[:, None] + 1e-06) | ((np.abs(dp) / dt_s[:, None]) > rate_limits[None, :] + 1.0)
 if np.any(bad_rate):
  idx_v, ax_v = np.where(bad_rate)
  k_v, a_v = (int(idx_v[0]), int(ax_v[0]))
  raise MotionLimitError('rate', a_v + 1, float(t_col[k_v + 1]), float(dp_slot_rates[k_v, a_v]), float(eff_lim[a_v]))
 dp_f = dp.astype(np.float64)
 h_seg = np.maximum(dt_slots, 1).astype(np.float64) * (sl_us * 1e-06)
 v_avg_seg = dp_f / h_seg[:, None]
 n_seg = len(dp)
 inv_h = 1.0 / h_seg[:, None]
 tri_a = np.zeros((n_seg + 1, 6), dtype=np.float64)
 tri_b = np.ones((n_seg + 1, 6), dtype=np.float64)
 tri_c = np.zeros((n_seg + 1, 6), dtype=np.float64)
 tri_rhs = np.zeros((n_seg + 1, 6), dtype=np.float64)
 if rest_endpoints:
  if n_seg >= 3:
   clamp_axis = np.ones(6, dtype=bool)
  elif n_seg == 2:
   clamp_axis = np.abs(v_avg_seg[0] - v_avg_seg[1]) > 1e-06 * np.maximum(np.maximum(np.abs(v_avg_seg[0]), np.abs(v_avg_seg[1])), 1.0)
  else:
   clamp_axis = np.zeros(6, dtype=bool)
 else:
  clamp_axis = np.zeros(6, dtype=bool)
 nz_b0 = (dp[0] != 0) & (~clamp_axis)
 tri_b[0] = np.where(nz_b0, 2.0, 1.0)
 tri_c[0] = np.where(nz_b0, 1.0, 0.0)
 tri_rhs[0] = np.where(nz_b0, 3.0 * v_avg_seg[0], 0.0)
 nz_b1 = (dp[-1] != 0) & (~clamp_axis)
 tri_a[n_seg] = np.where(nz_b1, 1.0, 0.0)
 tri_b[n_seg] = np.where(nz_b1, 2.0, 1.0)
 tri_rhs[n_seg] = np.where(nz_b1, 3.0 * v_avg_seg[-1], 0.0)
 same_dir_mid = ((dp[:-1] * dp[1:]) > 0) if n_seg >= 2 else None
 if n_seg >= 2:
  w0 = inv_h[:-1]
  w1 = inv_h[1:]
  tri_a[1:n_seg] = np.where(same_dir_mid, w0, 0.0)
  tri_b[1:n_seg] = np.where(same_dir_mid, 2.0 * (w0 + w1), 1.0)
  tri_c[1:n_seg] = np.where(same_dir_mid, w1, 0.0)
  tri_rhs[1:n_seg] = np.where(same_dir_mid, 3.0 * (w0 * v_avg_seg[:-1] + w1 * v_avg_seg[1:]), 0.0)
 vel_steps_s = _solve_tridiagonal_6ch(tri_a, tri_b, tri_c, tri_rhs)
 nz_seg = dp != 0
 safe_vavg = np.where(nz_seg, v_avg_seg, 1.0)
 def _clamp_nodes_fc(v_in):
  v_out = v_in.copy()
  clamped_mid = np.zeros((max(0, n_seg - 1), 6), dtype=bool)
  if n_seg >= 2:
   sig_mid = (v_out[1:-1] * dp[:-1]) > 0.0
   clamped_mid |= same_dir_mid & (~sig_mid)
   v_out[1:-1] = np.where(same_dir_mid & sig_mid, v_out[1:-1], 0.0)
  if rest_endpoints:
   v_out[0] = 0.0
   v_out[-1] = 0.0
  else:
   v_out[0] = np.where((dp[0] == 0) | (v_out[0] * dp[0] <= 0.0), 0.0, np.sign(v_avg_seg[0]) * np.minimum(np.abs(v_out[0]), 2.95 * np.abs(v_avg_seg[0])))
   v_out[-1] = np.where((dp[-1] == 0) | (v_out[-1] * dp[-1] <= 0.0), 0.0, np.sign(v_avg_seg[-1]) * np.minimum(np.abs(v_out[-1]), 2.95 * np.abs(v_avg_seg[-1])))
  if n_seg >= 2:
   clamped_mid |= np.abs(v_out[1:-1]) > eff_lim[None, :]
  v_out = np.clip(v_out, -eff_lim[None, :], eff_lim[None, :])
  alpha_fc = np.where(nz_seg, v_out[:-1] / safe_vavg, 0.0)
  beta_fc = np.where(nz_seg, v_out[1:] / safe_vavg, 0.0)
  c2_fc = 3.0 - 2.0 * alpha_fc - beta_fc
  c3_fc = alpha_fc + beta_fc - 2.0
  has_c3_fc = nz_seg & (np.abs(c3_fc) > 1e-09)
  safe_c3_fc = np.where(has_c3_fc, c3_fc, 1.0)
  u_fc = np.where(has_c3_fc, -c2_fc / (3.0 * safe_c3_fc), -1.0)
  in_fc = has_c3_fc & (u_fc > 1e-09) & (u_fc < 1.0 - 1e-09)
  v_ext_fc = np.where(in_fc, alpha_fc - (c2_fc * c2_fc) / (3.0 * safe_c3_fc), 1.0)
  rev_fc = in_fc & (v_ext_fc < 0.0)
  if np.any(rev_fc):
   rad_fc = np.hypot(alpha_fc, beta_fc)
   tau_fc = np.where(rev_fc & (rad_fc > 2.98), 2.98 / np.maximum(rad_fc, 1e-12), 1.0)
   node_scale = np.ones_like(v_out)
   node_scale[:-1] = np.minimum(node_scale[:-1], tau_fc)
   node_scale[1:] = np.minimum(node_scale[1:], tau_fc)
   if n_seg >= 2:
    clamped_mid |= node_scale[1:-1] < 1.0
   v_out *= node_scale
  return (v_out, clamped_mid)
 vel_steps_s, dirichlet_mid = _clamp_nodes_fc(vel_steps_s)
 if n_seg >= 2 and np.any(dirichlet_mid):
  tri_a[1:n_seg] = np.where(dirichlet_mid, 0.0, tri_a[1:n_seg])
  tri_b[1:n_seg] = np.where(dirichlet_mid, 1.0, tri_b[1:n_seg])
  tri_c[1:n_seg] = np.where(dirichlet_mid, 0.0, tri_c[1:n_seg])
  tri_rhs[1:n_seg] = np.where(dirichlet_mid, vel_steps_s[1:-1], tri_rhs[1:n_seg])
  vel_steps_s = _solve_tridiagonal_6ch(tri_a, tri_b, tri_c, tri_rhs)
  vel_steps_s, _ = _clamp_nodes_fc(vel_steps_s)
 vscale = float(vel_scale)
 if not math.isfinite(vscale) or vscale <= 0.0:
  raise ValueError(f'vel_scale phải dương hữu hạn, nhận được {vel_scale!r}')
 v0_seg = np.where(vel_steps_s[:-1] * dp > 0.0, vel_steps_s[:-1], 0.0)
 v1_seg = np.where(vel_steps_s[1:] * dp > 0.0, vel_steps_s[1:], 0.0)
 zero_dp_mask = (dp == 0)
 if np.any(zero_dp_mask):
  v0_seg[zero_dp_mask] = 0.0
  v1_seg[zero_dp_mask] = 0.0
 del0 = v0_seg - v_avg_seg
 del1 = v1_seg - v_avg_seg
 c2_h = -2.0 * del0 - del1
 c3_h = del0 + del1
 safe_c3 = np.where(np.abs(c3_h) > 1e-09, c3_h, 1.0)
 u_star = np.where(np.abs(c3_h) > 1e-09, -c2_h / (3.0 * safe_c3), -1.0)
 in_interior = (u_star > 0.0) & (u_star < 1.0) & (np.abs(c3_h) > 1e-09)
 v_star = np.where(in_interior, v_avg_seg + del0 - (c2_h * c2_h) / (3.0 * safe_c3), v_avg_seg)
 lim_2d = eff_lim[None, :]
 excess_peak = in_interior & (np.abs(v_star) > lim_2d + 1e-09)
 rev_interior = in_interior & (((dp > 0) & (v_star < 0.0)) | ((dp < 0) & (v_star > 0.0)))
 need_shrink = excess_peak | rev_interior
 if np.any(need_shrink):
  dev_h = np.maximum(np.abs(v_star - v_avg_seg), 1e-09)
  gamma_h = np.ones_like(v_avg_seg)
  if np.any(excess_peak):
   slack_h = np.maximum(0.0, lim_2d - np.abs(v_avg_seg))
   gamma_h = np.where(excess_peak, np.minimum(gamma_h, np.clip((slack_h / dev_h) * 0.999, 0.0, 1.0)), gamma_h)
  if np.any(rev_interior):
   gamma_mono = np.clip((np.abs(v_avg_seg) / dev_h) * 0.98, 0.0, 1.0)
   gamma_h = np.where(rev_interior, np.minimum(gamma_h, gamma_mono), gamma_h)
  v0_seg = np.where(need_shrink, v_avg_seg + gamma_h * del0, v0_seg)
  v1_seg = np.where(need_shrink, v_avg_seg + gamma_h * del1, v1_seg)
  if np.any(zero_dp_mask):
   v0_seg[zero_dp_mask] = 0.0
   v1_seg[zero_dp_mask] = 0.0
 if abs(vscale - 1.0) <= 1e-09:
  cap_wire_hw = np.minimum(32000.0, np.floor(eff_lim * _TS_PVT_VEL_SCALE + 1e-09))[None, :]
  cap_raw_1 = np.floor(cap_wire_hw / _TS_PVT_VEL_SCALE + 1e-09)
  v0_raw = np.clip(np.rint(v0_seg), -cap_raw_1, cap_raw_1).astype(np.int64)
  v1_raw = np.clip(np.rint(v1_seg), -cap_raw_1, cap_raw_1).astype(np.int64)
  v0_wire = np.clip(np.rint(v0_raw * _TS_PVT_VEL_SCALE), -cap_wire_hw, cap_wire_hw).astype(np.int64)
  v1_wire = np.clip(np.rint(v1_raw * _TS_PVT_VEL_SCALE), -cap_wire_hw, cap_wire_hw).astype(np.int64)
  v0_chk = v0_wire.astype(np.float64) / _TS_PVT_VEL_SCALE
  v1_chk = v1_wire.astype(np.float64) / _TS_PVT_VEL_SCALE
  avg_fix_raw = np.clip(np.rint(v_avg_seg), -cap_raw_1, cap_raw_1).astype(np.int64)
 else:
  cap_wire = np.minimum(32000.0, np.floor(eff_lim * vscale + 1e-09))[None, :]
  cap_wire_lo = np.maximum(-32000.0, -cap_wire)
  v0_raw = np.clip(np.rint(v0_seg * vscale), cap_wire_lo, cap_wire).astype(np.int64)
  v1_raw = np.clip(np.rint(v1_seg * vscale), cap_wire_lo, cap_wire).astype(np.int64)
  v0_wire = v0_raw
  v1_wire = v1_raw
  v0_chk = v0_raw.astype(np.float64) / vscale
  v1_chk = v1_raw.astype(np.float64) / vscale
  avg_fix_raw = np.clip(np.rint(v_avg_seg * vscale), cap_wire_lo, cap_wire).astype(np.int64)
 dt_s_q = np.maximum(dt_slots, 1).astype(np.float64)[:, None] * (sl_us * 1e-06)
 v_avg_q = dp.astype(np.float64) / dt_s_q
 c2_q = 3.0 * v_avg_q - 2.0 * v0_chk - v1_chk
 c3_q = v0_chk + v1_chk - 2.0 * v_avg_q
 safe_c3_q = np.where(np.abs(c3_q) > 1e-09, c3_q, 1.0)
 u_q = np.where(np.abs(c3_q) > 1e-09, -c2_q / (3.0 * safe_c3_q), -1.0)
 in_q = (np.abs(c3_q) > 1e-09) & (u_q > 0.0) & (u_q < 1.0)
 v_ext_q = np.where(in_q, v0_chk - (c2_q * c2_q) / (3.0 * safe_c3_q), v_avg_q)
 bad_q = (
  ((dp == 0) & ((v0_wire != 0) | (v1_wire != 0)))
  | ((dp > 0) & ((v0_wire < 0) | (v1_wire < 0)))
  | ((dp < 0) & ((v0_wire > 0) | (v1_wire > 0)))
  | (np.abs(v0_chk) > lim_2d)
  | (np.abs(v1_chk) > lim_2d)
  | (np.abs(v_avg_q) > lim_2d)
  | (in_q & ((np.abs(v_ext_q) > lim_2d) | ((dp > 0) & (v_ext_q < -1e-06)) | ((dp < 0) & (v_ext_q > 1e-06))))
 )
 if np.any(bad_q):
  v0_raw = np.where(zero_dp_mask, 0, np.where(bad_q, avg_fix_raw, v0_raw))
  v1_raw = np.where(zero_dp_mask, 0, np.where(bad_q, avg_fix_raw, v1_raw))
 return (pts, dt_slots, dp, v0_raw, v1_raw, vscale)


class _PvtSegmentList(list):
 """List con cho chuỗi PvtSegment có sẵn cache mảng gốc C-contiguous (0-copy giữa to_pvt/coalesce/q46)."""
 __slots__ = ('_pvt_raw',)

 def __init__(self, items, raw_arrays=None):
  super().__init__(items)
  self._pvt_raw = raw_arrays

 def __setitem__(self, idx, val):
  self._pvt_raw = None
  return super().__setitem__(idx, val)

 def __delitem__(self, idx):
  self._pvt_raw = None
  return super().__delitem__(idx)

 def append(self, val):
  self._pvt_raw = None
  return super().append(val)

 def extend(self, vals):
  self._pvt_raw = None
  return super().extend(vals)

 def insert(self, idx, val):
  self._pvt_raw = None
  return super().insert(idx, val)

 def pop(self, idx=-1):
  self._pvt_raw = None
  return super().pop(idx)

 def clear(self):
  self._pvt_raw = None
  return super().clear()

 def reverse(self):
  self._pvt_raw = None
  return super().reverse()

 def sort(self, *args, **kwargs):
  self._pvt_raw = None
  return super().sort(*args, **kwargs)

 def __iadd__(self, other):
  self._pvt_raw = None
  return super().__iadd__(other)

 def __imul__(self, n):
  self._pvt_raw = None
  return super().__imul__(n)


def _pvt_arrays_to_segments(dt_slots, dp, v0_raw, v1_raw, vscale):
 from itertools import repeat as _repeat
 seg_cls = _pvt_segment_class(vscale)
 _zip = zip
 rows = _zip(dt_slots.tolist(), _zip(*dp.T.tolist()), _zip(*v0_raw.T.tolist()), _zip(*v1_raw.T.tolist()))
 raw_t = (
  np.ascontiguousarray(dt_slots, dtype=np.int64),
  np.ascontiguousarray(dp, dtype=np.int64),
  np.ascontiguousarray(v0_raw, dtype=np.int64),
  np.ascontiguousarray(v1_raw, dtype=np.int64),
  float(vscale),
 )
 return _PvtSegmentList(map(seg_cls.__new__, _repeat(seg_cls), rows), raw_t)


_COALESCE_DEFAULT_MAX_RATE_HZ = (200000.0, 200000.0, 200000.0, 50000.0, 50000.0, 50000.0)


def _fast_unpack_pvt_int_tuples(sl):
 """C-speed fromiter+itemgetter unpack for sequence of (int, 6-int, 6-int, 6-int) tuples."""
 from itertools import chain as _chain
 from operator import itemgetter as _itemgetter
 m = len(sl)
 dt_arr = np.fromiter(map(_itemgetter(0), sl), dtype=np.int64, count=m)
 dp_arr = np.fromiter(_chain.from_iterable(map(_itemgetter(1), sl)), dtype=np.int64, count=m * 6).reshape(m, 6)
 v0_mat = np.fromiter(_chain.from_iterable(map(_itemgetter(2), sl)), dtype=np.int64, count=m * 6).reshape(m, 6)
 v1_mat = np.fromiter(_chain.from_iterable(map(_itemgetter(3), sl)), dtype=np.int64, count=m * 6).reshape(m, 6)
 return dt_arr, dp_arr, v0_mat, v1_mat


def _extract_pvt_coalesce_inputs(pvt_segs, vel_scale, slot_us):
 """Chuẩn hóa đầu vào ndarray (M,19) / tuple PvtSegment / dict PVT thành các mảng tính toán thống nhất."""
 raw_p = getattr(pvt_segs, '_pvt_raw', None)
 if raw_p is not None and len(raw_p[0]) == len(pvt_segs):
  dt_arr, dp_arr, v0_raw_in, v1_raw_in, vs_raw = raw_p
  vs = float(vs_raw if vel_scale is None else vel_scale)
  inv_vs = 1.0 / vs
  v0_raw = np.clip(v0_raw_in, -32000, 32000)
  v1_raw = np.clip(v1_raw_in, -32000, 32000)
  return ('tuple', 0, vs, dt_arr, dp_arr, v0_raw * inv_vs, v1_raw * inv_vs, v0_raw, v1_raw)
 if isinstance(pvt_segs, np.ndarray) and pvt_segs.ndim == 2:
  arr = np.asarray(pvt_segs, dtype=np.float64)
  if arr.shape[1] < 19:
   raise ValueError(f'Mảng PVT phải có >= 19 cột, nhận được {arr.shape}')
  if len(arr) > 0 and not bool(np.all(np.isfinite(arr[:, :19]))):
   raise ValueError('Mảng PVT chứa giá trị NaN hoặc Inf')
  vs = float(_TS_PVT_VEL_SCALE if vel_scale is None else vel_scale)
  dt_arr = np.rint(arr[:, 0]).astype(np.int64)
  dp_arr = np.rint(arr[:, 1:7]).astype(np.int64)
  v0_phys = np.ascontiguousarray(arr[:, 7:13], dtype=np.float64)
  v1_phys = np.ascontiguousarray(arr[:, 13:19], dtype=np.float64)
  v0_raw = np.clip(np.rint(v0_phys * vs), -32000.0, 32000.0).astype(np.int64)
  v1_raw = np.clip(np.rint(v1_phys * vs), -32000.0, 32000.0).astype(np.int64)
  return ('ndarray', arr.shape[1], vs, dt_arr, dp_arr, v0_phys, v1_phys, v0_raw, v1_raw)
 sl = pvt_segs if isinstance(pvt_segs, (list, tuple)) else (list(pvt_segs) if pvt_segs is not None else [])
 m = len(sl)
 if m == 0:
  return ('list', 0, float(_TS_PVT_VEL_SCALE if vel_scale is None else vel_scale), np.zeros(0, dtype=np.int64), np.zeros((0, 6), dtype=np.int64), np.zeros((0, 6), dtype=np.float64), np.zeros((0, 6), dtype=np.float64), np.zeros((0, 6), dtype=np.int64), np.zeros((0, 6), dtype=np.int64))
 first = sl[0]
 if isinstance(first, dict):
  vs = float(_TS_PVT_VEL_SCALE if vel_scale is None else vel_scale)
  kind = 'dict'
 else:
  vs_attr = getattr(first, '_vel_scale', None)
  vs = float(vel_scale if vel_scale is not None else (vs_attr if vs_attr is not None and float(vs_attr) > 0.0 else _TS_PVT_VEL_SCALE))
  kind = 'tuple'
 inv_vs = 1.0 / vs
 sl_us = float(slot_us)
 if kind == 'dict':
  dt_arr = np.empty(m, dtype=np.int64)
  dp_arr = np.empty((m, 6), dtype=np.int64)
  v0_phys = np.empty((m, 6), dtype=np.float64)
  v1_phys = np.empty((m, 6), dtype=np.float64)
  v0_raw = np.empty((m, 6), dtype=np.int64)
  v1_raw = np.empty((m, 6), dtype=np.int64)
  for i, it in enumerate(sl):
   dt_v = it.get('dt_slots', it.get('slots'))
   if dt_v is None and 'dt_us' in it:
    dt_v = float(it['dt_us']) / sl_us
   dt_arr[i] = int(round(float(dt_v)))
   dp_arr[i] = [int(round(float(x))) for x in it['dp']]
   if 'v0' in it or 'v0_step_s' in it or 'v0_raw' not in it:
    v0s = np.asarray(it.get('v0', it.get('v0_step_s', (0.0,) * 6)), dtype=np.float64)
    v0_phys[i] = v0s
    v0_raw[i] = np.clip(np.rint(v0s * vs), -32000.0, 32000.0).astype(np.int64)
   else:
    v0r = np.asarray(it['v0_raw'], dtype=np.float64)
    v0_raw[i] = np.clip(np.rint(v0r), -32000.0, 32000.0).astype(np.int64)
    v0_phys[i] = v0_raw[i] * inv_vs
   if 'v1' in it or 'v1_step_s' in it or 'v1_raw' not in it:
    v1s = np.asarray(it.get('v1', it.get('v1_step_s', (0.0,) * 6)), dtype=np.float64)
    v1_phys[i] = v1s
    v1_raw[i] = np.clip(np.rint(v1s * vs), -32000.0, 32000.0).astype(np.int64)
   else:
    v1r = np.asarray(it['v1_raw'], dtype=np.float64)
    v1_raw[i] = np.clip(np.rint(v1r), -32000.0, 32000.0).astype(np.int64)
    v1_phys[i] = v1_raw[i] * inv_vs
 elif isinstance(first, tuple) and len(first) == 4:
  if hasattr(first, '_vel_scale') or (type(first[0]) is int and type(first[1][0]) is int and type(first[2][0]) is int and type(first[3][0]) is int):
   dt_arr, dp_arr, v0_raw, v1_raw = _fast_unpack_pvt_int_tuples(sl)
   np.clip(v0_raw, -32000, 32000, out=v0_raw)
   np.clip(v1_raw, -32000, 32000, out=v1_raw)
   v0_phys = v0_raw * inv_vs
   v1_phys = v1_raw * inv_vs
  else:
   dt_c, dp_c, v0_c, v1_c = zip(*sl)
   dt_arr = np.rint(np.asarray(dt_c, dtype=np.float64)).astype(np.int64)
   dp_arr = np.rint(np.asarray(dp_c, dtype=np.float64)).astype(np.int64)
   v0r_mat = np.asarray(v0_c, dtype=np.float64)
   v1r_mat = np.asarray(v1_c, dtype=np.float64)
   v0_raw = np.clip(np.rint(v0r_mat), -32000.0, 32000.0).astype(np.int64)
   v1_raw = np.clip(np.rint(v1r_mat), -32000.0, 32000.0).astype(np.int64)
   v0_phys = v0r_mat * inv_vs
   v1_phys = v1r_mat * inv_vs
 else:
  dt_arr = np.empty(m, dtype=np.int64)
  dp_arr = np.empty((m, 6), dtype=np.int64)
  v0_phys = np.empty((m, 6), dtype=np.float64)
  v1_phys = np.empty((m, 6), dtype=np.float64)
  v0_raw = np.empty((m, 6), dtype=np.int64)
  v1_raw = np.empty((m, 6), dtype=np.int64)
  for i, it in enumerate(sl):
   dt_arr[i] = int(round(float(it[0])))
   dp_arr[i] = [int(round(float(x))) for x in it[1]]
   v0r = np.asarray(it[2], dtype=np.float64)
   v1r = np.asarray(it[3], dtype=np.float64)
   v0_raw[i] = np.clip(np.rint(v0r), -32000.0, 32000.0).astype(np.int64)
   v1_raw[i] = np.clip(np.rint(v1r), -32000.0, 32000.0).astype(np.int64)
   v0_phys[i] = v0r * inv_vs
   v1_phys[i] = v1r * inv_vs
 return (kind, 0, vs, dt_arr, dp_arr, v0_phys, v1_phys, v0_raw, v1_raw)


def coalesce_collinear_pvt_segments(
 pvt_segs,
 *,
 max_merged_slots: int = 16000,
 pos_tol_steps: float = 0.35,
 vel_tol_step_s: float = 12.0,
 max_rate=None,
 slot_us: float = _TS_PVT_SLOT_US,
 vel_scale=None,
):
 """Gom các đoạn PVT thẳng/đều/dừng liên tiếp giữ sai số Hermite < pos_tol_steps, pvt_hermite_peak_ok & 0 drift."""
 cap_slots = int(max_merged_slots)
 if cap_slots < 800 or cap_slots > 24000:
  raise ValueError(f'max_merged_slots phải nằm trong [800, 24000], nhận được {max_merged_slots!r}')
 pos_tol = float(pos_tol_steps)
 vel_tol = float(vel_tol_step_s)
 if not math.isfinite(pos_tol) or pos_tol < 0.0 or not math.isfinite(vel_tol) or vel_tol < 0.0:
  raise ValueError('pos_tol_steps và vel_tol_step_s phải hữu hạn và >= 0')
 slot_s = float(slot_us) * 1e-06
 rate_lim = _axis_limits(_COALESCE_DEFAULT_MAX_RATE_HZ if max_rate is None else max_rate, 'Giới hạn tốc độ STEP PVT')
 kind, extra_cols, vs, dt_arr, dp_arr, v0_phys, v1_phys, v0_raw, v1_raw = _extract_pvt_coalesce_inputs(
  pvt_segs, vel_scale, slot_us,
 )
 m = len(dt_arr)
 if m <= 1:
  if kind == 'ndarray':
   return np.asarray(pvt_segs, dtype=np.float64).copy()
  if kind == 'dict':
   return [dict(it) for it in (pvt_segs or [])]
  return _pvt_arrays_to_segments(dt_arr, dp_arr, v0_raw, v1_raw, vs) if m else []
 if kind == 'tuple':
  v0_chk = v0_phys
  v1_chk = v1_phys
 else:
  inv_vs = 1.0 / vs
  v0_chk = v0_raw.astype(np.float64) * inv_vs
  v1_chk = v1_raw.astype(np.float64) * inv_vs
 is_dwell = np.all((dp_arr == 0) & (v0_raw == 0) & (v1_raw == 0), axis=1)
 dp_sign_ok = np.all(((dp_arr == 0) & (v0_raw == 0) & (v1_raw == 0)) | ((dp_arr > 0) & (v0_raw >= 0)) | ((dp_arr < 0) & (v0_raw <= 0)), axis=1)
 err_tol_fast = min(0.05, 0.45 * pos_tol) if pos_tol > 0.0 else 0.0
 dt_s_1d = np.maximum(dt_arr[:, None].astype(np.float64) * slot_s, 1e-12)
 va_1d = dp_arr.astype(np.float64) / dt_s_1d
 v_mid_1d = 1.5 * va_1d - 0.5 * v0_chk
 vt_eff = np.maximum(vel_tol, 0.5 / dt_s_1d) if vel_tol >= 12.0 - 1e-09 else vel_tol
 is_const_vel = (
  (~is_dwell)
  & dp_sign_ok
  & np.all(v0_raw == v1_raw, axis=1)
  & np.all(np.abs(v0_chk) <= rate_lim[None, :], axis=1)
  & np.all(np.abs(va_1d) <= rate_lim[None, :], axis=1)
  & np.all(np.abs(v_mid_1d) <= rate_lim[None, :], axis=1)
  & np.all((dp_arr == 0) | ((dp_arr > 0) & (v_mid_1d >= -1e-06)) | ((dp_arr < 0) & (v_mid_1d <= 1e-06)), axis=1)
  & np.all(np.abs(v_mid_1d - v0_chk) < vt_eff, axis=1)
  & (np.max(np.abs(dp_arr - v0_chk * dt_s_1d), axis=1) < err_tol_fast)
 )
 can_fast_merge = (is_dwell[:-1] & is_dwell[1:]) | (
  is_const_vel[:-1] & is_const_vel[1:] & np.all(v1_raw[:-1] == v0_raw[1:], axis=1)
 )
 n_fast_pairs = int(np.count_nonzero(can_fast_merge))
 if n_fast_pairs >= max(8, m // 8):
  cdt_pre = np.empty(m + 1, dtype=np.int64)
  cdt_pre[0] = 0
  np.cumsum(dt_arr, out=cdt_pre[1:])
  cdp_pre = np.zeros((m + 1, 6), dtype=np.int64)
  np.cumsum(dp_arr, axis=0, out=cdp_pre[1:])
  breaks = np.flatnonzero(~can_fast_merge) + 1
  edges = np.concatenate((np.array([0], dtype=np.int64), breaks, np.array([m], dtype=np.int64)))
  is_dw_b = is_dwell.tolist()
  fast_starts = []
  fast_ends = []
  for s_i, e_i in zip(edges[:-1].tolist(), edges[1:].tolist()):
   run_len = e_i - s_i
   if run_len <= 1:
    fast_starts.append(s_i)
    fast_ends.append(s_i)
    continue
   dt_sub = dt_arr[s_i:e_i]
   dt0 = int(dt_sub[0])
   if int(dt_sub.min()) == dt0 and int(dt_sub.max()) == dt0:
    k_step = max(1, cap_slots // dt0)
    if not is_dw_b[s_i]:
     dp_sub = dp_arr[s_i:e_i]
     max_dp_seg = max(int(dp_sub.max()), -int(dp_sub.min()), 1)
     k_step = min(k_step, max(1, 32767 // max_dp_seg))
     v0_cur = v0_chk[s_i]
     step_err = float(np.max(np.abs(dp_sub - v0_cur[None, :] * (dt0 * slot_s))))
     if pos_tol > 0.0 and step_err > 1e-12:
      k_step = min(k_step, max(1, int((pos_tol / 0.15) / step_err)))
    fast_starts.extend(range(s_i, e_i, k_step))
    if s_i + k_step - 1 < e_i - 1:
     fast_ends.extend(range(s_i + k_step - 1, e_i - 1, k_step))
    fast_ends.append(e_i - 1)
    continue
   cdt_l_pre = cdt_pre.tolist()
   cur = s_i
   if is_dw_b[s_i]:
    while cur < e_i:
     lim_dt = cdt_l_pre[cur] + cap_slots
     end_k = cur + max(1, int(np.searchsorted(cdt_pre[cur + 1 : e_i + 1], lim_dt, side='right')))
     fast_starts.append(cur)
     fast_ends.append(end_k - 1)
     cur = end_k
   else:
    v0_cur = v0_chk[s_i]
    while cur < e_i:
     lim_dt = cdt_l_pre[cur] + cap_slots
     end_k = cur + max(1, int(np.searchsorted(cdt_pre[cur + 1 : e_i + 1], lim_dt, side='right')))
     sum_dp = cdp_pre[end_k] - cdp_pre[cur]
     max_abs_dp = int(np.abs(sum_dp).max())
     if max_abs_dp > 32767 and end_k > cur + 1:
      end_k = cur + max(1, int((end_k - cur) * (32767.0 / max_abs_dp) * 0.95))
     while end_k > cur + 1:
      sum_dp = cdp_pre[end_k] - cdp_pre[cur]
      if int(np.abs(sum_dp).max()) <= 32767:
       if pos_tol <= 0.0 or float(np.max(np.abs(sum_dp - v0_cur * ((cdt_l_pre[end_k] - cdt_l_pre[cur]) * slot_s)))) * 0.15 < pos_tol:
        break
      end_k -= 1
     fast_starts.append(cur)
     fast_ends.append(end_k - 1)
     cur = end_k
  m_new = len(fast_starts)
  if m_new < m:
   st_idx_arr = np.asarray(fast_starts, dtype=np.int64)
   en_idx_arr = np.asarray(fast_ends, dtype=np.int64)
   dt_arr = cdt_pre[en_idx_arr + 1] - cdt_pre[st_idx_arr]
   dp_arr = cdp_pre[en_idx_arr + 1] - cdp_pre[st_idx_arr]
   v0_raw = v0_raw[st_idx_arr]
   v1_raw = v1_raw[en_idx_arr]
   v0_phys = v0_phys[st_idx_arr]
   v1_phys = v1_phys[en_idx_arr]
   v0_chk = v0_chk[st_idx_arr]
   v1_chk = v1_chk[en_idx_arr]
   is_dwell = is_dwell[st_idx_arr]
   m = m_new
 rev_dp = np.any(((dp_arr[:-1] > 0) & (dp_arr[1:] < 0)) | ((dp_arr[:-1] < 0) & (dp_arr[1:] > 0)), axis=1) if m > 1 else np.zeros(0, dtype=bool)
 break_after_arr = ((is_dwell[:-1] != is_dwell[1:]) | rev_dp) if m > 1 else np.zeros(0, dtype=bool)
 can_dp_step_arr = ((dt_arr[:-1] + dt_arr[1:] <= cap_slots) & (~break_after_arr)) if m > 1 else np.zeros(0, dtype=bool)
 if m <= 1 or not bool(np.any(can_dp_step_arr)):
  if kind == 'ndarray':
   mat = np.zeros((m, max(19, extra_cols)), dtype=np.float64)
   mat[:, 0] = dt_arr
   mat[:, 1:7] = dp_arr
   mat[:, 7:13] = v0_phys
   mat[:, 13:19] = v1_phys
   return mat
  if kind == 'dict':
   return [{
    'dt_slots': int(dt_arr[i_d]),
    'dp': tuple(int(x) for x in dp_arr[i_d]),
    'v0_raw': tuple(int(x) for x in v0_raw[i_d]),
    'v1_raw': tuple(int(x) for x in v1_raw[i_d]),
    'v0_step_s': tuple(round(float(x), 6) for x in v0_phys[i_d]),
    'v1_step_s': tuple(round(float(x), 6) for x in v1_phys[i_d]),
   } for i_d in range(m)]
  return _pvt_arrays_to_segments(dt_arr, dp_arr, v0_raw, v1_raw, vs)

 dp_padded = np.empty(m + 1, dtype=bool)
 dp_padded[0] = False
 dp_padded[1:m] = can_dp_step_arr
 dp_padded[m] = False
 dp_runs_s = np.flatnonzero((~dp_padded[:-1]) & dp_padded[1:])
 dp_runs_e = np.flatnonzero(dp_padded[:-1] & (~dp_padded[1:]))
 rl_l = rate_lim.tolist()
 stair_allow = vel_tol >= 12.0 - 1e-09

 cdt_all = np.empty(m + 1, dtype=np.int64)
 cdt_all[0] = 0
 np.cumsum(dt_arr, out=cdt_all[1:])
 cdp_all = np.zeros((m + 1, 6), dtype=np.int64)
 np.cumsum(dp_arr, axis=0, out=cdp_all[1:])
 neg_all = np.zeros((m + 1, 6), dtype=np.int64)
 pos_all = np.zeros((m + 1, 6), dtype=np.int64)
 nzv_all = np.zeros((m + 1, 6), dtype=np.int64)
 np.cumsum((dp_arr < 0) | (v0_raw < 0) | (v1_raw < 0), axis=0, out=neg_all[1:])
 np.cumsum((dp_arr > 0) | (v0_raw > 0) | (v1_raw > 0), axis=0, out=pos_all[1:])
 np.cumsum((dp_arr != 0) | (v0_raw != 0) | (v1_raw != 0), axis=0, out=nzv_all[1:])

 brk_all_l = break_after_arr.tolist() + [True]
 dw_all_l = is_dwell.tolist()
 dt_all_l = dt_arr.tolist()
 dp_all_l = dp_arr.tolist()
 cdt_all_l = cdt_all.tolist()
 cdp_all_l = cdp_all.tolist()
 neg_all_l = neg_all.tolist()
 pos_all_l = pos_all.tolist()
 nzv_all_l = nzv_all.tolist()
 v0c_all_l = v0_chk.tolist()
 v1c_all_l = v1_chk.tolist()
 v0r_all_l = v0_raw.tolist()
 v1r_all_l = v1_raw.tolist()

 spans = []
 prev_idx = 0
 for s_r, e_r in zip(dp_runs_s.tolist(), dp_runs_e.tolist()):
  while prev_idx < s_r:
   spans.append((prev_idx, prev_idx))
   prev_idx += 1
  sub_m = e_r - s_r + 1

  dp_cost = [0] * (sub_m + 1)
  dp_next = [sub_m] * sub_m
  for start in range(sub_m - 1, -1, -1):
   g_start = s_r + start
   best_c = 1 + dp_cost[start + 1]
   best_j = start
   if start + 1 >= sub_m or brk_all_l[g_start] or dt_all_l[g_start] + dt_all_l[g_start + 1] > cap_slots:
    dp_cost[start] = best_c
    dp_next[start] = best_j
    continue
   if dw_all_l[g_start]:
    end_dw = start
    dt_sum = dt_all_l[g_start]
    cands_dw = []
    while end_dw + 1 < sub_m and not brk_all_l[s_r + end_dw]:
     nxt_dt = dt_sum + dt_all_l[s_r + end_dw + 1]
     if nxt_dt > cap_slots:
      break
     dt_sum = nxt_dt
     end_dw += 1
     cands_dw.append(end_dw)
    for cand_end in reversed(cands_dw):
     cand_c = 1 + dp_cost[cand_end + 1]
     if cand_c < best_c:
      best_c = cand_c
      best_j = cand_end
    dp_cost[start] = best_c
    dp_next[start] = best_j
    continue
   cdt0 = cdt_all_l[g_start]
   cdp0 = cdp_all_l[g_start]
   neg0 = neg_all_l[g_start]
   pos0 = pos_all_l[g_start]
   nzv0 = nzv_all_l[g_start]
   v0c_s = v0c_all_l[g_start]
   v0r_s = v0r_all_l[g_start]
   soft_misses = 0
   max_end = min(sub_m, start + 24)
   cands_ok = []
   dt_min_slots = dt_all_l[g_start]
   for cand_end in range(start + 1, max_end):
    g_cand = s_r + cand_end
    if brk_all_l[g_cand - 1]:
     break
    g_ce1 = g_cand + 1
    dt_sum = cdt_all_l[g_ce1] - cdt0
    if dt_sum > cap_slots:
     break
    dt_cand_slots = dt_all_l[g_cand]
    if dt_cand_slots < dt_min_slots:
     dt_min_slots = dt_cand_slots
    H = dt_sum * slot_s
    inv_H = 1.0 / H
    inv_S = 1.0 / dt_sum
    cdp1 = cdp_all_l[g_ce1]
    neg1 = neg_all_l[g_ce1]
    pos1 = pos_all_l[g_ce1]
    nzv1 = nzv_all_l[g_ce1]
    v1c_e = v1c_all_l[g_cand]
    v1r_e = v1r_all_l[g_cand]
    hard_fail = False
    soft_fail = False
    vt_stair = max(vel_tol, 0.5 / (dt_min_slots * slot_s)) if stair_allow else vel_tol
    for a in range(6):
     Pa = cdp1[a] - cdp0[a]
     if Pa > 32767 or Pa < -32768:
      hard_fail = True
      break
     v0r_a = v0r_s[a]
     v1r_a = v1r_e[a]
     if Pa == 0:
      if nzv1[a] - nzv0[a] != 0:
       hard_fail = True
       break
      continue
     if Pa > 0:
      if neg1[a] - neg0[a] > 0 or v0r_a < 0 or v1r_a < 0:
       hard_fail = True
       break
     else:
      if pos1[a] - pos0[a] > 0 or v0r_a > 0 or v1r_a > 0:
       hard_fail = True
       break
     va = Pa * inv_H
     v0a = v0c_s[a]
     v1a = v1c_e[a]
     rla = rl_l[a]
     if abs(v0a) > rla or abs(v1a) > rla or abs(va) > rla:
      hard_fail = True
      break
     c2a = 3.0 * va - 2.0 * v0a - v1a
     c3a = v0a + v1a - 2.0 * va
     if abs(c3a) > 1e-09:
      ust = -c2a / (3.0 * c3a)
      if 0.0 < ust < 1.0:
       v_ext = v0a - (c2a * c2a) / (3.0 * c3a)
       if abs(v_ext) > rla or (Pa > 0 and v_ext < -1e-06) or (Pa < 0 and v_ext > 1e-06):
        hard_fail = True
        break
     evt = vel_tol
     if stair_allow:
      stair_ok = True
      for idx in range(g_start, g_ce1):
       if abs(dp_all_l[idx][a] - va * (dt_all_l[idx] * slot_s)) > 1.0 + 1e-06:
        stair_ok = False
        break
      if stair_ok:
       evt = vt_stair
     p0a = cdp0[a]
     for k_i in range(g_start + 1, g_ce1):
      u = (cdt_all_l[k_i] - cdt0) * inv_S
      p_hat = H * u * (v0a + u * (c2a + u * c3a))
      if abs(p_hat - (cdp_all_l[k_i][a] - p0a)) >= pos_tol:
       soft_fail = True
       break
      v_hat = v0a + u * (2.0 * c2a + 3.0 * c3a * u)
      if abs(v_hat - v1c_all_l[k_i - 1][a]) >= evt or abs(v_hat - v0c_all_l[k_i][a]) >= evt:
       soft_fail = True
       break
     if soft_fail:
      break
    if hard_fail:
     break
    if soft_fail:
     soft_misses += 1
     if soft_misses >= 3:
      break
     continue
    soft_misses = 0
    cands_ok.append(cand_end)
   for cand_end in reversed(cands_ok):
    cand_c = 1 + dp_cost[cand_end + 1]
    if cand_c < best_c:
     best_c = cand_c
     best_j = cand_end
   dp_cost[start] = best_c
   dp_next[start] = best_j
  cur_p = 0
  while cur_p < sub_m:
   en_p = dp_next[cur_p]
   spans.append((s_r + cur_p, s_r + en_p))
   cur_p = en_p + 1
  prev_idx = e_r + 1
 while prev_idx < m:
  spans.append((prev_idx, prev_idx))
  prev_idx += 1

 sp_arr = np.asarray(spans, dtype=np.int64)
 st_a = sp_arr[:, 0]
 en_a = sp_arr[:, 1]
 dt_res = cdt_all[en_a + 1] - cdt_all[st_a]
 dp_res = cdp_all[en_a + 1] - cdp_all[st_a]
 v0r_res = v0_raw[st_a]
 v1r_res = v1_raw[en_a]
 n_out = len(dt_res)
 if kind == 'ndarray':
  mat = np.zeros((n_out, max(19, extra_cols)), dtype=np.float64)
  mat[:, 0] = dt_res
  mat[:, 1:7] = dp_res
  mat[:, 7:13] = v0_phys[st_a]
  mat[:, 13:19] = v1_phys[en_a]
  return mat
 if kind == 'dict':
  v0p_res = v0_phys[st_a].tolist()
  v1p_res = v1_phys[en_a].tolist()
  dp_res_l = dp_res.tolist()
  dt_res_l = dt_res.tolist()
  v0r_l = v0r_res.tolist()
  v1r_l = v1r_res.tolist()
  res_d = []
  for i in range(n_out):
   res_d.append({
    'dt_slots': int(dt_res_l[i]),
    'dp': tuple(int(x) for x in dp_res_l[i]),
    'v0_raw': tuple(int(x) for x in v0r_l[i]),
    'v1_raw': tuple(int(x) for x in v1r_l[i]),
    'v0_step_s': tuple(round(float(x), 6) for x in v0p_res[i]),
    'v1_step_s': tuple(round(float(x), 6) for x in v1p_res[i]),
   })
  return res_d
 return _pvt_arrays_to_segments(dt_res, dp_res, v0r_res, v1r_res, vs)


def _c_round_i64_vec(x):
 """Vectorized IEEE-754 half-away-from-zero rounding matching MCU pvt_round_i64() bit-for-bit."""
 two32 = 4294967296.0
 inv_two32 = 1.0 / 4294967296.0
 ax = np.abs(x) + 0.5
 hi = (ax * inv_two32).astype(np.uint64)
 lo = (ax - hi.astype(np.float64) * two32).astype(np.uint64)
 mag_i = ((hi << np.uint64(32)) | lo).astype(np.int64)
 return np.where(x >= 0.0, mag_i, -mag_i)


def precompute_q46_segments(
 pvt_segs,
 *,
 as_arrays: bool = False,
 max_rate=None,
 max_accel=None,
 slot_us: float = _TS_PVT_SLOT_US,
 vel_scale=None,
):
 """Tiền tính vector hóa toàn bộ hệ số sai phân Q17.46 (bù dư 128-bit) & safe_feed_permille trên Laptop (< 0.5–1.5 ms / 1.000 đoạn)."""
 global _Q46_DEFAULT_CAPS_1000
 if isinstance(pvt_segs, np.ndarray) and pvt_segs.ndim == 2:
  arr = np.asarray(pvt_segs, dtype=np.float64)
  if arr.shape[1] < 19:
   raise ValueError(f'Mảng PVT phải có >= 19 cột, nhận được {arr.shape}')
  m = int(len(arr))
  if m > 0:
   if not bool(np.isfinite(arr[:, :19]).all()):
    raise ValueError('Mảng PVT chứa giá trị NaN hoặc Inf')
   vs = float(_TS_PVT_VEL_SCALE if vel_scale is None else vel_scale)
   dt_arr = np.rint(arr[:, 0]).astype(np.int64)
   dp_arr = np.rint(arr[:, 1:7]).astype(np.int64)
   v0_q = np.clip(np.rint(arr[:, 7:13] * vs), -32000.0, 32000.0).astype(np.int64)
   v1_q = np.clip(np.rint(arr[:, 13:19] * vs), -32000.0, 32000.0).astype(np.int64)
  else:
   dt_arr = np.zeros(0, dtype=np.int64)
 else:
  raw_p = getattr(pvt_segs, '_pvt_raw', None)
  if (
   raw_p is not None
   and len(raw_p[0]) == len(pvt_segs)
   and (vel_scale is None or abs(float(vel_scale) - _TS_PVT_VEL_SCALE) <= 1e-12)
   and abs(float(raw_p[4]) - _TS_PVT_VEL_SCALE) <= 1e-12
  ):
   dt_arr, dp_arr, v0r_p, v1r_p, _ = raw_p
   v0_q = np.clip(v0r_p, -32000, 32000)
   v1_q = np.clip(v1r_p, -32000, 32000)
  else:
   sl_seq = pvt_segs if isinstance(pvt_segs, (list, tuple)) else None
   first_item = sl_seq[0] if sl_seq else None
   vs_first = getattr(first_item, '_vel_scale', _TS_PVT_VEL_SCALE) if first_item is not None else _TS_PVT_VEL_SCALE
   if (
    sl_seq is not None
    and first_item is not None
    and isinstance(first_item, tuple)
    and len(first_item) == 4
    and (vel_scale is None or abs(float(vel_scale) - _TS_PVT_VEL_SCALE) <= 1e-12)
    and abs(float(vs_first) - _TS_PVT_VEL_SCALE) <= 1e-12
    and (hasattr(first_item, '_vel_scale') or (type(first_item[0]) is int and type(first_item[1][0]) is int and type(first_item[2][0]) is int and type(first_item[3][0]) is int))
   ):
    dt_arr, dp_arr, v0_q, v1_q = _fast_unpack_pvt_int_tuples(sl_seq)
    np.clip(v0_q, -32000, 32000, out=v0_q)
    np.clip(v1_q, -32000, 32000, out=v1_q)
   else:
    _, _, vs, dt_arr, dp_arr, v0_phys, v1_phys, v0_raw_in, v1_raw_in = _extract_pvt_coalesce_inputs(pvt_segs, vel_scale, slot_us)
    if abs(vs - _TS_PVT_VEL_SCALE) <= 1e-12:
     v0_q = np.clip(v0_raw_in, -32000, 32000).astype(np.int64)
     v1_q = np.clip(v1_raw_in, -32000, 32000).astype(np.int64)
    else:
     v0_q = np.clip(np.rint(v0_phys * _TS_PVT_VEL_SCALE), -32000.0, 32000.0).astype(np.int64)
     v1_q = np.clip(np.rint(v1_phys * _TS_PVT_VEL_SCALE), -32000.0, 32000.0).astype(np.int64)
  m = int(len(dt_arr))
 if m == 0:
  return {
   'count': 0,
   'dt_slots': np.zeros(0, dtype=np.uint16 if as_arrays else np.int64),
   'safe_feed_permille': np.zeros(0, dtype=np.uint16 if as_arrays else np.int64),
   'dp': np.zeros((0, 6), dtype=np.int32),
   'v0_raw': np.zeros((0, 6), dtype=np.int16),
   'v1_raw': np.zeros((0, 6), dtype=np.int16),
   'vel_q46': np.zeros((0, 6), dtype=np.int64),
   'acc_q46': np.zeros((0, 6), dtype=np.int64),
   'jrk_q46': np.zeros((0, 6), dtype=np.int32 if as_arrays else np.int64),
   'vel_lo': np.zeros((0, 6), dtype=np.uint32),
   'vel_hi': np.zeros((0, 6), dtype=np.int16),
   'acc_lo': np.zeros((0, 6), dtype=np.uint32),
   'acc_hi': np.zeros((0, 6), dtype=np.int16),
   'peak_hz': np.zeros((0, 6), dtype=np.float64),
   'fits_q46_wire': np.zeros(0, dtype=bool),
  }
 if int(dt_arr.min()) < 800 or int(dt_arr.max()) > 24000:
  raise ValueError('dt_slots phải nằm trong [800, 24000] slots (2..60 ms @ 400 kHz)')

 if max_rate is None:
  if _Q46_DEFAULT_CAPS_1000 is None:
   _Q46_DEFAULT_CAPS_1000 = np.asarray(_COALESCE_DEFAULT_MAX_RATE_HZ, dtype=np.float64).reshape(1, 6) * 1000.0
   _Q46_DEFAULT_CAPS_1000.setflags(write=False)
  caps_1000 = _Q46_DEFAULT_CAPS_1000
  caps_min_hz = 50000.0
 else:
  axis_caps = np.asarray(_axis_limits(max_rate, 'Giới hạn tốc độ STEP Q46'), dtype=np.float64).reshape(1, 6)
  caps_1000 = axis_caps * 1000.0
  caps_min_hz = float(axis_caps.min())

 slots_per_sec = 1000000.0 / float(slot_us)
 inv_rate = 1.0 / (_TS_PVT_VEL_SCALE * slots_per_sec)
 v0s = v0_q * inv_rate
 v1s = v1_q * inv_rate
 d_dp = dp_arr.astype(np.float64)
 n_i64 = dt_arr[:, None]
 n_u32 = n_i64.view(np.uint64)
 n_f = n_i64.astype(np.float64)
 inv_t = 1.0 / n_f
 inv_t2 = inv_t * inv_t
 inv_t3 = inv_t2 * inv_t

 a = (v0s + v1s) * inv_t2 - 2.0 * d_dp * inv_t3
 b = 3.0 * d_dp * inv_t2 - (2.0 * v0s + v1s) * inv_t
 q_scale = float(1 << 46)
 f3 = np.empty((3, m, 6), dtype=np.float64)
 np.multiply(a + b + v0s, q_scale, out=f3[0])
 np.multiply(6.0 * a + 2.0 * b, q_scale, out=f3[1])
 np.multiply(6.0 * a, q_scale, out=f3[2])
 if float(np.max(np.abs(f3))) < 9007199254740992.0:
  r3 = (f3 + np.copysign(0.5, f3)).astype(np.int64)
 else:
  r3 = _c_round_i64_vec(f3)
 v0_i64, a0_i64, j0_i64 = r3[0], r3[1], r3[2]

 # Exact discrete integral sum-of-slots modulo 2^64 == C 128-bit sum because |err| << 2^63.
 c2_u = (n_u32 * (n_u32 - 1)) >> 1
 c3_u = (n_u32 * (n_u32 - 1) * (n_u32 - 2)) // 6
 sigma_u64 = n_u32 * v0_i64.view(np.uint64) + c2_u * a0_i64.view(np.uint64) + c3_u * j0_i64.view(np.uint64)
 err_i64 = ((dp_arr.view(np.uint64) << 46) - sigma_u64).view(np.int64)
 corr = (np.abs(err_i64) + (n_i64 >> 1)) // n_i64
 np.negative(corr, out=corr, where=(err_i64 < 0))
 vel_q46 = v0_i64 + corr
 acc_q46 = a0_i64
 jrk_q46 = j0_i64

 # Match MCU pvt_hermite_peak_hz() evaluation order to derive safe_feed_permille in [50, 1500].
 dt_s = n_f / slots_per_sec
 inv_vs = 1.0 / _TS_PVT_VEL_SCALE
 v0_hz = v0_q * inv_vs
 v1_hz = v1_q * inv_vs
 v_avg_hz = d_dp / dt_s
 peak_hz = np.maximum(np.maximum(np.abs(v0_hz), np.abs(v1_hz)), np.abs(v_avg_hz))
 c2_p = 3.0 * v_avg_hz - 2.0 * v0_hz - v1_hz
 c3_p = v0_hz + v1_hz - 2.0 * v_avg_hz
 c3_valid = np.abs(c3_p) > 1e-9
 safe_c3 = np.where(c3_valid, c3_p, 1.0)
 u_star = -c2_p / (3.0 * safe_c3)
 in_ext = c3_valid & (u_star > 0.0) & (u_star < 1.0)
 v_ext = np.abs(v0_hz - (c2_p * c2_p) / (3.0 * safe_c3))
 np.maximum(peak_hz, v_ext, out=peak_hz, where=in_ext)

 safe_peak = np.maximum(peak_hz, 1.0)
 perm_axis = (caps_1000 / safe_peak).astype(np.int64)
 np.clip(perm_axis, 50, 1500, out=perm_axis)
 if caps_min_hz < 1.5:
  perm_axis[peak_hz <= 1.0] = 1500
 if max_accel is not None:
  acc_caps = np.asarray(_axis_limits(max_accel, 'Giới hạn gia tốc STEP Q46'), dtype=np.float64).reshape(1, 6)
  a_pk_hz_s = np.maximum(np.abs(2.0 * b), np.abs(6.0 * a * n_f + 2.0 * b)) * (slots_per_sec * slots_per_sec)
  acc_perm = np.where(a_pk_hz_s > 1.0, (np.sqrt(acc_caps / np.maximum(a_pk_hz_s, 1.0)) * 1000.0).astype(np.int64), 1500)
  np.clip(acc_perm, 50, 1500, out=acc_perm)
  perm_axis = np.minimum(perm_axis, acc_perm)
 safe_feed_permille = perm_axis.min(axis=1)

 i48 = 1 << 47
 i32 = 1 << 31
 all_fit = (
  int(dp_arr.min()) >= -32768 and int(dp_arr.max()) <= 32767
  and int(vel_q46.min()) >= -i48 and int(vel_q46.max()) < i48
  and int(acc_q46.min()) >= -i48 and int(acc_q46.max()) < i48
  and int(jrk_q46.min()) >= -i32 and int(jrk_q46.max()) < i32
 )
 if all_fit:
  fits_q46_wire = np.ones(m, dtype=bool)
  vel_hi = (vel_q46 >> 32).astype(np.int16)
  acc_hi = (acc_q46 >> 32).astype(np.int16)
  jrk_out = jrk_q46.astype(np.int32) if as_arrays else jrk_q46
 else:
  fits_q46_wire = (
   np.all((dp_arr >= -32768) & (dp_arr <= 32767), axis=1)
   & np.all((vel_q46 >= -i48) & (vel_q46 < i48), axis=1)
   & np.all((acc_q46 >= -i48) & (acc_q46 < i48), axis=1)
   & np.all((jrk_q46 >= -i32) & (jrk_q46 < i32), axis=1)
  )
  vel_hi = np.clip(vel_q46 >> 32, -32768, 32767).astype(np.int16)
  acc_hi = np.clip(acc_q46 >> 32, -32768, 32767).astype(np.int16)
  jrk_out = np.clip(jrk_q46, -i32, i32 - 1).astype(np.int32) if as_arrays else jrk_q46

 return {
  'count': m,
  'dt_slots': dt_arr.astype(np.uint16) if as_arrays else dt_arr.astype(np.int64, copy=False),
  'safe_feed_permille': safe_feed_permille.astype(np.uint16) if as_arrays else safe_feed_permille,
  'dp': dp_arr.astype(np.int32),
  'v0_raw': v0_q.astype(np.int16),
  'v1_raw': v1_q.astype(np.int16),
  'vel_q46': vel_q46,
  'acc_q46': acc_q46,
  'jrk_q46': jrk_out,
  'vel_lo': vel_q46.astype(np.uint32),
  'vel_hi': vel_hi,
  'acc_lo': acc_q46.astype(np.uint32),
  'acc_hi': acc_hi,
  'peak_hz': peak_hz,
  'fits_q46_wire': fits_q46_wire,
 }


def to_pvt_segments(points, steps_per_degree, *, dt_s=None, max_rate=_TS_PVT_MAX_STEP_HZ, slot_us=_TS_PVT_SLOT_US, vel_scale=_TS_PVT_VEL_SCALE, rest_endpoints=True, adaptive_coalesce: bool = False):
 """Convert (t, q1..q6) or (N, 6)+dt_s trajectory to zero-drift Cubic Hermite PVT segments."""
 pts_use = points
 if dt_s is not None:
  dt_val = float(dt_s)
  sl_us = float(slot_us)
  if not math.isfinite(dt_val) or not 0.002 - 1e-12 <= dt_val <= 0.060 + 1e-12:
   raise ValueError(f'dt_s phải nằm trong [0.002, 0.060] s, nhận được {dt_s!r}')
  slots_f = (dt_val * 1000000.0) / sl_us
  if abs(slots_f - round(slots_f)) > 1e-03:
   raise ValueError(f'dt_s={dt_s!r} phải chia hết cho slot_us={sl_us:g} µs')
  arr_p = np.asarray(points, dtype=np.float64)
  if arr_p.ndim == 2 and arr_p.shape[1] == 6 and len(arr_p) >= 2:
   t_col = np.rint(np.arange(len(arr_p), dtype=np.float64) * round(slots_f) * sl_us) * 1e-06
   pts_use = np.column_stack((t_col, arr_p))
  elif arr_p.ndim == 2 and arr_p.shape[1] == 7 and len(arr_p) >= 2:
   dts_cur = np.diff(arr_p[:, 0])
   if np.any(dts_cur <= 0.0):
    raise ValueError('Thời gian points[:, 0] phải tăng nghiêm ngặt')
   if not bool(np.all(np.abs(dts_cur - dt_val) <= 1e-07)):
    t_src = arr_p[:, 0]
    t0 = float(t_src[0])
    tot_us = (float(t_src[-1]) - t0) * 1000000.0
    step_us = round(slots_f) * sl_us
    n_u = max(1, int(math.ceil(tot_us / step_us - 1e-09)))
    t_u = t0 + np.rint(np.arange(n_u + 1, dtype=np.float64) * step_us) * 1e-06
    if len(arr_p) >= 4:
     from scipy.interpolate import PchipInterpolator as _PchipPvt
     q_u = _PchipPvt(t_src, arr_p[:, 1:7], axis=0)(np.clip(t_u, t_src[0], t_src[-1]))
    else:
     q_u = np.column_stack([np.interp(t_u, t_src, arr_p[:, j + 1]) for j in range(6)])
    q_u[0] = arr_p[0, 1:7]
    q_u[-1] = arr_p[-1, 1:7]
    pts_use = np.column_stack((t_u, q_u))
 _, dt_slots, dp, v0_raw, v1_raw, vscale = _compute_pvt_arrays(
  pts_use, steps_per_degree, max_rate=max_rate, slot_us=slot_us, vel_scale=vel_scale, rest_endpoints=rest_endpoints
 )
 segs = _pvt_arrays_to_segments(dt_slots, dp, v0_raw, v1_raw, vscale)
 if adaptive_coalesce:
  rate_coal = np.minimum(_axis_limits(max_rate, 'Giới hạn tốc độ STEP PVT'), _COALESCE_DEFAULT_MAX_RATE_HZ)
  return coalesce_collinear_pvt_segments(segs, max_rate=rate_coal, slot_us=slot_us, vel_scale=vscale)
 return segs


def encode_pvt_stream(points_or_q, steps_per_degree=None, *, dt_frame=0.010, apply_zvd=None, f_nom_hz=_TS_HARMONIC_F_NOM_HZ, zeta=_TS_HARMONIC_ZETA, max_rate=_TS_PVT_MAX_STEP_HZ, slot_us=_TS_PVT_SLOT_US, vel_scale=_TS_PVT_VEL_SCALE, seq_start=0, shaper_mode='ZVD'):
 """Encode trajectory into Cubic Hermite PVT segments and 60-byte ROBOT_PVT (0x26) frames with 0 pulse drift."""
 arr = np.asarray(points_or_q, dtype=np.float64)
 if arr.ndim != 2 or arr.shape[1] not in (6, 7) or len(arr) < 2:
  raise ValueError(f'points_or_q phải có shape (N>=2, 6 hoặc 7), nhận được {arr.shape}')
 scales = np.asarray(steps_per_degree_for_ppr(MOTOR_STEP_PULSES_PER_REV) if steps_per_degree is None else steps_per_degree, dtype=np.float64).reshape(6)
 eff_zvd_on, eff_shaper_mode = _resolve_shaper_mode(apply_zvd, shaper_mode)
 max_zvd_dt_s = min(0.010, 0.9 / (2.35 * float(f_nom_hz)))
 sl_s = float(slot_us) * 1e-06
 if arr.shape[1] == 6:
  dt_use = float(dt_frame)
  if eff_zvd_on and dt_use * (2.35 * float(f_nom_hz)) > 1.0:
   t_src = np.arange(len(arr), dtype=np.float64) * dt_use
   dt_sub = max(0.002, min(max_zvd_dt_s * 0.95, round((max_zvd_dt_s * 0.95) / sl_s) * sl_s))
   n_sub = max(2, int(math.ceil(t_src[-1] / dt_sub)))
   slots_step = max(int(math.ceil(0.002 / sl_s - 1e-12)), min(int(math.floor(max_zvd_dt_s / sl_s)), int(math.ceil((t_src[-1] / float(n_sub)) / sl_s - 1e-12))))
   dt_use = slots_step * sl_s
   if n_sub * dt_use < t_src[-1] - 1e-12:
    n_sub = max(2, int(math.ceil(t_src[-1] / dt_use)))
   t_u = np.arange(n_sub + 1, dtype=np.float64) * dt_use
   arr_u = np.column_stack([np.interp(t_u, t_src, arr[:, j]) for j in range(6)])
   arr_u[0] = arr[0]
   arr_u[-1] = arr[-1]
   q_work = apply_unified_zvd_shaper(arr_u, dt_use, f_nom_hz=f_nom_hz, zeta=zeta, preserve_endpoints=True, mode=eff_shaper_mode)
  else:
   q_work = apply_unified_zvd_shaper(arr, dt_use, f_nom_hz=f_nom_hz, zeta=zeta, preserve_endpoints=True, mode=eff_shaper_mode) if eff_zvd_on else arr
  t_col = np.rint((np.arange(len(q_work), dtype=np.float64) * dt_use) / sl_s) * sl_s
  pts = np.column_stack((t_col, q_work))
 else:
  if eff_zvd_on:
   t_src = arr[:, 0]
   t0 = float(t_src[0])
   t_tot = float(t_src[-1] - t0)
   dts = np.diff(t_src)
   dt_med = float(np.median(dts))
   is_uniform = bool(np.all(np.abs(dts - dt_med) <= 1e-07))
   if (not is_uniform) or dt_med * (2.35 * float(f_nom_hz)) > 1.0:
    dt_cap = min(max_zvd_dt_s * 0.95, max(0.002, dt_med if is_uniform else min(dt_med, max_zvd_dt_s * 0.95)))
    n_sub = max(2, int(math.ceil(t_tot / dt_cap)))
    slots_step = max(int(math.ceil(0.002 / sl_s - 1e-12)), int(math.ceil((t_tot / float(n_sub)) / sl_s - 1e-12)))
    if slots_step * sl_s > max_zvd_dt_s:
     slots_step = max(int(math.ceil(0.002 / sl_s - 1e-12)), int(math.floor(max_zvd_dt_s / sl_s)))
     n_sub = max(2, int(math.ceil(t_tot / (slots_step * sl_s))))
    dt_use = slots_step * sl_s
    t_u = t0 + np.arange(n_sub + 1, dtype=np.float64) * dt_use
    arr_u = np.column_stack([np.interp(t_u, t_src, arr[:, j + 1]) for j in range(6)])
    arr_u[0] = arr[0, 1:7]
    arr_u[-1] = arr[-1, 1:7]
    q_work = apply_unified_zvd_shaper(arr_u, dt_use, f_nom_hz=f_nom_hz, zeta=zeta, preserve_endpoints=True, mode=eff_shaper_mode)
   else:
    dt_use = dt_med
    q_work = apply_unified_zvd_shaper(arr[:, 1:7], dt_use, f_nom_hz=f_nom_hz, zeta=zeta, preserve_endpoints=True, mode=eff_shaper_mode)
   t_col = t0 + np.rint((np.arange(len(q_work), dtype=np.float64) * dt_use) / sl_s) * sl_s
   pts = np.column_stack((t_col, q_work))
  else:
   pts = arr
 pts_checked, dt_slots, dp, v0_raw, v1_raw, vscale = _compute_pvt_arrays(
  pts, scales, max_rate=max_rate, slot_us=slot_us, vel_scale=vel_scale
 )
 pvt_segments = _pvt_arrays_to_segments(dt_slots, dp, v0_raw, v1_raw, vscale)
 try:
  from . import protocol as _proto
  pack_fn = getattr(_proto, 'pack_pvt_frames_batch', None)
 except Exception:
  pack_fn = None
 if callable(pack_fn):
  mat19 = np.empty((len(dt_slots), 19), dtype=np.float64)
  mat19[:, 0] = dt_slots
  mat19[:, 1:7] = dp
  inv_vs = 1.0 / vscale
  mat19[:, 7:13] = v0_raw * inv_vs
  mat19[:, 13:19] = v1_raw * inv_vs
  frames = pack_fn(mat19, start_seq=seq_start)
 else:
  from binascii import crc_hqx as _crc_hqx
  pack_hdr = struct.Struct('<BBBBBB').pack
  pack_pay = struct.Struct('<I6i6h6h').pack
  pack_crc = struct.Struct('<H').pack
  v_to_wire = _TS_PVT_VEL_SCALE / vscale
  frames = []
  for idx_f, (dt_sl, dp_t, v0_t, v1_t) in enumerate(pvt_segments):
   seq_b = (int(seq_start) + idx_f) & 0xFF
   v0_w = tuple(max(-32000, min(32000, int(round(x * v_to_wire)))) for x in v0_t)
   v1_w = tuple(max(-32000, min(32000, int(round(x * v_to_wire)))) for x in v1_t)
   body = pack_hdr(0xA5, 0x5A, 0x26, seq_b, 52, 0) + pack_pay(dt_sl, *dp_t, *v0_w, *v1_w)
   crc = _crc_hqx(memoryview(body)[2:], 0xFFFF)
   frames.append(body + pack_crc(crc))
 return {'pvt_segments': pvt_segments, 'frames': frames, 'points': pts_checked}


def validate_excel_trajectory(
    path_or_raw,
    spacing_mm: float = 2.0,
    *,
    q_home_deg=None,
    check_workspace: bool = True,
    check_clearance: bool = True,
) -> dict:
    """Kiểm tra file Excel/CSV hoặc dữ liệu D2 trong RAM: giải IK, kiểm tra giới hạn khớp & bước nội suy d (mm)."""
    from . import trajectory_legacy as old
    from . import dh_nghich as dhn
    from . import dh_thuan as dht

    d_val = float(spacing_mm.strip().replace(',', '.')) if isinstance(spacing_mm, str) else float(spacing_mm)
    if not math.isfinite(d_val) or d_val <= 0.0:
        raise ValueError(f'Bước nội suy d (mm) phải là số dương hữu hạn, nhận được {spacing_mm!r}')

    q_home_use = _TS_Q_HOME_DO if q_home_deg is None else tuple(float(x) for x in q_home_deg)
    if len(q_home_use) != 6 or not all(math.isfinite(x) for x in q_home_use):
        raise ValueError(f'q_home_deg phải gồm 6 góc hữu hạn, nhận được {q_home_deg!r}')

    if isinstance(path_or_raw, dict) and 'input_P' in path_or_raw and 'input_RPY' in path_or_raw:
        raw = dict(path_or_raw)
        if 'input_rows' not in raw or isinstance(raw['input_rows'], (int, np.integer)):
            raw['input_rows'] = list(range(2, 2 + len(raw['input_P'])))
        if 'worksheet' not in raw:
            raw['worksheet'] = 'RAM_D2'
    elif isinstance(path_or_raw, dict) and ('csv_points' in path_or_raw or 'points' in path_or_raw):
        pts_csv = path_or_raw.get('csv_points', path_or_raw.get('points'))
        raw = old._csv_points_to_raw(pts_csv)
    elif path_or_raw and str(path_or_raw).lower().endswith('.csv'):
        pts_csv = load_csv(path_or_raw)
        raw = old._csv_points_to_raw(pts_csv)
    else:
        raw = old.doc_d1_realtime_excel(path_or_raw)

    raw_p = np.ascontiguousarray(raw['input_P'], dtype=np.float64)
    raw_rpy = np.ascontiguousarray(raw['input_RPY'], dtype=np.float64)
    raw_rows = list(raw['input_rows'])
    if raw_p.ndim != 2 or raw_p.shape[1] != 3 or raw_rpy.shape != raw_p.shape or len(raw_p) < 2:
        raise ValueError('Quỹ đạo D2 cần ít nhất 2 điểm XYZ/RPY hợp lệ')

    _, raw_errs, _ = old.giai_ik(raw_p, raw_rpy, q_home_use)
    old._bao_loi_ik(None, raw_p, raw_errs, [])

    d1_res = old.tao_d1_theo_buoc(raw_p, raw_rpy, raw_rows, d_val)
    q_rad, errors, jumps = old.giai_ik(d1_res['P'], d1_res['RPY'], q_home_use)
    old._bao_loi_ik(None, d1_res['P'], errors, jumps)

    q_deg = np.degrees(q_rad)
    if not np.all(np.isfinite(q_deg)):
        raise ValueError('Nghiệm IK chứa giá trị không hữu hạn')
    _, _, q_min_tol, q_max_tol = _get_q_limit_arrays()
    over_mask = (q_deg < q_min_tol[None, :]) | (q_deg > q_max_tol[None, :])
    if np.any(over_mask):
        bad_pt, bad_ax = np.argwhere(over_mask)[0]
        raise ValueError(
            f'Điểm {int(bad_pt) + 1} vượt giới hạn khớp K{int(bad_ax) + 1}: {float(q_deg[bad_pt, bad_ax]):.2f}°'
        )

    warnings = []
    if check_workspace:
        try:
            ws_res = dht.check_workspace_and_self_collision_batch(q_rad)
            if not ws_res.get('all_in_workspace', True):
                warnings.append('Điểm quỹ đạo tiếp cận biên vùng làm việc')
            if not ws_res.get('all_no_self_collision', True):
                warnings.append('Cấu hình góc khớp gần khoảng cách tối thiểu liên đốt')
        except Exception:
            pass

    w_min = None
    try:
        w_arr = dhn.compute_manipulability_batch(q_rad)
        if w_arr is not None and len(w_arr) > 0:
            w_min = float(np.min(w_arr))
    except Exception:
        w_min = None

    wc_res = None
    if check_clearance:
        try:
            wc_res = check_trajectory_workspace_clearance(q_deg)
            if isinstance(wc_res, dict) and not wc_res.get('ok', True):
                warnings.append(
                    f"Khoảng sáng sàn/đế thấp (Z_min={wc_res.get('min_tcp_z_mm', 0.0):.1f} mm, "
                    f"Hở đế={wc_res.get('min_base_clearance_mm', 0.0):.1f} mm)"
                )
        except Exception:
            wc_res = None

    t_prev = np.asarray(d1_res['t'], dtype=np.float64)
    checked_pts = list(zip(t_prev.tolist(), *q_deg.T.tolist()))
    s_mm = d1_res.get('s_mm')
    d2_len = float(s_mm[-1]) if (s_mm is not None and len(s_mm) > 0) else 0.0
    max_jump = float(np.max(np.linalg.norm(np.diff(raw_p, axis=0), axis=1))) if len(raw_p) >= 2 else 0.0
    return {
        'ok': True,
        'points': checked_pts,
        'raw_data': raw,
        'worksheet': raw.get('worksheet', 'POINTS_XYZ_MM'),
        'input_points': int(len(raw_p)),
        'num_points': int(len(checked_pts)),
        'spacing_mm': float(d_val),
        'length_mm': d2_len,
        'max_jump_mm': max_jump,
        'min_manipulability': w_min,
        'clearance': wc_res,
        'warnings': warnings,
    }


def normalize_advanced_ui_config(cfg=None) -> dict:
    """Chuẩn hóa dict cấu hình nâng cao UI gọn (Mục 21.3) thành từ điển tham số hợp lệ 100%."""
    if cfg is not None and not isinstance(cfg, dict):
        raise ValueError(f'cfg phải là dict hoặc None, nhận được {type(cfg).__name__}')
    raw = dict(cfg) if cfg else {}

    def _to_bool(val, default):
        if val is None:
            return bool(default)
        if isinstance(val, bool):
            return val
        if isinstance(val, (int, float)):
            return bool(val)
        low = str(val).strip().lower()
        if low in ('1', 'true', 'yes', 'on', 'bat', 'bật', 'có'):
            return True
        if low in ('0', 'false', 'no', 'off', 'tat', 'tắt', 'không', 'khong', ''):
            return False
        return bool(val)

    ppr_raw = raw.get('ppr', 400.0)
    if isinstance(ppr_raw, str):
        tok_ppr = ppr_raw.strip().replace(',', '.').split()
        ppr_raw = float(tok_ppr[0]) if tok_ppr else 400.0
    ppr_vec = normalize_motor_ppr(ppr_raw, name='ppr')
    ppr_out = float(ppr_vec[0]) if len(set(ppr_vec)) == 1 else ppr_vec

    k6_raw = raw.get('k6_ppr', None)
    k6_val = None
    if k6_raw is not None:
        if isinstance(k6_raw, bool):
            raise ValueError(f'k6_ppr không hợp lệ: {k6_raw!r}')
        if isinstance(k6_raw, (int, float)):
            fv6 = float(k6_raw)
            if not math.isfinite(fv6) or fv6 <= 0.0:
                raise ValueError(f'k6_ppr phải > 0, nhận được {k6_raw!r}')
            k6_val = fv6
        else:
            low6 = str(k6_raw).strip().lower()
            if low6 not in ('', 'none', 'theo chung', 'chung', 'auto', 'mặc định', 'mac dinh'):
                fv6 = float(low6.replace(',', '.').split()[0])
                if not math.isfinite(fv6) or fv6 <= 0.0:
                    raise ValueError(f'k6_ppr phải > 0, nhận được {k6_raw!r}')
                k6_val = fv6
    axis_pprs = tuple(ppr_vec[:5]) + (float(k6_val) if k6_val is not None else float(ppr_vec[5]),)

    pen_delay_raw = raw.get('pen_delay_mm', raw.get('brush_lag_mm', 0.0))
    if pen_delay_raw is None or (isinstance(pen_delay_raw, str) and not pen_delay_raw.strip()):
        pen_delay_mm = 0.0
    else:
        if isinstance(pen_delay_raw, bool):
            raise ValueError(f'pen_delay_mm không hợp lệ: {pen_delay_raw!r}')
        pen_delay_mm = float(str(pen_delay_raw).strip().replace(',', '.')) if isinstance(pen_delay_raw, str) else float(pen_delay_raw)
    if not math.isfinite(pen_delay_mm) or pen_delay_mm < 0.0 or pen_delay_mm > 6.0:
        raise ValueError(f'pen_delay_mm phải trong [0.0, 6.0] mm, nhận được {pen_delay_raw!r}')

    use_pvt_0x26 = _to_bool(raw.get('use_pvt_0x26', raw.get('use_pvt', True)), True)
    merge_pvt = _to_bool(raw.get('merge_pvt', raw.get('adaptive_coalesce', True)), True)
    precompute_q46_0x2a = _to_bool(raw.get('precompute_q46_0x2a', raw.get('use_host_q46', True)), True)
    topp_ra_45v = _to_bool(raw.get('topp_ra_45v', raw.get('enable_toppra', False)), False)

    pm_raw = raw.get('pvt_period_mode', 'Tự động (Auto)')
    dt_s = None
    pvt_period_mode = 'Tự động (Auto)'
    if pm_raw is not None:
        if isinstance(pm_raw, (int, float)) and not isinstance(pm_raw, bool):
            fv_p = float(pm_raw)
            if 0.002 <= fv_p <= 0.060:
                dt_s = fv_p
            elif 2.0 <= fv_p <= 60.0:
                dt_s = fv_p * 1e-3
            else:
                raise ValueError(f'pvt_period_mode ngoài [2..60 ms], nhận được {pm_raw!r}')
        else:
            s_pm = str(pm_raw).strip().lower()
            if not s_pm or ('auto' in s_pm) or ('tự' in s_pm) or ('tu dong' in s_pm):
                dt_s = None
            elif '250 hz' in s_pm or '0.004' in s_pm or s_pm in ('4', '4ms', '4 ms') or s_pm.startswith(('4 ', '4ms')):
                dt_s = 0.004
            elif '200 hz' in s_pm or '0.005' in s_pm or s_pm in ('5', '5ms', '5 ms') or s_pm.startswith(('5 ', '5ms')):
                dt_s = 0.005
            elif '100 hz' in s_pm or '0.01' in s_pm or s_pm in ('10', '10ms', '10 ms') or s_pm.startswith(('10 ', '10ms')):
                dt_s = 0.010
            elif '50 hz' in s_pm or '0.02' in s_pm or s_pm in ('20', '20ms', '20 ms') or s_pm.startswith(('20 ', '20ms')):
                dt_s = 0.020
            else:
                tok_pm = s_pm.replace('(', ' ').replace(')', ' ').replace('ms', ' ').replace(',', '.').split()
                if not tok_pm:
                    raise ValueError(f'pvt_period_mode không hợp lệ: {pm_raw!r}')
                fv_p = float(tok_pm[0])
                dt_s = fv_p if 0.002 <= fv_p <= 0.060 else (fv_p * 1e-3 if 2.0 <= fv_p <= 60.0 else None)
                if dt_s is None:
                    raise ValueError(f'pvt_period_mode ngoài [2..60 ms], nhận được {pm_raw!r}')
    if dt_s is not None:
        if abs(dt_s - 0.004) < 1e-6:
            pvt_period_mode = '4 ms (250 Hz)'
        elif abs(dt_s - 0.005) < 1e-6:
            pvt_period_mode = '5 ms (200 Hz)'
        elif abs(dt_s - 0.010) < 1e-6:
            pvt_period_mode = '10 ms (100 Hz)'
        elif abs(dt_s - 0.020) < 1e-6:
            pvt_period_mode = '20 ms (50 Hz)'
        else:
            pvt_period_mode = f'{dt_s * 1000.0:g} ms ({int(round(1.0 / dt_s))} Hz)'

    sh_raw = raw.get('shaper_mode') if 'shaper_mode' in raw else raw.get('input_shaper', 'OFF')
    if sh_raw is None or sh_raw is False:
        shaper_mode = 'OFF'
    elif sh_raw is True:
        shaper_mode = 'ZVD'
    elif isinstance(sh_raw, int):
        if sh_raw not in _SHAPER_ID_TO_MODE:
            raise ValueError(f'shaper_mode số nguyên phải nằm trong 0..5, nhận được {sh_raw!r}')
        shaper_mode = _SHAPER_ID_TO_MODE[sh_raw]
    else:
        s_sh = str(sh_raw).strip().lower()
        if s_sh in ('', '0', 'off', 'none', 'false', 'tat', 'tắt'):
            shaper_mode = 'OFF'
        elif ('2-mode' in s_sh or '2mode' in s_sh or 'two_mode' in s_sh or 'two-mode' in s_sh or '2_mode' in s_sh or s_sh == '4'):
            shaper_mode = '2-MODE'
        elif ('notch' in s_sh or 'biquad' in s_sh or s_sh == '5'):
            shaper_mode = 'NOTCH'
        elif ('ei' in s_sh or 'extra' in s_sh or '28%' in s_sh or s_sh == '3'):
            shaper_mode = 'EI'
        elif ('zvd' in s_sh or '16.6' in s_sh or s_sh in ('2', 'true', 'on', 'bat', 'bật')):
            shaper_mode = 'ZVD'
        elif ('zv' in s_sh or s_sh == '1'):
            shaper_mode = 'ZV'
        else:
            raise ValueError(f'input_shaper không hợp lệ: {sh_raw!r}')

    def _clamp_f(key_name, default_val, lo_v, hi_v):
        v_raw = raw.get(key_name, default_val)
        if v_raw is None or (isinstance(v_raw, str) and not v_raw.strip()):
            return float(default_val)
        if isinstance(v_raw, bool):
            raise ValueError(f'{key_name} không hợp lệ: {v_raw!r}')
        fv = float(v_raw.strip().replace(',', '.')) if isinstance(v_raw, str) else float(v_raw)
        if not math.isfinite(fv):
            raise ValueError(f'{key_name} phải hữu hạn, nhận được {v_raw!r}')
        return float(max(lo_v, min(hi_v, fv)))

    def _clamp_i(key_name, default_val, lo_v, hi_v):
        v_raw = raw.get(key_name, default_val)
        if v_raw is None or (isinstance(v_raw, str) and not v_raw.strip()):
            return int(default_val)
        if isinstance(v_raw, bool):
            raise ValueError(f'{key_name} không hợp lệ: {v_raw!r}')
        iv = int(round(float(v_raw.strip().replace(',', '.')))) if isinstance(v_raw, str) else int(v_raw)
        return int(max(lo_v, min(hi_v, iv)))

    shaper_fn1_hz = _clamp_f('shaper_fn1_hz', 12.252, 1.5, 250.0)
    shaper_zeta1 = _clamp_f('shaper_zeta1', 0.035, 0.0, 0.85)
    shaper_fn2_hz = _clamp_f('shaper_fn2_hz', 14.539, 1.5, 250.0)
    shaper_zeta2 = _clamp_f('shaper_zeta2', 0.035, 0.0, 0.85)
    notch_enable = _to_bool(raw.get('notch_enable', False), False)
    notch_q = _clamp_f('notch_q', 4.5, 1.0, 20.0)
    lqr_mode = _clamp_i('lqr_mode', 4, 0, 4)
    lqr_flags = _clamp_i('lqr_flags', 0xFF, 0, 0xFF)
    lqr_gain_scale = _clamp_f('lqr_gain_scale', 1.0, 0.05, 4.0)
    kp_raw = raw.get('lqr_axis_kp_scale', None)
    if kp_raw is None:
        lqr_axis_kp_scale = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0)
    elif isinstance(kp_raw, (int, float)) and not isinstance(kp_raw, bool):
        fv_kp = float(kp_raw)
        if not math.isfinite(fv_kp):
            raise ValueError(f'lqr_axis_kp_scale không hữu hạn: {kp_raw!r}')
        fv_kp = max(0.1, min(4.0, fv_kp))
        lqr_axis_kp_scale = (fv_kp,) * 6
    else:
        if isinstance(kp_raw, str):
            kp_items = [t for t in kp_raw.replace('[', ' ').replace(']', ' ').replace('(', ' ').replace(')', ' ').replace(';', ',').replace(' ', ',').split(',') if t]
        else:
            kp_items = list(kp_raw)
        if len(kp_items) == 1:
            kp_items = kp_items * 6
        if len(kp_items) != 6:
            raise ValueError(f'lqr_axis_kp_scale cần 6 phần tử, nhận được {len(kp_items)}')
        kp_vals = []
        for item in kp_items:
            if isinstance(item, bool):
                raise ValueError(f'lqr_axis_kp_scale phần tử không hợp lệ: {item!r}')
            fv_i = float(item)
            if not math.isfinite(fv_i):
                raise ValueError(f'lqr_axis_kp_scale chứa giá trị không hữu hạn: {item!r}')
            kp_vals.append(float(max(0.1, min(4.0, fv_i))))
        lqr_axis_kp_scale = tuple(kp_vals)

    cb_raw = raw.get('corner_blend_g2_mm', raw.get('corner_blend_mm', 0.0))
    if cb_raw is None or cb_raw is False:
        corner_blend_g2_mm = 0.0
    elif isinstance(cb_raw, (int, float)):
        corner_blend_g2_mm = float(cb_raw)
    else:
        s_cb = str(cb_raw).strip().lower()
        if s_cb in ('', '0', '0.0', 'off', 'none', 'tat', 'tắt', 'gốc', 'goc'):
            corner_blend_g2_mm = 0.0
        else:
            toks_cb = s_cb.replace('(', ' ').replace(')', ' ').replace('gốc', ' ').replace('goc', ' ').replace('mm', ' ').replace(',', '.').split()
            corner_blend_g2_mm = float(toks_cb[0]) if toks_cb else 0.0
    if not math.isfinite(corner_blend_g2_mm) or corner_blend_g2_mm < 0.0 or corner_blend_g2_mm > 5.0:
        raise ValueError(f'corner_blend_g2_mm phải trong [0.0, 5.0] mm, nhận được {cb_raw!r}')

    cc_raw = raw.get('compliance_comp', raw.get('compliance_ff_scale', 0.0))
    if cc_raw is None or cc_raw is False:
        compliance_comp = 0.0
    elif isinstance(cc_raw, (int, float)):
        fv_cc = float(cc_raw)
        if not math.isfinite(fv_cc) or fv_cc < 0.0:
            raise ValueError(f'compliance_comp không hợp lệ: {cc_raw!r}')
        compliance_comp = fv_cc / 100.0 if fv_cc > 2.5 else fv_cc
    else:
        s_cc = str(cc_raw).strip().lower()
        if s_cc in ('', '0', '0.0', '0%', 'off', 'none', 'tat', 'tắt', 'tắt (0%)', 'tat (0%)'):
            compliance_comp = 0.0
        else:
            has_pct = '%' in s_cc
            toks_cc = [t for t in s_cc.replace('chuẩn', ' ').replace('chuan', ' ').replace('tắt', ' ').replace('tat', ' ').replace('(', ' ').replace(')', ' ').replace('%', ' ').replace(',', '.').split() if t]
            fv_cc = float(toks_cc[0]) if toks_cc else 0.0
            compliance_comp = (fv_cc * 0.01) if (has_pct or fv_cc > 2.5) else fv_cc
    if not math.isfinite(compliance_comp) or compliance_comp < 0.0 or compliance_comp > 2.0:
        raise ValueError(f'compliance_comp phải trong [0.0, 2.0], nhận được {cc_raw!r}')

    d6_raw = raw.get('pen_d6_mm', raw.get('dh_profile', None))
    pen_d6_mm = None
    dh_profile = None
    if d6_raw is not None:
        if isinstance(d6_raw, bool):
            raise ValueError(f'pen_d6_mm không hợp lệ: {d6_raw!r}')
        if isinstance(d6_raw, (int, float)):
            fv_d6 = float(d6_raw)
            if not math.isfinite(fv_d6) or fv_d6 <= 0.0 or fv_d6 > 600.0:
                raise ValueError(f'pen_d6_mm phải trong (0, 600] mm, nhận được {d6_raw!r}')
            pen_d6_mm = fv_d6
            dh_profile = 'standard_136' if abs(fv_d6 - 136.0) < 1e-6 else ('solidworks_2024_brush_258' if abs(fv_d6 - 258.6148) < 0.02 else f'custom_d6_{fv_d6:g}')
        else:
            s_d6 = str(d6_raw).strip().lower()
            if s_d6 in ('', 'none', 'active', 'hiện hành', 'mặc định'):
                pen_d6_mm = None
            elif '136' in s_d6 or 'standard' in s_d6 or 'flange' in s_d6 or 'chuẩn' in s_d6:
                pen_d6_mm = 136.0
                dh_profile = 'standard_136'
            elif '258' in s_d6 or 'cad' in s_d6 or 'solidworks' in s_d6 or 'brush' in s_d6:
                pen_d6_mm = 258.6148
                dh_profile = 'solidworks_2024_brush_258'
            else:
                tok_d6 = s_d6.replace('mm', ' ').replace(',', '.').split()
                fv_d6 = float(tok_d6[0])
                if not math.isfinite(fv_d6) or fv_d6 <= 0.0 or fv_d6 > 600.0:
                    raise ValueError(f'pen_d6_mm phải trong (0, 600] mm, nhận được {d6_raw!r}')
                pen_d6_mm = fv_d6
                dh_profile = f'custom_d6_{fv_d6:g}'

    return {
        'ppr': ppr_out,
        'k6_ppr': k6_val,
        'pen_delay_mm': float(pen_delay_mm),
        'use_pvt_0x26': bool(use_pvt_0x26),
        'merge_pvt': bool(merge_pvt),
        'precompute_q46_0x2a': bool(precompute_q46_0x2a),
        'pvt_period_mode': pvt_period_mode,
        'input_shaper': shaper_mode,
        'corner_blend_g2_mm': float(corner_blend_g2_mm),
        'compliance_comp': float(compliance_comp),
        'pen_d6_mm': pen_d6_mm,
        'topp_ra_45v': bool(topp_ra_45v),
        'axis_pprs': axis_pprs,
        'dt_s': dt_s,
        'shaper_mode': shaper_mode,
        'shaper_mode_id': int(_SHAPER_MODE_TO_ID[shaper_mode]),
        'enable_zvd': shaper_mode != 'OFF',
        'dh_profile': dh_profile,
        'shaper_fn1_hz': float(shaper_fn1_hz),
        'shaper_zeta1': float(shaper_zeta1),
        'shaper_fn2_hz': float(shaper_fn2_hz),
        'shaper_zeta2': float(shaper_zeta2),
        'notch_enable': bool(notch_enable),
        'notch_q': float(notch_q),
        'lqr_mode': int(lqr_mode),
        'lqr_flags': int(lqr_flags),
        'lqr_gain_scale': float(lqr_gain_scale),
        'lqr_axis_kp_scale': lqr_axis_kp_scale,
    }


def plan_trajectory_for_ui(
    path_or_raw,
    *,
    spacing_mm: float = 2.0,
    v_max_rps=_TS_DEFAULT_MOTOR_RPS,
    a_max_rps2=_TS_DEFAULT_MOTOR_ACCEL_RPS2,
    motor_ppr=MOTOR_STEP_PULSES_PER_REV,
    manual_timing: bool = False,
    phase_durations=None,
    use_pvt: bool = True,
    dt_s: float | None = None,
    shaper_mode: str = 'OFF',
    enable_zvd: bool | None = None,
    corner_blend_mm: float = 0.0,
    brush_lag_mm: float = 0.0,
    compliance_ff_scale: float = 0.0,
    adv_cfg=None,
    shaper_fn1_hz: float | None = None,
    shaper_zeta1: float | None = None,
    shaper_fn2_hz: float | None = None,
    shaper_zeta2: float | None = None,
    notch_enable: bool | None = None,
    notch_q: float | None = None,
    lqr_mode: int | None = None,
    lqr_flags: int | None = None,
    lqr_gain_scale: float | None = None,
    lqr_axis_kp_scale=None,
) -> dict:
    """Lập lịch quỹ đạo 3 đoạn (d1, d2, d3) chuẩn cho UI gọn: tự tính T hoặc nhập tay từng đoạn (để trống = tự tính)."""
    d_val = float(spacing_mm.strip().replace(',', '.')) if isinstance(spacing_mm, str) else float(spacing_mm)
    if not math.isfinite(d_val) or d_val <= 0.0:
        raise ValueError(f'Bước nội suy d (mm) phải là số dương hữu hạn, nhận được {spacing_mm!r}')

    adv_norm = normalize_advanced_ui_config(adv_cfg) if adv_cfg is not None else None
    if adv_norm is not None:
        motor_ppr = adv_norm['axis_pprs']
        use_pvt = adv_norm['use_pvt_0x26']
        if dt_s is None and adv_norm['dt_s'] is not None:
            dt_s = adv_norm['dt_s']
        shaper_mode = adv_norm['shaper_mode']
        enable_zvd = adv_norm['enable_zvd']
        corner_blend_mm = adv_norm['corner_blend_g2_mm']
        brush_lag_mm = adv_norm['pen_delay_mm']
        compliance_ff_scale = adv_norm['compliance_comp']
        eff_toppra = adv_norm['topp_ra_45v']
        eff_merge_pvt = adv_norm['merge_pvt']
        if shaper_fn1_hz is None:
            shaper_fn1_hz = adv_norm['shaper_fn1_hz']
        if shaper_zeta1 is None:
            shaper_zeta1 = adv_norm['shaper_zeta1']
        if shaper_fn2_hz is None:
            shaper_fn2_hz = adv_norm['shaper_fn2_hz']
        if shaper_zeta2 is None:
            shaper_zeta2 = adv_norm['shaper_zeta2']
        if notch_enable is None:
            notch_enable = adv_norm['notch_enable']
        if notch_q is None:
            notch_q = adv_norm['notch_q']
        if lqr_mode is None:
            lqr_mode = adv_norm['lqr_mode']
        if lqr_flags is None:
            lqr_flags = adv_norm['lqr_flags']
        if lqr_gain_scale is None:
            lqr_gain_scale = adv_norm['lqr_gain_scale']
        if lqr_axis_kp_scale is None:
            lqr_axis_kp_scale = adv_norm['lqr_axis_kp_scale']
    else:
        eff_toppra = False
        eff_merge_pvt = False

    v_vec = normalize_motor_ppr(v_max_rps, name='v_max_rps')
    a_vec = normalize_motor_ppr(a_max_rps2, name='a_max_rps2')
    ppr_vec = normalize_motor_ppr(motor_ppr, name='motor_ppr')
    scales = step_scales(ppr_vec)
    rates = tuple(float(v) * float(p) for v, p in zip(v_vec, ppr_vec))
    accels = tuple(float(a) * float(p) for a, p in zip(a_vec, ppr_vec))
    allow_hw = bool(use_pvt) or (max(ppr_vec) > 400.0 + 1e-6)
    dt_use = (0.010 if use_pvt else 0.030) if dt_s is None else float(dt_s)
    ppr_arg = float(ppr_vec[0]) if len(set(ppr_vec)) == 1 else ppr_vec

    raw_data = path_or_raw if isinstance(path_or_raw, dict) else None
    ex_path = '' if raw_data is not None else path_or_raw
    info = {}
    base_points = excel_cycle(
        ex_path,
        spacing_mm=d_val,
        dt_s=dt_use,
        steps_per_degree=scales,
        info=info,
        max_rate=rates,
        max_accel=accels,
        allow_above_hardware=allow_hw,
        raw_data=raw_data,
        enable_toppra=eff_toppra,
        enable_zvd=enable_zvd,
        shaper_mode=shaper_mode,
        brush_lag_mm=brush_lag_mm,
        motor_ppr=ppr_arg,
        v_max_rps=v_vec,
        a_max_rps2=a_vec,
        corner_blend_mm=corner_blend_mm,
        compliance_ff_scale=compliance_ff_scale,
        shaper_fn1_hz=shaper_fn1_hz,
        shaper_zeta1=shaper_zeta1,
        shaper_fn2_hz=shaper_fn2_hz,
        shaper_zeta2=shaper_zeta2,
        notch_enable=bool(notch_enable) if notch_enable is not None else False,
        notch_q=4.5 if notch_q is None else float(notch_q),
        lqr_mode=lqr_mode,
        lqr_flags=0xFF if lqr_flags is None else int(lqr_flags),
        lqr_gain_scale=1.0 if lqr_gain_scale is None else float(lqr_gain_scale),
        lqr_axis_kp_scale=lqr_axis_kp_scale,
    )
    base_durations = tuple(float(x) for x in info['optimized_durations'])
    base_segments = list(info.get('segments') or [])

    final_points = base_points
    final_segments = base_segments
    final_durations = base_durations
    final_info = dict(info)
    manual_flags = [False, False, False]

    if manual_timing:
        req_seq = (None, None, None) if phase_durations is None else tuple(phase_durations)
        if len(req_seq) != 3:
            raise ValueError(f'phase_durations phải có đúng 3 phần tử (d1, d2, d3), nhận được {len(req_seq)}')
        resolved_req = []
        for idx_p, (req_raw, auto_d) in enumerate(zip(req_seq, base_durations), 1):
            is_blank = req_raw is None or (isinstance(req_raw, str) and not req_raw.strip())
            if is_blank:
                resolved_req.append(round(float(auto_d) * 100000.0) * 1e-5)
            else:
                try:
                    t_val = float(req_raw.strip().replace(',', '.')) if isinstance(req_raw, str) else float(req_raw)
                except (TypeError, ValueError, OverflowError) as exc:
                    raise ValueError(f'Thời gian đoạn d{idx_p} không hợp lệ: {req_raw!r}') from exc
                if not math.isfinite(t_val) or t_val <= 0.0:
                    raise ValueError(f'Thời gian đoạn d{idx_p} phải > 0, nhận được {req_raw!r}')
                resolved_req.append(t_val)
                manual_flags[idx_p - 1] = True

        if any(manual_flags) and any(abs(r - a) > 1e-6 for r, a in zip(resolved_req, base_durations)):
            retime_info = {}
            pre_zvd_7 = info.get('pre_zvd_points')
            final_points, final_segments, _ = retime_phases(
                base_points,
                base_durations,
                tuple(resolved_req),
                scales,
                rates,
                accels,
                allow_above_hardware=allow_hw,
                motor_ppr=ppr_arg,
                pre_zvd_points=pre_zvd_7 if info.get('zvd_enabled') else None,
                enable_zvd=bool(info.get('zvd_enabled', False)),
                zvd_f_hz=float(info.get('zvd_f_hz', _TS_HARMONIC_F_NOM_HZ)),
                zvd_zeta=float(info.get('zvd_zeta', _TS_HARMONIC_ZETA)),
                dt_s=dt_use if use_pvt else None,
                info=retime_info,
                shaper_mode=info.get('shaper_mode', shaper_mode),
            )
            final_durations = tuple(float(x) for x in resolved_req)
            final_info.update(retime_info)

    if not final_segments:
        final_segments = list(
            to_segments(final_points, scales, max_rate=rates, max_accel=accels, allow_above_hardware=allow_hw)
        )

    pvt_segments = None
    if use_pvt:
        pvt_segments = list(
            to_pvt_segments(
                final_points,
                scales,
                max_rate=rates,
                slot_us=_TS_PVT_SLOT_US,
                vel_scale=1.0,
                adaptive_coalesce=eff_merge_pvt,
            )
        )

    total_time_s = float(final_points[-1][0]) if final_points else 0.0
    out_dict = {
        'points': final_points,
        'segments': final_segments,
        'pvt_segments': pvt_segments,
        'durations': final_durations,
        'auto_durations': base_durations,
        'total_time_s': total_time_s,
        'manual_timing': bool(manual_timing),
        'manual_phases': tuple(manual_flags),
        'v_rps': v_vec,
        'a_rps2': a_vec,
        'motor_ppr': ppr_vec,
        'spacing_mm': float(d_val),
        'info': final_info,
    }
    if adv_norm is not None:
        out_dict['adv_cfg'] = adv_norm
    return out_dict


_DEFAULT_LETTER_DIR = r'E:\DATN\code\tool_ghep_ki_tu\new'
_GLYPH_XLSX_CACHE = {}
_TONE_MARK_FILES = {'\u0301': 'DAU_SAC', '\u0300': 'DAU_HUYEN', '\u0309': 'DAU_HOI', '\u0303': 'DAU_NGA', '\u0323': 'DAU_NANG'}


def _load_glyph_xlsx(xlsx_path: str, *, is_diacritic: bool = False) -> dict:
 """Lazy-load a calligraphy glyph .xlsx and extract writing centroid/bbox cleanly."""
 import os as _os, openpyxl as _openpyxl
 abs_p = _os.path.abspath(xlsx_path)
 st = _os.stat(abs_p)
 ck = (abs_p, st.st_mtime_ns, st.st_size, bool(is_diacritic))
 if ck in _GLYPH_XLSX_CACHE:
  return _GLYPH_XLSX_CACHE[ck]
 wb = _openpyxl.load_workbook(abs_p, data_only=True, read_only=True)
 pts_l, rpy_l = ([], [])
 try:
  for r_idx, row in enumerate(wb.active.iter_rows(values_only=True)):
   if r_idx == 0 or not row or len(row) < 3 or row[0] is None:
    continue
   try:
    x, y, z = (float(row[0]), float(row[1]), float(row[2]))
    rx = float(row[3]) if len(row) > 3 and row[3] is not None else 180.0
    ry = float(row[4]) if len(row) > 4 and row[4] is not None else 0.0
    rz = float(row[5]) if len(row) > 5 and row[5] is not None else 0.0
   except (TypeError, ValueError):
    continue
   if math.isfinite(x) and math.isfinite(y) and math.isfinite(z) and math.isfinite(rx) and math.isfinite(ry) and math.isfinite(rz):
    pts_l.append((x, y, z))
    rpy_l.append((rx, ry, rz))
 finally:
  wb.close()
 if len(pts_l) < 2:
  raise ValueError(f'File ký tự không đủ tọa độ hợp lệ: {abs_p}')
 pts, rpys = (np.asarray(pts_l, dtype=np.float64), np.asarray(rpy_l, dtype=np.float64))
 w_mask = pts[:, 2] <= 0.5
 if not bool(np.any(w_mask)):
  w_mask = pts[:, 2] <= (float(np.min(pts[:, 2])) + 2.0)
 wx0, wx1 = (float(np.min(pts[w_mask, 0])), float(np.max(pts[w_mask, 0])))
 wy0, wy1 = (float(np.min(pts[w_mask, 1])), float(np.max(pts[w_mask, 1])))
 if is_diacritic:
  w_idx = np.flatnonzero(w_mask)
  if len(w_idx) >= 2:
   pts, rpys = (pts[int(w_idx[0]):int(w_idx[-1]) + 1], rpys[int(w_idx[0]):int(w_idx[-1]) + 1])
 pad = 10.0 if is_diacritic else 25.0
 keep = ~((pts[:, 2] > 10.0) & ((pts[:, 0] < wx0 - pad) | (pts[:, 0] > wx1 + pad) | (pts[:, 1] < wy0 - pad) | (pts[:, 1] > wy1 + pad)))
 if int(np.sum(keep)) >= 2:
  pts, rpys = (pts[keep], rpys[keep])
 wm2 = pts[:, 2] <= 0.5
 if not bool(np.any(wm2)):
  wm2 = np.ones(len(pts), dtype=bool)
 wx0, wx1 = (float(np.min(pts[wm2, 0])), float(np.max(pts[wm2, 0])))
 wy0, wy1 = (float(np.min(pts[wm2, 1])), float(np.max(pts[wm2, 1])))
 entry = {'P': pts, 'RPY': rpys, 'cx': 0.5 * (wx0 + wx1), 'cy': 0.5 * (wy0 + wy1), 'h': max(1e-3, wx1 - wx0), 'w': max(1e-3, wy1 - wy0)}
 if len(_GLYPH_XLSX_CACHE) >= 48:
  _GLYPH_XLSX_CACHE.clear()
 _GLYPH_XLSX_CACHE[ck] = entry
 return entry


def compose_vietnamese_text_trajectory(text, *, letter_dir=None, spacing_mm=56.0, line_spacing_mm=78.0, scale=0.85, z_lift_mm=16.0, x_center_mm=400.0, y_center_mm=0.0, max_chars_per_line=6) -> dict:
 """Ghép nhanh chuỗi tiếng Việt có dấu thành quỹ đạo D2 (P, RPY) chuẩn RealtimeGonApp & validate_excel_trajectory."""
 import os as _os, unicodedata as _ud
 if text is None or not str(text).strip():
  raise ValueError('Văn bản ghép chữ không được để trống')
 sc, sp_mm, lsp_mm, z_lift, xc, yc = (float(scale), float(spacing_mm), float(line_spacing_mm), float(z_lift_mm), float(x_center_mm), float(y_center_mm))
 if not all(math.isfinite(v) for v in (sc, sp_mm, lsp_mm, z_lift, xc, yc)) or sc <= 0.0 or sp_mm <= 0.0 or lsp_mm <= 0.0:
  raise ValueError('Thông số ghép chữ (scale, spacing_mm, line_spacing_mm, z_lift_mm) phải hữu hạn và dương')
 l_dir = _DEFAULT_LETTER_DIR if letter_dir is None else _os.fspath(letter_dir)
 if not _os.path.isdir(l_dir):
  raise ValueError(f'Không tìm thấy thư mục chữ mẫu: {l_dir}')
 avail = {_ud.normalize('NFC', fn[:-5]).upper(): _os.path.join(l_dir, fn) for fn in _os.listdir(l_dir) if fn.lower().endswith('.xlsx') and not fn.startswith('~$')}
 max_cpl = int(max_chars_per_line) if (max_chars_per_line is not None and int(max_chars_per_line) > 0) else 0
 lines = []
 for raw_ln in _ud.normalize('NFC', str(text)).replace('\r\n', '\n').replace('\r', '\n').split('\n'):
  ln_s = ' '.join(raw_ln.strip().split())
  if not ln_s:
   continue
  if max_cpl <= 0 or len(ln_s) <= max_cpl:
   lines.append(ln_s)
   continue
  cur = ''
  for word in ln_s.split(' '):
   if cur and len(cur) + 1 + len(word) <= max_cpl:
    cur += ' ' + word
   else:
    if cur:
     lines.append(cur)
     cur = ''
    for k0 in range(0, len(word), max_cpl):
     chunk = word[k0:k0 + max_cpl]
     if k0 + max_cpl < len(word):
      lines.append(chunk)
     else:
      cur = chunk
  if cur:
   lines.append(cur)
 if not lines:
  raise ValueError('Văn bản ghép chữ không chứa ký tự hợp lệ')
 letters_used, missing_chars, blocks = ([], [], [])
 step_x, step_y = (lsp_mm * sc, sp_mm * sc)
 for li, ln in enumerate(lines):
  x_line = xc + ((len(lines) - 1) * 0.5 - li) * step_x
  for ci, ch in enumerate(ln):
   if ch == ' ':
    continue
   y_cur = yc + ((len(ln) - 1) * 0.5 - ci) * step_y
   up = _ud.normalize('NFC', ch.upper())
   if up == 'Đ':
    base_ch, tone_name = ('Đ', None)
   else:
    tone_name = None
    b_parts = []
    for cp in _ud.normalize('NFD', up):
     if cp in _TONE_MARK_FILES:
      tone_name = _TONE_MARK_FILES[cp]
     else:
      b_parts.append(cp)
    base_ch = _ud.normalize('NFC', ''.join(b_parts))
   b_path = avail.get(base_ch)
   if b_path is None:
    missing_chars.append(ch)
    continue
   gb = _load_glyph_xlsx(b_path, is_diacritic=False)
   bp, br = (gb['P'].copy(), gb['RPY'].copy())
   bp[:, 0] = x_line + (bp[:, 0] - gb['cx']) * sc
   bp[:, 1] = y_cur + (bp[:, 1] - gb['cy']) * sc
   bp[:, 2] = np.minimum(bp[:, 2], z_lift)
   blocks.append((bp, br))
   letters_used.append(base_ch)
   if tone_name is not None:
    t_path = avail.get(tone_name)
    if t_path is None:
     missing_chars.append(tone_name)
     continue
    gd = _load_glyph_xlsx(t_path, is_diacritic=True)
    bw = bp[:, 2] <= 0.5
    if not bool(np.any(bw)):
     bw = np.ones(len(bp), dtype=bool)
    bx0, bx1 = (float(np.min(bp[bw, 0])), float(np.max(bp[bw, 0])))
    by_mid = 0.5 * (float(np.min(bp[bw, 1])) + float(np.max(bp[bw, 1])))
    if tone_name == 'DAU_NANG':
     dsc = min((10.5 * sc) / gd['h'], (12.0 * sc) / gd['w'])
     dx_tgt = bx0 - 4.0 * sc - 0.5 * gd['h'] * dsc
    else:
     dsc = min((15.0 * sc) / gd['h'], (26.0 * sc) / gd['w'])
     dx_tgt = bx1 + 4.0 * sc + 0.5 * gd['h'] * dsc
    dp, dr = (gd['P'].copy(), gd['RPY'].copy())
    dp[:, 0] = dx_tgt + (dp[:, 0] - gd['cx']) * dsc
    dp[:, 1] = by_mid + (dp[:, 1] - gd['cy']) * dsc
    dp[:, 2] = np.minimum(dp[:, 2], z_lift)
    blocks.append((dp, dr))
    letters_used.append(tone_name)
 if not blocks:
  raise ValueError(f'Không tìm thấy ký tự mẫu nào cho chuỗi {text!r} (thiếu: {missing_chars})')
 out_p, out_r = ([], [])
 def _add(pt_xyz, pt_rpy):
  if out_p:
   lp, lr = (out_p[-1], out_r[-1])
   if (abs(lp[0] - pt_xyz[0]) <= 1e-06 and abs(lp[1] - pt_xyz[1]) <= 1e-06 and abs(lp[2] - pt_xyz[2]) <= 1e-06
       and abs(lr[0] - pt_rpy[0]) <= 1e-06 and abs(lr[1] - pt_rpy[1]) <= 1e-06 and abs(lr[2] - pt_rpy[2]) <= 1e-06):
    return
  out_p.append([float(pt_xyz[0]), float(pt_xyz[1]), float(pt_xyz[2])])
  out_r.append([float(pt_rpy[0]), float(pt_rpy[1]), float(pt_rpy[2])])
 p_f, r_f = (blocks[0][0][0], blocks[0][1][0])
 if float(p_f[2]) < z_lift - 1.0:
  _add((p_f[0], p_f[1], z_lift), r_f)
 for bi, (gp, gr) in enumerate(blocks):
  if bi > 0:
   p0, r0, p1, r1 = (out_p[-1], out_r[-1], gp[0], gr[0])
   dr_a = [((float(r1[k]) - float(r0[k]) + 180.0) % 360.0) - 180.0 for k in range(3)]
   for fr in (0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0):
    _add((p0[0] + fr * (float(p1[0]) - p0[0]), p0[1] + fr * (float(p1[1]) - p0[1]), z_lift), (r0[0] + fr * dr_a[0], r0[1] + fr * dr_a[1], r0[2] + fr * dr_a[2]))
  for px, pr in zip(gp, gr):
   _add(px, pr)
 if out_p[-1][2] < z_lift - 1.0:
  _add((out_p[-1][0], out_p[-1][1], z_lift), out_r[-1])
 p_arr, rpy_arr = (np.asarray(out_p, dtype=np.float64), np.asarray(out_r, dtype=np.float64))
 if len(p_arr) < 2:
  raise ValueError('Quỹ đạo ghép chữ cần ít nhất 2 điểm hợp lệ')
 r_max = float(np.max(np.hypot(p_arr[:, 0], p_arr[:, 1])))
 if r_max > 680.0:
  raise ValueError(f'Quỹ đạo ghép chữ vượt tầm với vùng làm việc (r_max={r_max:.1f} mm > 680.0 mm); giảm scale hoặc số ký tự/dòng')
 return {
  'worksheet': 'QUY_DAO', 'xyz_columns': ('x (mm)', 'y (mm)', 'z (mm)'),
  'P': p_arr, 'RPY': rpy_arr, 'input_P': p_arr, 'input_RPY': rpy_arr,
  'input_rows': list(range(2, 2 + len(p_arr))), 'removed_duplicate_rows': [],
  'composed_text': str(text), 'letters_used': letters_used, 'missing_chars': missing_chars,
 }


def __getattr__(name):
 if name == 'MOVE_STRUCT_DTYPE':
  val = _get_move_struct_dtype()
  globals()['MOVE_STRUCT_DTYPE'] = val
  return val
 if name in ('csv', 'hashlib', 'io', 'json', 'mmap'):
  import importlib
  m = importlib.import_module(name)
  globals()[name] = m
  return m
 if name == 'Path':
  from pathlib import Path
  globals()['Path'] = Path
  return Path
 raise AttributeError(f'module {__name__!r} has no attribute {name!r}')
