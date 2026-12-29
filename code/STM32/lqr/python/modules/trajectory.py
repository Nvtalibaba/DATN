# v541
"""6-DOF real-robot trajectory planner, RAM-cached D2/d/d2/d1/d3 scheduler, 0 drift."""
import math
from .thong_so_robot import (
    Q_MIN_DO as _TS_Q_MIN_DO, Q_MAX_DO as _TS_Q_MAX_DO, Q_HOME_DO as _TS_Q_HOME_DO, GEAR_RATIOS as _TS_GEAR_RATIOS,
    MOTOR_PULSES_PER_REV as _TS_MOTOR_PULSES_PER_REV, DEFAULT_MOTOR_RPS as _TS_DEFAULT_MOTOR_RPS,
    DEFAULT_MOTOR_ACCEL_RPS2 as _TS_DEFAULT_MOTOR_ACCEL_RPS2, SAFE_MOTOR_RPS_45V as _TS_SAFE_MOTOR_RPS_45V,
    SAFE_MOTOR_ACCEL_RPS2_45V as _TS_SAFE_MOTOR_ACCEL_RPS2_45V, JOINT_REF_INERTIA_KGM2 as _TS_JOINT_REF_INERTIA_KGM2,
    GEARBOX_RATED_TR_NM as _TS_GEARBOX_RATED_TR_NM, HARMONIC_F_NOM_HZ as _TS_HARMONIC_F_NOM_HZ,
    HARMONIC_ZETA as _TS_HARMONIC_ZETA, PVT_MAX_STEP_HZ as _TS_PVT_MAX_STEP_HZ, PVT_SLOT_US as _TS_PVT_SLOT_US,
    PVT_VEL_SCALE as _TS_PVT_VEL_SCALE, STEP_LIMIT_HZ, infer_ppr_vec_from_scales as _infer_ppr_vec_from_scales,
    make_lazy_np, normalize_motor_ppr, step_scales, get_q_limit_arrays, lru_get as _lru_get, lru_put as _lru_put,
)
np = make_lazy_np(globals())
_Q_MIN_DO_ARR = _Q_MAX_DO_ARR = _Q_MIN_DO_TOL = _Q_MAX_DO_TOL = _MOVE_STRUCT_DTYPE = None
def _get_q_limit_arrays():
 global _Q_MIN_DO_ARR, _Q_MAX_DO_ARR, _Q_MIN_DO_TOL, _Q_MAX_DO_TOL
 if _Q_MIN_DO_ARR is None:
  _Q_MIN_DO_ARR, _Q_MAX_DO_ARR = get_q_limit_arrays(np)
  _Q_MIN_DO_TOL, _Q_MAX_DO_TOL = _Q_MIN_DO_ARR - 1e-12, _Q_MAX_DO_ARR + 1e-12
  for _a in (_Q_MIN_DO_TOL, _Q_MAX_DO_TOL): _a.setflags(write=False)
 return (_Q_MIN_DO_ARR, _Q_MAX_DO_ARR, _Q_MIN_DO_TOL, _Q_MAX_DO_TOL)
def _cs0_f(a):
 out = np.empty(len(a) + 1, dtype=np.float64)
 out[0] = 0.0
 np.cumsum(a, out=out[1:])
 return out
def _n3(v): return math.hypot(float(v[0]), float(v[1]), float(v[2]))
def _perp_dist_3d(v1, vx, fb, eps=1e-12):
 dx_s = _n3(vx)
 return (_n3((v1[1] * vx[2] - v1[2] * vx[1], v1[2] * vx[0] - v1[0] * vx[2], v1[0] * vx[1] - v1[1] * vx[0])) / dx_s) if dx_s > eps else fb
def _split_phase_seg_counts(t_col, t_p1, t_p2):
 n_seg = len(t_col) - 1
 sc1 = max(1, min(n_seg - 2, int(np.searchsorted(t_col[1:], t_p1 + 1e-09, side='right'))))
 sc2 = max(1, min(n_seg - sc1 - 1, int(np.searchsorted(t_col[1:], t_p1 + t_p2 + 1e-09, side='right')) - sc1))
 return (sc1, sc2, max(1, n_seg - sc1 - sc2))
def _interp_rows_1d(x_new, x_grid, y_2d):
 """Vectorized 1-searchsorted multi-column linear interpolation on monotonic x_grid."""
 idx = np.clip(np.searchsorted(x_grid, x_new, side='right') - 1, 0, len(x_grid) - 2)
 t = np.clip((x_new - x_grid[idx]) / np.maximum(x_grid[idx + 1] - x_grid[idx], 1e-12), 0.0, 1.0)[:, None]
 return y_2d[idx] + t * (y_2d[idx + 1] - y_2d[idx])
def _hermite_v_extrema_mask(v0, v1, v_avg, dp, lim_2d, *, rev_tol=1e-06):
 """Compute Hermite cubic coefficients (c2, c3), interior-extrema mask, v_ext & violation mask."""
 c2, c3 = 3.0 * v_avg - 2.0 * v0 - v1, v0 + v1 - 2.0 * v_avg
 hc3 = np.abs(c3) > 1e-09
 sc3 = np.where(hc3, c3, 1.0)
 ust = np.where(hc3, -c2 / (3.0 * sc3), -1.0)
 in_ext = hc3 & (ust > 0.0) & (ust < 1.0)
 v_ext = np.where(in_ext, v0 - (c2 * c2) / (3.0 * sc3), v_avg)
 bad_ext = in_ext & ((np.abs(v_ext) > lim_2d) | ((dp > 0) & (v_ext < -rev_tol)) | ((dp < 0) & (v_ext > rev_tol)))
 return c2, c3, in_ext, v_ext, bad_ext
def _compute_safety_metrics(pts_arr):
 """Compute manipulability & workspace clearance summary dict shared by excel_cycle & retime_phases."""
 from . import dh_nghich as _dhn, trajectory_legacy as _tl
 w_arr, wc = _dhn.compute_manipulability_batch(pts_arr[:, 1:], degrees=True), _tl.check_trajectory_workspace_clearance(pts_arr)
 return {'min_manipulability': float(np.min(w_arr)) if len(w_arr) else 0.0, 'min_tcp_z_mm': wc['min_tcp_z_mm'], 'min_elbow_z_mm': wc['min_elbow_z_mm'], 'min_base_clearance_mm': wc['min_base_clearance_mm'], 'workspace_clearance_ok': wc['ok'],}
def _q_lim_pair():
 from .thong_so_robot import Q_MIN_DO, Q_MAX_DO
 qmn_c, qmx_c, qmn_t, qmx_t = _get_q_limit_arrays()
 qmn = qmn_c if (Q_MIN_DO is _TS_Q_MIN_DO) else np.asarray(Q_MIN_DO, dtype=np.float64)
 qmx = qmx_c if (Q_MAX_DO is _TS_Q_MAX_DO) else np.asarray(Q_MAX_DO, dtype=np.float64)
 return qmn, qmx, (qmn_t if (Q_MIN_DO is _TS_Q_MIN_DO) else qmn - 1e-12), (qmx_t if (Q_MAX_DO is _TS_Q_MAX_DO) else qmx + 1e-12)
def _parse_pos_float(val, msg, *, allow_zero=False):
 if val is None or isinstance(val, bool): raise ValueError(msg)
 try: fv = float(val.strip().replace(',', '.')) if isinstance(val, str) else float(val)
 except (TypeError, ValueError, OverflowError) as exc: raise ValueError(msg) from exc
 if not math.isfinite(fv) or (fv < 0.0 if allow_zero else fv <= 0.0): raise ValueError(msg)
 return fv
def _arr_to_pts(t_col, q_mat): return list(zip(t_col.tolist(), *q_mat.T.tolist()))
def _build_or_repair_segs(t_col, q_mat, scales, rates, accels, allow_hw, *, endpoints=None, dt_us_in=None, on_ok=None):
 """Convert (t_col, q_mat) to MOVE segments, attempting quantized DP repair once on MotionLimitError."""
 def _try_segs(q_m):
  pts = _arr_to_pts(t_col, q_m)
  segs = list(to_segments(pts, scales, max_rate=rates, max_accel=accels, allow_above_hardware=allow_hw))
  if on_ok is not None: on_ok(q_m)
  return pts, segs, q_m, None
 try: return _try_segs(q_mat)
 except MotionLimitError as exc_first:
  dt_u = np.rint(np.diff(t_col) * 1000000.0).astype(np.int64) if dt_us_in is None else dt_us_in
  rep_ang, _, rep_ok = _repair_quantized_targets_and_angles(q_mat, np.asarray(scales, dtype=np.float64), dt_u, rates, accels)
  if rep_ok:
   rep_ang = np.asarray(rep_ang, dtype=np.float64).copy()
   if endpoints is not None: rep_ang[0], rep_ang[-1] = endpoints
   try: return _try_segs(rep_ang)
   except MotionLimitError: pass
  return None, None, None, exc_first
def _get_move_struct_dtype():
 global _MOVE_STRUCT_DTYPE
 if _MOVE_STRUCT_DTYPE is None: _MOVE_STRUCT_DTYPE = np.dtype([('interval_us', '<u4'), ('steps', '<i4', (6,))])
 return _MOVE_STRUCT_DTYPE
_CACHE_EXCEL_RAW_IK_OK = {}
_IK_GEOM_LRU_CACHE = {}
_MAX_IK_GEOM_CACHE = 8
_MAX_EXCEL_KINEMATICS_CACHE = 16
_PACK_BLAKE_HDR = None
_BLAKE2B_FN = None
def _digest_arrays_blake2b(*arrays, extra=()):
 """Zero-copy 16-byte BLAKE2b digest."""
 global _PACK_BLAKE_HDR, _BLAKE2B_FN
 if _PACK_BLAKE_HDR is None:
  import struct as _st
  from _blake2 import blake2b as _b2
  _PACK_BLAKE_HDR, _BLAKE2B_FN = _st.Struct('<BQQ').pack, _b2
 _pack_hdr = _PACK_BLAKE_HDR
 h = _BLAKE2B_FN(digest_size=16)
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
  self.kind, self.axis, self.stamp, self.actual, self.limit, self.phase = kind, int(axis), float(stamp), float(actual), float(limit), phase
  self.violated_axes = tuple(violated_axes) if violated_axes is not None else (self.axis,)
  self.violated_phases = tuple(violated_phases) if violated_phases is not None else ((phase,) if phase else ())
  self.phase_violations = dict(phase_violations) if phase_violations else {}
  label = 'Tốc độ STEP' if kind == 'rate' else 'Độ đổi tốc độ STEP giữa hai đoạn'
  prefix, phase_tag = (f'{detail} — ' if detail else ''), (f', đoạn {phase}' if phase else '')
  super().__init__(f'{prefix}Trục {axis}{phase_tag}, t={stamp:.3f} s: {label} {actual:.0f} STEP/s vượt mức {limit:.0f}. Kiểm tra giới hạn motor đã nhập và bước lấy mẫu d1.')
PLANNING_ACCEL_LIMIT = 20000
_PVT_HW_MAX_RATE_HZ = (200000.0, 200000.0, 200000.0, 50000.0, 50000.0, 50000.0)
MOTOR_STEP_PULSES_PER_REV = float(_TS_MOTOR_PULSES_PER_REV)
_INV_MOTOR_STEP_PULSES_PER_REV = 1.0 / MOTOR_STEP_PULSES_PER_REV
def _check_firmware_caps(rate_limits, accel_limits, _inv_pulses=_INV_MOTOR_STEP_PULSES_PER_REV, _accel_lim=PLANNING_ACCEL_LIMIT):
 """Reject requests the MOVE firmware cannot."""
 for vals, cap, tag, unit in ((rate_limits, 50000.0, 'vận tốc', 'vòng/s'), (accel_limits, float(_accel_lim), 'gia tốc', 'vòng/s²')):
  for axis, value in enumerate(vals, 1):
   if value > cap:
    u_s = 'STEP/s' if unit == 'vòng/s' else 'STEP/s²'
    raise ValueError(f'Trục {axis}: giới hạn {tag} nhập {value * _inv_pulses:.6g} {unit} ({value:.6g} {u_s}) vượt trần firmware {cap * _inv_pulses:.6g} {unit} ({cap:.0f} {u_s}) (Firmware v31 limits); không lập lịch hoặc gửi quỹ đạo. Trần này là giới hạn phần mềm, chưa phải giới hạn driver đã đo.')
def _axis_limits(values, name):
 _f64 = np.float64
 limits = values if isinstance(values, np.ndarray) and values.dtype == _f64 else np.asarray(values, dtype=_f64)
 if limits.ndim == 0: limits = np.full(6, float(limits), dtype=_f64)
 if limits.shape != (6,) or not np.all(np.isfinite(limits)) or np.any(limits <= 0): raise ValueError(f'{name} cần là số dương hoặc đủ 6 trục')
 return limits
def load_csv(path, _isfinite=math.isfinite):
 """Load 6-DOF joint trajectory CSV with strict finite & monotonic t_s."""
 import csv
 points, required = [], ('t_s', 'q1_deg', 'q2_deg', 'q3_deg', 'q4_deg', 'q5_deg', 'q6_deg')
 with open(path, newline='', encoding='utf-8-sig') as stream:
  hdr = stream.readline()
  is_semi = (';' in hdr and hdr.count(';') >= 6)
  stream.seek(0)
  reader = csv.DictReader(stream, delimiter=';' if is_semi else ',')
  if reader.fieldnames: reader.fieldnames = [fn.strip() for fn in reader.fieldnames]
  if not set(required).issubset(reader.fieldnames or ()): raise ValueError('Cần cột: CSV needs t_s,q1_deg,...,q6_deg')
  for r_idx, row in enumerate(reader, 2):
   vals = []
   for name in required:
    raw_v = row.get(name)
    if raw_v is None or not str(raw_v).strip(): raise ValueError(f'CSV dòng {r_idx}: thiếu cột {name}')
    s_val = str(raw_v).strip()
    if is_semi: s_val = s_val.replace(',', '.')
    try: fv = float(s_val)
    except (TypeError, ValueError) as exc: raise ValueError(f'CSV dòng {r_idx}: cột {name} không phải số hợp lệ ({raw_v!r})') from exc
    if not _isfinite(fv): raise ValueError(f'CSV dòng {r_idx}: nonfinite trajectory')
    vals.append(fv)
   values = tuple(vals)
   if points and values[0] <= points[-1][0]: raise ValueError('time must increase')
   points.append(values)
 if len(points) < 2 or points[0][0] != 0: raise ValueError('need >=2 points, starting at t=0')
 return points
def _check_step_rate_accel_limits(targets, intervals, pts_t, rate_limits, accel_limits):
 """Validate integer STEP rate & delta-rate allowance across all 6 axes (shared by to_segments/retime)."""
 intervals_col = intervals[:, None]
 rates = np.diff(targets, axis=0) * (1000000.0 / intervals_col)
 abs_rates = np.abs(rates)
 if np.any(bad_r := abs_rates > rate_limits + 1e-09):
  idx, ax = np.where(bad_r)
  k, a = int(idx[0]), int(ax[0])
  raise MotionLimitError('rate', a + 1, pts_t[k + 1], float(abs_rates[k, a]), rate_limits[a])
 allowance = accel_limits * (intervals_col * 1e-06) + (1000000.0 / intervals_col)
 allowance_tol = allowance + 1e-09
 delta_rates = np.empty_like(rates)
 delta_rates[0] = rates[0]
 if len(rates) > 1: delta_rates[1:] = np.diff(rates, axis=0)
 abs_delta = np.abs(delta_rates)
 if np.any(bad_a := abs_delta > allowance_tol):
  idx, ax = np.where(bad_a)
  k, a = int(idx[0]), int(ax[0])
  raise MotionLimitError('acceleration', a + 1, pts_t[k + 1], float(abs_delta[k, a]), allowance[k, a])
 if np.any(bad_e := abs_rates[-1] > allowance_tol[-1]):
  ax = int(np.where(bad_e)[0][0])
  raise MotionLimitError('acceleration', ax + 1, pts_t[-1], float(abs_rates[-1, ax]), allowance[-1, ax])
def to_segments(points, steps_per_degree, max_rate=50000, max_accel=20000, *, allow_above_hardware=False, validate_only=False, _isfinite=math.isfinite):
 """Convert joint-space trajectory to firmware MOVE segments (batch .tolist() zero-overhead yield)."""
 if len(steps_per_degree) != 6 or any(not _isfinite(x) or x <= 0 for x in steps_per_degree): raise ValueError('calibration required')
 rate_limits, accel_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP'), _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 if not allow_above_hardware: _check_firmware_caps(rate_limits, accel_limits)
 try: pts = np.asarray(points, dtype=np.float64)
 except (ValueError, TypeError):
  try: pts = np.asarray(list(points), dtype=np.float64)
  except (ValueError, TypeError) as exc: raise ValueError('need time and six finite joint angles') from exc
 if pts.ndim != 2 or pts.shape[1] != 7:
  if pts.size == 0: return
  raise ValueError('need time and six finite joint angles')
 if not np.all(np.isfinite(pts)): raise ValueError('need time and six finite joint angles')
 if len(pts) >= 1 and pts[0, 0] != 0: raise ValueError('trajectory must start at t=0')
 q_min_arr, q_max_arr, q_min_tol, q_max_tol = _q_lim_pair()
 if np.any(pts[:, 1:] < q_min_tol) or np.any(pts[:, 1:] > q_max_tol): raise ValueError('joint limit exceeded in source model')
 if len(pts) < 2: return
 scales = steps_per_degree if isinstance(steps_per_degree, np.ndarray) and steps_per_degree.dtype == np.float64 else np.asarray(steps_per_degree, dtype=np.float64)
 targets_f = np.rint(np.clip(pts[:, 1:], q_min_arr, q_max_arr) * scales)
 if np.any(targets_f < -2147483648.0) or np.any(targets_f > 2147483647.0): raise ValueError('STEP target outside int32')
 intervals_f = np.rint(np.diff(pts[:, 0]) * 1000000.0)
 if np.any(intervals_f < 2000.0) or np.any(intervals_f > 60000.0) or np.any(intervals_f % 10.0 != 0.0): raise ValueError('segment duration must be 2..60 ms on a 10 us grid')
 targets, intervals = targets_f.astype(np.int64), intervals_f.astype(np.int64)
 _check_step_rate_accel_limits(targets, intervals, pts[:, 0], rate_limits, accel_limits)
 if not validate_only: yield from zip(intervals.tolist(), map(tuple, targets[1:].tolist()))
def _repair_quantized_targets_and_angles(angles, scales_arr, intervals_us, rate_limits, accel_limits, *, cont_steps=None, targets=None, update_angles=True, check_cont_after=False):
 """Repair quantized second-difference spikes across violating axes while preserving endpoints (0 pulse drift)."""
 cont = cont_steps if cont_steps is not None else np.asarray(angles, dtype=np.float64) * scales_arr
 N = len(cont)
 targ_orig = targets if targets is not None else np.rint(cont).astype(np.int64)
 if N < 3: return (angles, targ_orig, True)
 dt_arr = np.full(N - 1, float(intervals_us) * 1e-06, dtype=np.float64) if isinstance(intervals_us, (int, float, np.integer, np.floating)) else np.asarray(intervals_us, dtype=np.float64) * 1e-06
 inv_dt = 1.0 / dt_arr
 rates, rate_tol = np.diff(targ_orig, axis=0) * inv_dt[:, None], rate_limits + 1e-09
 allow_mat = accel_limits[None, :] * dt_arr[:, None] + inv_dt[:, None] + 1e-09
 bad_axes = np.flatnonzero(np.any(np.abs(rates) > rate_tol[None, :], axis=0) | (np.abs(rates[0]) > allow_mat[0]) | (np.abs(rates[-1]) > allow_mat[-1]) | np.any(np.abs(np.diff(rates, axis=0)) > allow_mat[1:], axis=0))
 if len(bad_axes) == 0: return (angles, targ_orig, True)
 q_min_use, q_max_use, _, _ = _q_lim_pair()
 targ_rep = targ_orig.copy()
 ang_out = np.asarray(angles, dtype=np.float64).copy() if (update_angles and angles is not None) else angles
 from .trajectory_legacy import _repair_quantized_axis_dp as _dp_ax
 for ax in (int(a) for a in bad_axes):
  ymin, ymax = math.ceil(float(q_min_use[ax]) * float(scales_arr[ax]) - 1e-12), math.floor(float(q_max_use[ax]) * float(scales_arr[ax]) + 1e-12)
  y_ax, ok = _dp_ax(cont[:, ax], targ_orig[:, ax], inv_dt, allow_mat[:, ax], float(rate_tol[ax]), ymin, ymax)
  if not ok: return (angles, targ_orig, False)
  targ_rep[:, ax] = y_ax
  if update_angles and ang_out is not None and len(diff_idx := np.flatnonzero(y_ax != targ_orig[:, ax])):
   y_f_all = y_ax.astype(np.float64)
   q_min_step = np.clip(cont[diff_idx, ax], y_f_all[diff_idx] - 0.499, y_f_all[diff_idx] + 0.499)
   if N >= 12 and len(diff_idx) < N // 3:
    shift_ax = np.zeros(N, dtype=np.float64)
    for _di, _qms in zip(diff_idx, q_min_step):
     _sh = float(_qms - cont[int(_di), ax])
     for _off, _w in zip(range(-4, 5), (0.06, 0.22, 0.50, 0.80, 1.00, 0.80, 0.50, 0.22, 0.06)):
      _jj = int(_di) + _off
      if 1 <= _jj <= N - 2 and abs(_w * _sh) > abs(shift_ax[_jj]): shift_ax[_jj] = _w * _sh
    cont_sm = np.clip(cont[:, ax] + shift_ax, y_f_all - 0.499, y_f_all + 0.499)
    cont_sm[diff_idx], cont_sm[0], cont_sm[-1] = q_min_step, cont[0, ax], cont[-1, ax]
    cr_sm = np.diff(cont_sm) * inv_dt
    if not (np.any(np.abs(cr_sm[0]) > allow_mat[0, ax]) or np.any(np.abs(cr_sm[-1]) > allow_mat[-1, ax]) or (len(cr_sm) > 1 and np.any(np.abs(np.diff(cr_sm)) > allow_mat[1:, ax]))):
     ang_out[:, ax] = np.clip(cont_sm / float(scales_arr[ax]), float(q_min_use[ax]), float(q_max_use[ax]))
     continue
   ang_out[diff_idx, ax] = np.clip(q_min_step / float(scales_arr[ax]), float(q_min_use[ax]), float(q_max_use[ax]))
 if check_cont_after:
  cont_chk = cont.copy()
  if np.any(cm := targ_rep != targ_orig):
   tf = targ_rep.astype(np.float64)
   cont_chk[cm] = np.clip(cont[cm], tf[cm] - 0.499, tf[cm] + 0.499)
  cr_chk = np.diff(cont_chk, axis=0) * inv_dt[:, None]
  if np.any(np.abs(cr_chk[0]) > allow_mat[0]) or np.any(np.abs(cr_chk[-1]) > allow_mat[-1]) or (len(cr_chk) > 1 and np.any(np.abs(np.diff(cr_chk, axis=0)) > allow_mat[1:])): return (angles, targ_orig, False)
 return (ang_out, targ_rep, True)
def fit_timing(points, scales=None, max_points=250000, interval_us=30000, max_duration_s=None, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, *, allow_above_hardware=False, motor_ppr=None, pulses_per_rev=None, v_max_rps=None, a_max_rps2=None, max_step_hz=None, _ceil=math.ceil):
 """Find the first feasible uniform timing of a trajectory."""
 source = points if isinstance(points, np.ndarray) and points.dtype == np.float64 else np.asarray(points, dtype=np.float64)
 if source.ndim != 2 or source.shape[1] != 7 or len(source) < 2 or (not np.all(np.isfinite(source))) or (source[0, 0] != 0) or np.any(np.diff(source[:, 0]) <= 0): raise ValueError('Quỹ đạo cần ít nhất hai điểm và thời gian tăng từ 0')
 if not 2000 <= interval_us <= 60000 or interval_us % 10: raise ValueError('Bước lấy mẫu phải từ 2 đến 60 ms và chia hết cho 10 us')
 minimum_segments = max(1, _ceil(source[-1, 0] * 1000000 / interval_us))
 if scales is None: scales = step_scales(motor_ppr if motor_ppr is not None else pulses_per_rev)
 scales_array = scales if isinstance(scales, np.ndarray) and scales.dtype == np.float64 else np.asarray(scales, dtype=np.float64)
 if scales_array.shape != (6,) or not np.all(np.isfinite(scales_array)) or np.any(scales_array <= 0): raise ValueError('calibration required')
 q_min_fit, q_max_fit, _, _ = _q_lim_pair()
 if np.any(source[:, 1:] < q_min_fit) or np.any(source[:, 1:] > q_max_fit): raise ValueError('joint limit exceeded in source model')
 rate_limits, accel_limits, _, _, allow_above_hardware = _resolve_effective_limits_and_ppr(max_rate, max_accel, scales=scales_array, pulses_per_rev=pulses_per_rev, motor_ppr=motor_ppr, allow_above_hardware=allow_above_hardware, v_max_rps=v_max_rps, a_max_rps2=a_max_rps2, max_step_hz=max_step_hz)
 allowance = accel_limits * interval_us / 1000000 + 1000000.0 / interval_us
 src_t, src_q = np.ascontiguousarray(source[:, 0], dtype=np.float64), np.ascontiguousarray(source[:, 1:], dtype=np.float64)
 dt_src_arr = src_t[1:] - src_t[:-1]
 inv_dt_src, dq_src, n_seg_src, src_t_end = 1.0 / dt_src_arr, src_q[1:] - src_q[:-1], len(src_t) - 2, float(src_t[-1])
 _dt_src0 = float(dt_src_arr[0])
 _src_t_uniform = bool(len(dt_src_arr) >= 2 and _dt_src0 > 0.0 and float(np.max(np.abs(dt_src_arr - _dt_src0))) <= 1e-09)
 _inv_dt_src0 = (1.0 / _dt_src0) if _src_t_uniform else 0.0
 dt_s, inv_dt_s, rate_step_cap, allowance_tol = interval_us / 1000000.0, 1000000.0 / interval_us, rate_limits * interval_us, allowance + 1e-09
 cont_allowance_tol, cont_rate_tol = allowance_tol[None, :], (rate_limits + inv_dt_s + 1e-09)[None, :]
 def _interp_src_q(seg_cnt):
  if _src_t_uniform:
   pos_u = np.arange(seg_cnt + 1, dtype=np.float64) * ((src_t_end / seg_cnt) * _inv_dt_src0)
   idx, alpha = np.clip(pos_u.astype(np.intp), 0, n_seg_src), np.clip(pos_u - np.clip(pos_u.astype(np.intp), 0, n_seg_src), 0.0, 1.0)
  else:
   ot = np.arange(seg_cnt + 1, dtype=np.float64) * (src_t_end / seg_cnt)
   idx = np.clip(np.searchsorted(src_t, ot, side='right') - 1, 0, n_seg_src)
   alpha = np.clip((ot - src_t[idx]) * inv_dt_src[idx], 0.0, 1.0)
  ang = src_q[idx] + alpha[:, None] * dq_src[idx]
  ang[0], ang[-1] = src_q[0], src_q[-1]
  return ang
 def checked_candidate(seg_cnt):
  if seg_cnt + 1 > max_points: raise ValueError(f'Tự tính T cần quá {max_points} mẫu; kiểm tra lại đường đi hoặc tỉ số STEP/độ')
  buf = _interp_src_q(seg_cnt)
  buf *= scales_array
  cr = (buf[1:] - buf[:-1]) * inv_dt_s
  if np.any(np.abs(cr[0]) > cont_allowance_tol) or np.any(np.abs(cr[-1]) > cont_allowance_tol) or (len(cr) > 1 and np.any(np.abs(cr[1:] - cr[:-1]) > cont_allowance_tol)): return False
  targets = np.rint(buf).astype(np.int64)
  deltas = targets[1:] - targets[:-1]
  rates = deltas * inv_dt_s
  if np.any(np.abs(deltas) * 1000000 > rate_step_cap) or np.any(np.abs(rates[0]) > allowance_tol) or np.any(np.abs(rates[-1]) > allowance_tol) or (len(rates) > 1 and np.any(np.abs(rates[1:] - rates[:-1]) > allowance_tol)):
   if np.any(np.abs(cr) > cont_rate_tol): return False
   return _repair_quantized_targets_and_angles(None, scales_array, interval_us, rate_limits, accel_limits, cont_steps=buf, targets=targets, update_angles=False, check_cont_after=True)[2]
  return True
 smart_start = max(minimum_segments, estimate_phase_bottleneck_bounds_fast(source, scales_array, max_rate=rate_limits, max_accel=accel_limits, interval_us=interval_us, safety_factor=0.75)['min_segments_safe'])
 if max_duration_s is not None:
  if not math.isfinite(max_duration_s) or max_duration_s <= 0: raise ValueError('Giới hạn thời gian tìm lịch phải dương')
  upper = min(max_points - 1, math.floor(max_duration_s * 1000000 / interval_us))
  if upper < minimum_segments or not checked_candidate(upper): raise ValueError('Không có lịch ngắn hơn ứng viên hiện tại')
  if smart_start > upper: smart_start = minimum_segments
  elif smart_start > minimum_segments and checked_candidate(smart_start): upper, smart_start = smart_start, minimum_segments
 else:
  if smart_start >= max_points: smart_start = minimum_segments
  if smart_start > minimum_segments and checked_candidate(smart_start): upper, smart_start = smart_start, minimum_segments
  else:
   if smart_start > minimum_segments:
    if smart_start >= max_points - 1: raise ValueError(f'Tự tính T cần quá {max_points} mẫu; kiểm tra lại đường đi hoặc tỉ số STEP/độ')
    smart_start, upper, step = smart_start + 1, min(max_points - 1, smart_start + 1), 2
   else: upper, step = smart_start, 1
   while not checked_candidate(upper):
    if upper >= max_points - 1: raise ValueError(f'Tự tính T cần quá {max_points} mẫu; kiểm tra lại đường đi hoặc tỉ số STEP/độ')
    smart_start, upper, step = upper + 1, min(max_points - 1, upper + step), min(step * 2, 4096)
 lo_b, hi_b = smart_start, upper
 while lo_b < hi_b:
  mid_b = (lo_b + hi_b) // 2
  if checked_candidate(mid_b): hi_b = mid_b
  else: lo_b = mid_b + 1
 best = next((c for c in range(max(smart_start, hi_b - 4), hi_b) if checked_candidate(c)), hi_b)
 if best + 1 > max_points: raise ValueError(f'Tự tính T cần quá {max_points} mẫu; kiểm tra lại đường đi hoặc tỉ số STEP/độ')
 times = np.arange(best + 1, dtype=np.float64) * dt_s
 if abs(best * dt_s - src_t_end) <= 1e-09 and len(src_t) == best + 1 and float(np.max(np.abs(src_t - times))) <= 1e-09: angles = src_q.copy()
 elif abs(best * dt_s - src_t_end) <= 1e-09 and best >= 12 and len(src_t) >= 4: angles = _resample_pchip_6ch(src_t, src_q, times)
 else: angles = _interp_src_q(best)
 steps_f = np.rint(angles * scales_array)
 if np.any(steps_f < -2147483648.0) or np.any(steps_f > 2147483647.0): raise ValueError('STEP target outside int32')
 angles, _, _ = _repair_quantized_targets_and_angles(angles, scales_array, interval_us, rate_limits, accel_limits, check_cont_after=True)
 points = _arr_to_pts(times, angles)
 return (points, list(to_segments(points, scales, max_rate=rate_limits, max_accel=accel_limits, allow_above_hardware=allow_above_hardware)))
def _quintic_transition(start, target, scales, max_rate, max_accel, interval_us=30000, *, allow_above_hardware=False, _ceil=math.ceil):
 """Build the quickest quantized, zero-velocity C2 S-curve transition between two 6-DOF poses."""
 start_arr, target_arr, scales_arr = (np.asarray(v, dtype=np.float64) for v in (start, target, scales))
 delta_steps = np.abs(np.rint(target_arr * scales_arr) - np.rint(start_arr * scales_arr))
 rate, accel = _axis_limits(max_rate, 'Giới hạn tốc độ STEP'), _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 if not allow_above_hardware: _check_firmware_caps(rate, accel)
 if np.all(delta_steps == 0):
  points = [(0.0, *map(float, start_arr)), (0.002, *map(float, target_arr))]
  return (points, list(to_segments(points, scales, max_rate=rate, max_accel=accel, allow_above_hardware=allow_above_hardware)))
 min_rate_for_grid = 1000000.0 / 60000.0
 low_rate = np.flatnonzero((delta_steps >= 1) & (rate < min_rate_for_grid - 1e-09))
 if len(low_rate): raise ValueError(f"Trục {', '.join(str(int(a) + 1) for a in low_rate)}: giới hạn motor quá thấp cho lưới chuyển tiếp 60 ms: một STEP/đoạn cần ít nhất {min_rate_for_grid:.2f} STEP/s")
 if float(np.min(rate[delta_steps >= 1])) < 1000000.0 / interval_us - 1e-09: interval_us = min(60000, max(interval_us, int(math.ceil(1000000.0 / max(float(np.min(rate[delta_steps >= 1])), 1e-09) / 10.0)) * 10))
 allowance = accel * interval_us / 1000000 + 1000000.0 / interval_us
 from .manual import _adaptive_scurve_min_dur_and_ramp, _scurve_cruise_u
 duration, _ramp_at = _adaptive_scurve_min_dur_and_ramp(delta_steps, rate, accel, floor_dur=max(0.04, 2.0 * interval_us / 1000000.0))
 ticks_lo = max(2, _ceil(duration * 1000000 / interval_us))
 dq, dt_s, inv_dt = target_arr - start_arr, interval_us / 1000000, 1000000.0 / interval_us
 rate_step_cap_2d, cont_rate_tol_2d, allowance_tol = (rate * interval_us + 1e-09)[None, :], (rate + 1e-09)[None, :], allowance + 1e-09
 allowance_tol_2d, start_2d, dq_2d = allowance_tol[None, :], start_arr[None, :], dq[None, :]
 zero_row, zero_row_i = np.zeros((1, 6), dtype=np.float64), np.zeros((1, 6), dtype=np.int64)
 rate_i_2d = np.floor(rate + 1e-09).astype(np.int64)[None, :]
 allow_c_i = (np.floor(accel + 1e-09).astype(np.int64) * interval_us) // 1000000 + (1000000 // interval_us)
 allow_c_2d = allow_c_i[None, :]
 def _eval_ticks(tk):
  times = np.arange(tk + 1, dtype=np.float64) * dt_s
  angles = start_2d + _scurve_cruise_u(times / times[-1], ramp_frac=_ramp_at(times[-1]))[:, None] * dq_2d
  angles[0], angles[-1] = start_arr, target_arr
  cont_steps = angles * scales_arr
  cont_rates = np.diff(cont_steps, axis=0) * inv_dt
  if np.any(np.abs(cont_rates) > cont_rate_tol_2d) or np.any(np.abs(np.diff(cont_rates, axis=0, prepend=zero_row)) > allowance_tol_2d) or np.any(np.abs(cont_rates[-1]) > allowance_tol): return None
  deltas = np.diff(np.rint(cont_steps).astype(np.int64), axis=0)
  abs_deltas = np.abs(deltas)
  if np.any(abs_deltas * 1000000 > rate_step_cap_2d): return None
  rates_step = deltas * inv_dt
  if np.any(np.abs(np.diff(rates_step, axis=0, prepend=zero_row)) > allowance_tol_2d) or np.any(np.abs(rates_step[-1]) > allowance_tol): return None
  abs_rate_c_i = (abs_deltas * 1000000) // interval_us
  if np.any(abs_rate_c_i > rate_i_2d): return None
  rate_c_i = np.sign(deltas) * abs_rate_c_i
  if np.any(np.abs(np.diff(rate_c_i, axis=0, prepend=zero_row_i)) > allow_c_2d) or np.any(np.abs(rate_c_i[-1]) > allow_c_i): return None
  return (times, angles)
 lo, hi, step, res_hi = ticks_lo, ticks_lo, 1, _eval_ticks(ticks_lo)
 while res_hi is None and hi < ticks_lo + 10000:
  lo, hi, step = hi + 1, min(ticks_lo + 10000, hi + step), min(step * 2, 1024)
  res_hi = _eval_ticks(hi)
 if res_hi is not None:
  while lo < hi:
   mid = (lo + hi) // 2
   res_mid = _eval_ticks(mid)
   if res_mid is not None: hi, res_hi = mid, res_mid
   else: lo = mid + 1
  for tk_check in range(max(ticks_lo, hi - 3), hi):
   if (res_c := _eval_ticks(tk_check)) is not None:
    hi, res_hi = tk_check, res_c
    break
  for tk in range(hi, ticks_lo + 10001):
   if (res_cur := (res_hi if tk == hi else _eval_ticks(tk))) is None: continue
   points = list(zip(res_cur[0].tolist(), *res_cur[1].T.tolist()))
   try: return (points, list(to_segments(points, scales, max_rate=rate, max_accel=accel, allow_above_hardware=allow_above_hardware)))
   except MotionLimitError: continue
 raise ValueError('Không tìm được đoạn chuyển tiếp d/d2 thỏa giới hạn sáu trục')
def _build_lookahead_arclength_u(w_norm, knot_u, q_deg, p_xyz=None, ramp_frac=0.18, v_floor=0.28):
 """Curvature & sharp-corner velocity look-ahead combined with C2 S-Curve cruise profile."""
 from .manual import _scurve_cruise_u
 u_span = float(len(q_deg) - 1)
 if len(q_deg) < 3 or len(w_norm) < 3:
  u_out = u_span * _scurve_cruise_u(w_norm, ramp_frac=ramp_frac)
  u_out[0], u_out[-1] = (0.0, u_span)
  return u_out
 n_knots = len(q_deg)
 v_cap, du_knot, dq_knot = np.ones(n_knots, dtype=np.float64), np.maximum(np.diff(knot_u), 1e-06), np.diff(q_deg, axis=0)
 kappa_q = np.max(np.abs(np.diff(dq_knot / du_knot[:, None], axis=0)), axis=1) / np.maximum(0.5 * (du_knot[:-1] + du_knot[1:]), 1e-06)
 ref_kappa = max((float(np.median(kappa_q)) if len(kappa_q) else 0.0) * 4.0, 12.0)
 u_q = dq_knot / np.maximum(np.linalg.norm(dq_knot, axis=1), 1e-09)[:, None]
 cos_th_joint = np.clip(np.sum(u_q[:-1] * u_q[1:], axis=1), -1.0, 1.0)
 if p_xyz is not None and len(p_xyz) == n_knots:
  dp = np.diff(p_xyz, axis=0)
  dp_len = np.linalg.norm(dp, axis=1)
  u_vec = dp / np.maximum(dp_len, 1e-09)[:, None]
  cos_th = np.where((dp_len[:-1] > 1e-06) & (dp_len[1:] > 1e-06), np.minimum(np.clip(np.sum(u_vec[:-1] * u_vec[1:], axis=1), -1.0, 1.0), cos_th_joint), cos_th_joint)
 else: cos_th = cos_th_joint
 vf = float(v_floor)
 for k in range(1, n_knots - 1):
  c_val, kq_val, f_corner = float(cos_th[k - 1]), float(kappa_q[k - 1]), 1.0
  if c_val <= 0.15:
   v_sharp = max(0.03, min(vf * 0.14, 0.04))
   f_corner = v_sharp + (max(0.08, vf * 0.45) - v_sharp) * (1.0 - min(1.0, max(0.0, (0.15 - c_val) / 0.15)))
  elif c_val < 0.92:
   ts, v_mid = min(1.0, max(0.0, (0.92 - c_val) / 0.77)), max(0.08, min(vf, 0.18))
   f_corner = max(v_mid, 1.0 - (1.0 - v_mid) * (ts * ts * (3.0 - 2.0 * ts)))
  f_curv = 1.0 / math.sqrt(1.0 + max(0.0, kq_val / ref_kappa) ** 2)
  v_cap[k] = min(1.0, f_corner, max(min(vf, f_corner), f_curv))
 if p_xyz is not None and len(p_xyz) == n_knots:
  dp_xy, dp_z = np.hypot(dp[:, 0], dp[:, 1]), np.abs(dp[:, 2])
  for k in range(1, n_knots - 1):
   if (dp_len[k - 1] > 1e-06) != (dp_len[k] > 1e-06): v_cap[k] = min(v_cap[k], 0.12)
   if ((dp_z[k - 1] > 1.8 * dp_xy[k - 1]) and (dp_xy[k] > 1.8 * dp_z[k])) or ((dp_xy[k - 1] > 1.8 * dp_z[k - 1]) and (dp_z[k] > 1.8 * dp_xy[k])):
    v_cap[k] = min(v_cap[k], 0.032)
    if k - 1 >= 1: v_cap[k - 1] = min(v_cap[k - 1], 0.08)
    if k + 1 < n_knots - 1: v_cap[k + 1] = min(v_cap[k + 1], 0.08)
  for k in range(1, n_knots - 2):
   z2 = ((dp_z[k - 1] > 1.8 * dp_xy[k - 1]) and (dp_xy[k + 1] > 1.8 * dp_z[k + 1])) or ((dp_xy[k - 1] > 1.8 * dp_z[k - 1]) and (dp_z[k + 1] > 1.8 * dp_xy[k + 1]))
   c_2step = float(np.sum(u_vec[k - 1] * u_vec[k + 1])) if (dp_len[k - 1] > 1e-06 and dp_len[k + 1] > 1e-06) else float(np.sum(u_q[k - 1] * u_q[k + 1]))
   if z2 or (c_2step <= 0.15 and min(float(cos_th[k - 1]), float(cos_th[k])) <= 0.35):
    v_cap[k], v_cap[k + 1] = min(v_cap[k], 0.032), min(v_cap[k + 1], 0.032)
    if k - 1 >= 1: v_cap[k - 1] = min(v_cap[k - 1], 0.09)
    if k + 2 < n_knots - 1: v_cap[k + 2] = min(v_cap[k + 2], 0.09)
 if np.all(v_cap >= 0.995):
  u_out = u_span * _scurve_cruise_u(w_norm, ramp_frac=ramp_frac)
  u_out[0], u_out[-1] = (0.0, u_span)
  return u_out
 a_lat = 0.08 + 2.4 / max(u_span, 4.0)
 for k in range(1, n_knots): v_cap[k] = min(v_cap[k], math.sqrt(v_cap[k - 1] * v_cap[k - 1] + 2.0 * a_lat * du_knot[k - 1]))
 for k in range(n_knots - 2, -1, -1): v_cap[k] = min(v_cap[k], math.sqrt(v_cap[k + 1] * v_cap[k + 1] + 2.0 * a_lat * du_knot[k]))
 if n_knots >= 5:
  v_smooth = v_cap.copy()
  for _sp in range(6 if n_knots >= 80 else 4):
   v_nb = 0.25 * v_smooth[:-2] + 0.50 * v_smooth[1:-1] + 0.25 * v_smooth[2:]
   v_smooth[1:-1] = np.where(v_cap[1:-1] < 0.06, np.minimum(v_smooth[1:-1], v_nb), np.minimum(v_cap[1:-1], 0.45 * v_smooth[1:-1] + 0.55 * v_nb))
  v_cap = np.clip(v_smooth, 0.025, 1.0)
 w_c, r = np.clip(np.asarray(w_norm, dtype=np.float64), 0.0, 1.0), float(np.clip(ramp_frac, 0.05, 0.5))
 u_grid = np.unique(np.concatenate([np.linspace(0.0, u_span, max(512, n_knots * 16), dtype=np.float64), np.clip(np.asarray(knot_u, dtype=np.float64), 0.0, u_span)]))
 if n_knots >= 3 and np.all(np.diff(knot_u) > 0.0): v_grid_raw = _resample_pchip_6ch(knot_u, v_cap[:, None], u_grid)[:, 0]
 else: v_grid_raw = np.interp(u_grid, knot_u, v_cap)
 inv_v = 1.0 / np.maximum(v_grid_raw, 0.025)
 g_cum = _cs0_f(0.5 * (inv_v[:-1] + inv_v[1:]) * np.diff(u_grid))
 g_norm = g_cum / max(float(g_cum[-1]), 1e-300)
 g_norm[0], g_norm[-1] = (0.0, 1.0)
 u_out = np.interp(_scurve_cruise_u(w_c, ramp_frac=r), g_norm, u_grid)
 np.clip(u_out, 0.0, u_span, out=u_out)
 u_out[0], u_out[-1] = (0.0, u_span)
 return u_out
def _quintic_bezier_basis(n_sub):
 tb = np.linspace(0.0, 1.0, n_sub, dtype=np.float64)[:, None]
 om = 1.0 - tb
 return np.hstack((om ** 5, 5.0 * (om ** 4) * tb, 10.0 * (om ** 3) * (tb ** 2), 10.0 * (om ** 2) * (tb ** 3), 5.0 * om * (tb ** 4), tb ** 5))
def _subdivide_blended_stroke(p_blend, rpy_blend, rows_blend, spacing_mm, old):
 """Chia min cac doan thang > spacing_mm ma van giu nguyen cac diem cong G2."""
 p_in, r_in = np.asarray(p_blend, dtype=np.float64), np.asarray(rpy_blend, dtype=np.float64)
 n_in = len(p_in)
 if n_in <= 2: return old.tao_d1_theo_buoc(p_in, r_in, rows_blend, spacing_mm)
 rot_deg = np.degrees(old._so3_segment_angles_rad(r_in))
 seg_se3 = np.hypot(np.linalg.norm(np.diff(p_in, axis=0), axis=1), rot_deg)
 step_lim, const_rpy = max(float(spacing_mm), 0.25), bool(np.all(rot_deg <= 1e-09))
 rpy_fn = (lambda a, _b, fr: [a] * len(fr)) if const_rpy else (lambda a, b, fr: _slerp_pair_seq(a, b, fr, False, old))
 p_arr, r_arr = old._subdivide_chord_polyline(p_in, r_in, seg_se3, lambda _i: step_lim, skip_zero=True, rpy_interp_fn=rpy_fn)
 dists = np.linalg.norm(np.diff(p_arr, axis=0), axis=1) if len(p_arr) > 1 else np.zeros(0, dtype=np.float64)
 d_se3 = np.hypot(dists, np.degrees(old._so3_segment_angles_rad(r_arr))) if len(p_arr) > 1 else np.zeros(0, dtype=np.float64)
 s_cum = _cs0_f(dists) if len(dists) else np.zeros(len(p_arr), dtype=np.float64)
 return {'P': p_arr, 'RPY': r_arr, 'distances': dists, 'distances_se3': d_se3, 's_mm': s_cum, 't': s_cum / max(float(s_cum[-1]), 1e-12), 'input_P': p_in, 'input_RPY': r_in, 'input_rows': list(rows_blend) if rows_blend is not None else list(range(2, 2 + n_in)), 'labels': [f'B{k + 1}' for k in range(len(p_arr))], 'waypoint_indices': list(range(len(p_arr))), 'remainder': 0.0, 'remainder_end': ''}
def _round_corners_dual_g2_d2(pts, rpys):
 """Universal dual-regime G2 quintic Bezier corner rounding: smooth airborne arches + micro paper corner conditioning with SO(3) SLERP."""
 p_in, r_in = np.asarray(pts, dtype=np.float64), np.asarray(rpys, dtype=np.float64)
 n = len(p_in)
 if n < 3: return p_in, r_in
 from .trajectory_legacy import _unwrap_rpy_cols as _unw_rpy
 r_unw, dr_u = _unw_rpy(r_in)
 z_lo, z_hi = float(np.min(p_in[:, 2])), float(np.max(p_in[:, 2]))
 z_air_thresh = z_lo + max(2.0, 0.35 * max(0.0, z_hi - z_lo))
 basis_cache, out_p, out_r = {}, [p_in[0].copy()], [r_unw[0].copy()]
 def _keep_c(p_v, r_v):
  out_p.append(p_v.copy())
  out_r.append(r_v.copy())
 for k in range(1, n - 1):
  p0, p1, p2 = p_in[k - 1], p_in[k], p_in[k + 1]
  v1, v2 = p1 - p0, p2 - p1
  l1, l2 = math.sqrt(float(v1[0] * v1[0] + v1[1] * v1[1] + v1[2] * v1[2])), math.sqrt(float(v2[0] * v2[0] + v2[1] * v2[1] + v2[2] * v2[2]))
  dr1_max, dr2_max = float(np.max(np.abs(dr_u[k - 1]))), float(np.max(np.abs(dr_u[k])))
  has_rpy = dr1_max > 1e-06 or dr2_max > 1e-06
  dp1_xy, dp2_xy = math.hypot(float(v1[0]), float(v1[1])), math.hypot(float(v2[0]), float(v2[1]))
  z_turn = (abs(float(v1[2])) > 2.0 * dp1_xy and dp2_xy > 2.0 * abs(float(v2[2]))) or (dp1_xy > 2.0 * abs(float(v1[2])) and abs(float(v2[2])) > 2.0 * dp2_xy)
  is_air = float(p1[2]) >= z_air_thresh and min(float(p0[2]), float(p1[2]), float(p2[2])) >= z_lo + 1.5
  if l1 < 1e-06 or l2 < 1e-06 or dr1_max > 60.0 or dr2_max > 60.0 or (z_turn and not is_air) or (has_rpy and (l1 < 2.5 or l2 < 2.5)):
   _keep_c(p1, r_unw[k])
   continue
  cos_th = max(-1.0, min(1.0, float(v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2]) / (l1 * l2)))
  if is_air and cos_th < 0.80: max_dev, n_sub, d_min, d_cap = (0.18, 5, 0.08, 1.2) if has_rpy else (2.5, 9, 0.4, 4.5)
  elif (is_air and cos_th < 0.94) or ((not is_air) and (0.20 <= cos_th < 0.94)): max_dev, n_sub, d_min, d_cap = (0.055, 5, 0.08, 1.2)
  else:
   _keep_c(p1, r_unw[k])
   continue
  d = min(0.35 * l1, 0.35 * l2, max_dev / max(1e-06, 0.375 * math.sqrt(max(1e-06, 0.5 * (1.0 - cos_th)))), d_cap)
  if d < d_min:
   _keep_c(p1, r_unw[k])
   continue
  t1, t2 = v1 / l1, v2 / l2
  pa, pb = p1 - t1 * d, p1 + t2 * d
  if (basis5 := basis_cache.get(n_sub)) is None: basis5 = basis_cache[n_sub] = _quintic_bezier_basis(n_sub)
  arc_pts = basis5 @ np.vstack((pa, pa + 0.4 * d * t1, pa + 0.8 * d * t1, pb - 0.8 * d * t2, pb - 0.4 * d * t2, pb))
  arc_pts[0], arc_pts[-1] = pa, pb
  arc_pts[:, 2] = np.clip(arc_pts[:, 2], max(z_lo, min(float(pa[2]), float(p1[2]), float(pb[2]))), max(float(pa[2]), float(p1[2]), float(pb[2])))
  if not has_rpy: arc_rpys = np.repeat(r_unw[k:k + 1], n_sub, axis=0)
  else:
   ori_a, ori_b = _slerp_pair_seq(r_unw[k - 1], r_unw[k], [1.0 - d / l1], False, None)[0], _slerp_pair_seq(r_unw[k], r_unw[k + 1], [d / l2], False, None)[0]
   arc_rpys = _slerp_pair_seq(ori_a, ori_b, np.linspace(0.0, 1.0, n_sub, dtype=np.float64), False, None)
   arc_rpys[0], arc_rpys[-1] = ori_a, ori_b
   arc_rpys = r_unw[k] + (((arc_rpys - r_unw[k]) + 180.0) % 360.0 - 180.0)
  out_p.extend(arc_pts)
  out_r.extend(arc_rpys)
 _keep_c(p_in[-1], r_unw[-1])
 return np.asarray(out_p, dtype=np.float64), np.asarray(out_r, dtype=np.float64)
def _resolve_ppr_hardware_caps(rates, accels, pulses_per_rev, allow_above_hardware, *, scales=None):
 """Kiểm tra trần vận tốc/gia tốc theo pulses_per_rev (vô hướng hoặc 6 trục) và trả về (ppr_val, eff_allow_hw)."""
 ppr_vec = _infer_ppr_vec_from_scales(scales, MOTOR_STEP_PULSES_PER_REV) if pulses_per_rev is None else normalize_motor_ppr(pulses_per_rev, name='pulses_per_rev')
 ppr_val, eff_allow_hw = float(max(ppr_vec)), bool(allow_above_hardware)
 if not eff_allow_hw:
  if ppr_val > 400.0:
   for ax_i, (v_r, p_i, max_hw_r) in enumerate(zip(rates, ppr_vec, _PVT_HW_MAX_RATE_HZ), 1):
    if v_r > max_hw_r: raise ValueError(f'Trục {ax_i}: vận tốc {v_r:.0f} STEP/s vượt trần PVT {max_hw_r:.0f} STEP/s ở {p_i:.0f} PPR')
   for ax_i, (v_a, p_i) in enumerate(zip(accels, ppr_vec), 1):
    max_hw_acc_i = PLANNING_ACCEL_LIMIT * (p_i / 400.0)
    if v_a > max_hw_acc_i: raise ValueError(f'Trục {ax_i}: gia tốc {v_a:.0f} STEP/s² vượt trần {max_hw_acc_i:.0f} STEP/s² ở {p_i:.0f} PPR')
   eff_allow_hw = True
  else: _check_firmware_caps(rates, accels)
 return (ppr_val, eff_allow_hw)
def _resolve_effective_limits_and_ppr(max_rate, max_accel, *, scales=None, pulses_per_rev=None, motor_ppr=None, allow_above_hardware=False, v_max_rps=None, a_max_rps2=None, max_step_hz=None):
 """Chuẩn hóa motor_ppr (vô hướng hoặc 6 trục) và tự động kẹp v_eff_rps[i] = min(v_max[i], max_step_hz / ppr_i)."""
 raw_rates, raw_accels = _axis_limits(max_rate, 'Giới hạn tốc độ STEP').copy(), _axis_limits(max_accel, 'Giới hạn gia tốc STEP').copy()
 explicit_clamp = any(v is not None for v in (motor_ppr, v_max_rps, a_max_rps2, max_step_hz))
 ppr_vec = normalize_motor_ppr(motor_ppr, name='motor_ppr') if motor_ppr is not None else (normalize_motor_ppr(pulses_per_rev, name='pulses_per_rev') if pulses_per_rev is not None else _infer_ppr_vec_from_scales(scales, MOTOR_STEP_PULSES_PER_REV))
 ppr_arr = np.asarray(ppr_vec, dtype=np.float64)
 mixed_axes = (max(ppr_vec) - min(ppr_vec)) > max(1e-03, 1e-03 * min(ppr_vec))
 seq_ppr_kw = pulses_per_rev is not None and not isinstance(pulses_per_rev, (int, float, str, bool))
 if v_max_rps is not None: raw_rates = np.asarray(normalize_motor_ppr(v_max_rps, name='v_max_rps'), dtype=np.float64) * ppr_arr
 if a_max_rps2 is not None: raw_accels = np.asarray(normalize_motor_ppr(a_max_rps2, name='a_max_rps2'), dtype=np.float64) * ppr_arr
 if explicit_clamp or mixed_axes or seq_ppr_kw:
  cap_rate = np.asarray(normalize_motor_ppr(max_step_hz, name='max_step_hz'), dtype=np.float64) if max_step_hz is not None else (np.full(6, float(STEP_LIMIT_HZ), dtype=np.float64) if not allow_above_hardware else np.asarray(_PVT_HW_MAX_RATE_HZ, dtype=np.float64))
  rates = np.minimum(raw_rates, np.minimum(raw_rates / ppr_arr, cap_rate / ppr_arr) * ppr_arr)
  if not allow_above_hardware:
   accels = np.minimum(raw_accels, float(PLANNING_ACCEL_LIMIT))
   _check_firmware_caps(rates, accels)
   return (rates, accels, ppr_arr, float(np.max(ppr_arr)), False)
  accels = np.minimum(raw_accels, np.maximum(float(PLANNING_ACCEL_LIMIT), np.minimum(float(_TS_PVT_MAX_STEP_HZ), float(PLANNING_ACCEL_LIMIT) * (ppr_arr / 400.0))))
  return (rates, accels, ppr_arr, float(np.max(ppr_arr)), True)
 ppr_val, eff_allow_hw = _resolve_ppr_hardware_caps(raw_rates, raw_accels, pulses_per_rev, allow_above_hardware, scales=scales)
 return (raw_rates, raw_accels, ppr_arr, ppr_val, eff_allow_hw)
_SHAPER_ID_TO_MODE = {0: 'OFF', 1: 'ZV', 2: 'ZVD', 3: 'EI', 4: '2-MODE', 5: 'NOTCH'}
_SHAPER_MODE_TO_ID = {'OFF': 0, 'ZV': 1, 'ZVD': 2, 'EI': 3, '2-MODE': 4, 'NOTCH': 5}
_SHAPER_ALIAS_MAP = {'OFF': 'OFF', 'NONE': 'OFF', '0': 'OFF', 'ZV': 'ZV', 'ZV_SHAPER': 'ZV', '1': 'ZV', 'ZVD': 'ZVD', 'ZVD_SHAPER': 'ZVD', '2': 'ZVD', 'EI': 'EI', 'EI_SHAPER': 'EI', '3': 'EI', '2-MODE': '2-MODE', '2MODE': '2-MODE', '2_MODE': '2-MODE', 'TWO_MODE': '2-MODE', 'TWO-MODE': '2-MODE', 'TWO_MODE_ZVD': '2-MODE', 'TWO-MODE-ZVD': '2-MODE', '2MODE_ZVD': '2-MODE', '2-MODE-ZVD': '2-MODE', '4': '2-MODE', 'NOTCH': 'NOTCH', 'NOTCH_ONLY': 'NOTCH', 'NOTCH-ONLY': 'NOTCH', 'BIQUAD': 'NOTCH', '5': 'NOTCH',}
def _resolve_shaper_mode(enable_zvd, shaper_mode='ZVD'):
 """Chuẩn hóa cờ bật lọc & chế độ bộ lọc ('OFF'/'ZV'/'ZVD'/'EI'/'2-MODE'/'NOTCH' hoặc 0..5) tương thích ngược 100%."""
 is_int = isinstance(shaper_mode, int) and not isinstance(shaper_mode, bool)
 if is_int:
  if shaper_mode not in _SHAPER_ID_TO_MODE: raise ValueError(f'shaper_mode số nguyên phải nằm trong 0..5, nhận được {shaper_mode!r}')
  mode_up = _SHAPER_ID_TO_MODE[shaper_mode]
 else:
  raw_s = ('ZVD' if shaper_mode is None else str(shaper_mode).strip().upper()) or 'ZVD'
  mode_up = _SHAPER_ALIAS_MAP.get(raw_s)
  if mode_up is None: raise ValueError(f"shaper_mode phải là 'OFF', 'ZV', 'ZVD', 'EI', '2-MODE', 'NOTCH' (hoặc 0..5), nhận được {shaper_mode!r}")
 if mode_up == 'OFF': return (False, 'OFF')
 eff_on = (is_int or mode_up in ('ZV', 'EI', '2-MODE', 'NOTCH')) if enable_zvd is None else bool(enable_zvd)
 return (eff_on, mode_up if eff_on else 'OFF')
# Độ cứng xoắn tương đương tại đầu ra hộp số (Nm/rad) của 6 trục (18:70:100:33:21:1; J1..J5 đồng bộ SSOT 1/V505_K_J_INV, giữ cứng J6=1600)
DEFAULT_TORSIONAL_STIFFNESS_NM_RAD = (6673.2, 12871.0, 8388.8, 3881.0, 3560.0, 1600.0)
_PVT_ACC_LIMIT_HZ_S = 200000.0
def compute_pvt_safe_feed_permille(pvt_segments, *, slot_us=_TS_PVT_SLOT_US, max_permille=1500, max_rate=_PVT_HW_MAX_RATE_HZ, acc_limit_hz_s=_PVT_ACC_LIMIT_HZ_S):
 """C18-F05: Tính giới hạn feed_permille (1000..max_permille) an toàn theo trần vận tốc & gia tốc Hermite PVT (200k Hz/s @ feed>1000‰)."""
 cap_pm = max(1000, int(max_permille))
 if not pvt_segments: return cap_pm
 _, _, _, dt_arr, dp_arr, v0_phys, v1_phys, _, _ = _extract_pvt_coalesce_inputs(pvt_segments, None, slot_us)
 if len(dt_arr) == 0: return cap_pm
 H = np.maximum(dt_arr.astype(np.float64) * (float(slot_us) * 1e-06), 1e-09)[:, None]
 v_avg = dp_arr.astype(np.float64) / H
 v_pk = np.maximum(np.max(np.abs(v0_phys), axis=0), np.maximum(np.max(np.abs(v1_phys), axis=0), np.max(np.abs(v_avg), axis=0)))
 a_pk = float(max(float(np.max(np.abs((6.0 * v_avg - 4.0 * v0_phys - 2.0 * v1_phys) / H))), float(np.max(np.abs((4.0 * v1_phys + 2.0 * v0_phys - 6.0 * v_avg) / H)))))
 hw_r = np.asarray(max_rate, dtype=np.float64).reshape(6)
 alpha = min([float(cap_pm) * 0.001] + [float(hw_r[j] / v_pk[j]) for j in range(6) if v_pk[j] > 1e-06])
 if a_pk > 1e-06 and float(acc_limit_hz_s) > 0.0: alpha = min(alpha, math.sqrt(float(acc_limit_hz_s) / a_pk))
 return max(1000, min(cap_pm, int(math.floor(alpha * 1000.0 + 1e-09))))
def compute_trajectory_safe_feed_override_max_pct(pts, *, pulses_per_rev=MOTOR_STEP_PULSES_PER_REV, motor_ppr=None, max_pct=150.0, pvt_segments=None, slot_us=_TS_PVT_SLOT_US):
 """Tính ngưỡng Feed Override (%) tối đa không vượt trần vận tốc (v_cap/v_pk) lẫn trần gia tốc bậc hai sqrt(a_cap/a_pk) @ 45V + đồng bộ trần PVT Hermite (F05)."""
 arr = np.asarray(pts, dtype=np.float64)
 if arr.ndim != 2 or arr.shape[1] < 7 or len(arr) < 3: pct_out = float(max_pct)
 else:
  dt = np.diff(arr[:, 0])
  valid_dt = dt > 1e-06
  if not np.any(valid_dt): pct_out = float(max_pct)
  else:
   ratios = np.asarray(_TS_GEAR_RATIOS, dtype=np.float64).reshape(6)
   ppr_arr = np.maximum(200.0, np.asarray(normalize_motor_ppr(motor_ppr if motor_ppr is not None else pulses_per_rev, name='pulses_per_rev'), dtype=np.float64))
   safe_rps = np.minimum(np.asarray(_TS_SAFE_MOTOR_RPS_45V, dtype=np.float64), np.asarray(_PVT_HW_MAX_RATE_HZ, dtype=np.float64) / ppr_arr)
   safe_acc_rps2 = np.minimum(np.asarray(_TS_SAFE_MOTOR_ACCEL_RPS2_45V, dtype=np.float64), _PVT_ACC_LIMIT_HZ_S / ppr_arr)
   dq, v_rps = np.diff(arr[:, 1:7], axis=0), np.zeros((len(dt), 6), dtype=np.float64)
   v_rps[valid_dt] = np.abs(dq[valid_dt] / dt[valid_dt, None]) * (ratios[None, :] / 360.0)
   pk_rps, dt_mid = np.max(v_rps, axis=0), 0.5 * (dt[:-1] + dt[1:])
   valid_mid = (dt[:-1] > 1e-06) & (dt[1:] > 1e-06) & (dt_mid > 1e-06)
   pk_acc = np.max(np.abs(((dq[1:][valid_mid] / dt[1:][valid_mid, None]) - (dq[:-1][valid_mid] / dt[:-1][valid_mid, None])) / dt_mid[valid_mid, None]) * (ratios[None, :] / 360.0), axis=0) if np.any(valid_mid) else np.zeros(6, dtype=np.float64)
   alpha_max = float(max_pct) * 0.01
   for j in range(6):
    if pk_rps[j] > 1e-06: alpha_max = min(alpha_max, float(safe_rps[j] / pk_rps[j]))
    if pk_acc[j] > 1e-06: alpha_max = min(alpha_max, math.sqrt(float(safe_acc_rps2[j] / pk_acc[j])))
   pct_out = float(max(5.0, min(float(max_pct), alpha_max * 100.0)))
 if pvt_segments and pct_out > 100.0:
  pvt_pct = compute_pvt_safe_feed_permille(pvt_segments, slot_us=slot_us, max_permille=int(round(pct_out * 10.0))) * 0.1
  pct_out = min(pct_out, pvt_pct)
 return float(pct_out)
def _pchip_slopes(h, delta):
 """Fritsch-Carlson monotone cubic Hermite slopes for 2D (N-1, C) secants."""
 m, d0, d1 = np.zeros((len(h) + 1, delta.shape[1]), dtype=np.float64), delta[:-1], delta[1:]
 same = (d0 * d1) > 0.0
 w1, w2 = 2.0 * h[1:, None] + h[:-1, None], h[1:, None] + 2.0 * h[:-1, None]
 denom = np.where(same, w1 / np.where(same, d0, 1.0) + w2 / np.where(same, d1, 1.0), 1.0)
 m[1:-1] = np.where(same, (w1 + w2) / np.maximum(np.abs(denom), 1e-30) * np.sign(denom), 0.0)
 for end_i, h0, h1, del0, del1 in ((0, h[0], h[1], delta[0], delta[1]), (-1, h[-1], h[-2], delta[-1], delta[-2])):
  me = ((2.0 * h0 + h1) * del0 - h0 * del1) / (h0 + h1)
  m[end_i] = np.where((me * del0) <= 0.0, 0.0, np.where(((del0 * del1) <= 0.0) & (np.abs(me) > 3.0 * np.abs(del0)), 3.0 * del0, me))
 return m
def _resample_pchip_6ch(t_src, q_src, t_dst):
 """Pure-NumPy vectorized Fritsch-Carlson C1 monotone cubic Hermite resampler with exact-grid fast path."""
 ts_a, qs_a, td_a = np.asarray(t_src, dtype=np.float64), np.asarray(q_src, dtype=np.float64), np.asarray(t_dst, dtype=np.float64)
 if len(td_a) == len(ts_a) and np.allclose(td_a, ts_a, atol=1e-09, rtol=0.0): return qs_a.copy()
 if len(ts_a) < 2: return np.repeat(qs_a[:1], len(td_a), axis=0)
 h = np.diff(ts_a)
 if not np.all(pos_h := h > 1e-12):
  keep = np.r_[True, pos_h]
  ts_a, qs_a = ts_a[keep], qs_a[keep]
  if len(ts_a) < 2: return np.repeat(qs_a[:1], len(td_a), axis=0)
  h = np.diff(ts_a)
 n_s, delta = len(ts_a), np.diff(qs_a, axis=0) / h[:, None]
 m = np.vstack((delta, delta)) if n_s == 2 else _pchip_slopes(h, delta)
 idx = np.clip(np.searchsorted(ts_a, td_a, side='right') - 1, 0, n_s - 2)
 hk = h[idx]
 u = np.clip((td_a - ts_a[idx]) / hk, 0.0, 1.0)
 u2, u3 = u * u, u * u * u
 q_out = ((2.0 * u3 - 3.0 * u2 + 1.0)[:, None] * qs_a[idx] + ((u3 - 2.0 * u2 + u) * hk)[:, None] * m[idx] + (-2.0 * u3 + 3.0 * u2)[:, None] * qs_a[idx + 1] + ((u3 - u2) * hk)[:, None] * m[idx + 1])
 if len(td_a) >= 1 and abs(float(td_a[0] - ts_a[0])) <= 1e-12: q_out[0] = qs_a[0]
 if len(td_a) >= 2 and abs(float(td_a[-1] - ts_a[-1])) <= 1e-12: q_out[-1] = qs_a[-1]
 return q_out
def _has_sharp_corner_q_p(q_deg, p_xyz=None):
 """Kiểm tra góc gập sắc (< acos(0.75)) trong không gian khớp và Descartes."""
 dq = np.diff(q_deg, axis=0)
 uq = dq / np.maximum(np.linalg.norm(dq, axis=1), 1e-09)[:, None]
 cth_q = np.sum(uq[:-1] * uq[1:], axis=1)
 if p_xyz is not None and len(p_xyz) == len(q_deg):
  dp = np.diff(p_xyz, axis=0)
  dpl = np.linalg.norm(dp, axis=1)
  uv = dp / np.maximum(dpl, 1e-09)[:, None]
  cth_x = np.sum(uv[:-1] * uv[1:], axis=1)
  has_x = (dpl[:-1] > 1e-06) & (dpl[1:] > 1e-06)
  return bool(np.any(np.where(has_x, np.minimum(cth_x, cth_q), cth_q) < 0.75))
 return bool(np.any(cth_q < 0.75))
def _clear_dh_dependent_caches():
 _IK_GEOM_LRU_CACHE.clear()
 _CACHE_EXCEL_RAW_IK_OK.clear()
 import sys as _sys
 _leg = _sys.modules.get(f'{__package__}.trajectory_legacy') or _sys.modules.get('modules.trajectory_legacy')
 if _leg is not None and hasattr(_leg, '_CACHE_D2_RESAMPLED'): _leg._CACHE_D2_RESAMPLED.clear()
def _load_raw_d2(path_or_raw, old_mod, *, raw_data=None):
 """Resolve CSV/XLSX path or in-RAM dict/TrajectoryPoints into normalized raw D2 dict."""
 src = raw_data if raw_data is not None else path_or_raw
 if isinstance(src, dict):
  if 'csv_points' in src or 'points' in src: return old_mod._csv_points_to_raw(src.get('csv_points', src.get('points')))
  raw = dict(src)
  if 'input_P' not in raw and 'P' in raw: raw['input_P'] = raw['P']
  if 'input_RPY' not in raw and 'RPY' in raw: raw['input_RPY'] = raw['RPY']
  if raw.get('input_P') is None or raw.get('input_RPY') is None: raise old_mod.LoiNhap('Dữ liệu quỹ đạo D2 thiếu trường input_P/P hoặc input_RPY/RPY')
  if 'input_rows' not in raw or isinstance(raw['input_rows'], (int, np.integer)): raw['input_rows'] = list(range(2, 2 + len(raw['input_P'])))
  raw.setdefault('worksheet', 'RAM_D2')
  return raw
 if (isinstance(src, (list, tuple, np.ndarray)) or hasattr(src, '__array__') or type(src).__name__ == 'TrajectoryPoints') and hasattr(src, '__len__') and len(src) > 0 and hasattr(src[0], '__len__') and len(src[0]) >= 7: return old_mod._csv_points_to_raw(src)
 if src and str(src).lower().endswith('.csv'): return old_mod._csv_points_to_raw(load_csv(src))
 return old_mod._read_excel_d2_fast(src, old_mod)
def normalize_driver_delay_ms(raw_val):
 """Chuẩn hóa driver_delay_ms (số đơn, chuỗi hoặc 6 giá trị ms trong [-100, 100]) thành tuple 6 float."""
 if raw_val is None: return (0.0,) * 6
 if isinstance(raw_val, bool): raise ValueError(f'driver_delay_ms không hợp lệ: {raw_val!r}')
 if isinstance(raw_val, (int, float)):
  fv = float(raw_val)
  if not math.isfinite(fv): raise ValueError(f'driver_delay_ms phải hữu hạn, nhận được {raw_val!r}')
  return (max(-100.0, min(100.0, fv)),) * 6
 if isinstance(raw_val, str):
  s = raw_val.strip()
  if not s or s.lower() in ('0', '0.0', 'off', 'none', 'tat', 'tắt'): return (0.0,) * 6
  toks = [t for t in s.translate(str.maketrans('[](); ', ',,,,,,')).split(',') if t]
  items = toks * 6 if len(toks) == 1 else toks
 else:
  items = list(raw_val)
  if len(items) == 1: items = items * 6
 if len(items) != 6: raise ValueError(f'driver_delay_ms phải gồm 6 giá trị cho K1..K6, nhận {len(items)}')
 out = []
 for it in items:
  if isinstance(it, bool): raise ValueError(f'driver_delay_ms không hợp lệ: {raw_val!r}')
  fv = float(it.strip().replace(',', '.')) if isinstance(it, str) else float(it)
  if not math.isfinite(fv): raise ValueError(f'driver_delay_ms phải hữu hạn, nhận được {raw_val!r}')
  out.append(max(-100.0, min(100.0, fv)))
 return tuple(out)
def apply_driver_delay_compensation(points, driver_delay_ms=(0.0,) * 6, *, preserve_endpoints=True):
 """Bù trễ pha từng trục driver_delay_ms (6 trục, ms): dịch sớm q_j(t + delay_j) qua PCHIP mượt, giữ nguyên đầu/cuối & 0 trôi xung."""
 arr = np.asarray(points, dtype=np.float64)
 if arr.ndim != 2 or arr.shape[1] != 7 or len(arr) < 2: return arr.copy()
 d_ms = normalize_driver_delay_ms(driver_delay_ms)
 if all(abs(d) <= 1e-09 for d in d_ms): return arr.copy()
 t_col = arr[:, 0]
 t0, t1 = float(t_col[0]), float(t_col[-1])
 span = t1 - t0
 if span <= 1e-09: return arr.copy()
 out = arr.copy()
 q_min_do, q_max_do, _, _ = _q_lim_pair()
 for j in range(6):
  dj_s = float(d_ms[j]) * 1e-03
  if abs(dj_s) <= 1e-12: continue
  ramp_s = min(0.25 * span, max(abs(dj_s) * 1.5, 0.015))
  if preserve_endpoints and ramp_s > 1e-09:
   u_start = np.clip((t_col - t0) / ramp_s, 0.0, 1.0)
   u_end = np.clip((t1 - t_col) / ramp_s, 0.0, 1.0)
   w_edge = (u_start * u_start * (3.0 - 2.0 * u_start)) * (u_end * u_end * (3.0 - 2.0 * u_end))
  else:
   w_edge = 1.0
  t_query = np.clip(t_col + dj_s * w_edge, t0, t1)
  q_col = _resample_pchip_6ch(t_col, arr[:, j + 1 : j + 2], t_query)[:, 0]
  q_col = np.clip(q_col, float(q_min_do[j]), float(q_max_do[j]))
  if preserve_endpoints:
   q_col[0], q_col[-1] = float(arr[0, j + 1]), float(arr[-1, j + 1])
  out[:, j + 1] = q_col
 return out
def _smooth_k6_axis_zero_phase(q_col, *, passes=6, max_dev_steps=None, lo_bound=None, hi_bound=None):
 """Làm mịn zero-phase nhẹ riêng trục K6 (giảm gai lượng tử hóa 4000 PPR ở mối nối PVT, giữ cố định đầu/cuối)."""
 arr = np.asarray(q_col, dtype=np.float64).copy()
 if len(arr) < 5 or passes <= 0: return arr
 orig = arr.copy()
 for _ in range(int(passes)):
  arr[1:-1] = 0.25 * arr[:-2] + 0.5 * arr[1:-1] + 0.25 * arr[2:]
 if max_dev_steps is not None and max_dev_steps > 0.0:
  arr = np.clip(arr, orig - float(max_dev_steps), orig + float(max_dev_steps))
 if lo_bound is not None and hi_bound is not None:
  arr = np.clip(arr, float(lo_bound), float(hi_bound))
 arr[0], arr[-1] = orig[0], orig[-1]
 return arr
def excel_cycle(path, spacing_mm=2.0, dt_s=0.03, *, steps_per_degree=None, info=None, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, allow_above_hardware=False, raw_data=None, enable_toppra=False, enable_zvd=None, zvd_f_hz=_TS_HARMONIC_F_NOM_HZ, zvd_zeta=_TS_HARMONIC_ZETA, brush_lag_mm=0.0, pulses_per_rev=None, motor_ppr=None, v_max_rps=None, a_max_rps2=None, max_step_hz=None, corner_blend_mm=0.0, shaper_mode='ZVD', compliance_ff_scale=0.0, use_ik_cache: bool = True, shaper_fn1_hz=None, shaper_zeta1=None, shaper_fn2_hz=None, shaper_zeta2=None, notch_enable: bool = False, notch_q: float = 4.5, lqr_mode=None, lqr_flags: int = 0xFF, lqr_gain_scale: float = 1.0, lqr_axis_kp_scale=None, preprocess_calligraphy: bool = False, avoid_resonance: bool = False, driver_delay_ms=None, _isfinite=math.isfinite):
 """Plan home→Excel path→home; supports scalar & per-axis motor_ppr with automatic STEP_LIMIT_HZ velocity clamping."""
 from . import trajectory_legacy as old
 _q_min_arr_c, _q_max_arr_c, _, _ = _get_q_limit_arrays()
 eff_zvd_on, eff_shaper_mode = _resolve_shaper_mode(enable_zvd, shaper_mode)
 eff_fn1_hz = float(zvd_f_hz) if shaper_fn1_hz is None else max(1.5, min(250.0, float(shaper_fn1_hz)))
 eff_zeta1 = float(zvd_zeta) if shaper_zeta1 is None else max(0.0, min(0.85, float(shaper_zeta1)))
 eff_fn2_hz = 10.20 if shaper_fn2_hz is None else max(1.5, min(250.0, float(shaper_fn2_hz)))
 eff_zeta2 = 0.035 if shaper_zeta2 is None else max(0.0, min(0.85, float(shaper_zeta2)))
 eff_driver_delay_ms = normalize_driver_delay_ms(driver_delay_ms)
 eff_notch_en, eff_notch_q = bool(notch_enable) or (eff_shaper_mode == 'NOTCH'), max(1.0, min(20.0, float(notch_q)))
 if (not eff_zvd_on) and eff_notch_en: eff_zvd_on, eff_shaper_mode = True, 'NOTCH'
 blend_val = _parse_pos_float(corner_blend_mm, f'corner_blend_mm phải >= 0, nhận được {corner_blend_mm!r}', allow_zero=True)
 lag_val = _parse_pos_float(brush_lag_mm, f'brush_lag_mm phải >= 0, nhận được {brush_lag_mm!r}', allow_zero=True)
 dt_s = _parse_pos_float(dt_s, 'Chu kỳ lấy mẫu phải từ 2 đến 60 ms, theo lưới 10 µs')
 if not 0.002 <= dt_s <= 0.06 or abs(dt_s * 1000000 % 10) > 1e-06: raise ValueError('Chu kỳ lấy mẫu phải từ 2 đến 60 ms, theo lưới 10 µs')
 spacing_mm = _parse_pos_float(spacing_mm, 'Bước d1 phải là số mm dương')
 if steps_per_degree is None: steps_per_degree = step_scales(motor_ppr if motor_ppr is not None else pulses_per_rev)
 rates, accels, ppr_arr, ppr_val, eff_allow_hw = _resolve_effective_limits_and_ppr(max_rate, max_accel, scales=steps_per_degree, pulses_per_rev=pulses_per_rev, motor_ppr=motor_ppr, allow_above_hardware=allow_above_hardware, v_max_rps=v_max_rps, a_max_rps2=a_max_rps2, max_step_hz=max_step_hz)
 eff_v_rps_max = max(max(normalize_motor_ppr(v_max_rps, name='v_max_rps')) if v_max_rps is not None else 0.0, float(np.max(rates / ppr_arr)))
 eff_a_rps2_max = max(max(normalize_motor_ppr(a_max_rps2, name='a_max_rps2')) if a_max_rps2 is not None else 0.0, float(np.max(accels / ppr_arr)))
 use_comfort_c23 = (not bool(enable_toppra)) and (eff_v_rps_max <= 60.0 + 1e-06) and (eff_a_rps2_max <= 20.0 + 1e-06)
 raw = _load_raw_d2(path, old, raw_data=raw_data)
 if info is not None: info.update(worksheet=raw.get('worksheet', 'RAM_D2'), xyz_columns=raw.get('xyz_columns', (0, 1, 2)), removed_duplicate_rows=raw.get('removed_duplicate_rows', []), input_points=len(raw['input_P']))
 raw_p_arr, raw_rpy_arr = np.ascontiguousarray(raw['input_P'], dtype=np.float64), np.ascontiguousarray(raw['input_RPY'], dtype=np.float64)
 if preprocess_calligraphy and len(raw_p_arr) >= 2:
  _prep = preprocess_calligraphy_d2(raw_p_arr, raw_rpy_arr)
  raw_p_arr, raw_rpy_arr = np.ascontiguousarray(_prep['P'], dtype=np.float64), np.ascontiguousarray(_prep['RPY'], dtype=np.float64)
  raw = {**raw, 'input_P': raw_p_arr, 'input_RPY': raw_rpy_arr, 'input_rows': list(range(2, 2 + len(raw_p_arr)))}
  if info is not None: info.update(input_points=len(raw_p_arr), preprocess_report=_prep['report'])
 _rri = raw.get('input_rows')
 raw_rows_arr = np.arange(2, 2 + len(raw_p_arr), dtype=np.int64) if (isinstance(_rri, (int, np.integer)) or _rri is None) else np.ascontiguousarray(_rri, dtype=np.int64)
 if raw_p_arr.ndim != 2 or raw_p_arr.shape[1] != 3 or raw_rpy_arr.shape != raw_p_arr.shape or len(raw_p_arr) < 2: raise old.LoiNhap('Quỹ đạo D2 cần ít nhất 2 điểm XYZ/RPY phân biệt hợp lệ')
 if not np.all(np.isfinite(raw_p_arr)) or not np.all(np.isfinite(raw_rpy_arr)): raise old.LoiNhap('Dữ liệu quỹ đạo D2 chứa giá trị NaN hoặc Inf không hợp lệ')
 _keep_idx, _dup_idx = old._dedup_pose_rows(raw_p_arr, raw_rpy_arr, _np=np)
 if _keep_idx is not None:
  _dri = raw.get('removed_duplicate_rows', [])
  _dup_rows = (list(_dri) if isinstance(_dri, (list, tuple, np.ndarray)) else []) + [int(raw_rows_arr[k]) for k in _dup_idx]
  raw_p_arr, raw_rpy_arr, raw_rows_arr = np.ascontiguousarray(raw_p_arr[_keep_idx], dtype=np.float64), np.ascontiguousarray(raw_rpy_arr[_keep_idx], dtype=np.float64), np.ascontiguousarray(raw_rows_arr[_keep_idx], dtype=np.int64)
  if len(raw_p_arr) < 2: raise old.LoiNhap('Quỹ đạo D2 sau khi lọc điểm trùng chỉ còn ít hơn 2 điểm phân biệt')
  raw = {**raw, 'input_P': raw_p_arr, 'input_RPY': raw_rpy_arr, 'input_rows': raw_rows_arr.tolist(), 'removed_duplicate_rows': _dup_rows}
  if info is not None: info.update(removed_duplicate_rows=_dup_rows, input_points=len(raw_p_arr))
 if len(raw_p_arr) >= 20:
  _k_micro, _n_rp, _last_keep, _last_rpy = [0], len(raw_p_arr), raw_p_arr[0], raw_rpy_arr[0]
  for _km in range(1, _n_rp - 1):
   _cur_p, _nxt_p, _cur_r = raw_p_arr[_km], raw_p_arr[_km + 1], raw_rpy_arr[_km]
   keep_k = float(np.max(np.abs(_cur_r - _last_rpy))) > 1e-06 or float(np.max(np.abs(raw_rpy_arr[_km + 1] - _cur_r))) > 1e-06
   if not keep_k:
    _v1, _v2 = _cur_p - _last_keep, _nxt_p - _cur_p
    _d1, _d2, _dz1, _dz2 = _n3(_v1), _n3(_v2), float(_v1[2]), float(_v2[2])
    _z_turn = (_dz1 * _dz2 <= 0.0 and max(abs(_dz1), abs(_dz2)) > 0.04) or (abs(_dz1) > 0.15 and abs(_dz2) < 0.03) or (abs(_dz1) < 0.03 and abs(_dz2) > 0.15)
    keep_k = _z_turn or _d1 >= 0.18 or _d1 < 1e-09 or _d2 < 1e-09 or float(_v1[0] * _v2[0] + _v1[1] * _v2[1] + _v1[2] * _v2[2]) / (_d1 * _d2) < 0.98 or _perp_dist_3d(_v1, _nxt_p - _last_keep, _d1, 1e-09) > 0.015
   if keep_k:
    _k_micro.append(_km)
    _last_keep, _last_rpy = _cur_p, _cur_r
  _k_micro.append(_n_rp - 1)
  if 2 <= len(_k_micro) < _n_rp:
   raw_p_arr, raw_rpy_arr, raw_rows_arr = np.ascontiguousarray(raw_p_arr[_k_micro], dtype=np.float64), np.ascontiguousarray(raw_rpy_arr[_k_micro], dtype=np.float64), np.ascontiguousarray(raw_rows_arr[_k_micro], dtype=np.int64)
   raw = {**raw, 'input_P': raw_p_arr, 'input_RPY': raw_rpy_arr, 'input_rows': raw_rows_arr.tolist()}
   if info is not None: info['input_points'] = len(raw_p_arr)
 q_nha_tuple = tuple(float(x) for x in old.Q_NHA)
 q_min_do_arr, q_max_do_arr, _, _ = _q_lim_pair()
 q_lim_sig = (tuple(float(x) for x in q_min_do_arr), tuple(float(x) for x in q_max_do_arr))
 bool_is_6d_orient = bool(not np.allclose(raw_rpy_arr, raw_rpy_arr[0], atol=1e-09, rtol=0.0))
 from . import thong_so_robot as _ts_dh_k
 _dh_sig_k = (tuple(float(v) for v in _ts_dh_k.A_MM), tuple(float(v) for v in _ts_dh_k.D_MM))
 geom_key = (_digest_arrays_blake2b(raw_p_arr, raw_rpy_arr, raw_rows_arr), float(spacing_mm), float(round(lag_val, 9)), float(round(blend_val, 9)), q_nha_tuple, bool_is_6d_orient, q_lim_sig, _dh_sig_k)
 ik_cache_hit = False
 if use_ik_cache and (_ro_hit := _lru_get(_IK_GEOM_LRU_CACHE, geom_key)) is not None: data, q_deg, dense_u, smooth_q, q_geom, ik_cache_hit = {'P': _ro_hit[0].copy()}, _ro_hit[1].copy(), _ro_hit[2].copy(), _ro_hit[3].copy(), _ro_hit[4].copy(), True
 else:
  raw_ik_key = _digest_arrays_blake2b(raw_p_arr, raw_rpy_arr, extra=(q_nha_tuple, _dh_sig_k))
  if not (use_ik_cache and _lru_get(_CACHE_EXCEL_RAW_IK_OK, raw_ik_key) is not None):
   _, raw_errors, _ = old.giai_ik(raw['input_P'], raw['input_RPY'], old.Q_NHA)
   old._bao_loi_ik(None, raw['input_P'], raw_errors, [])
   if use_ik_cache: _lru_put(_CACHE_EXCEL_RAW_IK_OK, raw_ik_key, True, _MAX_EXCEL_KINEMATICS_CACHE)
  if blend_val > 0.0 and len(raw['input_P']) >= 3:
   p_blend, rpy_blend = blend_corners_g2_bounded(raw['input_P'], raw['input_RPY'], max_dev_mm=0.92 * blend_val)
   data = _subdivide_blended_stroke(p_blend, rpy_blend, raw_rows_arr if len(p_blend) == len(raw_rows_arr) else np.arange(2, 2 + len(p_blend), dtype=np.int64), spacing_mm, old)
  elif len(raw['input_P']) >= 12:
   p_g2, rpy_g2 = _round_corners_dual_g2_d2(raw['input_P'], raw['input_RPY'])
   data = old._vertex_preserving_subdivide_d2(p_g2, rpy_g2, spacing_mm=spacing_mm, old_mod=old)
  else: data = old.tao_d1_theo_buoc(raw['input_P'], raw['input_RPY'], raw_rows_arr.tolist(), spacing_mm)
  if lag_val > 0.0:
   data = {**data, 'P': np.ascontiguousarray(old.apply_brush_lag_compensation(data['P'], lag_mm=lag_val), dtype=np.float64)}
   if len(data['P']) > 1: data['distances'] = np.linalg.norm(np.diff(data['P'], axis=0), axis=1)
  q, errors, jumps = old.giai_ik(data['P'], data['RPY'], old.Q_NHA)
  old._bao_loi_ik(None, data['P'], errors, jumps)
  q_deg = np.degrees(q)
  if len(q_deg) < 2 or not np.all(np.isfinite(q_deg)): raise ValueError('Đoạn Excel d1 cần ít nhất hai điểm IK hữu hạn')
  if np.all((q_deg >= q_min_do_arr - 1e-09) & (q_deg <= q_max_do_arr + 1e-09)): q_deg = np.clip(q_deg, q_min_do_arr, q_max_do_arr)
  d2_dists_arr = data.get('distances_se3') if data.get('distances_se3') is not None else (data.get('distances') if data.get('distances') is not None else (np.linalg.norm(np.diff(data['P'], axis=0), axis=1) if len(data['P']) > 1 else None))
  if d2_dists_arr is not None and len(d2_dists_arr) == len(q_deg) - 1:
   knot_s = _cs0_f(np.maximum(np.asarray(d2_dists_arr, dtype=float), np.maximum(np.linalg.norm(np.diff(q_deg, axis=0), axis=1) * 1e-03, 1e-06)))
   knot_u = knot_s * ((len(q_deg) - 1) / max(float(knot_s[-1]), 1e-12))
   knot_u[-1] = float(len(q_deg) - 1)
  else: knot_u = np.arange(len(q_deg), dtype=float)
  dense_count = (len(q_deg) - 1) * max(1, min(10, 99999 // max(1, len(q_deg) - 1))) + 1
  if dense_count > 100000: raise ValueError('Đường d1 cần quá 100000 điểm trung gian; tăng bước d1 mm')
  u_span = float(len(q_deg) - 1)
  dense_u = np.linspace(0.0, u_span, dense_count)
  u_c2 = _build_lookahead_arclength_u(dense_u / max(u_span, 1.0), knot_u, q_deg, p_xyz=data.get('P'), ramp_frac=0.2 if len(q_deg) >= 8 else (0.32 if len(q_deg) >= 4 else 0.5))
  u_c2[0], u_c2[-1] = 0.0, u_span
  if len(q_deg) >= 3:
   use_pchip_main = _has_sharp_corner_q_p(q_deg, data.get('P')) and np.all(np.diff(knot_u) > 0.0)
   _sp_main = None if use_pchip_main else old._NotAKnotCubicSpline(knot_u, q_deg)
   def _eval_clamped_stroke(u_eval_arr):
    q_ev = _resample_pchip_6ch(knot_u, q_deg, u_eval_arr) if use_pchip_main else _sp_main(u_eval_arr)
    q_ev[0], q_ev[-1] = q_deg[0], q_deg[-1]
    if np.all((q_deg >= q_min_do_arr) & (q_deg <= q_max_do_arr)):
     lim_over = (np.min(q_ev, axis=0) < q_min_do_arr) | (np.max(q_ev, axis=0) > q_max_do_arr)
     runge_over = (np.min(q_ev, axis=0) < np.min(q_deg, axis=0) - 0.5) | (np.max(q_ev, axis=0) > np.max(q_deg, axis=0) + 0.5)
     if not np.any(runge_over):
      idx_seg = np.clip(np.searchsorted(knot_u, u_eval_arr, side='right') - 1, 0, len(q_deg) - 2)
      runge_over = np.any((q_ev < np.minimum(q_deg[idx_seg], q_deg[idx_seg + 1]) - 0.5) | (q_ev > np.maximum(q_deg[idx_seg], q_deg[idx_seg + 1]) + 0.5), axis=0)
     if len(bad_axes := np.flatnonzero(lim_over | runge_over)):
      q_pb = _resample_pchip_6ch(knot_u, q_deg[:, bad_axes], u_eval_arr)
      for k_b, ax_j in enumerate(bad_axes): q_ev[:, int(ax_j)] = np.clip(q_pb[:, k_b], q_min_do_arr[int(ax_j)], q_max_do_arr[int(ax_j)])
      q_ev[0], q_ev[-1] = q_deg[0], q_deg[-1]
    return q_ev
   smooth_q, q_geom = _eval_clamped_stroke(u_c2), _eval_clamped_stroke(dense_u)
  else: smooth_q, q_geom = q_deg[0] + (u_c2 / max(u_span, 1.0))[:, None] * (q_deg[-1] - q_deg[0]), q_deg[0] + (dense_u / max(u_span, 1.0))[:, None] * (q_deg[-1] - q_deg[0])
  if use_ik_cache:
   _ro_entry = (data['P'].copy(), q_deg.copy(), dense_u.copy(), smooth_q.copy(), q_geom.copy())
   for _ro_arr in _ro_entry: _ro_arr.setflags(write=False)
   _lru_put(_IK_GEOM_LRU_CACHE, geom_key, _ro_entry, _MAX_IK_GEOM_CACHE)
 home, scales = np.asarray(old.Q_NHA, dtype=float), np.asarray(steps_per_degree, dtype=float)
 if scales.shape != (6,) or not np.all(np.isfinite(scales)) or np.any(scales <= 0): raise ValueError('Cần hệ số STEP/độ của 6 trục để lập lịch')
 dt_us = round(dt_s * 1000000)
 dt_min_q_us = min(60000, max(10000, int(math.ceil(100000.0 / math.sqrt(max(1.0, float(np.min(accels)))))) * 10))
 if dt_us >= 20000 and float(np.min(rates)) >= 15000.0 and float(np.min(accels)) >= 3000.0 and len(q_deg) >= 3 and _has_sharp_corner_q_p(q_deg, data.get('P')): dt_us = min(dt_us, dt_min_q_us)
 d_acc_cap = np.minimum(accels, 34.0 * scales) if (use_comfort_c23 and len(raw_p_arr) >= 12) else accels
 eff_avoid_res = bool(avoid_resonance)
 _res_bands_ec = _build_campbell_avoid_bands(_TS_GEAR_RATIOS, fn1_hz=eff_fn1_hz, fn2_hz=eff_fn2_hz, zeta=eff_zeta1) if eff_avoid_res else None
 def _quintic_safe(q0_t, q1_t, r_lim, a_lim):
  if not _res_bands_ec: return _quintic_transition(q0_t, q1_t, scales, r_lim, a_lim, dt_us, allow_above_hardware=eff_allow_hw)
  cur_r = np.asarray(r_lim, dtype=np.float64).copy()
  for _ in range(4):
   pts_t, segs_t = _quintic_transition(q0_t, q1_t, scales, cur_r, a_lim, dt_us, allow_above_hardware=eff_allow_hw)
   if len(pts_t) < 2: return pts_t, segs_t
   arr_t = np.asarray(pts_t, dtype=np.float64)
   v_pk = np.max(np.abs(np.diff(arr_t[:, 1:7], axis=0) / np.maximum(np.diff(arr_t[:, 0]), 1e-06)[:, None]), axis=0)
   clamped = False
   for ax_r in (0, 1, 2):
    v_safe = _clamp_vel_outside_bands(float(v_pk[ax_r]), _res_bands_ec[ax_r])
    if v_safe < float(v_pk[ax_r]) - 1e-06:
     cur_r[ax_r] = min(cur_r[ax_r], v_safe * float(scales[ax_r]))
     clamped = True
   if not clamped: return pts_t, segs_t
  return _quintic_transition(q0_t, q1_t, scales, cur_r, a_lim, dt_us, allow_above_hardware=eff_allow_hw)
 d_points, d_segments = _quintic_safe(home, q_deg[0], rates, d_acc_cap)
 def _fit_d1_checked(src_d1, dt_d1_us):
  cur_dt = int(dt_d1_us)
  while True:
   _est = max(math.ceil(float(src_d1[-1, 0]) * 1000000.0 / float(cur_dt)), int(estimate_phase_bottleneck_bounds_fast(src_d1, scales, max_rate=rates, max_accel=accels, interval_us=cur_dt, safety_factor=0.75)['min_segments_safe']))
   if _est <= 180000: return (*fit_timing(src_d1, scales, interval_us=cur_dt, max_rate=rates, max_accel=accels, allow_above_hardware=eff_allow_hw), cur_dt)
   if cur_dt >= 60000: raise ValueError(f'Quỹ đạo quá dài (ước lượng {_est} mẫu > giới hạn an toàn 180000 mẫu ở dt={cur_dt / 1000.0:.2f} ms); hãy rút ngắn chuỗi ký tự, tăng bước d1 hoặc tăng chu kỳ dt')
   next_dt = min(60000, max(cur_dt + 10000, int(math.ceil((cur_dt * max(2.0, _est / 160000.0)) / 10.0)) * 10))
   cur_dt = next_dt if next_dt > cur_dt else 60000
 toppra_info, d1_dt_us, _d1_fb_src = None, dt_us, (lambda: np.column_stack((dense_u * 0.003, smooth_q)))
 if enable_toppra:
  toppra_info = toppra_time_parameterize(q_geom, steps_per_degree=scales, max_motor_rps=rates / ppr_arr, max_motor_accel_rps2=accels / ppr_arr, dt_s=dt_us * 1e-06, pulses_per_rev=ppr_arr, avoid_resonance=eff_avoid_res, res_fn1_hz=eff_fn1_hz, res_fn2_hz=eff_fn2_hz, res_zeta=eff_zeta1)
  d1_ang, _, _ = _repair_quantized_targets_and_angles(toppra_info['q_deg'], scales, dt_us, rates, accels)
  d1_ang[0], d1_ang[-1] = q_geom[0], q_geom[-1]
  d1_points = _arr_to_pts(np.rint(toppra_info['t'] * 1000000.0) * 1e-06, d1_ang)
  try:
   d1_segments = list(to_segments(d1_points, scales, max_rate=rates, max_accel=accels, allow_above_hardware=eff_allow_hw))
  except MotionLimitError:
   d1_source, d1_dt_us = _d1_fb_src(), dt_us
   d1_points, d1_segments, d1_dt_us = _fit_d1_checked(d1_source, d1_dt_us)
 else:
  d1_source = old._build_phase_plane_blended_d1(data['P'], q_deg, scales, rates, accels, dt_us, _q_min_arr_c, _q_max_arr_c, allow_above_hardware=eff_allow_hw, comfort_c23_caps=use_comfort_c23) if (data.get('P') is not None and len(data['P']) == len(q_deg) and (blend_val > 0.0 or len(q_deg) >= 12)) else None
  if d1_source is None: d1_source = _d1_fb_src()
  if d1_dt_us < 60000 and blend_val <= 0.0:
   q_ptp_steps = np.ptp(smooth_q, axis=0) * scales
   slow_mask = (q_ptp_steps > 0.5) & (q_ptp_steps <= 6.0)
   if np.any(slow_mask) and (float(np.max(q_ptp_steps[~slow_mask])) if np.any(~slow_mask) else 0.0) <= 40.0: d1_dt_us = min(60000, max(dt_us, ((dt_us * 2 + 9) // 10) * 10))
  d1_points, d1_segments, d1_dt_us = _fit_d1_checked(d1_source, d1_dt_us)
 d2_points, d2_segments = _quintic_safe(q_deg[-1], home, rates, d_acc_cap)
 accel_quant_floor, d1_accel_quant_floor = (1000000.0 / dt_us) ** 2 + 1.0, (1000000.0 / (dt_us if enable_toppra else d1_dt_us)) ** 2 + 1.0
 pre_zvd_arr, zvd_applied, shaper_info_out = None, False, None
 eff_opt_durations = (d_points[-1][0], d1_points[-1][0], d2_points[-1][0])
 eff_phase_segs, eff_phase_pts = (len(d_segments), len(d1_segments), len(d2_segments)), (len(d_points), len(d1_points), len(d2_points))
 for seam_try in range(13):
  d_arr, d1_arr, d2_arr = np.asarray(d_points, dtype=np.float64), np.asarray(d1_points, dtype=np.float64), np.asarray(d2_points, dtype=np.float64)
  d1_shift, d2_shift = d1_arr[1:].copy(), d2_arr[1:].copy()
  d1_shift[:, 0] += d_arr[-1, 0]
  d2_shift[:, 0] += d_arr[-1, 0] + d1_arr[-1, 0]
  all_pts_arr = np.vstack([d_arr, d1_shift, d2_shift])
  all_pts_arr[:, 0] = np.rint(all_pts_arr[:, 0] * 1000000.0) * 1e-06
  all_pts_arr[0, 1:], all_pts_arr[-1, 1:] = home, home
  if float(compliance_ff_scale or 0.0) > 0.0 and len(all_pts_arr) >= 5: all_pts_arr[:, 1:] = old.apply_openloop_torsional_compliance_ff(all_pts_arr[:, 1:], dt_s=max(1e-04, float(np.median(np.diff(all_pts_arr[:, 0])))), scale=float(compliance_ff_scale), q_ref_deg=home, preserve_endpoints=True)
  shaper_info_out = None
  if eff_zvd_on:
   zvd_dt_us = min(int(dt_us), 10000)
   t_d_us, t_d1_us, t_d2_us, t_tot_us = round(float(d_arr[-1, 0]) * 1e6), round(float(d1_arr[-1, 0]) * 1e6), round(float(d2_arr[-1, 0]) * 1e6), round(float(all_pts_arr[-1, 0]) * 1e6)
   if t_tot_us // zvd_dt_us > 160000: zvd_dt_us = min(60000, max(zvd_dt_us, int(math.ceil((t_tot_us / 160000.0) / 10.0)) * 10))
   pad_us = (zvd_dt_us - (t_tot_us % zvd_dt_us)) if (t_tot_us % zvd_dt_us) else 0
   t_u = np.rint(np.arange((t_tot_us + pad_us) // zvd_dt_us + 1, dtype=np.float64) * float(zvd_dt_us)) * 1e-06
   q_u = _resample_pchip_6ch(all_pts_arr[:, 0], all_pts_arr[:, 1:7], t_u)
   q_u[0], q_u[-1] = home, home
   from . import vibration_shaper as _vs
   _i1 = max(1, min(len(t_u) - 2, int(round(t_d_us / zvd_dt_us))))
   _i2 = max(_i1 + 1, min(len(t_u) - 1, int(round((t_d_us + t_d1_us) / zvd_dt_us))))
   def _run_shaper_3ph(notch_en_cur):
    ts_r, qs_r, si = _vs.shape_joint_trajectory(t_u, q_u, shaper_mode=_SHAPER_MODE_TO_ID[eff_shaper_mode], fn1_hz=eff_fn1_hz, zeta1=eff_zeta1, fn2_hz=eff_fn2_hz, zeta2=eff_zeta2, notch_enable=notch_en_cur, notch_q=eff_notch_q, phase_ranges=[(0, _i1 + 1), (_i1, _i2 + 1), (_i2, len(t_u))])
    ts_a, qs_a = np.asarray(ts_r, dtype=np.float64), np.asarray(qs_r, dtype=np.float64)
    pr, t_rel_us = (si.get('phase_ranges_out') if isinstance(si, dict) else None), np.rint((ts_a - float(ts_a[0])) * 1e6).astype(np.int64)
    tp1 = float(ts_a[pr[0][1] - 1]) if (isinstance(pr, (list, tuple)) and len(pr) == 3 and 0 < pr[0][1] <= len(ts_a)) else None
    tp2 = float(ts_a[pr[1][1] - 1]) if (isinstance(pr, (list, tuple)) and len(pr) == 3 and 0 < pr[1][1] <= len(ts_a)) else None
    dt_su = np.diff(t_rel_us)
    if bool(np.any((dt_su < 2000) | (dt_su > 60000) | (dt_su % 10 != 0))):
     dt_g = min(zvd_dt_us, 5000)
     tz = np.rint(np.arange(max(2, int(math.ceil(float(ts_a[-1] - ts_a[0]) * 1e6 / dt_g))) + 1, dtype=np.float64) * float(dt_g)) * 1e-06
     qz = _resample_pchip_6ch(ts_a - float(ts_a[0]), qs_a, np.clip(tz, 0.0, float(ts_a[-1] - ts_a[0])))
    else: tz, qz = t_rel_us.astype(np.float64) * 1e-06, qs_a
    return tz, qz, si, tp1, tp2
   t_zvd, q_zvd, sh_inf, _t_p1, _t_p2 = _run_shaper_3ph(eff_notch_en)
   if bool(np.any((q_zvd < q_min_do_arr) | (q_zvd > q_max_do_arr))):
    if eff_shaper_mode in ('ZV', 'ZVD', 'EI', '2-MODE') and eff_notch_en:
     t_zvd, q_zvd, sh_inf, _t_p1, _t_p2 = _run_shaper_3ph(False)
     if isinstance(sh_inf, dict): sh_inf = {**sh_inf, 'notch_fallback_limit': True}
    q_zvd = np.clip(q_zvd, q_min_do_arr, q_max_do_arr)
   pre_q_full = np.vstack([q_u, np.repeat(home[None, :], len(q_zvd) - len(q_u), axis=0)]) if len(q_zvd) >= len(q_u) else _resample_pchip_6ch(t_u, q_u, np.clip(t_zvd, 0.0, float(t_u[-1])))
   pre_zvd_arr, all_pts_arr = np.column_stack((t_zvd, pre_q_full)), np.column_stack((t_zvd, q_zvd))
   all_pts_arr[0, 1:], all_pts_arr[-1, 1:] = home, home
   tot_vs_s = float(all_pts_arr[-1, 0])
   eff_opt_durations = (_t_p1, _t_p2 - _t_p1, tot_vs_s - _t_p2) if (_t_p1 is not None and _t_p2 is not None and 1e-3 < _t_p1 < _t_p2 < tot_vs_s - 1e-3) else (t_d_us * 1e-6, t_d1_us * 1e-6, max(1e-3, tot_vs_s - (t_d_us + t_d1_us) * 1e-6))
   shaper_info_out = dict(sh_inf) if isinstance(sh_inf, dict) else {'mode': eff_shaper_mode}
   shaper_info_out.setdefault('engine', 'vibration_shaper')
   zvd_applied = True
  else:
   eff_opt_durations = (d_points[-1][0], d1_points[-1][0], d2_points[-1][0])
   eff_phase_segs, eff_phase_pts, zvd_applied = (len(d_segments), len(d1_segments), len(d2_segments)), (len(d_points), len(d1_points), len(d2_points)), False
  if any(abs(d) > 1e-09 for d in eff_driver_delay_ms):
   all_pts_arr = apply_driver_delay_compensation(all_pts_arr, eff_driver_delay_ms, preserve_endpoints=True)
  if not np.all(np.isfinite(all_pts_arr)) or (len(all_pts_arr) > 1 and not np.all(np.diff(all_pts_arr[:, 0]) > 0.0)): raise ValueError('Quỹ đạo sau lập lịch chứa mốc thời gian không tăng nghiêm ngặt hoặc giá trị không hữu hạn')
  pts_ok, segs_ok, q_ok, exc_s = _build_or_repair_segs(all_pts_arr[:, 0], all_pts_arr[:, 1:], scales, rates, accels, eff_allow_hw, endpoints=(home, home))
  if pts_ok is not None:
   all_pts_arr[:, 1:], points, segments = q_ok, pts_ok, segs_ok
   if zvd_applied:
    eff_phase_segs = _split_phase_seg_counts(all_pts_arr[:, 0], eff_opt_durations[0], eff_opt_durations[1])
    eff_phase_pts = tuple(c + 1 for c in eff_phase_segs)
   break
  if seam_try >= 12: raise exc_s
  seam_scale = max(0.4, 1.0 - 0.05 * (seam_try + 1))
  eff_accels, d1_eff_accels = np.maximum(accels * seam_scale, np.minimum(accels, accel_quant_floor)), np.maximum(accels * seam_scale, np.minimum(accels, d1_accel_quant_floor))
  if enable_toppra: d1_source, d1_dt_us = _d1_fb_src(), dt_us
  d1_points, d1_segments = fit_timing(d1_source, scales, interval_us=d1_dt_us, max_rate=rates, max_accel=d1_eff_accels, allow_above_hardware=eff_allow_hw)
  if seam_try >= 2:
   eff_d_acc = np.minimum(eff_accels, 34.0 * scales) if (use_comfort_c23 and len(raw_p_arr) >= 12) else eff_accels
   d_points, d_segments = _quintic_transition(home, q_deg[0], scales, rates, eff_d_acc, dt_us, allow_above_hardware=eff_allow_hw)
   d2_points, d2_segments = _quintic_transition(q_deg[-1], home, scales, rates, eff_d_acc, dt_us, allow_above_hardware=eff_allow_hw)
 lqr_precomp_info = None
 if lqr_mode is not None and int(lqr_mode) == 2:
  try:
   from . import lqr_encoder_ctrl as _lqr
   _pts_lqr, lqr_precomp_info = _lqr.precompensate_trajectory_lqr_enc(points, motor_ppr=ppr_arr, flags=int(lqr_flags) & 0xFF, gain_scale=float(lqr_gain_scale), axis_kp_scale=(1.0,) * 6 if lqr_axis_kp_scale is None else tuple(float(x) for x in lqr_axis_kp_scale))
   _lqr_arr = np.asarray(_pts_lqr, dtype=np.float64)
   if _lqr_arr.ndim == 2 and _lqr_arr.shape[1] == 7 and len(_lqr_arr) >= 2 and bool(np.all(np.isfinite(_lqr_arr))):
    _lqr_arr[0, 1:], _lqr_arr[-1, 1:] = home, home
    _lp, _ls, _lq, _ = _build_or_repair_segs(_lqr_arr[:, 0], _lqr_arr[:, 1:], scales, rates, accels, eff_allow_hw, endpoints=(home, home))
    if _lp is not None: _lqr_arr[:, 1:], segments, all_pts_arr, points = _lq, _ls, _lqr_arr, _lp
  except (ImportError, ValueError, MotionLimitError) as exc: lqr_precomp_info = {'applied': False, 'lqr_mode': 2, 'reason': str(exc)}
 if info is not None:
  raw_p, d2_p = raw.get('input_P'), data.get('P')
  raw_dists = np.linalg.norm(np.diff(raw_p, axis=0), axis=1) if raw_p is not None and len(raw_p) > 1 else None
  d2_dists = data.get('distances') if data.get('distances') is not None else (np.linalg.norm(np.diff(d2_p, axis=0), axis=1) if d2_p is not None and len(d2_p) > 1 else None)
  min_sin_q5, safe_feed_pct = float(np.min(np.abs(np.sin(np.radians(all_pts_arr[:, 5]))))), compute_trajectory_safe_feed_override_max_pct(all_pts_arr, pulses_per_rev=ppr_arr)
  info.update({
   **_compute_safety_metrics(all_pts_arr),
   'optimized_durations': eff_opt_durations, 'planning_segments': len(segments), 'phase_segments': eff_phase_segs, 'segments': segments,
   'toppra_enabled': bool(enable_toppra), 'zvd_enabled': bool(eff_zvd_on), 'shaper_mode': eff_shaper_mode, 'corner_blend_mm': blend_val,
   'zvd_f_hz': float(eff_fn1_hz), 'zvd_zeta': float(eff_zeta1), 'shaper_fn1_hz': float(eff_fn1_hz), 'shaper_zeta1': float(eff_zeta1),
   'shaper_fn2_hz': float(eff_fn2_hz), 'shaper_zeta2': float(eff_zeta2), 'notch_enable': bool(eff_notch_en), 'notch_q': float(eff_notch_q),
   'driver_delay_ms': eff_driver_delay_ms,
   'brush_lag_mm': lag_val, 'pulses_per_rev': ppr_val, 'motor_ppr': tuple(int(round(x)) if abs(x - round(x)) < 1e-06 else float(x) for x in ppr_arr),
   'v_eff_rps': tuple(float(r / p) for r, p in zip(rates, ppr_arr)), 'effective_max_rate': tuple(float(r) for r in rates),
   'compliance_ff_scale': float(compliance_ff_scale or 0.0), 'max_safe_feed_pct': safe_feed_pct, 'safe_feed_override_max_pct': safe_feed_pct,
   'raw_d2_length_mm': float(np.sum(raw_dists)) if raw_dists is not None else 0.0, 'raw_d2_se3_length_mm': float(np.sum(old._se3_segment_lengths_and_arc(raw_p_arr, raw_rpy_arr)[0])),
   'has_rpy_variation': bool_is_6d_orient, 'd2_length_mm': float(np.sum(d2_dists)) if d2_dists is not None else 0.0, 'd2_points_count': len(d2_p) if d2_p is not None else 0,
   'phase_points': eff_phase_pts, 'max_raw_step_mm': float(np.max(raw_dists)) if raw_dists is not None and len(raw_dists) > 0 else 0.0,
   'velocity_profile': 'scurve_c2_cruise_corner_lookahead', 'min_abs_sin_q5': min_sin_q5, 'near_wrist_singularity': bool(min_sin_q5 < 0.08715574274765817), 'ik_cache_hit': bool(ik_cache_hit),
  })
  for k_opt, v_opt in (('lqr_mode', int(lqr_mode) if lqr_mode is not None else None), ('shaper_info', shaper_info_out), ('lqr_precomp', lqr_precomp_info), ('toppra_profile', toppra_info)):
   if v_opt is not None: info[k_opt] = v_opt
  if zvd_applied and pre_zvd_arr is not None: info.update(pre_zvd_points=pre_zvd_arr, pre_zvd_durations=(float(d_arr[-1, 0]), float(d1_arr[-1, 0]), float(d2_arr[-1, 0])), q_raw=pre_zvd_arr[:, 1:].copy())
  try:
   from . import vibration_shaper as _vs_res
   info['resonance_check'] = _vs_res.analyze_velocity_resonance(np.diff(all_pts_arr[:, 1:7], axis=0) / np.maximum(np.diff(all_pts_arr[:, 0]), 1e-06)[:, None], fn1_hz=float(eff_fn1_hz), fn2_hz=float(eff_fn2_hz), zeta=float(eff_zeta1), ppr=ppr_arr, gear_ratios=_TS_GEAR_RATIOS)
  except ImportError: pass
 return points
def _enrich_retime_limit_error(exc, pts_arr, counts, scales, max_rate, max_accel):
 scales_arr = scales if isinstance(scales, np.ndarray) and scales.dtype == np.float64 else np.asarray(scales, dtype=np.float64)
 rate_limits, accel_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP'), _axis_limits(max_accel, 'Giới hạn gia tốc STEP')
 targets = np.rint(pts_arr[:, 1:] * scales_arr).astype(np.int64)
 intervals = np.rint(np.diff(pts_arr[:, 0]) * 1000000).astype(np.int64)
 intervals_col = intervals[:, None]
 rates = np.diff(targets, axis=0) * 1000000 / intervals_col
 allowance = accel_limits * intervals_col / 1000000 + 1000000.0 / intervals_col
 delta_rates = np.empty_like(rates)
 delta_rates[0] = rates[0]
 if len(rates) > 1: delta_rates[1:] = np.diff(rates, axis=0)
 rate_mask, accel_mask, stop_mask = np.abs(rates) > rate_limits[None, :] + 1e-09, np.abs(delta_rates) > allowance + 1e-09, np.abs(rates[-1]) > allowance[-1] + 1e-09
 c1, c2, c3 = counts
 phase_notes, violated_phases, violated_axes_set, phase_violations, first_phase = [], [], set(), {}, None
 for idx_p, (pname, s0, s1) in enumerate((('d1', 0, c1), ('d2', c1, c1 + c2), ('d3', c1 + c2, c1 + c2 + c3))):
  r_ax = [int(a) + 1 for a in np.where(np.any(rate_mask[s0:s1], axis=0))[0]]
  a_sub = np.any(accel_mask[s0 + 1:s1], axis=0) if s1 > s0 + 1 else np.zeros(6, dtype=bool)
  a_sub = (a_sub | accel_mask[0]) if s0 == 0 else (a_sub | (np.abs(rates[s0]) > allowance[s0] + 1e-09) | (accel_mask[s0] & ~(np.abs(rates[s0 - 1]) > allowance[s0 - 1] + 1e-09)))
  a_sub = (a_sub | (accel_mask[s1] & ((np.abs(rates[s1 - 1]) > allowance[s1 - 1] + 1e-09) | ~(np.abs(rates[s1]) > allowance[s1] + 1e-09)))) if idx_p < 2 else (a_sub | stop_mask)
  a_ax = [int(a) + 1 for a in np.where(a_sub)[0]]
  if not (r_ax or a_ax): continue
  violated_phases.append(pname)
  if first_phase is None: first_phase = pname
  ax_union = sorted(set(r_ax) | set(a_ax))
  violated_axes_set.update(ax_union)
  _exc_entry = lambda pk, lm: (round(pk, 1), round(lm, 1), round(max(0.0, (pk / lm - 1.0) * 100.0) if lm > 0.0 else 0.0, 1))
  rate_exceeded = {f'J{a}': _exc_entry(float(np.max(np.abs(rates[s0:s1, a - 1]))), float(rate_limits[a - 1])) for a in r_ax} if (r_ax and s1 > s0) else {}
  accel_exceeded = {}
  if a_ax and s1 > s0:
   eff_acc = np.abs(delta_rates[s0:s1]) / np.maximum(intervals[s0:s1, None] / 1000000.0, 1e-09)
   for a in a_ax:
    pk = float(np.max(eff_acc[:, a - 1]))
    if idx_p == 2 and len(intervals) > 0: pk = max(pk, float(abs(rates[-1, a - 1]) / max(intervals[-1] / 1000000.0, 1e-09)))
    accel_exceeded[f'J{a}'] = _exc_entry(pk, float(accel_limits[a - 1]))
  phase_violations[pname] = {'axes': tuple(ax_union), 'joint_labels': tuple(f'J{a}' for a in ax_union), 'rate_axes': tuple(r_ax), 'accel_axes': tuple(a_ax), 'rate_exceeded': rate_exceeded, 'accel_exceeded': accel_exceeded}
  parts = []
  for ax_l, exc_d, unit_s, tag_s in ((r_ax, rate_exceeded, 'STEP/s', 'vượt V max'), (a_ax, accel_exceeded, 'STEP/s²', 'vượt A max')):
   if ax_l: parts.append(', '.join(f"Trục {a} (J{a}: {exc_d[f'J{a}'][0]:.0f}/{exc_d[f'J{a}'][1]:.0f} {unit_s}, +{exc_d[f'J{a}'][2]:.1f}%)" if f'J{a}' in exc_d else f'Trục {a} (J{a})' for a in ax_l) + f' {tag_s}')
  phase_notes.append(f"{pname} ({'; '.join(parts)})")
 violated_axes = sorted(violated_axes_set) if violated_axes_set else [exc.axis]
 if not violated_phases: violated_phases = [exc.phase or 'd1']
 phases_str = ', '.join(violated_phases)
 axes_str = ', '.join((f'Trục {a} (J{a})' for a in violated_axes))
 summary = ' | '.join(phase_notes) if phase_notes else axes_str
 detail_msg = f'Vi phạm giới hạn thủ công (Đoạn: {phases_str}; Trục: {axes_str}) tại {summary}'
 return MotionLimitError(exc.kind, exc.axis, exc.stamp, exc.actual, exc.limit, phase=first_phase or 'd1', detail=detail_msg, violated_axes=violated_axes, violated_phases=violated_phases, phase_violations=phase_violations)
def retime_phases(points, original_durations, requested_durations, scales, max_rate, max_accel, allow_above_hardware=False, pulses_per_rev=None, *, motor_ppr=None, v_max_rps=None, a_max_rps2=None, max_step_hz=None, pre_zvd_points=None, enable_zvd=None, zvd_f_hz=_TS_HARMONIC_F_NOM_HZ, zvd_zeta=_TS_HARMONIC_ZETA, dt_s=None, info=None, shaper_mode=None, shaper_fn2_hz=None, shaper_zeta2=None, notch_enable=False, notch_q=4.5, driver_delay_ms=None, _isfinite=math.isfinite, _ceil=math.ceil):
 """Resample each existing phase to exact requested durations while preserving source phase sampling density (and re-shaping on physical clock)."""
 eff_driver_delay_r = normalize_driver_delay_ms(driver_delay_ms if driver_delay_ms is not None else (info.get('driver_delay_ms') if isinstance(info, dict) else None))
 if shaper_mode is None:
  _im = info.get('shaper_mode', 'ZVD') if isinstance(info, dict) else 'ZVD'
  _mode_use = 'ZVD' if (enable_zvd is True and str(_im).strip().upper() in ('OFF', 'NONE')) else _im
  _enable_use = info.get('zvd_enabled') if (enable_zvd is None and isinstance(info, dict) and 'zvd_enabled' in info) else enable_zvd
 else: _mode_use, _enable_use = shaper_mode, enable_zvd
 eff_zvd_on, eff_shaper_mode = _resolve_shaper_mode(_enable_use, _mode_use)
 eff_ne_r = bool(notch_enable) or (eff_shaper_mode == 'NOTCH')
 if (not eff_zvd_on) and eff_ne_r: eff_zvd_on, eff_shaper_mode = True, 'NOTCH'
 def _finish_retime(pts_out, segs_out, counts_out):
  if isinstance(info, dict): info.update(_compute_safety_metrics(np.asarray(pts_out, dtype=np.float64)))
  return (pts_out, segs_out, counts_out)
 if len(original_durations) != 3 or len(requested_durations) != 3: raise ValueError('Cần đủ ba thời gian d1, d2, d3')
 source = points if isinstance(points, np.ndarray) and points.dtype == np.float64 else np.asarray(points, dtype=np.float64)
 if source.ndim != 2 or source.shape[1] != 7 or len(source) < 2: raise ValueError('Chưa có quỹ đạo ba đoạn đã kiểm tra')
 orig_vals = [float(x) for x in original_durations]
 ends = np.cumsum(orig_vals)
 if abs(ends[-1] - source[-1, 0]) > 1e-06: raise ValueError('Thời gian ba đoạn không khớp lịch quỹ đạo')
 req_vals = [float(r) for r in requested_durations]
 if bad_pos := [f'd{i}' for i, r in enumerate(req_vals, 1) if not _isfinite(r) or r <= 0]: raise ValueError(f"{', '.join(bad_pos)}: thời gian phải là số dương hữu hạn")
 ticks_list = [round(r * 100000) for r in req_vals]
 if bad_grid := [f'd{i}' for i, (r, tk) in enumerate(zip(req_vals, ticks_list), 1) if abs(r * 100000 - tk) > 1e-06]: raise ValueError(f"{', '.join(bad_grid)}: thời gian phải nằm trên lưới 10 µs của STM32")
 if bad_min := [f'd{i}' for i, tk in enumerate(ticks_list, 1) if tk < 200]: raise ValueError(f"{', '.join(bad_min)}: thời gian tối thiểu một đoạn MOVE là 2 ms")
 src_t, src_q = np.ascontiguousarray(source[:, 0], dtype=np.float64), np.ascontiguousarray(source[:, 1:], dtype=np.float64)
 dt_src, dq_src, n_seg_max = np.diff(src_t), np.diff(src_q, axis=0), max(0, len(src_t) - 2)
 inv_dt_src = np.where(dt_src > 0.0, 1.0 / np.maximum(dt_src, 1e-300), 0.0)
 starts, min_counts, max_counts = [0.0, float(ends[0]), float(ends[1])], [max(1, _ceil(tk / 6000)) for tk in ticks_list], [max(1, tk // 200) for tk in ticks_list]
 for idx_m, (mn_c, mx_c) in enumerate(zip(min_counts, max_counts), 1):
  if mn_c > mx_c: raise ValueError(f'd{idx_m}: không chia được thời gian thành đoạn MOVE 2–60 ms')
 base_counts, global_med_ticks = [], min(6000, max(200, int(round(float(np.median(dt_src)) * 100000.0)) if len(dt_src) > 0 else 3000))
 for k in range(3):
  i0, i1 = int(np.searchsorted(src_t, starts[k] - 1e-09, side='left')), int(np.searchsorted(src_t, float(ends[k]) + 1e-09, side='right')) - 1
  orig_c, tk = max(0, i1 - i0), ticks_list[k]
  if orig_c > 0 and abs(req_vals[k] - orig_vals[k]) <= 1e-06 and (min_counts[k] <= orig_c <= max_counts[k]): base_counts.append(orig_c)
  else:
   step_tk = min(6000, max(200, int(round(float(np.median(dt_src[i0:i1])) * 100000.0)) if (orig_c > 0 and i1 > i0) else (round(orig_vals[k] * 100000.0 / orig_c) if orig_c > 0 else global_med_ticks)))
   base_counts.append(min(max_counts[k], max(min_counts[k], max(1, round(tk / step_tk)))))
 if sum(base_counts) > 100000:
  if sum(min_counts) > 100000: raise ValueError('Lịch cần quá 100000 đoạn MOVE')
  excess, slack = sum(base_counts) - 100000, [b - m for b, m in zip(base_counts, min_counts)]
  if (tot_slack := sum(slack)) > 0: base_counts = [base_counts[k] - min(slack[k], int(_ceil(excess * slack[k] / tot_slack))) for k in range(3)]
 for idx_m, (ticks, count) in enumerate(zip(ticks_list, base_counts), 1):
  base, extra = divmod(ticks, count)
  if base < 200 or base + (1 if extra else 0) > 6000: raise ValueError(f'd{idx_m}: không chia được thời gian thành đoạn MOVE 2–60 ms')
 def _build_retimed(cand_counts):
  phase_blocks, offset_ticks, start = [source[:1]], 0, 0.0
  for end, ticks, count in zip(ends, ticks_list, cand_counts):
   if count < 1: return None
   base, extra = divmod(ticks, count)
   if base < 200 or base + (1 if extra else 0) > 6000: return None
   step_ticks = np.full(count, base, dtype=np.int64)
   if extra: step_ticks[:extra] += 1
   local_ticks = np.cumsum(step_ticks)
   original_t = start + (end - start) * (local_ticks / float(ticks))
   original_t[-1] = end
   block = np.empty((count, 7), dtype=np.float64)
   block[:, 0] = (offset_ticks + local_ticks) / 100000.0
   idx = np.clip(np.searchsorted(src_t, original_t, side='right') - 1, 0, n_seg_max)
   block[:, 1:] = src_q[idx] + np.clip((original_t - src_t[idx]) * inv_dt_src[idx], 0.0, 1.0)[:, None] * dq_src[idx]
   phase_blocks.append(block)
   offset_ticks, start = offset_ticks + ticks, end
  arr = np.vstack(phase_blocks)
  arr[-1, 1:] = src_q[-1]
  return arr
 scales_arr = np.asarray(scales, dtype=np.float64)
 rate_limits_arr, accel_limits_arr, _, _, eff_allow_hw = _resolve_effective_limits_and_ppr(max_rate, max_accel, scales=scales_arr, pulses_per_rev=pulses_per_rev, motor_ppr=motor_ppr, allow_above_hardware=allow_above_hardware, v_max_rps=v_max_rps, a_max_rps2=a_max_rps2, max_step_hz=max_step_hz)
 _ep = (source[0, 1:], src_q[-1])
 if eff_zvd_on:
  pz_arr = np.asarray(pre_zvd_points, dtype=np.float64) if pre_zvd_points is not None else source
  pz_t = np.ascontiguousarray(pz_arr[:, 0], dtype=np.float64) if (pz_arr.ndim == 2 and len(pz_arr) >= 2 and pz_arr.shape[1] == 7) else (np.linspace(0.0, float(src_t[-1]), len(pz_arr), dtype=np.float64) if (pz_arr.ndim == 2 and len(pz_arr) >= 2 and pz_arr.shape[1] == 6) else None)
  pz_q = np.ascontiguousarray(pz_arr[:, 1:] if pz_arr.shape[1] == 7 else pz_arr, dtype=np.float64) if pz_t is not None else None
  if pz_t is not None and pz_q is not None:
   tail_idx, end_q_ref = len(pz_q) - 1, pz_q[-1]
   while tail_idx > 1 and float(np.max(np.abs(pz_q[tail_idx - 1] - end_q_ref))) <= 1e-09: tail_idx -= 1
   active_end_idx = min(len(pz_q) - 1, tail_idx + 1)
   t_active_tot, f_hz_val, z_val = float(pz_t[active_end_idx]), float(zvd_f_hz), float(zvd_zeta)
   from . import vibration_shaper as _vs_r
   mode_id_r = _SHAPER_MODE_TO_ID[eff_shaper_mode]
   eff_fn2_r = 10.20 if shaper_fn2_hz is None else max(1.5, min(250.0, float(shaper_fn2_hz)))
   eff_z2_r = 0.035 if shaper_zeta2 is None else max(0.0, min(0.85, float(shaper_zeta2)))
   eff_nq_r = max(1.0, min(20.0, float(notch_q)))
   fir_tail_s = float(_vs_r.design_shaper(mode_id_r, f_hz_val, z_val, eff_fn2_r, eff_z2_r, use_zss=False)['duration_s']) if mode_id_r in (1, 2, 3, 4) else 0.0
   notch_tail_s = max(0.05, min(0.50, (2.0 * eff_nq_r) / (math.pi * max(min(f_hz_val, eff_fn2_r), 1.5)))) if eff_ne_r else 0.0
   zvd_tail_s, tot_req_ticks = fir_tail_s + notch_tail_s, sum(ticks_list)
   if tot_req_ticks > max(200, int(_ceil(zvd_tail_s * 100000.0))) + 400 and t_active_tot > 1e-06:
    max_f_r = max(f_hz_val, eff_fn2_r) if mode_id_r == 4 else f_hz_val
    max_dt_tk = min(500, max(200, int(math.floor(min(0.005, 0.9 / (2.35 * max_f_r)) * 100000.0))))
    step_tk = max(200, min(max_dt_tk, round(float(dt_s) * 100000.0) if (dt_s is not None and _isfinite(float(dt_s)) and 0.002 <= float(dt_s) <= 0.060) else 500))
    n_tot_segs = min(tot_req_ticks // 200, max(_ceil(tot_req_ticks / 6000), max(6, min(100000, int(round(tot_req_ticks / float(step_tk)))))))
    dt_zvd_u = (tot_req_ticks / float(max(1, n_tot_segs))) * 1e-05
    n_tail_use = max(1, int(_ceil(zvd_tail_s / dt_zvd_u)))
    if n_tot_segs > n_tail_use + 2:
     s_e0, s_e1 = (float(ends[0]), float(ends[1])) if (float(ends[1]) < t_active_tot - 1e-06 and float(ends[0]) < float(ends[1])) else (float(ends[0]) * (t_active_tot / max(float(ends[-1]), 1e-12)), float(ends[1]) * (t_active_tot / max(float(ends[-1]), 1e-12)))
     pz_t_act, pz_q_act, (q_min_r, q_max_r, _, _) = pz_t[:active_end_idx + 1], pz_q[:active_end_idx + 1], _q_lim_pair()
     for _ in range(2):
      t_u_arr = np.arange(max(2, n_tot_segs - n_tail_use) + 1, dtype=np.float64) * dt_zvd_u
      t_mot_end = float(t_u_arr[-1])
      r_e0, r_e1 = (float(req_vals[0]), float(req_vals[0] + req_vals[1])) if (req_vals[0] + req_vals[1] < t_mot_end - 1e-06 and req_vals[0] > 0.0 and req_vals[1] > 0.0) else (t_mot_end * (float(req_vals[0]) / max(float(sum(req_vals)), 1e-12)), t_mot_end * (float(req_vals[0] + req_vals[1]) / max(float(sum(req_vals)), 1e-12)))
      q_mot_u = _resample_pchip_6ch(pz_t_act, pz_q_act, np.interp(t_u_arr, (0.0, r_e0, r_e1, t_mot_end), (0.0, s_e0, s_e1, t_active_tot)))
      q_mot_u[0], q_mot_u[-1] = _ep
      t_sh_r, q_sh_r, sh_inf_r = _vs_r.shape_joint_trajectory(t_u_arr, q_mot_u, shaper_mode=mode_id_r, fn1_hz=f_hz_val, zeta1=z_val, fn2_hz=eff_fn2_r, zeta2=eff_z2_r, notch_enable=eff_ne_r, notch_q=eff_nq_r, phase_ranges=None)
      t_sh_r, q_shaped_z = np.asarray(t_sh_r, dtype=np.float64), np.asarray(q_sh_r, dtype=np.float64)
      if (n_ta := int(round(max(0.0, float(t_sh_r[-1]) - t_mot_end) / dt_zvd_u))) == n_tail_use or n_tot_segs <= n_ta + 2: break
      n_tail_use = n_ta
     ne_used = eff_ne_r
     if bool(np.any((q_shaped_z < q_min_r) | (q_shaped_z > q_max_r))):
      if mode_id_r in (1, 2, 3, 4) and eff_ne_r:
       t_sh_r, q_sh_r, sh_inf_r = _vs_r.shape_joint_trajectory(t_u_arr, q_mot_u, shaper_mode=mode_id_r, fn1_hz=f_hz_val, zeta1=z_val, fn2_hz=eff_fn2_r, zeta2=eff_z2_r, notch_enable=False, notch_q=eff_nq_r, phase_ranges=None)
       t_sh_r, q_shaped_z, ne_used = np.asarray(t_sh_r, dtype=np.float64), np.asarray(q_sh_r, dtype=np.float64), False
      q_shaped_z = np.clip(q_shaped_z, q_min_r, q_max_r)
     q_shaped_z[0], q_shaped_z[-1] = _ep
     n_segs_z = len(q_shaped_z) - 1
     b_z, e_z = divmod(tot_req_ticks, n_segs_z)
     if not (200 <= b_z and b_z + (1 if e_z else 0) <= 6000 and n_segs_z <= 100000):
      t_sh_rel = t_sh_r - float(t_sh_r[0])
      q_shaped_z = np.clip(_resample_pchip_6ch(t_sh_rel, q_shaped_z, np.linspace(0.0, float(t_sh_rel[-1]), n_tot_segs + 1, dtype=np.float64)), q_min_r, q_max_r)
      q_shaped_z[0], q_shaped_z[-1] = _ep
      n_segs_z = n_tot_segs
      b_z, e_z = divmod(tot_req_ticks, n_segs_z)
     if 200 <= b_z and b_z + (1 if e_z else 0) <= 6000:
      dz_tk = np.full(n_segs_z, b_z, dtype=np.int64)
      if e_z: dz_tk[:e_z] += 1
      t_col_z = _cs0_f(dz_tk) * 1e-05
      counts_z = _split_phase_seg_counts(t_col_z, req_vals[0], req_vals[1])
      def _commit_zvd_info(pts_mat):
       if info is not None:
        pre_q = np.vstack([q_mot_u, np.repeat(src_q[-1:], len(pts_mat) - len(q_mot_u), axis=0)]) if len(pts_mat) >= len(q_mot_u) else _resample_pchip_6ch(t_u_arr, q_mot_u, np.clip(t_col_z, 0.0, float(t_u_arr[-1])))
        sh_out = {**(sh_inf_r if isinstance(sh_inf_r, dict) else {'mode': eff_shaper_mode}), 't_out_s': float(t_col_z[-1]), 'n_out': int(len(pts_mat)), 'engine': 'vibration_shaper'}
        info.update(pre_zvd_points=np.column_stack((t_col_z, pre_q)), zvd_enabled=True, shaper_mode=eff_shaper_mode, zvd_f_hz=f_hz_val, zvd_zeta=z_val, shaper_fn1_hz=f_hz_val, shaper_zeta1=z_val, shaper_fn2_hz=eff_fn2_r, shaper_zeta2=eff_z2_r, notch_enable=bool(ne_used), notch_q=eff_nq_r, driver_delay_ms=eff_driver_delay_r, shaper_info=sh_out)
      if any(abs(d) > 1e-09 for d in eff_driver_delay_r):
       q_shaped_z = apply_driver_delay_compensation(np.column_stack((t_col_z, q_shaped_z)), eff_driver_delay_r, preserve_endpoints=True)[:, 1:7]
      out_z, segs_z, _, _ = _build_or_repair_segs(t_col_z, q_shaped_z, scales, rate_limits_arr, accel_limits_arr, eff_allow_hw, endpoints=_ep, dt_us_in=dz_tk * 10, on_ok=_commit_zvd_info)
      if out_z is not None: return _finish_retime(out_z, segs_z, counts_z)
 all_out = _build_retimed(base_counts)
 out_0, segs_0, _, first_exc = _build_or_repair_segs(all_out[:, 0], all_out[:, 1:], scales, rate_limits_arr, accel_limits_arr, eff_allow_hw, endpoints=_ep)
 if out_0 is not None: return _finish_retime(out_0, segs_0, tuple(base_counts))
 enriched_first = _enrich_retime_limit_error(first_exc, all_out, base_counts, scales, rate_limits_arr, accel_limits_arr)
 phase_map = {'d1': 0, 'd2': 1, 'd3': 2}
 viol_indices = [phase_map[p] for p in getattr(enriched_first, 'violated_phases', ()) if p in phase_map] or [0, 1, 2]
 tried, candidates, step_us_grid = {tuple(base_counts)}, [], (2000, 2500, 3000, 1500, 1000, 4000, 5000, 6000, 500, 200)
 def _add_cand(c_l):
  tc = tuple(c_l)
  if tc not in tried and sum(c_l) <= 100000:
   tried.add(tc)
   candidates.append(c_l)
 for p_idx in viol_indices:
  tk_p, mn_p, mx_p, c0 = ticks_list[p_idx], min_counts[p_idx], max_counts[p_idx], base_counts[p_idx]
  for cn in [c0 + d for d in (1, -1, 2, -2, 3, -3, 4, -4, 6, -6, 8, -8, 12, -12, 16, -16, 24, -24)] + [v for su in step_us_grid for v in (max(1, round(tk_p / su)), max(1, _ceil(tk_p / su)))]:
   if mn_p <= cn <= mx_p: _add_cand([cn if k == p_idx else base_counts[k] for k in range(3)])
 for dc in (1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 6, -6, 8, -8, 12, -12): _add_cand([min(max_counts[k], max(min_counts[k], base_counts[k] + dc)) for k in range(3)])
 for su in step_us_grid: _add_cand([min(max_counts[k], max(min_counts[k], max(1, round(ticks_list[k] / su)))) for k in range(3)])
 for cand_counts in candidates:
  if (cand_arr := _build_retimed(cand_counts)) is None: continue
  c_out, c_segs, _, _ = _build_or_repair_segs(cand_arr[:, 0], cand_arr[:, 1:], scales, rate_limits_arr, accel_limits_arr, eff_allow_hw, endpoints=_ep)
  if c_out is not None: return _finish_retime(c_out, c_segs, tuple(cand_counts))
 raise enriched_first from first_exc
def segments_array_to_move_payloads(segments_array):
 """Zero-copy Direct Binary Stream Bridge (28B MOVE <I6i)."""
 raw = np.asarray(segments_array)
 if raw.ndim != 2 or raw.shape[1] != 7: raise ValueError('segments_array phải có shape (M, 7)')
 if (M := len(raw)) == 0: return b''
 if raw.dtype == np.dtype('<i4') and np.all(raw[:, 0] >= 0): return np.ascontiguousarray(raw, dtype='<i4').tobytes()
 if not np.all(np.isfinite(raw)): raise ValueError('segments_array chứa giá trị không hữu hạn')
 us_col, st_col = raw[:, 0], raw[:, 1:7]
 if np.any(us_col < 0) or np.any(us_col > 4294967295) or np.any(st_col < -2147483648) or np.any(st_col > 2147483647): raise ValueError('STEP target hoặc interval_us vượt biên gói 28B MOVE (<I6i)')
 is_flt = np.issubdtype(raw.dtype, np.floating)
 if np.all(us_col <= 2147483647): return np.ascontiguousarray(np.rint(raw) if is_flt else raw, dtype='<i4').tobytes()
 move_arr = np.empty(M, dtype=_get_move_struct_dtype())
 move_arr['interval_us'] = (np.rint(us_col) if is_flt else us_col).astype('<u4')
 move_arr['steps'] = (np.rint(st_col) if is_flt else st_col).astype('<i4')
 return move_arr.tobytes()
class TrajectoryPoints:
 """Wrapper dữ liệu quỹ đạo (N, 7) [t, q1..q6] chỉ đọc."""
 def __init__(self, data, metadata=None):
  if isinstance(data, TrajectoryPoints): self._data, self.metadata = data._data, (metadata if metadata is not None else dict(data.metadata))
  else:
   arr = np.asarray(data, dtype=np.float64)
   if arr.ndim != 2: raise ValueError(f'Dữ liệu quỹ đạo phải là ma trận 2D, nhận được shape: {arr.shape}')
   self._data, self.metadata = np.ascontiguousarray(arr), (dict(metadata) if metadata else {})
  nc = self._data.shape[1]
  self._t_view = self._data[:, 0]
  self._q_view = self._data[:, 1:7] if nc >= 7 else (self._data[:, 1:] if nc > 1 else self._data[:, 0:0])
  self._q_views = tuple(self._data[:, i] for i in range(1, min(nc, 7)))
  for v in (self._data, self._t_view, self._q_view, *self._q_views): v.flags.writeable = False
 data = points = property(lambda self: self._data)
 t = property(lambda self: self._t_view)
 q = property(lambda self: self._q_view)
 shape = property(lambda self: self._data.shape)
 dtype = property(lambda self: self._data.dtype)
 def __getattr__(self, name):
  if len(name) == 2 and name[0] == 'q' and '1' <= name[1] <= '6':
   i = ord(name[1]) - 49
   return self._q_views[i] if i < len(self._q_views) else None
  raise AttributeError(name)
 def __len__(self): return len(self._data)
 def __getitem__(self, item):
  sub = self._data[item]
  if isinstance(sub, np.ndarray): sub.flags.writeable = False
  return sub
 def __array__(self, dtype=None): return self._data if dtype is None else self._data.astype(dtype, copy=False)
 def __repr__(self): return f'<TrajectoryPoints shape={self._data.shape} dtype={self._data.dtype} read_only=True>'
def estimate_phase_bottleneck_bounds_fast(points, scales=None, max_rate=50000, max_accel=PLANNING_ACCEL_LIMIT, interval_us=30000, safety_factor=0.8, *, v_max=None, a_max=None, _isfinite=math.isfinite, _floor=math.floor):
 """Ước lượng cận dưới thời gian pha và trục nghẽn cổ chai (vận tốc / gia tốc STEP)."""
 src = points.data if isinstance(points, TrajectoryPoints) else np.asarray(points, dtype=np.float64)
 if src.ndim != 2 or src.shape[1] != 7 or len(src) < 2: raise ValueError(f'points phải có shape (N>=2, 7), nhận được {src.shape}')
 scales_arr = np.ones(6, dtype=np.float64) if scales is None else np.asarray(scales, dtype=np.float64)
 if scales_arr.shape != (6,) or np.any(scales_arr <= 0): raise ValueError('scales phải là mảng 6 số dương')
 rate_limits = _axis_limits(v_max if v_max is not None else max_rate, 'Giới hạn tốc độ STEP')
 accel_limits = _axis_limits(a_max if a_max is not None else max_accel, 'Giới hạn gia tốc STEP')
 t = src[:, 0]
 T_src = float(t[-1] - t[0])
 if T_src <= 0.0 or not _isfinite(T_src): raise ValueError('Thời gian nguồn phải tăng dương hữu hạn')
 du = np.diff((t - t[0]) / T_src)
 if np.any(du <= 0.0): raise ValueError('Mốc thời gian nguồn phải tăng nghiêm ngặt')
 s_steps = src[:, 1:7] * scales_arr[None, :]
 v_u = np.diff(s_steps, axis=0) / du[:, None]
 t_vel = np.maximum(np.max(np.abs(v_u), axis=0) / rate_limits, np.ptp(s_steps, axis=0) / rate_limits)
 peak_au = np.max(np.abs(np.diff(v_u, axis=0) / (0.5 * (du[:-1] + du[1:]))[:, None]), axis=0) if len(src) >= 3 else np.zeros(6, dtype=np.float64)
 t_acc = np.sqrt(np.maximum(0.0, peak_au / accel_limits))
 t_joint = np.maximum(t_vel, t_acc)
 bj_idx = int(np.argmax(t_joint))
 t_lb, dt_s, sf = float(t_joint[bj_idx]), float(interval_us) * 1e-06, min(1.0, max(0.05, float(safety_factor)))
 return {'t_vel_per_joint_s': t_vel, 't_acc_per_joint_s': t_acc, 't_joint_bounds_s': t_joint, 't_lower_bound_s': t_lb, 'bottleneck_joint': bj_idx + 1, 'bottleneck_type': 'rate' if t_vel[bj_idx] >= t_acc[bj_idx] else 'accel', 'min_segments_analytical': max(1, int(_floor(t_lb / dt_s))), 'min_segments_safe': max(1, int(_floor(t_lb * sf / dt_s)))}
def _rotmat_to_quat(R):
 """Shepperd's exact 3x3 SO(3) rotation matrix -> unit quaternion [w, x, y, z]."""
 r00, r11, r22 = float(R[0, 0]), float(R[1, 1]), float(R[2, 2])
 if (tr := r00 + r11 + r22) > 0.0:
  s = 2.0 * math.sqrt(tr + 1.0)
  q = (0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s)
 elif r00 > r11 and r00 > r22:
  s = 2.0 * math.sqrt(max(1e-18, 1.0 + r00 - r11 - r22))
  q = ((R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s)
 elif r11 > r22:
  s = 2.0 * math.sqrt(max(1e-18, 1.0 + r11 - r00 - r22))
  q = ((R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s)
 else:
  s = 2.0 * math.sqrt(max(1e-18, 1.0 + r22 - r00 - r11))
  q = ((R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s)
 return np.array(_norm_quat_4(q), dtype=np.float64)
def _slerp_pair_seq(ori0, ori1, fracs, is_rotmat, old_mod):
 """Nội suy SLERP geodesic SO(3) thuần NumPy (0 SciPy, Bernardes-Viollet + 2*atan2) cho cặp hướng (RPY độ hoặc 3x3)."""
 m = len(fracs)
 if m == 0: return np.empty((0, 3, 3) if is_rotmat else (0, 3), dtype=np.float64)
 a0, a1 = np.asarray(ori0, dtype=np.float64), np.asarray(ori1, dtype=np.float64)
 if np.allclose(a0, a1, atol=1e-12, rtol=0.0): return np.repeat(a0[None, ...], m, axis=0)
 if is_rotmat:
  q_arr = np.asarray(_slerp_quats_core(_rotmat_to_quat(a0), _rotmat_to_quat(a1), fracs), dtype=np.float64)
  w, x, y, z = q_arr[:, 0], q_arr[:, 1], q_arr[:, 2], q_arr[:, 3]
  out_r = np.empty((m, 3, 3), dtype=np.float64)
  out_r[:, 0, 0], out_r[:, 0, 1], out_r[:, 0, 2] = 1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)
  out_r[:, 1, 0], out_r[:, 1, 1], out_r[:, 1, 2] = 2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)
  out_r[:, 2, 0], out_r[:, 2, 1], out_r[:, 2, 2] = 2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)
  return out_r
 if np.max(np.abs(a1 - a0)) > 180.0 and np.max(np.abs(((a1 - a0 + 180.0) % 360.0) - 180.0)) < 1e-06: return np.repeat(a0[None, :], m, axis=0)
 return _slerp_rpy_pair_fast(a0, a1, fracs)
def blend_corners_g2_bounded(P_mm, R_or_rpy=None, max_dev_mm=0.0, *, protect_vertical_z=True, samples_per_corner=9):
 """Bo góc liên tục độ cong G2 bằng cung Bézier bậc 5 đối xứng (k(0)=k(1)=0), khóa sai số hình học <= max_dev_mm và đồng bộ SLERP SO(3)."""
 P_arr, dev_val, has_ori, is_rotmat, ori_arr = np.asarray(P_mm, dtype=np.float64), float(max_dev_mm), R_or_rpy is not None, False, None
 if P_arr.ndim != 2 or P_arr.shape[1] != 3 or len(P_arr) == 0 or not np.all(np.isfinite(P_arr)): raise ValueError(f'P_mm phải có shape (N>=1, 3) hữu hạn, nhận được {P_arr.shape}')
 if not math.isfinite(dev_val) or dev_val < 0.0: raise ValueError(f'max_dev_mm phải >= 0, nhận được {max_dev_mm!r}')
 if has_ori:
  ori_arr = np.asarray(R_or_rpy, dtype=np.float64)
  if ori_arr.ndim == 2 and ori_arr.shape == (len(P_arr), 3): is_rotmat = False
  elif ori_arr.ndim == 3 and ori_arr.shape == (len(P_arr), 3, 3): is_rotmat = True
  else: raise ValueError(f'R_or_rpy phải có shape ({len(P_arr)}, 3) hoặc ({len(P_arr)}, 3, 3), nhận {ori_arr.shape}')
  if not np.all(np.isfinite(ori_arr)): raise ValueError('R_or_rpy chứa giá trị NaN hoặc Inf không hợp lệ')
 if dev_val == 0.0 or len(P_arr) < 3: return (P_arr.copy(), ori_arr.copy()) if has_ori else P_arr.copy()
 from . import trajectory_legacy as old
 keep_idx, _ = old._dedup_pose_rows(P_arr, ori_arr if has_ori else None, ori_mode='allclose', _np=np)
 if keep_idx is not None:
  P_arr = P_arr[keep_idx]
  if has_ori: ori_arr = ori_arr[keep_idx]
 if len(P_arr) < 3: return (P_arr.copy(), ori_arr.copy()) if has_ori else P_arr.copy()
 n_pts, n_sub = len(P_arr), max(5, int(samples_per_corner))
 n_sub += (n_sub % 2 == 0)
 basis5 = _quintic_bezier_basis(n_sub)
 edges = np.diff(P_arr, axis=0)
 edge_lens = np.linalg.norm(edges, axis=1)
 unit_edges = np.where(edge_lens[:, None] > 1e-09, edges / np.maximum(edge_lens[:, None], 1e-12), 0.0)
 const_ori = has_ori and bool(np.allclose(ori_arr, ori_arr[0], atol=1e-12, rtol=0.0))
 p_chunks, ori_chunks = [P_arr[0:1]], ([ori_arr[0:1]] if has_ori and not const_ori else [])
 def _keep(k_i):
  p_chunks.append(P_arr[k_i:k_i + 1])
  if has_ori and not const_ori: ori_chunks.append(ori_arr[k_i:k_i + 1])
 for k in range(1, n_pts - 1):
  l_in, l_out = float(edge_lens[k - 1]), float(edge_lens[k])
  if l_in < 1e-09 or l_out < 1e-09:
   _keep(k)
   continue
  u_in, u_out = unit_edges[k - 1], unit_edges[k]
  cos_th = max(-1.0, min(1.0, float(np.dot(u_in, u_out))))
  if cos_th >= 0.9998476951563913 or cos_th <= -0.985:
   _keep(k)
   continue
  if protect_vertical_z:
   v_in = abs(float(u_in[2])) >= 0.85 and math.hypot(float(u_in[0]), float(u_in[1])) <= 0.35
   v_out = abs(float(u_out[2])) >= 0.85 and math.hypot(float(u_out[0]), float(u_out[1])) <= 0.35
   if v_in != v_out or (v_in and v_out and cos_th <= 0.0):
    _keep(k)
    continue
  d_cut = min(dev_val / max(0.53125 * math.sqrt(max(0.0, 0.5 * (1.0 - cos_th))), 1e-12), 0.45 * l_in, 0.45 * l_out)
  if d_cut <= 1e-09:
   _keep(k)
   continue
  p_k = P_arr[k]
  b_ctrl = np.vstack((p_k - d_cut * u_in, p_k - 0.70 * d_cut * u_in, p_k - 0.40 * d_cut * u_in, p_k + 0.40 * d_cut * u_out, p_k + 0.70 * d_cut * u_out, p_k + d_cut * u_out))
  arc_pts = basis5 @ b_ctrl
  arc_pts[0], arc_pts[-1] = b_ctrl[0], b_ctrl[-1]
  p_chunks.append(arc_pts)
  if has_ori and not const_ori:
   ori_e0, ori_e1 = _slerp_pair_seq(ori_arr[k - 1], ori_arr[k], [1.0 - d_cut / l_in], is_rotmat, old)[0], _slerp_pair_seq(ori_arr[k], ori_arr[k + 1], [d_cut / l_out], is_rotmat, old)[0]
   s_c = _cs0_f(np.linalg.norm(np.diff(arc_pts, axis=0), axis=1))
   s_c /= max(float(s_c[-1]), 1e-12)
   ori_c = _slerp_pair_seq(ori_e0, ori_e1, s_c, is_rotmat, old)
   ori_c[0], ori_c[-1] = ori_e0, ori_e1
   ori_chunks.append(ori_c)
 p_chunks.append(P_arr[-1:])
 p_out = np.ascontiguousarray(np.vstack(p_chunks), dtype=np.float64)
 if not has_ori: return p_out
 if const_ori: return (p_out, np.repeat(ori_arr[0:1], len(p_out), axis=0))
 ori_chunks.append(ori_arr[-1:])
 return (p_out, np.ascontiguousarray(np.vstack(ori_chunks), dtype=np.float64))
def _build_campbell_avoid_bands(ratios, *, fn1_hz=12.252, fn2_hz=14.539, fn3_hz=25.79, f_j3_hz=16.60, f_base_hz=18.60, zeta=0.035, min_lo_deg_s=5.0):
 """Hợp nhất các dải vận tốc cấm cộng hưởng Campbell (độ/s, v_lo > 5°/s) cho 3 trục kết cấu K1, K2, K3."""
 hb = 3.2 * max(0.015, min(0.15, float(zeta)))
 emp = {0: ((52.07, 70.45),), 1: ((15.89, 21.50), (31.78, 42.99)), 2: ((11.12, 15.05), (19.73, 30.10))}
 ord2_m, ord50_m = (float(fn1_hz), float(fn2_hz), float(f_j3_hz), float(f_base_hz), float(fn3_hz)), (float(fn1_hz), float(fn2_hz), float(fn3_hz))
 elec_b = ((145.0, 185.0), (352.0, 388.0), (650.0, 1350.0))
 out = {}
 for ax in (0, 1, 2):
  g = max(1e-6, float(ratios[ax]))
  raw = list(emp.get(ax, ()))
  for fm in ord2_m:
   lo, hi = fm * (1.0 - hb) * 180.0 / g, fm * (1.0 + hb) * 180.0 / g
   if lo > min_lo_deg_s: raw.append((lo, hi))
  for fm in ord50_m:
   lo, hi = fm * (1.0 - hb) * 360.0 / (50.0 * g), fm * (1.0 + hb) * 360.0 / (50.0 * g)
   if lo > min_lo_deg_s: raw.append((lo, hi))
  for flo, fhi in elec_b:
   lo, hi = flo * 360.0 / (50.0 * g), fhi * 360.0 / (50.0 * g)
   if lo > min_lo_deg_s: raw.append((lo, hi))
  raw.sort()
  merged = []
  for lo, hi in raw:
   if merged and lo <= merged[-1][1] + 0.15: merged[-1] = (merged[-1][0], max(merged[-1][1], hi))
   else: merged.append((lo, hi))
  out[ax] = tuple(merged)
 return out
def _clamp_vel_outside_bands(v_deg_s, bands, *, floor_deg_s=4.0):
 v_cur = float(v_deg_s)
 for _ in range(len(bands) + 1):
  hit = False
  for lo, hi in bands:
   if lo <= v_cur <= hi:
    v_cur, hit = max(floor_deg_s, 0.96 * lo), True
    break
  if not hit: break
 return v_cur
def toppra_time_parameterize(q_deg, *, steps_per_degree=None, t_hold=2.20, max_motor_rps=None, max_motor_accel_rps2=None, gear_ratios=None, ref_inertia_kgm2=None, dt_s=0.01, pulses_per_rev=None, gravity_comp: bool = True, avoid_resonance: bool = False, res_fn1_hz: float = 12.252, res_fn2_hz: float = 14.539, res_zeta: float = 0.035):
 """V5b TOPP-RA time parameterization bounded by NEMA 23 @ 45V speed-torque, posture M_diag(q), T_R, 50 kHz step ceiling & smooth PCHIP curvature."""
 from . import trajectory_legacy as _tl_tp
 q_arr, dt_use = np.asarray(q_deg, dtype=np.float64), float(dt_s)
 if q_arr.ndim != 2 or q_arr.shape[1] != 6 or len(q_arr) < 2: raise ValueError(f'q_deg phải có shape (M>=2, 6), nhận được {q_arr.shape}')
 if not bool(np.all(np.isfinite(q_arr))): raise ValueError('toppra_time_parameterize: q_deg chứa giá trị NaN hoặc Inf')
 if not math.isfinite(dt_use) or not 0.002 <= dt_use <= 0.06: raise ValueError(f'dt_s phải nằm trong [0.002, 0.06], nhận được {dt_s!r}')
 if not math.isfinite(float(t_hold)) or float(t_hold) <= 0.0: raise ValueError(f't_hold phải hữu hạn và dương, nhận được {t_hold!r}')
 ratios = _axis_limits(_TS_GEAR_RATIOS if gear_ratios is None else gear_ratios, 'gear_ratios')
 ref_j_arr = None if ref_inertia_kgm2 is None else _axis_limits(ref_inertia_kgm2, 'ref_inertia_kgm2')
 tau_gb_lim, safe_rps = np.asarray(_TS_GEARBOX_RATED_TR_NM, dtype=np.float64), np.asarray(_TS_SAFE_MOTOR_RPS_45V, dtype=np.float64)
 ppr_src = pulses_per_rev if pulses_per_rev is not None else (_infer_ppr_vec_from_scales(steps_per_degree) if steps_per_degree is not None else MOTOR_STEP_PULSES_PER_REV)
 hz_rps_cap = float(STEP_LIMIT_HZ) / np.maximum(np.asarray(normalize_motor_ppr(ppr_src, name='pulses_per_rev'), dtype=np.float64), 1.0)
 if steps_per_degree is not None: hz_rps_cap = np.minimum(hz_rps_cap, (float(STEP_LIMIT_HZ) / np.maximum(_axis_limits(steps_per_degree, 'steps_per_degree'), 1e-09)) * ratios / 360.0)
 rps_cap = np.minimum(safe_rps, hz_rps_cap)
 if max_motor_rps is not None: rps_cap = np.minimum(rps_cap, _axis_limits(max_motor_rps, 'max_motor_rps'))
 acc_rps2_cap = _axis_limits(max_motor_accel_rps2, 'max_motor_accel_rps2') if max_motor_accel_rps2 is not None else np.asarray(_TS_SAFE_MOTOR_ACCEL_RPS2_45V, dtype=np.float64)
 rps_to_rad_s, ratios_2pi = (2.0 * math.pi) / ratios, ratios / (2.0 * math.pi)
 q_dot_max, q_ddot_kin_max, q_rad_in = rps_cap * rps_to_rad_s, acc_rps2_cap * rps_to_rad_s, np.radians(q_arr)
 ds_raw = np.linalg.norm(np.diff(q_rad_in, axis=0), axis=1)
 if float(np.sum(ds_raw)) <= 1e-12:
  th0 = float(_tl_tp.nema23_torque_avail_45v(0.0, t_hold=t_hold))
  return {'t': np.array([0.0, dt_use]), 'q_deg': np.vstack([q_arr[:1], q_arr[-1:]]), 'duration_s': dt_use, 's': np.array([0.0, 0.0]), 'sd': np.zeros(2), 'motor_rps': np.zeros((2, 6)), 'torque_avail_nm': np.full((2, 6), th0), 'joint_torque_avail_nm': np.minimum(th0 * ratios[None, :], tau_gb_lim[None, :]), 'gravity_torque_nm': np.zeros((2, 6)), 'gravity_comp': bool(gravity_comp), 'dt_s': dt_use}
 if len(q_rad_in) > 2 and bool(np.any(ds_raw <= 1e-09)):
  keep_w, last_q = [0], q_rad_in[0]
  for _i in range(1, len(q_rad_in) - 1):
   if float(np.linalg.norm(q_rad_in[_i] - last_q)) > 1e-09:
    keep_w.append(_i)
    last_q = q_rad_in[_i]
  keep_w.append(len(q_rad_in) - 1)
  q_rad_in = q_rad_in[keep_w]
  ds_raw = np.linalg.norm(np.diff(q_rad_in, axis=0), axis=1)
  if len(q_rad_in) > 2 and ds_raw[-1] <= 1e-09:
   q_rad_in = np.vstack([q_rad_in[:-2], q_rad_in[-1:]])
   ds_raw = np.linalg.norm(np.diff(q_rad_in, axis=0), axis=1)
 s_in = _cs0_f(np.maximum(ds_raw, 1e-09))
 if len(s_in) < 64:
  s_grid = np.linspace(0.0, s_in[-1], 64, dtype=np.float64)
  q_work = _resample_pchip_6ch(s_in, q_rad_in, s_grid)
  q_work[0], q_work[-1] = q_rad_in[0], q_rad_in[-1]
 elif len(s_in) > 4000:
  dq_in = np.diff(q_rad_in, axis=0)
  n_in = np.maximum(np.linalg.norm(dq_in, axis=1), 1e-12)
  dot_in = np.sum(dq_in[:-1] * dq_in[1:], axis=1)
  cusp_raw = np.flatnonzero((dot_in <= 0.0) | ((dot_in / (n_in[:-1] * n_in[1:])) < 0.25)) + 1
  base_idx = np.rint(np.linspace(0, len(s_in) - 1, 4000)).astype(np.int64)
  keep_idx = np.unique(np.clip(np.concatenate((base_idx, cusp_raw - 1, cusp_raw, cusp_raw + 1)), 0, len(s_in) - 1)) if len(cusp_raw) else np.unique(base_idx)
  s_grid, q_work = s_in[keep_idx], q_rad_in[keep_idx]
 else: s_grid, q_work = s_in, q_rad_in
 K, ds = len(s_grid), np.maximum(np.diff(s_grid), 1e-09)
 qp = np.gradient(q_work, s_grid, axis=0, edge_order=2 if K >= 3 else 1)
 qpp = np.gradient(qp, s_grid, axis=0, edge_order=2 if K >= 3 else 1)
 tau_grav = _tl_tp.compute_gravity_torque_nm_batch(np.degrees(q_work), payload_mass_kg=0.50, g_m_s2=9.80665) if bool(gravity_comp) else np.zeros((K, 6), dtype=np.float64)
 m_diag_nodes = _tl_tp._eval_m_diag_batch_kgm2(q_work) if ref_j_arr is None else np.broadcast_to(ref_j_arr.reshape(1, 6), (K, 6)).copy()
 _MARG, tau_max_axis = 0.96, np.minimum(0.75 * float(t_hold) * ratios, tau_gb_lim)
 _grav_m = lambda tx, tg: np.minimum(tx, np.maximum(0.05 * tx, tx - tg))
 inv_tau_max_axis, inv_j, abs_tau_grav = 1.0 / np.maximum(tau_max_axis, 1e-09), 1.0 / np.maximum(m_diag_nodes, 1e-09), np.abs(tau_grav)
 tau_avail_static = _grav_m(tau_max_axis[None, :], abs_tau_grav) if gravity_comp else np.broadcast_to(tau_max_axis[None, :], (K, 6))
 g_ratio_nodes = np.minimum(1.0, tau_avail_static * inv_tau_max_axis[None, :]) if gravity_comp else np.ones((K, 6), dtype=np.float64)
 acc_dyn_nodes = np.minimum(acc_rps2_cap[None, :] * g_ratio_nodes, (tau_avail_static * inv_j) * ratios_2pi[None, :])
 q_ddot_dyn_nodes = acc_dyn_nodes * rps_to_rad_s[None, :]
 dq_seg = np.diff(q_work, axis=0)
 qp_seg, qp_abs_env = dq_seg / ds[:, None], np.abs(qp)
 abs_qps = np.abs(qp_seg)
 for sl in (slice(None, -1), slice(1, None)): np.maximum(qp_abs_env[sl], abs_qps, out=qp_abs_env[sl])
 m_pc = _pchip_slopes(ds, qp_seg) if K >= 3 else np.zeros_like(q_work)
 if K >= 3:
  qp_mid = np.abs(1.5 * qp_seg - 0.25 * (m_pc[:-1] + m_pc[1:]))
  for sl in (slice(None, -1), slice(1, None)): np.maximum(qp_abs_env[sl], qp_mid, out=qp_abs_env[sl])
 hi_x = np.min(((_MARG * q_dot_max[None, :]) / np.maximum(qp_abs_env, 1e-12)) ** 2, axis=1)
 cusp_mid, cusp_node = np.zeros(max(K - 2, 0), dtype=bool), np.zeros(K, dtype=bool)
 if K > 2:
  prod_seg, n_seg_q = dq_seg[:-1] * dq_seg[1:], np.maximum(np.linalg.norm(dq_seg, axis=1), 1e-12)
  cusp_mid = (np.sum(prod_seg, axis=1) <= 0.0) | (np.sum(prod_seg, axis=1) / (n_seg_q[:-1] * n_seg_q[1:]) < 0.25)
  cusp_node[1:-1] = cusp_mid
  abs_qpp_disc = np.abs((qp_seg[1:] - qp_seg[:-1]) / np.maximum(0.5 * (ds[:-1] + ds[1:]), 1e-09)[:, None])
  hi_x[1:-1] = np.where(cusp_mid, 0.0, np.minimum(hi_x[1:-1], np.min(np.where(abs_qpp_disc > 1e-09, (_MARG * q_ddot_dyn_nodes[1:-1]) / np.maximum(abs_qpp_disc, 1e-12), np.inf), axis=1)))
  non_cusp_seg, ds_dt2 = ~(cusp_node[:-1] | cusp_node[1:]), (ds / dt_use)[:, None] ** 2
  def _side_cap(p2, dqp, a_s):
   u_s = np.minimum(1e8, 2.0 * a_s / np.maximum(p2 * ds_dt2, 1e-12))
   xp = np.min(np.where(p2 > 1e-09, (a_s / np.maximum(p2, 1e-12)) * (1.0 + (u_s * u_s) / (1.0 + u_s)), np.inf), axis=1)
   xk = np.min(np.where(dqp > 1e-09, (a_s * dt_use / np.maximum(dqp, 1e-12)) ** 2, np.inf), axis=1)
   return np.where(non_cusp_seg, xp, xk)
  hi_x[:-1] = np.minimum(hi_x[:-1], _side_cap(np.abs((6.0 * qp_seg - 4.0 * m_pc[:-1] - 2.0 * m_pc[1:]) / ds[:, None]), np.abs(qp_seg - m_pc[:-1]), _MARG * q_ddot_dyn_nodes[:-1]))
  hi_x[1:] = np.minimum(hi_x[1:], _side_cap(np.abs((-6.0 * qp_seg + 2.0 * m_pc[:-1] + 4.0 * m_pc[1:]) / ds[:, None]), np.abs(qp_seg - m_pc[1:]), _MARG * q_ddot_dyn_nodes[1:]))
 hi_x[0] = hi_x[-1] = 0.0
 lo_x, active_mask, qp_pos = np.zeros(K, dtype=np.float64), np.abs(qp) > 1e-09, qp > 0.0
 denom_safe = np.where(active_mask, qp, 1.0)
 for _ in range(20):
  mid_x = 0.5 * (lo_x + hi_x)
  tau_j = np.minimum(_tl_tp.nema23_torque_avail_45v((qp * np.sqrt(np.maximum(mid_x, 0.0))[:, None]) * ratios_2pi[None, :], t_hold=t_hold) * ratios[None, :], tau_gb_lim[None, :])
  if gravity_comp:
   tau_avail = _grav_m(tau_j, abs_tau_grav)
   hi_a = _MARG * np.minimum(q_ddot_kin_max[None, :] * np.minimum(1.0, tau_avail * inv_tau_max_axis[None, :]), tau_avail * inv_j)
  else: hi_a = _MARG * np.minimum(q_ddot_kin_max[None, :], tau_j * inv_j)
  lo_a, qpp_x = -hi_a, qpp * mid_x[:, None]
  a0, a1 = (lo_a - qpp_x) / denom_safe, (hi_a - qpp_x) / denom_safe
  ok_m = np.all(active_mask | ((qpp_x >= lo_a) & (qpp_x <= hi_a)), axis=1) & (np.max(np.where(active_mask, np.where(qp_pos, a0, a1), -1e+12), axis=1) <= np.min(np.where(active_mask, np.where(qp_pos, a1, a0), 1e+12), axis=1))
  lo_x, hi_x = np.where(ok_m, mid_x, lo_x), np.where(ok_m, hi_x, mid_x)
 x_mvc = np.maximum(0.0, lo_x)
 if K > 2: x_mvc[1:-1][cusp_mid] = 0.0
 x_mvc[0] = x_mvc[-1] = 0.0
 if K >= 5:
  _xm = x_mvc.copy()
  for _ in range(3): _xm[1:-1] = np.minimum(_xm[1:-1], 0.25 * _xm[:-2] + 0.5 * _xm[1:-1] + 0.25 * _xm[2:])
  if K > 2: _xm[1:-1][cusp_mid] = 0.0
  _xm[0] = _xm[-1] = 0.0
  x_mvc = _xm
 qp_peak_ax, q_ddot_eff_min = np.max(qp_abs_env, axis=0), np.min(_MARG * q_ddot_dyn_nodes, axis=0)
 active_ax_m = qp_peak_ax > 1e-06
 a_path_max = float(np.min(q_ddot_eff_min[active_ax_m] / qp_peak_ax[active_ax_m])) if np.any(active_ax_m) else float(np.min(q_ddot_eff_min))
 j_path_max = max(a_path_max / max(2.0 * dt_use, 0.030), 1e-03)
 zero_nodes = np.where(x_mvc <= 1e-12)[0]
 if len(zero_nodes) > 0:
  pos_z = np.searchsorted(s_grid[zero_nodes], s_grid)
  d_edge = np.minimum(np.abs(s_grid - s_grid[zero_nodes[np.clip(pos_z - 1, 0, len(zero_nodes) - 1)]]), np.abs(s_grid[zero_nodes[np.clip(pos_z, 0, len(zero_nodes) - 1)]] - s_grid))
  x_mvc = np.minimum(x_mvc, ((4.5 * j_path_max) ** (2.0 / 3.0)) * (d_edge ** (4.0 / 3.0)))
 res_bands_tp = _build_campbell_avoid_bands(ratios, fn1_hz=res_fn1_hz, fn2_hz=res_fn2_hz, zeta=res_zeta) if bool(avoid_resonance) else None
 if res_bands_tp:
  rad2deg, deg2rad = 180.0 / math.pi, math.pi / 180.0
  for _ in range(3):
   sd_tmp = np.sqrt(np.maximum(x_mvc, 0.0))
   changed_r = False
   for ax_r in (0, 1, 2):
    v_nd = qp_abs_env[:, ax_r] * sd_tmp * rad2deg
    for lo_b, hi_b in res_bands_tp[ax_r]:
     hit_m = (v_nd >= lo_b) & (v_nd <= hi_b)
     if np.any(hit_m):
      v_safe_r = max(4.0, 0.96 * lo_b) * deg2rad
      x_mvc[hit_m] = np.minimum(x_mvc[hit_m], (v_safe_r / np.maximum(qp_abs_env[hit_m, ax_r], 1e-12)) ** 2)
      changed_r = True
   if not changed_r: break
 abs_qp_seg = np.abs(qp_seg)
 u_seg_cap_l = np.min(np.where(abs_qp_seg > 1e-09, (_MARG * np.minimum(q_ddot_dyn_nodes[:-1], q_ddot_dyn_nodes[1:])) / np.maximum(abs_qp_seg, 1e-12), 1e+12), axis=1).tolist()
 tq_base, _use_g_comp = 0.75 * float(t_hold), bool(gravity_comp)
 _ratios_l, _ratios_2pi_l, _tau_gb_l, _inv_j_rows, _q_ddot_m_l = ratios.tolist(), ratios_2pi.tolist(), tau_gb_lim.tolist(), inv_j.tolist(), q_ddot_kin_max.tolist()
 qp_rows, qpp_rows, _inv_tau_max_l, _grav_abs_rows, x_mvc_l, ds_l = qp.tolist(), qpp.tolist(), inv_tau_max_axis.tolist(), abs_tau_grav.tolist(), x_mvc.tolist(), ds.tolist()
 _h_static_rows = (_MARG * q_ddot_dyn_nodes).tolist()
 def _u_bounds_fast(k_idx, x_val):
  sd_val, qp_k, qpp_k, hs_k, u_lo, u_hi = (math.sqrt(x_val) if x_val > 0.0 else 0.0), qp_rows[k_idx], qpp_rows[k_idx], _h_static_rows[k_idx], -1e+12, 1e+12
  tg_k = inv_jk = None
  for j in range(6):
   qp_j, qpp_j = qp_k[j], qpp_k[j]
   rpm_j = abs(qp_j * sd_val * _ratios_2pi_l[j]) * 60.0
   if rpm_j <= 320.0: h_j = hs_k[j]
   else:
    if inv_jk is None: tg_k, inv_jk = _grav_abs_rows[k_idx], _inv_j_rows[k_idx]
    tau_j = min(max(0.0, tq_base * (1.0 - ((rpm_j - 320.0) / 460.0) ** 1.35)) * _ratios_l[j], _tau_gb_l[j])
    if _use_g_comp:
     tau_av = min(tau_j, max(0.05 * tau_j, tau_j - tg_k[j]))
     h_j = _MARG * min(_q_ddot_m_l[j] * min(1.0, tau_av * _inv_tau_max_l[j]), tau_av * inv_jk[j])
    else: h_j = _MARG * min(_q_ddot_m_l[j], tau_j * inv_jk[j])
   l_j = -h_j
   if abs(qp_j) > 1e-09:
    a0, a1 = (l_j - qpp_j * x_val) / qp_j, (h_j - qpp_j * x_val) / qp_j
    if qp_j < 0.0: a0, a1 = a1, a0
    if a0 > u_lo: u_lo = a0
    if a1 < u_hi: u_hi = a1
   elif qpp_j * x_val < l_j or qpp_j * x_val > h_j: return (0.0, -1.0)
  return (u_lo, u_hi)
 def _feasible_x_at(k_idx, x_cand):
  xc = min(x_cand, x_mvc_l[k_idx])
  ulo_c, uhi_c = _u_bounds_fast(k_idx, xc)
  if ulo_c <= uhi_c: return (xc, ulo_c, uhi_c)
  lo_f, hi_f, best_res = 0.0, xc, (0.0, *_u_bounds_fast(k_idx, 0.0))
  for _ in range(16):
   mid_f = 0.5 * (lo_f + hi_f)
   ul_f, uh_f = _u_bounds_fast(k_idx, mid_f)
   if ul_f <= uh_f: lo_f, best_res = mid_f, (mid_f, ul_f, uh_f)
   else: hi_f = mid_f
  return best_res
 def _solve_step_bound(k_tgt, x_cap, x_ref, u_ref, ds_k, sign_dir):
  u_idx = 0 if sign_dir < 0 else 1
  x_c, ul_c, uh_c = _feasible_x_at(k_tgt, min(x_cap, max(0.0, x_ref + 2.0 * sign_dir * u_ref * ds_k)))
  u_comb = max(u_ref, ul_c) if sign_dir < 0 else min(u_ref, uh_c)
  if max(0.0, x_ref + 2.0 * sign_dir * u_comb * ds_k) >= x_c: return x_c
  lo_s, hi_s = 0.0, x_c
  for _ in range(6):
   mid_s = 0.5 * (lo_s + hi_s)
   u_m = _u_bounds_fast(k_tgt, mid_s)[u_idx]
   if mid_s <= max(0.0, x_ref + 2.0 * sign_dir * (max(u_ref, u_m) if sign_dir < 0 else min(u_ref, u_m)) * ds_k): lo_s = mid_s
   else: hi_s = mid_s
  return lo_s
 def _run_fwd_bwd():
  xb_l, xf_l = [0.0] * K, [0.0] * K
  for k in range(K - 2, -1, -1):
   xb, u_lo_r, _ = _feasible_x_at(k + 1, xb_l[k + 1])
   xb_l[k + 1] = xb
   xb_l[k] = _solve_step_bound(k, x_mvc_l[k], xb, max(u_lo_r, -u_seg_cap_l[k]), ds_l[k], -1.0)
  xb_l[0] = 0.0
  for k in range(K - 1):
   xf, _, u_hi_l = _feasible_x_at(k, xf_l[k])
   xf_l[k] = xf
   xf_l[k + 1] = _solve_step_bound(k + 1, xb_l[k + 1], xf, min(u_hi_l, u_seg_cap_l[k]), ds_l[k], 1.0)
  xf_l[-1] = 0.0
  return xf_l
 x_fwd_l = _run_fwd_bwd()
 if res_bands_tp:
  rad2deg, deg2rad = 180.0 / math.pi, math.pi / 180.0
  for _ in range(3):
   sd_chk = np.sqrt(np.maximum(np.asarray(x_fwd_l, dtype=np.float64), 0.0))
   re_clamp = False
   for ax_r in (0, 1, 2):
    v_ax = qp_abs_env[:, ax_r] * sd_chk * rad2deg
    v_pk_ax = float(np.max(v_ax)) if len(v_ax) else 0.0
    v_safe_ax = _clamp_vel_outside_bands(v_pk_ax, res_bands_tp[ax_r])
    if v_safe_ax < v_pk_ax - 1e-06:
     hit_m = v_ax > v_safe_ax
     if np.any(hit_m):
      v_sr = v_safe_ax * deg2rad
      x_cap_a = (v_sr / np.maximum(qp_abs_env[:, ax_r], 1e-12)) ** 2
      for k_i in np.flatnonzero(hit_m):
       if x_cap_a[k_i] < x_mvc_l[k_i]:
        x_mvc_l[k_i] = float(x_cap_a[k_i])
        re_clamp = True
   if not re_clamp: break
   x_fwd_l = _run_fwd_bwd()
 sd_knots = np.sqrt(np.maximum(np.asarray(x_fwd_l, dtype=np.float64), 0.0))
 sd_pair = sd_knots[:-1] + sd_knots[1:]
 has_sd = sd_pair > 1e-06
 alpha_k = np.where(has_sd, sd_knots[:-1] / np.maximum(sd_pair, 1e-12), 0.5)
 t_knots_0 = _cs0_f(np.where(has_sd, (2.0 * ds) / np.maximum(sd_pair, 1e-09), 2.0 * np.sqrt(ds / max(float(a_path_max), 1.0))))
 T_0, h_k_0 = max(float(t_knots_0[-1]), 1e-12), np.maximum(np.diff(t_knots_0), 1e-12)
 n_steps_out = max(2, int(math.ceil(max(float(t_knots_0[-1]), dt_use) / dt_use)))
 T_grid, inv_dt_use = n_steps_out * dt_use, 1.0 / dt_use
 t_out = np.arange(n_steps_out + 1, dtype=np.float64) * dt_use
 tau_cur = t_out * (T_0 / T_grid)
 cusp_seg = cusp_node[:-1] | cusp_node[1:]
 has_cusp_seg = bool(np.any(cusp_seg))
 for _pass_i in range(24):
  idx = np.clip(np.searchsorted(t_knots_0, tau_cur, side='right') - 1, 0, K - 2)
  u = np.clip((tau_cur - t_knots_0[idx]) / h_k_0[idx], 0.0, 1.0)
  ds_i, al_i = ds[idx], alpha_k[idx]
  s_quad = s_grid[idx] + ds_i * (2.0 * al_i * u + (1.0 - 2.0 * al_i) * (u * u))
  s_bb = np.where(u <= 0.5, s_grid[idx] + 2.0 * ds_i * (u * u), s_grid[idx + 1] - 2.0 * ds_i * ((1.0 - u) ** 2))
  s_out = np.clip(np.where(has_sd[idx], s_quad, s_bb), 0.0, s_grid[-1])
  s_out[0], s_out[-1] = 0.0, s_grid[-1]
  q_out_rad = _resample_pchip_6ch(s_grid, q_work, s_out)
  if has_cusp_seg and np.any(m_c := cusp_seg[idx]):
   ic = idx[m_c]
   q_out_rad[m_c] = q_work[ic] + np.clip((s_out[m_c] - s_grid[ic]) / ds[ic], 0.0, 1.0)[:, None] * dq_seg[ic]
  q_out_rad[0], q_out_rad[-1] = q_rad_in[0], q_rad_in[-1]
  v_step_rps = ((q_out_rad[1:] - q_out_rad[:-1]) * inv_dt_use) * ratios_2pi[None, :]
  a_step_rps2 = np.vstack([v_step_rps[0:1], (v_step_rps[1:] - v_step_rps[:-1]) if len(v_step_rps) > 1 else np.zeros((0, 6)), -v_step_rps[-1:]]) * inv_dt_use
  m_rps_prof = np.gradient(q_out_rad, dt_use, axis=0, edge_order=2 if len(t_out) >= 3 else 1) * ratios_2pi[None, :]
  m_acc_prof = np.gradient(m_rps_prof, dt_use, axis=0, edge_order=2 if len(t_out) >= 3 else 1)
  rv_step, rv_grad = np.max(np.abs(v_step_rps) / rps_cap[None, :], axis=1), np.max(np.abs(m_rps_prof) / rps_cap[None, :], axis=1)
  max_v_r = max(float(np.max(rv_step)), float(np.max(rv_grad)))
  acc_eff_all = _interp_rows_1d(s_out, s_grid, acc_dyn_nodes)
  acc_eff_step = 0.5 * (acc_eff_all[:-1] + acc_eff_all[1:])
  acc_eff_dv = np.empty_like(acc_eff_all)
  acc_eff_dv[0], acc_eff_dv[-1] = acc_eff_step[0], acc_eff_step[-1]
  if len(acc_eff_step) > 1: acc_eff_dv[1:-1] = np.minimum(acc_eff_step[:-1], acc_eff_step[1:])
  ra_step, ra_grad = np.max(np.abs(a_step_rps2) / np.maximum(acc_eff_dv, 1e-09), axis=1), np.max(np.abs(m_acc_prof) / np.maximum(acc_eff_all, 1e-09), axis=1)
  max_a_r = max(float(np.max(ra_step)), float(np.max(ra_grad)))
  if (max_v_r <= 0.995 and max_a_r <= 0.995) or _pass_i >= 23: break
  w_loc = np.where(rv_step > 0.993, np.maximum(1.0 + 3.0 * (rv_step - 0.993), rv_step / 0.94), 1.0)
  bv_g = np.where(rv_grad > 0.993, np.maximum(1.0 + 3.0 * (rv_grad - 0.993), rv_grad / 0.94), 1.0)
  ra_both = np.maximum(ra_step, ra_grad)
  ba_g = np.where(ra_both > 0.993, np.minimum(1.0 + 5.0 * (ra_both - 0.993), np.sqrt(np.maximum(ra_both, 1.0) / 0.90)), 1.0)
  w_loc = np.maximum(w_loc, np.maximum(np.maximum(bv_g[:-1], bv_g[1:]), np.maximum(ba_g[:-1], ba_g[1:])))
  if n_steps_out >= 3:
   wp1 = np.empty(n_steps_out + 2, dtype=np.float64)
   for _ in range(2):
    wp1[0], wp1[1:-1], wp1[-1] = w_loc[0], w_loc, w_loc[-1]
    w_loc = np.maximum(w_loc, np.maximum(wp1[:-2], wp1[2:]))
  if n_steps_out >= 2:
   v_bnd = np.maximum(np.abs(m_rps_prof[1:-1]), np.maximum(np.abs(v_step_rps[:-1]), np.abs(v_step_rps[1:])))
   c_dw = _cs0_f((0.25 * dt_use) * np.min(acc_eff_dv[1:-1] / np.maximum(v_bnd, 1e-03), axis=1))
   w_loc = np.maximum.accumulate(w_loc + c_dw) - c_dw
   w_loc = np.maximum.accumulate((w_loc - c_dw)[::-1])[::-1] + c_dw
  if n_steps_out >= 3:
   for _ in range(2):
    wp1[0], wp1[1:-1], wp1[-1] = w_loc[0], w_loc, w_loc[-1]
    w_loc = 0.25 * wp1[:-2] + 0.5 * wp1[1:-1] + 0.25 * wp1[2:]
  t_warp = _cs0_f(dt_use * w_loc)
  n_new = max(n_steps_out + 1, int(math.ceil(float(t_warp[-1]) / dt_use)))
  if n_new > 200000: break
  T_grid = n_new * dt_use
  t_out = np.arange(n_new + 1, dtype=np.float64) * dt_use
  tau_cur = np.clip(_resample_pchip_6ch(t_warp * (T_grid / max(float(t_warp[-1]), 1e-12)), tau_cur[:, None], t_out)[:, 0], 0.0, T_0)
  tau_cur[0], tau_cur[-1] = 0.0, T_0
  n_steps_out = n_new
 q_out_deg = np.degrees(q_out_rad)
 q_out_deg[0], q_out_deg[-1] = q_arr[0], q_arr[-1]
 tau_raw_prof = _tl_tp.nema23_torque_avail_45v(m_rps_prof, t_hold=t_hold)
 tau_grav_out = _interp_rows_1d(s_out, s_grid, tau_grav)
 joint_tau_raw = np.minimum(tau_raw_prof * ratios[None, :], tau_gb_lim[None, :])
 tau_prof, joint_tau_avail = (_grav_m(tau_raw_prof, np.abs(tau_grav_out) / ratios[None, :]), _grav_m(joint_tau_raw, np.abs(tau_grav_out))) if gravity_comp else (tau_raw_prof, joint_tau_raw)
 sd_out = np.gradient(s_out, dt_use, edge_order=2 if len(t_out) >= 3 else 1)
 return {'t': t_out, 'q_deg': q_out_deg, 'duration_s': float(t_out[-1]), 's': s_out, 'sd': np.maximum(0.0, sd_out), 'motor_rps': m_rps_prof, 'torque_avail_nm': tau_prof, 'joint_torque_avail_nm': joint_tau_avail, 'gravity_torque_nm': tau_grav_out, 'gravity_comp': bool(gravity_comp), 'dt_s': dt_use}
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
  if len(_PVT_SEG_CLASSES) >= 16: del _PVT_SEG_CLASSES[next(k for k in _PVT_SEG_CLASSES if k != _TS_PVT_VEL_SCALE)]
  _PVT_SEG_CLASSES[key] = cls
 return cls
def _solve_tridiagonal_6ch(tri_a, tri_b, tri_c, tri_rhs, *, use_thomas: bool = False):
 """Giải hệ ba đường chéo O(N) cho C trục độc lập bằng Cyclic Reduction hoặc Thomas thuần NumPy (0 SciPy, P02)."""
 a, b, c, d = (np.ascontiguousarray(v, dtype=np.float64) for v in (tri_a, tri_b, tri_c, tri_rhs))
 n, nc = d.shape
 if n == 0: return np.empty((0, nc), dtype=np.float64)
 if n == 1: return d / b
 def _thomas_small(aa, bb, cc, dd):
  m = len(dd)
  cp, dp = np.empty((m, nc), dtype=np.float64), np.empty((m, nc), dtype=np.float64)
  inv0 = 1.0 / bb[0]
  cp[0], dp[0] = cc[0] * inv0, dd[0] * inv0
  for k in range(1, m):
   inv_d = 1.0 / (bb[k] - aa[k] * cp[k - 1])
   cp[k], dp[k] = cc[k] * inv_d, (dd[k] - aa[k] * dp[k - 1]) * inv_d
  x = np.empty((m, nc), dtype=np.float64)
  x[-1] = dp[-1]
  for k in range(m - 2, -1, -1): x[k] = dp[k] - cp[k] * x[k + 1]
  return x
 if use_thomas or n <= 32: return _thomas_small(a, b, c, d)
 levels, (a_cur, b_cur, c_cur, d_cur) = [], (a.copy(), b.copy(), c.copy(), d.copy())
 a_cur[0], c_cur[-1] = 0.0, 0.0
 while len(d_cur) > 32:
  m, inv_be = len(d_cur), 1.0 / b_cur[0::2]
  ae_n, ce_n, de_n = a_cur[0::2] * inv_be, c_cur[0::2] * inv_be, d_cur[0::2] * inv_be
  levels.append((m, ae_n, ce_n, de_n))
  ao, bo, co, do = a_cur[1::2], b_cur[1::2], c_cur[1::2], d_cur[1::2]
  no, n_right = len(do), len(de_n) - 1
  a_next, b_next, d_next, c_next = -ao * ae_n[:no], bo - ao * ce_n[:no], do - ao * de_n[:no], np.zeros_like(co)
  if n_right > 0:
   co_r = co[:n_right]
   b_next[:n_right] -= co_r * ae_n[1:1 + n_right]
   c_next[:n_right] = -co_r * ce_n[1:1 + n_right]
   d_next[:n_right] -= co_r * de_n[1:1 + n_right]
  a_cur, b_cur, c_cur, d_cur = a_next, b_next, c_next, d_next
 x_cur = (d_cur / b_cur) if len(d_cur) == 1 else _thomas_small(a_cur, b_cur, c_cur, d_cur)
 for m, ae_n, ce_n, de_n in reversed(levels):
  x_full, xe, no, ne = np.empty((m, nc), dtype=np.float64), de_n.copy(), len(x_cur), len(de_n)
  x_full[1::2] = x_cur
  if ne > 1:
   n_left = min(ne - 1, no)
   xe[1:1 + n_left] -= ae_n[1:1 + n_left] * x_cur[:n_left]
  if no > 0: xe[:no] -= ce_n[:no] * x_cur
  x_full[0::2] = xe
  x_cur = x_full
 return x_cur
def _compute_pvt_arrays(points, steps_per_degree, *, max_rate=_PVT_HW_MAX_RATE_HZ, slot_us=_TS_PVT_SLOT_US, vel_scale=_TS_PVT_VEL_SCALE, rest_endpoints=True, adaptive_macro=False):
 """Chuẩn hóa mảng NumPy PVT (dt_slots, dp, v0_raw, v1_raw) dùng chung cho to_pvt_segments & encode_pvt_stream."""
 pts = np.asarray(points, dtype=np.float64)
 if pts.ndim != 2 or pts.shape[1] != 7 or len(pts) < 2 or not np.all(np.isfinite(pts)): raise ValueError('points phải có shape (N>=2, 7) chứa giá trị hữu hạn')
 scales = np.asarray(steps_per_degree, dtype=np.float64).reshape(6)
 if not np.all(np.isfinite(scales)) or np.any(scales <= 0.0): raise ValueError('steps_per_degree phải dương và hữu hạn cho cả 6 trục')
 t_col = pts[:, 0]
 dt_s = np.diff(t_col)
 if np.any(dt_s <= 0.0): raise ValueError('Thời gian points[:, 0] phải tăng nghiêm ngặt')
 dt_us = np.rint(dt_s * 1000000.0)
 if np.any(dt_us < 2000.0) or np.any(dt_us > 60000.0): raise ValueError('Chu kỳ mỗi đoạn PVT phải nằm trong 2..60 ms')
 sl_us = _parse_pos_float(slot_us, f'slot_us phải dương hữu hạn, nhận được {slot_us!r}')
 dt_slots = np.rint((dt_s * 1000000.0) / sl_us).astype(np.int64)
 rate_limits = _axis_limits(max_rate, 'Giới hạn tốc độ STEP PVT')
 eff_lim, q_deg = np.minimum(rate_limits, np.asarray(_PVT_HW_MAX_RATE_HZ, dtype=np.float64)), pts[:, 1:7]
 q_min_do_arr, q_max_do_arr, q_min_tol_arr, q_max_tol_arr = _get_q_limit_arrays()
 if np.any(q_deg < q_min_tol_arr[None, :]) or np.any(q_deg > q_max_tol_arr[None, :]): raise ValueError('Góc khớp vượt giới hạn hành trình cơ khí [Q_MIN_DO, Q_MAX_DO]')
 q_clamped = np.clip(q_deg, q_min_do_arr[None, :], q_max_do_arr[None, :])
 q_cont = q_clamped * scales[None, :]
 if len(q_cont) >= 5 and float(scales[5]) <= 30.0:
  q_cont[:, 5] = _smooth_k6_axis_zero_phase(q_cont[:, 5], passes=6, max_dev_steps=3.0, lo_bound=float(q_min_do_arr[5] * scales[5]), hi_bound=float(q_max_do_arr[5] * scales[5]))
 targets_f = np.rint(q_cont)
 if np.any(targets_f < -2147483648.0) or np.any(targets_f > 2147483647.0): raise ValueError('Mục tiêu STEP vượt phạm vi số nguyên int32 [-2147483648, 2147483647]')
 targets_0 = targets_f.astype(np.int64)
 targets_0[0], targets_0[-1] = np.rint(q_clamped[0] * scales).astype(np.int64), np.rint(q_clamped[-1] * scales).astype(np.int64)
 dp_0 = np.diff(targets_0, axis=0)
 inv_slot_s = 1000000.0 / sl_us
 slot_hz_exact = int(round(inv_slot_s)) if abs(inv_slot_s - round(inv_slot_s)) <= 1e-06 else inv_slot_s
 dp_slot_rates = (np.abs(dp_0).astype(np.float64) * slot_hz_exact) / np.maximum(dt_slots, 1)[:, None]
 bad_rate = (np.abs(dp_0) * slot_hz_exact > eff_lim[None, :] * dt_slots[:, None] + 1e-06) | ((np.abs(dp_0) / dt_s[:, None]) > rate_limits[None, :] + 1.0)
 if np.any(bad_rate):
  idx_v, ax_v = np.where(bad_rate)
  k_v, a_v = (int(idx_v[0]), int(ax_v[0]))
  raise MotionLimitError('rate', a_v + 1, float(t_col[k_v + 1]), float(dp_slot_rates[k_v, a_v]), float(eff_lim[a_v]))
 vscale = float(vel_scale)
 if not math.isfinite(vscale) or vscale <= 0.0: raise ValueError(f'vel_scale phải dương hữu hạn, nhận được {vel_scale!r}')
 slot_s = sl_us * 1e-06
 h0 = np.maximum(dt_slots, 1).astype(np.float64) * slot_s
 n0 = len(dp_0)
 v_cont_0 = np.diff(q_cont, axis=0) / h0[:, None]
 if n0 == 1:
  m0 = np.zeros((2, 6), dtype=np.float64) if rest_endpoints else np.vstack((dp_0.astype(np.float64) / h0[:, None], dp_0.astype(np.float64) / h0[:, None]))
 else:
  m0 = _pchip_slopes(h0, v_cont_0)
  if rest_endpoints: m0[0], m0[-1] = 0.0, 0.0
 if adaptive_macro and n0 >= 3:
  dm0 = np.diff(m0, axis=0)
  is_ext = np.zeros(n0 + 1, dtype=bool)
  is_ext[1:-1] = np.any((dm0[:-1] * dm0[1:] < 0.0) & ((np.abs(dm0[:-1]) > 40.0) | (np.abs(dm0[1:]) > 40.0)), axis=1)
  max_slots = int(round(50000.0 / sl_us))
  min_sliver_slots = int(round(20000.0 / sl_us))
  cdt = np.concatenate((np.zeros(1, dtype=np.int64), np.cumsum(dt_slots, dtype=np.int64)))
  keep, i_m = [0], 0
  while i_m < n0:
   best_j, j_m = i_m + 1, i_m + 2
   while j_m <= n0 and (cdt[j_m] - cdt[i_m]) <= max_slots:
    span_slots = int(cdt[j_m] - cdt[i_m])
    if is_ext[j_m - 1] and span_slots > min_sliver_slots: break
    dt_m = float(span_slots) * slot_s
    dp_c = q_cont[j_m] - q_cont[i_m]
    if np.any(np.abs(dp_c) > 32000.0): break
    dq_sub = q_cont[i_m + 1:j_m + 1] - q_cont[i_m:j_m]
    rev_thr = 1.5 if span_slots <= min_sliver_slots else 0.25
    if np.any(np.any(dq_sub > rev_thr, axis=0) & np.any(dq_sub < -rev_thr, axis=0)): break
    v0_c, v1_c = m0[i_m], m0[j_m]
    va_c = dp_c / dt_m
    if np.any(np.abs(va_c) > eff_lim - 1e-06): break
    vm_c = 1.5 * va_c - 0.25 * (v0_c + v1_c)
    ov_c = np.maximum(0.0, np.maximum(vm_c - np.maximum(v0_c, v1_c), np.minimum(v0_c, v1_c) - vm_c))
    if float(np.max(ov_c)) > 25.0 and span_slots > min_sliver_slots: break
    c2_m, c3_m = 3.0 * va_c - 2.0 * v0_c - v1_c, v0_c + v1_c - 2.0 * va_c
    u_m = ((cdt[i_m + 1:j_m] - cdt[i_m]).astype(np.float64) / float(span_slots))[:, None]
    p_hat = q_cont[i_m][None, :] + dt_m * u_m * (v0_c[None, :] + u_m * (c2_m[None, :] + u_m * c3_m[None, :]))
    if float(np.max(np.abs(p_hat - q_cont[i_m + 1:j_m]))) > 1.8: break
    best_j = j_m
    j_m += 1
   keep.append(best_j)
   i_m = best_j
  keep_a = np.asarray(keep, dtype=np.int64)
  dt_slots = cdt[keep_a[1:]] - cdt[keep_a[:-1]]
  h_seg, q_k, vel_k, targets = dt_slots.astype(np.float64) * slot_s, q_cont[keep_a], m0[keep_a].copy(), targets_0[keep_a].copy()
 else:
  h_seg, q_k, vel_k, targets = h0, q_cont, m0.copy(), targets_0.copy()
 n_seg = len(dt_slots)
 lo_s, hi_s = np.ceil(q_min_do_arr * scales - 1e-09).astype(np.int64), np.floor(q_max_do_arr * scales + 1e-09).astype(np.int64)
 def _solve_c2_node_vel(h_arr, dp_arr, seed_v):
  n_s = len(dp_arr)
  va = dp_arr.astype(np.float64) / h_arr[:, None]
  zn = np.zeros((n_s + 1, 6), dtype=bool)
  if rest_endpoints: zn[0], zn[-1] = True, True
  zdp = (dp_arr == 0)
  zn[:-1] |= zdp
  zn[1:] |= zdp
  if n_s >= 2: zn[1:-1] |= (dp_arr[:-1] * dp_arr[1:] <= 0)
  if n_s == 1:
   v_out = np.clip(seed_v, -eff_lim[None, :], eff_lim[None, :])
   v_out = np.where(zn, 0.0, v_out)
   return v_out, zn, va
  ta = np.zeros((n_s + 1, 6), dtype=np.float64)
  tb = np.ones((n_s + 1, 6), dtype=np.float64)
  tc = np.zeros((n_s + 1, 6), dtype=np.float64)
  trhs = np.zeros((n_s + 1, 6), dtype=np.float64)
  if not rest_endpoints:
   for ei, si in ((0, 0), (-1, -1)):
    ev = np.where((dp_arr[si] == 0) | (seed_v[ei] * dp_arr[si] <= 0.0), 0.0, np.sign(va[si]) * np.minimum(np.abs(seed_v[ei]), np.minimum(eff_lim, 2.95 * np.abs(va[si]))))
    trhs[ei] = ev
  act_in = ~zn[1:-1]
  hl, hr = h_arr[:-1, None], h_arr[1:, None]
  ta[1:-1] = np.where(act_in, hr, 0.0)
  tb[1:-1] = np.where(act_in, 2.0 * (hl + hr), 1.0)
  tc[1:-1] = np.where(act_in, hl, 0.0)
  trhs[1:-1] = np.where(act_in, 3.0 * (hr * va[:-1] + hl * va[1:]), 0.0)
  v_out = _solve_tridiagonal_6ch(ta, tb, tc, trhs)
  v_out = np.where(zn, 0.0, v_out)
  sgn_i = np.sign(dp_arr[:-1])
  cap_i = np.minimum(eff_lim[None, :], 2.85 * np.minimum(np.abs(va[:-1]), np.abs(va[1:])))
  v_out[1:-1] = np.where(act_in, np.where(sgn_i > 0, np.clip(v_out[1:-1], 0.0, cap_i), np.clip(v_out[1:-1], -cap_i, 0.0)), 0.0)
  return v_out, zn, va
 # Red-black vectorized C2-aware drift-free +-1 step interior target relaxation (targets[0], targets[-1] fixed -> 0 pulse drift)
 if n_seg >= 2:
  dq_c_all, inv_h = np.diff(q_k, axis=0), 1.0 / h_seg[:, None]
  vel_cur, _, _ = _solve_c2_node_vel(h_seg, np.diff(targets, axis=0), vel_k)
  for _ in range(4):
   any_chg = False
   for parity in (1, 2):
    ks = np.arange(parity, n_seg, 2)
    if len(ks) == 0: continue
    t_cur, t_prev, t_next, q_c = targets[ks], targets[ks - 1], targets[ks + 1], q_k[ks]
    dql, dqr, ihl, ihr = dq_c_all[ks - 1], dq_c_all[ks], inv_h[ks - 1], inv_h[ks]
    v0l, v1r = vel_cur[ks - 1], vel_cur[ks + 1]
    best_t, best_c = t_cur.copy(), np.full(t_cur.shape, np.inf, dtype=np.float64)
    for di in (0, -1, 1):
     cand = t_cur + di
     dl, dr = cand - t_prev, t_next - cand
     valid = (cand >= lo_s[None, :]) & (cand <= hi_s[None, :]) & (np.abs(cand - q_c) <= 1.25)
     valid &= (dql * dl >= -1e-09) & (dqr * dr >= -1e-09) & (np.abs(dl) <= 32767) & (np.abs(dr) <= 32767)
     valid &= (np.abs(dl) * ihl <= eff_lim[None, :] - 1e-06) & (np.abs(dr) * ihr <= eff_lim[None, :] - 1e-06)
     val, var = dl * ihl, dr * ihr
     v_mid_k = np.where(dl * dr > 0, 0.5 * (val + var), 0.0)
     v0l_e, v1r_e = np.where(dl == 0, 0.0, v0l), np.where(dr == 0, 0.0, v1r)
     a_l0 = (6.0 * val - 4.0 * v0l_e - 2.0 * v_mid_k) * ihl
     a_l1 = (-6.0 * val + 2.0 * v0l_e + 4.0 * v_mid_k) * ihl
     a_r0 = (6.0 * var - 4.0 * v_mid_k - 2.0 * v1r_e) * ihr
     a_r1 = (-6.0 * var + 2.0 * v_mid_k + 4.0 * v1r_e) * ihr
     pk_a = np.maximum(np.maximum(np.abs(a_l0), np.abs(a_l1)), np.maximum(np.abs(a_r0), np.abs(a_r1)))
     da_k = np.abs(a_r0 - a_l1)
     cost = np.where(valid | (di == 0), (pk_a + 0.5 * da_k) / scales[None, :] + 0.25 * np.abs(cand - q_c), np.inf)
     better = cost < best_c - 1e-06
     best_c, best_t = np.where(better, cost, best_c), np.where(better, cand, best_t)
    if not np.array_equal(best_t, t_cur):
     targets[ks] = best_t
     any_chg = True
   if not any_chg: break
   vel_cur, _, _ = _solve_c2_node_vel(h_seg, np.diff(targets, axis=0), vel_k)
 dp = np.diff(targets, axis=0)
 zero_dp_mask = (dp == 0)
 vel_steps_s, z_node, v_avg_seg = _solve_c2_node_vel(h_seg, dp, vel_k)
 vel_steps_s[:-1] = np.where((dp != 0) & (vel_steps_s[:-1] * dp < 0.0), 0.0, vel_steps_s[:-1])
 vel_steps_s[1:] = np.where((dp != 0) & (vel_steps_s[1:] * dp < 0.0), 0.0, vel_steps_s[1:])
 # Monotonic C2 Hermite safety clamp: only nudge nodes whose adjacent segments exceed monotonic Hermite bounds
 if n_seg >= 2:
  for _ in range(2):
   for parity in (1, 2):
    ks = np.arange(parity, n_seg, 2)
    if len(ks) == 0: continue
    act = ~z_node[ks]
    vl, vr, val, var = vel_steps_s[ks - 1], vel_steps_s[ks + 1], v_avg_seg[ks - 1], v_avg_seg[ks]
    l1, l2 = 1.2 * val - 0.2 * vl, 6.0 * val - 5.0 * vl
    al, bl = np.minimum(l1, l2), np.maximum(l1, l2)
    r1, r2 = 1.2 * var - 0.2 * vr, 6.0 * var - 5.0 * vr
    ar, br = np.minimum(r1, r2), np.maximum(r1, r2)
    lo_i, hi_i = np.maximum(al, ar), np.minimum(bl, br)
    cur_v = vel_steps_s[ks]
    need_fix = act & ((cur_v < lo_i) | (cur_v > hi_i))
    if not np.any(need_fix): continue
    tgt = np.where(lo_i <= hi_i, np.clip(cur_v, lo_i, hi_i), 0.5 * (lo_i + hi_i))
    sgn = np.sign(dp[ks - 1])
    cap_k = np.minimum(eff_lim[None, :], 2.85 * np.minimum(np.abs(val), np.abs(var)))
    tgt = np.where(sgn > 0, np.clip(tgt, 0.0, cap_k), np.clip(tgt, -cap_k, 0.0))
    vel_steps_s[ks] = np.where(need_fix, tgt, np.where(act, cur_v, 0.0))
 v0_seg, v1_seg = np.where(vel_steps_s[:-1] * dp > 0.0, vel_steps_s[:-1], 0.0), np.where(vel_steps_s[1:] * dp > 0.0, vel_steps_s[1:], 0.0)
 if np.any(zero_dp_mask): v0_seg[zero_dp_mask], v1_seg[zero_dp_mask] = 0.0, 0.0
 lim_2d = eff_lim[None, :]
 for _ in range(3):
  _, _, in_interior, v_star, _ = _hermite_v_extrema_mask(v0_seg, v1_seg, v_avg_seg, dp, lim_2d, rev_tol=0.0)
  excess_peak = in_interior & (np.abs(v_star) > lim_2d + 1e-09)
  rev_interior = in_interior & (((dp > 0) & (v_star < 0.0)) | ((dp < 0) & (v_star > 0.0)))
  if not np.any(excess_peak | rev_interior): break
  if np.any(rev_interior):
   dev_h = np.maximum(np.abs(v_star - v_avg_seg), 1e-09)
   gamma_r = np.where(rev_interior, np.clip((np.abs(v_avg_seg) / dev_h) * 0.97, 0.0, 1.0), 1.0)
   nsc = np.ones_like(vel_steps_s)
   np.minimum(nsc[:-1], gamma_r, out=nsc[:-1])
   np.minimum(nsc[1:], gamma_r, out=nsc[1:])
   vel_steps_s = np.where(z_node, 0.0, vel_steps_s * nsc)
  if np.any(excess_peak):
   va_n, va_cnt = np.zeros_like(vel_steps_s), np.zeros_like(vel_steps_s)
   va_n[:-1] += np.where(excess_peak, v_avg_seg, 0.0); va_cnt[:-1] += excess_peak.astype(np.float64)
   va_n[1:] += np.where(excess_peak, v_avg_seg, 0.0); va_cnt[1:] += excess_peak.astype(np.float64)
   has_e = (va_cnt > 0.0) & (~z_node)
   vel_steps_s = np.where(has_e, 0.5 * vel_steps_s + 0.5 * np.where(has_e, va_n / np.maximum(va_cnt, 1.0), vel_steps_s), vel_steps_s)
  v0_seg, v1_seg = np.where(vel_steps_s[:-1] * dp > 0.0, vel_steps_s[:-1], 0.0), np.where(vel_steps_s[1:] * dp > 0.0, vel_steps_s[1:], 0.0)
  if np.any(zero_dp_mask): v0_seg[zero_dp_mask], v1_seg[zero_dp_mask] = 0.0, 0.0
 del0, del1 = v0_seg - v_avg_seg, v1_seg - v_avg_seg
 _, _, in_interior, v_star, _ = _hermite_v_extrema_mask(v0_seg, v1_seg, v_avg_seg, dp, lim_2d, rev_tol=0.0)
 excess_peak = in_interior & (np.abs(v_star) > lim_2d + 1e-09)
 rev_interior = in_interior & (((dp > 0) & (v_star < 0.0)) | ((dp < 0) & (v_star > 0.0)))
 if np.any(need_shrink := excess_peak | rev_interior):
  dev_h, gamma_h = np.maximum(np.abs(v_star - v_avg_seg), 1e-09), np.ones_like(v_avg_seg)
  if np.any(excess_peak): gamma_h = np.where(excess_peak, np.minimum(gamma_h, np.clip((np.maximum(0.0, lim_2d - np.abs(v_avg_seg)) / dev_h) * 0.999, 0.0, 1.0)), gamma_h)
  if np.any(rev_interior): gamma_h = np.where(rev_interior, np.minimum(gamma_h, np.clip((np.abs(v_avg_seg) / dev_h) * 0.98, 0.0, 1.0)), gamma_h)
  v0_seg, v1_seg = np.where(need_shrink, v_avg_seg + gamma_h * del0, v0_seg), np.where(need_shrink, v_avg_seg + gamma_h * del1, v1_seg)
  if np.any(zero_dp_mask): v0_seg[zero_dp_mask], v1_seg[zero_dp_mask] = 0.0, 0.0
 ws = _TS_PVT_VEL_SCALE if abs(vscale - 1.0) <= 1e-09 else vscale
 cap_w = np.minimum(32000.0, np.floor(eff_lim * ws + 1e-09))[None, :]
 cap_r = np.floor(cap_w / ws + 1e-09) if abs(vscale - 1.0) <= 1e-09 else cap_w
 v0_raw, v1_raw, avg_fix_raw = (np.clip(np.rint(a * vscale), -cap_r, cap_r).astype(np.int64) for a in (v0_seg, v1_seg, v_avg_seg))
 v0_wire, v1_wire = (np.clip(np.rint(a * ws), -cap_w, cap_w).astype(np.int64) for a in (v0_raw, v1_raw)) if abs(vscale - 1.0) <= 1e-09 else (v0_raw, v1_raw)
 v0_chk, v1_chk = v0_wire.astype(np.float64) / ws, v1_wire.astype(np.float64) / ws
 v_avg_q = dp.astype(np.float64) / (np.maximum(dt_slots, 1).astype(np.float64)[:, None] * slot_s)
 _, _, _, _, bad_ext_q = _hermite_v_extrema_mask(v0_chk, v1_chk, v_avg_q, dp, lim_2d)
 bad_q = (((dp == 0) & ((v0_wire != 0) | (v1_wire != 0))) | ((dp > 0) & ((v0_wire < 0) | (v1_wire < 0))) | ((dp < 0) & ((v0_wire > 0) | (v1_wire > 0))) | (np.abs(v0_chk) > lim_2d) | (np.abs(v1_chk) > lim_2d) | (np.abs(v_avg_q) > lim_2d) | bad_ext_q)
 if np.any(bad_q): v0_raw, v1_raw = np.where(zero_dp_mask, 0, np.where(bad_q, avg_fix_raw, v0_raw)), np.where(zero_dp_mask, 0, np.where(bad_q, avg_fix_raw, v1_raw))
 return (pts, dt_slots, dp, v0_raw, v1_raw, vscale)
class _PvtSegmentList(list):
 """List con cho chuỗi PvtSegment có sẵn cache mảng gốc C-contiguous (0-copy giữa to_pvt/coalesce/q46, C03/F13b)."""
 __slots__ = ('_pvt_raw',)
 def __init__(self, items, raw_arrays=None):
  super().__init__(items)
  self._pvt_raw = raw_arrays
for _m in ('__setitem__', '__delitem__', 'append', 'extend', 'insert', 'pop', 'remove', 'clear', 'reverse', 'sort', '__iadd__', '__imul__'):
 def _mk_mut(name, fn=getattr(list, _m)):
  def _mut(self, *a, **kw):
   self._pvt_raw = None
   return fn(self, *a, **kw)
  _mut.__name__ = name
  return _mut
 setattr(_PvtSegmentList, _m, _mk_mut(_m))
def _pvt_arrays_to_segments(dt_slots, dp, v0_raw, v1_raw, vscale):
 from itertools import repeat as _repeat
 seg_cls = _pvt_segment_class(vscale)
 rows = zip(dt_slots.tolist(), zip(*dp.T.tolist()), zip(*v0_raw.T.tolist()), zip(*v1_raw.T.tolist()))
 raw_t = (*(np.ascontiguousarray(a, dtype=np.int64) for a in (dt_slots, dp, v0_raw, v1_raw)), float(vscale))
 return _PvtSegmentList(map(seg_cls.__new__, _repeat(seg_cls), rows), raw_t)
_COALESCE_DEFAULT_MAX_RATE_HZ = _PVT_HW_MAX_RATE_HZ
def _fast_unpack_pvt_int_tuples(sl):
 """C-speed fromiter+itemgetter unpack for sequence of (int, 6-int, 6-int, 6-int) tuples."""
 from itertools import chain as _chain
 from operator import itemgetter as _ig
 m = len(sl)
 dt_arr = np.fromiter(map(_ig(0), sl), dtype=np.int64, count=m)
 dp_arr, v0_mat, v1_mat = (np.fromiter(_chain.from_iterable(map(_ig(k), sl)), dtype=np.int64, count=m * 6).reshape(m, 6) for k in (1, 2, 3))
 return dt_arr, dp_arr, v0_mat, v1_mat
def _format_pvt_coalesce_out(kind, extra_cols, dt_arr, dp_arr, v0_raw, v1_raw, v0_phys, v1_phys, vs):
 if kind == 'ndarray':
  mat = np.zeros((len(dt_arr), max(19, extra_cols)), dtype=np.float64)
  mat[:, 0], mat[:, 1:7], mat[:, 7:13], mat[:, 13:19] = dt_arr, dp_arr, v0_phys, v1_phys
  return mat
 if kind == 'dict':
  return [{'dt_slots': int(dt_arr[i]), 'dp': tuple(int(x) for x in dp_arr[i]), 'v0_raw': tuple(int(x) for x in v0_raw[i]), 'v1_raw': tuple(int(x) for x in v1_raw[i]), 'v0_step_s': tuple(round(float(x), 6) for x in v0_phys[i]), 'v1_step_s': tuple(round(float(x), 6) for x in v1_phys[i]),} for i in range(len(dt_arr))]
 return _pvt_arrays_to_segments(dt_arr, dp_arr, v0_raw, v1_raw, vs)
def _extract_pvt_coalesce_inputs(pvt_segs, vel_scale, slot_us):
 """Chuẩn hóa đầu vào ndarray (M,19) / tuple PvtSegment / dict PVT thành các mảng tính toán thống nhất."""
 def _scale_clip(v0_a, v1_a, vs_in, vs_out, cap_i):
  if abs(vs_out - vs_in) <= 1e-12: v0_r, v1_r = np.clip(v0_a, -cap_i, cap_i), np.clip(v1_a, -cap_i, cap_i)
  else:
   sr = vs_out / vs_in
   v0_r, v1_r = np.clip(np.rint(v0_a.astype(np.float64) * sr), -cap_i, cap_i).astype(np.int64), np.clip(np.rint(v1_a.astype(np.float64) * sr), -cap_i, cap_i).astype(np.int64)
  return v0_r * (1.0 / vs_out), v1_r * (1.0 / vs_out), v0_r, v1_r
 if (raw_p := getattr(pvt_segs, '_pvt_raw', None)) is not None and len(raw_p[0]) == len(pvt_segs):
  dt_arr, dp_arr, v0_in, v1_in, vs_raw = raw_p
  vs_in, vs = float(vs_raw), float(vs_raw if vel_scale is None else vel_scale)
  return ('tuple', 0, vs, dt_arr, dp_arr, *_scale_clip(v0_in, v1_in, vs_in, vs, int(round(200000.0 * vs))))
 if isinstance(pvt_segs, np.ndarray) and pvt_segs.ndim == 2:
  arr = np.asarray(pvt_segs, dtype=np.float64)
  if arr.shape[1] < 19: raise ValueError(f'Mảng PVT phải có >= 19 cột, nhận được {arr.shape}')
  if len(arr) > 0 and not bool(np.all(np.isfinite(arr[:, :19]))): raise ValueError('Mảng PVT chứa giá trị NaN hoặc Inf')
  vs = float(_TS_PVT_VEL_SCALE if vel_scale is None else vel_scale)
  cap_f = float(int(round(200000.0 * vs)))
  v0_p, v1_p = np.ascontiguousarray(np.clip(arr[:, 7:13], -200000.0, 200000.0), dtype=np.float64), np.ascontiguousarray(np.clip(arr[:, 13:19], -200000.0, 200000.0), dtype=np.float64)
  return ('ndarray', arr.shape[1], vs, np.rint(arr[:, 0]).astype(np.int64), np.rint(arr[:, 1:7]).astype(np.int64), v0_p, v1_p, np.clip(np.rint(v0_p * vs), -cap_f, cap_f).astype(np.int64), np.clip(np.rint(v1_p * vs), -cap_f, cap_f).astype(np.int64))
 sl = pvt_segs if isinstance(pvt_segs, (list, tuple)) else (list(pvt_segs) if pvt_segs is not None else [])
 if (m := len(sl)) == 0:
  z0, z6i, z6f = np.zeros(0, dtype=np.int64), np.zeros((0, 6), dtype=np.int64), np.zeros((0, 6), dtype=np.float64)
  return ('list', 0, float(_TS_PVT_VEL_SCALE if vel_scale is None else vel_scale), z0, z6i, z6f, z6f, z6i, z6i)
 first = sl[0]
 if isinstance(first, dict):
  vs, sl_us = float(_TS_PVT_VEL_SCALE if vel_scale is None else vel_scale), float(slot_us)
  inv_vs, cap_f = 1.0 / vs, float(int(round(200000.0 * vs)))
  dt_arr, dp_arr = np.empty(m, dtype=np.int64), np.empty((m, 6), dtype=np.int64)
  v0_p, v1_p, v0_r, v1_r = np.empty((m, 6), dtype=np.float64), np.empty((m, 6), dtype=np.float64), np.empty((m, 6), dtype=np.int64), np.empty((m, 6), dtype=np.int64)
  for i, it in enumerate(sl):
   dt_v = it.get('dt_slots', it.get('slots'))
   dt_arr[i] = int(round(float(it['dt_us']) / sl_us if (dt_v is None and 'dt_us' in it) else float(dt_v)))
   dp_arr[i] = [int(round(float(x))) for x in it['dp']]
   for vk, vsk, vrk, vp_a, vr_a in (('v0', 'v0_step_s', 'v0_raw', v0_p, v0_r), ('v1', 'v1_step_s', 'v1_raw', v1_p, v1_r)):
    if vk in it or vsk in it or vrk not in it:
     vp_a[i] = vs_i = np.clip(np.asarray(it.get(vk, it.get(vsk, (0.0,) * 6)), dtype=np.float64), -200000.0, 200000.0)
     vr_a[i] = np.clip(np.rint(vs_i * vs), -cap_f, cap_f).astype(np.int64)
    else:
     vr_a[i] = np.clip(np.rint(np.asarray(it[vrk], dtype=np.float64)), -cap_f, cap_f).astype(np.int64)
     vp_a[i] = vr_a[i] * inv_vs
  return ('dict', 0, vs, dt_arr, dp_arr, v0_p, v1_p, v0_r, v1_r)
 vs_attr = getattr(first, '_vel_scale', None)
 vs_src = float(vs_attr) if (vs_attr is not None and float(vs_attr) > 0.0) else float(_TS_PVT_VEL_SCALE if vel_scale is None else vel_scale)
 vs = float(vel_scale if vel_scale is not None else vs_src)
 if isinstance(first, tuple) and len(first) == 4 and (hasattr(first, '_vel_scale') or (type(first[0]) is int and type(first[1][0]) is int and type(first[2][0]) is int and type(first[3][0]) is int)): dt_arr, dp_arr, v0_in, v1_in = _fast_unpack_pvt_int_tuples(sl)
 else:
  dt_c, dp_c, v0_c, v1_c = zip(*((it[0], it[1], it[2], it[3]) for it in sl))
  dt_arr, dp_arr = np.rint(np.asarray(dt_c, dtype=np.float64)).astype(np.int64), np.rint(np.asarray(dp_c, dtype=np.float64)).astype(np.int64)
  v0_in, v1_in = np.asarray(v0_c, dtype=np.float64), np.asarray(v1_c, dtype=np.float64)
 return ('tuple', 0, vs, dt_arr, dp_arr, *_scale_clip(v0_in, v1_in, vs_src, vs, int(round(200000.0 * vs))))
def coalesce_collinear_pvt_segments(pvt_segs, *, max_merged_slots: int = 16000, pos_tol_steps: float = 0.35, vel_tol_step_s: float = 12.0, max_rate=None, slot_us: float = _TS_PVT_SLOT_US, vel_scale=None):
 """Gom các đoạn PVT thẳng/đều/dừng liên tiếp giữ sai số Hermite < pos_tol_steps, pvt_hermite_peak_ok & 0 drift."""
 cap_slots = int(max_merged_slots)
 if cap_slots < 800 or cap_slots > 24000: raise ValueError(f'max_merged_slots phải nằm trong [800, 24000], nhận được {max_merged_slots!r}')
 pos_tol, vel_tol = float(pos_tol_steps), float(vel_tol_step_s)
 if not math.isfinite(pos_tol) or pos_tol < 0.0 or not math.isfinite(vel_tol) or vel_tol < 0.0: raise ValueError('pos_tol_steps và vel_tol_step_s phải hữu hạn và >= 0')
 slot_us_f = _parse_pos_float(slot_us, f'slot_us phải hữu hạn và dương, nhận được {slot_us!r}')
 vs_arg = None if vel_scale is None else _parse_pos_float(vel_scale, f'vel_scale phải hữu hạn và dương, nhận được {vel_scale!r}')
 slot_s = slot_us_f * 1e-06
 rate_lim = _axis_limits(_COALESCE_DEFAULT_MAX_RATE_HZ if max_rate is None else max_rate, 'Giới hạn tốc độ STEP PVT')
 kind, extra_cols, vs, dt_arr, dp_arr, v0_phys, v1_phys, v0_raw, v1_raw = _extract_pvt_coalesce_inputs(pvt_segs, vs_arg, slot_us_f)
 m = len(dt_arr)
 if m <= 1:
  if kind == 'ndarray':
   out_nd = np.asarray(pvt_segs, dtype=np.float64).copy()
   if m == 1: out_nd[:, 7:19] = np.clip(out_nd[:, 7:19], -200000.0, 200000.0)
   return out_nd
  if kind == 'dict': return [dict(it) for it in (pvt_segs or [])]
  return _pvt_arrays_to_segments(dt_arr, dp_arr, v0_raw, v1_raw, vs) if m else []
 if abs(vs - 1.0) <= 1e-09:
  v0_chk = np.rint(v0_raw.astype(np.float64) * _TS_PVT_VEL_SCALE) / _TS_PVT_VEL_SCALE
  v1_chk = np.rint(v1_raw.astype(np.float64) * _TS_PVT_VEL_SCALE) / _TS_PVT_VEL_SCALE
 else: v0_chk, v1_chk = (v0_phys, v1_phys) if kind == 'tuple' else (v0_raw.astype(np.float64) / vs, v1_raw.astype(np.float64) / vs)
 is_dwell = np.all((dp_arr == 0) & (v0_raw == 0) & (v1_raw == 0), axis=1)
 stair_allow = vel_tol >= 12.0 - 1e-09
 rev_dp = np.any(((dp_arr[:-1] > 0) & (dp_arr[1:] < 0)) | ((dp_arr[:-1] < 0) & (dp_arr[1:] > 0)), axis=1)
 break_after_arr = (is_dwell[:-1] != is_dwell[1:]) | rev_dp
 # Vectorized NumPy exact pair_ok prefilter (checks dt>0, int16 dp, sign mono, v_ext, pos_tol, vel_tol — C03/F13b)
 dt0_p, dt1_p = dt_arr[:-1], dt_arr[1:]
 dts2 = dt0_p + dt1_p
 base_pair = (dt0_p > 0) & (dt1_p > 0) & (dts2 <= cap_slots) & (~break_after_arr)
 pair_ok = is_dwell[:-1] & is_dwell[1:] & base_pair
 non_dw_mask = (~is_dwell[:-1]) & (~is_dwell[1:]) & base_pair
 if bool(np.any(non_dw_mask)):
  idx_nd = np.flatnonzero(non_dw_mask)
  dp0_n, dp1_n = dp_arr[idx_nd], dp_arr[idx_nd + 1]
  v0r0, v1r0, v0r1, v1r1 = v0_raw[idx_nd], v1_raw[idx_nd], v0_raw[idx_nd + 1], v1_raw[idx_nd + 1]
  v0c0, v1c0, v0c1, v1c1 = v0_chk[idx_nd], v1_chk[idx_nd], v0_chk[idx_nd + 1], v1_chk[idx_nd + 1]
  P2 = dp0_n + dp1_n
  nz2 = (dp0_n != 0) | (dp1_n != 0) | (v0r0 != 0) | (v1r0 != 0) | (v0r1 != 0) | (v1r1 != 0)
  has_neg2 = (dp0_n < 0) | (dp1_n < 0) | (v0r0 < 0) | (v1r0 < 0) | (v0r1 < 0) | (v1r1 < 0)
  has_pos2 = (dp0_n > 0) | (dp1_n > 0) | (v0r0 > 0) | (v1r0 > 0) | (v0r1 > 0) | (v1r1 > 0)
  ok_s = ((P2 == 0) & (~nz2)) | ((P2 > 0) & (~has_neg2)) | ((P2 < 0) & (~has_pos2))
  ok_i16 = (P2 >= -32768) & (P2 <= 32767)
  dt0_f, dt1_f = dt0_p[idx_nd].astype(np.float64)[:, None], dt1_p[idx_nd].astype(np.float64)[:, None]
  dts2_f = np.maximum(dt0_f + dt1_f, 1.0)
  H2 = np.maximum(dts2_f * slot_s, 1e-12)
  va2 = P2.astype(np.float64) / H2
  rl2 = rate_lim[None, :]
  ok_r = (np.abs(v0c0) <= rl2) & (np.abs(v1c1) <= rl2) & (np.abs(va2) <= rl2)
  c2_p, c3_p, _, _, bad_ext_p = _hermite_v_extrema_mask(v0c0, v1c1, va2, P2, rl2)
  ok_ext, u_p = ~bad_ext_p, dt0_f / dts2_f
  ok_pos = (P2 == 0) | (np.abs(H2 * u_p * (v0c0 + u_p * (c2_p + u_p * c3_p)) - dp0_n.astype(np.float64)) < pos_tol)
  vhat_p = v0c0 + u_p * (2.0 * c2_p + 3.0 * c3_p * u_p)
  if stair_allow:
   vt_st2 = np.maximum(vel_tol, 0.5 / np.maximum(np.minimum(dt0_f, dt1_f) * slot_s, 1e-12))
   evt2 = np.where((np.abs(dp0_n - va2 * (dt0_f * slot_s)) <= 1.0 + 1e-06) & (np.abs(dp1_n - va2 * (dt1_f * slot_s)) <= 1.0 + 1e-06), vt_st2, vel_tol)
  else: evt2 = vel_tol
  ok_vel = (P2 == 0) | ((np.abs(vhat_p - v1c0) < evt2) & (np.abs(vhat_p - v0c1) < evt2))
  pair_ok[idx_nd] = np.all(ok_i16 & ok_s & ok_r & ok_ext & ok_pos & ok_vel, axis=1)
 if not bool(np.any(pair_ok)): return _format_pvt_coalesce_out(kind, extra_cols, dt_arr, dp_arr, v0_raw, v1_raw, v0_phys, v1_phys, vs)
 dp_padded = np.zeros(m + 1, dtype=bool)
 dp_padded[1:m] = pair_ok
 dp_runs_s, dp_runs_e = np.flatnonzero((~dp_padded[:-1]) & dp_padded[1:]), np.flatnonzero(dp_padded[:-1] & (~dp_padded[1:]))
 _cs0 = lambda a: np.concatenate((np.zeros((1,) + a.shape[1:], dtype=np.int64), np.cumsum(a, axis=0, dtype=np.int64)), axis=0)
 cdt_all, cdp_all = _cs0(dt_arr), _cs0(dp_arr)
 en_map, drop_mask, run_lens = np.arange(m, dtype=np.int64), np.zeros(m, dtype=bool), dp_runs_e - dp_runs_s + 1
 if bool(np.any(r2_mask := run_lens == 2)):
  r2_s = dp_runs_s[r2_mask]
  en_map[r2_s], drop_mask[r2_s + 1] = r2_s + 1, True
 long_idx = np.flatnonzero(run_lens >= 3)
 if len(long_idx) > 0:
  long_dw = is_dwell[dp_runs_s[long_idx]]
  for li in long_idx[long_dw].tolist():
   s_r, e_r = int(dp_runs_s[li]), int(dp_runs_e[li])
   dt_sub, cur_p, sub_m = dt_arr[s_r : e_r + 1].tolist(), 0, e_r - s_r + 1
   while cur_p < sub_m:
    en_p, d_sum = cur_p, dt_sub[cur_p]
    while en_p + 1 < sub_m and dt_sub[en_p + 1] > 0 and d_sum + dt_sub[en_p + 1] <= cap_slots:
     en_p += 1
     d_sum += dt_sub[en_p]
    if en_p > cur_p: en_map[s_r + cur_p], drop_mask[s_r + cur_p + 1 : s_r + en_p + 1] = s_r + en_p, True
    cur_p = en_p + 1
  if len(nd_long := long_idx[~long_dw]) > 0:
   rl_l, _abs = rate_lim.tolist(), abs
   neg_all, pos_all, nzv_all = _cs0((dp_arr < 0) | (v0_raw < 0) | (v1_raw < 0)), _cs0((dp_arr > 0) | (v0_raw > 0) | (v1_raw > 0)), _cs0((dp_arr != 0) | (v0_raw != 0) | (v1_raw != 0))
   for li in nd_long.tolist():
    s_r, e_r = int(dp_runs_s[li]), int(dp_runs_e[li])
    sub_m, e_r1, e_r2 = e_r - s_r + 1, e_r + 1, e_r + 2
    dt_l, cdt_l, cdp_l = dt_arr[s_r:e_r1].tolist(), cdt_all[s_r:e_r2].tolist(), cdp_all[s_r:e_r2].tolist()
    neg_l, pos_l, nzv_l = neg_all[s_r:e_r2].tolist(), pos_all[s_r:e_r2].tolist(), nzv_all[s_r:e_r2].tolist()
    v0c_l, v1c_l = v0_chk[s_r:e_r1].tolist(), v1_chk[s_r:e_r1].tolist()
    dp_cost, dp_next = [0] * (sub_m + 1), [sub_m] * sub_m
    dp_cost[sub_m - 1] = dp_cost[sub_m - 2] = 1
    dp_next[sub_m - 1] = dp_next[sub_m - 2] = sub_m - 1
    for start in range(sub_m - 3, -1, -1):
     best_c, best_j = 1 + dp_cost[start + 2], start + 1
     cdt0, cdp0, neg0, pos0, nzv0, v0c_s = cdt_l[start], cdp_l[start], neg_l[start], pos_l[start], nzv_l[start], v0c_l[start]
     soft_misses, cands_ok = 0, []
     dt_min_slots = dt_l[start] if dt_l[start] <= dt_l[start + 1] else dt_l[start + 1]
     if dt_min_slots <= 0:
      dp_cost[start], dp_next[start] = best_c, best_j
      continue
     for cand_end in range(start + 2, min(sub_m, start + max(24, cap_slots // max(1, dt_l[start])))):
      ce1 = cand_end + 1
      dt_sum = cdt_l[ce1] - cdt0
      if dt_sum <= 0 or dt_sum > cap_slots: break
      if dt_l[cand_end] < dt_min_slots: dt_min_slots = dt_l[cand_end]
      if dt_min_slots <= 0: break
      H, inv_S = dt_sum * slot_s, 1.0 / dt_sum
      inv_H = 1.0 / H
      cdp1, neg1, pos1, nzv1, v1c_e = cdp_l[ce1], neg_l[ce1], pos_l[ce1], nzv_l[ce1], v1c_l[cand_end]
      hard_fail = soft_fail = False
      vt_stair = 0.0
      for a in range(6):
       Pa = cdp1[a] - cdp0[a]
       if Pa > 32767 or Pa < -32768 or (Pa == 0 and nzv1[a] != nzv0[a]) or (Pa > 0 and neg1[a] != neg0[a]) or (Pa < 0 and pos1[a] != pos0[a]):
        hard_fail = True
        break
       if Pa == 0: continue
       va, v0a, v1a, rla = Pa * inv_H, v0c_s[a], v1c_e[a], rl_l[a]
       if _abs(v0a) > rla or _abs(v1a) > rla or _abs(va) > rla:
        hard_fail = True
        break
       c2a, c3a = 3.0 * va - 2.0 * v0a - v1a, v0a + v1a - 2.0 * va
       if _abs(c3a) > 1e-09 and 0.0 < (-c2a / (3.0 * c3a)) < 1.0:
        v_ext = v0a - (c2a * c2a) / (3.0 * c3a)
        if _abs(v_ext) > rla or (Pa > 0 and v_ext < -1e-06) or (Pa < 0 and v_ext > 1e-06):
         hard_fail = True
         break
       p0a, evt, stair_chk = cdp0[a], vel_tol, False
       for k_i in range(start + 1, ce1):
        u = (cdt_l[k_i] - cdt0) * inv_S
        if _abs(H * u * (v0a + u * (c2a + u * c3a)) - (cdp_l[k_i][a] - p0a)) >= pos_tol:
         soft_fail = True
         break
        v_hat = v0a + u * (2.0 * c2a + 3.0 * c3a * u)
        if _abs(v_hat - v1c_l[k_i - 1][a]) >= evt or _abs(v_hat - v0c_l[k_i][a]) >= evt:
         if stair_allow and not stair_chk:
          stair_chk = True
          if vt_stair == 0.0: vt_stair = max(vel_tol, 0.5 / (dt_min_slots * slot_s))
          va_sl = va * slot_s
          if all(_abs((cdp_l[idx_s + 1][a] - cdp_l[idx_s][a]) - va_sl * dt_l[idx_s]) <= 1.0 + 1e-06 for idx_s in range(start, ce1)):
           evt = vt_stair
           if _abs(v_hat - v1c_l[k_i - 1][a]) < evt and _abs(v_hat - v0c_l[k_i][a]) < evt: continue
         soft_fail = True
         break
       if soft_fail: break
      if hard_fail: break
      if soft_fail:
       soft_misses += 1
       if soft_misses >= 3: break
       continue
      soft_misses = 0
      cands_ok.append(cand_end)
     for cand_end in reversed(cands_ok):
      if 1 + dp_cost[cand_end + 1] < best_c: best_c, best_j = 1 + dp_cost[cand_end + 1], cand_end
     dp_cost[start], dp_next[start] = best_c, best_j
    cur_p = 0
    while cur_p < sub_m:
     en_p = dp_next[cur_p]
     if en_p > cur_p: en_map[s_r + cur_p], drop_mask[s_r + cur_p + 1 : s_r + en_p + 1] = s_r + en_p, True
     cur_p = en_p + 1
 st_a = np.flatnonzero(~drop_mask)
 en_a = en_map[st_a]
 return _format_pvt_coalesce_out(kind, extra_cols, cdt_all[en_a + 1] - cdt_all[st_a], cdp_all[en_a + 1] - cdp_all[st_a], v0_raw[st_a], v1_raw[en_a], v0_phys[st_a], v1_phys[en_a], vs)
def to_pvt_segments(points, steps_per_degree, *, dt_s=None, max_rate=_PVT_HW_MAX_RATE_HZ, slot_us=_TS_PVT_SLOT_US, vel_scale=_TS_PVT_VEL_SCALE, rest_endpoints=True, adaptive_coalesce: bool = False, auto_subdivide: bool = False):
 """Convert (t, q1..q6) or (N, 6)+dt_s trajectory to zero-drift Cubic Hermite PVT segments."""
 sl_us = _parse_pos_float(slot_us, f'slot_us phải dương hữu hạn, nhận được {slot_us!r}')
 pts_use = points
 def _interp_pts(arr_p, t_u):
  t_s = arr_p[:, 0]
  q_u = _resample_pchip_6ch(t_s, arr_p[:, 1:7], np.clip(t_u, t_s[0], t_s[-1])) if len(arr_p) >= 4 else np.column_stack([np.interp(t_u, t_s, arr_p[:, j + 1]) for j in range(6)])
  q_u[0], q_u[-1] = arr_p[0, 1:7], arr_p[-1, 1:7]
  return np.column_stack((t_u, q_u))
 if dt_s is not None:
  dt_val = float(dt_s)
  if not math.isfinite(dt_val) or not 0.002 - 1e-12 <= dt_val <= 0.060 + 1e-12: raise ValueError(f'dt_s phải nằm trong [0.002, 0.060] s, nhận được {dt_s!r}')
  slots_f = (dt_val * 1000000.0) / sl_us
  if abs(slots_f - round(slots_f)) > 1e-03: raise ValueError(f'dt_s={dt_s!r} phải chia hết cho slot_us={sl_us:g} µs')
  arr_p = np.asarray(points, dtype=np.float64)
  if arr_p.ndim == 2 and arr_p.shape[1] == 6 and len(arr_p) >= 2: pts_use = np.column_stack((np.rint(np.arange(len(arr_p), dtype=np.float64) * round(slots_f) * sl_us) * 1e-06, arr_p))
  elif arr_p.ndim == 2 and arr_p.shape[1] == 7 and len(arr_p) >= 2:
   dts_cur = np.diff(arr_p[:, 0])
   if np.any(dts_cur <= 0.0): raise ValueError('Thời gian points[:, 0] phải tăng nghiêm ngặt')
   if not bool(np.all(np.abs(dts_cur - dt_val) <= 1e-07)):
    t0, step_us = float(arr_p[0, 0]), round(slots_f) * sl_us
    n_u = max(1, int(math.ceil((float(arr_p[-1, 0]) - t0) * 1000000.0 / step_us - 1e-09)))
    pts_use = _interp_pts(arr_p, t0 + np.rint(np.arange(n_u + 1, dtype=np.float64) * step_us) * 1e-06)
 elif auto_subdivide:
  arr_p = np.asarray(points, dtype=np.float64)
  if arr_p.ndim == 2 and arr_p.shape[1] == 7 and len(arr_p) >= 2 and bool(np.all(np.isfinite(arr_p))):
   dts_cur = np.diff(arr_p[:, 0])
   if bool(np.all(dts_cur > 0.0)) and bool(np.any(np.rint(dts_cur * 1000000.0) > 60000.0)):
    t_list = [float(arr_p[0, 0])]
    for i_s, dt_i in enumerate(dts_cur):
     t_a, t_b = float(arr_p[i_s, 0]), float(arr_p[i_s + 1, 0])
     if round(dt_i * 1000000.0) > 60000:
      n_sub = max(2, int(math.ceil(dt_i / 0.050)))
      t_list.extend(t_a + dt_i * (k_s / n_sub) for k_s in range(1, n_sub))
     t_list.append(t_b)
    pts_use = _interp_pts(arr_p, np.asarray(t_list, dtype=np.float64))
 _, dt_slots, dp, v0_raw, v1_raw, vscale = _compute_pvt_arrays(pts_use, steps_per_degree, max_rate=max_rate, slot_us=slot_us, vel_scale=vel_scale, rest_endpoints=rest_endpoints, adaptive_macro=bool(adaptive_coalesce and dt_s is None))
 segs = _pvt_arrays_to_segments(dt_slots, dp, v0_raw, v1_raw, vscale)
 if adaptive_coalesce: return coalesce_collinear_pvt_segments(segs, max_rate=np.minimum(_axis_limits(max_rate, 'Giới hạn tốc độ STEP PVT'), _COALESCE_DEFAULT_MAX_RATE_HZ), slot_us=slot_us, vel_scale=vscale)
 return segs
def validate_excel_trajectory(path_or_raw, spacing_mm: float = 2.0, *, q_home_deg=None, check_workspace: bool = True, check_clearance: bool = True, preprocess_calligraphy: bool = False) -> dict:
 """Kiểm tra file Excel/CSV hoặc dữ liệu D2 trong RAM: giải IK, kiểm tra giới hạn khớp & bước nội suy d (mm)."""
 from . import trajectory_legacy as old, dh_nghich as dhn, dh_thuan as dht
 d_val = _parse_pos_float(spacing_mm, f'Bước nội suy d (mm) phải là số dương hữu hạn, nhận được {spacing_mm!r}')
 q_home_use = _TS_Q_HOME_DO if q_home_deg is None else tuple(float(x) for x in q_home_deg)
 if len(q_home_use) != 6 or not all(math.isfinite(x) for x in q_home_use): raise ValueError(f'q_home_deg phải gồm 6 góc hữu hạn, nhận được {q_home_deg!r}')
 raw = _load_raw_d2(path_or_raw, old)
 raw_p, raw_rpy, raw_rows = np.ascontiguousarray(raw['input_P'], dtype=np.float64), np.ascontiguousarray(raw['input_RPY'], dtype=np.float64), list(raw['input_rows'])
 if raw_p.ndim != 2 or raw_p.shape[1] != 3 or raw_rpy.shape != raw_p.shape or len(raw_p) < 2: raise ValueError('Quỹ đạo D2 cần ít nhất 2 điểm XYZ/RPY hợp lệ')
 if not (np.all(np.isfinite(raw_p)) and np.all(np.isfinite(raw_rpy))): raise ValueError('Dữ liệu quỹ đạo D2 chứa giá trị NaN hoặc Inf không hợp lệ')
 if preprocess_calligraphy:
  _pp = preprocess_calligraphy_d2(raw_p, raw_rpy)
  raw_p, raw_rpy, raw_rows = _pp['P'], _pp['RPY'], list(range(2, 2 + len(_pp['P'])))
  raw = {**raw, 'input_P': raw_p, 'input_RPY': raw_rpy, 'input_rows': raw_rows}
 old._bao_loi_ik(None, raw_p, old.giai_ik(raw_p, raw_rpy, q_home_use)[1], [])
 d1_res = old.tao_d1_theo_buoc(raw_p, raw_rpy, raw_rows, d_val)
 q_rad, errors, jumps = old.giai_ik(d1_res['P'], d1_res['RPY'], q_home_use)
 old._bao_loi_ik(None, d1_res['P'], errors, jumps)
 q_deg = np.degrees(q_rad)
 if not np.all(np.isfinite(q_deg)): raise ValueError('Nghiệm IK chứa giá trị không hữu hạn')
 _, _, q_min_tol, q_max_tol = _get_q_limit_arrays()
 if np.any(over_mask := (q_deg < q_min_tol[None, :]) | (q_deg > q_max_tol[None, :])):
  bad_pt, bad_ax = np.argwhere(over_mask)[0]
  raise ValueError(f'Điểm {int(bad_pt) + 1} vượt giới hạn khớp K{int(bad_ax) + 1}: {float(q_deg[bad_pt, bad_ax]):.2f}°')
 warnings, w_min, wc_res = ([f'Khớp K3 tiến sát kỳ dị khuỷu 90° (max q3={float(np.max(q_deg[:, 2])):.2f}° > 87.5°)'] if float(np.max(q_deg[:, 2])) > 87.5 else []), None, None
 if check_workspace:
  try:
   ws_res = dht.check_workspace_and_self_collision_batch(q_rad)
   for k_all, k_arr, msg_w in (('all_in_workspace', 'in_workspace', 'Điểm quỹ đạo tiếp cận biên vùng làm việc'), ('all_no_self_collision', 'no_self_collision', 'Cấu hình góc khớp gần khoảng cách tối thiểu liên đốt')):
    if (ws_res.get(k_all) if k_all in ws_res else (bool(np.all(ws_res[k_arr])) if k_arr in ws_res else None)) is False: warnings.append(msg_w)
  except Exception as exc: warnings.append(f'Không thể kiểm tra vùng làm việc/tự va chạm: {type(exc).__name__}: {exc}')
 try:
  if (w_arr := dhn.compute_manipulability_batch(q_rad)) is not None and len(w_arr) > 0: w_min = float(np.min(w_arr))
 except Exception as exc: warnings.append(f'Không thể tính manipulability: {type(exc).__name__}: {exc}')
 if check_clearance:
  try:
   wc_res = old.check_trajectory_workspace_clearance(q_deg)
   if isinstance(wc_res, dict) and not wc_res.get('ok', True): warnings.append(f"Khoảng sáng sàn/đế thấp (Z_min={wc_res.get('min_tcp_z_mm', 0.0):.1f} mm, Hở đế={wc_res.get('min_base_clearance_mm', 0.0):.1f} mm)")
  except Exception as exc: warnings.append(f'Không thể kiểm tra khoảng sáng sàn/đế: {type(exc).__name__}: {exc}')
 checked_pts, s_mm = _arr_to_pts(np.asarray(d1_res['t'], dtype=np.float64), q_deg), d1_res.get('s_mm')
 return {'ok': True, 'points': checked_pts, 'raw_data': raw, 'worksheet': raw.get('worksheet', 'POINTS_XYZ_MM'), 'input_points': int(len(raw_p)), 'num_points': int(len(checked_pts)), 'spacing_mm': float(d_val), 'length_mm': float(s_mm[-1]) if (s_mm is not None and len(s_mm) > 0) else 0.0, 'max_jump_mm': float(np.max(np.linalg.norm(np.diff(raw_p, axis=0), axis=1))) if len(raw_p) >= 2 else 0.0, 'min_manipulability': w_min, 'clearance': wc_res, 'warnings': warnings}
_UI_FLOAT_CLAMP_SPECS = (('shaper_fn1_hz', 7.50, 1.5, 250.0), ('shaper_zeta1', 0.035, 0.0, 0.85), ('shaper_fn2_hz', 10.20, 1.5, 250.0), ('shaper_zeta2', 0.035, 0.0, 0.85), ('notch_q', 4.5, 1.0, 20.0), ('lqr_gain_scale', 1.0, 0.05, 4.0))
_UI_INT_CLAMP_SPECS = (('lqr_mode', 4, 0, 4), ('lqr_flags', 0xFF, 0, 0xFF))
_UI_BOOL_ALIAS_SPECS = (('use_pvt_0x26', 'use_pvt', True), ('merge_pvt', 'adaptive_coalesce', True), ('precompute_q46_0x2a', 'use_host_q46', True), ('topp_ra_45v', 'enable_toppra', False))
_UI_SHAPER_TOKEN_RULES = ((('2-mode', '2mode', 'two_mode', 'two-mode', '2_mode'), '4', '2-MODE'), (('notch', 'biquad'), '5', 'NOTCH'), (('ei', 'extra', '28%'), '3', 'EI'), (('zvd', '16.6'), '2', 'ZVD'), (('zv',), '1', 'ZV'))
_UI_BLANK_TOK = frozenset(('', 'none', 'active', 'hiện hành', 'mặc định', 'mac dinh'))
_UI_PVT_PRESETS = ((('250 hz', '0.004'), 0.004, '4 ms (250 Hz)'), (('200 hz', '0.005'), 0.005, '5 ms (200 Hz)'), (('100 hz', '0.01'), 0.010, '10 ms (100 Hz)'), (('50 hz', '0.02'), 0.020, '20 ms (50 Hz)'))
def _parse_bounded_float(val, name, lo, hi, *, strict_lo=False, allow_none_toks=()):
 if val is None: return None
 if isinstance(val, bool): raise ValueError(f'{name} không hợp lệ: {val!r}')
 if isinstance(val, (int, float)): fv = float(val)
 else:
  s = str(val).strip().lower()
  if s in allow_none_toks: return None
  try: fv = float(s.replace('mm', ' ').replace(',', '.').split()[0])
  except (IndexError, ValueError) as exc: raise ValueError(f'{name} phải trong [{lo}, {hi}], nhận được {val!r}') from exc
 if not math.isfinite(fv) or (fv <= lo if strict_lo else fv < lo) or fv > hi: raise ValueError(f'{name} phải trong ({lo}, {hi}]' if strict_lo else f'{name} phải trong [{lo}, {hi}], nhận được {val!r}')
 return fv
def normalize_advanced_ui_config(cfg=None) -> dict:
 """Chuẩn hóa dict cấu hình nâng cao UI gọn (Mục 21.3) thành từ điển tham số hợp lệ 100%."""
 if cfg is not None and not isinstance(cfg, dict): raise ValueError(f'cfg phải là dict hoặc None, nhận được {type(cfg).__name__}')
 raw = dict(cfg) if cfg else {}
 def _to_bool(v, d):
  if v is None: return bool(d)
  if isinstance(v, (bool, int, float)): return bool(v)
  low = str(v).strip().lower()
  return True if low in ('1', 'true', 'yes', 'on', 'bat', 'bật', 'có') else (False if low in ('0', 'false', 'no', 'off', 'tat', 'tắt', 'không', 'khong', '') else bool(v))
 def _parse_num(k, d, lo, hi, as_int=False):
  v = raw.get(k, d)
  if v is None or (isinstance(v, str) and not v.strip()): return int(d) if as_int else float(d)
  if isinstance(v, bool): raise ValueError(f'{k} không hợp lệ: {v!r}')
  fv = float(v.strip().replace(',', '.')) if isinstance(v, str) else float(v)
  if not math.isfinite(fv): raise ValueError(f'{k} phải hữu hạn, nhận được {v!r}')
  return int(max(lo, min(hi, int(round(fv)) if isinstance(v, str) else int(v)))) if as_int else float(max(lo, min(hi, fv)))
 def _to_dt_s(fv_p, src):
  res = fv_p if 0.002 <= fv_p <= 0.060 else (fv_p * 1e-3 if 2.0 <= fv_p <= 60.0 else None)
  if res is None: raise ValueError(f'pvt_period_mode ngoài [2..60 ms], nhận được {src!r}')
  return res
 def _strip_tok_float(val, zero_toks, strip_words):
  if val is None or val is False: return 0.0, ''
  if isinstance(val, (int, float)): return float(val), ''
  s = str(val).strip().lower()
  if s in zero_toks: return 0.0, s
  s_cl = s.replace(',', '.')
  for w in strip_words: s_cl = s_cl.replace(w, ' ')
  toks = s_cl.split()
  return (float(toks[0]) if toks else 0.0), s
 ppr_raw = raw.get('ppr', MOTOR_STEP_PULSES_PER_REV)
 if isinstance(ppr_raw, str): ppr_raw = float(tok[0]) if (tok := ppr_raw.strip().replace(',', '.').split()) else MOTOR_STEP_PULSES_PER_REV
 ppr_vec = normalize_motor_ppr(ppr_raw, name='ppr')
 ppr_out = float(ppr_vec[0]) if len(set(ppr_vec)) == 1 else ppr_vec
 k6_val = _parse_bounded_float(raw.get('k6_ppr', None), 'k6_ppr', 0.0, 1e9, strict_lo=True, allow_none_toks=('', 'none', 'theo chung', 'chung', 'auto', 'mặc định', 'mac dinh'))
 axis_pprs = tuple(ppr_vec[:5]) + (float(k6_val) if k6_val is not None else float(ppr_vec[5]),)
 pen_delay_mm = _parse_bounded_float(raw.get('pen_delay_mm', raw.get('brush_lag_mm', 0.0)), 'pen_delay_mm', 0.0, 6.0, allow_none_toks=('',)) or 0.0
 pm_raw, dt_s, pvt_period_mode = raw.get('pvt_period_mode', 'Tự động (Auto)'), None, 'Tự động (Auto)'
 if pm_raw is not None:
  if isinstance(pm_raw, (int, float)) and not isinstance(pm_raw, bool): dt_s = _to_dt_s(float(pm_raw), pm_raw)
  elif (s_pm := str(pm_raw).strip().lower()) and not any(t in s_pm for t in ('auto', 'tự', 'tu dong')):
   dt_s = next((v for ks, v, _ in _UI_PVT_PRESETS if (ms_i := str(int(round(v * 1000)))) and (any(k in s_pm for k in ks) or s_pm in (ms_i, f'{ms_i}ms', f'{ms_i} ms') or s_pm.startswith((f'{ms_i} ', f'{ms_i}ms')))), None)
   if dt_s is None:
    if not (tok_pm := s_pm.replace('(', ' ').replace(')', ' ').replace('ms', ' ').replace(',', '.').split()): raise ValueError(f'pvt_period_mode không hợp lệ: {pm_raw!r}')
    dt_s = _to_dt_s(float(tok_pm[0]), pm_raw)
 if dt_s is not None: pvt_period_mode = next((lb for _, dv, lb in _UI_PVT_PRESETS if abs(dt_s - dv) < 1e-6), f'{dt_s * 1000.0:g} ms ({int(round(1.0 / dt_s))} Hz)')
 sh_raw = raw.get('shaper_mode') if 'shaper_mode' in raw else raw.get('input_shaper', 'OFF')
 if sh_raw is None or sh_raw is False: shaper_mode = 'OFF'
 elif sh_raw is True: shaper_mode = 'ZVD'
 elif isinstance(sh_raw, int):
  if sh_raw not in _SHAPER_ID_TO_MODE: raise ValueError(f'shaper_mode số nguyên phải nằm trong 0..5, nhận được {sh_raw!r}')
  shaper_mode = _SHAPER_ID_TO_MODE[sh_raw]
 else:
  s_sh = str(sh_raw).strip().lower()
  shaper_mode = 'OFF' if s_sh in ('', '0', 'off', 'none', 'false', 'tat', 'tắt') else ('ZVD' if s_sh in ('true', 'on', 'bat', 'bật') else next((m for ts, sid, m in _UI_SHAPER_TOKEN_RULES if s_sh == sid or any(t in s_sh for t in ts)), None))
  if shaper_mode is None: raise ValueError(f'input_shaper không hợp lệ: {sh_raw!r}')
 kp_raw = raw.get('lqr_axis_kp_scale', None)
 if kp_raw is None: lqr_axis_kp_scale = (1.0,) * 6
 else:
  kp_items = [kp_raw] * 6 if (isinstance(kp_raw, (int, float)) and not isinstance(kp_raw, bool)) else ([t for t in kp_raw.translate(str.maketrans('[](); ', ',,,,,,')).split(',') if t] if isinstance(kp_raw, str) else list(kp_raw))
  kp_items = kp_items * 6 if len(kp_items) == 1 else kp_items
  if len(kp_items) != 6 or any(isinstance(it, bool) or not math.isfinite(float(it)) for it in kp_items): raise ValueError(f'lqr_axis_kp_scale không hợp lệ: {kp_raw!r}')
  lqr_axis_kp_scale = tuple(float(max(0.1, min(4.0, float(it)))) for it in kp_items)
 cb_raw = raw.get('corner_blend_g2_mm', raw.get('corner_blend_mm', 0.0))
 corner_blend_g2_mm, _ = _strip_tok_float(cb_raw, ('', '0', '0.0', 'off', 'none', 'tat', 'tắt', 'gốc', 'goc'), ('(', ')', 'gốc', 'goc', 'mm'))
 if not math.isfinite(corner_blend_g2_mm) or not (0.0 <= corner_blend_g2_mm <= 5.0): raise ValueError(f'corner_blend_g2_mm phải trong [0.0, 5.0] mm, nhận được {cb_raw!r}')
 cc_raw = raw.get('compliance_comp', raw.get('compliance_ff_scale', 0.0))
 fv_cc, s_cc = _strip_tok_float(cc_raw, ('', '0', '0.0', '0%', 'off', 'none', 'tat', 'tắt', 'tắt (0%)', 'tat (0%)'), ('chuẩn', 'chuan', 'tắt', 'tat', '(', ')', '%'))
 compliance_comp = (fv_cc * 0.01) if ('%' in s_cc or fv_cc > 2.5) else fv_cc
 if not math.isfinite(compliance_comp) or not (0.0 <= compliance_comp <= 2.0): raise ValueError(f'compliance_comp phải trong [0.0, 2.0], nhận được {cc_raw!r}')
 def _parse_d6_entry(val, is_prof_key: bool):
  if isinstance(val, bool): raise ValueError(f'pen_d6_mm không hợp lệ: {val!r}')
  def _num_tag(fv: float):
   if not math.isfinite(fv) or not (0.0 < fv <= 600.0): raise ValueError(f'pen_d6_mm phải trong (0, 600] mm, nhận được {val!r}')
   return fv, ('standard_136' if abs(fv - 136.0) < 1e-6 else ('solidworks_2024_brush_258' if abs(fv - 258.6148) < 0.02 else f'custom_d6_{fv:g}')), False
  if isinstance(val, (int, float)): return _num_tag(float(val))
  s = str(val).strip().lower()
  if s in _UI_BLANK_TOK: return None, None, False
  if s in ('file_default', 'thong_so_robot'): return 258.0, 'file_default', True
  import re as _re
  m_d6 = _re.fullmatch(r'(?:(?:mặc\s*định|mac\s*dinh)\s*\(\s*)?([+-]?\d+(?:[.,]\d+)?)\s*(?:mm)?\s*\)?', s)
  if m_d6 and ('(' not in s or ')' in s) and (')' not in s or '(' in s): return _num_tag(float(m_d6.group(1).replace(',', '.')))
  if any(t in s for t in ('standard', 'flange', 'chuẩn', 'chuan', 'mặt bích')) or s in ('default', 'stm32_default_136'): return 136.0, 'standard_136', True
  if any(t in s for t in ('cad', 'solidworks', 'brush')): return 258.6148, 'solidworks_2024_brush_258', True
  if is_prof_key and s.startswith('custom_d6_'): s = s[10:]
  return _num_tag(float(s.replace('mm', ' ').replace(',', '.').split()[0]))
 pen_d6_mm, dh_profile, dh_prof_expl = None, None, False
 if (prof_in := raw.get('dh_profile', None)) is not None and raw.get('dh_profile_explicit') is not False: pen_d6_mm, dh_profile, dh_prof_expl = _parse_d6_entry(prof_in, True)
 if (d6_in := raw.get('pen_d6_mm', None)) is not None:
  p_d6, p_prof, p_expl = _parse_d6_entry(d6_in, False)
  if p_d6 is not None: pen_d6_mm = p_d6
  if p_expl or not dh_prof_expl: dh_profile, dh_prof_expl = p_prof, p_expl
 base_pad_mm = _parse_bounded_float(raw.get('base_pad_mm', None), 'base_pad_mm', -50.0, 200.0, allow_none_toks=_UI_BLANK_TOK)
 driver_delay_ms = normalize_driver_delay_ms(raw.get('driver_delay_ms', None))
 return {
  'ppr': ppr_out, 'k6_ppr': k6_val, 'pen_delay_mm': float(pen_delay_mm), 'driver_delay_ms': driver_delay_ms, 'pvt_period_mode': pvt_period_mode,
  'input_shaper': shaper_mode, 'corner_blend_g2_mm': float(corner_blend_g2_mm), 'compliance_comp': float(compliance_comp),
  'pen_d6_mm': pen_d6_mm, 'base_pad_mm': base_pad_mm, 'axis_pprs': axis_pprs, 'dt_s': dt_s, 'shaper_mode': shaper_mode,
  'shaper_mode_id': int(_SHAPER_MODE_TO_ID[shaper_mode]), 'enable_zvd': shaper_mode != 'OFF', 'dh_profile': dh_profile,
  'dh_profile_explicit': dh_prof_expl, 'notch_enable': _to_bool(raw.get('notch_enable', False), False), 'lqr_axis_kp_scale': lqr_axis_kp_scale,
  **{k: _to_bool(raw.get(k, raw.get(ak, dv)), dv) for k, ak, dv in _UI_BOOL_ALIAS_SPECS},
  **{k: _parse_num(k, d, lo, hi, as_int=False) for k, d, lo, hi in _UI_FLOAT_CLAMP_SPECS},
  **{k: _parse_num(k, d, lo, hi, as_int=True) for k, d, lo, hi in _UI_INT_CLAMP_SPECS},
 }
def plan_trajectory_for_ui(path_or_raw, *, spacing_mm: float = 2.0, v_max_rps=_TS_DEFAULT_MOTOR_RPS, a_max_rps2=_TS_DEFAULT_MOTOR_ACCEL_RPS2, motor_ppr=MOTOR_STEP_PULSES_PER_REV, manual_timing: bool = False, phase_durations=None, use_pvt: bool = True, dt_s: float | None = None, shaper_mode: str = 'OFF', enable_zvd: bool | None = None, corner_blend_mm: float = 0.0, brush_lag_mm: float = 0.0, compliance_ff_scale: float = 0.0, adv_cfg=None, shaper_fn1_hz: float | None = None, shaper_zeta1: float | None = None, shaper_fn2_hz: float | None = None, shaper_zeta2: float | None = None, notch_enable: bool | None = None, notch_q: float | None = None, lqr_mode: int | None = None, lqr_flags: int | None = None, lqr_gain_scale: float | None = None, lqr_axis_kp_scale=None, pen_d6_mm: float | None = None, base_pad_mm: float | None = None, allow_below_table: bool = False, avoid_resonance: bool | None = None, driver_delay_ms=None) -> dict:
 """Lập lịch quỹ đạo 3 đoạn (d1, d2, d3) chuẩn cho UI gọn: tự tính T hoặc nhập tay từng đoạn (để trống = tự tính)."""
 from . import thong_so_robot as _tsr_ui
 d_val = _parse_pos_float(spacing_mm, f'Bước nội suy d (mm) phải là số dương hữu hạn, nhận được {spacing_mm!r}')
 adv_norm = normalize_advanced_ui_config(adv_cfg) if adv_cfg is not None else None
 eff_toppra = eff_merge_pvt = False
 opt = {'shaper_fn1_hz': shaper_fn1_hz, 'shaper_zeta1': shaper_zeta1, 'shaper_fn2_hz': shaper_fn2_hz, 'shaper_zeta2': shaper_zeta2, 'notch_enable': notch_enable, 'notch_q': notch_q, 'lqr_mode': lqr_mode, 'lqr_flags': lqr_flags, 'lqr_gain_scale': lqr_gain_scale, 'lqr_axis_kp_scale': lqr_axis_kp_scale, 'pen_d6_mm': pen_d6_mm, 'base_pad_mm': base_pad_mm, 'driver_delay_ms': driver_delay_ms}
 if adv_norm is not None:
  if 'ppr' in adv_cfg: motor_ppr = adv_norm['axis_pprs']
  elif 'k6_ppr' in adv_cfg and adv_norm['k6_ppr'] is not None: motor_ppr = tuple(normalize_motor_ppr(motor_ppr, name='motor_ppr')[:5]) + (float(adv_norm['k6_ppr']),)
  if 'use_pvt_0x26' in adv_cfg or 'use_pvt' in adv_cfg: use_pvt = adv_norm['use_pvt_0x26']
  if dt_s is None and adv_norm['dt_s'] is not None: dt_s = adv_norm['dt_s']
  shaper_mode, enable_zvd, corner_blend_mm, brush_lag_mm, compliance_ff_scale, eff_toppra, eff_merge_pvt = adv_norm['shaper_mode'], adv_norm['enable_zvd'], adv_norm['corner_blend_g2_mm'], adv_norm['pen_delay_mm'], adv_norm['compliance_comp'], adv_norm['topp_ra_45v'], adv_norm['merge_pvt']
  for k_o in opt:
   if opt[k_o] is None: opt[k_o] = adv_norm[k_o]
 eff_enable_zvd = enable_zvd
 if eff_enable_zvd is None and _resolve_shaper_mode(True, shaper_mode)[1] != 'OFF': eff_enable_zvd = True
 v_vec, a_vec, ppr_vec = normalize_motor_ppr(v_max_rps, name='v_max_rps'), normalize_motor_ppr(a_max_rps2, name='a_max_rps2'), normalize_motor_ppr(motor_ppr, name='motor_ppr')
 scales, allow_hw = step_scales(ppr_vec), bool(use_pvt)
 rates, accels = tuple(float(v) * float(p) for v, p in zip(v_vec, ppr_vec)), tuple(float(a) * float(p) for a, p in zip(a_vec, ppr_vec))
 if not allow_hw:
  rates, accels = tuple(min(r, float(STEP_LIMIT_HZ)) for r in rates), tuple(min(a, 19500.0) for a in accels)
  v_vec, a_vec = tuple(min(v, float(STEP_LIMIT_HZ) / float(p)) for v, p in zip(v_vec, ppr_vec)), tuple(min(a, 19500.0 / float(p)) for a, p in zip(a_vec, ppr_vec))
 dt_use, ppr_arg, raw_data = ((0.010 if use_pvt else 0.030) if dt_s is None else float(dt_s)), (float(ppr_vec[0]) if len(set(ppr_vec)) == 1 else ppr_vec), (path_or_raw if isinstance(path_or_raw, dict) else None)
 eff_d6_f = _parse_bounded_float(opt['pen_d6_mm'], 'pen_d6_mm', 0.0, 600.0, strict_lo=True)
 eff_pad_f = _parse_bounded_float(opt['base_pad_mm'], 'base_pad_mm', -50.0, 200.0)
 req_prof = adv_norm['dh_profile'] if (adv_norm is not None and adv_norm.get('dh_profile_explicit') and adv_norm.get('dh_profile') in _tsr_ui.DH_PROFILES) else None
 from contextlib import nullcontext
 _dh_lock, _dh_saved = getattr(_tsr_ui, 'DH_GEOMETRY_LOCK', None) or nullcontext(), None
 if req_prof is not None or eff_d6_f is not None or eff_pad_f is not None:
  with _dh_lock:
   act_base_prof, act_pad, act_d6 = _tsr_ui._ACTIVE_BASE_PROFILE, float(_tsr_ui.get_active_base_pad_mm()), float(_tsr_ui.D_MM[5])
   need_prof = req_prof is not None and req_prof != act_base_prof
   tgt_pad, tgt_d6 = (act_pad if eff_pad_f is None else eff_pad_f), ((float(_tsr_ui.DH_PROFILES[req_prof]['D_MM'][5]) if need_prof else act_d6) if eff_d6_f is None else eff_d6_f)
   if need_prof or abs(tgt_pad - act_pad) > 1e-9 or abs(tgt_d6 - act_d6) > 1e-9:
    _dh_saved = (_tsr_ui.A_MM, _tsr_ui.D_MM, _tsr_ui.ACTIVE_DH_PROFILE, act_pad, act_base_prof)
    if need_prof: _tsr_ui.set_active_dh_profile(req_prof, preserve_base_pad=(eff_pad_f is None))
    if abs(tgt_pad - float(_tsr_ui.get_active_base_pad_mm())) > 1e-9 or abs(tgt_d6 - float(_tsr_ui.D_MM[5])) > 1e-9: _tsr_ui.set_base_pad_and_d6_mm(base_pad_mm=tgt_pad, d6_mm=tgt_d6)
 try:
  info = {}
  base_points = excel_cycle(
   '' if raw_data is not None else path_or_raw, spacing_mm=d_val, dt_s=dt_use, steps_per_degree=scales, info=info,
   max_rate=rates, max_accel=accels, allow_above_hardware=allow_hw, raw_data=raw_data, enable_toppra=eff_toppra,
   enable_zvd=eff_enable_zvd, shaper_mode=shaper_mode, brush_lag_mm=brush_lag_mm, motor_ppr=ppr_arg, v_max_rps=v_vec,
   a_max_rps2=a_vec, corner_blend_mm=corner_blend_mm, compliance_ff_scale=compliance_ff_scale,
   shaper_fn1_hz=opt['shaper_fn1_hz'], shaper_zeta1=opt['shaper_zeta1'], shaper_fn2_hz=opt['shaper_fn2_hz'], shaper_zeta2=opt['shaper_zeta2'],
   notch_enable=bool(opt['notch_enable']) if opt['notch_enable'] is not None else False, notch_q=4.5 if opt['notch_q'] is None else float(opt['notch_q']),
   lqr_mode=opt['lqr_mode'], lqr_flags=0xFF if opt['lqr_flags'] is None else int(opt['lqr_flags']),
   lqr_gain_scale=1.0 if opt['lqr_gain_scale'] is None else float(opt['lqr_gain_scale']), lqr_axis_kp_scale=opt['lqr_axis_kp_scale'],
   avoid_resonance=(bool(eff_toppra) if avoid_resonance is None else bool(avoid_resonance)),
   driver_delay_ms=opt['driver_delay_ms'],
  )
  base_durations = tuple(float(x) for x in info['optimized_durations'])
  final_points, final_segments, final_durations, final_info, manual_flags = base_points, list(info.get('segments') or []), base_durations, dict(info), [False, False, False]
  if manual_timing:
   req_seq = (None, None, None) if phase_durations is None else tuple(phase_durations)
   if len(req_seq) != 3: raise ValueError(f'phase_durations phải có đúng 3 phần tử (d1, d2, d3), nhận được {len(req_seq)}')
   resolved_req = []
   for idx_p, (req_raw, auto_d) in enumerate(zip(req_seq, base_durations), 1):
    if req_raw is None or (isinstance(req_raw, str) and not req_raw.strip()): resolved_req.append(round(float(auto_d) * 100000.0) * 1e-5)
    else:
     resolved_req.append(_parse_pos_float(req_raw, f'Thời gian đoạn d{idx_p} không hợp lệ: {req_raw!r}'))
     manual_flags[idx_p - 1] = True
   if any(manual_flags) and any(abs(r - a) > 1e-6 for r, a in zip(resolved_req, base_durations)):
    retime_info = {}
    final_points, final_segments, _ = retime_phases(base_points, base_durations, tuple(resolved_req), scales, rates, accels, allow_above_hardware=allow_hw, motor_ppr=ppr_arg, pre_zvd_points=info.get('pre_zvd_points') if info.get('zvd_enabled') else None, enable_zvd=bool(info.get('zvd_enabled', False)), zvd_f_hz=float(info.get('zvd_f_hz', _TS_HARMONIC_F_NOM_HZ)), zvd_zeta=float(info.get('zvd_zeta', _TS_HARMONIC_ZETA)), dt_s=dt_use if use_pvt else None, info=retime_info, shaper_mode=info.get('shaper_mode', shaper_mode), shaper_fn2_hz=info.get('shaper_fn2_hz', opt['shaper_fn2_hz']), shaper_zeta2=info.get('shaper_zeta2', opt['shaper_zeta2']), notch_enable=bool(info.get('notch_enable', False)), notch_q=float(info.get('notch_q', 4.5)), driver_delay_ms=info.get('driver_delay_ms', opt['driver_delay_ms']))
    final_durations = tuple(float(x) for x in resolved_req)
    final_info.update(retime_info)
  if (min_tcp_z := final_info.get('min_tcp_z_mm')) is None and final_points:
   from . import trajectory_legacy as _tl_ui
   wc_chk = _tl_ui.check_trajectory_workspace_clearance(final_points)
   min_tcp_z = final_info['min_tcp_z_mm'] = wc_chk['min_tcp_z_mm']
   final_info['workspace_clearance_ok'] = wc_chk['ok']
  if (not allow_below_table) and min_tcp_z is not None and float(min_tcp_z) < -15.0: raise ValueError(f'Quỹ đạo vượt quá mặt bàn an toàn (Z_min={float(min_tcp_z):.2f} mm < -15.0 mm); kiểm tra d6/đệm đế hoặc đặt allow_below_table=True')
  if not final_segments: final_segments = list(to_segments(final_points, scales, max_rate=rates, max_accel=accels, allow_above_hardware=allow_hw))
  pvt_segments = to_pvt_segments(final_points, scales, max_rate=rates, slot_us=_TS_PVT_SLOT_US, vel_scale=1.0, adaptive_coalesce=eff_merge_pvt) if use_pvt else None
  final_info['max_safe_feed_pct'] = final_info['safe_feed_override_max_pct'] = compute_trajectory_safe_feed_override_max_pct(final_points, pulses_per_rev=ppr_vec, pvt_segments=pvt_segments)
  out_dict = {'points': final_points, 'segments': final_segments, 'pvt_segments': pvt_segments, 'durations': final_durations, 'auto_durations': base_durations, 'total_time_s': float(final_points[-1][0]) if final_points else 0.0, 'manual_timing': bool(manual_timing), 'manual_phases': tuple(manual_flags), 'v_rps': v_vec, 'a_rps2': a_vec, 'motor_ppr': ppr_vec, 'spacing_mm': float(d_val), 'info': final_info}
  if adv_norm is not None: out_dict['adv_cfg'] = adv_norm
  return out_dict
 finally:
  if _dh_saved is not None:
   with _dh_lock:
    if _dh_saved[2] != _dh_saved[4] and _tsr_ui._ACTIVE_BASE_PROFILE != _dh_saved[4]: _tsr_ui.set_active_dh_profile(_dh_saved[4], preserve_base_pad=False)
    _tsr_ui._apply_dh_geometry(_dh_saved[0], _dh_saved[1], _dh_saved[2], base_pad_mm=_dh_saved[3])
def _resolve_default_letter_dir() -> str:
 import os as _os
 if env_dir := _os.environ.get('ROBOT_LETTER_DIR', '').strip(): return env_dir
 base = _os.path.normpath(_os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..', '..', '..', '..', 'tool_ghep_ki_tu'))
 cand = _os.path.join(base, 'new')
 return cand if _os.path.isdir(cand) else _os.path.join(base, '0_full kí tự')
_GLYPH_XLSX_CACHE = {}
_TONE_MARK_FILES = {'\u0301': 'DAU_SAC', '\u0300': 'DAU_HUYEN', '\u0309': 'DAU_HOI', '\u0303': 'DAU_NGA', '\u0323': 'DAU_NANG'}
def _norm_quat_4(q):
 w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
 n = math.sqrt(w * w + x * x + y * y + z * z)
 if n <= 1e-15: return (1.0, 0.0, 0.0, 0.0)
 if abs(n - 1.0) <= 1e-12: return (w, x, y, z)
 inv = 1.0 / n
 return (w * inv, x * inv, y * inv, z * inv)
def _rpy_deg_to_quat_scalar(rx_deg: float, ry_deg: float, rz_deg: float):
 hx, hy, hz = 0.5 * math.radians(rx_deg), 0.5 * math.radians(ry_deg), 0.5 * math.radians(rz_deg)
 cx, sx, cy, sy, cz, sz = math.cos(hx), math.sin(hx), math.cos(hy), math.sin(hy), math.cos(hz), math.sin(hz)
 return _norm_quat_4((cz * cy * cx + sz * sy * sx, cz * cy * sx - sz * sy * cx, cz * sy * cx + sz * cy * sx, sz * cy * cx - cz * sy * sx))
def _rpy_deg_to_quat_batch(rpy_deg):
 """Pure-NumPy extrinsic XYZ (Rz*Ry*Rx) RPY (deg) -> sign-continuous unit quaternions (N, 4) [w,x,y,z]."""
 from . import trajectory_legacy as _tl
 return _tl._rpy_to_unit_quats(np.asarray(rpy_deg, dtype=np.float64)).copy()
def _quat_to_rpy_deg_cont_scalar(w: float, x: float, y: float, z: float, ref0: float, ref1: float, ref2: float):
 """Bernardes-Viollet (2022) exact quaternion -> extrinsic XYZ RPY (deg), continuous with ref (<=1e-13 incl. pitch=+-90 deg)."""
 w, x, y, z = _norm_quat_4((w, x, y, z))
 p1, p2, m1, m2 = w + y, z - x, w - y, z + x
 hp, hm = math.hypot(p1, p2), math.hypot(m1, m2)
 ry = 2.0 * math.atan2(hp - hm, hp + hm)
 if hp > 1e-15 and hm > 1e-15:
  hd, hs = math.atan2(p2, p1), math.atan2(m2, m1)
  rz, rx = hs + hd, hs - hd
 else:
  rz = math.radians(ref2)
  rx = (rz - 2.0 * math.atan2(p2, p1)) if hm <= 1e-15 else (2.0 * math.atan2(m2, m1) - rz)
 a0, a1, a2 = rx * 57.29577951308232, ry * 57.29577951308232, rz * 57.29577951308232
 c1 = tuple(r + (((a - r) + 180.0) % 360.0 - 180.0) for a, r in ((a0, ref0), (a1, ref1), (a2, ref2)))
 c2 = tuple(r + (((a - r) + 180.0) % 360.0 - 180.0) for a, r in ((a0 + 180.0, ref0), (180.0 - a1, ref1), (a2 + 180.0, ref2)))
 return c1 if sum((v - r) ** 2 for v, r in zip(c1, (ref0, ref1, ref2))) <= sum((v - r) ** 2 for v, r in zip(c2, (ref0, ref1, ref2))) else c2
def _quat_to_rpy_deg_cont(q, ref_rpy_deg):
 """Convert unit quaternion [w,x,y,z] -> extrinsic XYZ RPY (deg) continuous with ref_rpy_deg (Bernardes-Viollet)."""
 return np.array(_quat_to_rpy_deg_cont_scalar(float(q[0]), float(q[1]), float(q[2]), float(q[3]), float(ref_rpy_deg[0]), float(ref_rpy_deg[1]), float(ref_rpy_deg[2])), dtype=np.float64)
def _q_align_angle(q0, q1):
 w0, x0, y0, z0 = _norm_quat_4(q0)
 w1, x1, y1, z1 = _norm_quat_4(q1)
 if w0 * w1 + x0 * x1 + y0 * y1 + z0 * z1 < 0.0: w1, x1, y1, z1 = -w1, -x1, -y1, -z1
 dm = math.sqrt((w1 - w0) ** 2 + (x1 - x0) ** 2 + (y1 - y0) ** 2 + (z1 - z0) ** 2)
 dp = math.sqrt((w1 + w0) ** 2 + (x1 + x0) ** 2 + (y1 + y0) ** 2 + (z1 + z0) ** 2)
 return (w0, x0, y0, z0, w1, x1, y1, z1, 2.0 * math.atan2(dm, dp))
def _q_angle_rad(q1, q2): return 2.0 * _q_align_angle(q1, q2)[8]
def _slerp_quats_core(q0, q1, fracs):
 m = len(fracs)
 if m == 0: return []
 w0, x0, y0, z0, w1, x1, y1, z1, th = _q_align_angle(q0, q1)
 if m <= 16:
  fl = fracs.tolist() if isinstance(fracs, np.ndarray) else [float(v) for v in fracs]
  out, small = [], th < 1e-6
  inv_s = 0.0 if small else (1.0 / math.sin(th))
  for fr in fl:
   f = 0.0 if fr <= 0.0 else (1.0 if fr >= 1.0 else fr)
   c0, c1 = (1.0 - f, f) if small else (math.sin((1.0 - f) * th) * inv_s, math.sin(f * th) * inv_s)
   out.append(_norm_quat_4((c0 * w0 + c1 * w1, c0 * x0 + c1 * x1, c0 * y0 + c1 * y1, c0 * z0 + c1 * z1)))
  return out
 f_arr = np.clip(np.asarray(fracs, dtype=np.float64), 0.0, 1.0)
 c0, c1 = (1.0 - f_arr, f_arr) if th < 1e-6 else (np.sin((1.0 - f_arr) * th) / math.sin(th), np.sin(f_arr * th) / math.sin(th))
 q = np.column_stack((c0 * w0 + c1 * w1, c0 * x0 + c1 * x1, c0 * y0 + c1 * y1, c0 * z0 + c1 * z1))
 nrm = np.sqrt(np.sum(q * q, axis=1))
 q /= np.where(nrm > 1e-15, nrm, 1.0)[:, None]
 return q
def _q_slerp_one(q1, q2, t): return np.array(_slerp_quats_core(q1, q2, (float(t),))[0], dtype=np.float64)
def _slerp_rpy_pair_fast(r0_deg, r1_deg, fracs):
 """Pure-NumPy geodesic SO(3) SLERP (Bernardes-Viollet + 2*atan2) between two RPY (deg) triples with zero SciPy overhead."""
 m = len(fracs)
 if m == 0: return np.empty((0, 3), dtype=np.float64)
 r0, r1 = (float(r0_deg[0]), float(r0_deg[1]), float(r0_deg[2])), (float(r1_deg[0]), float(r1_deg[1]), float(r1_deg[2]))
 if max(abs(a - b) for a, b in zip(r0, r1)) <= 1e-12: return np.repeat(np.array([r0], dtype=np.float64), m, axis=0)
 qs = _slerp_quats_core(_rpy_deg_to_quat_scalar(*r0), _rpy_deg_to_quat_scalar(*r1), fracs)
 out, ref = np.empty((m, 3), dtype=np.float64), r0
 for k, qk in enumerate(qs if isinstance(qs, list) else qs.tolist()):
  ref = _quat_to_rpy_deg_cont_scalar(*qk, *ref)
  out[k] = ref
 return out
def preprocess_calligraphy_d2(pts, rpys, *, min_seg_mm: float = 0.05, dup_mm: float = 1e-3, corner_angle_deg: float = 25.0, max_chord_err_mm: float = 0.005, z_contact_mm: float = 0.5, z_lift_floor_mm: float = 12.0, z_lift_ceil_mm: float = 16.0, max_omega_deg_per_mm: float = 3.0, max_seg_angle_deg: float = 9.0, normalize_lift: bool = True, smooth_so3: bool = True) -> dict:
 """Bộ tiền xử lý thư pháp 4 tầng v3 (thuần NumPy, idempotent): lọc vi đoạn bảo vệ đỉnh/nét chạm, chuẩn hóa bay C0-anchored, despiker+Lipschitz SO(3) O(N), cảnh báo viết nông."""
 P, RPY = np.ascontiguousarray(pts, dtype=np.float64).copy(), np.ascontiguousarray(rpys, dtype=np.float64).copy()
 N0 = len(P)
 if P.ndim != 2 or P.shape[1] != 3 or RPY.shape != P.shape or N0 < 2: raise ValueError('pts và rpys phải có cùng shape (N>=2, 3)')
 if not (np.all(np.isfinite(P)) and np.all(np.isfinite(RPY))): raise ValueError('pts hoặc rpys chứa giá trị NaN hoặc Inf')
 micro_before = int(np.sum(np.linalg.norm(P[1:] - P[:-1], axis=1) < min_seg_mm))
 cos_corner, q_init, keep = math.cos(math.radians(corner_angle_deg)), _rpy_deg_to_quat_batch(RPY), [0]
 for k in range(1, N0 - 1):
  p_prev, p_cur, p_nxt = P[keep[-1]], P[k], P[k + 1]
  v1 = p_cur - p_prev
  d1, dori_deg = _n3(v1), math.degrees(_q_angle_rad(q_init[keep[-1]], q_init[k]))
  if d1 <= dup_mm and dori_deg <= 2.0: continue
  if d1 >= min_seg_mm or dori_deg > 2.0:
   keep.append(k)
   continue
  if float(p_cur[2]) > z_contact_mm: continue
  if float(p_prev[2]) > z_contact_mm and float(p_nxt[2]) <= z_contact_mm and len(keep) >= 2 and float(P[keep[-2], 2]) > z_contact_mm:
   keep[-1] = k
   continue
  v2 = p_nxt - p_cur
  d2, perp = _n3(v2), _perp_dist_3d(v1, p_nxt - p_prev, d1)
  if perp > max_chord_err_mm or (d1 > dup_mm and d2 > dup_mm and float(np.dot(v1, v2)) / max(d1 * d2, 1e-15) < cos_corner): keep.append(k)
 while len(keep) >= 2 and (dl_e := _n3(P[N0 - 1] - (p_last := P[keep[-1]]))) < min_seg_mm and math.degrees(_q_angle_rad(q_init[keep[-1]], q_init[N0 - 1])) <= 2.0 and (float(p_last[2]) > z_contact_mm or dl_e <= dup_mm or _perp_dist_3d(p_last - P[keep[-2]], P[N0 - 1] - P[keep[-2]], dl_e) <= max_chord_err_mm): keep.pop()
 keep.append(N0 - 1)
 P, RPY = np.ascontiguousarray(P[keep], dtype=np.float64), np.ascontiguousarray(RPY[keep], dtype=np.float64)
 N, lifted_runs = len(P), 0
 if normalize_lift and z_lift_floor_mm > z_contact_mm + 1e-06:
  air, idx = P[:, 2] > z_contact_mm, 0
  while idx < N:
   if not air[idx]:
    idx += 1
    continue
   r0 = idx
   while idx < N and air[idx]: idx += 1
   z_seg, z_pk = P[r0:idx, 2], float(np.max(P[r0:idx, 2]))
   if z_pk > z_contact_mm + 1e-09:
    if z_pk < z_lift_floor_mm - 1e-09: P[r0:idx, 2], lifted_runs = z_contact_mm + (z_seg - z_contact_mm) * ((z_lift_floor_mm - z_contact_mm) / (z_pk - z_contact_mm)), lifted_runs + 1
    elif z_lift_ceil_mm >= z_lift_floor_mm and z_pk > z_lift_ceil_mm + 1e-09 and bool(np.any(hi_m := z_seg > z_lift_floor_mm)):
     z_new = z_seg.copy()
     z_new[hi_m] = z_lift_floor_mm + (z_seg[hi_m] - z_lift_floor_mm) * ((z_lift_ceil_mm - z_lift_floor_mm) / (z_pk - z_lift_floor_mm))
     P[r0:idx, 2], lifted_runs = z_new, lifted_runs + 1
 ds = np.linalg.norm(P[1:] - P[:-1], axis=1)
 micro_after, despiked_cnt, max_ori_shift_deg = int(np.sum(ds < min_seg_mm)), 0, 0.0
 if smooth_so3 and N >= 3:
  q = _rpy_deg_to_quat_batch(RPY)
  q_orig, modified = q.copy(), np.zeros(N, dtype=bool)
  for k in range(1, N - 1):
   q_mid = _q_slerp_one(q[k - 1], q[k + 1], float(ds[k - 1] / max(float(ds[k - 1] + ds[k]), 1e-12)))
   if math.degrees(_q_angle_rad(q[k], q_mid)) > max(8.0, 2.0 * math.degrees(_q_angle_rad(q[k - 1], q[k + 1]))): q[k], modified[k], despiked_cnt = q_mid, True, despiked_cnt + 1
  omega_rad, seg_max_rad = math.radians(max_omega_deg_per_mm), math.radians(max_seg_angle_deg)
  th_lim = np.where((P[:-1, 2] <= z_contact_mm) | (P[1:, 2] <= z_contact_mm), np.minimum(omega_rad * ds, seg_max_rad), omega_rad * ds)
  dth_seg = 2.0 * np.arccos(np.clip(np.abs(np.sum(q[:-1] * q[1:], axis=1)), 0.0, 1.0))
  th_lim = np.where((ds <= dup_mm) | ((ds <= max(2.0 * min_seg_mm, 0.1)) & (dth_seg > math.radians(2.0))), np.maximum(seg_max_rad, dth_seg), th_lim)
  _step_lim = lambda qa, qb, lim: _q_slerp_one(qa, qb, lim / th) if (th := _q_angle_rad(qa, qb)) > lim else qb
  for _ in range(4):
   if not bool(np.any(2.0 * np.arccos(np.clip(np.abs(np.sum(q[:-1] * q[1:], axis=1)), 0.0, 1.0)) > th_lim + 1e-06)): break
   qF, qB = q.copy(), q.copy()
   for i in range(N - 1): qF[i + 1] = _step_lim(qF[i], q[i + 1], float(th_lim[i]))
   for i in range(N - 2, -1, -1): qB[i] = _step_lim(qB[i + 1], q[i], float(th_lim[i]))
   for k in range(1, N - 1):
    if _q_angle_rad(q_m := _q_slerp_one(qF[k], qB[k], 0.5), q[k]) > 1e-09: q[k], modified[k] = q_m, True
  if bool(np.any(modified)):
   pol_mask = modified.copy()
   pol_mask[1:] |= modified[:-1]
   pol_mask[:-1] |= modified[1:]
   pol_mask[0] = pol_mask[-1] = False
   for _ in range(2):
    q_next = q.copy()
    for k in np.flatnonzero(pol_mask):
     q_cand = _q_slerp_one(q[k], _q_slerp_one(q[k - 1], q[k + 1], float(ds[k - 1] / max(float(ds[k - 1] + ds[k]), 1e-12))), 0.35)
     if _q_angle_rad(q[k - 1], q_cand) <= float(th_lim[k - 1]) + 1e-06 and _q_angle_rad(q_cand, q[k + 1]) <= float(th_lim[k]) + 1e-06: q_next[k], modified[k] = q_cand, True
    q = q_next
   for k in range(N):
    if modified[k] and (sh_deg := math.degrees(_q_angle_rad(q[k], q_orig[k]))) > 1e-05: max_ori_shift_deg, RPY[k] = max(max_ori_shift_deg, sh_deg), _quat_to_rpy_deg_cont(q[k], RPY[k - 1] if k > 0 else RPY[k])
 z_min_w = float(np.min(P[:, 2]))
 warnings = [f'SHALLOW_WRITE_DEPTH: Z_min={z_min_w:.2f} mm > -6.5 mm'] if z_min_w > -6.5 else []
 return {'P': P, 'RPY': RPY, 'report': {'n_in': N0, 'n_out': N, 'micro_before': micro_before, 'micro_after': micro_after, 'lifted_runs': lifted_runs, 'despiked': despiked_cnt, 'max_ori_shift_deg': max_ori_shift_deg, 'z_min_mm': z_min_w, 'warnings': warnings}, 'warnings': warnings}
def _clone_glyph_entry(ent: dict) -> dict:
 return {'P': ent['P'].copy(), 'RPY': ent['RPY'].copy(), 'cx': ent['cx'], 'cy': ent['cy'], 'h': ent['h'], 'w': ent['w'], 'warnings': list(ent['warnings'])}
def _load_glyph_xlsx(xlsx_path: str, *, is_diacritic: bool = False) -> dict:
 """Lazy-load a calligraphy glyph .xlsx (stdlib zipfile+XML, 0 openpyxl), strip duplicate micro-segments (<=1e-3 mm) & audit diacritic scale."""
 import os as _os
 from . import trajectory_legacy as _tl
 abs_p = _os.path.abspath(xlsx_path)
 st = _os.stat(abs_p)
 ck = (abs_p, st.st_mtime_ns, st.st_size, bool(is_diacritic))
 if ck in _GLYPH_XLSX_CACHE: return _clone_glyph_entry(_GLYPH_XLSX_CACHE[ck])
 pts_l, rpy_l = [], []
 try: rows_iter = _tl._read_xlsx_sheets_fast(abs_p, active_only=True, with_row_num=True)[0][1]
 except Exception as exc: raise ValueError(f'Không đọc được file ký tự .xlsx: {abs_p} ({exc})') from exc
 for r_num, row in rows_iter:
  if not row or len(row) < 3 or row[0] is None: continue
  if any(isinstance(c, bool) for c in row[:6]): continue
  try: vals = (float(row[0]), float(row[1]), float(row[2]), float(row[3]) if len(row) > 3 and row[3] is not None else 180.0, float(row[4]) if len(row) > 4 and row[4] is not None else 0.0, float(row[5]) if len(row) > 5 and row[5] is not None else 0.0)
  except (TypeError, ValueError): continue
  if all(math.isfinite(v) for v in vals):
   pts_l.append(vals[:3])
   rpy_l.append(vals[3:])
 if len(pts_l) < 2: raise ValueError(f'File ký tự không đủ tọa độ hợp lệ: {abs_p}')
 pts, rpys = np.asarray(pts_l, dtype=np.float64), np.asarray(rpy_l, dtype=np.float64)
 if len(pts) >= 3:
  k_dedup, _ = _tl._dedup_pose_rows(pts, rpys, pos_tol=1e-03, ori_tol=2.0, ori_mode='rpy_deg', keep_last=True, _np=np)
  if k_dedup is not None: pts, rpys = np.ascontiguousarray(pts[k_dedup], dtype=np.float64), np.ascontiguousarray(rpys[k_dedup], dtype=np.float64)
 _bbox_xy = lambda arr, m: (float(np.min(arr[m, 0])), float(np.max(arr[m, 0])), float(np.min(arr[m, 1])), float(np.max(arr[m, 1])))
 w_mask = pts[:, 2] <= 0.5
 if not bool(np.any(w_mask)): w_mask = pts[:, 2] <= (float(np.min(pts[:, 2])) + 2.0)
 wx0, wx1, wy0, wy1 = _bbox_xy(pts, w_mask)
 if is_diacritic and len(w_idx := np.flatnonzero(w_mask)) >= 2: pts, rpys = pts[int(w_idx[0]):int(w_idx[-1]) + 1], rpys[int(w_idx[0]):int(w_idx[-1]) + 1]
 pad = 10.0 if is_diacritic else 25.0
 keep = ~((pts[:, 2] > 10.0) & ((pts[:, 0] < wx0 - pad) | (pts[:, 0] > wx1 + pad) | (pts[:, 1] < wy0 - pad) | (pts[:, 1] > wy1 + pad)))
 if int(np.sum(keep)) >= 2: pts, rpys = pts[keep], rpys[keep]
 wm2 = m if bool(np.any(m := pts[:, 2] <= 0.5)) else np.ones(len(pts), dtype=bool)
 wx0, wx1, wy0, wy1 = _bbox_xy(pts, wm2)
 h_val, w_val, z_min_g, glyph_warnings = max(1e-3, wx1 - wx0), max(1e-3, wy1 - wy0), float(np.min(pts[:, 2])), []
 if is_diacritic and (h_val > 91.5 or w_val > 97.6): glyph_warnings.append(f'DIACRITIC_OVERSIZE: {_os.path.basename(abs_p)} bbox={h_val:.1f}x{w_val:.1f} mm')
 if (not is_diacritic) and z_min_g > -6.5: glyph_warnings.append(f'SHALLOW_WRITE_DEPTH: {_os.path.basename(abs_p)} Z_min={z_min_g:.2f} mm')
 pts.setflags(write=False)
 rpys.setflags(write=False)
 entry = {'P': pts, 'RPY': rpys, 'cx': 0.5 * (wx0 + wx1), 'cy': 0.5 * (wy0 + wy1), 'h': h_val, 'w': w_val, 'warnings': tuple(glyph_warnings)}
 if len(_GLYPH_XLSX_CACHE) >= 48: _GLYPH_XLSX_CACHE.clear()
 _GLYPH_XLSX_CACHE[ck] = entry
 return _clone_glyph_entry(entry)
_MAX_COMPOSED_BASE_CHARS = 40
_MAX_COMPOSED_GLYPHS, _COMPOSE_R_MAX_MM, _COMPOSE_X_MIN_MM, _COMPOSE_AUTO_SCALE_MIN, _COMPOSE_AUTO_SCALE_MAX = (48, 565.0, 220.0, 0.45, 1.0)
_VIET_LETTER_MODS = frozenset(('\u0302', '\u0306', '\u031b'))
_VIET_WORD_SEPS = frozenset('-–—/,.;:')
def _normalize_viet_nfc(text_s: str, _ud) -> str:
 """Chuẩn hóa tổ hợp NFD phi chính tắc tiếng Việt (dấu thanh trước mũ/trăng/móc, D+\\u0335→Đ) trước NFC."""
 nfd, out, i, n = _ud.normalize('NFD', text_s), [], 0, 0
 n = len(nfd)
 while i < n:
  base = nfd[i]
  i += 1
  if _ud.combining(base) > 0:
   out.append(base)
   continue
  j = i
  while j < n and _ud.combining(nfd[j]) > 0: j += 1
  marks, i = list(nfd[i:j]), j
  if base in ('D', 'd') and '\u0335' in marks:
   base = 'Đ' if base == 'D' else 'đ'
   marks.remove('\u0335')
  if len(marks) > 1: marks.sort(key=lambda m: 0 if m in _VIET_LETTER_MODS else (1 if m in _TONE_MARK_FILES else 2))
  out.append(base)
  if marks: out.extend(marks)
 return _ud.normalize('NFC', ''.join(out))
def _count_2d_ink_crossings(char_groups) -> int:
 """Đếm số cặp chữ khác nhau có giao cắt nét mực 2D thật (Z <= 0.5 mm, tiền lọc AABB)."""
 segs_l, boxes = [], []
 for arrs in char_groups:
  s_pts = [np.column_stack((pa[:-1, :2][m], pa[1:, :2][m])) for pa in arrs if len(pa) >= 2 and bool(np.any(m := (pa[:-1, 2] <= 0.5) & (pa[1:, 2] <= 0.5)))]
  if not s_pts:
   segs_l.append(None)
   boxes.append(None)
   continue
  s_arr = np.vstack(s_pts)
  segs_l.append(s_arr)
  boxes.append((float(min(s_arr[:, 0].min(), s_arr[:, 2].min())), float(max(s_arr[:, 0].max(), s_arr[:, 2].max())), float(min(s_arr[:, 1].min(), s_arr[:, 3].min())), float(max(s_arr[:, 1].max(), s_arr[:, 3].max()))))
 cnt, m = 0, len(segs_l)
 for i in range(m):
  if (si := segs_l[i]) is None: continue
  ax0, ax1, ay0, ay1 = boxes[i]
  for j in range(i + 1, m):
   if (sj := segs_l[j]) is None: continue
   bx0, bx1, by0, by1 = boxes[j]
   if ax1 < bx0 or bx1 < ax0 or ay1 < by0 or by1 < ay0: continue
   a1, a2, b1, b2 = si[:, None, :2], si[:, None, 2:], sj[None, :, :2], sj[None, :, 2:]
   da, db = a2 - a1, b2 - b1
   d1, d2 = da[..., 0] * (b1[..., 1] - a1[..., 1]) - da[..., 1] * (b1[..., 0] - a1[..., 0]), da[..., 0] * (b2[..., 1] - a1[..., 1]) - da[..., 1] * (b2[..., 0] - a1[..., 0])
   d3, d4 = db[..., 0] * (a1[..., 1] - b1[..., 1]) - db[..., 1] * (a1[..., 0] - b1[..., 0]), db[..., 0] * (a2[..., 1] - b1[..., 1]) - db[..., 1] * (a2[..., 0] - b1[..., 0])
   if bool(np.any(((d1 * d2) < 0.0) & ((d3 * d4) < 0.0))): cnt += 1
 return cnt
def compose_vietnamese_text_trajectory(text, *, letter_dir=None, spacing_mm=56.0, line_spacing_mm=78.0, scale=0.85, z_lift_mm=16.0, x_center_mm=400.0, y_center_mm=0.0, max_chars_per_line=6, preprocess_calligraphy: bool = True) -> dict:
 """Ghép nhanh chuỗi tiếng Việt có dấu thành quỹ đạo D2 (P, RPY) chuẩn RealtimeGonApp & validate_excel_trajectory."""
 import os as _os, unicodedata as _ud
 if text is None or not str(text).strip(): raise ValueError('Văn bản ghép chữ không được để trống')
 sc, sp_mm, lsp_mm, z_lift, xc, yc = (float(scale), float(spacing_mm), float(line_spacing_mm), float(z_lift_mm), float(x_center_mm), float(y_center_mm))
 if not all(math.isfinite(v) for v in (sc, sp_mm, lsp_mm, z_lift, xc, yc)) or sc <= 0.0 or sp_mm <= 0.0 or lsp_mm <= 0.0 or z_lift <= 1.0: raise ValueError('Thông số ghép chữ phải hữu hạn, dương và z_lift_mm > 1.0 mm')
 max_cpl = 0
 if max_chars_per_line is not None:
  try:
   if isinstance(max_chars_per_line, bool) or (isinstance(max_chars_per_line, float) and not math.isfinite(max_chars_per_line)): raise ValueError
   max_cpl = int(max_chars_per_line)
   if max_cpl < 0: raise ValueError
  except (TypeError, ValueError, OverflowError) as _exc: raise ValueError(f'max_chars_per_line phải >= 0 hoặc None, nhận {max_chars_per_line!r}') from _exc
 l_dir = _resolve_default_letter_dir() if letter_dir is None else _os.fspath(letter_dir)
 if not _os.path.isdir(l_dir): raise ValueError(f'Không tìm thấy thư mục chữ mẫu: {l_dir}')
 avail = {_ud.normalize('NFC', fn[:-5]).upper(): _os.path.join(l_dir, fn) for fn in _os.listdir(l_dir) if fn.lower().endswith('.xlsx') and not fn.startswith('~$')}
 missing_chars, raw_word_lines = [], []
 for raw_ln in _normalize_viet_nfc(str(text), _ud).replace('\r\n', '\n').replace('\r', '\n').split('\n'):
  words, cur_word = [], []
  for ch in raw_ln:
   if ch.isspace():
    if cur_word:
     words.append(cur_word)
     cur_word = []
    continue
   up = _ud.normalize('NFC', ch.upper())
   if up == 'Đ': base_ch, tone_name = 'Đ', None
   else:
    nfd = _ud.normalize('NFD', up)
    tone_name = next((_TONE_MARK_FILES[cp] for cp in nfd if cp in _TONE_MARK_FILES), None)
    base_ch = _ud.normalize('NFC', ''.join(cp for cp in nfd if cp not in _TONE_MARK_FILES))
   if (b_path := avail.get(base_ch)) is None:
    missing_chars.append(ch)
    if ch in _VIET_WORD_SEPS and cur_word:
     words.append(cur_word)
     cur_word = []
    continue
   t_path = avail.get(tone_name) if tone_name is not None else None
   if tone_name is not None and t_path is None:
    missing_chars.append(tone_name)
    tone_name = None
   cur_word.append((base_ch, b_path, tone_name, t_path))
  if cur_word: words.append(cur_word)
  if words: raw_word_lines.append(words)
 if not raw_word_lines: raise ValueError(f'Không tìm thấy ký tự mẫu nào cho chuỗi {text!r} (thiếu: {missing_chars})')
 def _wrap_word_lines(cpl_lim: int):
  wrapped = []
  for words in raw_word_lines:
   if cpl_lim <= 0 or sum(len(w) for w in words) + max(0, len(words) - 1) <= cpl_lim:
    wrapped.append([t for wi, w in enumerate(words) for t in (([None] if wi > 0 else []) + w)])
    continue
   cur_ln = []
   for w in words:
    if cur_ln and len(cur_ln) + 1 + len(w) <= cpl_lim: cur_ln.extend([None, *w])
    else:
     if cur_ln:
      wrapped.append(cur_ln)
      cur_ln = []
     for k0 in range(0, len(w), cpl_lim):
      if k0 + cpl_lim < len(w): wrapped.append(w[k0:k0 + cpl_lim])
      else: cur_ln = list(w[k0:k0 + cpl_lim])
   if cur_ln: wrapped.append(cur_ln)
  return wrapped
 base_chars = sum(len(w) for words in raw_word_lines for w in words)
 total_glyphs = sum(1 + (tok[2] is not None) for words in raw_word_lines for w in words for tok in w)
 if base_chars > _MAX_COMPOSED_BASE_CHARS or total_glyphs > _MAX_COMPOSED_GLYPHS:
  raise ValueError(f'Chuỗi ghép chữ quá dài ({base_chars} ký tự gốc / {total_glyphs} glyph > tối đa {_MAX_COMPOSED_BASE_CHARS} ký tự gốc / {_MAX_COMPOSED_GLYPHS} glyph); hãy rút ngắn văn bản hoặc chia thành nhiều lượt viết để đảm bảo trong tầm với và giới hạn lập lịch quỹ đạo')
 glyph_base_cache, glyph_tone_cache, glyph_warnings = {}, {}, []
 for tok in (t for words in raw_word_lines for w in words for t in w):
  for path_k, cache_d, is_dia in ((tok[1], glyph_base_cache, False), (tok[3], glyph_tone_cache, True)):
   if path_k is not None and path_k not in cache_d:
    cache_d[path_k] = ge = _load_glyph_xlsx(path_k, is_diacritic=is_dia)
    glyph_warnings.extend(ge.get('warnings', ()))
 gap_y, gap_x = max(10.0, 10.0 * (sp_mm / 56.0)), max(14.0, 14.0 * (lsp_mm / 78.0))
 space_w = max(gap_y, 36.0 * (sp_mm / 56.0))
 def _tone_scale(gd, tn, s_mul=1.0): return min((10.5 * s_mul) / gd['h'], (12.0 * s_mul) / gd['w']) if tn == 'DAU_NANG' else min((15.0 * s_mul) / gd['h'], (26.0 * s_mul) / gd['w'])
 def _fit_lines(lines_cand):
  line_y_offs, line_tops, line_bots = [], [], []
  for ln in lines_cand:
   lt_m = lb_m = cur_y = 0.0
   pos_u, prev_ch = [], False
   for tok in ln:
    if tok is None:
     if prev_ch: cur_y, prev_ch = cur_y + space_w, False
     pos_u.append(None)
    else:
     gb = glyph_base_cache[tok[1]]
     w_u, top_u, bot_u = gb['w'], 0.5 * gb['h'], 0.5 * gb['h']
     if tok[3] is not None:
      gd = glyph_tone_cache[tok[3]]
      dsc_u = _tone_scale(gd, tok[2])
      w_u = max(w_u, gd['w'] * dsc_u)
      if tok[2] == 'DAU_NANG': bot_u += 4.0 + gd['h'] * dsc_u
      else: top_u += 4.0 + gd['h'] * dsc_u
     lt_m, lb_m, cur_y = max(lt_m, top_u), max(lb_m, bot_u), cur_y + (gap_y if prev_ch else 0.0)
     pos_u.append(cur_y + 0.5 * w_u)
     cur_y, prev_ch = cur_y + w_u, True
   line_y_offs.append([None if y is None else (0.5 * cur_y - y) for y in pos_u])
   line_tops.append(lt_m)
   line_bots.append(lb_m)
  x_rel = [0.0]
  for li in range(1, len(lines_cand)): x_rel.append(x_rel[-1] - (line_bots[li - 1] + gap_x + line_tops[li]))
  x_shift = -0.5 * ((x_rel[0] + line_tops[0]) + (x_rel[-1] - line_bots[-1]))
  def _place_g(gd, tx, ty, sc_g):
   gp = gd['P'].copy()
   gp[:, 0], gp[:, 1], gp[:, 2] = tx + (gp[:, 0] - gd['cx']) * sc_g, ty + (gp[:, 1] - gd['cy']) * sc_g, np.minimum(gp[:, 2], z_lift)
   return gp, gd['RPY'].copy()
  def _layout_at(cur_sc):
   letters_u, blks, char_groups = [], [], []
   for li, ln in enumerate(lines_cand):
    x_line = xc + (x_rel[li] + x_shift) * cur_sc
    for ci, tok in enumerate(ln):
     if tok is None: continue
     base_ch, b_path, tone_name, t_path = tok
     bp, br = _place_g(glyph_base_cache[b_path], x_line, yc + line_y_offs[li][ci] * cur_sc, cur_sc)
     blks.append((bp, br))
     letters_u.append(base_ch)
     grp = [bp]
     if t_path is not None:
      gd, bw = glyph_tone_cache[t_path], m if bool(np.any(m := bp[:, 2] <= 0.5)) else np.ones(len(bp), dtype=bool)
      bx0, bx1, by_mid = float(np.min(bp[bw, 0])), float(np.max(bp[bw, 0])), 0.5 * (float(np.min(bp[bw, 1])) + float(np.max(bp[bw, 1])))
      dsc = _tone_scale(gd, tone_name, cur_sc)
      dx_tgt = (bx0 - 4.0 * cur_sc - 0.5 * gd['h'] * dsc) if tone_name == 'DAU_NANG' else (bx1 + 4.0 * cur_sc + 0.5 * gd['h'] * dsc)
      dp, dr = _place_g(gd, dx_tgt, by_mid, dsc)
      blks.append((dp, dr))
      letters_u.append(tone_name)
      grp.append(dp)
     char_groups.append(grp)
   all_p = np.vstack([b[0] for b in blks])
   return blks, letters_u, float(np.max(np.hypot(all_p[:, 0], all_p[:, 1]))), float(np.min(all_p[:, 0])), char_groups
  _ws_ok = lambda pk: pk[2] <= _COMPOSE_R_MAX_MM and pk[3] >= _COMPOSE_X_MIN_MM
  cur_eff, pack = sc, _layout_at(sc)
  if not _ws_ok(pack) and (hi_sc := min(cur_eff, _COMPOSE_AUTO_SCALE_MAX)) >= _COMPOSE_AUTO_SCALE_MIN:
   blk_hi = _layout_at(hi_sc) if hi_sc < cur_eff else pack
   if _ws_ok(blk_hi): cur_eff, pack = hi_sc, blk_hi
   elif _ws_ok(blk_lo := _layout_at(_COMPOSE_AUTO_SCALE_MIN)):
    lo_sc, best_sc, best_pack = _COMPOSE_AUTO_SCALE_MIN, _COMPOSE_AUTO_SCALE_MIN, blk_lo
    for _ in range(10):
     mid_sc = 0.5 * (lo_sc + hi_sc)
     if _ws_ok(cand := _layout_at(mid_sc)): best_sc, best_pack, lo_sc = mid_sc, cand, mid_sc
     else: hi_sc = mid_sc
    cur_eff, pack = best_sc, best_pack
  cross_2d = _count_2d_ink_crossings(pack[4])
  return (_ws_ok(pack) and cross_2d == 0), cur_eff, pack[0], pack[1], pack[2], pack[3], cross_2d
 best_fit = _fit_lines(_wrap_word_lines(max_cpl))
 if max_cpl == 6 and ((not best_fit[0]) or best_fit[1] < 0.55):
  for cand_cpl in (8, 10, 12):
   cand_fit = _fit_lines(_wrap_word_lines(cand_cpl))
   if cand_fit[0] and ((not best_fit[0]) or cand_fit[1] > best_fit[1] + 1e-6 or (abs(cand_fit[1] - best_fit[1]) <= 1e-6 and cand_fit[4] < best_fit[4])): best_fit = cand_fit
 _, eff_sc, blocks, letters_used, r_max, x_min, ink_crossings_2d = best_fit
 if r_max > _COMPOSE_R_MAX_MM or x_min < _COMPOSE_X_MIN_MM: raise ValueError(f'Quỹ đạo ghép chữ vượt vùng làm việc an toàn 6-DOF (r_max={r_max:.1f} mm > {_COMPOSE_R_MAX_MM:.1f} mm hoặc x_min={x_min:.1f} mm < {_COMPOSE_X_MIN_MM:.1f} mm, scale={eff_sc:.2f}); hãy giảm số ký tự/dòng hoặc điều chỉnh scale/tâm vùng viết')
 if ink_crossings_2d > 0: raise ValueError(f'Phát hiện {ink_crossings_2d} giao cắt nét mực 2D giữa các chữ mẫu; hãy tăng spacing_mm hoặc line_spacing_mm')
 out_p, out_r = [], []
 def _add(pt_xyz, pt_rpy):
  if out_p and all(abs(out_p[-1][k] - pt_xyz[k]) <= 1e-06 and abs(out_r[-1][k] - pt_rpy[k]) <= 1e-06 for k in range(3)): return
  out_p.append([float(pt_xyz[0]), float(pt_xyz[1]), float(pt_xyz[2])])
  out_r.append([float(pt_rpy[0]), float(pt_rpy[1]), float(pt_rpy[2])])
 p_f, r_f = blocks[0][0][0], blocks[0][1][0]
 if float(p_f[2]) < z_lift - 1.0: _add((p_f[0], p_f[1], z_lift), r_f)
 _trans_fracs = (0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0)
 for bi, (gp, gr) in enumerate(blocks):
  if bi > 0:
   p0, r0, p1, r1 = out_p[-1], out_r[-1], gp[0], gr[0]
   for fr, r_i in zip(_trans_fracs, _slerp_rpy_pair_fast(r0, r1, _trans_fracs)): _add((p0[0] + fr * (float(p1[0]) - p0[0]), p0[1] + fr * (float(p1[1]) - p0[1]), z_lift), r_i)
  for px, pr in zip(gp, gr): _add(px, pr)
 if out_p[-1][2] < z_lift - 1.0: _add((out_p[-1][0], out_p[-1][1], z_lift), out_r[-1])
 p_arr, rpy_arr, prep_report = np.asarray(out_p, dtype=np.float64), np.asarray(out_r, dtype=np.float64), None
 if len(p_arr) < 2: raise ValueError('Quỹ đạo ghép chữ cần ít nhất 2 điểm hợp lệ')
 if preprocess_calligraphy:
  _pp_res = preprocess_calligraphy_d2(p_arr, rpy_arr, z_lift_floor_mm=min(12.0, z_lift), z_lift_ceil_mm=max(12.0, z_lift))
  p_arr, rpy_arr, prep_report = _pp_res['P'], _pp_res['RPY'], _pp_res['report']
  glyph_warnings.extend(w for w in _pp_res['warnings'] if w not in glyph_warnings)
 r_max_final, x_min_final = float(np.max(np.hypot(p_arr[:, 0], p_arr[:, 1]))), float(np.min(p_arr[:, 0]))
 if r_max_final > _COMPOSE_R_MAX_MM or x_min_final < _COMPOSE_X_MIN_MM: raise ValueError(f'Quỹ đạo ghép chữ vượt vùng làm việc an toàn 6-DOF (r_max={r_max_final:.1f} mm, x_min={x_min_final:.1f} mm); hãy giảm scale hoặc số ký tự/dòng')
 return {'worksheet': 'QUY_DAO', 'xyz_columns': ('x (mm)', 'y (mm)', 'z (mm)'), 'P': p_arr, 'RPY': rpy_arr, 'input_P': p_arr, 'input_RPY': rpy_arr, 'input_rows': list(range(2, 2 + len(p_arr))), 'removed_duplicate_rows': [], 'composed_text': str(text), 'letters_used': letters_used, 'missing_chars': missing_chars, 'effective_scale': float(eff_sc), 'ink_crossings_2d': int(ink_crossings_2d), 'warnings': glyph_warnings, 'preprocess_report': prep_report}
_LEGACY_TRAJ_EXPORTS = frozenset((
 '_repair_quantized_axis_dp', '_unwrap_rpy_cols', '_smooth_boxcar_c3_ends', '_vertex_preserving_subdivide_d2',
 '_NotAKnotCubicSpline', '_clamped_cs_1d', '_build_phase_plane_blended_d1',
 '_XlsxFallback', '_xlsx_col_idx', '_XLSX_DATE_BUILTIN_IDS', '_xlsx_is_date_fmt', '_xlsx_text_no_rph', '_read_xlsx_sheets_fast', '_read_excel_d2_fast',
 'compute_gravity_torque_nm_batch', 'compute_openloop_harmonic_deflection_deg', 'apply_openloop_torsional_compliance_ff',
 'nema23_torque_avail_45v', 'apply_brush_lag_compensation',
 '_zv_pair', '_CACHE_EI_IMPULSES', '_compute_ei_impulses', '_apply_causal_taps', '_ei_box_k', '_shaper_tail_len', 'apply_unified_zvd_shaper', 'apply_ei_shaper',
 '_seg_cyl_min_r2', 'check_trajectory_workspace_clearance', '_M_DIAG_FIT_CACHE', '_eval_m_diag_batch_kgm2',
))
def __getattr__(name):
 if name in _LEGACY_TRAJ_EXPORTS:
  from . import trajectory_legacy as _tl
  val = getattr(_tl, name)
  globals()[name] = val
  return val
 raise AttributeError(f'module {__name__!r} has no attribute {name!r}')
