# v508
"""6-DOF analytical 8-branch IK, singularity-safe continuous Viterbi & batch solver."""
import itertools
import math
from .thong_so_robot import A_MM, D_MM, Q_MIN_DO, Q_MAX_DO, Q_HOME_RAD as _TS_Q_HOME_RAD, make_lazy_np, lru_put
np = make_lazy_np(globals())
A = A_MM
D = D_MM
_RAD_LIMITS_READY = False
def _get_rad_limits():
 global _RAD_LIMITS_READY, Q_MIN, Q_MAX, _Q_HOME_RAD_ARR
 if not _RAD_LIMITS_READY:
  Q_MIN = np.radians(Q_MIN_DO)
  Q_MAX = np.radians(Q_MAX_DO)
  _Q_HOME_RAD_ARR = np.asarray(_TS_Q_HOME_RAD, dtype=np.float64)
  _Q_HOME_RAD_ARR.setflags(write=False)
  _RAD_LIMITS_READY = True
 return Q_MIN, Q_MAX, _Q_HOME_RAD_ARR
_STD_LIMITS_FAST = (
 all(-180.0 < float(Q_MIN_DO[j]) < float(Q_MAX_DO[j]) < 180.0 for j in (0, 1, 2))
 and float(Q_MIN_DO[3]) == -180.0 and float(Q_MAX_DO[3]) == 180.0
 and 0.0 < float(Q_MAX_DO[4]) < 180.0 and float(Q_MIN_DO[4]) == -float(Q_MAX_DO[4])
 and float(Q_MIN_DO[5]) == -360.0 and float(Q_MAX_DO[5]) == 360.0
)
def _sync_dh_geom(a_mm, d_mm):
 global A_MM, D_MM, A, D, E_VAI, _ABS_E_VAI, _E_VAI_SQ, L3, _A2_L3_SUM, _DENOM_2A2L3, _INV_2A2L3, PHI
 from . import thong_so_robot as _ts
 A_MM = A = a_mm
 D_MM = D = d_mm
 E_VAI, L3, _A2_L3_SUM, _DENOM_2A2L3, _INV_2A2L3, PHI = (
  _ts.E_SHOULDER_MM, _ts.L_FOREARM_MM, _ts.A2_SQ_PLUS_L3_SQ_MM2,
  _ts.DENOM_2A2L3_MM2, _ts.INV_2A2L3_MM2, _ts.PHI_ELBOW_RAD,
 )
 _ABS_E_VAI, _E_VAI_SQ = abs(E_VAI), E_VAI * E_VAI


_sync_dh_geom(A_MM, D_MM)
TWO_PI = 2.0 * math.pi
_INV_TWO_PI = 1.0 / TWO_PI
_SING_S5_EPS = 1e-11
def wrap(x, _isfinite=math.isfinite, _floor=math.floor, _pi=math.pi, _two_pi=TWO_PI, _inv_two_pi=_INV_TWO_PI):
 """Function wrap: 6-DOF real-robot kinemati"""
 if not _isfinite(x):
  return 0.0
 if -_pi < x <= _pi:
  return x
 y = x - _two_pi * _floor((x + _pi) * _inv_two_pi)
 return y + _two_pi if y <= -_pi else y
def rpy_sang_R(rx, ry, rz, _cos=math.cos, _sin=math.sin):
 """(rx, ry, rz) rad -> (3, 3) SO(3) rotation matrix R = Rz(rz) Ry(ry) Rx(rx)."""
 _array, _f64 = (np.array, np.float64)
 cx, sx = (_cos(rx), _sin(rx))
 cy, sy = (_cos(ry), _sin(ry))
 cz, sz = (_cos(rz), _sin(rz))
 cz_sy = cz * sy
 sz_sy = sz * sy
 return _array([[cz * cy, cz_sy * sx - sz * cx, cz_sy * cx + sz * sx], [sz * cy, sz_sy * sx + cz * cx, sz_sy * cx - cz * sx], [-sy, cy * sx, cy * cx]], dtype=_f64)
def compute_wrist_singularity_metrics(q_rad_or_deg, *, in_degrees=False):
 """Lightweight wrist singularity & conditioning diagnostics without slowing hot IK paths."""
 _asarray, _f64, _radians, _abs, _sin, _min = (np.asarray, np.float64, np.radians, np.abs, np.sin, np.min)
 q_arr = q_rad_or_deg if isinstance(q_rad_or_deg, np.ndarray) and q_rad_or_deg.dtype == _f64 else _asarray(q_rad_or_deg, dtype=_f64)
 if in_degrees:
  q_arr = _radians(q_arr)
 if q_arr.ndim == 1:
  if q_arr.shape[0] != 6:
   raise ValueError(f'Mảng 1D góc khớp phải có đúng 6 phần tử, nhận {q_arr.shape}')
  q_arr = q_arr[None, :]
 elif q_arr.ndim != 2 or q_arr.shape[1] not in (6, 7):
  raise ValueError(f'Mảng góc khớp phải có shape (N, 6) hoặc (N, 7), nhận {q_arr.shape}')
 if len(q_arr) == 0:
  return {'min_abs_sin_q5': 1.0, 'near_wrist_singularity': False, 'abs_sin_q5_profile': _asarray([], dtype=_f64)}
 q5_col = q_arr[:, 4] if q_arr.shape[1] == 6 else q_arr[:, 5]
 abs_sin_q5 = _abs(_sin(q5_col))
 min_val = float(_min(abs_sin_q5)) if len(abs_sin_q5) else 1.0
 return {'min_abs_sin_q5': min_val, 'near_wrist_singularity': bool(min_val < 0.08715574274765817), 'abs_sin_q5_profile': abs_sin_q5}
def rpy_sang_R_nhieu(rpy_rad):
 _asarray, _f64, _cos, _sin, _empty = (np.asarray, np.float64, np.cos, np.sin, np.empty)
 """(n, 3) góc rx, ry, rz (rad) -> (n, 3, 3)"""
 arr = rpy_rad if isinstance(rpy_rad, np.ndarray) and rpy_rad.dtype == _f64 else _asarray(rpy_rad, dtype=_f64)
 rx, ry, rz = arr.T
 cx, sx, cy, sy, cz, sz = (_cos(rx), _sin(rx), _cos(ry), _sin(ry), _cos(rz), _sin(rz))
 cz_sy = cz * sy
 sz_sy = sz * sy
 R = _empty((len(rx), 3, 3), dtype=_f64)
 R[:, 0, 0], R[:, 0, 1], R[:, 0, 2] = (cz * cy, cz_sy * sx - sz * cx, cz_sy * cx + sz * sx)
 R[:, 1, 0], R[:, 1, 1], R[:, 1, 2] = (sz * cy, sz_sy * sx + cz * cx, sz_sy * cx - cz * sx)
 R[:, 2, 0], R[:, 2, 1], R[:, 2, 2] = (-sy, cy * sx, cy * cx)
 return R
QMIN_L = [math.radians(x) for x in Q_MIN_DO]
QMAX_L = [math.radians(x) for x in Q_MAX_DO]
_QMIN_TOL_L = tuple(x - 1e-12 for x in QMIN_L)
_QMAX_TOL_L = tuple(x + 1e-12 for x in QMAX_L)
def _vao_gioi_han(q, j, q_cur, _two_pi=TWO_PI, _qmin_l=QMIN_L, _qmax_l=QMAX_L, _qmin_tol_l=_QMIN_TOL_L, _qmax_tol_l=_QMAX_TOL_L):
 """Trong q, q±2π chọn giá trị nằm trong giới hạn khớp j gần q_cur nhất."""
 lo, hi = _qmin_l[j], _qmax_l[j]
 lo_tol, hi_tol = (_qmin_tol_l[j], _qmax_tol_l[j]) if (_STD_LIMITS_FAST and _RAD_LIMITS_READY) else (lo - 1e-12, hi + 1e-12)
 tot, min_diff = None, 1e+99
 for cand in (q, q - _two_pi, q + _two_pi):
  if lo_tol <= cand <= hi_tol:
   cl = lo if cand < lo else (hi if cand > hi else cand)
   diff = abs(cl - q_cur)
   if diff < min_diff:
    tot, min_diff = cl, diff
 return tot
def _is_so3_rows(r00, r01, r02, r10, r11, r12, r20, r21, r22, _tol=1e-2):
 """Kiểm trực chuẩn SO(3) thuần scalar (0 NumPy): |col_norm2-1|<=tol, |dot_ij|<=tol, |det-1|<=tol."""
 if not (abs(r00 * r00 + r10 * r10 + r20 * r20 - 1.0) <= _tol and abs(r01 * r01 + r11 * r11 + r21 * r21 - 1.0) <= _tol and abs(r02 * r02 + r12 * r12 + r22 * r22 - 1.0) <= _tol):
  return False
 if not (abs(r00 * r01 + r10 * r11 + r20 * r21) <= _tol and abs(r00 * r02 + r10 * r12 + r20 * r22) <= _tol and abs(r01 * r02 + r11 * r12 + r21 * r22) <= _tol):
  return False
 return abs(r00 * (r11 * r22 - r12 * r21) - r01 * (r10 * r22 - r12 * r20) + r02 * (r10 * r21 - r11 * r20) - 1.0) <= _tol
def _ik_8(R, p, q_cur, _isfinite=math.isfinite, _hypot=math.hypot, _sqrt=math.sqrt, _atan2=math.atan2, _cos=math.cos, _sin=math.sin, _pi=math.pi, _wrap=wrap, _limit=_vao_gioi_han):
 """Lõi IK, tính bằng số Python thuần. R: 3x"""
 R_rows = R.tolist() if isinstance(R, np.ndarray) else R
 r00, r01, r02 = float(R_rows[0][0]), float(R_rows[0][1]), float(R_rows[0][2])
 r10, r11, r12 = float(R_rows[1][0]), float(R_rows[1][1]), float(R_rows[1][2])
 r20, r21, r22 = float(R_rows[2][0]), float(R_rows[2][1]), float(R_rows[2][2])
 px, py, pz = float(p[0]), float(p[1]), float(p[2])
 if not _isfinite(px + py + pz + r00 + r01 + r02 + r10 + r11 + r12 + r20 + r21 + r22):
  return ([], 'ngoài tầm với')
 if not _is_so3_rows(r00, r01, r02, r10, r11, r12, r20, r21, r22):
  return ([], 'R không thuộc SO(3)')
 a1, a2, d1, d6 = (A[0], A[1], D[0], D[5])
 xc, yc, zc = (px - d6 * r02, py - d6 * r12, pz - d6 * r22)
 rho = _hypot(xc, yc)
 rho2 = xc * xc + yc * yc
 h2 = rho2 - _E_VAI_SQ if (A is A_MM and D is D_MM) else rho2 - E_VAI * E_VAI
 abs_ev = _ABS_E_VAI if (A is A_MM and D is D_MM) else abs(E_VAI)
 if rho < abs_ev - 1e-09 or h2 < -1e-12:
  return ([], 'ngoài tầm với')
 v = zc - d1
 if A is A_MM and D is D_MM and _DENOM_2A2L3 > 1e-30:
  a2_l3_sum, inv_2a2l3 = _A2_L3_SUM, _INV_2A2L3
 else:
  a2_l3_sum, denom_2a2l3 = a2 * a2 + L3 * L3, 2.0 * a2 * L3
  if denom_2a2l3 <= 1e-30:
   return ([], 'ngoài tầm với')
  inv_2a2l3 = 1.0 / denom_2a2l3
 _qdef = (0.0, 0.5 * _pi, 0.0, 0.0, -0.5 * _pi, 0.0)
 qc0, qc1, qc2, qc3, qc4, qc5 = (float(q_cur[i]) if _isfinite(q_cur[i]) else _qdef[i] for i in range(6))
 nghiem, vuot = ([], False)
 for sg in (1.0, -1.0):
  if rho < _SING_S5_EPS:
   th1 = qc0 + (0.0 if sg > 0 else math.pi)
   c1, s1 = (math.cos(th1), math.sin(th1))
  elif E_VAI == 0.0:
   inv_r = 1.0 / rho
   c1 = sg * (xc * inv_r)
   s1 = sg * (yc * inv_r)
   th1 = math.atan2(s1, c1)
  else:
   inv_r = 1.0 / rho
   ux, uy = (xc * inv_r, yc * inv_r)
   er = max(-1.0, min(1.0, E_VAI * inv_r))
   hr = math.sqrt(max(0.0, 1.0 - er * er))
   c1 = ux * (sg * hr) - uy * er
   s1 = uy * (sg * hr) + ux * er
   th1 = math.atan2(s1, c1)
  u = xc * c1 + yc * s1 - a1
  cb = (u * u + v * v - a2_l3_sum) * inv_2a2l3
  if abs(cb) > 1.0 + 1e-12:
   continue
  q1 = _vao_gioi_han(wrap(th1), 0, qc0)
  if q1 is None:
   vuot = True
   continue
  cb = 1.0 if cb >= 1.0 - 3e-15 else -1.0 if cb <= -1.0 + 3e-15 else cb
  sb_abs = math.sqrt(max(0.0, 1.0 - cb * cb))
  K = a2 + L3 * cb
  w21 = s1 * r00 - c1 * r10
  w22 = s1 * r01 - c1 * r11
  w23 = s1 * r02 - c1 * r12
  c1_r00_s1_r10 = c1 * r00 + s1 * r10
  c1_r01_s1_r11 = c1 * r01 + s1 * r11
  c1_r02_s1_r12 = c1 * r02 + s1 * r12
  for sb in (sb_abs, -sb_abs):
   th3 = math.atan2(sb, cb) + PHI
   q3 = _vao_gioi_han(wrap(th3), 2, qc2)
   if q3 is None:
    vuot = True
    continue
   Ls = L3 * sb
   dy2 = v * K - u * Ls
   dx2 = u * K + v * Ls
   th2 = qc1 if abs(dy2) < 1e-24 and abs(dx2) < 1e-24 else math.atan2(dy2, dx2)
   q2 = _vao_gioi_han(wrap(th2), 1, qc1)
   if q2 is None:
    vuot = True
    continue
   c23, s23 = (math.cos(th2 + th3), math.sin(th2 + th3))
   w11 = c23 * c1_r00_s1_r10 + s23 * r20
   w12 = c23 * c1_r01_s1_r11 + s23 * r21
   w13 = c23 * c1_r02_s1_r12 + s23 * r22
   w33 = s23 * c1_r02_s1_r12 - c23 * r22
   s5 = math.hypot(w13, w23)
   inv_s5 = 1.0 / s5 if s5 >= _SING_S5_EPS else 0.0
   for sw in (1.0, -1.0):
    if s5 < _SING_S5_EPS:
     th4 = qc3 + (0.0 if sw > 0 else math.pi)
     c4, s4 = (math.cos(th4), math.sin(th4))
    else:
     sw_inv_s5 = sw * inv_s5
     c4, s4 = (w13 * sw_inv_s5, w23 * sw_inv_s5)
     th4 = math.atan2(s4, c4)
    q4 = _vao_gioi_han(wrap(th4), 3, qc3)
    if q4 is None:
     vuot = True
     continue
    th5 = math.atan2(c4 * w13 + s4 * w23, w33)
    q5 = _vao_gioi_han(wrap(th5), 4, qc4)
    if q5 is None:
     vuot = True
     continue
    dy6 = -s4 * w11 + c4 * w21
    dx6 = -s4 * w12 + c4 * w22
    th6 = qc5 if abs(dy6) < 1e-24 and abs(dx6) < 1e-24 else math.atan2(dy6, dx6)
    q6 = _vao_gioi_han(wrap(th6), 5, qc5)
    if q6 is None:
     vuot = True
     continue
    nghiem.append([q1, q2, q3, q4, q5, q6])
 if nghiem:
  return (nghiem, '')
 return ([], 'vượt giới hạn khớp' if vuot else 'ngoài tầm với')
NGUONG_NHAY = math.radians(30.0)
PHAT_NHAY = 1000000.0
_G_WEIGHTS = (1.2, 1.8, 1.6, 0.8, 0.6, 0.3)


def _regularize_singular_wrist_path(Q_path, q_start=None, sin_thresh=0.04, _pi=math.pi, _two_pi=TWO_PI):
 """Khử nhảy cổ tay (q4, q6) tại/quanh điểm suy biến cổ tay |sin(q5)| < 0.04 giữ nguyên hướng R_0^6."""
 N = len(Q_path)
 if N == 0 or not bool(np.any(np.abs(np.sin(Q_path[:, 4])) < sin_thresh)):
  return Q_path
 for k in range(N):
  prev = q_start if k == 0 else Q_path[k - 1]
  if prev is None:
   continue
  q4_c, q5_c, q6_c = (float(Q_path[k, 3]), float(Q_path[k, 4]), float(Q_path[k, 5]))
  s5_c = abs(math.sin(q5_c))
  if s5_c >= sin_thresh:
   continue
  p4, p5, p6 = (float(prev[3]), float(prev[4]), float(prev[5]))
  # 1) Kiểm tra nhánh đồng dấu ±2π và cặp đối ngẫu (q4 ± π, -q5, q6 ± π): cùng SO(3) chính xác 100%
  best_cost = 0.8 * (q4_c - p4) ** 2 + 0.6 * (q5_c - p5) ** 2 + 0.3 * (q6_c - p6) ** 2
  best_w = None
  for add_pi, q5_raw in ((0.0, q5_c), (_pi, -q5_c)):
   if not (QMIN_L[4] - 1e-12 <= q5_raw <= QMAX_L[4] + 1e-12):
    continue
   q4_cand = _vao_gioi_han(wrap(q4_c + add_pi), 3, p4)
   q6_cand = _vao_gioi_han(wrap(q6_c + add_pi), 5, p6)
   if q4_cand is not None and q6_cand is not None:
    q5_cand = min(QMAX_L[4], max(QMIN_L[4], q5_raw))
    cost_cand = 0.8 * (q4_cand - p4) ** 2 + 0.6 * (q5_cand - p5) ** 2 + 0.3 * (q6_cand - p6) ** 2
    if cost_cand + 1e-12 < best_cost:
     best_cost = cost_cand
     best_w = (q4_cand, q5_cand, q6_cand)
  if best_w is not None:
   Q_path[k, 3], Q_path[k, 4], Q_path[k, 5] = best_w
   q4_c, q5_c, q6_c = best_w
  # 2) Ngay sát điểm suy biến thực tế |sin(q5)| <= 1e-8: bảo toàn q4 + sg*q6 bất biến SO(3) với < 1e-12 m sai số FK
  if abs(math.sin(q5_c)) <= 1e-08:
   sg = 1.0 if math.cos(q5_c) >= 0.0 else -1.0
   inv_c = q4_c + sg * q6_c
   q4_tgt = min(QMAX_L[3], max(QMIN_L[3], p4))
   q6_raw = (inv_c - q4_tgt) * sg
   best_q6 = q6_c
   best_err = abs(q4_c - p4) ** 2 + abs(q6_c - p6) ** 2
   for sh in (-2.0 * _two_pi, -_two_pi, 0.0, _two_pi, 2.0 * _two_pi):
    cand6 = q6_raw + sh
    if QMIN_L[5] - 1e-12 <= cand6 <= QMAX_L[5] + 1e-12:
     c6_cl = min(QMAX_L[5], max(QMIN_L[5], cand6))
     err_cand = (q4_tgt - p4) ** 2 + (c6_cl - p6) ** 2
     if err_cand + 1e-15 < best_err:
      best_err = err_cand
      best_q6 = c6_cl
      Q_path[k, 3] = q4_tgt
      Q_path[k, 5] = best_q6
 return Q_path


def _ung_vien(R, p, q_ref, _two_pi=TWO_PI, _qmin_l=QMIN_L, _qmax_l=QMAX_L, _qmin_tol_l=_QMIN_TOL_L, _qmax_tol_l=_QMAX_TOL_L, _product=itertools.product, _ik8_fn=_ik_8, _enumerate=enumerate, _max=max, _min=min):
 """Mọi nghiệm IK trong giới hạn (tối đa 8 n"""
 _array, _f64 = (np.array, np.float64)
 nghiem, ly_do = _ik8_fn(R, p, q_ref)
 if not nghiem:
  return (None, ly_do)
 out = []
 qmin0, qmin1, qmin2, qmin3, qmin4, qmin5 = _qmin_l
 qmax0, qmax1, qmax2, qmax3, qmax4, qmax5 = _qmax_l
 qmin_t0, qmin_t1, qmin_t2, qmin_t3, qmin_t4, qmin_t5 = _qmin_tol_l if (_STD_LIMITS_FAST and _RAD_LIMITS_READY) else tuple(x - 1e-12 for x in _qmin_l)
 qmax_t0, qmax_t1, qmax_t2, qmax_t3, qmax_t4, qmax_t5 = _qmax_tol_l if (_STD_LIMITS_FAST and _RAD_LIMITS_READY) else tuple(x + 1e-12 for x in _qmax_l)
 for q in nghiem:
  q0, q1, q2, q3, q4, q5 = q
  if not (qmin_t0 <= q0 - _two_pi <= qmax_t0 or qmin_t0 <= q0 + _two_pi <= qmax_t0 or qmin_t1 <= q1 - _two_pi <= qmax_t1 or (qmin_t1 <= q1 + _two_pi <= qmax_t1) or (qmin_t2 <= q2 - _two_pi <= qmax_t2) or (qmin_t2 <= q2 + _two_pi <= qmax_t2) or (qmin_t3 <= q3 - _two_pi <= qmax_t3) or (qmin_t3 <= q3 + _two_pi <= qmax_t3) or (qmin_t4 <= q4 - _two_pi <= qmax_t4) or (qmin_t4 <= q4 + _two_pi <= qmax_t4)):
   out.append((q0, q1, q2, q3, q4, q5))
   if qmin_t5 <= q5 - _two_pi <= qmax_t5:
    out.append((q0, q1, q2, q3, q4, _max(qmin5, _min(qmax5, q5 - _two_pi))))
   if qmin_t5 <= q5 + _two_pi <= qmax_t5:
    out.append((q0, q1, q2, q3, q4, _max(qmin5, _min(qmax5, q5 + _two_pi))))
  else:
   bien = [[v] + [_max(_qmin_l[j], _min(_qmax_l[j], v + k * _two_pi)) for k in (-1, 1) if _qmin_l[j] - 1e-12 <= v + k * _two_pi <= _qmax_l[j] + 1e-12] for j, v in _enumerate(q)]
   out.extend(_product(*bien))
 return (_array(out, dtype=_f64), '')
_STD_SING_FAST_OK = all((QMAX_L[j] - QMIN_L[j] < TWO_PI - 1e-09 for j in (0, 1, 2, 4))) and QMIN_L[3] >= -math.pi - 1e-12 and (QMAX_L[3] <= math.pi + 1e-12) and (QMIN_L[5] >= -TWO_PI - 1e-12) and (QMAX_L[5] <= TWO_PI + 1e-12)
def _dls_recover_point(R_tgt, p_tgt, q_seed):
 """Khôi phục cục bộ 1 điểm không có nghiệm giải tích bằng vòng DLS (<= 25 bước) có kiểm tra giới hạn & FK."""
 R_t = np.asarray(R_tgt, dtype=np.float64).reshape(3, 3)
 p_t = np.asarray(p_tgt, dtype=np.float64).reshape(3)
 r00, r01, r02, r10, r11, r12, r20, r21, r22 = (float(x) for x in R_t.flat)
 if not (math.isfinite(float(p_t[0]) + float(p_t[1]) + float(p_t[2]) + r00 + r01 + r02 + r10 + r11 + r12 + r20 + r21 + r22) and _is_so3_rows(r00, r01, r02, r10, r11, r12, r20, r21, r22)):
  return None
 from . import dh_thuan as _dth_lt
 q_dls = np.asarray(q_seed, dtype=np.float64).reshape(6).copy()
 for _ in range(25):
  dls_r = ik_dls_step(q_dls, p_t, R_t)
  q_dls = dls_r['q_rad']
  if dls_r['pos_err_mm'] < 0.001 and dls_r['rot_err_rad'] < 0.0001:
   break
 T_chk = _dth_lt.fk_all(q_dls)[6]
 err_p = float(np.linalg.norm(T_chk[:3, 3] - p_t))
 err_r = math.acos(min(1.0, max(-1.0, 0.5 * (float(np.trace(R_t @ T_chk[:3, :3].T)) - 1.0))))
 q_min_lt, q_max_lt, _ = _get_rad_limits()
 if np.all(np.isfinite(q_dls)) and err_p < 0.05 and err_r < 0.01 and bool(np.all((q_dls >= q_min_lt - 1e-06) & (q_dls <= q_max_lt + 1e-06))):
  return q_dls
 return None


def _detect_path_jumps(Q):
 """Phát hiện danh sách bước nhảy nghiệm trên chuỗi Q (N, 6) bỏ qua phép đổi bất biến q4+sg*q6 sát kỳ dị cổ tay."""
 n = len(Q)
 if n <= 1:
  return []
 nhay = []
 buoc = np.abs(np.diff(Q, axis=0))
 lon = buoc.max(axis=1)
 nguong = min(math.pi * 0.5, max(NGUONG_NHAY, 5.0 * float(np.median(lon))))
 _rad5, _rad6, _rad35, _rad45 = math.radians(5.0), math.radians(6.0), math.radians(35.0), math.radians(45.0)
 _sing_s5 = np.minimum(np.abs(np.sin(Q[:-1, 4])), np.abs(np.sin(Q[1:, 4]))) < 0.05
 _cand_jump = (lon > nguong) | ((np.maximum(buoc[:, 3], buoc[:, 5]) > _rad45) & _sing_s5)
 for k in np.nonzero(_cand_jump)[0]:
  j = int(np.argmax(buoc[k]))
  if j in (3, 5) and bool(_sing_s5[k]):
   if max(float(buoc[k, 3]), float(buoc[k, 5])) <= _rad35:
    d13_ok = float(np.max(np.abs(Q[k + 1, :3] - Q[k, :3]))) < _rad6
    d5_ok = abs(float(Q[k + 1, 4] - Q[k, 4])) < _rad6
    sg_k = 1.0 if math.cos(float(Q[k, 4])) >= 0.0 else -1.0
    inv_d = abs(wrap((float(Q[k + 1, 3]) + sg_k * float(Q[k + 1, 5])) - (float(Q[k, 3]) + sg_k * float(Q[k, 5]))))
    if d13_ok and d5_ok and inv_d < _rad6:
     continue
  cham = [(m, g) for m in range(6) for g in (QMIN_L[m], QMAX_L[m]) if abs(Q[k, m] - g) < _rad5]
  nhay.append((int(k) + 1, j, float(Q[k, j]), float(Q[k + 1, j]), cham))
 return nhay


def _expand_shift_candidates(Ca, Va, b_map, j_idx, shifts, lo_j, hi_j, tol_j, q_init_all, w_all, base_cost, need_full, j_thresh, *, require_diff=False):
 """Mở rộng có tỉa ứng viên dịch vòng ±2π cho khớp j_idx chỉ khi có khả năng giảm chi phí Viterbi."""
 c_parts, v_parts, b_parts = [Ca], [Va], [b_map]
 q_j = Ca[:, :, j_idx]
 q_ij, wj = float(q_init_all[j_idx]), float(w_all[j_idx])
 for shift in shifts:
  qs = q_j + shift
  qsc = np.clip(qs, lo_j, hi_j)
  sok = Va & (qs >= lo_j - tol_j) & (qs <= hi_j + tol_j)
  if require_diff:
   sok = sok & (np.abs(qsc - q_j) > 1e-09)
  keep = _pruned_shift_keep_cols(
   q_j, Va, qsc, sok, q_ij, wj, base_cost, need_full,
   C_orig=Ca, q_init_all=q_init_all, w_all=w_all, j_idx=j_idx, j_thresh=j_thresh,
  )
  if len(keep):
   Cs = Ca[:, keep, :].copy()
   Cs[:, :, j_idx] = qsc[:, keep]
   c_parts.append(Cs)
   v_parts.append(sok[:, keep])
   b_parts.append(b_map[keep])
 if len(c_parts) > 1:
  return np.concatenate(c_parts, axis=1), np.concatenate(v_parts, axis=1), np.concatenate(b_parts)
 return Ca, Va, b_map


def _refine_row_with_ik8(rk, pk, cur_row, ref_wrist, _ik8_fn=_ik_8):
 nghiem, _ = _ik8_fn(rk, pk, ref_wrist)
 if not nghiem:
  return None
 qk0, qk1, qk2 = float(cur_row[0]), float(cur_row[1]), float(cur_row[2])
 rw3, rw4, rw5 = float(ref_wrist[3]), float(ref_wrist[4]), float(ref_wrist[5])
 best_q = list(cur_row)
 best_d = (best_q[3] - rw3) ** 2 + (best_q[4] - rw4) ** 2 + (best_q[5] - rw5) ** 2
 for qc in nghiem:
  d_c = (qc[0] - qk0) ** 2 + (qc[1] - qk1) ** 2 + (qc[2] - qk2) ** 2 + (qc[3] - rw3) ** 2 + (qc[4] - rw4) ** 2 + (qc[5] - rw5) ** 2
  if d_c + 1e-18 < best_d:
   best_d, best_q = d_c, qc
 return best_q


def _merge_seed_candidates(base_c, rk, pk, seeds, _ung_vien_fn=_ung_vien):
 rows = [row for row in base_c]
 seen = set()
 for r_seed in seeds:
  sk = (round(float(r_seed[0]), 5), round(float(r_seed[3]), 5), round(float(r_seed[5]), 5))
  if sk in seen:
   continue
  seen.add(sk)
  c_extra, _ = _ung_vien_fn(rk, pk, r_seed)
  if c_extra is not None:
   ex_arr = np.asarray(rows, dtype=np.float64)
   for row_e in c_extra:
    if not bool(np.any(np.max(np.abs(ex_arr - row_e[None, :]), axis=1) < 1e-11)):
     rows.append(row_e)
     ex_arr = np.asarray(rows, dtype=np.float64)
 return np.asarray(rows, dtype=np.float64)


def _init_branch_cost(c0, q0_arr, w_gv, valid0=None, pen_inv=1e+18):
 diff0 = c0 - q0_arr[None, :]
 cost, d0 = np.sum(w_gv[None, :] * (diff0 * diff0), axis=1), np.max(np.abs(diff0), axis=1)
 d0_v = d0 if valid0 is None else d0[valid0]
 pen = np.where((d0 - (float(np.min(d0_v)) if len(d0_v) else 0.0)) > NGUONG_NHAY, cost + PHAT_NHAY, cost)
 return pen if valid0 is None else np.where(valid0, pen, pen_inv)

def _ik_lien_tuc_fast_batch(Rs, Ps, q0, _pi=math.pi):
 """Vectorized 8-branch continuous Viterbi IK fast-path with pruned ±2π expansion & hybrid singularity patch."""
 n = len(Ps)
 if isinstance(Rs, np.ndarray):
  Rs_arr = Rs if Rs.dtype == np.float64 else np.asarray(Rs, dtype=np.float64)
 elif isinstance(Rs, list) and Rs and all((r is Rs[0] for r in Rs)):
  Rs_arr = np.broadcast_to(np.asarray(Rs[0], dtype=np.float64), (n, 3, 3))
 else:
  Rs_arr = np.asarray(Rs, dtype=np.float64)
 Ps_arr = Ps if isinstance(Ps, np.ndarray) and Ps.dtype == np.float64 else np.asarray(Ps, dtype=np.float64)
 if Rs_arr.shape != (n, 3, 3) or Ps_arr.shape != (n, 3) or not (bool(np.all(np.isfinite(Rs_arr))) and bool(np.all(np.isfinite(Ps_arr))) and bool(np.all(np.abs(Rs_arr) <= 1.02))):
  return None
 d6 = D[5]
 xc = Ps_arr[:, 0] - d6 * Rs_arr[:, 0, 2]
 yc = Ps_arr[:, 1] - d6 * Rs_arr[:, 1, 2]
 if bool(np.any((xc * xc + yc * yc) <= 1e-12)):
  return None
 q0_arr = q0 if isinstance(q0, np.ndarray) and q0.dtype == np.float64 else np.asarray(q0, dtype=np.float64)
 Q_all, valid_mask = ik_8_branches_batch((Rs_arr, Ps_arr), q_ref=q0_arr, check_limits=True)
 no_sol = ~np.any(valid_mask, axis=1)
 bad_no_sol = np.flatnonzero(no_sol)
 if len(bad_no_sol) > max(16, n // 10):
  return None
 if len(bad_no_sol) > 0:
  valid_rows = np.flatnonzero(~no_sol)
  if len(valid_rows) == 0:
   return None
  for k in bad_no_sol:
   pos = int(np.searchsorted(valid_rows, k))
   k_nb = int(valid_rows[pos - 1]) if pos > 0 else int(valid_rows[0])
   for b in np.flatnonzero(valid_mask[k_nb]):
    if (q_dls := _dls_recover_point(Rs_arr[k], Ps_arr[k], Q_all[k_nb, b])) is not None:
     Q_all[k, b, :], valid_mask[k, b] = q_dls, True
   if not bool(np.any(valid_mask[k])): return None
 q4_v = np.abs(Q_all[:, :, 4])
 sing_cand = valid_mask & ((q4_v <= 1e-08) | (np.abs(q4_v - _pi) <= 1e-08))
 sing_rows = np.flatnonzero(np.any(sing_cand, axis=1))
 if len(sing_rows) > max(64, n // 5):
  return None
 if len(sing_rows) > 0:
  ok_rows = np.flatnonzero(~np.any(sing_cand, axis=1))
  for k in sing_rows:
   pos = int(np.searchsorted(ok_rows, k)) if len(ok_rows) else -1
   k_nb = int(ok_rows[pos - 1]) if pos > 0 else (int(ok_rows[0]) if len(ok_rows) else -1)
   for b in range(8):
    if not valid_mask[k, b] or not sing_cand[k, b]:
     continue
    ref_b = Q_all[k_nb, b] if (k_nb >= 0 and valid_mask[k_nb, b]) else q0_arr
    sg = 1.0 if math.cos(float(Q_all[k, b, 4])) >= 0.0 else -1.0
    inv_c = float(Q_all[k, b, 3]) + sg * float(Q_all[k, b, 5])
    q4_t = min(QMAX_L[3], max(QMIN_L[3], float(ref_b[3])))
    q6_t = _vao_gioi_han(wrap((inv_c - q4_t) * sg), 5, float(ref_b[5]))
    if q6_t is not None:
     Q_all[k, b, 3] = q4_t
     Q_all[k, b, 5] = q6_t
 q3_near_pi = valid_mask & (np.abs(np.abs(Q_all[:, :, 3]) - _pi) <= 1e-08)
 PEN_INV = 1e+18
 w_gv = np.asarray(_G_WEIGHTS, dtype=np.float64)
 def _expand_fast(Ca, Va, b_map, base_cost, need_full):
  Ca, Va, b_map = _expand_shift_candidates(
   Ca, Va, b_map, 5, (-TWO_PI, TWO_PI), QMIN_L[5], QMAX_L[5], 1e-12,
   q0_arr, w_gv, base_cost, need_full, NGUONG_NHAY, require_diff=True,
  )
  q3_act = q3_near_pi[:, b_map]
  if bool(np.any(q3_act)):
   q3_cur = Ca[:, :, 3]
   qt = np.where(q3_cur > 0.0, -_pi, _pi)
   keep3 = _pruned_shift_keep_cols(
    q3_cur, Va, qt, q3_act, float(q0_arr[3]), float(w_gv[3]), base_cost, need_full,
    C_orig=Ca, q_init_all=q0_arr, w_all=w_gv, j_idx=3, j_thresh=NGUONG_NHAY,
   )
   if len(keep3):
    Cs3 = Ca[:, keep3, :].copy()
    Cs3[:, :, 3] = qt[:, keep3]
    Ca, Va, b_map = np.concatenate((Ca, Cs3), axis=1), np.concatenate((Va, q3_act[:, keep3]), axis=1), np.concatenate((b_map, b_map[keep3]))
  return Ca, Va, b_map
 res_v = _viterbi_scan_with_shift_expand(
  Q_all, valid_mask, w_gv, NGUONG_NHAY, PHAT_NHAY, PEN_INV,
  lambda c0, v0: _init_branch_cost(c0, q0_arr, w_gv, v0, PEN_INV),
  _expand_fast, use_branch_tie=True, replace_invalid=True,
 )
 if res_v is None:
  return None
 Q, _, best_cost = res_v
 if best_cost >= PEN_INV * 0.5:
  return None
 if len(sing_rows) > 0:
  for k in sing_rows:
   q4k = abs(float(Q[k, 4]))
   if q4k <= 1e-08 or abs(q4k - _pi) <= 1e-08:
    best_q = _refine_row_with_ik8(Rs_arr[k], Ps_arr[k], Q[k], q0_arr if k == 0 else Q[k - 1])
    if best_q is not None:
     Q[k] = best_q
 _regularize_singular_wrist_path(Q, q_start=q0_arr)
 q5_seq = Q[:, 5]
 prev_q5 = np.empty(n, dtype=np.float64)
 prev_q5[0] = q0[5]
 prev_q5[1:] = q5_seq[:-1]
 if bool(np.any(np.abs(q5_seq - prev_q5) >= math.pi - 1e-09)):
  return None
 return (Q, [], _detect_path_jumps(Q))
def _to_py_list_seq(seq):
 if isinstance(seq, np.ndarray):
  return seq.tolist()
 if seq and isinstance(seq[0], np.ndarray):
  first = seq[0]
  first_py = first.tolist()
  return [first_py if item is first else (item.tolist() if isinstance(item, np.ndarray) else item) for item in seq]
 return seq


def ik_lien_tuc(Rs, Ps, q0, _isfinite=math.isfinite, _pi=math.pi, _rad5=math.radians(5), _ung_vien_fn=_ung_vien, _fast_batch_fn=_ik_lien_tuc_fast_batch, _ik8_fn=_ik_8, _wrap_fn=wrap, _limit_fn=_vao_gioi_han):
 """IK cả quỹ đạo, chọn chuỗi nghiệm LIÊN TỤ"""
 _zeros, _asarray, _f64, _abs = (np.zeros, np.asarray, np.float64, np.abs)
 q0 = [float(v) for v in q0]
 n = len(Ps)
 Q = _zeros((n, 6), dtype=_f64)
 if n == 0:
  return (Q, [], [])
 if _STD_SING_FAST_OK and n >= 8 and all((_isfinite(v) for v in q0)):
  fast_res = _fast_batch_fn(Rs, Ps, q0)
  if fast_res is not None:
   return fast_res
 Rs_py, Ps_py = _to_py_list_seq(Rs), _to_py_list_seq(Ps)
 ung, loi, near_sing_flags = ([], [], [])
 max_m = 0
 refs_prev = [q0]
 for k in range(n):
  c, ly_do = _ung_vien_fn(Rs_py[k], Ps_py[k], refs_prev[0])
  if c is None:
   dls_rows = []
   for r_seed in refs_prev:
    if (q_dls := _dls_recover_point(Rs_py[k], Ps_py[k], r_seed)) is not None and not any(float(np.max(_abs(r - q_dls))) < 1e-06 for r in dls_rows):
     dls_rows.append(q_dls)
   if dls_rows: c = _asarray(dls_rows, dtype=_f64)
   else:
    loi.append((k, ly_do))
    ung.append(None)
    near_sing_flags.append(False)
    continue
  d6_k = D[5]
  xc_k = float(Ps_py[k][0]) - d6_k * float(Rs_py[k][0][2])
  yc_k = float(Ps_py[k][1]) - d6_k * float(Rs_py[k][1][2])
  near_sing_k = bool((_abs(c[:, 4]) <= 0.0001).any()) or (xc_k * xc_k + yc_k * yc_k <= 1e-12)
  near_sing_flags.append(near_sing_k)
  if near_sing_k and len(refs_prev) > 1:
   c = _merge_seed_candidates(c, Rs_py[k], Ps_py[k], refs_prev[1:], _ung_vien_fn)
  if len(c) > max_m:
   max_m = len(c)
  ung.append(c)
  refs_prev = [tuple((float(x) for x in row)) for row in c]
  if q0 not in refs_prev:
   refs_prev.append(q0)
 if loi:
  return (Q, loi, [])
 for k in range(n - 2, -1, -1):
  if near_sing_flags[k]:
   ung[k] = _merge_seed_candidates(ung[k], Rs_py[k], Ps_py[k], [tuple(float(x) for x in r) for r in ung[k + 1]], _ung_vien_fn)
   if len(ung[k]) > max_m:
    max_m = len(ung[k])
 q0_arr = _asarray(q0, dtype=_f64)
 w_gv = _asarray(_G_WEIGHTS, dtype=_f64)
 chi_phi = _init_branch_cost(ung[0], q0_arr, w_gv)
 C_pad = _zeros((n, max_m, 6), dtype=_f64)
 V_pad = _zeros((n, max_m), dtype=bool)
 for k, uk in enumerate(ung):
  mk = uk.shape[0]
  C_pad[k, :mk], V_pad[k, :mk] = uk, True
 cost0_pad = np.full(max_m, 1e+18, dtype=_f64)
 cost0_pad[:len(chi_phi)] = chi_phi
 Q, _, _ = _viterbi_minplus_scan(C_pad, V_pad, cost0_pad, w_gv, NGUONG_NHAY, PHAT_NHAY, 1e+18, replace_invalid=True)
 q_cur = q0
 d6 = D[5]
 dp_rows = Q.tolist()
 for k in range(n):
  rk = Rs_py[k]
  pk = Ps_py[k]
  qk0, qk1, qk2, qk3, qk4, qk5 = dp_rows[k]
  if _STD_SING_FAST_OK:
   xc = float(pk[0]) - d6 * float(rk[0][2])
   yc = float(pk[1]) - d6 * float(rk[1][2])
   if xc * xc + yc * yc >= 1e-20 and abs(math.sin(qk4)) >= 0.04 and abs(qk4) > 1e-09 and (abs(abs(qk4) - _pi) > 1e-09) and (abs(abs(qk3) - _pi) > 1e-09) and (abs(qk5 - q_cur[5]) < _pi - 1e-09) and (_limit_fn(_wrap_fn(qk5), 5, q_cur[5]) == qk5):
    q_cur = dp_rows[k]
    continue
  ref_wrist = q_cur if (k > 0 and (abs(math.sin(qk4)) < 0.04 or abs(qk4) <= 0.0001 or abs(qk3 - q_cur[3]) > 1.0 or abs(qk5 - q_cur[5]) > 1.0)) else dp_rows[k]
  best_q = _refine_row_with_ik8(rk, pk, dp_rows[k], ref_wrist, _ik8_fn)
  if best_q is None:
   q_cur = dp_rows[k]
   continue
  Q[k] = best_q
  q_cur = best_q
 _regularize_singular_wrist_path(Q, q_start=q0_arr)
 return (Q, loi, _detect_path_jumps(Q))
def mo_ta_nhay(nhay, t=None, toi_da=6):
 """Danh sách bước nhảy nghiệm -> các dòng c"""
 dong = []
 for k, j, a, b, cham in nhay[:toi_da]:
  moc = f'điểm {k + 1}' + (f' (t = {t[k]:.3f} s)' if t is not None else '')
  ly_do = ', '.join((f'khớp {i + 1} sát giới hạn {math.degrees(g):.0f}°' for i, g in cham))
  dong.append(f'  {moc}: khớp {j + 1} nhảy {math.degrees(a):.1f}° -> {math.degrees(b):.1f}°' + (f' (do {ly_do})' if ly_do else ' (gần điểm kỳ dị)'))
 if len(nhay) > toi_da:
  dong.append(f'  ... và {len(nhay) - toi_da} lần khác')
 return dong
def _clamp_ulp_arr(arr, lo, hi):
 ulp = ((arr < lo) & (arr >= lo - 1e-12)) | ((arr > hi) & (arr <= hi + 1e-12))
 return np.where(ulp, np.clip(arr, lo, hi), arr) if bool(ulp.any()) else arr


def _adjust_q4_q6_limits(th4, th6, qr3, qr5, _pi=math.pi):
 near_pi = th4 >= _pi - 1e-12
 if bool(near_pi.any()):
  th4 = np.where(near_pi & (qr3 < 0.0), -_pi, np.minimum(th4, _pi))
 near_npi = th4 <= -_pi + 1e-12
 if bool(near_npi.any()):
  th4 = np.where(near_npi & (qr3 > 0.0), _pi, np.maximum(th4, -_pi))
 d6 = qr5 - th6
 if bool((np.abs(d6) > _pi).any()):
  th6 = np.where(
   (d6 > _pi) & (th6 <= 1e-12), np.minimum(th6 + TWO_PI, TWO_PI),
   np.where((d6 < -_pi) & (th6 >= -1e-12), np.maximum(th6 - TWO_PI, -TWO_PI), th6),
  )
 return th4, th6


def _coerce_poses_batch(poses, arg_name='poses'):
 if isinstance(poses, tuple) and len(poses) == 2:
  R_in = poses[0] if isinstance(poses[0], np.ndarray) and poses[0].dtype == np.float64 else np.asarray(poses[0], dtype=np.float64)
  p_in = poses[1] if isinstance(poses[1], np.ndarray) and poses[1].dtype == np.float64 else np.asarray(poses[1], dtype=np.float64)
  if R_in.ndim == 2:
   R_in, p_in = R_in[None, :, :], p_in[None, :]
  return R_in, p_in, len(p_in)
 arr = poses if isinstance(poses, np.ndarray) and poses.dtype == np.float64 else np.asarray(poses, dtype=np.float64)
 if arr.ndim == 2 and arr.shape == (4, 4):
  arr = arr[None, :, :]
 elif arr.ndim != 3 or arr.shape[1:] != (4, 4):
  raise ValueError(f'{arg_name} must be (N, 4, 4) or (4, 4), got {arr.shape}')
 return arr[:, :3, :3], arr[:, :3, 3], len(arr)


def _ik_batch_6dof_chunk(R_in, p_in, q_ref_arr, is_1d, check_limits, Q_out, vm_out, _pi=math.pi):
 """L1/L2 cache-tiled contiguous SoA analytical 8-branch IK kernel."""
 _isfinite, _where, _sqrt, _minimum, _maximum, _empty, _f64, _arctan2, _cos, _sin, _abs, _clip, _hypot, _asarray = (np.isfinite, np.where, np.sqrt, np.minimum, np.maximum, np.empty, np.float64, np.arctan2, np.cos, np.sin, np.abs, np.clip, np.hypot, np.asarray)
 M = len(p_in)
 valid_finite = _isfinite(np.sum(p_in, axis=1) + np.sum(R_in, axis=(1, 2)))
 if not bool(valid_finite.all()):
  R_in = _where(valid_finite[:, None, None], R_in, np.eye(3))
  p_in = _where(valid_finite[:, None], p_in, 0.0)
 r00, r01, r02 = (R_in[:, 0, 0], R_in[:, 0, 1], R_in[:, 0, 2])
 r10, r11, r12 = (R_in[:, 1, 0], R_in[:, 1, 1], R_in[:, 1, 2])
 r20, r21, r22 = (R_in[:, 2, 0], R_in[:, 2, 1], R_in[:, 2, 2])
 px, py, pz = (p_in[:, 0], p_in[:, 1], p_in[:, 2])
 d6, a1, a2, d1 = (D[5], A[0], A[1], D[0])
 denom_2a2l3 = 2.0 * a2 * L3
 if denom_2a2l3 <= 1e-30:
  Q_out.fill(0.0)
  vm_out.fill(False)
  return
 inv_2a2l3 = 1.0 / denom_2a2l3
 xc = px - d6 * r02
 yc = py - d6 * r12
 zc = pz - d6 * r22
 rho2 = xc * xc + yc * yc
 rho = _sqrt(rho2)
 h2 = rho2 - E_VAI * E_VAI
 valid_reach = valid_finite & (rho >= abs(E_VAI) - 1e-09) & (h2 >= -1e-12)
 qr0 = float(q_ref_arr[0]) if is_1d else q_ref_arr[:, 0]
 qr1 = float(q_ref_arr[1]) if is_1d else q_ref_arr[:, 1]
 qr3 = float(q_ref_arr[3]) if is_1d else q_ref_arr[:, 3]
 qr5 = float(q_ref_arr[5]) if is_1d else q_ref_arr[:, 5]
 sing_sh = rho < _SING_S5_EPS
 has_sing_sh = bool(sing_sh.any())
 inv_rho = 1.0 / (_where(sing_sh, 1.0, rho) if has_sing_sh else rho)
 ux = xc * inv_rho
 uy = yc * inv_rho
 if E_VAI != 0.0:
  er = _minimum(_maximum(E_VAI * inv_rho, -1.0), 1.0)
  hr = _sqrt(_maximum(1.0 - er * er, 0.0))
 v = zc - d1
 v2_minus = v * v - (a2 * a2 + L3 * L3)
 lo0, hi0 = (float(Q_MIN[0]), float(Q_MAX[0]))
 lo1, hi1 = (float(Q_MIN[1]), float(Q_MAX[1]))
 lo2, hi2 = (float(Q_MIN[2]), float(Q_MAX[2]))
 hi4 = float(Q_MAX[4])
 B_buf = _empty((8, 6, M), dtype=_f64)
 V_buf = _empty((8, M), dtype=bool)
 b_base = 0
 for sg in (1.0, -1.0):
  if E_VAI == 0.0:
   c1 = ux if sg > 0.0 else -ux
   s1 = uy if sg > 0.0 else -uy
  else:
   sghr = hr if sg > 0.0 else -hr
   c1 = ux * sghr - uy * er
   s1 = uy * sghr + ux * er
  th1 = _arctan2(s1, c1)
  if has_sing_sh:
   th1_s = qr0 + (0.0 if sg > 0.0 else _pi)
   th1 = _where(sing_sh, th1_s, th1)
   c1 = _where(sing_sh, _cos(th1_s), c1)
   s1 = _where(sing_sh, _sin(th1_s), s1)
   th1 = (th1 + _pi) % TWO_PI - _pi
   th1 = _where(th1 <= -_pi, th1 + TWO_PI, th1)
  else:
   m1 = th1 <= -_pi
   if bool(m1.any()):
    th1[m1] += TWO_PI
  u = xc * c1 + yc * s1 - a1
  cb = (u * u + v2_minus) * inv_2a2l3
  valid_elbow = valid_reach & (_abs(cb) <= 1.0 + 1e-12)
  if check_limits and _STD_LIMITS_FAST:
   valid_elbow &= (th1 >= lo0 - 1e-12) & (th1 <= hi0 + 1e-12)
   th1 = _clamp_ulp_arr(th1, lo0, hi0)
  cb_clip = _minimum(_maximum(cb, -1.0), 1.0)
  mp1 = cb >= 1.0 - 3e-15
  mm1 = cb <= -1.0 + 3e-15
  if bool(mp1.any()):
   cb_clip[mp1] = 1.0
  if bool(mm1.any()):
   cb_clip[mm1] = -1.0
  sb_mag = _sqrt(_maximum(1.0 - cb_clip * cb_clip, 0.0))
  K = a2 + L3 * cb_clip
  w21 = s1 * r00 - c1 * r10
  w22 = s1 * r01 - c1 * r11
  w23 = s1 * r02 - c1 * r12
  cr00 = c1 * r00 + s1 * r10
  cr01 = c1 * r01 + s1 * r11
  cr02 = c1 * r02 + s1 * r12
  B_buf[b_base:b_base + 4, 0, :] = th1
  th3_pos = _arctan2(sb_mag, cb_clip)
  for sb_i, sb in enumerate((1.0, -1.0)):
   b0 = b_base + 2 * sb_i
   sb_val = sb_mag if sb > 0.0 else -sb_mag
   th3_raw = (th3_pos if sb > 0.0 else -th3_pos) + PHI
   Ls = L3 * sb_val
   dy2 = v * K - u * Ls
   dx2 = u * K + v * Ls
   th2_raw = np.arctan2(dy2, dx2)
   sing_fold = (np.abs(dy2) < 1e-24) & (np.abs(dx2) < 1e-24)
   has_fold = bool(sing_fold.any())
   if has_fold:
    th2_raw = np.where(sing_fold, qr1, th2_raw)
   th23 = th2_raw + th3_raw
   c23 = np.cos(th23)
   s23 = np.sin(th23)
   th3_w = np.where(th3_raw > math.pi, th3_raw - TWO_PI, np.where(th3_raw <= -math.pi, th3_raw + TWO_PI, th3_raw))
   if has_fold:
    th2_w = (th2_raw + math.pi) % TWO_PI - math.pi
    th2_w = np.where(th2_w <= -math.pi, th2_w + TWO_PI, th2_w)
   else:
    th2_w = np.where(th2_raw <= -math.pi, th2_raw + TWO_PI, th2_raw)
   if check_limits and _STD_LIMITS_FAST:
    valid_arm = valid_elbow & (th2_w >= lo1 - 1e-12) & (th2_w <= hi1 + 1e-12) & (th3_w >= lo2 - 1e-12) & (th3_w <= hi2 + 1e-12)
    th2_w = _clamp_ulp_arr(th2_w, lo1, hi1)
    th3_w = _clamp_ulp_arr(th3_w, lo2, hi2)
   else:
    valid_arm = valid_elbow
   B_buf[b0, 1, :] = th2_w
   B_buf[b0 + 1, 1, :] = th2_w
   B_buf[b0, 2, :] = th3_w
   B_buf[b0 + 1, 2, :] = th3_w
   w11 = c23 * cr00 + s23 * r20
   w12 = c23 * cr01 + s23 * r21
   w13 = c23 * cr02 + s23 * r22
   w33 = s23 * cr02 - c23 * r22
   s5 = np.hypot(w13, w23)
   sing_w = s5 < _SING_S5_EPS
   if not bool(sing_w.any()) and _STD_LIMITS_FAST:
    inv_s5 = 1.0 / s5
    c4 = w13 * inv_s5
    s4 = w23 * inv_s5
    th4_p = np.arctan2(w23, w13)
    m4 = th4_p <= -math.pi
    if bool(m4.any()):
     th4_p[m4] += TWO_PI
    th4_m = np.where(th4_p > 0.0, th4_p - math.pi, th4_p + math.pi)
    th5_p = np.arctan2(c4 * w13 + s4 * w23, w33)
    th5_m = -th5_p
    dy6 = -s4 * w11 + c4 * w21
    dx6 = -s4 * w12 + c4 * w22
    th6_p = np.arctan2(dy6, dx6)
    m6 = th6_p <= -math.pi
    if bool(m6.any()):
     th6_p[m6] += TWO_PI
    th6_m = np.where(th6_p > 0.0, th6_p - math.pi, th6_p + math.pi)
    sing_w6 = (np.abs(dy6) < 1e-24) & (np.abs(dx6) < 1e-24)
    if bool(sing_w6.any()):
     qr5_w = (np.asarray(qr5) + math.pi) % TWO_PI - math.pi
     qr5_w = np.where(qr5_w <= -math.pi, qr5_w + TWO_PI, qr5_w)
     th6_p = np.where(sing_w6, qr5_w, th6_p)
     th6_m = np.where(sing_w6, qr5_w, th6_m)
    if check_limits:
     th4_p, th6_p = _adjust_q4_q6_limits(th4_p, th6_p, qr3, qr5, _pi)
     th4_m, th6_m = _adjust_q4_q6_limits(th4_m, th6_m, qr3, qr5, _pi)
     ok4 = np.abs(th5_p) <= hi4 + 1e-12
     th5_p = _clamp_ulp_arr(th5_p, -hi4, hi4)
     th5_m = -th5_p
     v_both = valid_arm & ok4
     V_buf[b0] = v_both
     V_buf[b0 + 1] = v_both
    else:
     V_buf[b0] = valid_arm
     V_buf[b0 + 1] = valid_arm
    B_buf[b0, 3, :] = th4_p
    B_buf[b0 + 1, 3, :] = th4_m
    B_buf[b0, 4, :] = th5_p
    B_buf[b0 + 1, 4, :] = th5_m
    B_buf[b0, 5, :] = th6_p
    B_buf[b0 + 1, 5, :] = th6_m
   else:
    inv_s5 = 1.0 / np.where(sing_w, 1.0, s5)
    for sw_i, sw in enumerate((1.0, -1.0)):
     th4_s = qr3 + (0.0 if sw > 0.0 else math.pi)
     c4 = np.where(sing_w, np.cos(th4_s), sw * w13 * inv_s5)
     s4 = np.where(sing_w, np.sin(th4_s), sw * w23 * inv_s5)
     th4 = np.where(sing_w, th4_s, np.arctan2(s4, c4))
     th5 = np.arctan2(c4 * w13 + s4 * w23, w33)
     dy6 = -s4 * w11 + c4 * w21
     dx6 = -s4 * w12 + c4 * w22
     sing_w6 = (np.abs(dy6) < 1e-24) & (np.abs(dx6) < 1e-24)
     th6 = np.where(sing_w6, qr5, np.arctan2(dy6, dx6))
     B_buf[b0 + sw_i, 3, :] = th4
     B_buf[b0 + sw_i, 4, :] = th5
     B_buf[b0 + sw_i, 5, :] = th6
     th_sub = B_buf[b0 + sw_i, :, :].T
     th_w = (th_sub + np.pi) % TWO_PI - np.pi
     th_w = np.where(th_w <= -np.pi, th_w + TWO_PI, th_w)
     if check_limits:
      for j in range(6):
       lo_j, hi_j = (Q_MIN[j], Q_MAX[j])
       val = th_w[:, j]
       if hi_j - lo_j >= TWO_PI - 1e-12:
        q_rj = float(q_ref_arr[j]) if is_1d else q_ref_arr[:, j]
        cand_p = np.clip(val + TWO_PI, lo_j, hi_j)
        cand_m = np.clip(val - TWO_PI, lo_j, hi_j)
        mask_p = (val + TWO_PI >= lo_j - 1e-12) & (val + TWO_PI <= hi_j + 1e-12)
        mask_m = (val - TWO_PI >= lo_j - 1e-12) & (val - TWO_PI <= hi_j + 1e-12)
        diff_orig = np.abs(val - q_rj)
        diff_p = np.where(mask_p, np.abs(cand_p - q_rj), 1000000000.0)
        diff_m = np.where(mask_m, np.abs(cand_m - q_rj), 1000000000.0)
        th_w[:, j] = np.where((diff_p < diff_orig) & (diff_p < diff_m), cand_p, np.where(diff_m < diff_orig, cand_m, val))
      in_lim = np.all((th_w >= Q_MIN[None, :] - 1e-12) & (th_w <= Q_MAX[None, :] + 1e-12), axis=1)
      ulp_mask = (th_w >= Q_MIN[None, :] - 1e-12) & (th_w <= Q_MAX[None, :] + 1e-12)
      th_w = np.where(ulp_mask, np.clip(th_w, Q_MIN[None, :], Q_MAX[None, :]), th_w)
      V_buf[b0 + sw_i] = valid_elbow & in_lim
     else:
      V_buf[b0 + sw_i] = valid_elbow
     B_buf[b0 + sw_i, :, :] = th_w.T
  b_base += 4
 np.copyto(Q_out, B_buf.transpose(2, 0, 1))
 np.copyto(vm_out, V_buf.T)
def ik_batch_6dof(poses, q_ref=None, check_limits=True, out=None, valid_out=None, _chunk_fn=_ik_batch_6dof_chunk):
 """Vectorized analytical inverse kinematics"""
 _, _, _q_home_arr_local = _get_rad_limits()
 R_in, p_in, N = _coerce_poses_batch(poses, 'poses')
 if isinstance(out, tuple) and len(out) == 2:
  out, valid_out = out
 Q_all = out if out is not None and out.shape == (N, 8, 6) and (out.dtype == np.float64) else np.empty((N, 8, 6), dtype=np.float64)
 valid_mask = valid_out if valid_out is not None and valid_out.shape == (N, 8) and (valid_out.dtype == bool) else np.empty((N, 8), dtype=bool)
 if N == 0:
  return (Q_all, valid_mask)
 if q_ref is None:
  q_ref_arr, is_1d = _q_home_arr_local, True
 else:
  q_ref_raw = q_ref if isinstance(q_ref, np.ndarray) and q_ref.dtype == np.float64 else np.asarray(q_ref, dtype=np.float64)
  q_ref_arr = q_ref_raw if bool(np.isfinite(q_ref_raw).all()) else np.where(np.isfinite(q_ref_raw), q_ref_raw, _q_home_arr_local)
  is_1d = q_ref_arr.ndim == 1
 for s in range(0, N, 1024):
  e = min(N, s + 1024)
  r_sl, p_sl = R_in[s:e], p_in[s:e]
  r_ok = np.all(np.isfinite(r_sl), axis=(1, 2)) & np.all(np.isfinite(p_sl), axis=1) & np.all(np.abs(r_sl) <= 1.02, axis=(1, 2))
  r_s = r_sl if bool(r_ok.all()) else np.where(r_ok[:, None, None], r_sl, 0.0)
  so3_ok = r_ok & (np.abs(np.linalg.det(r_s) - 1.0) <= 1e-2) & (np.max(np.abs(np.matmul(r_s.transpose(0, 2, 1), r_s) - np.eye(3)), axis=(1, 2)) <= 1e-2)
  if not bool(so3_ok.all()):
   r_sl, p_sl = np.where(so3_ok[:, None, None], r_sl, np.eye(3)), np.where(so3_ok[:, None], p_sl, 0.0)
  _chunk_fn(r_sl, p_sl, q_ref_arr if is_1d else q_ref_arr[s:e], is_1d, check_limits, Q_all[s:e], valid_mask[s:e])
  valid_mask[s:e] &= so3_ok[:, None]
 return (Q_all, valid_mask)


def ik_8_branches_batch(T_arr, *, q_ref=None, check_limits=True, degrees=False, out=None, valid_out=None):
 """Giải động học nghịch 8 nhánh giải tích vector hóa hoàn toàn cho mảng ma trận mục tiêu (N, 4, 4) hoặc (4, 4)."""
 R_in, p_in, _ = _coerce_poses_batch(T_arr, 'T_arr')
 q_sol, valid_mask = ik_batch_6dof((R_in, p_in), q_ref=q_ref, check_limits=check_limits, out=out, valid_out=valid_out)
 if degrees:
  if out is not None and isinstance(out, np.ndarray):
   np.degrees(q_sol, out=q_sol)
  else:
   q_sol = np.degrees(q_sol)
 return (q_sol, valid_mask)


def _viterbi_minplus_scan(C_all, C_val, cost0, w, j_thresh, pen_jump, pen_invalid, branch_tie=None, replace_invalid=False):
 """Parallel min-plus tree contraction Viterbi DP (O(log2 N) NumPy stages, 0 per-step Python loop)."""
 N, M, _ = C_all.shape
 if N == 0:
  return (np.zeros((0, 6), dtype=np.float64), np.zeros(0, dtype=np.intp), 0.0)
 if N == 1:
  best0 = int(np.argmin(cost0))
  return (C_all[0, best0][None, :].copy(), np.array([best0], dtype=np.intp), float(cost0[best0]))
 if M == 1:
  dq1 = np.diff(C_all[:, 0, :], axis=0)
  step_c = np.sum((dq1 * dq1) * w[None, :], axis=1)
  if np.any(bad_j := np.abs(dq1) > j_thresh): step_c += np.any(bad_j, axis=1) * pen_jump
  inv1 = ~C_val[1:, 0]
  if bool(np.any(inv1)):
   if replace_invalid: step_c[inv1] = pen_invalid
   else: step_c += inv1 * pen_invalid
  tot_c = float(pen_invalid) if (replace_invalid and bool(np.any(inv1))) else (float(cost0[0]) + float(np.sum(step_c)))
  return (C_all[:, 0, :].copy(), np.zeros(N, dtype=np.intp), tot_c)
 K_tot = N - 1
 E = np.empty((K_tot, M, M), dtype=np.float64)
 chunk = max(64, 500000 // max(M * M, 1))
 w_4d = w[None, None, None, :]
 for s in range(0, K_tot, chunk):
  e = min(K_tot, s + chunk)
  dq = C_all[s:e, :, None, :] - C_all[s + 1:e + 1, None, :, :]
  Ek = np.sum((dq * dq) * w_4d, axis=3)
  abs_dq = np.abs(dq)
  if bool(np.any(abs_dq > j_thresh)):
   Ek[np.any(abs_dq > j_thresh, axis=3)] += pen_jump
  if branch_tie is not None:
   Ek += branch_tie[None, :, :]
  E[s:e] = Ek
 inv_next = ~C_val[1:]
 if bool(np.any(inv_next)):
  inv_b = np.broadcast_to(inv_next[:, None, :], E.shape)
  if replace_invalid:
   E[inv_b] = pen_invalid
  else:
   E[inv_b] += pen_invalid
 levels = []
 cur = E
 while len(cur) > 1:
  K = len(cur)
  has_odd = (K & 1) == 1
  K_pair = K >> 1
  left = cur[0:2 * K_pair:2]
  right = cur[1:2 * K_pair:2]
  S = left[:, :, :, None] + right[:, None, :, :]
  mid = np.argmin(S, axis=2)
  nxt = np.take_along_axis(S, mid[:, :, None, :], axis=2)[:, :, 0, :]
  tail_mid = None
  if has_odd:
   S_tail = nxt[-1, :, :, None] + cur[-1, None, :, :]
   tail_mid = np.argmin(S_tail, axis=1)
   nxt[-1] = np.take_along_axis(S_tail, tail_mid[:, None, :], axis=1)[:, 0, :]
  levels.append((mid, tail_mid))
  cur = nxt
 tot = cost0[:, None] + cur[0]
 flat_idx = int(np.argmin(tot))
 i0, iN = divmod(flat_idx, M)
 best_cost = float(tot[i0, iN])
 nodes = np.array([i0, iN], dtype=np.intp)
 for mid, tail_mid in reversed(levels):
  n_pairs = len(mid)
  if tail_mid is not None:
   v_last = int(nodes[-1])
   head = np.empty(n_pairs + 1, dtype=np.intp)
   head[:-1], head[-1] = nodes[:-1], int(tail_mid[int(nodes[-2]), v_last])
   mids = mid[np.arange(n_pairs), head[:-1], head[1:]]
   expanded = np.empty(2 * n_pairs + 2, dtype=np.intp)
   expanded[0:2 * n_pairs + 1:2], expanded[1:2 * n_pairs + 1:2], expanded[-1] = head, mids, v_last
  else:
   mids = mid[np.arange(n_pairs), nodes[:-1], nodes[1:]]
   expanded = np.empty(2 * n_pairs + 1, dtype=np.intp)
   expanded[0::2], expanded[1::2] = nodes, mids
  nodes = expanded
 Q_out = np.ascontiguousarray(C_all[np.arange(N), nodes], dtype=np.float64)
 return (Q_out, nodes, best_cost)


def _pruned_shift_keep_cols(q_orig, v_orig, q_cand, s_ok, q_init_j, w_j, base_cost, need_full, *, C_orig=None, q_init_all=None, w_all=None, j_idx=None, j_thresh=None):
 """Trả về chỉ số cột ứng viên ±2π có khả năng đạt chi phí <= base_cost (loại nhánh cổ tay đối xứng ảo)."""
 if not bool(np.any(s_ok)):
  return np.empty(0, dtype=np.intp)
 if need_full or w_j <= 0.0:
  return np.flatnonzero(np.any(s_ok, axis=0))
 max_gap = math.sqrt(max(0.0, base_cost + 1e-05) / w_j) + 1e-09
 if j_thresh is not None:
  max_gap = min(max_gap, float(j_thresh) + 1e-09)
 closer0 = np.abs(q_cand[0] - q_init_j) < np.abs(q_orig[0] - q_init_j) - 1e-09
 if C_orig is not None and q_init_all is not None and w_all is not None and j_idx is not None:
  d0 = C_orig[0] - q_init_all[None, :]
  d0[:, j_idx] = q_cand[0] - q_init_j
  c0_ok = s_ok[0] & closer0 & (np.sum(w_all[None, :] * (d0 * d0), axis=1) <= base_cost + 1e-05)
 else:
  c0_ok = s_ok[0] & closer0 & (w_j * (q_cand[0] - q_init_j) ** 2 <= base_cost + 1e-05)
 keep_mask = c0_ok.copy()
 if len(q_orig) >= 2 and bool(np.any(s_ok)):
  q_lo = np.min(np.where(v_orig, q_orig, np.inf), axis=1)
  q_hi = np.max(np.where(v_orig, q_orig, -np.inf), axis=1)
  qs1, qs0 = q_cand[1:], q_cand[:-1]
  gap_in = np.where(qs1 < q_lo[:-1, None], q_lo[:-1, None] - qs1, np.where(qs1 > q_hi[:-1, None], qs1 - q_hi[:-1, None], 0.0))
  gap_out = np.where(qs0 < q_lo[1:, None], q_lo[1:, None] - qs0, np.where(qs0 > q_hi[1:, None], qs0 - q_hi[1:, None], 0.0))
  cand_in = s_ok[1:] & (gap_in <= max_gap)
  cand_out = s_ok[:-1] & (gap_out <= max_gap)
  maybe_cols = np.flatnonzero((~keep_mask) & (np.any(cand_in, axis=0) | np.any(cand_out, axis=0)))
  if len(maybe_cols):
   if C_orig is not None and j_thresh is not None and j_idx is not None:
    jt = float(j_thresh) + 1e-09
    other_j = [m for m in range(6) if m != j_idx]
    for col in maybe_cols:
     for rows, src_off, dst_off in ((np.flatnonzero(cand_in[:, col]), 0, 1), (np.flatnonzero(cand_out[:, col]), 1, 0)):
      if not len(rows):
       continue
      c_ref = C_orig[rows + src_off]
      v_ref = v_orig[rows + src_off]
      c_dst = C_orig[rows + dst_off, col]
      dq_j = np.abs(c_ref[:, :, j_idx] - q_cand[rows + dst_off, col][:, None])
      dq_o = np.max(np.abs(c_ref[:, :, other_j] - c_dst[:, None, other_j]), axis=2)
      if bool(np.any(v_ref & (dq_j <= max_gap) & (dq_o <= jt))):
       keep_mask[col] = True
       break
   else:
    keep_mask[maybe_cols] = True
 return np.flatnonzero(keep_mask)


def _viterbi_scan_with_shift_expand(Q_all, valid, w, j_thresh, pen_jump, pen_inv, cost0_fn, expand_fn, *, use_branch_tie=False, replace_invalid=False, fallback_all_b=False):
 act_b = np.flatnonzero(np.any(valid, axis=0))
 if len(act_b) == 0:
  if not fallback_all_b:
   return None
  act_b = np.arange(Q_all.shape[1], dtype=np.intp)
 Ca = np.ascontiguousarray(Q_all[:, act_b, :], dtype=np.float64)
 Va = np.ascontiguousarray(valid[:, act_b], dtype=bool)
 b_map, n_base = act_b, Ca.shape[1]
 def _run(C_m, V_m, bm):
  bt = np.where(bm[:, None] != bm[None, :], 1e-06, 0.0) if use_branch_tie else None
  return _viterbi_minplus_scan(C_m, V_m, cost0_fn(C_m[0], V_m[0]), w, j_thresh, pen_jump, pen_inv, branch_tie=bt, replace_invalid=replace_invalid)
 Q_base, nodes_base, base_cost = _run(Ca, Va, b_map)
 Ca, Va, b_map = expand_fn(Ca, Va, b_map, base_cost, bool(base_cost >= pen_jump * 0.5))
 if Ca.shape[1] == n_base:
  return (Q_base, b_map[nodes_base], base_cost)
 Q_path, nodes_act, total_cost = _run(Ca, Va, b_map)
 return (Q_path, b_map[nodes_act], total_cost)


def viterbi_ik_branch_select(Q_all, valid_mask=None, q0=None, weights=None, jump_thresh=None, _rad30=math.radians(30.0), _pi=math.pi):
 """Vectorized Viterbi multi-turn Dynamic Programming branch selector."""
 q_min_rad, q_max_rad, _q_home_v = _get_rad_limits()
 Q_arr = Q_all if isinstance(Q_all, np.ndarray) and Q_all.dtype == np.float64 else np.asarray(Q_all, dtype=np.float64)
 N = len(Q_arr)
 if N == 0:
  return (np.zeros((0, 6), dtype=np.float64), np.zeros(0, dtype=int), 0.0)
 B = Q_arr.shape[1]
 valid = np.ones((N, B), dtype=bool) if valid_mask is None else (valid_mask if isinstance(valid_mask, np.ndarray) and valid_mask.dtype == bool else np.asarray(valid_mask, dtype=bool))
 q_init = _q_home_v if q0 is None else (q0 if isinstance(q0, np.ndarray) and q0.dtype == np.float64 else np.asarray(q0, dtype=np.float64))
 w = np.array(_G_WEIGHTS, dtype=np.float64) if weights is None else np.asarray(weights, dtype=np.float64)
 j_thresh = _rad30 if jump_thresh is None else float(jump_thresh)
 PENALTY_JUMP, PENALTY_INVALID = 1000000.0, 1000000000.0
 def _cost0(c0, v0):
  d0 = c0 - q_init[None, :]
  c = np.sum(w[None, :] * (d0 * d0), axis=1)
  return np.where(v0, c, c + PENALTY_INVALID)
 def _expand_all(Ca, Va, b_map, base_cost, need_full):
  for j in range(6):
   lo_j, hi_j = float(q_min_rad[j]), float(q_max_rad[j])
   if hi_j - lo_j > _pi + 1e-09:
    Ca, Va, b_map = _expand_shift_candidates(Ca, Va, b_map, j, (-TWO_PI, TWO_PI), lo_j, hi_j, 1e-09, q_init, w, base_cost, need_full, j_thresh)
  return Ca, Va, b_map
 Q_path, chosen_indices, total_cost = _viterbi_scan_with_shift_expand(
  Q_arr, valid, w, j_thresh, PENALTY_JUMP, PENALTY_INVALID, _cost0, _expand_all, fallback_all_b=True,
 )
 _regularize_singular_wrist_path(Q_path, q_start=q_init)
 return (Q_path, chosen_indices, total_cost)
def ik_dls_step(q_rad, target_P_mm, target_R, *, lambda_max=0.08, sigma_thresh=0.06, q_home_rad=None):
 """Single-step wrist-singularity-robust Damped Least Squares + Null-space IK differential step."""
 from . import dh_thuan
 q, P_d, R_d = np.asarray(q_rad, dtype=np.float64).reshape(6).copy(), np.asarray(target_P_mm, dtype=np.float64).reshape(3), np.asarray(target_R, dtype=np.float64).reshape(3, 3)
 q_min_r, q_max_r, q_hm = _get_rad_limits()
 if not (np.all(np.isfinite(q)) and np.all(np.isfinite(P_d)) and np.all(np.isfinite(R_d))):
  q_s, z6 = np.clip(np.where(np.isfinite(q), q, q_hm), q_min_r, q_max_r), np.zeros(6, dtype=np.float64)
  return {'q_rad': q_s, 'q_deg': np.degrees(q_s), 'dq': z6, 'dq_task': z6, 'dq_null': z6, 'sigma_min': 0.0, 'lambda_val': 0.0, 'pos_err_mm': 0.0, 'rot_err_rad': 0.0, 'near_singularity': True}
 F = dh_thuan.fk_all(q)
 R_cur, p_cur = F[6, :3, :3], F[6, :3, 3]
 dp, R_rel = P_d - p_cur, R_d @ R_cur.T
 theta_r = math.acos(min(1.0, max(-1.0, 0.5 * (float(np.trace(R_rel)) - 1.0))))
 skew_vec = np.array([R_rel[2, 1] - R_rel[1, 2], R_rel[0, 2] - R_rel[2, 0], R_rel[1, 0] - R_rel[0, 1]], dtype=np.float64)
 if theta_r < 1e-06: e_R = 0.5 * skew_vec
 elif theta_r < math.pi - 1e-04: e_R = (theta_r / (2.0 * math.sin(theta_r))) * skew_vec
 else:
  M_sym = 0.5 * (R_rel + np.eye(3, dtype=np.float64))
  axis_u = M_sym[:, int(np.argmax(np.diag(M_sym)))].copy()
  axis_n = float(np.linalg.norm(axis_u))
  e_R = theta_r * (axis_u / axis_n if axis_n > 1e-12 else np.array([1.0, 0.0, 0.0], dtype=np.float64))
 L_char = 50.0
 dx_sc = np.concatenate((dp / L_char, e_R))
 err2, sin_q5, q_jac_eval = float(np.dot(dx_sc, dx_sc)), abs(math.sin(float(q[4]))), q
 if sin_q5 < 1e-05 and err2 > 1e-10:
  q_jac_eval = q.copy()
  q_jac_eval[4] += 0.001 if q_jac_eval[4] >= 0.0 else -0.001
 J_sc = dh_thuan.jacobian_6dof(q_jac_eval)
 J_sc[:3, :] *= (1000.0 / L_char)
 U, S, Vt = np.linalg.svd(J_sc, full_matrices=False)
 sigma_min, s_th, wrist_cone = (float(S[-1]) if len(S) else 0.0), max(float(sigma_thresh), 1e-12), 0.08715574274765817
 near_sing = (sigma_min < s_th) or (sin_q5 < wrist_cone)
 if near_sing:
  ratio = min(1.0, max(0.0, min(sigma_min / s_th, sin_q5 / wrist_cone)))
  lam2 = min((float(lambda_max) ** 2) * (1.0 - ratio * ratio), max(1e-10, 0.5 * err2))
 else: lam2 = 0.0
 J_sharp = (Vt.T * (S / (S * S + lam2 + 1e-18))) @ U.T
 dq_task = J_sharp @ dx_sc
 if near_sing:
  q_ref = q_hm if q_home_rad is None else np.asarray(q_home_rad, dtype=np.float64).reshape(6)
  dq_null = (np.eye(6, dtype=np.float64) - (J_sharp @ J_sc)) @ (0.25 * min(1.0, float(np.linalg.norm(dx_sc))) * (q_ref - q))
 else: dq_null = np.zeros(6, dtype=np.float64)
 dq = dq_task + dq_null
 if (max_dq := float(np.max(np.abs(dq)))) > 0.35: dq = dq * (0.35 / max_dq)
 q_next = np.clip(q + (dq if np.all(np.isfinite(dq)) else 0.0), q_min_r, q_max_r)
 return {'q_rad': q_next, 'q_deg': np.degrees(q_next), 'dq': q_next - q, 'dq_task': dq_task, 'dq_null': dq_null, 'sigma_min': sigma_min, 'lambda_val': math.sqrt(max(0.0, lam2)), 'pos_err_mm': float(np.linalg.norm(dp)), 'rot_err_rad': float(np.linalg.norm(e_R)), 'near_singularity': bool(near_sing)}
_MANIP_NORM_REF_CACHE = {}


def compute_manipulability_batch(Q_rad, *, degrees=False, normalize=True, jacobian_batch=None, out=None):
 """Tính vector hóa chỉ số khả thao tác Yoshikawa chuẩn hóa w(q)=sqrt(max(0,det(J*J^T))) (< 2 ms cho 2000 mẫu)."""
 from . import dh_thuan
 Q_arr = np.asarray(Q_rad, dtype=np.float64)
 is_1d = Q_arr.ndim == 1
 Q_in = dh_thuan._as_q_rad_2d(Q_arr)
 if Q_in.size > 0 and not np.all(np.isfinite(Q_in)): raise ValueError('Q_rad chứa giá trị NaN hoặc Inf không hợp lệ')
 if degrees: Q_in = np.radians(Q_in)
 J_use = dh_thuan.jacobian_6dof_batch(Q_in) if jacobian_batch is None else np.asarray(jacobian_batch, dtype=np.float64)
 w = dh_thuan.yoshikawa_manipulability_batch(Q_in, J_batch=J_use, out=out)
 if jacobian_batch is not None and len(J_use) > 0 and float(np.max(np.abs(J_use[:, :3, :]))) > 5.0: w *= 1e-09
 if normalize:
  dh_key = (tuple(float(v) for v in dh_thuan.A_MM), tuple(float(v) for v in dh_thuan.D_MM))
  if (w_ref := _MANIP_NORM_REF_CACHE.get(dh_key)) is None:
   _, _, q_h_rad = _get_rad_limits()
   w_h = float(dh_thuan.yoshikawa_manipulability_batch(q_h_rad[None, :], J_batch=dh_thuan.jacobian_6dof_batch(q_h_rad))[0])
   w_ref = w_h if w_h > 1e-12 else 1.0
   lru_put(_MANIP_NORM_REF_CACHE, dh_key, w_ref, 16)
  w /= w_ref
 return float(w[0]) if is_1d and out is None else w


def _refresh_dh_constants():
 """Đồng bộ nguyên tử các hằng số giải tích 8 nhánh IK khi thay đổi hồ sơ DH / chiều dài bút d6."""
 from . import thong_so_robot as _ts
 _sync_dh_geom(_ts.A_MM, _ts.D_MM)
 _MANIP_NORM_REF_CACHE.clear()


_LAZY_RAD_ATTRS = frozenset(('Q_MIN', 'Q_MAX', '_Q_HOME_RAD_ARR'))
def __getattr__(name):
 if name in ('Q_MIN', 'Q_MAX', '_Q_HOME_RAD_ARR'):
  _get_rad_limits()
  return globals()[name]
 raise AttributeError(f'module {__name__!r} has no attribute {name!r}')
def __dir__():
 return sorted(set(globals()) | _LAZY_RAD_ATTRS)
