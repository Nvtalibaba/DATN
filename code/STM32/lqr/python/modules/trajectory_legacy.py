# v513-slim
"""Excel D2 trajectory parser, SE(3) spatial resampler, and legacy kinematics helpers."""
import hashlib
import math
import os
import re
import struct
from pathlib import Path
from .thong_so_robot import (
 Q_HOME_DO, Q_HOME_RAD as _TS_Q_HOME_RAD, DEG_TO_RAD,
 FIRMWARE_MAX_ACCEL_HZ_S as _TL_PLANNING_ACCEL_LIMIT,
 JOINT_REF_INERTIA_KGM2 as _TS_JOINT_REF_INERTIA_KGM2,
 HARMONIC_F_NOM_HZ as _TS_HARMONIC_F_NOM_HZ,
 HARMONIC_ZETA as _TS_HARMONIC_ZETA,
 make_lazy_np, suppress, LazyMod, lru_get as _lru_get, lru_put as _lru_put, get_q_limit_arrays,
)

_LAZY_NP_READY = False
def _ensure_np():
 global _LAZY_NP_READY, np, PointArray, Q_HOME_DEFAULT, Q_NHA, Q_HOME_RAD, RPY_DEFAULT, R_DEFAULT_3X3
 if _LAZY_NP_READY: return np
 import numpy as _np
 globals()['np'] = _np
 class PointArray(_np.ndarray):
  """NumPy array with safe truth-value evaluation."""
  def __new__(cls, arr): return _np.asarray(arr).view(cls)
  def __bool__(self): return bool(self.item()) if self.ndim == 0 else len(self) > 0
 q_home_def = _np.asarray(Q_HOME_DO, dtype=_np.float64)
 q_home_rad = _np.asarray(_TS_Q_HOME_RAD, dtype=_np.float64)
 rpy_def = _np.array([180.0, 0.0, 0.0], dtype=_np.float64)
 r_def = _np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], dtype=_np.float64)
 for arr in (q_home_def, q_home_rad, rpy_def, r_def): arr.setflags(write=False)
 globals().update(PointArray=PointArray, Q_HOME_DEFAULT=q_home_def, Q_NHA=q_home_def, Q_HOME_RAD=q_home_rad, RPY_DEFAULT=rpy_def, R_DEFAULT_3X3=r_def)
 _LAZY_NP_READY = True
 return _np
np = make_lazy_np(globals(), _ensure_np)
nghich = LazyMod(f'{__package__}.dh_nghich' if __package__ else 'dh_nghich')
_CACHE_D2_RESAMPLED, _CACHE_EXCEL_WORKBOOK_PARSER, _MAX_LRU_CACHE_ENTRIES, _L_ROT_MM_PER_RAD = {}, {}, 16, 180.0 / math.pi
_UNIT_SFX = r'(?:\s*\(\s*(?:deg|degrees?|rad|radians?|°|độ|do)\s*\)|\s*\[\s*(?:deg|degrees?|rad|radians?|°|độ|do)\s*\]|_(?:deg|degrees?|rad|radians?|do))?'
_RE_COL_MAP = {
 'x': re.compile(r'^(?:x|pos_x|px)(?:\s*\(\s*mm\s*\)|\s*\[\s*mm\s*\]|_mm)?$', re.IGNORECASE),
 'y': re.compile(r'^(?:y|pos_y|py)(?:\s*\(\s*mm\s*\)|\s*\[\s*mm\s*\]|_mm)?$', re.IGNORECASE),
 'z': re.compile(r'^(?:z|pos_z|pz)(?:\s*\(\s*mm\s*\)|\s*\[\s*mm\s*\]|_mm)?$', re.IGNORECASE),
 'rx': re.compile(rf'^(?:roll|rx|goc[_\s]*roll|phi){_UNIT_SFX}$', re.IGNORECASE),
 'ry': re.compile(rf'^(?:pitch|ry|goc[_\s]*pitch|theta){_UNIT_SFX}$', re.IGNORECASE),
 'rz': re.compile(rf'^(?:yaw|rz|y_rot|psi|goc[_\s]*yaw){_UNIT_SFX}$', re.IGNORECASE),
}
_RE_SINGLE_RPY = tuple((re.compile(rf'^{c}{_UNIT_SFX}$', re.IGNORECASE), c.upper()) for c in ('r', 'p', 'y'))
_RE_RAD_UNIT = re.compile(r'(?:\(\s*rad(?:ians?)?\s*\)|\[\s*rad(?:ians?)?\s*\]|_rad(?:ians?)?)\s*$', re.IGNORECASE)
_RE_ORIENT_PREFIX = re.compile(r'^(?:roll|pitch|yaw|rx|ry|rz|goc[_\s]*(?:roll|pitch|yaw))(?:\b|[\s_(\[])', re.IGNORECASE)
_RE_KNOWN_META_COL = re.compile(
 r'^(?:stt|id|index|point_index|no|note|notes|ghi[\s_]*chu|ghi[\s_]*chú|comment|comments|remark|remarks|'
 r'(?:time|t|dt)(?:_(?:s|sec|ms|us)|\s*\(\s*(?:s|sec|ms|us|µs)\s*\)|\s*\[\s*(?:s|sec|ms|us|µs)\s*\])?|'
 r'label|desc|description|mo[\s_]*ta|mô[\s_]*tả|color|colour|stroke|stroke_id|pen|z_lift|feed|speed|v|event|character|char)$',
 re.IGNORECASE,
)
class LoiNhap(ValueError):
 """Lỗi do thông số nhập vào không hợp lệ."""
def _clone_cached_dict(d):
 _np = _ensure_np()
 return {k: (PointArray(_np.array(v, copy=True)) if isinstance(v, PointArray) else v.copy() if isinstance(v, _np.ndarray) else list(v) if isinstance(v, list) else _clone_cached_dict(v) if isinstance(v, dict) else v) for k, v in d.items()}
def _cs0_f(a, _np=None):
 _n = _ensure_np() if _np is None else _np
 out = _n.empty(len(a) + 1, dtype=_n.float64)
 out[0] = 0.0
 _n.cumsum(a, out=out[1:])
 return out
def _parse_spacing_mm(val, label='Khoảng cách bước d'):
 if val is None or isinstance(val, bool): raise LoiNhap(f'{label} phải là số dương (mm)')
 try: s = float(val.strip().replace(',', '.')) if isinstance(val, str) else float(val)
 except (TypeError, ValueError, OverflowError) as exc: raise LoiNhap(f'{label} phải là số dương (mm)') from exc
 if not math.isfinite(s) or s <= 0.0: raise LoiNhap(f'{label} phải là số dương (mm)')
 return s
def _resolve_excel_path(duong_dan):
 if duong_dan is None or isinstance(duong_dan, bool) or not isinstance(duong_dan, (str, os.PathLike)): raise LoiNhap('Đường dẫn tệp Excel không hợp lệ hoặc để trống')
 s_raw = os.fspath(duong_dan)
 if isinstance(s_raw, bytes): s_raw = s_raw.decode('utf-8', errors='replace')
 if not s_raw.strip(): raise LoiNhap('Đường dẫn tệp Excel không được để trống')
 try: abs_p = str(Path(s_raw).resolve())
 except (TypeError, ValueError, OSError) as exc: raise LoiNhap(f'Đường dẫn tệp Excel không hợp lệ: {exc}') from exc
 if os.path.isdir(abs_p): raise LoiNhap(f'Đường dẫn là thư mục, cần chọn tệp Excel (.xlsx): {duong_dan}')
 if not os.path.exists(abs_p): raise LoiNhap(f'Không mở được Excel: không tìm thấy tệp {duong_dan}')
 return abs_p
def _effective_rpy_delta_deg(r0, r1):
 """Euler delta (deg): unwrap ±180° principal wraps while preserving intentional >=180° multi-turn."""
 out, is_mt = [0.0, 0.0, 0.0], False
 for a in range(3):
  v0, v1 = float(r0[a]), float(r1[a])
  d = v1 - v0
  if abs(d) > 180.0 + 1e-09 and abs(v0) <= 180.0 + 1e-09 and abs(v1) <= 180.0 + 1e-09 and (v0 * v1 < 0.0):
   d = (d + 180.0) % 360.0 - 180.0
  if abs(d) >= 180.0 - 1e-09: is_mt = True
  out[a] = d
 return out, is_mt
def _closest_equivalent_rpy(cur_deg, target_deg, _np=None):
 _np = _ensure_np() if _np is None else _np
 r, p, y = float(target_deg[0]), float(target_deg[1]), float(target_deg[2])
 c1 = _np.array([r, p, y], dtype=_np.float64)
 c2 = _np.array([r + 180.0, 180.0 - p if p >= 0.0 else -180.0 - p, y + 180.0], dtype=_np.float64)
 s1, s2 = c1 + 360.0 * _np.rint((cur_deg - c1) / 360.0), c2 + 360.0 * _np.rint((cur_deg - c2) / 360.0)
 return s1 if float(_np.sum((s1 - cur_deg) ** 2)) <= float(_np.sum((s2 - cur_deg) ** 2)) else s2
def _rpy_to_unit_quats(rpy_deg):
 """Convert (N, 3) extrinsic XYZ Roll-Pitch-Yaw degrees to sign-continuous unit quaternions (N, 4)."""
 _np = _ensure_np()
 half = _np.radians(_np.asarray(rpy_deg, dtype=_np.float64)) * 0.5
 cx, sx, cy, sy, cz, sz = _np.cos(half[:, 0]), _np.sin(half[:, 0]), _np.cos(half[:, 1]), _np.sin(half[:, 1]), _np.cos(half[:, 2]), _np.sin(half[:, 2])
 q = _np.column_stack((cz * cy * cx + sz * sy * sx, cz * cy * sx - sz * sy * cx, cz * sy * cx + sz * cy * sx, sz * cy * cx - cz * sy * sx))
 q /= _np.maximum(_np.linalg.norm(q, axis=1), 1e-15)[:, None]
 for k in range(1, len(q)):
  if float(_np.dot(q[k - 1], q[k])) < 0.0: q[k] = -q[k]
 return q
def _so3_segment_angles_rad(rpy_deg):
 """Shortest-path geodesic SO(3) angle (rad) between consecutive RPY rows."""
 _np = _ensure_np()
 rpy_in = _np.asarray(rpy_deg, dtype=_np.float64)
 if len(rpy_in) < 2 or _np.allclose(rpy_in, rpy_in[0], atol=1e-12, rtol=0.0):
  return _np.zeros(max(0, len(rpy_in) - 1), dtype=_np.float64)
 qk = _rpy_to_unit_quats(rpy_in)
 return 2.0 * _np.arccos(_np.clip(_np.abs(_np.sum(qk[:-1] * qk[1:], axis=1)), 0.0, 1.0))
def _se3_segment_lengths_and_arc(P_arr, rpy_deg):
 """Coupled SE(3) step length ds_eff = sqrt(||dP||^2 + (L_rot * dtheta)^2)."""
 _np = _ensure_np()
 p_in, rpy_in = _np.asarray(P_arr, dtype=_np.float64), _np.asarray(rpy_deg, dtype=_np.float64)
 dp_norm, dtheta = _np.linalg.norm(_np.diff(p_in, axis=0), axis=1), _so3_segment_angles_rad(rpy_in)
 for i in range(len(dtheta)):
  de, is_mt = _effective_rpy_delta_deg(rpy_in[i], rpy_in[i + 1])
  if is_mt:
   ns = max(2, int(math.ceil(max(abs(x) for x in de) / 90.0)))
   dtheta[i] = float(_np.sum(_so3_segment_angles_rad(rpy_in[i][None, :] + _np.linspace(0.0, 1.0, ns + 1)[:, None] * _np.asarray(de, dtype=_np.float64)[None, :])))
 ds_eff = dp_norm if _np.all(dtheta <= 1e-12) else _np.hypot(dp_norm, _L_ROT_MM_PER_RAD * dtheta)
 return ds_eff, _cs0_f(ds_eff, _np), dtheta
def _quat_mul_batch(qa, qb, _np):
 aw, ax, ay, az = qa[:, 0], qa[:, 1], qa[:, 2], qa[:, 3]
 bw, bx, by, bz = qb[:, 0], qb[:, 1], qb[:, 2], qb[:, 3]
 return _np.column_stack((
  aw * bw - ax * bx - ay * by - az * bz,
  aw * bx + ax * bw + ay * bz - az * by,
  aw * by - ax * bz + ay * bw + az * bx,
  aw * bz + ax * by - ay * bx + az * bw,
 ))
def _so3_exp_vec_batch(rotvec, _np):
 theta = _np.linalg.norm(rotvec, axis=1)
 half, small = 0.5 * theta, theta < 1e-08
 scale = _np.where(small, 0.5 - (theta * theta) / 48.0, _np.sin(half) / _np.where(small, 1.0, theta))
 return _np.column_stack((_np.cos(half), rotvec * scale[:, None]))
def _interp_quats_so3_c2(c_arr, arc_exp, q_knots, _np, corner_rad=0.6108652381980153):
 n_k = len(q_knots)
 q_al = q_knots.copy()
 for i in range(1, n_k):
  if float(_np.dot(q_al[i - 1], q_al[i])) < 0.0: q_al[i] = -q_al[i]
 q_conj = q_al[:-1] * _np.array([1.0, -1.0, -1.0, -1.0])
 q_rel = _quat_mul_batch(q_conj, q_al[1:], _np)
 neg_r = q_rel[:, 0] < 0.0
 if _np.any(neg_r): q_rel[neg_r] = -q_rel[neg_r]
 vn = _np.linalg.norm(q_rel[:, 1:], axis=1)
 ang = 2.0 * _np.arctan2(vn, _np.clip(q_rel[:, 0], -1.0, 1.0))
 sm = vn < 1e-10
 d_phi = _np.where(sm[:, None], 2.0 * q_rel[:, 1:], q_rel[:, 1:] * (ang / _np.where(sm, 1.0, vn))[:, None])
 h = _np.maximum(_np.diff(arc_exp), 1e-12)
 sec = d_phi / h[:, None]
 tri_a, tri_b, tri_c, rhs = _np.zeros(n_k), _np.empty(n_k), _np.zeros(n_k), _np.empty((n_k, 3))
 tri_b[0], tri_c[0], rhs[0] = 2.0, 1.0, 3.0 * sec[0]
 tri_a[1:-1], tri_b[1:-1], tri_c[1:-1] = h[1:], 2.0 * (h[:-1] + h[1:]), h[:-1]
 rhs[1:-1] = 3.0 * (h[1:, None] * sec[:-1] + h[:-1, None] * sec[1:])
 tri_a[-1], tri_b[-1], rhs[-1] = 1.0, 2.0, 3.0 * sec[-1]
 from .trajectory import _solve_tridiagonal_6ch as _solve_tri
 tang = _solve_tri(tri_a[:, None], tri_b[:, None], tri_c[:, None], rhs, use_thomas=True)
 for i in range(1, n_k - 1):
  n0, n1 = float(_np.linalg.norm(d_phi[i - 1])), float(_np.linalg.norm(d_phi[i]))
  if n0 <= 1e-09 or n1 <= 1e-09 or math.acos(float(_np.clip(_np.dot(d_phi[i - 1], d_phi[i]) / (n0 * n1), -1.0, 1.0))) > corner_rad:
   tang[i] = 0.0
   continue
  for c_ax in range(3):
   s0, s1 = float(sec[i - 1, c_ax]), float(sec[i, c_ax])
   tang[i, c_ax] = 0.0 if s0 * s1 <= 0.0 else math.copysign(min(abs(float(tang[i, c_ax])), 3.0 * min(abs(s0), abs(s1))), s0)
 for end_i, sec_i in ((0, 0), (n_k - 1, n_k - 2)):
  for c_ax in range(3):
   sc = float(sec[sec_i, c_ax])
   tang[end_i, c_ax] = 0.0 if float(tang[end_i, c_ax]) * sc <= 0.0 else math.copysign(min(abs(float(tang[end_i, c_ax])), 2.5 * abs(sc)), sc)
 idx = _np.clip(_np.searchsorted(arc_exp, c_arr, side='right') - 1, 0, n_k - 2)
 h_seg = h[idx]
 u = _np.clip((c_arr - arc_exp[idx]) / h_seg, 0.0, 1.0)
 u2, u3 = u * u, u * u * u
 omega_l = ((u3 - 2.0 * u2 + u) * h_seg)[:, None] * tang[idx] + (-2.0 * u3 + 3.0 * u2)[:, None] * d_phi[idx] + ((u3 - u2) * h_seg)[:, None] * tang[idx + 1]
 qi = _quat_mul_batch(q_al[idx], _so3_exp_vec_batch(omega_l, _np), _np)
 qi /= _np.maximum(_np.linalg.norm(qi, axis=1), 1e-15)[:, None]
 return qi, idx, u
def _slerp_rpy_degrees(c, arc, RPY_input):
 """SO(3) Geodesic shortest-path Quaternion SLERP + C2 Lie-algebra so(3) for variable RPY (extrinsic XYZ degrees)."""
 _np = _ensure_np()
 rpy_in, c_arr = _np.asarray(RPY_input, dtype=_np.float64), _np.asarray(c, dtype=_np.float64)
 m_out = len(c_arr)
 if m_out == 0: return _np.zeros((0, 3), dtype=_np.float64)
 if _np.allclose(rpy_in, rpy_in[0], atol=1e-12, rtol=0.0): return _np.broadcast_to(rpy_in[0], (m_out, 3)).copy()
 arc_arr = _np.asarray(arc, dtype=_np.float64)
 exp_a, exp_r, has_mt = [float(arc_arr[0])], [rpy_in[0].tolist()], False
 for i in range(len(rpy_in) - 1):
  de, is_mt = _effective_rpy_delta_deg(rpy_in[i], rpy_in[i + 1])
  if is_mt:
   has_mt, ns = True, max(2, int(math.ceil(max(abs(x) for x in de) / 90.0)))
   a0, da, r0 = float(arc_arr[i]), float(arc_arr[i + 1] - arc_arr[i]), rpy_in[i]
   for ms in range(1, ns):
    fr = ms / float(ns)
    exp_a.append(a0 + fr * da)
    exp_r.append([float(r0[j]) + fr * de[j] for j in range(3)])
  exp_a.append(float(arc_arr[i + 1]))
  exp_r.append(rpy_in[i + 1].tolist())
 arc_exp, rpy_exp = (_np.asarray(exp_a, dtype=_np.float64), _np.asarray(exp_r, dtype=_np.float64)) if has_mt else (arc_arr, rpy_in)
 qk = _rpy_to_unit_quats(rpy_exp)
 if len(qk) >= 3 and (not has_mt) and _np.all(_np.abs(rpy_exp[:, 1]) < 89.5):
  qi, idx, tau = _interp_quats_so3_c2(c_arr, arc_exp, qk, _np)
 else:
  idx = _np.clip(_np.searchsorted(arc_exp, c_arr, side='right') - 1, 0, max(0, len(arc_exp) - 2))
  tau = _np.clip((c_arr - arc_exp[idx]) / _np.maximum(arc_exp[idx + 1] - arc_exp[idx], 1e-15), 0.0, 1.0)
  q0, q1 = qk[idx], qk[idx + 1].copy()
  dots = _np.sum(q0 * q1, axis=1)
  if _np.any(neg := dots < 0.0): q1[neg], dots[neg] = -q1[neg], -dots[neg]
  omega = _np.arccos(_np.clip(dots, -1.0, 1.0))
  sin_o = _np.sin(omega)
  small = sin_o < 1e-07
  sin_s = _np.where(small, 1.0, sin_o)
  qi = _np.where(small, 1.0 - tau, _np.sin((1.0 - tau) * omega) / sin_s)[:, None] * q0 + _np.where(small, tau, _np.sin(tau * omega) / sin_s)[:, None] * q1
  qi /= _np.maximum(_np.linalg.norm(qi, axis=1), 1e-15)[:, None]
 from .trajectory import _quat_to_rpy_deg_cont_scalar as _q2rpy_s
 rpy_exp_u = _np.degrees(_np.unwrap(_np.radians(rpy_exp), axis=0))
 rpy_ref = rpy_exp_u[idx] + tau[:, None] * (rpy_exp_u[idx + 1] - rpy_exp_u[idx])
 rpy_deg = _np.empty((m_out, 3), dtype=_np.float64)
 prev = (float(rpy_exp_u[0, 0]), float(rpy_exp_u[0, 1]), float(rpy_exp_u[0, 2]))
 for k, (qk, rk) in enumerate(zip(qi.tolist(), rpy_ref.tolist())):
  ctr = rk if max(abs(rk[0] - prev[0]), abs(rk[1] - prev[1]), abs(rk[2] - prev[2])) >= 171.0 else prev
  prev = _q2rpy_s(qk[0], qk[1], qk[2], qk[3], ctr[0], ctr[1], ctr[2])
  rpy_deg[k] = prev
 if abs(float(c_arr[0] - arc_arr[0])) <= 1e-09: rpy_deg[0] = rpy_in[0]
 if m_out > 1 and abs(float(c_arr[-1] - arc_arr[-1])) <= 1e-09 and abs(abs(float(rpy_deg[-1, 1])) - 90.0) > 1e-04 and float(_np.max(_np.abs((ce := _closest_equivalent_rpy(rpy_deg[-1], rpy_in[-1], _np)) - rpy_deg[-1]))) < 1.0:
  rpy_deg[-1] = ce
 return rpy_deg
def giai_ik(P, RPY, q0_do=None):
 """Giải IK toàn bộ quỹ đạo với chuỗi nghiệm liên tục (dh_nghich.ik_lien_tuc)."""
 _np = _ensure_np()
 q0_rad = Q_HOME_RAD if q0_do is None else _np.radians(q0_do)
 rpy_arr = _np.asarray(RPY, dtype=_np.float64)
 Rs = [R_DEFAULT_3X3] * len(rpy_arr) if (rpy_arr.ndim == 2 and len(rpy_arr) > 0 and _np.all(_np.abs(rpy_arr - RPY_DEFAULT) < 1e-06)) else nghich.rpy_sang_R_nhieu(rpy_arr * DEG_TO_RAD).tolist()
 return nghich.ik_lien_tuc(Rs, _np.asarray(P, dtype=_np.float64), q0_rad)
def _bao_loi_ik(t, P, loi, nhay):
 """Chuyển lỗi IK ngoài vùng hoạt động hoặc nhảy nhánh sang LoiNhap."""
 if loi:
  dong = [f'{len(loi)}/{len(P)} điểm ngoài vùng hoạt động của robot:'] + [
   f'  điểm {k + 1} (' + (f't = {t[k]:.3f} s, ' if t is not None else '') + f'x y z = {P[k, 0]:.1f} {P[k, 1]:.1f} {P[k, 2]:.1f} mm): {ly}' for k, ly in loi[:8]
  ]
  if len(loi) > 8: dong.append(f'  ... và {len(loi) - 8} điểm khác')
  raise LoiNhap('\n'.join(dong))
 if nhay:
  raise LoiNhap('\n'.join(['Không có nghiệm IK liên tục: dù chọn nhánh nào, robot cũng phải nhảy tư thế đột ngột:'] + nghich.mo_ta_nhay(nhay, t) + ['Quỹ đạo buộc khớp vượt giới hạn hoặc đi qua điểm kỳ dị: dời quỹ đạo, đổi góc quay khâu cuối.']))
def _dedup_pose_rows(p_arr, ori_arr=None, *, pos_tol=1e-09, ori_tol=1e-07, ori_mode='so3', check_mt=False, keep_last=False, _np=None):
 """Lọc chỉ số các điểm (P, RPY/R) trùng lặp liên tiếp; trả về (keep_idx | None, dup_idx)."""
 _n = _ensure_np() if _np is None else _np
 n = len(p_arr)
 if n < 2: return None, []
 pos_sq_lim = pos_tol * pos_tol
 dp = _n.diff(p_arr, axis=0)
 if not _n.any(dp[:, 0] ** 2 + dp[:, 1] ** 2 + dp[:, 2] ** 2 <= pos_sq_lim): return None, []
 def _is_dup(a, b):
  if float(_n.sum((p_arr[a] - p_arr[b]) ** 2)) > pos_sq_lim: return False
  if ori_arr is None: return True
  if ori_mode == 'allclose': return bool(_n.allclose(ori_arr[a], ori_arr[b], atol=1e-09, rtol=0.0))
  if ori_mode == 'rpy_deg': return float(_n.max(_n.abs(((ori_arr[a] - ori_arr[b] + 180.0) % 360.0) - 180.0))) <= ori_tol
  return (not (check_mt and _effective_rpy_delta_deg(ori_arr[b], ori_arr[a])[1])) and float(_so3_segment_angles_rad(_n.vstack((ori_arr[b], ori_arr[a])))[0]) <= ori_tol
 keep, dups = [0], []
 stop = n - 1 if keep_last else n
 for k in range(1, stop):
  if _is_dup(k, keep[-1]): dups.append(k)
  else: keep.append(k)
 if keep_last:
  while len(keep) >= 2 and _is_dup(n - 1, keep[-1]): dups.append(keep.pop())
  keep.append(n - 1)
 return (keep if len(keep) < n else None), dups
def _validate_and_dedup_d2_input(P_input, RPY_input, source_rows, _np):
 if P_input is None or RPY_input is None or source_rows is None: raise LoiNhap('Quỹ đạo d1 cần ít nhất 2 điểm XYZ/RPY hợp lệ')
 try: P_arr, RPY_arr, n_rows = _np.asarray(P_input, dtype=_np.float64), _np.asarray(RPY_input, dtype=_np.float64), len(source_rows)
 except (TypeError, ValueError) as exc: raise LoiNhap('Quỹ đạo d1 cần ít nhất 2 điểm XYZ/RPY hợp lệ') from exc
 if P_arr.ndim != 2 or P_arr.shape[1] != 3 or len(P_arr) < 2 or RPY_arr.shape != P_arr.shape or n_rows != len(P_arr):
  raise LoiNhap('Quỹ đạo d1 cần ít nhất 2 điểm XYZ/RPY hợp lệ')
 if len(P_arr) > 30001: raise LoiNhap('Excel d1 có quá 30001 điểm; vượt giới hạn 30000 đoạn truyền một lượt')
 if not _np.all(_np.isfinite(P_arr)) or not _np.all(_np.isfinite(RPY_arr)): raise LoiNhap('Điểm d1 có tọa độ hoặc góc không hữu hạn')
 keep, _ = _dedup_pose_rows(P_arr, RPY_arr, check_mt=True, _np=_np)
 if keep is not None:
  P_arr, RPY_arr, source_rows = P_arr[keep], RPY_arr[keep], [source_rows[k] for k in keep]
  if len(P_arr) < 2: raise LoiNhap('Quỹ đạo d1 cần ít nhất 2 điểm XYZ/RPY phân biệt hợp lệ')
 return P_arr, RPY_arr, source_rows
def tao_d1_theo_buoc(P_input, RPY_input, source_rows, spacing=None, *, sample_count=None):
 """Lấy mẫu SE(3) bước cố định spacing (mm) hoặc theo số điểm sample_count, bảo toàn góc gập sắc và đầu/cuối."""
 _np = _ensure_np()
 by_count = spacing is None
 if not by_count:
  spacing = _parse_spacing_mm(spacing, 'Khoảng cách điểm d1')
 P_input, RPY_input, source_rows = _validate_and_dedup_d2_input(P_input, RPY_input, source_rows, _np)
 tol, cache_key = (1e-08 if by_count else max(1e-08, spacing * 1e-08)), None
 if not by_count:
  try:
   from . import thong_so_robot as _tsr_c
   p_c, rpy_c, rows_c = _np.ascontiguousarray(P_input, dtype=_np.float64), _np.ascontiguousarray(RPY_input, dtype=_np.float64), _np.ascontiguousarray(source_rows, dtype=_np.int64)
   h_d2 = hashlib.blake2b(digest_size=16)
   h_d2.update(struct.pack('<QQd12d', len(p_c), len(rows_c), float(spacing), *_tsr_c.A_MM, *_tsr_c.D_MM))
   for arr_b in (p_c, rpy_c, rows_c): h_d2.update(memoryview(arr_b).cast('B'))
   cache_key = h_d2.digest()
   cached = _lru_get(_CACHE_D2_RESAMPLED, cache_key)
   if isinstance(cached, dict):
    res_hit = _clone_cached_dict(cached)
    res_hit.update(input_P=PointArray(P_input), input_RPY=PointArray(RPY_input), input_rows=list(source_rows))
    return res_hit
  except Exception:
   cache_key = None
 _arc_euclid = lambda p_arr: _cs0_f(_np.linalg.norm(_np.diff(p_arr, axis=0), axis=1), _np)
 def _march_euclid(path, path_arc):
  pts_l, arc_l, n_pts, end_a = path.tolist(), path_arc.tolist(), len(path), float(path_arc[-1])
  px, py, pz = pts_l[0]
  pos, smp, c, j, d_sq, on_seg = [0.0], [[px, py, pz]], 0.0, 1, spacing * spacing, True
  def _push(cv, pt):
   pos.append(cv)
   smp.append(pt)
   if len(smp) > 30001: raise LoiNhap('Quỹ đạo chia lại vượt 30001 điểm; tăng bước mm')
  while j < n_pts:
   bx, by, bz = pts_l[j]
   dx, dy, dz = bx - px, by - py, bz - pz
   d2 = dx * dx + dy * dy + dz * dz
   if on_seg and d2 >= d_sq:
    db = math.sqrt(d2)
    m = max(1, int((db - 1e-12) // spacing))
    if len(smp) + m > 30001: raise LoiNhap('Quỹ đạo chia lại vượt 30001 điểm; tăng bước mm')
    inv, astep = spacing / db, spacing * ((arc_l[j] - c) / db)
    sx, sy, sz, done_e = dx * inv, dy * inv, dz * inv, False
    for k in range(1, m + 1):
     ck = c + k * astep
     pos.append(ck)
     smp.append([px + k * sx, py + k * sy, pz + k * sz])
     if end_a - ck <= tol:
      c, (px, py, pz), done_e = ck, smp[-1], True
      break
    if done_e: break
    c, px, py, pz = c + m * astep, px + m * sx, py + m * sy, pz + m * sz
    if end_a - c <= tol: break
    continue
   apex = None
   while j < n_pts:
    bx, by, bz = pts_l[j]
    d2c = (bx - px) ** 2 + (by - py) ** 2 + (bz - pz) ** 2
    if d2c >= d_sq: break
    if apex is None and 0 < j < n_pts - 1 and arc_l[j] > c + tol and d2c > 1e-18:
     (ax0, ay0, az0), (nx0, ny0, nz0) = pts_l[j - 1], pts_l[j + 1]
     e1x, e1y, e1z, e2x, e2y, e2z = bx - ax0, by - ay0, bz - az0, nx0 - bx, ny0 - by, nz0 - bz
     n1, n2 = e1x * e1x + e1y * e1y + e1z * e1z, e2x * e2x + e2y * e2y + e2z * e2z
     if n1 > 1e-18 and n2 > 1e-18 and (d12 := e1x * e2x + e1y * e2y + e1z * e2z) < 0.0 and d12 * d12 > 0.25 * n1 * n2: apex = j
    j, on_seg = j + 1, False
   if apex is not None and (j >= n_pts or arc_l[j] - c > 1.5 * spacing):
    c, (px, py, pz), j, on_seg = arc_l[apex], pts_l[apex], apex + 1, True
    _push(c, [px, py, pz])
    if end_a - c <= tol: break
    continue
   if j >= n_pts:
    if end_a - c > spacing + tol:
     cn_a = c + spacing
     ks = int(_np.clip(_np.searchsorted(path_arc, cn_a, side='right') - 1, 0, n_pts - 2))
     ua = (cn_a - arc_l[ks]) / sl if (sl := arc_l[ks + 1] - arc_l[ks]) > 1e-18 else 0.0
     a_s, b_s = pts_l[ks], pts_l[ks + 1]
     np0, np1, np2 = a_s[0] + ua * (b_s[0] - a_s[0]), a_s[1] + ua * (b_s[1] - a_s[1]), a_s[2] + ua * (b_s[2] - a_s[2])
     if (np0 - px) ** 2 + (np1 - py) ** 2 + (np2 - pz) ** 2 > 1e-18:
      c, px, py, pz, j, on_seg = cn_a, np0, np1, np2, ks + 1, True
      _push(c, [px, py, pz])
      if end_a - c <= tol: break
      continue
    break
   (ax, ay, az), ca = (pts_l[j - 1], arc_l[j - 1]) if (j > 0 and arc_l[j - 1] > c) else ((px, py, pz), c)
   ex, ey, ez = bx - ax, by - ay, bz - az
   if (Aq := ex * ex + ey * ey + ez * ez) <= 0.0:
    j, on_seg = j + 1, False
    continue
   fx, fy, fz = ax - px, ay - py, az - pz
   Bq, Cq = 2.0 * (fx * ex + fy * ey + fz * ez), fx * fx + fy * fy + fz * fz - d_sq
   u = max(0.0, min(1.0, (-Bq + math.sqrt(max(0.0, Bq * Bq - 4.0 * Aq * Cq))) / (2.0 * Aq)))
   if (cn := ca + u * (arc_l[j] - ca)) <= c + 1e-12: break
   c, px, py, pz, on_seg = cn, ax + u * ex, ay + u * ey, az + u * ez, True
   _push(c, [px, py, pz])
   if end_a - c <= tol: break
  (lx, ly, lz), (s0, s1, s2) = pts_l[-1], smp[-1]
  res_m = math.sqrt((lx - s0) ** 2 + (ly - s1) ** 2 + (lz - s2) ** 2)
  if res_m > tol:
   pos.append(end_a)
   smp.append([lx, ly, lz])
  else: pos[-1], smp[-1] = end_a, [lx, ly, lz]
  return _np.asarray(pos, dtype=_np.float64), _np.asarray(smp, dtype=_np.float64), res_m, (len(smp) >= 2 and (res_m <= tol or res_m <= spacing + tol))
 def _interp_arc(c_v, a_ref):
  ix = _np.clip(_np.searchsorted(a_ref, c_v, side='right') - 1, 0, len(P_input) - 2)
  fr = _np.clip((c_v - a_ref[ix]) / _np.maximum(a_ref[ix + 1] - a_ref[ix], 1e-15), 0.0, 1.0)
  pts = P_input[ix] + fr[:, None] * (P_input[ix + 1] - P_input[ix])
  pts[0], pts[-1] = P_input[0], P_input[-1]
  return pts
 ds_se3_in, arc_eff, dtheta_seg = _se3_segment_lengths_and_arc(P_input, RPY_input)
 is_const_rpy = bool(_np.all(dtheta_seg <= 1e-07))
 arc_e = _arc_euclid(P_input) if (is_const_rpy and not by_count) else None
 end_arc = float(arc_e[-1]) if arc_e is not None else float(arc_eff[-1])
 remainder_end, residual = 'cuối', 0.0
 if by_count:
  if len(rep := _np.flatnonzero(ds_se3_in < 1e-09)):
   raise LoiNhap(f'Excel hàng {source_rows[int(rep[0])]} và {source_rows[int(rep[0]) + 1]} trùng cả XYZ lẫn RPY; không thể chia bước khi độ dài SE(3) bằng 0')
  if sample_count is None: n_sc = max(200, len(P_input))
  else:
   try:
    if isinstance(sample_count, bool) or int(sample_count) != sample_count: raise ValueError
   except (TypeError, ValueError, OverflowError) as e: raise LoiNhap('Số điểm d1 phải là số nguyên') from e
   n_sc = int(sample_count)
   if not len(P_input) <= n_sc <= 30001: raise LoiNhap(f'Số điểm d1 phải từ {len(P_input)} đến 30001 (gồm điểm Excel)')
  arc_se3 = arc_eff
  c = _np.linspace(0.0, end_arc, n_sc, dtype=_np.float64)
  points = _interp_arc(c, arc_se3)
 elif spacing > end_arc + tol: raise LoiNhap(f'Bước lấy mẫu d ({spacing:g} mm) lớn hơn tổng chiều dài quỹ đạo D2 ({end_arc:.3f} mm); cần giảm bước d.')
 elif is_const_rpy:
  c, points, residual, valid = _march_euclid(P_input, arc_e)
  arc_se3 = arc_e
  if not valid:
   rev_p = P_input[::-1]
   cr, pr, rr, r_ok = _march_euclid(rev_p, _arc_euclid(rev_p))
   if not r_ok: raise LoiNhap(f'Không tìm được bước {spacing:g} mm trên toàn d1 với một bước dư <2 mm: dò từ đầu dư {residual:.6f} mm, dò từ cuối dư {rr:.6f} mm.')
   c, points, residual, remainder_end = float(arc_e[-1]) - cr[::-1], pr[::-1].copy(), rr, 'đầu'
 else:
  arc_se3, dp = arc_eff, _np.diff(P_input, axis=0)
  dp_len = _np.linalg.norm(dp, axis=1)
  forced_arcs = sorted(float(arc_se3[j]) for j in range(1, len(P_input) - 1) if (dp_len[j - 1] > 1e-09) != (dp_len[j] > 1e-09) or (dp_len[j - 1] > 1e-09 and dp_len[j] > 1e-09 and float(_np.dot(dp[j - 1], dp[j]) / (dp_len[j - 1] * dp_len[j])) < 0.5))
  positions, cur_c, f_idx, n_forced = [0.0], 0.0, 0, len(forced_arcs)
  while end_arc - cur_c > spacing + tol:
   if len(positions) > 30001: raise LoiNhap('Quỹ đạo chia lại vượt 30001 điểm; tăng bước mm')
   while f_idx < n_forced and forced_arcs[f_idx] <= cur_c + tol: f_idx += 1
   nxt = cur_c + spacing
   if f_idx < n_forced and forced_arcs[f_idx] <= nxt + tol: nxt, f_idx = forced_arcs[f_idx], f_idx + 1
   cur_c = min(nxt, end_arc)
   positions.append(cur_c)
   if end_arc - cur_c <= tol: break
  residual = end_arc - positions[-1]
  if residual > tol: positions.append(end_arc)
  else: positions[-1] = end_arc
  if len(positions) > 30001: raise LoiNhap('Quỹ đạo chia lại vượt 30001 điểm; tăng bước mm')
  c = _np.asarray(positions, dtype=_np.float64)
  points = _interp_arc(c, arc_se3)
 rpy = _slerp_rpy_degrees(c, arc_se3, RPY_input)
 if not by_count:
  with suppress(Exception):
   Rs_pr = _np.broadcast_to(R_DEFAULT_3X3, (len(points), 3, 3)) if _np.all(_np.abs(rpy - RPY_DEFAULT) < 1e-06) else nghich.rpy_sang_R_nhieu(rpy * DEG_TO_RAD)
   Q_all_pr, val_pr = nghich.ik_batch_6dof((Rs_pr, points), q_ref=Q_HOME_RAD)
   if bool(_np.all(_np.any(val_pr, axis=1))):
    Q_pr, _, _ = nghich.viterbi_ik_branch_select(Q_all_pr, val_pr, q0=Q_HOME_RAD)
    s5_pr, dq46 = _np.abs(_np.sin(Q_pr[:, 4])), _np.maximum(_np.abs(_np.diff(Q_pr[:, 3])), _np.abs(_np.diff(Q_pr[:, 5])))
    near_pr = (_np.minimum(s5_pr[:-1], s5_pr[1:]) < 0.05) & (dq46 > math.radians(12.0))
    if bool(_np.any(near_pr)) and len(points) < 25000:
     sc_p, sp_p = [c[:1]], [points[:1]]
     for k_i in range(len(points) - 1):
      if near_pr[k_i]:
       fr = _np.linspace(0.0, 1.0, max(2, min(16, int(math.ceil(float(dq46[k_i]) / math.radians(8.0))))) + 1)[1:]
       sc_p.append(c[k_i] + fr * (c[k_i + 1] - c[k_i]))
       sp_p.append(points[k_i][None, :] + fr[:, None] * (points[k_i + 1] - points[k_i])[None, :])
      else:
       sc_p.append(c[k_i + 1:k_i + 2])
       sp_p.append(points[k_i + 1:k_i + 2])
     if len(c_new := _np.concatenate(sc_p)) <= 30001: c, points, rpy = c_new, _np.vstack(sp_p), _slerp_rpy_degrees(c_new, arc_se3, RPY_input)
 arc_idx = _np.clip(_np.searchsorted(arc_se3, c, side='right') - 1, 0, len(arc_se3) - 2)
 labels = [f'{source_rows[i]}–{source_rows[i + 1]}' for i in arc_idx]
 labels[0], labels[-1] = str(source_rows[0]), str(source_rows[-1])
 slots = _np.clip(_np.searchsorted(c, arc_se3), 0, len(c) - 1)
 k0, k1 = _np.maximum(0, slots - 1), slots
 indices = sorted(set(k0[_np.abs(c[k0] - arc_se3) <= tol].tolist() + k1[_np.abs(c[k1] - arc_se3) <= tol].tolist()))
 distances_arr = _np.linalg.norm(_np.diff(points, axis=0), axis=1)
 distances_se3_arr = distances_arr if is_const_rpy else _np.diff(c)
 res_dict = dict(t=c / max(float(c[-1]), 1e-12), s_mm=c.copy(), P=points, RPY=rpy, labels=labels, waypoint_indices=indices, input_P=PointArray(P_input), input_RPY=PointArray(RPY_input), input_rows=list(source_rows), distances=distances_arr, distances_se3=distances_se3_arr, remainder=residual, remainder_end=remainder_end)
 if cache_key is not None:
  _lru_put(_CACHE_D2_RESAMPLED, cache_key, dict(t=res_dict['t'].copy(), s_mm=res_dict['s_mm'].copy(), P=points.copy(), RPY=rpy.copy(), labels=list(labels), waypoint_indices=list(indices), distances=distances_arr.copy(), distances_se3=distances_se3_arr.copy(), remainder=residual, remainder_end=remainder_end), _MAX_LRU_CACHE_ENTRIES)
 return res_dict
def _parse_excel_rows_to_d2(sheets, sample_count=None):
 """Hợp nhất lõi phân tích các sheet (tên, iterable[(r_num, row)]) thành dict D2 chuẩn."""
 def _iter_rows(src): return src() if callable(src) else src
 def _blank(v): return v is None or (isinstance(v, str) and not v.strip())
 def _num(v):
  if isinstance(v, bool): raise ValueError
  n = float(v.strip().replace(',', '.')) if isinstance(v, str) else float(v)
  if not math.isfinite(n): raise ValueError
  return n
 def _can_num(v):
  try:
   _num(v)
   return True
  except (TypeError, ValueError, OverflowError): return False
 def _coord_cols(row, axes):
  names, cols = [str(v).strip().lower() if v is not None else '' for v in row], []
  for ax in axes:
   mc = [i for i, nm in enumerate(names) if _RE_COL_MAP[ax].match(nm)]
   if len(mc) > 1: raise LoiNhap(f'Tiêu đề Excel có nhiều cột {ax.upper()}, không thể chọn chắc chắn')
   cols.append(mc[0] if mc else None)
  return tuple(cols)
 def _match_rpy_cols(row, pos_cols):
  if (oc := _coord_cols(row, ('rx', 'ry', 'rz'))) != (None, None, None): return oc
  names, pset, trio = [str(v).strip().lower() if v is not None else '' for v in row], set(pos_cols), []
  for pat, lbl in _RE_SINGLE_RPY:
   mc = [i for i, nm in enumerate(names) if i not in pset and pat.match(nm)]
   if len(mc) > 1: raise LoiNhap(f'Tiêu đề Excel có nhiều cột {lbl}, không thể chọn chắc chắn')
   trio.append(mc[0] if mc else None)
  return tuple(trio) if None not in trio else (None, None, None)
 defaults, pos_cols, ori_cols, cands, non_empty, headerless, is_rad = (180.0, 0.0, 0.0), (0, 1, 2), (3, 4, 5), [], [], False, (False, False, False)
 for sn, src in sheets:
  if (first := next((r for _, r in _iter_rows(src) if any(not _blank(v) for v in r)), None)) is None: continue
  non_empty.append((sn, src, first))
  if None not in _coord_cols(first, ('x', 'y', 'z')): cands.append((sn, src))
 if not cands and len(non_empty) == 1:
  sn0, src0, f0 = non_empty[0]
  dc0 = [i for i, v in enumerate(f0) if not _blank(v) and (i < 6 or _can_num(v))]
  if dc0 and (len(dc0) in (3, 6) or ({0, 1, 2}.issubset(dc0) and max(dc0) == 5 and all(c <= 5 for c in dc0))) and all(_can_num(f0[c]) for c in dc0):
   uc = set(dc0)
   for _, rs in _iter_rows(src0):
    if any(not _blank(v) for v in rs): uc.update(ci for ci, v in enumerate(rs) if not _blank(v) and (ci < 6 or _can_num(v)))
   sc = sorted(uc)
   if len(sc) in (3, 6) and sc == list(range(sc[0], sc[0] + len(sc))):
    headerless, pos_cols, ori_cols = True, (sc[0], sc[1], sc[2]), ((sc[3], sc[4], sc[5]) if len(sc) == 6 else (None, None, None))
   elif {0, 1, 2}.issubset(uc) and max(sc) == 5 and all(c <= 5 for c in sc):
    headerless, pos_cols, ori_cols = True, (0, 1, 2), (3, 4, 5)
   if headerless: cands.append((sn0, src0))
 if len(cands) != 1: raise LoiNhap('Excel cần đúng một sheet tọa độ với tiêu đề X/Y/Z (mm) hoặc 3/6 cột số không tiêu đề; thiếu, mơ hồ hoặc đơn vị khác mm. Không tự đoán cột/sheet.')
 ws_title, ws_src = cands[0]
 pts_l, ang_l, src_rows, dup_rows, hdr_seen, last_data_rnum = [], [], [], [], headerless, None
 for rnum, row in _iter_rows(ws_src):
  if all(_blank(v) for v in row): continue
  if not hdr_seen:
   pos_cols = _coord_cols(row, ('x', 'y', 'z'))
   ori_cols = _match_rpy_cols(row, pos_cols)
   used = {idx for idx in pos_cols + ori_cols if idx is not None}
   for ci, rh in enumerate(row):
    if ci in used or _blank(rh): continue
    hs = str(rh).strip()
    if _RE_ORIENT_PREFIX.match(hs): raise LoiNhap(f"Tiêu đề cột góc '{hs}' có tên hoặc đơn vị không hợp lệ")
    if not _RE_KNOWN_META_COL.match(hs): raise LoiNhap(f"Tiêu đề Excel chứa cột lạ không hợp lệ: '{hs}'")
   is_rad = tuple(bool(idx is not None and idx < len(row) and row[idx] is not None and _RE_RAD_UNIT.search(str(row[idx]).strip())) for idx in ori_cols)
   hdr_seen = True
   continue
  indices = pos_cols + ori_cols
  if all(_blank(row[idx] if idx is not None and idx < len(row) else None) for idx in indices): continue
  if last_data_rnum is not None and rnum > last_data_rnum + 1: raise LoiNhap(f'Phát hiện dòng trống (None) xen giữa dữ liệu tọa độ tại dòng {last_data_rnum + 1}')
  last_data_rnum, vals = rnum, []
  for col_i, idx in enumerate(indices):
   val = row[idx] if idx is not None and idx < len(row) else None
   if _blank(val):
    if col_i < 3: raise LoiNhap(f"Excel hàng {rnum}: thiếu tọa độ {'xyz'[col_i]}")
    vals.append(defaults[col_i - 3])
    continue
   try: num = _num(val)
   except (TypeError, ValueError, OverflowError) as e: raise LoiNhap(f'Excel hàng {rnum}: cột {idx + 1} phải là số hữu hạn') from e
   if col_i >= 3:
    if is_rad[col_i - 3]: num = math.degrees(num)
    if abs(num) > 3600.0: raise LoiNhap(f'Excel hàng {rnum}: cột {idx + 1} góc ({num:.2f}°) vượt ngưỡng cho phép ±3600°')
   vals.append(num)
  if pts_l and max(abs(pts_l[-1][0] - vals[0]), abs(pts_l[-1][1] - vals[1]), abs(pts_l[-1][2] - vals[2])) <= 1e-09:
   _np = _ensure_np()
   if float(_so3_segment_angles_rad(_np.array([ang_l[-1], vals[3:]], dtype=_np.float64))[0]) <= 1e-07 and not _effective_rpy_delta_deg(ang_l[-1], vals[3:])[1]:
    dup_rows.append(rnum)
    continue
  pts_l.append(vals[:3])
  ang_l.append(vals[3:])
  src_rows.append(rnum)
 if len(pts_l) < 2: raise LoiNhap('Excel d1 cần ít nhất 2 điểm XYZ')
 result = tao_d1_di_qua_diem(pts_l, ang_l, src_rows, sample_count)
 result.update(removed_duplicate_rows=dup_rows, worksheet=ws_title, xyz_columns=pos_cols, rpy_columns=ori_cols, has_rpy=bool(any(idx is not None for idx in ori_cols)), rpy_units=tuple('rad->deg' if r else 'deg' for r in is_rad), headerless=headerless, units='mm (explicit header or application XYZ import convention)', orientation_policy='RPY degrees; missing components inherit (180,0,0), R=Rz*Ry*Rx; model assumption')
 return result
def doc_d1_realtime_excel(duong_dan, sample_count=None):
 """Đọc các điểm D2 XYZ (mm) và góc RPY tùy chọn từ Excel (.xlsx) qua bộ đọc XML stdlib (0 openpyxl)."""
 return _read_excel_d2_fast(duong_dan, sample_count=sample_count)
def tao_d1_di_qua_diem(P_input, RPY_input, source_rows, sample_count=None):
 """Chèn điểm SE(3) theo số mẫu sample_count (ủy quyền trực tiếp tao_d1_theo_buoc)."""
 return tao_d1_theo_buoc(P_input, RPY_input, source_rows, spacing=None, sample_count=sample_count)
def _csv_points_to_raw(pts):
 """Ánh xạ dữ liệu quỹ đạo CSV (N, 7) sang cấu trúc D2 (input_P, input_RPY, input_rows)."""
 _np = _ensure_np()
 from .dh_thuan import fk_batch as _dh_fk_batch
 if hasattr(pts, 'data') and isinstance(pts.data, _np.ndarray): pts = pts.data
 q_deg = _np.asarray(pts[:, 1:7], dtype=_np.float64) if isinstance(pts, _np.ndarray) else _np.array([pt[1:7] for pt in pts], dtype=_np.float64)
 T = _dh_fk_batch(_np.radians(q_deg), return_full=True)
 all_P, R = T[:, :3, 3], T[:, :3, :3]
 sy, cy = -R[:, 2, 0], _np.hypot(R[:, 0, 0], R[:, 1, 0])
 rz = _np.where(cy < 1e-13, 0.0, _np.arctan2(R[:, 1, 0], R[:, 0, 0]))
 ds = _np.arctan2(_np.where(sy >= 0.0, R[:, 0, 1], -R[:, 0, 1]), R[:, 1, 1])
 rx = _np.where(cy < 1e-06, _np.where(sy >= 0.0, rz + ds, ds - rz), _np.arctan2(R[:, 2, 1], R[:, 2, 2]))
 all_RPY = _np.degrees(_np.column_stack([rx, _np.arctan2(sy, cy), rz]))
 if len(all_P) > 1:
  dup = (_np.linalg.norm(_np.diff(all_P, axis=0), axis=1) <= 1e-09) & (_so3_segment_angles_rad(all_RPY) <= 1e-07)
  if _np.any(dup):
   keep = _np.concatenate([[True], ~dup])
   rem_rows, input_P, input_RPY, input_rows = (_np.flatnonzero(dup) + 2).tolist(), all_P[keep], all_RPY[keep], (_np.flatnonzero(keep) + 1).tolist()
  else: rem_rows, input_P, input_RPY, input_rows = [], all_P, all_RPY, list(range(1, len(all_P) + 1))
 else: rem_rows, input_P, input_RPY, input_rows = [], all_P, all_RPY, [1]
 return {'worksheet': 'CSV', 'xyz_columns': (1, 2, 3), 'removed_duplicate_rows': rem_rows, 'input_P': input_P, 'input_RPY': input_RPY, 'input_rows': input_rows, 'units': 'mm', 'csv_points': pts}
def _repair_quantized_axis_dp(q_c, y_in, inv_dt, allow, rate_tol, ymin, ymax):
 """Repair integer quantization spikes on one joint axis with zero endpoint drift."""
 N = len(y_in)
 if N < 3: return (y_in, True)
 y = y_in.copy()
 def _find_bad(arr):
  dr = np.diff(arr) * inv_dt
  bad = set(int(k) for k in np.flatnonzero(np.abs(dr) > rate_tol))
  if abs(float(dr[0])) > float(allow[0]): bad.add(1)
  if abs(float(dr[-1])) > float(allow[-1]): bad.add(N - 2)
  if N > 2: bad.update(int(k) + 1 for k in np.flatnonzero(np.abs(np.diff(dr)) > allow[1:]) if 1 <= int(k) + 1 <= N - 2)
  return sorted(bad)
 if not _find_bad(y): return (y, True)
 for max_off, pad in ((1, 12), (2, 16)):
  if not (bad_now := _find_bad(y)): return (y, True)
  windows = []
  for b in bad_now:
   lo, hi = max(1, b - pad), min(N - 2, b + pad)
   if windows and lo <= windows[-1][1] + 2: windows[-1][1] = hi
   else: windows.append([lo, hi])
  offs = range(-max_off, max_off + 1)
  for lo, hi in windows:
   if not any(lo - 2 <= b <= hi + 2 for b in _find_bad(y)): continue
   states = {(0, 0): (0.0, ())}
   for k in range(lo, hi + 1):
    new_states, yk_base = {}, int(y[k])
    cands = [(o, yk_base + o, (yk_base + o - float(q_c[k])) ** 2) for o in offs if ymin <= yk_base + o <= ymax]
    inv_kp, inv_kp2, al_prev, al_k, is_last = float(inv_dt[k - 1]), (float(inv_dt[k - 2]) if k >= 2 else 0.0), float(allow[k - 1]), float(allow[k]), (k == hi)
    for (o2, o1), (csf, pth) in states.items():
     yk1 = int(y[k - 1]) + o1
     rp = (yk1 - (int(y[k - 2]) + o2)) * inv_kp2 if k >= 2 else 0.0
     for o, yk, dc in cands:
      rc = (yk - yk1) * inv_kp
      if abs(rc) > rate_tol or (abs(rc) > float(allow[0]) if k == 1 else abs(rc - rp) > al_prev): continue
      if is_last:
       yp1 = int(y[k + 1])
       rn = (yp1 - yk) * float(inv_dt[k])
       if abs(rn) > rate_tol or abs(rn - rc) > al_k: continue
       if (abs(rn) > float(allow[N - 2])) if (k + 1 == N - 1) else (abs((int(y[k + 2]) - yp1) * float(inv_dt[k + 1]) - rn) > float(allow[k + 1])): continue
      nc, key = csf + dc + 0.05 * (o * o), (o1, o)
      if key not in new_states or nc < new_states[key][0]: new_states[key] = (nc, pth + (o,))
    states = new_states
    if not states: break
   if states:
    for idx_p, o in enumerate(min(states.values(), key=lambda it: it[0])[1]):
     if o: y[lo + idx_p] += o
 return (y, not _find_bad(y))
def _unwrap_rpy_cols(r_in):
 if len(r_in) <= 1: return r_in.copy(), np.empty((0, 3), dtype=np.float64)
 dr_u = ((np.diff(r_in, axis=0) + 180.0) % 360.0) - 180.0
 r_unw = np.empty_like(r_in)
 r_unw[0] = r_in[0]
 np.cumsum(dr_u, axis=0, out=r_unw[1:])
 r_unw[1:] += r_in[0]
 return r_unw, dr_u
def _smooth_boxcar_c3_ends(arr, k_end=10):
 """Cascade interior edge-padded boxcars with raised-cosine^1.5 zero-vel/accel endpoint taper preserving sum."""
 out = np.asarray(arr, dtype=np.float64).copy()
 m = len(out)
 if m < 4: return out
 tot, buf, cs = float(np.sum(out)), np.empty(m + 6, dtype=np.float64), np.empty(m + 7, dtype=np.float64)
 cs[0] = 0.0
 for w in (7, 5, 3):
  if w >= m: continue
  pl, nw = w >> 1, m + w - 1
  buf[:pl], buf[pl:pl + m], buf[pl + m:nw] = out[0], out, out[-1]
  np.cumsum(buf[:nw], out=cs[1:nw + 1])
  out = (cs[w:nw + 1] - cs[:m]) * (1.0 / w)
 kr = min(int(k_end), max(4, m // 3))
 ramp = (0.5 * (1.0 - np.cos(math.pi * ((np.arange(kr, dtype=np.float64) + 0.5) / float(kr))))) ** 1.5
 out[:kr] *= ramp
 out[-kr:] *= ramp[::-1]
 if (s_sum := float(np.sum(out))) > 1e-12 and tot > 0.0: out *= (tot / s_sum)
 return out
def _subdivide_chord_polyline(p_in, r_in, seg_lens, step_fn, *, skip_zero=False, rpy_interp_fn=None):
 out_p, out_r = [p_in[0]], [r_in[0]]
 for i in range(len(p_in) - 1):
  sl = float(seg_lens[i])
  if skip_zero and sl <= 1e-09: continue
  if (m := max(1, int(math.ceil(sl / step_fn(i))))) > 1:
   fracs = np.arange(1, m, dtype=np.float64) / float(m)
   out_p.extend(p_in[i] + fracs[:, None] * (p_in[i + 1] - p_in[i]))
   out_r.extend(rpy_interp_fn(r_in[i], r_in[i + 1], fracs) if rpy_interp_fn is not None else (r_in[i] + fracs[:, None] * (r_in[i + 1] - r_in[i])))
  out_p.append(p_in[i + 1])
  out_r.append(r_in[i + 1])
 return np.ascontiguousarray(out_p, dtype=np.float64), np.ascontiguousarray(out_r, dtype=np.float64)
def _vertex_preserving_subdivide_d2(pts, rpys, spacing_mm=2.0, old_mod=None):
 """Subdivide long Cartesian segments while keeping every exact input vertex, G2 corner knot, and ±180° unwrapped RPY."""
 p_in, r_in = np.asarray(pts, dtype=np.float64), np.asarray(rpys, dtype=np.float64)
 r_unw, _ = _unwrap_rpy_cols(r_in)
 dl, z_lo = np.linalg.norm(np.diff(p_in, axis=0), axis=1), float(np.min(p_in[:, 2]))
 z_air = z_lo + max(0.5, 0.25 if z_lo >= -0.05 else 3.2)
 P, RPY = _subdivide_chord_polyline(p_in, r_unw, dl, lambda i: max(spacing_mm if (p_in[i, 2] > z_air or p_in[i + 1, 2] > z_air) else min(spacing_mm, 0.75), 0.2))
 dists = np.linalg.norm(np.diff(P, axis=0), axis=1) if len(P) > 1 else np.zeros(0, dtype=np.float64)
 return {'P': P, 'RPY': RPY, 'distances': dists, 'distances_se3': old_mod._se3_segment_lengths_and_arc(P, RPY)[0] if (old_mod is not None and len(P) > 1) else dists}
class _NotAKnotCubicSpline:
 """Exact pure-NumPy not-a-knot cubic spline (k=2 for n=3, k=3 for n>=4) with nu=0..3 derivatives, 0 SciPy."""
 __slots__ = ('x', 'c0', 'c1', 'c2', 'c3', 'n')
 def __init__(self, x, y):
  xa, ya = np.asarray(x, dtype=np.float64), np.asarray(y, dtype=np.float64)
  ya = ya[:, None] if ya.ndim == 1 else ya
  n = len(xa)
  if xa.ndim != 1 or n < 2 or len(ya) != n: raise ValueError(f'_NotAKnotCubicSpline cần x 1D có >= 2 điểm khớp y, nhận n={n}')
  self.x, self.n = xa, n
  h = np.maximum(np.diff(xa), 1e-15)
  d = np.diff(ya, axis=0) / h[:, None]
  if n == 2:
   self.c0, self.c1, self.c2, self.c3 = ya[:-1], d, np.zeros_like(d), np.zeros_like(d)
   return
  if n == 3:
   a_q = (d[1] - d[0]) / (h[0] + h[1])
   b_q = d[0] - a_q * h[0]
   self.c0, self.c1, self.c2, self.c3 = ya[:-1], np.vstack((b_q, b_q + 2.0 * a_q * h[0])), np.vstack((a_q, a_q)), np.zeros_like(d)
   return
  nc = ya.shape[1]
  tri_a, tri_b, tri_c, rhs = np.zeros(n), np.zeros(n), np.zeros(n), np.empty((n, nc))
  h0, h1, ha, hb = float(h[0]), float(h[1]), float(h[-2]), float(h[-1])
  tri_b[0], tri_c[0], rhs[0] = h1, h0 + h1, (h1 * (3.0 * h0 + 2.0 * h1) * d[0] + (h0 * h0) * d[1]) / (h0 + h1)
  tri_a[1:-1], tri_b[1:-1], tri_c[1:-1] = h[1:], 2.0 * (h[:-1] + h[1:]), h[:-1]
  rhs[1:-1] = 3.0 * (h[1:, None] * d[:-1] + h[:-1, None] * d[1:])
  tri_a[-1], tri_b[-1], rhs[-1] = ha + hb, ha, ((hb * hb) * d[-2] + ha * (2.0 * ha + 3.0 * hb) * d[-1]) / (ha + hb)
  from .trajectory import _solve_tridiagonal_6ch as _solve_tri
  slopes = _solve_tri(tri_a[:, None], tri_b[:, None], tri_c[:, None], rhs, use_thomas=True)
  inv_h = 1.0 / h[:, None]
  self.c0, self.c1 = ya[:-1], slopes[:-1]
  self.c2, self.c3 = (3.0 * d - 2.0 * slopes[:-1] - slopes[1:]) * inv_h, (slopes[:-1] + slopes[1:] - 2.0 * d) * (inv_h * inv_h)
 def __call__(self, x_eval, nu=0):
  xe = np.atleast_1d(np.asarray(x_eval, dtype=np.float64))
  idx = np.clip(np.searchsorted(self.x, xe, side='right') - 1, 0, self.n - 2)
  if nu == 3: return 6.0 * self.c3[idx]
  t = (xe - self.x[idx])[:, None]
  if nu == 0: return ((self.c3[idx] * t + self.c2[idx]) * t + self.c1[idx]) * t + self.c0[idx]
  if nu == 1: return (3.0 * self.c3[idx] * t + 2.0 * self.c2[idx]) * t + self.c1[idx]
  if nu == 2: return 6.0 * self.c3[idx] * t + 2.0 * self.c2[idx]
  return np.zeros((len(xe), self.c0.shape[1]), dtype=np.float64)
def _clamped_cs_1d(x, y, xe):
 """1D clamped cubic spline (y'(0)=y'(end)=0) dùng chung trajectory._solve_tridiagonal_6ch, 0 SciPy."""
 n = len(x)
 if n <= 1: return np.full_like(np.asarray(xe, dtype=np.float64), float(y[0]) if n == 1 else 0.0, dtype=np.float64)
 h = np.maximum(np.diff(x), 1e-15)
 if n == 2:
  u = (np.asarray(xe, dtype=np.float64) - float(x[0])) / float(h[0])
  return float(y[0]) + (float(y[1]) - float(y[0])) * (u * u * (3.0 - 2.0 * u))
 d = np.diff(y) / h
 from .trajectory import _solve_tridiagonal_6ch as _solve_tri
 a_i, b_i, c_i = h[1:].copy(), 2.0 * (h[:-1] + h[1:]), h[:-1].copy()
 a_i[0] = c_i[-1] = 0.0
 s = np.zeros(n, dtype=np.float64)
 s[1:-1] = _solve_tri(a_i[:, None], b_i[:, None], c_i[:, None], (3.0 * (h[1:] * d[:-1] + h[:-1] * d[1:]))[:, None], use_thomas=True)[:, 0]
 idx = np.clip(np.searchsorted(x, xe, side='right') - 1, 0, n - 2)
 t, inv_h = xe - x[idx], 1.0 / h[idx]
 c2 = (3.0 * d[idx] - 2.0 * s[idx] - s[idx + 1]) * inv_h
 c3 = (s[idx] + s[idx + 1] - 2.0 * d[idx]) * (inv_h * inv_h)
 return ((c3 * t + c2) * t + s[idx]) * t + y[idx]
def _quintic_step(u):
 return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
def _build_phase_plane_blended_d1(p_pts, q_deg, scales, rates, accels, dt_us, q_min_do, q_max_do, *, allow_above_hardware=False, comfort_c23_caps=None):
 """Build C2/C3 jerk-bounded arc-time parameterized d1 trajectory with sub-stroke CubicSpline and local time polish."""
 pts, q_arr = np.asarray(p_pts, dtype=np.float64), np.asarray(q_deg, dtype=np.float64)
 n = len(pts)
 if n < 3 or len(q_arr) != n: return None
 dp = np.diff(pts, axis=0)
 dl = np.maximum(np.linalg.norm(dp, axis=1), 1e-06)
 if float(np.sum(dl)) <= 1e-06: return None
 u_dp, dp_xy, dp_z = dp / dl[:, None], np.hypot(dp[:, 0], dp[:, 1]), np.abs(dp[:, 2])
 stops = [0] + [k for k in range(1, n - 1) if (dp_z[k - 1] > 2.0 * dp_xy[k - 1] and dp_xy[k] > 2.0 * dp_z[k]) or (dp_xy[k - 1] > 2.0 * dp_z[k - 1] and dp_z[k] > 2.0 * dp_xy[k]) or float(np.dot(u_dp[k - 1], u_dp[k])) < 0.35] + [n - 1]
 scales_arr, rates_arr, accels_arr = np.asarray(scales, dtype=np.float64), np.asarray(rates, dtype=np.float64), np.asarray(accels, dtype=np.float64)
 eff_comfort = True if comfort_c23_caps is None else bool(comfort_c23_caps)
 a_joint_cap = np.minimum(accels_arr * 0.65 / scales_arr, 34.0) if eff_comfort else accels_arr * 0.65 / scales_arr
 j_joint_cap = 340.0 if eff_comfort else max(340.0, float(np.median(accels_arr / scales_arr)) * 12.0)
 v_joint_cap = rates_arr * 0.90 / scales_arr
 t_blocks, q_blocks, t_cursor, dt_step = [], [], 0.0, min(max(float(dt_us) * 1e-06, 0.005), 0.01)
 def _push_blk(t_rel, qb, first):
  nonlocal t_cursor
  tb = t_cursor + t_rel
  t_blocks.append(tb if first else tb[1:])
  q_blocks.append(qb if first else qb[1:])
  t_cursor += float(t_rel[-1])
 def _append_quintic(q0, q1, first):
  dq = np.abs(q1 - q0)
  t_req = max(0.08, float(np.max(1.875 * dq / np.maximum(v_joint_cap, 1e-06))), float(np.max(np.sqrt(5.77350269 * dq / np.maximum(a_joint_cap, 1e-06)))), float(np.max(np.cbrt(60.0 * dq / j_joint_cap))))
  m_st = max(8, int(math.ceil(t_req / dt_step)))
  tau = np.linspace(0.0, 1.0, m_st + 1)
  _push_blk(np.linspace(0.0, m_st * dt_step, m_st + 1), q0 + _quintic_step(tau)[:, None] * (q1 - q0), first)
 max_passes = 16 if (eff_comfort and float(np.max(accels_arr)) > _TL_PLANNING_ACCEL_LIMIT + 1.0) else 10
 _sqrt = math.sqrt
 for b_idx in range(len(stops) - 1):
  i0, i1 = stops[b_idx], stops[b_idx + 1]
  if i1 <= i0: continue
  p_sub, q_sub = pts[i0:i1 + 1], q_arr[i0:i1 + 1]
  s_raw = _cs0_f(np.maximum(np.linalg.norm(np.diff(p_sub, axis=0), axis=1), 1e-06))
  L_sub = float(s_raw[-1])
  if len(p_sub) == 2 or L_sub < 0.05:
   _append_quintic(q_sub[0], q_sub[-1], b_idx == 0)
   continue
  keep_s = [0]
  for kk in range(1, len(s_raw) - 1):
   if s_raw[kk] - s_raw[keep_s[-1]] >= 0.30: keep_s.append(kk)
  keep_s.append(len(s_raw) - 1)
  if len(keep_s) > 2 and s_raw[keep_s[-1]] - s_raw[keep_s[-2]] < 0.15: keep_s.pop(-2)
  s_clean, q_clean = s_raw[keep_s], q_sub[keep_s]
  if len(s_clean) == 2:
   _append_quintic(q_sub[0], q_sub[-1], b_idx == 0)
   continue
  cs_q = _NotAKnotCubicSpline(s_clean, q_clean)
  n_uni = max(len(s_clean), min(2000, int(math.ceil(L_sub / 0.35)) + 1))
  s_uni = np.linspace(0.0, L_sub, n_uni)
  qp_u, qpp_u, qppp_u = cs_q(s_uni, 1), cs_q(s_uni, 2), cs_q(s_uni, 3)
  v_l = np.minimum(np.min(v_joint_cap[None, :] / np.maximum(np.abs(qp_u), 1e-06), axis=1), np.minimum(np.min(np.sqrt(a_joint_cap[None, :] / np.maximum(np.abs(qpp_u), 1e-06)), axis=1), np.min(np.cbrt(j_joint_cap / np.maximum(np.abs(qppp_u), 1e-06)), axis=1))).tolist()
  v_l[0] = v_l[-1] = 0.0
  ds_u = float(s_uni[1] - s_uni[0])
  two_ds, at_l = 2.0 * ds_u, np.min((a_joint_cap[None, :] * 0.90) / np.maximum(np.abs(qp_u), 1e-05), axis=1).tolist()
  for k in range(1, n_uni):
   v_c = _sqrt(v_l[k - 1] * v_l[k - 1] + two_ds * (at_l[k - 1] if at_l[k - 1] <= at_l[k] else at_l[k]))
   if v_c < v_l[k]: v_l[k] = v_c
  for k in range(n_uni - 2, -1, -1):
   v_c = _sqrt(v_l[k + 1] * v_l[k + 1] + two_ds * (at_l[k] if at_l[k] <= at_l[k + 1] else at_l[k + 1]))
   if v_c < v_l[k]: v_l[k] = v_c
  v_s = np.asarray(v_l, dtype=np.float64)
  t_k = _cs0_f(ds_u / np.maximum(0.5 * (v_s[:-1] + v_s[1:]), 0.5))
  m_st = max(16, int(math.ceil(max(float(t_k[-1]), 0.16) / dt_step)))
  t_grid = np.linspace(0.0, m_st * dt_step, m_st + 1)
  def _smooth_s_grid(s_vals, m_cnt):
   s_out = _cs0_f(_smooth_boxcar_c3_ends(np.maximum(s_vals[1:] - s_vals[:-1], 0.0), k_end=min(10, max(5, m_cnt // 3))))
   s_out[-1] = L_sub
   return s_out
  s_sm = _smooth_s_grid(np.interp(t_grid, t_k * ((m_st * dt_step) / float(t_k[-1])), s_uni), m_st)
  qb = cs_q(s_sm)
  inv_dt_step, inv_a_cap, inv_j_cap, inv_9 = 1.0 / dt_step, 1.0 / a_joint_cap[None, :], 1.0 / j_joint_cap, 1.0 / 9.0
  for _pass_p in range(max_passes):
   vb = (qb[1:] - qb[:-1]) * inv_dt_step
   ab = (vb[1:] - vb[:-1]) * inv_dt_step
   jb = (ab[1:] - ab[:-1]) * inv_dt_step
   if _pass_p >= 10:
    max_a_deg, max_j_deg = (float(np.max(np.abs(ab))) if len(ab) else 0.0), (float(np.max(np.abs(jb))) if len(jb) else 0.0)
    if max_a_deg <= 42.0 and max_j_deg <= 560.0: break
    r_a_arr, r_j_arr = ((np.max(np.abs(ab), axis=1) / 40.0) if len(ab) else np.zeros(0)), ((np.max(np.abs(jb), axis=1) / 520.0) if len(jb) else np.zeros(0))
   else:
    r_a_arr = np.max(np.abs(ab) * inv_a_cap, axis=1) if len(ab) else np.zeros(0)
    r_j_arr = np.max(np.abs(jb), axis=1) * inv_j_cap if len(jb) else np.zeros(0)
    if (float(np.max(r_a_arr)) if len(r_a_arr) else 0.0) <= 1.01 and (float(np.max(r_j_arr)) if len(r_j_arr) else 0.0) <= 1.01: break
   w_loc = np.ones(m_st, dtype=np.float64)
   if len(r_a_arr):
    ba = np.where(r_a_arr > 1.0, np.sqrt(np.maximum(r_a_arr, 1.0)), 1.0)
    for sl in (slice(1, None), slice(None, -1)): np.maximum(w_loc[sl], ba, out=w_loc[sl])
   if len(r_j_arr):
    bj = np.where(r_j_arr > 1.0, np.cbrt(np.maximum(r_j_arr, 1.0)), 1.0)
    for sl in (slice(2, None), slice(1, -1), slice(None, -2)): np.maximum(w_loc[sl], bj, out=w_loc[sl])
   if _pass_p >= 10 and m_st >= 3:
    w_d = np.empty(m_st + 2, dtype=np.float64)
    w_d[0], w_d[1:-1], w_d[-1] = w_loc[0], w_loc, w_loc[-1]
    w_loc = np.maximum(w_loc, np.maximum(w_d[:-2], w_d[2:]))
   wp = np.empty(m_st + 4, dtype=np.float64)
   for _ in range(3 if _pass_p >= 10 else 5):
    wp[0] = wp[1] = w_loc[0]
    wp[2:-2], wp[-2], wp[-1] = w_loc, w_loc[-1], w_loc[-1]
    w_loc = (wp[:-4] + 2.0 * wp[1:-3] + 3.0 * wp[2:-2] + 2.0 * wp[3:-1] + wp[4:]) * inv_9
   if _pass_p >= 13 and (max_a_deg > 42.0 or max_j_deg > 560.0):
    w_loc = np.maximum(w_loc, min(1.30, max(1.02, _sqrt(max(1.0, max_a_deg / 39.0)), (max(1.0, max_j_deg / 520.0)) ** (1.0 / 3.0))))
   t_stretch = _cs0_f(dt_step * w_loc)
   T_new = float(t_stretch[-1])
   m_new = max(m_st + 1, int(math.ceil(T_new / dt_step)))
   t_new_grid = np.linspace(0.0, m_new * dt_step, m_new + 1)
   s_interp = np.clip(_clamped_cs_1d(t_stretch * ((m_new * dt_step) / T_new), s_sm, t_new_grid), 0.0, L_sub)
   s_interp[0], s_interp[-1] = 0.0, L_sub
   s_sm = _smooth_s_grid(s_interp, m_new)
   qb, t_grid, m_st = cs_q(s_sm), t_new_grid, m_new
  _push_blk(t_grid, qb, b_idx == 0)
 if not t_blocks: return None
 t_all, q_all = np.concatenate(t_blocks), np.vstack(q_blocks)
 if np.all((q_arr >= q_min_do) & (q_arr <= q_max_do)): q_all = np.clip(q_all, q_min_do, q_max_do)
 q_all[0], q_all[-1] = q_arr[0], q_arr[-1]
 return np.column_stack((np.rint(t_all * 1000000.0) * 1e-06, q_all))
class _XlsxFallback(Exception):
 """Nội bộ: lỗi cấu trúc gói .xlsx hoặc địa chỉ ô ngoài giới hạn Excel (16,384 cột)."""
_XLSX_MAX_COLS = 16384
def _xlsx_col_idx(ref_str):
 col = 0
 for ch in ref_str:
  o = ord(ch)
  if 65 <= o <= 90: col = col * 26 + (o - 64)
  elif 97 <= o <= 122: col = col * 26 + (o - 96)
  else: break
  if col > _XLSX_MAX_COLS: return _XLSX_MAX_COLS
 return col - 1
_XLSX_DATE_BUILTIN_IDS = frozenset(list(range(14, 23)) + list(range(27, 37)) + [45, 46, 47] + list(range(50, 59)) + list(range(71, 82)))
def _xlsx_is_date_fmt(fmt_id, custom_fmts):
 if fmt_id in _XLSX_DATE_BUILTIN_IDS: return True
 if not (code := custom_fmts.get(fmt_id)): return False
 out, in_q, in_b, esc = [], False, False, False
 for ch in code:
  if esc: esc = False
  elif ch == '"': in_q = not in_q
  elif in_q: continue
  elif ch == '[': in_b = True
  elif in_b:
   if ch == ']': in_b = False
  elif ch in ('\\', '_', '*'): esc = True
  else: out.append(ch)
 s0 = ''.join(out).split(';', 1)[0]
 if (':' not in s0) and any(c in '0#?' for c in s0): return False
 return any(c in 'ymdhsYMDHS' for c in s0)
def _xlsx_text_no_rph(elem):
 """Trích xuất text từ <si>/<is> và bỏ qua hoàn toàn thẻ chú âm <rPh> (C04/F07)."""
 if elem is None: return ''
 parts = []
 for ch in elem:
  lt = ch.tag.rsplit('}', 1)[-1]
  if lt in ('rPh', 'phoneticPr'): continue
  if lt == 't': parts.append(ch.text or '')
  else: parts.extend(sub.text or '' for sub in ch.iter() if sub.tag.rsplit('}', 1)[-1] == 't')
 return ''.join(parts)
def _read_xlsx_sheets_fast(abs_p, *, active_only=False, with_row_num=False):
 """Đọc nhanh .xlsx bằng stdlib zipfile + ElementTree (0 openpyxl; vá C04/F07 + Q31-07: date/error/formula/ZZZZ1)."""
 import posixpath as _pp, zipfile as _zf, xml.etree.ElementTree as _ET
 _ltag = lambda e: e.tag.rsplit('}', 1)[-1]
 with _zf.ZipFile(abs_p, 'r') as zf:
  names = set(zf.namelist())
  if 'xl/workbook.xml' not in names or 'xl/_rels/workbook.xml.rels' not in names: raise _XlsxFallback('missing xml')
  rels = {e.attrib['Id']: (t.lstrip('/') if t.startswith('/') else _pp.normpath(_pp.join('xl', t)).lstrip('/')) for e in _ET.fromstring(zf.read('xl/_rels/workbook.xml.rels')) if e.attrib.get('Id') and (t := e.attrib.get('Target', '').replace('\\', '/'))}
  sheets_meta, active_tab = [], None
  for el in _ET.fromstring(zf.read('xl/workbook.xml')).iter():
   tag = _ltag(el)
   if tag == 'workbookView' and active_tab is None and (at_v := el.attrib.get('activeTab')) and at_v.isdigit(): active_tab = int(at_v)
   elif tag == 'sheet':
    sn, rid = el.attrib.get('name', ''), next((v for k, v in el.attrib.items() if k.endswith('}id') or k == 'r:id'), None)
    if sn and (tp := rels.get(rid, '') if rid else '') in names: sheets_meta.append((sn, tp))
  if not sheets_meta: raise _XlsxFallback('no sheets')
  if active_only:
   if active_tab is not None and 0 <= active_tab < len(sheets_meta): sheets_meta = [sheets_meta[active_tab]]
   else:
    picked = None
    for sm in sheets_meta:
     with zf.open(sm[1]) as sf_v:
      for _, vel in _ET.iterparse(sf_v, events=('end',)):
       vt = _ltag(vel)
       if vt == 'sheetView' and vel.attrib.get('tabSelected') == '1':
        picked = sm
        break
       if vt in ('sheetViews', 'sheetData'): break
     if picked is not None: break
    sheets_meta = [picked] if picked is not None else sheets_meta[:1]
  elif any(nm == 'POINTS_XYZ_MM' for nm, _ in sheets_meta): sheets_meta = [x for x in sheets_meta if x[0] == 'POINTS_XYZ_MM']
  elif any(nm == 'XYZ_SPLINE' for nm, _ in sheets_meta): sheets_meta = [x for x in sheets_meta if x[0] == 'XYZ_SPLINE']
  date_xfs, shared = set(), []
  if 'xl/styles.xml' in names:
   st_root = _ET.fromstring(zf.read('xl/styles.xml'))
   custom_fmts = {int(fid): el.attrib.get('formatCode', '') for el in st_root.iter() if _ltag(el) == 'numFmt' and (fid := el.attrib.get('numFmtId', '')).isdigit()}
   for el in st_root.iter():
    if _ltag(el) == 'cellXfs':
     date_xfs = {i for i, xf in enumerate(c for c in el if _ltag(c) == 'xf') if (fid := xf.attrib.get('numFmtId', '0')).isdigit() and _xlsx_is_date_fmt(int(fid), custom_fmts)}
     break
  if 'xl/sharedStrings.xml' in names:
   with zf.open('xl/sharedStrings.xml') as sf:
    for _, el in _ET.iterparse(sf, events=('end',)):
     if _ltag(el) == 'si':
      shared.append(_xlsx_text_no_rph(el))
      el.clear()
  out_sheets = []
  for s_name, s_path in sheets_meta:
   rows_out, seen_row_num, emitted_row_num = [], 0, 0
   with zf.open(s_path) as xf:
    for _, el in _ET.iterparse(xf, events=('end',)):
     if _ltag(el) != 'row': continue
     ra = el.attrib.get('r')
     r_num, row_vals, seq_col, has_cell = int(ra) if (ra and ra.isdigit()) else (seen_row_num + 1), [], 0, False
     seen_row_num = r_num
     for c_el in el:
      if _ltag(c_el) != 'c': continue
      col_i = _xlsx_col_idx(ref) if (ref := c_el.attrib.get('r')) else seq_col
      if col_i < 0 or col_i >= _XLSX_MAX_COLS: raise _XlsxFallback('bad_ref')
      seq_col, t_attr, s_attr, has_f, f_text, v_text, is_el = col_i + 1, c_el.attrib.get('t', ''), c_el.attrib.get('s', ''), False, None, None, None
      for ch in c_el:
       lt = _ltag(ch)
       if lt == 'f': has_f, f_text = True, ch.text
       elif lt == 'v': v_text = ch.text
       elif lt == 'is': is_el = ch
      v_str = '' if v_text is None else str(v_text).strip()
      if t_attr == 'e': val = v_str or '#ERROR!'
      elif t_attr == 'd': val = v_str or None
      elif has_f and not v_str: val = f'={f_text.strip()}' if (f_text and str(f_text).strip()) else None
      elif t_attr in ('', 'n') and s_attr.isdigit() and int(s_attr) in date_xfs and v_str:
       if not with_row_num: raise _XlsxFallback('date_cell')
       val = f'date:{v_str}'
      elif t_attr == 'inlineStr': val = _xlsx_text_no_rph(is_el)
      elif t_attr == 's': val = (shared[si] if 0 <= (si := int(v_str)) < len(shared) else '') if v_str.isdigit() else (v_str or None)
      elif t_attr == 'str': val = '' if v_text is None else str(v_text)
      elif t_attr == 'b': val = (v_text == '1') if v_text is not None else None
      elif not v_str: val = None
      else:
       try: val = float(v_text)
       except ValueError: val = str(v_text)
      if val is not None: has_cell = True
      if col_i >= len(row_vals): row_vals.extend([None] * (col_i + 1 - len(row_vals)))
      row_vals[col_i] = val
     if has_cell:
      if with_row_num: rows_out.append((r_num, tuple(row_vals)))
      else:
       if (gap := r_num - emitted_row_num - 1) > 10000: raise _XlsxFallback('sparse_gap')
       if gap > 0: rows_out.extend(() for _ in range(gap))
       rows_out.append(tuple(row_vals))
      emitted_row_num = r_num
     el.clear()
   out_sheets.append((s_name, rows_out))
  return out_sheets
def _read_excel_d2_fast(duong_dan, old_mod=None, sample_count=None):
 """Đọc nhanh quỹ đạo D2 .xlsx bằng stdlib zipfile+XML (0 openpyxl) dùng chung _parse_excel_rows_to_d2."""
 import sys as _sys
 om = _sys.modules[__name__] if old_mod is None else old_mod
 abs_p, cache_key = om._resolve_excel_path(duong_dan), None
 with suppress(Exception):
  st = os.stat(abs_p)
  cache_key = (abs_p, st.st_mtime, st.st_size, sample_count)
  if (cached := om._lru_get(om._CACHE_EXCEL_WORKBOOK_PARSER, cache_key)) is not None:
   return om._clone_cached_dict(cached)
 try: sheets = _read_xlsx_sheets_fast(abs_p, active_only=False, with_row_num=True)
 except LoiNhap: raise
 except Exception as exc: raise LoiNhap(f'Không đọc được Excel (.xlsx): {exc}') from exc
 res = om._parse_excel_rows_to_d2(sheets, sample_count)
 if cache_key is not None: om._lru_put(om._CACHE_EXCEL_WORKBOOK_PARSER, cache_key, om._clone_cached_dict(res), _MAX_LRU_CACHE_ENTRIES)
 return res
DEFAULT_TORSIONAL_STIFFNESS_NM_RAD = (6673.2, 12871.0, 8388.8, 3881.0, 3560.0, 1600.0)
def _as_q_deg_2d(q_deg, name='q_deg', allow_7=False, check_finite=True):
 arr = q_deg if isinstance(q_deg, np.ndarray) and q_deg.dtype == np.float64 else np.asarray(q_deg, dtype=np.float64)
 is_1d = arr.ndim == 1
 if is_1d:
  if arr.shape == (6,): q_in = arr[None, :]
  elif allow_7 and arr.shape == (7,): q_in = arr[None, 1:7]
  else: raise ValueError(f"{name} 1D phải có shape {'(6,) hoặc (7,)' if allow_7 else '(6,)'}, nhận {arr.shape}")
 elif arr.ndim == 2 and (arr.shape[1] == 6 or (allow_7 and arr.shape[1] == 7)): q_in = arr[:, :6] if arr.shape[1] == 6 else arr[:, 1:7]
 else: raise ValueError(f"{name} phải có shape {'(N, 6) hoặc (N, 7)' if allow_7 else '(N, 6) hoặc (6,)'}, nhận {arr.shape}")
 if check_finite and q_in.size and not (math.isfinite(float(np.sum(q_in))) or bool(np.all(np.isfinite(q_in)))):
  raise ValueError(f'{name} chứa NaN hoặc Inf')
 return q_in, is_1d
def compute_gravity_torque_nm_batch(q_deg, *, payload_mass_kg=0.50, g_m_s2=9.80665):
 """Tính vector mô-men trọng trường giải tích 6-DOF chính xác khớp tuyệt đối dU/dq (<= 1.1e-7 N·m) theo khối lượng CAD SSOT."""
 from . import dh_thuan as _dht, thong_so_robot as _ts
 q_in, is_1d = _as_q_deg_2d(q_deg)
 if q_in.size == 0: return np.zeros((0, 6), dtype=np.float64)
 q_rad = np.radians(q_in)
 pts_m = _dht.fk_all_joints_batch(q_rad, return_transforms=False) * 0.001
 o1_g, o2_g, o4_g, o6_g = pts_m[:, 1], pts_m[:, 2], pts_m[:, 4], pts_m[:, 6]
 q1_g, q23_g, q4_g = q_rad[:, 0], q_rad[:, 1] + q_rad[:, 2], q_rad[:, 3]
 c1_g, s1_g, c23_g, s23_g, c4_g, s4_g = np.cos(q1_g), np.sin(q1_g), np.cos(q23_g), np.sin(q23_g), np.cos(q4_g), np.sin(q4_g)
 z1x, z1y, z3x, z3y = s1_g, -c1_g, c1_g * s23_g, s1_g * s23_g
 z4x, z4y = c4_g * s1_g - s4_g * (c1_g * c23_g), -c4_g * c1_g - s4_g * (s1_g * c23_g)
 masses = _ts.CAD_LINK_MASSES_KG
 m_u, m_e, m_f, m_w4, m_w5 = float(masses[1]), float(masses[2]), float(masses[3]), float(masses[4]), float(masses[5]) + max(0.0, float(payload_mass_kg))
 com_u, com_f, com_w5 = 0.5 * (o1_g + o2_g), 0.5 * (o2_g + o4_g), 0.5 * (o4_g + o6_g)
 _proj = lambda c_p, o_p, zx, zy: (c_p[:, 1] - o_p[:, 1]) * zx - (c_p[:, 0] - o_p[:, 0]) * zy
 g_val, tau_grav = float(g_m_s2), np.zeros_like(q_in)
 tau_grav[:, 1] = g_val * (m_u * _proj(com_u, o1_g, z1x, z1y) + m_e * _proj(o2_g, o1_g, z1x, z1y) + m_f * _proj(com_f, o1_g, z1x, z1y) + m_w4 * _proj(o4_g, o1_g, z1x, z1y) + m_w5 * _proj(com_w5, o1_g, z1x, z1y))
 tau_grav[:, 2] = g_val * (m_f * _proj(com_f, o2_g, z1x, z1y) + m_w4 * _proj(o4_g, o2_g, z1x, z1y) + m_w5 * _proj(com_w5, o2_g, z1x, z1y))
 tau_grav[:, 3] = g_val * m_w5 * _proj(com_w5, o4_g, z3x, z3y)
 tau_grav[:, 4] = g_val * m_w5 * _proj(com_w5, o4_g, z4x, z4y)
 return tau_grav[0] if is_1d else tau_grav
def compute_openloop_harmonic_deflection_deg(q_deg, qdd_deg_s2=None, *, q_ref_deg=None, torsional_stiffness_nm_rad=DEFAULT_TORSIONAL_STIFFNESS_NM_RAD, eff_inertia_kg_m2=None, payload_mass_kg=0.35):
 """Tính độ võng đàn hồi xoắn hộp số sóng + đai răng (độ) thuần vòng hở theo (q_cmd, q_ddot_cmd) từ mô-men giải tích CAD SSOT."""
 from . import thong_so_robot as _ts
 q_in, is_1d = _as_q_deg_2d(q_deg)
 k_stiff = np.maximum(np.asarray(torsional_stiffness_nm_rad, dtype=np.float64).reshape(6), 100.0)
 j_inert = np.maximum(np.asarray(_TS_JOINT_REF_INERTIA_KGM2 if eff_inertia_kg_m2 is None else eff_inertia_kg_m2, dtype=np.float64).reshape(6), 0.0)
 q0 = np.asarray(_ts.Q_HOME_DO if q_ref_deg is None else q_ref_deg, dtype=np.float64).reshape(6)
 tau_ff = compute_gravity_torque_nm_batch(q_in, payload_mass_kg=payload_mass_kg) - compute_gravity_torque_nm_batch(q0, payload_mass_kg=payload_mass_kg)[None, :]
 if qdd_deg_s2 is not None:
  qdd_arr = np.asarray(qdd_deg_s2, dtype=np.float64)
  if is_1d and qdd_arr.ndim == 1: qdd_arr = qdd_arr[None, :]
  if qdd_arr.shape == q_in.shape and np.all(np.isfinite(qdd_arr)): tau_ff = tau_ff + np.radians(qdd_arr) * j_inert[None, :]
 dq_deg = np.degrees(tau_ff / k_stiff[None, :])
 return dq_deg[0] if is_1d else dq_deg
def apply_openloop_torsional_compliance_ff(q_traj_deg, dt_s=0.010, *, scale=1.0, q_ref_deg=None, preserve_endpoints=True, payload_mass_kg=0.35, max_comp_deg=0.45):
 """Bù trước 2 bước (2-step predictor-corrector feedforward) độ võng đàn hồi hộp số sóng thuần vòng hở, khóa biên bậc 5 C2 (0 trôi xung)."""
 q_in, is_1d = _as_q_deg_2d(q_traj_deg, name='q_traj_deg')
 if is_1d: raise ValueError(f'q_traj_deg phải có shape (N, 6), nhận {np.asarray(q_traj_deg).shape}')
 k_gain, dt_v, max_c = float(scale), float(dt_s), float(max_comp_deg)
 if not (math.isfinite(k_gain) and k_gain >= 0.0 and math.isfinite(dt_v) and dt_v > 0.0 and math.isfinite(max_c) and max_c >= 0.0):
  raise ValueError(f'Tham số bù đàn hồi không hợp lệ: scale={scale!r}, dt_s={dt_s!r}, max_comp_deg={max_comp_deg!r}')
 n_pts = len(q_in)
 if k_gain == 0.0 or n_pts < 3 or max_c == 0.0: return q_in.copy()
 dt_v, qdd = max(1e-04, dt_v), np.zeros_like(q_in)
 qdd[1:-1] = (q_in[2:] - 2.0 * q_in[1:-1] + q_in[:-2]) / (dt_v * dt_v)
 q_ref = q_in[0] if q_ref_deg is None else q_ref_deg
 dq_1 = k_gain * compute_openloop_harmonic_deflection_deg(q_in, qdd_deg_s2=qdd, q_ref_deg=q_ref, payload_mass_kg=payload_mass_kg)
 dq_comp = np.clip(k_gain * compute_openloop_harmonic_deflection_deg(q_in + dq_1, qdd_deg_s2=qdd, q_ref_deg=q_ref, payload_mass_kg=payload_mass_kg), -max_c, max_c)
 if preserve_endpoints:
  m_ramp = min(max(2, int(round(0.06 / dt_v))), n_pts // 2)
  env, s_r = np.ones(n_pts, dtype=np.float64), _quintic_step(np.linspace(0.0, 1.0, m_ramp, dtype=np.float64))
  env[:m_ramp] = s_r
  np.minimum(env[-m_ramp:], s_r[::-1], out=env[-m_ramp:])
  env[0] = env[-1] = 0.0
  dq_comp *= env[:, None]
 q_lo_a, q_hi_a = get_q_limit_arrays(np)
 q_out = np.clip(q_in + dq_comp, q_lo_a[None, :], q_hi_a[None, :])
 if preserve_endpoints: q_out[0], q_out[-1] = q_in[0], q_in[-1]
 return q_out
def nema23_torque_avail_45v(motor_rps, t_hold=2.20):
 """Available NEMA 23 pull-out torque (N·m) vs motor speed (rps) at 45 VDC with 25% safety margin."""
 rps_arr = np.asarray(motor_rps, dtype=np.float64)
 is_scalar, rpm = rps_arr.ndim == 0, np.abs(rps_arr) * 60.0
 factor = np.where(rpm <= 320.0, 1.0, np.maximum(0.0, 1.0 - (np.maximum(0.0, rpm - 320.0) / 460.0) ** 1.35))
 res = 0.75 * float(t_hold) * factor
 return float(res) if is_scalar else res
def apply_brush_lag_compensation(P_mm, lag_mm=0.0, corner_cos_thresh=0.75):
 """Compensate brush bristle tangent lag (0..6 mm) along planar XY contact stroke with cosine end-ramp (zero overshoot)."""
 pts, lag = np.asarray(P_mm, dtype=np.float64), float(lag_mm)
 if not math.isfinite(lag) or lag < 0.0: raise ValueError(f'lag_mm phải >= 0, nhận được {lag_mm!r}')
 if lag == 0.0 or len(pts) < 2: return pts.copy()
 lag = min(lag, 6.0)
 if pts.ndim != 2 or pts.shape[1] != 3: raise ValueError(f'P_mm phải có shape (N, 3), nhận được {pts.shape}')
 N = len(pts)
 dp = np.diff(pts, axis=0)
 dp_xy, len_3d = dp[:, :2], np.linalg.norm(dp, axis=1)
 len_xy = np.hypot(dp_xy[:, 0], dp_xy[:, 1])
 seg_xy_ratio = np.where(len_3d > 1e-09, len_xy / np.maximum(len_3d, 1e-09), 0.0)
 z_press_weight, pt_contact = np.ones(N, dtype=np.float64), np.ones(N, dtype=bool)
 if float(np.ptp(pts[:, 2])) > 2.0:
  z_low, z_high = float(np.percentile(pts[:, 2], 25)), float(np.max(pts[:, 2]))
  if (z_high - z_low) >= 5.0:
   z_band = min(4.0, 0.38 * (z_high - z_low))
   z_cmax = z_low + z_band
   pt_contact = pts[:, 2] <= z_cmax
   z_press_weight = _quintic_step(np.clip((z_cmax - pts[:, 2]) / max(1.5, 0.65 * z_band), 0.0, 1.0))
 seg_contact = pt_contact[:-1] & pt_contact[1:] & (seg_xy_ratio > 0.5) & (len_xy > 1e-06)
 unit_seg_xy, valid_xy = np.zeros((N - 1, 2), dtype=np.float64), len_xy > 1e-06
 unit_seg_xy[valid_xy] = dp_xy[valid_xy] / len_xy[valid_xy, None]
 tang_xy, v_weight, w_end, l_ramp, idx_r = np.zeros((N, 2), dtype=np.float64), np.zeros(N, dtype=np.float64), np.zeros(N, dtype=np.float64), max(2.0 * lag, 1e-06), 0
 while idx_r < N - 1:
  if not seg_contact[idx_r]:
   idx_r += 1
   continue
  end_r = idx_r
  while end_r + 1 < N - 1 and seg_contact[end_r + 1]: end_r += 1
  s_run = _cs0_f(len_xy[idx_r:end_r + 1], np)
  w_end[idx_r:end_r + 2] = 0.5 * (1.0 - np.cos(math.pi * np.minimum(1.0, np.minimum(s_run, s_run[-1] - s_run) / l_ramp)))
  idx_r = end_r + 1
 if N >= 3:
  blend = unit_seg_xy[:-1] + unit_seg_xy[1:]
  b_norm = np.hypot(blend[:, 0], blend[:, 1])
  mid_valid = seg_contact[:-1] & seg_contact[1:] & (b_norm > 1e-09)
  tang_xy[1:-1] = np.where(mid_valid[:, None], blend / np.maximum(b_norm[:, None], 1e-09), 0.0)
  cos_v = np.sum(unit_seg_xy[:-1] * unit_seg_xy[1:], axis=1)
  corner_scale = np.where(cos_v >= corner_cos_thresh, 1.0, np.clip(0.5 * (1.0 + cos_v), 0.0, 1.0))
  v_weight[1:-1] = np.where(mid_valid, corner_scale * np.minimum(seg_xy_ratio[:-1], seg_xy_ratio[1:]) * w_end[1:-1] * z_press_weight[1:-1], 0.0)
  offsets_xy, interior_contact, max_off = tang_xy * (lag * v_weight[:, None]), np.zeros(N, dtype=bool), lag * w_end
  interior_contact[1:-1] = mid_valid
  for _ in range(2):
   sm, run_sm = offsets_xy.copy(), interior_contact[1:-1] & interior_contact[:-2] & interior_contact[2:]
   sm[1:-1] = np.where(run_sm[:, None], 0.25 * offsets_xy[:-2] + 0.50 * offsets_xy[1:-1] + 0.25 * offsets_xy[2:], offsets_xy[1:-1])
   sm[~interior_contact] = 0.0
   sm_norm = np.hypot(sm[:, 0], sm[:, 1])
   over_m = sm_norm > max_off + 1e-12
   if np.any(over_m): sm[over_m] *= (max_off[over_m] / np.maximum(sm_norm[over_m], 1e-12))[:, None]
   offsets_xy = sm
 else: offsets_xy = np.zeros((N, 2), dtype=np.float64)
 out = pts.copy()
 out[:, :2] += offsets_xy
 return out
def _zv_pair(f_hz, z_val):
 from . import vibration_shaper as _vs
 a, t = _vs.design_zv(f_hz, z_val)
 return (tuple(float(x) for x in a), tuple(float(x) for x in t))
_CACHE_EI_IMPULSES = {}
def _compute_ei_impulses(f_hz, z_val, v_tol=0.05):
 cache_k = (round(float(f_hz), 6), round(float(z_val), 6), round(float(v_tol), 6))
 if (cached_ei := _lru_get(_CACHE_EI_IMPULSES, cache_k)) is not None: return cached_ei
 from . import vibration_shaper as _vs
 a, t = _vs.design_ei(f_hz, z_val, v_tol=v_tol)
 d_opt = min(0.34, max(0.03, (2.0 / math.pi) * math.sqrt(max(1e-4, float(v_tol) * 0.96))))
 res_ei = (tuple(float(x) for x in a), tuple(float(x) for x in t), d_opt)
 _lru_put(_CACHE_EI_IMPULSES, cache_k, res_ei, 64)
 return res_ei
def _apply_causal_taps(q_mat, taps, n_tail, stride=1):
 q_pad = np.vstack([q_mat, np.repeat(q_mat[-1:, :], n_tail, axis=0)])
 q_out = np.zeros_like(q_pad)
 for m_idx, w_m in enumerate(taps):
  shift_s = m_idx * stride
  if shift_s == 0: q_out += w_m * q_pad
  else:
   q_out[shift_s:] += w_m * q_pad[:-shift_s]
   q_out[:shift_s] += w_m * q_pad[:1]
 return q_out
def _ei_box_k(dt_chk, zvd=False):
 lo, hi, num = (12, 24, 0.88) if zvd else (10, 16, 0.55)
 return max(lo, min(hi, int(math.ceil(num / max(float(dt_chk), 1e-05)))))
def _shaper_tail_len(f_hz_val, z_val, dt_chk, mode_up, delays_last_s):
 th_c = (2.0 * math.pi * f_hz_val) * math.sqrt(max(1e-12, 1.0 - z_val * z_val)) * dt_chk
 if mode_up == 'EI':
  if th_c >= math.pi * 0.5:
   _, _, d_opt = _compute_ei_impulses(f_hz_val, z_val, v_tol=0.05)
   if math.cos(th_c * (1.0 - d_opt)) <= 0.0 and math.cos(th_c * (1.0 + d_opt)) <= 0.0: return 6
  if dt_chk * (2.35 * f_hz_val) > 1.0: return 3 * _ei_box_k(dt_chk)
 else:
  if th_c >= math.pi * 0.5:
   for st_c in (1, 2, 3, 4):
    if math.cos(st_c * th_c) <= 0.0: return 5 * st_c
   if dt_chk * (2.35 * f_hz_val) > 1.0: return 3 * _ei_box_k(dt_chk, zvd=True)
 return int(math.ceil(delays_last_s / dt_chk)) + 2
def apply_unified_zvd_shaper(q_deg, dt, f_nom_hz=_TS_HARMONIC_F_NOM_HZ, zeta=_TS_HARMONIC_ZETA, *, preserve_endpoints=True, mode='ZVD', v_tol=0.05):
 """3-impulse ZVD / EI vibration shaper across dt in (0, 0.060 s], delegating impulse design to vibration_shaper."""
 mode_up = str(mode or 'ZVD').strip().upper()
 if mode_up not in ('OFF', 'NONE', 'ZVD', 'EI'): raise ValueError(f"mode phải là 'OFF', 'ZVD' hoặc 'EI', nhận được {mode!r}")
 v_tol_val, dt_val, f_hz, z_val = float(v_tol), float(dt), float(f_nom_hz), float(zeta)
 if not (math.isfinite(v_tol_val) and 0.0 < v_tol_val < 1.0 and math.isfinite(dt_val) and 0.0 < dt_val <= 0.060 + 1e-12 and math.isfinite(f_hz) and f_hz > 0.0 and math.isfinite(z_val) and 0.0 <= z_val < 1.0):
  raise ValueError(f'Thông số ZVD/EI không hợp lệ: dt={dt!r}, f_nom_hz={f_nom_hz!r}, zeta={zeta!r}, v_tol={v_tol!r}')
 q_in = np.asarray(q_deg, dtype=np.float64)
 if q_in.ndim not in (1, 2) or not np.all(np.isfinite(q_in)): raise ValueError(f'q_deg không hợp lệ: shape={q_in.shape}')
 if mode_up in ('OFF', 'NONE') or len(q_in) == 0: return q_in.copy()
 is_1d, q_mat = q_in.ndim == 1, (q_in[:, None] if q_in.ndim == 1 else q_in)
 wn, sq_d = 2.0 * math.pi * f_hz, math.sqrt(max(1e-12, 1.0 - z_val * z_val))
 theta = wn * sq_d * dt_val
 def _convolve_impulses(amps, delays_s):
  q_pad = np.vstack([q_mat, np.repeat(q_mat[-1:, :], int(math.ceil(delays_s[-1] / dt_val)) + 2, axis=0)])
  t_grid, q_res, max_idx = np.arange(q_pad.shape[0], dtype=np.float64) * dt_val, np.zeros_like(q_pad), q_pad.shape[0] - 2
  for a_k, d_k in zip(amps, delays_s):
   t_shift = np.clip(t_grid - d_k, 0.0, t_grid[-1])
   idx = np.clip(np.searchsorted(t_grid, t_shift, side='right') - 1, 0, max_idx)
   q_res += a_k * (q_pad[idx] + np.clip((t_shift - t_grid[idx]) / dt_val, 0.0, 1.0)[:, None] * (q_pad[idx + 1] - q_pad[idx]))
  return q_res
 def _box3(k_box):
  b1 = np.ones(k_box, dtype=np.float64) / float(k_box)
  taps = np.convolve(np.convolve(b1, b1), b1)
  return _apply_causal_taps(q_mat, taps / np.sum(taps), len(taps) + 2)
 def _z_quad(r, th):
  p = np.array([1.0, -2.0 * r * math.cos(th), r * r], dtype=np.float64)
  return p / float(np.sum(p))
 if mode_up == 'EI':
  amps_ei, dels_ei, d_opt = _compute_ei_impulses(f_hz, z_val, v_tol=v_tol_val)
  wn_lo, wn_hi = wn * (1.0 - d_opt), wn * (1.0 + d_opt)
  th_lo, th_hi = wn_lo * sq_d * dt_val, wn_hi * sq_d * dt_val
  if theta >= math.pi * 0.5 and math.cos(th_lo) <= 0.0 and math.cos(th_hi) <= 0.0:
   taps = np.convolve(_z_quad(math.exp(-z_val * wn_lo * dt_val), th_lo), _z_quad(math.exp(-z_val * wn_hi * dt_val), th_hi))
   q_out = _apply_causal_taps(q_mat, taps / np.sum(taps), len(taps) + 1)
  elif dt_val * (2.35 * f_hz) > 1.0: q_out = _box3(_ei_box_k(dt_val))
  else: q_out = _convolve_impulses(amps_ei, dels_ei)
 else:
  stride_chosen = next((st for st in (1, 2, 3, 4) if math.cos(st * theta) <= 0.0), None) if theta >= math.pi * 0.5 else None
  if stride_chosen is not None:
   p_s = _z_quad(math.exp(-z_val * wn * dt_val * float(stride_chosen)), stride_chosen * theta)
   taps = np.convolve(p_s, p_s)
   q_out = _apply_causal_taps(q_mat, taps / np.sum(taps), 5 * stride_chosen, stride=stride_chosen)
  elif dt_val * (2.35 * f_hz) > 1.0: q_out = _box3(_ei_box_k(dt_val, zvd=True))
  else:
   from . import vibration_shaper as _vs
   q_out = _convolve_impulses(*_vs.design_zvd(f_hz, z_val))
 if preserve_endpoints: q_out[0], q_out[-1] = q_mat[0], q_mat[-1]
 return q_out[:, 0] if is_1d else q_out
def apply_ei_shaper(q_deg, dt, f_nom_hz=_TS_HARMONIC_F_NOM_HZ, zeta=_TS_HARMONIC_ZETA, *, preserve_endpoints=True, v_tol=0.05):
 """Bộ lọc giảm chấn EI cho bước lưới dt trong (0, 0.060] s."""
 return apply_unified_zvd_shaper(q_deg, dt, f_nom_hz=f_nom_hz, zeta=zeta, preserve_endpoints=preserve_endpoints, mode='EI', v_tol=v_tol)
def _seg_cyl_min_r2(pxA, pyA, pzA, pxB, pyB, pzB, base_h):
 """Bình phương khoảng cách xuyên tâm min tới trục Z trên đoạn [pA, pB] phần nằm dưới z < base_h."""
 dx, dy, dz = pxB - pxA, pyB - pyA, pzB - pzA
 valid_lo, valid_hi = pzA < base_h, pzB < base_h
 t_lo, t_hi, cross_mask = np.zeros_like(pzA), np.ones_like(pzA), valid_lo ^ valid_hi
 if bool(np.any(cross_mask)):
  dz_c, lo_in = dz[cross_mask], valid_lo[cross_mask]
  t_c = np.clip((base_h - pzA[cross_mask]) / np.where(np.abs(dz_c) > 1e-12, dz_c, 1e-12), 0.0, 1.0)
  t_hi[cross_mask], t_lo[cross_mask] = np.where(lo_in, t_c, 1.0), np.where(lo_in, 0.0, t_c)
 t_star = np.clip(-(pxA * dx + pyA * dy) / np.maximum(dx * dx + dy * dy, 1e-12), t_lo, t_hi)
 cx, cy = pxA + t_star * dx, pyA + t_star * dy
 return (valid_lo | valid_hi, cx * cx + cy * cy)
def check_trajectory_workspace_clearance(q_deg_arr, min_z_mm: float = -15.0, base_radius_mm: float = 65.0, base_height_mm: float | None = None) -> dict:
 """Gác cổng an toàn va chạm sàn/mặt bàn và thân khâu (o2->o4, o4->o6) cắt trụ đế J1 (< 1.5 ms cho 5,000 điểm)."""
 from . import dh_thuan as _dht_wc, thong_so_robot as _tsr_wc
 q_deg, _ = _as_q_deg_2d(q_deg_arr, name='q_deg_arr', allow_7=True)
 N = len(q_deg)
 if N == 0: return {'ok': True, 'min_tcp_z_mm': 0.0, 'min_elbow_z_mm': 0.0, 'min_base_clearance_mm': 0.0, 'violation_count': 0}
 min_z, base_r = float(min_z_mm), float(base_radius_mm)
 base_h = (210.0 + _tsr_wc.get_active_base_pad_mm()) if base_height_mm is None else float(base_height_mm)
 if not (math.isfinite(min_z) and math.isfinite(base_r) and math.isfinite(base_h)) or base_r < 0.0:
  raise ValueError('Ngưỡng kiểm tra khoảng sáng phải là số hữu hạn hợp lệ')
 pa = _dht_wc.fk_all_joints_batch(np.radians(q_deg), return_transforms=False)
 o2x, o2y, o2z, o4x, o4y, o4z, o6x, o6y, o6z = pa[:, 2, 0], pa[:, 2, 1], pa[:, 2, 2], pa[:, 4, 0], pa[:, 4, 1], pa[:, 4, 2], pa[:, 6, 0], pa[:, 6, 1], pa[:, 6, 2]
 floor_viol = (o2z < min_z) | (o4z < min_z) | (o6z < min_z)
 in24, r2_24 = _seg_cyl_min_r2(o2x, o2y, o2z, o4x, o4y, o4z, base_h)
 in46, r2_46 = _seg_cyl_min_r2(o4x, o4y, o4z, o6x, o6y, o6z, base_h)
 base_viol = (in24 & (r2_24 < base_r * base_r)) | (in46 & (r2_46 < base_r * base_r))
 if bool(np.any(in24 | in46)):
  min_r2 = min(float(np.min(r2_24[in24])) if bool(np.any(in24)) else 1e30, float(np.min(r2_46[in46])) if bool(np.any(in46)) else 1e30)
 else:
  min_r2 = min(float(np.min(o4x * o4x + o4y * o4y)), float(np.min(o6x * o6x + o6y * o6y)))
 viol_count = int(np.sum(floor_viol | base_viol))
 return {'ok': bool(viol_count == 0), 'min_tcp_z_mm': float(np.min(o6z)), 'min_elbow_z_mm': float(np.min(o2z)), 'min_base_clearance_mm': math.sqrt(max(0.0, min_r2)) - base_r, 'violation_count': viol_count}
_M_DIAG_FIT_CACHE = None
def _eval_m_diag_batch_kgm2(q_rad):
 """Tính đường chéo ma trận quán tính M_diag(q) (kg·m²) theo tư thế (K, 6) từ LQR_M21_FIT SSOT (lazy, 0 cold-import)."""
 global _M_DIAG_FIT_CACHE
 q_arr = np.asarray(q_rad, dtype=np.float64)
 K, floor_j = len(q_arr), np.asarray(_TS_JOINT_REF_INERTIA_KGM2, dtype=np.float64).reshape(1, 6)
 if _M_DIAG_FIT_CACHE is None:
  try:
   from . import lqr_encoder_ctrl as _lec
   _M_DIAG_FIT_CACHE = np.ascontiguousarray(np.asarray(_lec.LQR_M21_FIT, dtype=np.float64)[:, (0, 6, 11, 15, 18, 20)], dtype=np.float64)
  except Exception: _M_DIAG_FIT_CACHE = False
 if _M_DIAG_FIT_CACHE is not False:
  q2, q3, q4, q5 = q_arr[:, 1], q_arr[:, 2], q_arr[:, 3], q_arr[:, 4]
  q23, q235 = q2 + q3, q2 + q3 + q5
  c2, s2, c3, s3, c23, s23, c4, s4, c5, s5 = np.cos(q2), np.sin(q2), np.cos(q3), np.sin(q3), np.cos(q23), np.sin(q23), np.cos(q4), np.sin(q4), np.cos(q5), np.sin(q5)
  p24 = np.column_stack((np.ones(K, dtype=np.float64), c2, s2, c3, s3, c23, s23, np.cos(2.0 * q2), np.sin(2.0 * q2), np.cos(2.0 * q23), np.sin(2.0 * q23), np.cos(2.0 * q2 + q3), np.sin(2.0 * q2 + q3), np.cos(q2 + 2.0 * q3), np.sin(q2 + 2.0 * q3), c4, s4, np.cos(2.0 * q4), c5, s5, np.cos(q235), np.sin(q235), c3 * c5, c4 * s5))
  return np.maximum(p24 @ _M_DIAG_FIT_CACHE, floor_j)
 from . import dh_thuan as _dht, thong_so_robot as _ts
 pts_m = _dht.fk_all_joints_batch(q_arr, return_transforms=False) * 0.001
 o1, o2, o4, o6 = pts_m[:, 1], pts_m[:, 2], pts_m[:, 4], pts_m[:, 6]
 com_u, com_f, com_w, ms = 0.5 * (o1 + o2), 0.5 * (o2 + o4), 0.5 * (o4 + o6), _ts.CAD_LINK_MASSES_KG
 m_u, m_e, m_f, m_w4, m_w5 = float(ms[1]), float(ms[2]), float(ms[3]), float(ms[4]), float(ms[5]) + 0.50
 m_out = np.repeat(floor_j, K, axis=0)
 m_out[:, 0] += m_u * np.sum(com_u[:, :2] ** 2, axis=1) + m_e * np.sum(o2[:, :2] ** 2, axis=1) + m_f * np.sum(com_f[:, :2] ** 2, axis=1) + (m_w4 + m_w5) * np.sum(o4[:, :2] ** 2, axis=1)
 m_out[:, 1] += m_u * np.sum((com_u - o1) ** 2, axis=1) + m_e * np.sum((o2 - o1) ** 2, axis=1) + m_f * np.sum((com_f - o1) ** 2, axis=1) + m_w4 * np.sum((o4 - o1) ** 2, axis=1) + m_w5 * np.sum((com_w - o1) ** 2, axis=1)
 m_out[:, 2] += m_f * np.sum((com_f - o2) ** 2, axis=1) + m_w4 * np.sum((o4 - o2) ** 2, axis=1) + m_w5 * np.sum((com_w - o2) ** 2, axis=1)
 m_w5_r2 = m_w5 * np.sum((com_w - o4) ** 2, axis=1)
 m_out[:, 3] += m_w5_r2
 m_out[:, 4] += m_w5_r2
 return m_out
_LAZY_NP_ATTRS = frozenset(('PointArray', 'Q_HOME_DEFAULT', 'Q_NHA', 'Q_HOME_RAD', 'RPY_DEFAULT', 'R_DEFAULT_3X3'))
def __getattr__(name):
 if name in _LAZY_NP_ATTRS:
  _ensure_np()
  return globals()[name]
 raise AttributeError(f'module {__name__!r} has no attribute {name!r}')
def __dir__(): return sorted(set(globals()) | _LAZY_NP_ATTRS)
