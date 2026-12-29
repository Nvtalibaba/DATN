# v514
"""3D robot visualization and offline trajectory simulation views (split from views.py)."""
from contextlib import suppress
import gc
import math
import time

from .views import (
    FastBlitAxisCache, Figure, FigureCanvasTkAgg, _LazyNumpy, _LazyTk, _LazyTtk,
    _bind_guarded_hotkeys, _compute_dpi_safe_geometry, _ensure_mpl_vn_fonts, _ensure_views_ui_theme,
    _export_figure_png, _export_table_csv, attach_unified_view_controls,
)

tk, ttk, np = _LazyTk(globals()), _LazyTtk(globals()), _LazyNumpy(globals())

_L_ROT_MM_PER_RAD = 180.0 / math.pi
_MAX_3D_TRAIL_POINTS = 8000
_MODEL_TAGS = ("calc", "stm", "enc")
_HOME_DEG_FALLBACK = (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)

_MODEL_SPECS = (
    ("calc", "Tính toán", "#0284c7", 3.0, "-", 1.6, 0.32, "#3b82f6", "#ec4899", 2.5),
    ("stm", "STM32", "#15803d", 2.5, "--", 1.5, 0.30, "#22c55e", "#10b981", 2.0),
    ("enc", "Encoder", "#b45309", 2.0, "-.", 1.5, 0.30, "#f97316", "#f59e0b", 2.0),
)
_3D_PRESET_VIEWS = (("3D ISO", 25, -60), ("Top (XY)", 90, -90), ("Front (XZ)", 0, -90), ("Side (YZ)", 0, 0))
_3D_CHK_SPECS = (
    (0, "calc", "Tính toán", True), (0, "stm", "STM32", True),
    (0, "enc", "Encoder", True), (0, "tcp", "Quỹ đạo TCP", True),
    (1, "envelope", "Vùng bao", False), (1, "ghost", "Ghost", False),
    (1, "velocity", "Vector vận tốc TCP", False), (1, "ellipsoid", "Elip linh hoạt", False),
    (2, "curvature", "Độ cong (Heatmap)", False), (2, "speed_heatmap", "Tốc độ TCP (Heatmap)", False),
    (2, "error_hud", "Bảng sai lệch (HUD)", True), (2, "tcp_frame", "Tam diện TCP", False),
)


class FastCursorScrubber:
    def __init__(self, marker_artist, trail_artist=None, sample_indexes=None, path_points=None):
        import numpy as _np
        self._np = _np
        self.marker_artist, self.trail_artist = marker_artist, trail_artist
        self.sample_indexes, self.path_points = sample_indexes, path_points
        self.last_reached_count = -1
        self._pt_x = _np.zeros(1, dtype=_np.float64)
        self._pt_y = _np.zeros(1, dtype=_np.float64)
        self._pt_z = _np.zeros(1, dtype=_np.float64)
        self._has_3d = hasattr(marker_artist, "set_data_3d")
        self._trail_has_3d = hasattr(trail_artist, "set_data_3d") if trail_artist is not None else False

    def update_point_fast(self, x, y, z=None):
        self._pt_x[0], self._pt_y[0] = x, y
        if z is not None and self._has_3d:
            self._pt_z[0] = z
            self.marker_artist.set_data_3d(self._pt_x, self._pt_y, self._pt_z)
        else:
            self.marker_artist.set_data(self._pt_x, self._pt_y)

    def scrub_to(self, index, current_pos=None):
        if current_pos is not None:
            try:
                n_pos = len(current_pos)
            except TypeError:
                n_pos = 0
            if n_pos >= 3:
                self.update_point_fast(current_pos[0], current_pos[1], current_pos[2])
            elif n_pos >= 2:
                self.update_point_fast(current_pos[0], current_pos[1])
        if self.trail_artist is not None and self.sample_indexes is not None and self.path_points is not None:
            pts = self._np.asarray(self.path_points)
            if pts.ndim != 2 or pts.shape[0] == 0 or pts.shape[1] < 2:
                return
            count = int(self.sample_indexes.searchsorted(index, side="right"))
            if count != self.last_reached_count:
                self.last_reached_count = count
                sub = pts[:count]
                if len(sub) == 0:
                    self.trail_artist.set_data_3d([], [], []) if self._trail_has_3d else self.trail_artist.set_data([], [])
                elif self._trail_has_3d and pts.shape[1] >= 3:
                    self.trail_artist.set_data_3d(sub[:, 0], sub[:, 1], sub[:, 2])
                else:
                    self.trail_artist.set_data(sub[:, 0], sub[:, 1])


# ======================================================================
# SO(3) / Quaternion Red-List Helpers (views._VIEWS_3D_EXPORTS — LOCKED)
# ======================================================================
def _rpy_deg_to_quat_batch(rpy_deg):
    """Chuyen (3,) hoac (N, 3) goc Roll-Pitch-Yaw (do, ZYX R=Rz*Ry*Rx) sang quaternion don vi lien tuc ban cau."""
    raw = np.asarray(rpy_deg, dtype=np.float64)
    if raw.size == 0:
        return np.empty((0, 4), dtype=np.float64)
    rpy_arr = raw.reshape((-1, 3))
    n = len(rpy_arr)
    half_rad = np.radians(rpy_arr) * 0.5
    cx, sx = np.cos(half_rad[:, 0]), np.sin(half_rad[:, 0])
    cy, sy = np.cos(half_rad[:, 1]), np.sin(half_rad[:, 1])
    cz, sz = np.cos(half_rad[:, 2]), np.sin(half_rad[:, 2])
    quats = np.empty((n, 4), dtype=np.float64)
    quats[:, 0] = cz * cy * cx + sz * sy * sx
    quats[:, 1] = cz * cy * sx - sz * sy * cx
    quats[:, 2] = cz * sy * cx + sz * cy * sx
    quats[:, 3] = sz * cy * cx - cz * sy * sx
    quats /= np.maximum(np.linalg.norm(quats, axis=1), 1e-15)[:, None]
    for k in range(1, n):
        if float(np.dot(quats[k - 1], quats[k])) < 0.0:
            quats[k] = -quats[k]
    return quats


def _quat_to_R_batch(quats):
    """Chuyen (4,) hoac (N, 4) quaternion don vi (w, x, y, z) sang ma tran xoay SO(3) (N, 3, 3)."""
    raw = np.asarray(quats, dtype=np.float64)
    if raw.size == 0:
        return np.empty((0, 3, 3), dtype=np.float64)
    q = raw.reshape((-1, 4))
    q = q / np.maximum(np.linalg.norm(q, axis=1), 1e-15)[:, None]
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    R = np.empty((len(q), 3, 3), dtype=np.float64)
    R[:, 0, 0], R[:, 0, 1], R[:, 0, 2] = 1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)
    R[:, 1, 0], R[:, 1, 1], R[:, 1, 2] = 2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)
    R[:, 2, 0], R[:, 2, 1], R[:, 2, 2] = 2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)
    return R


def _quat_batch_to_rpy_deg(quats, rpy_ref_deg=None):
    """Chuyen (4,) hoac (N, 4) quaternion sang RPY (do) lien tuc (ho tro rpy_ref_deg 1D (3,) lan 2D (N, 3))."""
    R = _quat_to_R_batch(quats)
    if len(R) == 0:
        return np.empty((0, 3), dtype=np.float64), R
    from .plot_data import _R_batch_to_unwrapped_rpy_deg
    ref0 = None
    if rpy_ref_deg is not None:
        ref_arr = np.asarray(rpy_ref_deg, dtype=np.float64)
        if ref_arr.ndim == 1 and ref_arr.size >= 3:
            ref0 = ref_arr[:3]
        elif ref_arr.ndim >= 2 and ref_arr.shape[0] > 0 and ref_arr.shape[-1] >= 3:
            ref0 = ref_arr.reshape((-1, ref_arr.shape[-1]))[0, :3]
    init_rad = np.radians(ref0) if ref0 is not None else None
    rpy_deg = _R_batch_to_unwrapped_rpy_deg(R, init_rpy_rad=init_rad)
    if ref0 is not None:
        rpy_deg[0] = ref0
    return rpy_deg, R


def _se3_arc_length(xyz, quats, l_rot=_L_ROT_MM_PER_RAD):
    """Tinh do dai cung ghep doi SE(3) ds_eff = sqrt(||dP||^2 + (L_rot * dTheta_SO3)^2)."""
    n = len(xyz)
    s = np.zeros(n, dtype=np.float64)
    if n < 2:
        return s
    dp = np.diff(xyz, axis=0)
    dp_sq = np.einsum("ij,ij->i", dp, dp)
    dots = np.abs(np.sum(quats[:-1] * quats[1:], axis=1))
    dtheta = 2.0 * np.arccos(np.clip(dots, 0.0, 1.0))
    np.cumsum(np.sqrt(dp_sq + (l_rot * dtheta) ** 2), out=s[1:])
    return s


def _slerp_quats(u_new, u_old, q_knots):
    """Noi suy Quaternion SLERP duong ngan nhat SO(3) theo tham so u_old tang don dieu."""
    m = len(u_new)
    if m == 0:
        return np.empty((0, 4), dtype=np.float64)
    qk = np.asarray(q_knots, dtype=np.float64).reshape((-1, 4))
    if len(qk) == 1:
        return np.tile(qk[0], (m, 1))
    n_seg = max(0, len(u_old) - 2)
    idx = np.clip(np.searchsorted(u_old, u_new, side="right") - 1, 0, n_seg)
    du = np.maximum(u_old[idx + 1] - u_old[idx], 1e-15)
    tau = np.clip((u_new - u_old[idx]) / du, 0.0, 1.0)
    q0, q1 = qk[idx], qk[idx + 1].copy()
    dots = np.sum(q0 * q1, axis=1)
    neg = dots < 0.0
    if np.any(neg):
        q1[neg] = -q1[neg]
        dots[neg] = -dots[neg]
    omega = np.arccos(np.clip(dots, -1.0, 1.0))
    sin_omega = np.sin(omega)
    small = sin_omega < 1e-7
    sin_safe = np.where(small, 1.0, sin_omega)
    w0 = np.where(small, 1.0 - tau, np.sin((1.0 - tau) * omega) / sin_safe)
    w1 = np.where(small, tau, np.sin(tau * omega) / sin_safe)
    q_out = w0[:, None] * q0 + w1[:, None] * q1
    q_out /= np.maximum(np.linalg.norm(q_out, axis=1), 1e-15)[:, None]
    return q_out

def _default_t_3d(n: int):
    return np.linspace(0.0, max(0.5, 0.05 * (n - 1)), n)
from .views import _cancel_after_keys, _make_toplevel_shell, _pack_w, _set_win_attrs, _tk_alive
def _ik_or_home_for_3d(rs, xyz, need_joints, *, recompute_rot=False, fk_batch_fn=None):
    if not need_joints: return None, rs
    try:
        from . import dh_nghich as _ik_mod
        from .thong_so_robot import Q_HOME_RAD as _q_home_rad
        q_rad, loi, _ = _ik_mod.ik_lien_tuc(rs, xyz, _q_home_rad)
        if not loi and len(q_rad) == len(xyz): return np.degrees(q_rad), (fk_batch_fn(q_rad, return_full=True)[:, :3, :3].copy() if (recompute_rot and fk_batch_fn is not None) else rs)
        return np.tile(np.degrees(_q_home_rad), (len(xyz), 1)), rs
    except Exception: return np.tile(np.array(_HOME_DEG_FALLBACK, dtype=float), (len(xyz), 1)), rs
def _interp_cols(arr, n_out):
    u_old, u_new = np.linspace(0.0, 1.0, len(arr)), np.linspace(0.0, 1.0, n_out)
    return np.column_stack([np.interp(u_new, u_old, arr[:, c]) for c in range(arr.shape[1])])
def _normalize_trajectory_poses_for_3d(points, min_points=2, need_joints=True):
    from .dh_thuan import fk_batch
    err_msg = f"Cần ít nhất {min_points} điểm quỹ đạo hữu hạn"
    if isinstance(points, dict):
        for k_sub in ("csv_points", "points"):
            if points.get(k_sub) is not None: return _normalize_trajectory_poses_for_3d(points[k_sub], min_points=min_points, need_joints=need_joints)
        if (p_in := next((points[k] for k in ("input_P", "P", "poses") if k in points), None)) is not None:
            p_arr = np.asarray(p_in, dtype=float)
            if p_arr.ndim != 2 or p_arr.shape[1] < 3 or len(p_arr) < 2 or not np.isfinite(p_arr).all(): raise ValueError(err_msg)
            xyz, rpy_in = p_arr[:, :3].copy(), points.get("input_RPY", points.get("RPY"))
            rpy_arr = np.asarray(rpy_in, dtype=float)[:, :3].copy() if rpy_in is not None else (p_arr[:, 3:6].copy() if p_arr.shape[1] >= 6 else np.tile([180.0, 0.0, 0.0], (len(xyz), 1)))
            if not np.isfinite(rpy_arr).all(): raise ValueError("Góc định hướng Roll/Pitch/Yaw phải hữu hạn")
            q_knots = _rpy_deg_to_quat_batch(rpy_arr)
            if len(xyz) < min_points:
                s_old = _se3_arc_length(xyz, q_knots)
                u_old, u_new = ((s_old / s_old[-1]) if s_old[-1] > 1e-12 else np.linspace(0.0, 1.0, len(xyz))), np.linspace(0.0, 1.0, min_points)
                xyz = np.column_stack([np.interp(u_new, u_old, xyz[:, c]) for c in range(3)])
                rpy_arr, rs = _quat_batch_to_rpy_deg(_slerp_quats(u_new, u_old, q_knots), rpy_ref_deg=rpy_arr)
            else: rs = _quat_to_R_batch(q_knots)
            q_deg, R_tcp = _ik_or_home_for_3d(rs, xyz, need_joints, recompute_rot=True, fk_batch_fn=fk_batch)
            return _default_t_3d(len(xyz)), q_deg, xyz, R_tcp, rpy_arr
    if isinstance(points, (tuple, list)) and len(points) == 2:
        p_elem = ori_elem = None
        with suppress(Exception): p_elem, ori_elem = np.asarray(points[0], dtype=float), np.asarray(points[1], dtype=float)
        if p_elem is not None and p_elem.ndim == 2 and p_elem.shape[1] >= 3 and ori_elem is not None and len(ori_elem) == len(p_elem):
            if ori_elem.ndim == 2 and ori_elem.shape[1] >= 3: return _normalize_trajectory_poses_for_3d({"input_P": p_elem[:, :3], "input_RPY": ori_elem[:, :3]}, min_points=min_points, need_joints=need_joints)
            if ori_elem.ndim == 3 and ori_elem.shape[1:] == (3, 3):
                if len(p_elem) < 2 or not (np.isfinite(p_elem).all() and np.isfinite(ori_elem).all()): raise ValueError(err_msg)
                xyz, R_tcp = p_elem[:, :3].copy(), ori_elem.copy()
                return _default_t_3d(len(xyz)), _ik_or_home_for_3d(R_tcp, xyz, need_joints)[0], xyz, R_tcp, None
    data = np.asarray(points.data if (hasattr(points, "data") and isinstance(points.data, np.ndarray)) else points, dtype=float)
    if data.ndim != 2 or len(data) < 2 or not np.isfinite(data).all(): raise ValueError(err_msg)
    cols = data.shape[1]
    if cols in (6, 7):
        if cols == 7:
            if len(data) < min_points: raise ValueError(f"Cần ít nhất {min_points} điểm quỹ đạo hợp lệ")
            t, q_deg = data[:, 0].copy(), data[:, 1:7].copy()
            if np.any(np.diff(t) < 0): raise ValueError("Quỹ đạo mô phỏng phải hữu hạn và thời gian phải tăng")
            if not np.all(np.diff(t) > 0): t = _default_t_3d(len(q_deg))
        else:
            q_deg = _interp_cols(data, min_points) if len(data) < min_points else data.copy()
            t = _default_t_3d(len(q_deg))
        T_fk = fk_batch(np.radians(q_deg), return_full=True)
        return t, q_deg, T_fk[:, :3, 3].copy(), T_fk[:, :3, :3].copy(), None
    if cols == 3: return _normalize_trajectory_poses_for_3d({"input_P": data}, min_points=min_points)
    raise ValueError(f"Cần ít nhất {min_points} điểm quỹ đạo hợp lệ")
def _normalize_trajectory_points_for_3d(points, min_points=2): return _normalize_trajectory_poses_for_3d(points, min_points=min_points)[:3]
def _compute_robot_3d_bounds():
    from .thong_so_robot import A_MM, D_MM
    r_xy = max(680.0, (abs(float(A_MM[0])) + abs(float(A_MM[1])) + abs(float(A_MM[2])) + abs(float(D_MM[3])) + abs(float(D_MM[5]))) * 1.02)
    return (-r_xy, r_xy), (-r_xy, r_xy), (-150.0, max(1150.0, float(D_MM[0]) + r_xy))
def _insert_nan_breaks(pts, mask):
    if len(idx := np.flatnonzero(mask)) == 0: return np.empty((0, 3), dtype=np.float64)
    if len(gaps := np.flatnonzero(np.diff(idx) > 1)) == 0: return pts[idx]
    out = np.full((len(idx) + len(gaps), 3), np.nan, dtype=np.float64)
    out[np.arange(len(idx)) + np.searchsorted(gaps, np.arange(len(idx)), side="left")] = pts[idx]
    return out
def _estimate_paper_pen_down_mask(pts, *, plane_cache=None, cache_key=None, dh_sig=None):
    if (n := len(pts)) < 6: return np.ones(n, dtype=bool)
    fin = np.all(np.isfinite(pts), axis=1)
    if (n_fin := int(np.count_nonzero(fin))) < 6: return fin.copy()
    x, y, z = pts[fin, 0], pts[fin, 1], pts[fin, 2]
    h_perp = z - float(np.percentile(z, 15))
    if max(float(np.ptp(x)), float(np.ptp(y))) > 1e-3:
        c_fit = inv_n = None
        if plane_cache is not None:
            if plane_cache.get("_dh_sig") != dh_sig:
                plane_cache.clear()
                plane_cache["_dh_sig"] = dh_sig
            if (ent := plane_cache.get(cache_key)) is not None and ent[0] <= n_fin < ent[0] + 64: c_fit, inv_n = ent[1], ent[2]
        if c_fit is None:
            A_all = np.column_stack((x, y, np.ones(n_fin, dtype=np.float64)))
            with suppress(Exception):
                c_fit = np.linalg.lstsq(A_all, z, rcond=None)[0]
                for pct, extra in ((60, 0.0), (45, 1.5)):
                    low_m = (res := z - (A_all @ c_fit)) <= (float(np.percentile(res, pct)) + extra)
                    if int(np.count_nonzero(low_m)) >= 4: c_fit = np.linalg.lstsq(A_all[low_m], z[low_m], rcond=None)[0]
                inv_n = 1.0 / math.sqrt(1.0 + float(c_fit[0]) ** 2 + float(c_fit[1]) ** 2)
                if plane_cache is not None: plane_cache[cache_key] = (n_fin, c_fit, inv_n)
        if c_fit is not None and inv_n is not None: h_perp = (z - (float(c_fit[0]) * x + float(c_fit[1]) * y + float(c_fit[2]))) * inv_n
    h_p5, h_p15, h_p40, h_p95 = np.percentile(h_perp, (5.0, 15.0, 40.0, 95.0))
    if float(h_p40 - h_p5) > 1.2 or (h_span := float(h_p95 - h_p15)) < 2.5: return fin.copy()
    is_write_f = (h_perp - float(h_p15)) <= max(1.5, min(3.5, 0.25 * h_span))
    if (n_w := int(np.count_nonzero(is_write_f))) < max(3, int(0.20 * n_fin)) or (n_fin - n_w) < 2: return fin.copy()
    out_mask = np.zeros(n, dtype=bool)
    out_mask[fin] = is_write_f
    return out_mask
def _split_pen_write_lift_3d(pts, pen_down_mask=None, *, plane_cache=None, cache_key=None, dh_sig=None, return_mask=False):
    arr = pts if (isinstance(pts, np.ndarray) and pts.dtype == np.float64 and pts.ndim == 2 and pts.shape[1] >= 3) else np.asarray(pts, dtype=np.float64)
    empty = np.empty((0, 3), dtype=np.float64)
    if arr.size == 0 or arr.ndim != 2 or arr.shape[1] < 3: return (empty, empty, np.empty(0, dtype=bool)) if return_mask else (empty, empty)
    p3, fin = arr[:, :3], np.all(np.isfinite(arr[:, :3]), axis=1)
    is_write = (np.asarray(pen_down_mask, dtype=bool) & fin) if (pen_down_mask is not None and len(pen_down_mask) == len(p3)) else _estimate_paper_pen_down_mask(p3, plane_cache=plane_cache, cache_key=cache_key, dh_sig=dh_sig)
    if not np.any(is_lift := fin & (~is_write)): return (p3, empty, is_write) if return_mask else (p3, empty)
    lift_ext = is_lift.copy()
    if len(is_lift) >= 2:
        lift_ext[:-1] |= is_lift[1:] & fin[:-1]
        lift_ext[1:] |= is_lift[:-1] & fin[1:]
    pw, pl = _insert_nan_breaks(p3, is_write), _insert_nan_breaks(p3, lift_ext)
    return (pw, pl, is_write) if return_mask else (pw, pl)
def _normalize_3d_trails_arg(trails):
    if isinstance(trails, dict): return (trails.get("calc", trails.get("cmd")), trails.get("stm"), trails.get("enc"))
    if isinstance(trails, np.ndarray):
        if trails.ndim == 2 and trails.shape[1] >= 3: return (trails[:, :3], None, None)
        return tuple(trails[i] if i < len(trails) else None for i in range(3)) if (trails.ndim == 3 and len(trails) > 0) else None
    if isinstance(trails, (tuple, list)):
        if not trails: return (None, None, None)
        f0 = trails[0]
        if isinstance(f0, (tuple, list, np.ndarray)) and not isinstance(f0, dict) and len(f0) >= 3 and all(isinstance(v, (int, float, np.number)) for v in f0[:3]): return (trails, None, None)
        return tuple(trails[i] if i < len(trails) else None for i in range(3))
    return None
def _clear_3d_lines(*artists, hide=True):
    for art in artists:
        if hide: art.set_visible(False)
        art.set_data_3d([], [], [])
def _set_line_3d(art, pts, *, vis=None):
    if pts is not None and len(pts) > 0:
        if vis is not None: art.set_visible(bool(vis))
        art.set_data_3d(pts[:, 0], pts[:, 1], pts[:, 2])
    else: _clear_3d_lines(art, hide=bool(vis))
def _trail_end_sig(pts, *extra):
    lp = pts[-1]
    return (len(pts), round(float(lp[0]), 4), round(float(lp[1]), 4), round(float(lp[2]), 4), *extra)
def _make_tcp_triad_lines(ax, colors=("#ef4444", "#22c55e", "#2563eb"), *, visible: bool = True):
    arts = tuple(ax.plot([], [], [], "-", color=c, lw=lw, label=lbl)[0] for c, lw, lbl in ((colors[0], 2.0, "Trục TCP X (Đỏ)"), (colors[1], 2.0, "Trục TCP Y (Xanh lá)"), (colors[2], 2.2, "Trục TCP Z (Mũi công cụ)")))
    if not visible:
        for a in arts: a.set_visible(False)
    return arts
def _set_tcp_triad(arts, p6, R6, length: float, buf=None):
    for ci, art in enumerate(arts):
        art.set_visible(True)
        end = p6 + length * R6[:, ci]
        if buf is not None:
            buf[ci][:, 0], buf[ci][:, 1] = p6, end
            art.set_data_3d(buf[ci][0], buf[ci][1], buf[ci][2])
        else: art.set_data_3d([p6[0], end[0]], [p6[1], end[1]], [p6[2], end[2]])
def _render_3d_fc(fc, canvas, *, dirty: bool = False):
    if fc is None: return canvas.draw_idle()
    if dirty: fc.mark_dirty()
    if not fc.render_frame(): canvas.draw_idle()
def _set_3d_camera(ax, canvas, fc_or_win, elev, azim, lims=None):
    fc = getattr(fc_or_win, "fast_cache", fc_or_win)
    if fc is not None and hasattr(fc, "set_drag_fast_mode"):
        fc.set_drag_fast_mode(False)
    if lims is not None:
        ax.set(xlim=lims[0], ylim=lims[1], zlim=lims[2])
        ax.set_autoscale_on(False)
        aspect = (lims[0][1] - lims[0][0], lims[1][1] - lims[1][0], lims[2][1] - lims[2][0])
        try:
            ax.set_box_aspect(aspect, zoom=1.06)
        except TypeError:
            ax.set_box_aspect(aspect)
    try:
        ax.view_init(elev=elev, azim=azim, roll=0)
    except TypeError:
        ax.view_init(elev=elev, azim=azim)
    if hasattr(ax, "get_proj"):
        with suppress(Exception):
            ax.M = ax.get_proj()
    if fc is not None and hasattr(fc, "mark_dirty"):
        fc.mark_dirty()
        _render_3d_fc(fc, canvas, dirty=True)
    canvas.draw_idle()
def _add_3d_line_collection(ax, *, cmap=None, lw=2.5, alpha=0.9, visible=False):
    from mpl_toolkits.mplot3d.art3d import Line3DCollection
    col = Line3DCollection([], lw=lw, alpha=alpha, **({"cmap": cmap} if cmap is not None else {}))
    try: ax.add_collection3d(col, autolim=False)
    except TypeError: ax.add_collection3d(col)
    col.set_visible(visible)
    return col
def _update_3d_heatmap_collection(col, pts, rgba_or_fn, *, seg_buf_holder=None):
    if (n_seg := max(0, len(pts) - 1) if pts is not None else 0) <= 0:
        col.set_segments([])
        return col.set_visible(False)
    if seg_buf_holder is not None:
        if (sb := seg_buf_holder.get("segs_buf")) is None or len(sb) < n_seg: sb = seg_buf_holder["segs_buf"] = np.empty((max(160, n_seg), 2, 3), dtype=np.float64)
        segs = sb[:n_seg]
        segs[:, 0, :], segs[:, 1, :] = pts[:-1], pts[1:]
        if (rb := seg_buf_holder.get("rgba_buf")) is None or len(rb) < n_seg: rb = seg_buf_holder["rgba_buf"] = np.empty((max(160, n_seg), 4), dtype=np.float32)
        rgba = rgba_or_fn(rb[:n_seg]) if callable(rgba_or_fn) else rgba_or_fn
    else: segs, rgba = np.stack([pts[:-1], pts[1:]], axis=1), (rgba_or_fn(None) if callable(rgba_or_fn) else rgba_or_fn)
    col.set_segments(segs)
    col.set_color(rgba)
    col._proj_ver = getattr(col, "_proj_ver", 0) + 1
    col.set_visible(len(col._segments3d) > 0)
def _update_3d_speed_heatmap(col, pts, timestamps, compute_speed_fn, map_rgba_fn, *, vmax=None, seg_buf_holder=None, visible=True):
    if pts is None or len(pts) < 2 or len(speeds := compute_speed_fn(pts, timestamps=timestamps, dt_s=0.04)) == 0: return _update_3d_heatmap_collection(col, None, None)
    _update_3d_heatmap_collection(col, pts, lambda out_rb: map_rgba_fn(speeds, vmax_mm_s=vmax, out=out_rb), seg_buf_holder=seg_buf_holder)
    col.set_visible(bool(visible) and len(col._segments3d) > 0)
def _create_3d_shell(root, title, geom_args, *, n_top_rows=2, ax_title=None, single_row_split=False):
    from matplotlib.ticker import MaxNLocator
    win, ui = _make_toplevel_shell(root, title, *geom_args, bg="#f1f5f9")
    top_ctrl = win.top_ctrl = _pack_w(tk.Frame(win, bg="#f1f5f9"), fill="x", padx=8, pady=(6, 4))
    if single_row_split:
        r1, sep, r2 = tk.Frame(top_ctrl, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1, padx=8, pady=4), tk.Frame(top_ctrl, bg="#cbd5e1", width=1), tk.Frame(top_ctrl, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1, padx=8, pady=4)
        rows = [r1, r2]
        top_ctrl._reflow = lambda _e=None: (r1.grid(row=0, column=0, sticky="w", pady=0), sep.grid(row=0, column=1, sticky="ns", padx=6, pady=1), r2.grid(row=0, column=2, sticky="w", pady=0)) if (max(win.winfo_width(), geom_args[0]) >= r1.winfo_reqwidth() + r2.winfo_reqwidth() + 32) else (sep.grid_remove(), r1.grid(row=0, column=0, sticky="ew", pady=(0, 4)), r2.grid(row=1, column=0, sticky="ew", pady=0))
        top_ctrl._reflow()
        win.bind("<Configure>", lambda ev: top_ctrl._reflow() if ev.widget is win else None, add="+")
    else: rows = [_pack_w(tk.Frame(top_ctrl, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1, padx=8, pady=4), fill="x", pady=(0, 4) if idx < n_top_rows - 1 else 0) for idx in range(n_top_rows)]
    for idx, row in enumerate(rows): setattr(win, f"top_ctrl_row{idx + 1}", row)
    fig = Figure(figsize=(8.5, 5.0), dpi=100, facecolor="#ffffff")
    fig.subplots_adjust(left=0.0, right=1.0, bottom=0.04, top=0.92 if ax_title else 0.98)
    ax, (xlim, ylim, zlim) = fig.add_subplot(111, projection="3d"), _compute_robot_3d_bounds()
    if ax_title: ax.set_title(ax_title, fontsize=10, fontweight="bold", pad=2, color="#0f172a")
    ax.set(xlim=xlim, ylim=ylim, zlim=zlim, facecolor="#ffffff")
    for fn_lbl, lbl_t, pad_v in ((ax.set_xlabel, "X (mm)", 6), (ax.set_ylabel, "Y (mm)", 6), (ax.set_zlabel, "Z (mm)", 8)): fn_lbl(lbl_t, labelpad=pad_v)
    with suppress(Exception): ax.zaxis.set_major_locator(MaxNLocator(4))
    ax.set_autoscale_on(False)
    try: ax.set_box_aspect((xlim[1] - xlim[0], ylim[1] - ylim[0], zlim[1] - zlim[0]), zoom=1.06)
    except TypeError: ax.set_box_aspect((xlim[1] - xlim[0], ylim[1] - ylim[0], zlim[1] - zlim[0]))
    ax.view_init(elev=25, azim=-60)
    ax.grid(True, linestyle=":", alpha=0.55)
    return win, rows, fig, ax, (xlim, ylim, zlim), ui
def _attach_3d_drag_lod(win, ax, canvas, cids, get_fc, lod_state, closing_fn, *, get_max_pts, get_disp_pts, apply_cb, threshold, max_segments, restore_ms):
    _cancel = lambda: _cancel_after_keys(win, lod_state, "after_id", "stream_after_id")
    _get_state = lambda: {"active": bool(lod_state["active"]), "full_segments": max(0, int(get_max_pts()) - 1), "displayed_segments": max(0, int(get_disp_pts()) - 1), "threshold": threshold, "max_segments": max_segments, "restore_ms": restore_ms}
    def _set_active(active=True):
        _cancel()
        lod_state["active"] = bool(active)
        if (fc := get_fc()) is not None: fc.set_drag_fast_mode(lod_state["active"])
        apply_cb(lod_state["active"])
        if not closing_fn(): _render_3d_fc(fc, canvas, dirty=True)
        return _get_state()
    def _on_release(_evt):
        lod_state["down"] = False
        if lod_state["active"]:
            _cancel()
            with suppress(Exception):
                lod_state["after_id"] = win.after(restore_ms, lambda: _set_active(False))
                return
            _set_active(False)
    with suppress(Exception):
        cids.extend((canvas.mpl_connect("button_press_event", lambda evt: (lod_state.__setitem__("down", True), _cancel()) if (getattr(evt, "inaxes", ax) is ax or getattr(evt, "inaxes", None) is None) else None), canvas.mpl_connect("motion_notify_event", lambda _e: _set_active(True) if (lod_state["down"] and get_max_pts() > threshold and not lod_state["active"]) else None), canvas.mpl_connect("button_release_event", _on_release)))
    win.set_drag_lod_active, win.get_drag_lod_state = _set_active, _get_state
    return _cancel
def _bind_3d_close(win, state, cancel_lod, timer_keys, fig, ax, canvas, get_tb, cids, fast_cache, collections, lines, pre_close=None):
    orig_destroy = win.destroy
    def _on_close():
        if state["closing"]: return
        state["closing"] = True
        if callable(pre_close): pre_close()
        cancel_lod()
        _cancel_after_keys(win, state, *timer_keys)
        from .plot_data import _close_mpl_figure, _teardown_mpl_tk_widgets
        with suppress(Exception):
            if fast_cache is not None: fast_cache.close()
        with suppress(Exception):
            for col in collections: col.set_segments([])
            _clear_3d_lines(*lines, hide=False)
        _teardown_mpl_tk_widgets(canvas, get_tb() if callable(get_tb) else get_tb, cids, ax3d=ax)
        with suppress(Exception): ax.cla()
        _close_mpl_figure(fig)
        with suppress(Exception): orig_destroy()
        gc.collect(0)
    win.protocol("WM_DELETE_WINDOW", _on_close)
    win.destroy = _on_close
_HUD_STYLES = (("#f8fafc", "#0f172a", "#4b5563"), ("#0f172a", "#fef3c7", "#c2410c"), ("#ffffff", "#c2410c", "#dc2626"))
_JOINT_WARN_FG = ("#0f172a", "#c2410c", "#c2410c")
def _dh_geom_sig():
    from . import thong_so_robot as _tsr
    return (tuple(_tsr.A_MM), tuple(_tsr.D_MM))
def _eval_3d_safety_warnings(q_deg):
    if q_deg is None or len(q_deg) < 6: return 0, "", (0,) * 6
    from .thong_so_robot import Q_MAX_DO, Q_MIN_DO
    lvl, danger, warn, j_lvls = 0, [], [], [0] * 6
    for i in range(6):
        if math.isfinite(qv := float(q_deg[i])):
            if (m := min(qv - float(Q_MIN_DO[i]), float(Q_MAX_DO[i]) - qv)) < 3.0:
                j_lvls[i], lvl = 2, 2
                danger.append(f"K{i + 1}({m:.1f}°)")
            elif m < 10.0:
                j_lvls[i], lvl = 1, max(lvl, 1)
                warn.append(f"K{i + 1}({m:.1f}°)")
    _fmt_j = lambda lst: ", ".join(lst[:3]) + (",\n" + ", ".join(lst[3:]) if len(lst) > 3 else "")
    lines = ([f"NGUY HIỂM biên (<3°): {_fmt_j(danger)}"] if danger else []) + ([f"Cảnh báo cận biên (<10°): {_fmt_j(warn)}"] if warn else [])
    if math.isfinite(q5 := float(q_deg[4])) and abs(q5) < 8.0:
        lvl = max(lvl, 2 if abs(q5) < 3.0 else 1)
        lines.append(f"[!] Kỳ dị cổ tay |q5|={abs(q5):.1f}°")
    return lvl, "\n".join(lines), tuple(j_lvls)
def _make_3d_hud_artist(ax, *, visible: bool = False):
    return ax.text2D(0.98, 0.03, "", transform=ax.transAxes, ha="right", va="bottom", fontsize=9, family="Segoe UI", bbox=dict(boxstyle="round,pad=0.4", facecolor="#0f172a", edgecolor="#cbd5e1", alpha=0.88), color="#f8fafc", visible=visible, zorder=100)
def _attach_3d_export_controls(win, parent_frame, fig, csv_fn, png_default: str, *, side: str = "left"):
    ui, _ = _ensure_views_ui_theme(win)
    export_png = lambda path=None, dpi=300: _export_figure_png(win, fig, path, dpi=dpi, default_name=png_default)
    items = (("btn_export_csv", "Xuất CSV", csv_fn), ("btn_export_png", "PNG 300dpi", export_png)) if side == "right" else (("btn_export_png", "PNG 300dpi", export_png), ("btn_export_csv", "Xuất CSV", csv_fn))
    for attr_n, txt_b, cmd_b in items:
        setattr(win, attr_n, b := ui.make_btn(parent_frame, txt_b, cmd_b, role="neutral", compact=True))
        b.pack(side=side, fill="y", padx=(3, 0) if side == "right" else (0, 3))
    _bind_guarded_hotkeys(win, (("<Control-s>", export_png), ("<Control-S>", export_png), ("<Control-e>", csv_fn), ("<Control-E>", csv_fn)))
    win.export_png, win.export_csv = export_png, csv_fn
def _apply_safety_hud_style(hud_artist, lvl: int, text: str | None = None) -> None:
    if text is not None: hud_artist.set_text(text)
    fg_c, bg_c, edge_c = _HUD_STYLES[min(2, max(0, int(lvl)))]
    hud_artist.set_color(fg_c)
    if (bb := hud_artist.get_bbox_patch()) is not None: bb.set(facecolor=bg_c, edgecolor=edge_c)
def _init_3d_canvas_and_controls(win, fig, ax, parent_canvas, nav_parent, reset_cb, cids, *, side_pack=None):
    canvas = FigureCanvasTkAgg(fig, master=parent_canvas)
    canvas.get_tk_widget().pack(**({"side": side_pack} if side_pack else {}), fill="both", expand=True)
    with suppress(Exception): ax.mouse_init()
    attach_unified_view_controls(win, fig, ax, canvas, is_3d=True, reset_cb=reset_cb, parent_frame=nav_parent, cids_out=cids)
    return canvas
def _build_3d_telemetry_panel(main_frame, win, ui):
    dpi_scale = 1.0
    with suppress(Exception): dpi_scale = max(1.0, float(win.winfo_fpixels("1i")) / 96.0)
    scale_mul = max(1.0, dpi_scale - 0.10)
    card_w = int(round(276 * scale_mul))
    outer = _pack_w(tk.Frame(main_frame, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1, bd=0, width=card_w), side="right", fill="y", padx=(6, 8), pady=(0, 4))
    outer.pack_propagate(False)
    tk.Label(outer, text="Bảng góc khớp trực tiếp (°)", font=ui.FONT_UI_BOLD, bg="#f8fafc", fg="#0f172a", anchor="w", padx=10, pady=5).pack(side="top", fill="x")
    tk.Frame(outer, bg="#e2e8f0", height=1).pack(side="top", fill="x")
    table_frame = _pack_w(tk.Frame(outer, bg="#ffffff", padx=8, pady=8), side="top", fill="both", expand=True)
    table_frame.columnconfigure(0, weight=1)
    tbl_grid = tk.Frame(table_frame, bg="#cbd5e1", bd=0)
    tbl_grid.grid(row=0, column=0, sticky="ew")
    for ci, wt in ((0, 0), (1, 1), (2, 1)): tbl_grid.columnconfigure(ci, weight=wt, **({"uniform": "t3d"} if wt else {"minsize": 36}))
    for col_i, h in enumerate(("Khớp", "Tính toán", "Encoder")):
        tk.Label(tbl_grid, text=h, font=ui.FONT_UI_BOLD, bg="#e2e8f0", fg="#0f172a", anchor="center", padx=4, pady=4).grid(row=0, column=col_i, sticky="nsew", padx=(1 if col_i == 0 else 0, 1), pady=(1, 1))
    joint_labels, axis_name_labels = [], []
    for axis in range(6):
        r_bg = "#ffffff" if (axis % 2 == 0) else "#f8fafc"
        (ax_lbl := tk.Label(tbl_grid, text=f"θ{axis + 1}", width=3, bg=r_bg, fg="#0f172a", font=ui.FONT_UI_BOLD, anchor="center", padx=4, pady=3)).grid(row=axis + 1, column=0, sticky="nsew", padx=(1, 1), pady=(0, 1))
        axis_name_labels.append(ax_lbl)
        lb_c = tk.Label(tbl_grid, text="0.000°", bg=r_bg, fg="#0f172a", font=ui.FONT_UI, width=8, anchor="e", padx=6, pady=3)
        lb_c.grid(row=axis + 1, column=1, sticky="nsew", padx=(0, 1), pady=(0, 1))
        lb_s = tk.Label(tbl_grid, text="—", bg=r_bg, fg="#0f172a", font=ui.FONT_UI, width=8, anchor="e", padx=6, pady=3)
        lb_e = tk.Label(tbl_grid, text="0.000°", bg=r_bg, fg="#0f172a", font=ui.FONT_UI, width=8, anchor="e", padx=6, pady=3)
        lb_e.grid(row=axis + 1, column=2, sticky="nsew", padx=(0, 1), pady=(0, 1))
        joint_labels.append((lb_c, lb_s, lb_e))
    hud_card = tk.Frame(table_frame, bg="#f8fafc", highlightbackground="#cbd5e1", highlightthickness=1, bd=0)
    hud_card.grid(row=1, column=0, sticky="ew", padx=0, pady=(12, 2))
    hud_card.grid_columnconfigure(0, weight=1)
    tk.Label(hud_card, text="ĐỘ LỆCH EUCLID TCP (mm)", bg="#e2e8f0", fg="#0f172a", font=ui.FONT_UI_BOLD, anchor="w", padx=8, pady=4).grid(row=0, column=0, columnspan=2, sticky="ew")
    hud_val_vars, hud_warn_var = tuple(tk.StringVar(master=win, value="0.000") for _ in range(3)), tk.StringVar(master=win, value="")
    tk.Label(hud_card, text="Tính toán – Encoder", bg="#f8fafc", fg="#334155", font=ui.FONT_UI, anchor="w").grid(row=1, column=0, sticky="w", padx=(8, 4), pady=(6, 6))
    tk.Label(hud_card, textvariable=hud_val_vars[1], bg="#f8fafc", fg="#0f172a", font=ui.FONT_UI_BOLD, width=8, anchor="e").grid(row=1, column=1, sticky="e", padx=(4, 8), pady=(6, 6))
    for h_var_h in (hud_val_vars[0], hud_val_vars[2]): tk.Label(hud_card, textvariable=h_var_h, bg="#f8fafc", fg="#0f172a", font=ui.FONT_UI)
    return table_frame, joint_labels, axis_name_labels, hud_card, hud_val_vars, hud_warn_var, tk.Label(hud_card, textvariable=hud_warn_var, bg="#f8fafc", fg="#c2410c", font=ui.FONT_UI_BOLD, anchor="w", justify="left", wraplength=int(round(240 * scale_mul)))
def show_simulation(root, points, on_complete=None):
    from .dh_thuan import fk_all_joints_batch
    from .plot_data import DRAG_LOD_MAX_SEGMENTS, DRAG_LOD_POINT_THRESHOLD, DRAG_LOD_RESTORE_MS, compute_tcp_speed_profile, decimate_drag_lod_points, map_speeds_to_rgba_lut
    t, q, _ = _normalize_trajectory_points_for_3d(points, min_points=3)
    sample_indexes = np.unique(np.linspace(0, len(t) - 1, min(4000, len(t))).astype(int))
    def _compute_sim_geo():
        fk_res = fk_all_joints_batch(np.radians(q), return_transforms=True)
        af, at = fk_res if (isinstance(fk_res, tuple) and len(fk_res) == 2) else (fk_res[:, :, :3, 3], fk_res)
        tfs = af[sample_indexes, -1, :]
        tfw, tfl, tfm = _split_pen_write_lift_3d(tfs, return_mask=True)
        return {"dh_sig": _dh_geom_sig(), "frames": af, "T": at, "tcp": af[:, -1, :], "full": tfs, "write": tfw, "lift": tfl, "path_write": np.where(tfm[:, None], tfs, np.nan)}
    sim_geo = _compute_sim_geo()
    win, (top_ctrl_row1, top_ctrl_row2), fig, ax, lims, ui = _create_3d_shell(root, "MÔ PHỎNG / OFFLINE · Khung dây Robot 3D theo quỹ đạo kế hoạch", (1080, 680, 20, 20), n_top_rows=2, single_row_split=True)
    ref_path_line, = ax.plot(sim_geo["write"][:, 0], sim_geo["write"][:, 1], sim_geo["write"][:, 2], color="#64748b", lw=1.2, ls="--", label="Quỹ đạo TCP dự kiến")
    ref_lift_line, = ax.plot(sim_geo["lift"][:, 0], sim_geo["lift"][:, 1], sim_geo["lift"][:, 2], color="#94a3b8", lw=0.85, ls=":", alpha=0.45, label="_nolegend_")
    sim_speed_collection = _add_3d_line_collection(ax, lw=2.8, alpha=0.95, visible=False)
    _update_3d_speed_heatmap(sim_speed_collection, sim_geo["full"], t[sample_indexes], compute_tcp_speed_profile, map_speeds_to_rgba_lut, visible=False)
    robot_line, = ax.plot([], [], [], "o-", color="#0284c7", lw=3, label="Robot mô phỏng")
    trail_line, = ax.plot([], [], [], "-", color="#c2410c", lw=2, label="Đường TCP đã mô phỏng")
    tcp_marker, = ax.plot([], [], [], "o", color="#dc2626", markersize=6)
    tcp_triad, sim_hud = _make_tcp_triad_lines(ax, ("#dc2626", "#15803d", "#0284c7"), visible=True), _make_3d_hud_artist(ax, visible=False)
    show_ori_sim_var, show_speed_sim_var = tk.BooleanVar(master=win, value=True), tk.BooleanVar(master=win, value=False)
    ax.legend(loc="upper left", bbox_to_anchor=(0.01, 0.985), bbox_transform=fig.transFigure, fontsize=9, framealpha=0.92, facecolor="#ffffff", edgecolor="#cbd5e1")
    _cids_sim, fast_cache = [], None
    _reset_sim_view = lambda: _set_3d_camera(ax, canvas, fast_cache, 25, -60, lims)
    bottom_bar = win.bottom_bar = _pack_w(tk.Frame(win, bg="#f8fafc"), side="bottom", fill="x")
    _pack_w(tk.Frame(bottom_bar, height=1, bg="#e2e8f0"), fill="x")
    ctrl_row = _pack_w(tk.Frame(bottom_bar, bg="#f8fafc"), fill="x", padx=10, pady=(5, 2))
    slider_value, sim_time_var = tk.DoubleVar(master=win, value=0), tk.StringVar(master=win, value=f"t=0.00/{t[-1]:.2f} s")
    button = win.btn_play_sim = _pack_w(ui.make_btn(ctrl_row, "Phát mô phỏng", None, role="slate"), side="left", padx=(0, 8))
    slider = _pack_w(ttk.Scale(ctrl_row, from_=0, to=len(t) - 1, variable=slider_value, style="ISA.Horizontal.TScale"), side="left", fill="x", expand=True, padx=(0, 8))
    _pack_w(tk.Label(ctrl_row, textvariable=sim_time_var, bg="#f8fafc", fg="#0f172a", font=ui.FONT_UI_BOLD, anchor="e"), side="right")
    info_row = _pack_w(tk.Frame(bottom_bar, bg="#f8fafc"), fill="x", padx=10, pady=(0, 4))
    sim_hud_var = tk.StringVar(master=win, value="An toàn khớp & cổ tay: Bình thường")
    sim_hud_bar = _pack_w(tk.Label(info_row, textvariable=sim_hud_var, bg="#f8fafc", fg="#0f172a", font=ui.FONT_UI, anchor="w"), side="left")
    status = _pack_w(tk.Label(info_row, text="MÔ PHỎNG NGOẠI TUYẾN · chưa gửi lệnh tới STM32", bg="#f8fafc", fg="#4b5563", font=ui.FONT_UI, anchor="e"), side="right", padx=(10, 0))
    canvas = _init_3d_canvas_and_controls(win, fig, ax, win, top_ctrl_row1, _reset_sim_view, _cids_sim)
    fast_cache = FastBlitAxisCache(ax, canvas, [ref_path_line, ref_lift_line, sim_speed_collection, robot_line, trail_line, tcp_marker, *tcp_triad, sim_hud])
    state, sim_hud_state = {"playing": False, "started": 0.0, "offset": 0.0, "tick_id": None, "closing": False}, {"level": 0, "text": "", "joint_levels": (0,) * 6}
    scrubber, _sim_tri_buf = FastCursorScrubber(tcp_marker, trail_line, sample_indexes, sim_geo["path_write"]), np.empty((3, 3, 2), dtype=np.float64)
    def _sync_sim_ref_lines(active_lod=False):
        if active_lod:
            _set_line_3d(ref_path_line, decimate_drag_lod_points(sim_geo["full"], active_drag=True))
            ref_lift_line.set_visible(False)
        else:
            _set_line_3d(ref_path_line, sim_geo["write"])
            _set_line_3d(ref_lift_line, sim_geo["lift"], vis=True)
    def draw(*_):
        if state["closing"]: return
        if _dh_geom_sig() != sim_geo["dh_sig"]:
            sim_geo.update(_compute_sim_geo())
            scrubber.path_points, scrubber.last_reached_count = sim_geo["path_write"], -1
            _sync_sim_ref_lines(False)
            _update_3d_speed_heatmap(sim_speed_collection, sim_geo["full"], t[sample_indexes], compute_tcp_speed_profile, map_speeds_to_rgba_lut, visible=bool(show_speed_sim_var.get()))
            fast_cache.mark_dirty()
        index = min(len(t) - 1, max(0, round(slider_value.get())))
        frames = sim_geo["frames"][index]
        _set_line_3d(robot_line, frames)
        scrubber.scrub_to(index, frames[-1])
        _set_tcp_triad(tcp_triad, frames[-1], sim_geo["T"][index, -1, :3, :3], 80.0, _sim_tri_buf) if show_ori_sim_var.get() else _clear_3d_lines(*tcp_triad)
        lvl_s, warn_s, j_lvls_s = _eval_3d_safety_warnings(q[index])
        sim_hud_state.update(level=lvl_s, text=warn_s, joint_levels=j_lvls_s)
        _apply_safety_hud_style(sim_hud, lvl_s, warn_s)
        sim_hud_var.set(warn_s.replace("\n", "  |  ") if warn_s else "An toàn khớp & cổ tay: Bình thường")
        sim_hud_bar.configure(fg=_JOINT_WARN_FG[min(2, max(0, lvl_s))] if warn_s else "#0f172a")
        sim_time_var.set(f"t={t[index]:.2f}/{t[-1]:.2f} s")
        _render_3d_fc(fast_cache, canvas)
    _export_sim_csv = lambda path=None: _export_table_csv(win, ("t_s", "x_mm", "y_mm", "z_mm", "q1_deg", "q2_deg", "q3_deg", "q4_deg", "q5_deg", "q6_deg"), ((float(t[i]), float(sim_geo["tcp"][i, 0]), float(sim_geo["tcp"][i, 1]), float(sim_geo["tcp"][i, 2]), *(float(q[i, j]) for j in range(6))) for i in range(len(t))), path, default_name="mo_phong_3d.csv")
    ui.make_toggle_btn(top_ctrl_row2, "Hướng TCP (RPY)", show_ori_sim_var, command=draw, compact=True).pack(side="left", padx=(0, 3))
    ui.make_toggle_btn(top_ctrl_row2, "Bản đồ nhiệt ||V_tcp||", show_speed_sim_var, command=lambda: (sim_speed_collection.set_visible(bool(show_speed_sim_var.get())), fast_cache.mark_dirty(), draw()), compact=True).pack(side="left", padx=3)
    _attach_3d_export_controls(win, top_ctrl_row2, fig, _export_sim_csv, "mo_phong_3d_300dpi.png")
    win.top_ctrl._reflow()
    _cancel_sim_lod = _attach_3d_drag_lod(win, ax, canvas, _cids_sim, lambda: fast_cache, {"active": False, "down": False, "after_id": None}, lambda: state["closing"], get_max_pts=lambda: len(sim_geo["full"]), get_disp_pts=lambda: len(v3d[0]) if ((v3d := getattr(ref_path_line, "_verts3d", None)) is not None and len(v3d) > 0) else len(sim_geo["full"]), apply_cb=_sync_sim_ref_lines, threshold=DRAG_LOD_POINT_THRESHOLD, max_segments=DRAG_LOD_MAX_SEGMENTS, restore_ms=DRAG_LOD_RESTORE_MS)
    slider.configure(command=draw)
    def tick():
        state["tick_id"] = None
        if not state["playing"] or state["closing"] or not _tk_alive(win): return
        if (elapsed := state["offset"] + time.monotonic() - state["started"]) >= t[-1]:
            slider_value.set(len(t) - 1)
            draw()
            state["playing"] = False
            button.configure(text="Phát lại mô phỏng")
            if on_complete is not None: on_complete()
            return
        slider_value.set(int(np.searchsorted(t, elapsed, side="right") - 1))
        draw()
        if state["playing"] and not state["closing"] and _tk_alive(win):
            with suppress(Exception): state["tick_id"] = win.after(16, tick)
    def toggle_play():
        _cancel_after_keys(win, state, "tick_id")
        if state["playing"]:
            state["offset"] += time.monotonic() - state["started"]
            state["playing"] = False
            return button.configure(text="Tiếp tục mô phỏng")
        idx = round(slider_value.get())
        state["offset"] = 0.0 if idx >= len(t) - 1 else float(t[idx])
        if idx >= len(t) - 1: slider_value.set(0)
        state["started"], state["playing"] = time.monotonic(), True
        button.configure(text="Tạm dừng")
        tick()
    button.configure(command=toggle_play)
    _bind_guarded_hotkeys(win, (("<space>", toggle_play),))
    draw()
    _bind_3d_close(win, state, _cancel_sim_lod, ("tick_id",), fig, ax, canvas, None, _cids_sim, fast_cache, (sim_speed_collection,), (), pre_close=lambda: (state.__setitem__("playing", False), sim_geo.clear()))
    return _set_win_attrs(win, reset_view=_reset_sim_view, ax=ax, fig=fig, canvas=canvas, fast_cache=fast_cache, speed_heatmap_collection=sim_speed_collection, hud_artist=sim_hud, hud_banner=sim_hud_bar, get_safety_hud_state=lambda: dict(sim_hud_state), draw_frame=draw)
def _traj_raw_sig_for_3d(raw_pts, dh_sig):
    if raw_pts is None:
        return None
    src = raw_pts
    if isinstance(raw_pts, dict):
        src = next((raw_pts[k] for k in ("csv_points", "points", "input_P", "P", "poses") if raw_pts.get(k) is not None), None)
        if src is None:
            return None
    if hasattr(src, "data") and isinstance(src.data, np.ndarray):
        src = src.data
    try:
        n = len(src)
    except TypeError:
        return None
    if n < 2:
        return None
    with suppress(Exception):
        p0 = tuple(round(float(x), 4) for x in src[0][:7])
        p1 = tuple(round(float(x), 4) for x in src[-1][:7])
        return (id(raw_pts), n, p0, p1, dh_sig)
    return (id(raw_pts), n, dh_sig)
def _is_live_robot_moving_3d(motion_mode):
    if motion_mode is None:
        return False
    if isinstance(motion_mode, dict):
        if motion_mode.get("moving") or motion_mode.get("running"):
            return True
        motion_mode = motion_mode.get("mode") or motion_mode.get("motion_mode") or ""
    s = str(motion_mode).strip().lower()
    return bool(s) and s not in ("idle", "none", "offline", "preview", "sim")
def show_3d_robot(root, get_telemetry_cb=None, title="Mô phỏng 3D Cánh tay Robot", get_trajectory_cb=None):
    from .dh_thuan import fk_all, fk_all_joints_batch, fk_tcp_batch, jacobian_batch
    from .plot_data import DRAG_LOD_MAX_SEGMENTS, DRAG_LOD_POINT_THRESHOLD, DRAG_LOD_RESTORE_MS, _decimate_trail_with_timestamps, _ensure_geom_wire_constants, compute_tcp_speed_profile, compute_trajectory_curvature, decimate_drag_lod_points, decimate_peaks, format_motion_mode_badge, get_cached_workspace_wireframe, map_speeds_to_rgba_lut
    import matplotlib.colors as mcolors
    win, top_rows, fig, ax, lims, ui = _create_3d_shell(root, title, (1160, 680, 20, 16), n_top_rows=2, ax_title="Mô hình 3D Cánh tay Robot & Quỹ đạo TCP")
    vars_map, toggle_btns = {}, {}
    _3d_short = {"Vector vận tốc TCP": "Vận tốc TCP", "Độ cong (Heatmap)": "Độ cong", "Tốc độ TCP (Heatmap)": "Tốc độ TCP", "Bảng sai lệch (HUD)": "Bảng HUD", "Tam diện TCP": "Tam diện"}
    for row_i, key, label, default_val in _3D_CHK_SPECS:
        if key == "stm":
            vars_map["stm"] = tk.BooleanVar(master=win, value=False)
            continue
        tgt_r = top_rows[0] if row_i == 0 else top_rows[1]
        var_k = vars_map.setdefault(key, tk.BooleanVar(master=win, value=default_val))
        btn_k = ui.make_toggle_btn(tgt_r, _3d_short.get(label, label), var_k, command=lambda k=key: on_toggle_display(k), compact=True)
        btn_k.pack(side="left", fill="y", padx=(0, 3))
        toggle_btns[key] = btn_k
    show_vel_gradient, robot3d_mode_badge_var = tk.BooleanVar(master=win, value=True), tk.StringVar(master=win, value="")
    tk.Label(top_rows[1], textvariable=robot3d_mode_badge_var, bg="#f1f5f9", fg="#0f172a", font=ui.FONT_UI_BOLD, highlightthickness=1, highlightbackground="#cbd5e1", padx=8, pady=2).pack(side="right", fill="y", padx=(6, 0))
    tk.Frame(top_rows[0], bg="#cbd5e1", width=1, bd=0).pack(side="left", fill="y", padx=6, pady=2)
    tk.Label(top_rows[0], text="Góc nhìn:", bg="#ffffff", fg="#334155", font=ui.FONT_UI_BOLD).pack(side="left", padx=(0, 4))
    def set_preset_view(elev, azim):
        _set_3d_camera(ax, canvas, win, elev, azim)
    def reset_view():
        _cancel_after_keys(win, _win_lod_state, "after_id", "stream_after_id")
        was_lod = bool(_win_lod_state["active"])
        _win_lod_state["active"] = False
        _win_lod_state["down"] = False
        if was_lod:
            _apply_win_lod(False)
        _set_3d_camera(ax, canvas, win, 25, -60, _compute_robot_3d_bounds())
    for btn_txt, ev, az in _3D_PRESET_VIEWS: ui.make_btn(top_rows[0], btn_txt, lambda e=ev, a=az: set_preset_view(e, a), role="neutral", compact=True).pack(side="left", fill="y", padx=(0, 2))
    def on_clear_trails():
        nonlocal _last_hud_key_win
        for tag in _MODEL_TAGS: _saved_trails[tag], _trail_timestamps[tag] = [], []
        for d_c in (_last_trail_ingest_sig_w, _last_trail_draw_sig_w, _overlay_cache, _pen_plane_cache): d_c.clear()
        _hm_cache_state["speed_sig"] = _hm_cache_state["curv_sig"] = None
        _sim_scrubber.last_reached_count = -1
        _clear_3d_lines(*trail_arts.values(), *trail_lift_arts.values(), *ghost_arts.values(), *vel_arts.values(), ellipsoid_artist, sim_trail_line, hide=False)
        for col in (curvature_collection, speed_heatmap_collection): _update_3d_heatmap_collection(col, None, None)
        if (fc := getattr(win, "fast_cache", None)) is not None: fc.mark_dirty()
        if not vars_map["error_hud"].get():
            hud_artist.set_text("")
            hud_card.grid_remove()
        _last_hud_key_win = None
        _render_3d_fc(_live_3d_blit, canvas, dirty=True)
        canvas.draw_idle()
    tk.Frame(top_rows[0], bg="#cbd5e1", width=1, bd=0).pack(side="left", fill="y", padx=6, pady=2)
    ui.make_btn(top_rows[0], "Xóa vết TCP", on_clear_trails, role="neutral", compact=True).pack(side="left", fill="y", padx=(0, 2))
    (main_frame := tk.Frame(win, bg="#f1f5f9")).pack(fill="both", expand=True)
    robot_arts, trail_arts, trail_lift_arts, ghost_arts, vel_arts = {}, {}, {}, {}, {}
    for tag, lbl, col, r_lw, t_ls, t_lw, l_alpha, g_col, v_col, v_lw in _MODEL_SPECS:
        robot_arts[tag], = ax.plot([], [], [], "o-", lw=r_lw, color=col, label=f"Robot {lbl}")
        trail_arts[tag], = ax.plot([], [], [], t_ls, lw=t_lw, color=col, label=f"TCP {lbl}")
        trail_lift_arts[tag], = ax.plot([], [], [], ":", lw=0.9, color=col, alpha=l_alpha, label="_nolegend_")
        ghost_arts[tag] = ax.plot([], [], [], "-", lw=3.5, color=g_col, alpha=0.35, visible=False, label=f"Ghost {lbl}")[0]
        vel_arts[tag] = ax.plot([], [], [], "-", lw=v_lw, color=v_col, visible=False, label=f"Vận tốc TCP {lbl}")[0]
    sim_ref_path_line, = ax.plot([], [], [], color="#64748b", lw=1.2, ls="--", visible=False, label="Quỹ đạo dự kiến")
    sim_ref_lift_line, = ax.plot([], [], [], color="#94a3b8", lw=0.85, ls=":", alpha=0.45, visible=False, label="_nolegend_")
    sim_trail_line, = ax.plot([], [], [], "-", color="#0284c7", lw=2.2, visible=False, label="TCP mô phỏng")
    sim_tcp_marker, = ax.plot([], [], [], "o", color="#dc2626", markersize=6, visible=False, label="_nolegend_")
    _sim_scrubber = FastCursorScrubber(sim_tcp_marker, sim_trail_line)
    ellipsoid_artist = ax.plot([], [], [], ":", color="#a855f7", lw=1.2, alpha=0.7, visible=False, label="Elip Linh Hoạt")[0]
    curv_cmap, vel_cmap, speed_heatmap_cmap = (mcolors.LinearSegmentedColormap.from_list(n, c) for n, c in (("curv_rgb", ["#22c55e", "#eab308", "#ef4444"]), ("vel_grad", ["#06b6d4", "#eab308", "#e11d48"]), ("tcp_speed_heatmap_win", ["#0284c7", "#10b981", "#f59e0b", "#ef4444"])))
    curvature_collection = _add_3d_line_collection(ax, cmap=curv_cmap, lw=2.5, alpha=0.9, visible=False)
    speed_heatmap_collection = _add_3d_line_collection(ax, cmap=speed_heatmap_cmap, lw=2.8, alpha=0.95, visible=False)
    envelope_artist, = ax.plot([], [], [], ":", lw=1.2, color="#64748b", alpha=0.7, label="Vùng bao không gian")
    tcp_frame_arts, hud_artist = _make_tcp_triad_lines(ax, visible=False), _make_3d_hud_artist(ax, visible=False)
    ax.legend(handles=[a for t in ("calc", "enc") for a in (robot_arts[t], trail_arts[t])], loc="upper left", bbox_to_anchor=(0.01, 0.975), bbox_transform=fig.transFigure, fontsize=9, framealpha=0.92, facecolor="#ffffff", edgecolor="#cbd5e1")
    table_frame, joint_labels, axis_name_labels, hud_card, hud_val_vars, hud_warn_var, hud_warn_lbl = _build_3d_telemetry_panel(main_frame, win, ui)
    win.toolbar, _cb_cids = None, []
    (nav_ctrl := tk.Frame(win, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1, padx=8, pady=4)).pack(fill="x", padx=8, pady=(0, 4), before=main_frame)
    tk.Label(win, text="Đồ họa 3D Robot 6-DOF  |  2 Mô hình: Tính toán · Encoder", bg="#f1f5f9", fg="#4b5563", font=ui.FONT_UI, anchor="w").pack(side="bottom", fill="x", padx=10, pady=(2, 4), before=main_frame)
    sim_bar = tk.Frame(win, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1, padx=8, pady=3)
    sim_bar.pack(side="bottom", fill="x", padx=8, pady=(0, 2), before=main_frame)
    tk.Label(sim_bar, text="Mô phỏng:", bg="#ffffff", fg="#334155", font=ui.FONT_UI_BOLD).pack(side="left", padx=(0, 6))
    _sim_speeds = ((0.5, "0.5x"), (1.0, "1x"), (2.0, "2x"), (4.0, "4x"))
    sim_slider_var = tk.DoubleVar(master=win, value=0.0)
    sim_time_var = tk.StringVar(master=win, value="Chưa có quỹ đạo — bấm TÍNH để mô phỏng")
    btn_sim_play = ui.make_btn(sim_bar, "▶ Phát", None, role="primary", compact=True, width=9)
    btn_sim_play.pack(side="left", padx=(0, 3))
    btn_sim_reset = ui.make_btn(sim_bar, "↻ Về đầu", None, role="neutral", compact=True)
    btn_sim_reset.pack(side="left", padx=(0, 3))
    btn_sim_speed = ui.make_btn(sim_bar, "1x", None, role="neutral", compact=True, width=5)
    btn_sim_speed.pack(side="left", padx=(0, 6))
    sim_slider = ttk.Scale(sim_bar, from_=0.0, to=1.0, variable=sim_slider_var, style="ISA.Horizontal.TScale")
    sim_slider.pack(side="left", fill="x", expand=True, padx=(0, 8))
    lbl_sim_time = tk.Label(sim_bar, textvariable=sim_time_var, bg="#ffffff", fg="#0f172a", font=ui.FONT_UI_BOLD, anchor="e")
    lbl_sim_time.pack(side="left", padx=(0, 6))
    btn_sim_live = ui.make_btn(sim_bar, "Trực tiếp", None, role="neutral", compact=True)
    btn_sim_live.pack(side="right")
    plot_card = _pack_w(tk.Frame(main_frame, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1, bd=0), side="left", fill="both", expand=True, padx=(8, 0), pady=(0, 4))
    canvas = _init_3d_canvas_and_controls(win, fig, ax, plot_card, nav_ctrl, reset_view, _cb_cids)
    _last_angles, _saved_trails, _trail_timestamps = {t: None for t in _MODEL_TAGS}, {t: np.empty((0, 3), dtype=np.float64) for t in _MODEL_TAGS}, {t: np.empty(0, dtype=np.float64) for t in _MODEL_TAGS}
    _live_calc_backup = [None]
    _last_live_badge = [""]
    _last_trail_ingest_sig_w, _last_trail_draw_sig_w, _cached_tcp_views, _overlay_cache, _pen_plane_cache = {}, {}, {}, {}, {}
    _hm_cache_state = {"speed_sig": None, "curv_sig": None, "segs_buf": None, "rgba_buf": None}
    _last_label_texts, _last_hud_key_win = [["—"] * 3 for _ in range(6)], None
    _last_col_fg = [None, None, None]
    _last_legend_sig = [None]
    _last_axis_fg, _safety_hud_state = ["#0f172a"] * 6, {"level": 0, "text": "", "joint_levels": (0,) * 6}
    _win_state = {"closing": False, "poll_id": None, "sim_tick_id": None, "last_telemetry_sig": None, "last_draw_ms": 16.0}
    _win_lod_state = {"active": False, "down": False, "after_id": None, "stream_after_id": None, "last_call_t": 0.0, "dt_call": 1.0}
    sim_state = {"active": False, "playing": False, "idx": 0, "offset": 0.0, "started": 0.0, "speed_i": 1, "speed": 1.0, "updating_slider": False}
    sim_cache = {"sig": None, "t": None, "q": None, "frames": None, "tcp": None, "sample_indexes": None, "full": None, "write": None, "lift": None, "path_write": None, "ref_sig": None}
    def _set_sim_controls_enabled(has_traj: bool):
        st_tr = "normal" if has_traj else "disabled"
        for w_s in (btn_sim_play, btn_sim_reset, btn_sim_speed, sim_slider):
            with suppress(Exception):
                w_s.configure(state=st_tr)
        with suppress(Exception):
            btn_sim_live.configure(state="normal" if (has_traj and sim_state["active"]) else "disabled")
        with suppress(Exception):
            lbl_sim_time.configure(fg="#0f172a" if has_traj else "#64748b")
    def _stop_sim_playback(*, keep_active: bool = True):
        _cancel_after_keys(win, _win_state, "sim_tick_id")
        sim_state["playing"] = False
        if not keep_active:
            sim_state["active"] = False
        with suppress(Exception):
            btn_sim_play.configure(text="▶ Phát")
        _set_sim_controls_enabled(sim_cache["t"] is not None)
    def _sync_3d_legend():
        calc_on = bool(vars_map["calc"].get())
        enc_on = bool(vars_map["enc"].get())
        tcp_on = bool(vars_map["tcp"].get())
        sim_on = bool(sim_state["active"] and sim_cache["t"] is not None)
        sig_leg = (calc_on, enc_on, tcp_on, sim_on)
        if _last_legend_sig[0] == sig_leg:
            return False
        _last_legend_sig[0] = sig_leg
        handles = []
        if calc_on:
            handles.append(robot_arts["calc"])
            if tcp_on:
                handles.extend((sim_trail_line, sim_ref_path_line) if sim_on else (trail_arts["calc"],))
        if enc_on:
            handles.append(robot_arts["enc"])
            if tcp_on:
                handles.append(trail_arts["enc"])
        want_vis = True
        if (lv := getattr(win, "legend_var", None)) is not None:
            with suppress(Exception):
                want_vis = bool(lv.get())
        old_leg = ax.get_legend()
        if not handles:
            if old_leg is not None:
                with suppress(Exception):
                    old_leg.remove()
            return True
        leg = ax.legend(handles=handles, loc="upper left", bbox_to_anchor=(0.01, 0.975), bbox_transform=fig.transFigure, fontsize=9, framealpha=0.92, facecolor="#ffffff", edgecolor="#cbd5e1")
        leg.set_visible(want_vis)
        return True
    def _sync_joint_column_colors():
        col_flags = (bool(vars_map["calc"].get()), bool(vars_map["stm"].get()), bool(vars_map["enc"].get()))
        for ci, enabled in enumerate(col_flags):
            fg_c = "#0f172a" if enabled else "#cbd5e1"
            if _last_col_fg[ci] != fg_c:
                _last_col_fg[ci] = fg_c
                for axis in range(6):
                    with suppress(Exception):
                        joint_labels[axis][ci].configure(fg=fg_c)
    def _refresh_sim_trajectory(force: bool = False):
        if not callable(get_trajectory_cb):
            if sim_cache["t"] is not None or force:
                sim_cache.update(sig=None, t=None, q=None, frames=None, tcp=None, sample_indexes=None, full=None, write=None, lift=None, path_write=None, ref_sig=None)
                _stop_sim_playback(keep_active=False)
                sim_time_var.set("Chưa có quỹ đạo — bấm TÍNH để mô phỏng")
            return False
        raw_pts = None
        with suppress(Exception):
            raw_pts = get_trajectory_cb()
        dh_sig = _dh_geom_sig()
        new_sig = _traj_raw_sig_for_3d(raw_pts, dh_sig)
        if (not force) and new_sig == sim_cache["sig"]:
            return sim_cache["t"] is not None
        if new_sig is None:
            sim_cache.update(sig=None, t=None, q=None, frames=None, tcp=None, sample_indexes=None, full=None, write=None, lift=None, path_write=None, ref_sig=None)
            _stop_sim_playback(keep_active=False)
            sim_time_var.set("Chưa có quỹ đạo — bấm TÍNH để mô phỏng")
            return False
        try:
            t_sim, q_sim, _ = _normalize_trajectory_points_for_3d(raw_pts, min_points=2)
            frames_sim = fk_all_joints_batch(np.radians(q_sim))
            tcp_sim = frames_sim[:, -1, :]
            s_idx = np.unique(np.linspace(0, len(t_sim) - 1, min(4000, len(t_sim))).astype(int))
            tfs = tcp_sim[s_idx]
            tfw, tfl, tfm = _split_pen_write_lift_3d(tfs, return_mask=True)
            path_write = np.where(tfm[:, None], tfs, np.nan)
        except Exception:
            sim_cache.update(sig=new_sig, t=None, q=None, frames=None, tcp=None, sample_indexes=None, full=None, write=None, lift=None, path_write=None, ref_sig=None)
            _stop_sim_playback(keep_active=False)
            sim_time_var.set("Chưa có quỹ đạo — bấm TÍNH để mô phỏng")
            return False
        sim_cache.update(sig=new_sig, t=t_sim, q=q_sim, frames=frames_sim, tcp=tcp_sim, sample_indexes=s_idx, full=tfs, write=tfw, lift=tfl, path_write=path_write, ref_sig=None)
        _sim_scrubber.sample_indexes, _sim_scrubber.path_points, _sim_scrubber.last_reached_count = s_idx, path_write, -1
        _stop_sim_playback(keep_active=sim_state["active"])
        sim_state["idx"] = min(max(0, int(sim_state["idx"])), len(t_sim) - 1) if sim_state["active"] else 0
        t_tot = float(t_sim[-1] - t_sim[0])
        t_cur = float(t_sim[sim_state["idx"]] - t_sim[0])
        sim_state["offset"] = t_cur
        sim_state["updating_slider"] = True
        try:
            sim_slider.configure(from_=0.0, to=float(max(1, len(t_sim) - 1)))
            sim_slider_var.set(float(sim_state["idx"]))
        finally:
            sim_state["updating_slider"] = False
        sim_time_var.set(f"t = {t_cur:.2f} / {t_tot:.2f} s")
        _set_sim_controls_enabled(True)
        return True
    def _draw_sim_artists():
        if not (sim_state["active"] and sim_cache["t"] is not None):
            sim_cache["ref_sig"] = None
            _sim_scrubber.last_reached_count = -1
            _clear_3d_lines(sim_ref_path_line, sim_ref_lift_line, sim_trail_line, sim_tcp_marker, hide=True)
            return
        calc_on, tcp_on = bool(vars_map["calc"].get()), bool(vars_map["tcp"].get())
        idx = max(0, min(len(sim_cache["t"]) - 1, int(sim_state["idx"])))
        pos_tcp = sim_cache["tcp"][idx]
        if calc_on and tcp_on:
            lod_w = bool(_win_lod_state["active"])
            ref_sig = (sim_cache["sig"], lod_w)
            if sim_cache["ref_sig"] != ref_sig:
                sim_cache["ref_sig"] = ref_sig
                if lod_w:
                    _set_line_3d(sim_ref_path_line, decimate_drag_lod_points(sim_cache["full"], active_drag=True), vis=True)
                    _clear_3d_lines(sim_ref_lift_line, hide=True)
                else:
                    _set_line_3d(sim_ref_path_line, sim_cache["write"], vis=True)
                    _set_line_3d(sim_ref_lift_line, sim_cache["lift"], vis=True)
            else:
                sim_ref_path_line.set_visible(True)
                sim_ref_lift_line.set_visible((not lod_w) and len(sim_cache["lift"]) > 0)
        else:
            sim_cache["ref_sig"] = None
            _clear_3d_lines(sim_ref_path_line, sim_ref_lift_line, hide=True)
        if calc_on:
            sim_tcp_marker.set_visible(True)
            _sim_scrubber.update_point_fast(pos_tcp[0], pos_tcp[1], pos_tcp[2])
            if tcp_on:
                sim_trail_line.set_visible(True)
                _sim_scrubber.scrub_to(idx, pos_tcp)
            else:
                _sim_scrubber.last_reached_count = -1
                _clear_3d_lines(sim_trail_line, hide=True)
        else:
            _sim_scrubber.last_reached_count = -1
            _clear_3d_lines(sim_trail_line, sim_tcp_marker, hide=True)
    def sim_scrub_to(index_or_frac, *, is_fraction: bool = False):
        if not _refresh_sim_trajectory():
            return False
        t_arr = sim_cache["t"]
        n = len(t_arr)
        idx = int(round(max(0.0, min(1.0, float(index_or_frac))) * (n - 1))) if is_fraction else max(0, min(n - 1, int(round(float(index_or_frac)))))
        was_active = bool(sim_state["active"])
        if not was_active and _last_angles.get("calc") is not None:
            _live_calc_backup[0] = _last_angles["calc"]
        sim_state["active"] = True
        sim_state["idx"] = idx
        t_rel = float(t_arr[idx] - t_arr[0])
        t_tot = float(t_arr[-1] - t_arr[0])
        sim_state["offset"] = t_rel
        sim_state["updating_slider"] = True
        try:
            sim_slider_var.set(float(idx))
        finally:
            sim_state["updating_slider"] = False
        sim_time_var.set(f"t = {t_rel:.2f} / {t_tot:.2f} s")
        _set_sim_controls_enabled(True)
        robot3d_mode_badge_var.set("MÔ PHỎNG XEM TRƯỚC")
        if len(_saved_trails.get("calc", ())) == 0 and sim_cache["tcp"] is not None:
            _saved_trails["calc"] = sim_cache["tcp"]
            _trail_timestamps["calc"] = t_arr
        update_view(q_calc=sim_cache["q"][idx], force_dirty=(not was_active))
        return True
    def _on_sim_slider_move(val):
        if sim_state["updating_slider"] or _win_state["closing"]:
            return
        if sim_state["playing"]:
            _stop_sim_playback(keep_active=True)
        sim_scrub_to(float(val))
    def sim_reset():
        _stop_sim_playback(keep_active=True)
        if not _refresh_sim_trajectory():
            return False
        _sim_scrubber.last_reached_count = -1
        _clear_3d_lines(sim_trail_line, hide=False)
        return sim_scrub_to(0)
    def _sim_tick():
        _win_state["sim_tick_id"] = None
        if not sim_state["playing"] or _win_state["closing"] or not _tk_alive(win) or sim_cache["t"] is None:
            return
        t_arr = sim_cache["t"]
        t0 = float(t_arr[0])
        t_tot = float(t_arr[-1] - t0)
        elapsed = sim_state["offset"] + (time.monotonic() - sim_state["started"]) * float(sim_state["speed"])
        if elapsed >= t_tot:
            sim_scrub_to(len(t_arr) - 1)
            _stop_sim_playback(keep_active=True)
            return
        idx = int(np.searchsorted(t_arr - t0, elapsed, side="right") - 1)
        sim_scrub_to(max(0, min(len(t_arr) - 1, idx)))
        if sim_state["playing"] and not _win_state["closing"] and _tk_alive(win):
            with suppress(Exception):
                _win_state["sim_tick_id"] = win.after(16, _sim_tick)
    def _toggle_sim_play():
        if not _refresh_sim_trajectory():
            return
        if sim_state["playing"]:
            if sim_cache["t"] is not None:
                sim_state["offset"] = float(sim_cache["t"][sim_state["idx"]] - sim_cache["t"][0])
            _stop_sim_playback(keep_active=True)
            return
        t_arr = sim_cache["t"]
        if sim_state["idx"] >= len(t_arr) - 1:
            sim_state["idx"] = 0
            sim_state["offset"] = 0.0
            _sim_scrubber.last_reached_count = -1
        else:
            sim_state["offset"] = float(t_arr[sim_state["idx"]] - t_arr[0])
        if not sim_state["active"] and _last_angles.get("calc") is not None:
            _live_calc_backup[0] = _last_angles["calc"]
        sim_state["active"] = True
        sim_state["playing"] = True
        sim_state["started"] = time.monotonic()
        btn_sim_play.configure(text="⏸ Dừng")
        _set_sim_controls_enabled(True)
        _sim_tick()
    def _cycle_sim_speed():
        if sim_state["playing"] and sim_cache["t"] is not None:
            sim_state["offset"] += (time.monotonic() - sim_state["started"]) * float(sim_state["speed"])
            sim_state["started"] = time.monotonic()
        sim_state["speed_i"] = (int(sim_state["speed_i"]) + 1) % len(_sim_speeds)
        spd_val, spd_lbl = _sim_speeds[sim_state["speed_i"]]
        sim_state["speed"] = float(spd_val)
        btn_sim_speed.configure(text=spd_lbl)
    def _exit_sim_to_live(*, redraw: bool = True):
        was_active = bool(sim_state["active"])
        _stop_sim_playback(keep_active=False)
        sim_cache["ref_sig"] = None
        _sim_scrubber.last_reached_count = -1
        _clear_3d_lines(sim_ref_path_line, sim_ref_lift_line, sim_trail_line, sim_tcp_marker, hide=True)
        _last_trail_draw_sig_w.pop("calc", None)
        _win_state["last_telemetry_sig"] = None
        robot3d_mode_badge_var.set(_last_live_badge[0])
        if redraw:
            if get_telemetry_cb is not None:
                _poll_once_telemetry(force_dirty=True)
            else:
                q_restore = _live_calc_backup[0]
                update_view(q_calc=q_restore, force_dirty=True)
        return was_active
    btn_sim_play.configure(command=_toggle_sim_play)
    btn_sim_reset.configure(command=sim_reset)
    btn_sim_speed.configure(command=_cycle_sim_speed)
    btn_sim_live.configure(command=_exit_sim_to_live)
    sim_slider.configure(command=_on_sim_slider_move)
    _bind_guarded_hotkeys(win, (*((f"<Key-{i + 1}>", lambda e=ev, a=az: set_preset_view(e, a)) for i, (_, ev, az) in enumerate(_3D_PRESET_VIEWS)), ("<c>", on_clear_trails), ("<C>", on_clear_trails), ("<space>", _toggle_sim_play)))
    def on_toggle_display(_key=None):
        if _win_state["closing"] or not _tk_alive(win):
            return
        if (fc := getattr(win, "fast_cache", None)) is not None:
            if hasattr(fc, "set_drag_fast_mode"):
                fc.set_drag_fast_mode(False)
            if hasattr(fc, "mark_dirty"):
                fc.mark_dirty()
        _win_state["last_telemetry_sig"] = None
        for tag in _MODEL_TAGS:
            _last_trail_draw_sig_w.pop(tag, None)
        sim_cache["ref_sig"] = None
        _sim_scrubber.last_reached_count = -1
        update_view(force_dirty=True)
    def _extract_tag_timestamps(trail_times_arg, tag, idx_tag, n_src, idx_ds=None):
        if trail_times_arg is None or n_src <= 0: return None
        if isinstance(trail_times_arg, dict): t_src = trail_times_arg.get(tag) if trail_times_arg.get(tag) is not None else (trail_times_arg.get("cmd") if tag == "calc" else None)
        elif isinstance(trail_times_arg, (tuple, list)): t_src = trail_times_arg[idx_tag] if (len(trail_times_arg) == 3 and all(it is None or hasattr(it, "__len__") or isinstance(it, np.ndarray) for it in trail_times_arg) and not all(isinstance(it, (int, float, np.number)) for it in trail_times_arg)) else trail_times_arg
        else: t_src = trail_times_arg if hasattr(trail_times_arg, "__len__") else None
        if t_src is not None:
            with suppress(Exception):
                t_arr = np.asarray(t_src, dtype=np.float64).ravel()
                if len(t_arr) >= n_src:
                    tail = t_arr[-n_src:]
                    return tail[idx_ds].copy() if idx_ds is not None else tail.copy()
        return None
    def get_tcp_positions():
        dh_sig, res = _dh_geom_sig(), {}
        for tag in _MODEL_TAGS:
            if (q_val := _last_angles.get(tag)) is not None and len(q_val) >= 6:
                q_key, cached = (dh_sig, tuple(float(v) for v in q_val[:6])), _cached_tcp_views.get(tag)
                tcp = cached[1] if (cached is not None and cached[0] == q_key) else fk_tcp_batch(np.radians(np.asarray(q_val[:6], dtype=np.float64)[None, :]))[0]
                _cached_tcp_views[tag], res[tag] = (q_key, tcp), tuple(np.round(tcp, 4).tolist())
            else: res[tag] = None
        return res
    def _export_3d_csv(path=None):
        if any(len(_saved_trails.get(t, ())) > 0 for t in _MODEL_TAGS):
            return _export_table_csv(win, ("model", "t_s", "x_mm", "y_mm", "z_mm"), ((tag, (float(ts[i]) - float(ts[0])) if i < len(ts) else (i * 0.04), float(pt[0]), float(pt[1]), float(pt[2])) for tag in _MODEL_TAGS for ts in (_trail_timestamps.get(tag, ()),) for i, pt in enumerate(_saved_trails.get(tag, ()))), path, default_name="quy_dao_3d.csv")
        tcps = get_tcp_positions()
        return _export_table_csv(win, ("model", "x_mm", "y_mm", "z_mm", "q1_deg", "q2_deg", "q3_deg", "q4_deg", "q5_deg", "q6_deg"), ((t, *(tcps[t] or (0.0, 0.0, 0.0)), *(float(_last_angles[t][j]) for j in range(6))) for t in _MODEL_TAGS if _last_angles.get(t) is not None and len(_last_angles[t]) >= 6), path, default_name="tu_the_3d.csv")
    _attach_3d_export_controls(win, top_rows[0], fig, _export_3d_csv, "robot_3d_300dpi.png", side="right")
    def set_robot3d_motion_mode_info(info=None):
        txt = format_motion_mode_badge(info) if info is not None else ""
        _last_live_badge[0] = txt
        if not sim_state["active"]:
            robot3d_mode_badge_var.set(txt)
        return txt
    def _draw_single_trail(tag, tr_pts, lod_w, is_inc_w, dh_sig=None):
        t_art, l_art = trail_arts[tag], trail_lift_arts[tag]
        p = tr_pts if (isinstance(tr_pts, np.ndarray) and tr_pts.dtype == np.float64) else np.asarray(tr_pts, dtype=np.float64)
        p = p[:, :3] if (p.size > 0 and p.ndim == 2 and p.shape[1] >= 3) else p
        if lod_w:
            if p.size > 0 and not (float(np.sum(p)) * 0.0 == 0.0): p = p[np.all(np.isfinite(p), axis=1)]
            _set_line_3d(t_art, decimate_drag_lod_points(p, active_drag=True), vis=True)
            _clear_3d_lines(l_art, hide=True)
            return False
        need_restore = bool(is_inc_w and len(p) > 2000)
        cap_n = 1500 if need_restore else (4000 if len(p) > 4000 else 0)
        p_write, p_lift = _split_pen_write_lift_3d(p[np.linspace(0, len(p) - 1, cap_n, dtype=np.intp)] if cap_n else p, plane_cache=_pen_plane_cache, cache_key=tag, dh_sig=dh_sig)
        _set_line_3d(t_art, p_write, vis=True)
        _set_line_3d(l_art, p_lift, vis=True)
        return need_restore
    def _ingest_trails(trails, trail_times):
        if (norm_trails := _normalize_3d_trails_arg(trails)) is None: return
        now_mono, dt_d = time.monotonic(), 0.04
        t_origin = now_mono - max(0, max((len(s) for s in norm_trails if s is not None and len(s) > 0), default=0) - 1) * dt_d
        for idx_tag, (tag, src_tr) in enumerate(zip(_MODEL_TAGS, norm_trails)):
            n_src = len(src_tr) if src_tr is not None else 0
            in_sig = (n_src, round(float(src_tr[0][0]), 4), *_trail_end_sig(src_tr)[1:]) if n_src > 0 else (0,)
            if in_sig == _last_trail_ingest_sig_w.get(tag) and len(_saved_trails[tag]) == min(n_src, _MAX_3D_TRAIL_POINTS): continue
            _last_trail_ingest_sig_w[tag] = in_sig
            idx_ds = np.linspace(0, n_src - 1, _MAX_3D_TRAIL_POINTS, dtype=np.intp) if n_src > _MAX_3D_TRAIL_POINTS else None
            if n_src <= 0: new_arr = np.empty((0, 3), dtype=np.float64)
            else:
                src_a = src_tr if (isinstance(src_tr, np.ndarray) and src_tr.ndim == 2 and src_tr.shape[1] >= 3) else np.asarray(src_tr, dtype=np.float64)
                new_arr = src_a[idx_ds, :3].copy() if idx_ds is not None else src_a[:, :3].copy()
            prev_ts, prev_tr = _trail_timestamps.get(tag), _saved_trails.get(tag)
            n_new, n_old = len(new_arr), (len(prev_ts) if prev_ts is not None else 0)
            if n_new == 0: _trail_timestamps[tag] = np.empty(0, dtype=np.float64)
            elif (ts_ov := _extract_tag_timestamps(trail_times, tag, idx_tag, n_src, idx_ds)) is not None: _trail_timestamps[tag] = ts_ov
            elif idx_ds is None and n_new == n_old + 1 and n_old > 0: _trail_timestamps[tag] = np.append(np.asarray(prev_ts, dtype=np.float64), now_mono)
            elif n_new != n_old or idx_ds is not None: _trail_timestamps[tag] = t_origin + (idx_ds.astype(np.float64) if idx_ds is not None else np.arange(n_new, dtype=np.float64)) * dt_d
            elif n_new >= 2 and prev_tr is not None and len(prev_tr) == n_new and not np.array_equal(new_arr[-1, :3], prev_tr[-1, :3]):
                ts_buf = np.asarray(prev_ts, dtype=np.float64).copy()
                ts_buf[:-1], ts_buf[-1] = ts_buf[1:], now_mono
                _trail_timestamps[tag] = ts_buf
            _saved_trails[tag] = new_arr
            _last_trail_draw_sig_w.pop(tag, None)
    def _update_per_model(enabled, arts_d, draw_fn):
        if not enabled: return _clear_3d_lines(*arts_d.values())
        for tag in _MODEL_TAGS: draw_fn(tag, arts_d[tag], _saved_trails.get(tag, [])) if vars_map[tag].get() else _clear_3d_lines(arts_d[tag])
    def _draw_ghost(tag, art, tr):
        if not len(tr):
            _overlay_cache.pop(f"ghost_{tag}", None)
            return _clear_3d_lines(art)
        if _overlay_cache.get(f"ghost_{tag}") == (gsig := _trail_end_sig(tr)): return art.set_visible(True)
        _overlay_cache[f"ghost_{tag}"] = gsig
        p = tr if (isinstance(tr, np.ndarray) and tr.dtype == np.float64) else np.asarray(tr, dtype=np.float64)
        _set_line_3d(art, decimate_peaks(np.arange(len(p), dtype=np.float64), p, max_points=300)[1] if len(p) > 300 else p, vis=True)
    def _draw_vel(tag, art, tr):
        if len(tr) < 2: return _clear_3d_lines(art)
        p0, pp, ts_l = tr[-1], tr[-2], _trail_timestamps.get(tag, [])
        dt_r = (float(ts_l[-1]) - float(ts_l[-2])) if len(ts_l) >= 2 else 0.04
        inv_dt, scale_v = ((1.0 / dt_r) if dt_r > 1e-6 else 0.0), float(getattr(win, "tcp_velocity_scale", 1.0))
        vx, vy, vz = ((float(p0[i]) - float(pp[i])) * inv_dt for i in range(3))
        art.set_visible(True)
        art.set_data_3d([float(p0[0]), float(p0[0]) + vx * scale_v], [float(p0[1]), float(p0[1]) + vy * scale_v], [float(p0[2]), float(p0[2]) + vz * scale_v])
        if show_vel_gradient.get(): art.set_color(vel_cmap(min(max(math.sqrt(vx * vx + vy * vy + vz * vz) / 300.0, 0.0), 1.0)))
    def _update_cached_hm(col, sig_key, enabled, pts_src, min_n, sig_fn, render_fn):
        if not enabled or len(pts_src) < min_n:
            _hm_cache_state[sig_key] = None
            return _update_3d_heatmap_collection(col, None, None)
        if _hm_cache_state[sig_key] != (sig_v := sig_fn(pts_src)):
            _hm_cache_state[sig_key] = sig_v
            render_fn(pts_src)
        else: col.set_visible(len(col._segments3d) > 0)
    def _render_curv_hm(tr_c):
        pts_k = np.asarray(tr_c, dtype=float)
        pts_k = pts_k[np.linspace(0, len(pts_k) - 1, 160, dtype=np.intp)] if len(pts_k) > 160 else pts_k
        kappa = compute_trajectory_curvature(pts_k)
        _update_3d_heatmap_collection(curvature_collection, pts_k, curv_cmap(np.clip(kappa / max(0.005, float(np.percentile(kappa, 95)) if len(kappa) > 0 else 0.01), 0.0, 1.0)))
    def _update_overlays(eff):
        if vars_map["envelope"].get():
            if len(c_tr := _saved_trails.get("calc", [])) > 0:
                if _overlay_cache.get("env_src") != (esrc := _trail_end_sig(c_tr)):
                    pts_e = c_tr if (isinstance(c_tr, np.ndarray) and c_tr.dtype == np.float64) else np.asarray(c_tr, dtype=np.float64)
                    mn, mx = np.min(pts_e, axis=0) - 15.0, np.max(pts_e, axis=0) + 15.0
                    bnds = tuple(5.0 * (math.floor(float(mn[i]) / 5.0) if k == 0 else math.ceil(float(mx[i]) / 5.0)) for i in range(3) for k in (0, 1))
                    _overlay_cache["env_src"], _overlay_cache["env_bnds"] = esrc, bnds
                else: bnds = _overlay_cache["env_bnds"]
            else: bnds = (-700.0, 700.0, -700.0, 700.0, -200.0, 1000.0)
            if _overlay_cache.get("env_sig") != (esig := (True, bnds)):
                _overlay_cache["env_sig"] = esig
                _set_line_3d(envelope_artist, get_cached_workspace_wireframe(bounds=bnds, include_cylinder=False), vis=True)
            else: envelope_artist.set_visible(True)
        elif _overlay_cache.get("env_sig") != (False,):
            _overlay_cache["env_sig"] = (False,)
            _clear_3d_lines(envelope_artist, hide=True)
        if not vars_map["ghost"].get():
            for tag in _MODEL_TAGS: _overlay_cache.pop(f"ghost_{tag}", None)
        _update_per_model(vars_map["ghost"].get(), ghost_arts, _draw_ghost)
        _update_per_model(vars_map["velocity"].get(), vel_arts, _draw_vel)
        if vars_map["ellipsoid"].get() and eff["calc"] is not None and len(eff["calc"]) >= 6:
            try:
                U, S, _ = np.linalg.svd(jacobian_batch(q_rad_c := np.radians(np.asarray(eff["calc"], dtype=float)))[0, :3, :])
                _set_line_3d(ellipsoid_artist, (_ensure_geom_wire_constants() @ (U * (0.1 * S)).T) + fk_all(q_rad_c)[-1, :3, 3], vis=True)
            except Exception: _clear_3d_lines(ellipsoid_artist)
        else: _clear_3d_lines(ellipsoid_artist)
        _update_cached_hm(curvature_collection, "curv_sig", vars_map["curvature"].get(), _saved_trails.get("calc", []), 3, lambda tr: _trail_end_sig(tr, True), _render_curv_hm)
        spd_tag, vmax_cfg = (spd_t if (spd_t := getattr(win, "speed_heatmap_robot", "calc")) in _MODEL_TAGS else "calc"), getattr(win, "speed_heatmap_vmax", None)
        _update_cached_hm(speed_heatmap_collection, "speed_sig", vars_map["speed_heatmap"].get(), _saved_trails.get(spd_tag, []), 2, lambda tr: (spd_tag, len(tr) // 6, True, vmax_cfg) if len(tr) > 160 else (spd_tag, *_trail_end_sig(tr, True, vmax_cfg)), lambda tr: _update_3d_speed_heatmap(speed_heatmap_collection, *_decimate_trail_with_timestamps(tr, _trail_timestamps.get(spd_tag), max_points=108), compute_tcp_speed_profile, map_speeds_to_rgba_lut, vmax=vmax_cfg, seg_buf_holder=_hm_cache_state, visible=True))
        if (q_ori_src := next((eff[t] for t in _MODEL_TAGS if vars_map[t].get() and eff[t] is not None and len(eff[t]) >= 6), None) if vars_map["tcp_frame"].get() else None) is not None:
            T6 = fk_all(np.radians(np.asarray(q_ori_src[:6], dtype=np.float64)))[-1]
            _set_tcp_triad(tcp_frame_arts, T6[:3, 3], T6[:3, :3], float(getattr(win, "tcp_frame_length", 90.0)))
        else: _clear_3d_lines(*tcp_frame_arts)
    def update_view(q_calc=None, q_stm=None, q_enc=None, trails=None, trail_times=None, motion_mode=None, *, force_dirty: bool = False):
        nonlocal _last_hud_key_win
        if motion_mode is not None: set_robot3d_motion_mode_info(motion_mode)
        if _win_state["closing"] or not _tk_alive(win): return
        now_uv = time.monotonic()
        _win_lod_state["dt_call"], _win_lod_state["last_call_t"] = now_uv - _win_lod_state["last_call_t"], now_uv
        saved_roll = float(getattr(ax, "roll", 0.0) or 0.0)
        saved_cam = (ax.elev, ax.azim, saved_roll, ax.get_xlim3d(), ax.get_ylim3d(), ax.get_zlim3d())
        for tag, q_in in (("calc", q_calc), ("stm", q_stm), ("enc", q_enc)):
            if q_in is not None: _last_angles[tag] = q_in
        eff = {t: _last_angles[t] for t in _MODEL_TAGS}
        for axis in range(6):
            for col_i, tag in enumerate(_MODEL_TAGS):
                if eff[tag] is not None and len(eff[tag]) > axis and math.isfinite(rv := float(eff[tag][axis])): txt = f"{rv:+.3f}°"
                else: txt = "—"
                if _last_label_texts[axis][col_i] != txt:
                    _last_label_texts[axis][col_i] = txt
                    joint_labels[axis][col_i].config(text=txt)
        _sync_joint_column_colors()
        legend_changed = _sync_3d_legend()
        active_models = []
        for tag in _MODEL_TAGS:
            art, is_vis = robot_arts[tag], bool(vars_map[tag].get())
            art.set_visible(is_vis)
            active_models.append((tag, np.asarray(eff[tag][:6], dtype=np.float64), art)) if (is_vis and eff[tag] is not None and len(eff[tag]) >= 6) else art.set_data_3d([], [], [])
        dh_sig = _dh_geom_sig()
        if _pen_plane_cache.get("_dh_sig") != dh_sig:
            _pen_plane_cache.clear()
            _pen_plane_cache["_dh_sig"] = dh_sig
        if active_models:
            pts_batch = fk_all_joints_batch(np.radians(np.stack([m[1] for m in active_models], axis=0)))
            for idx, (tag, q_vec, art) in enumerate(active_models):
                _set_line_3d(art, pts_batch[idx], vis=True)
                _cached_tcp_views[tag] = ((dh_sig, tuple(q_vec.tolist())), pts_batch[idx][-1])
        _ingest_trails(trails, trail_times)
        tcp_en, need_restore, lod_w = bool(vars_map["tcp"].get()), False, bool(_win_lod_state["active"])
        sim_active_now = bool(sim_state["active"] and sim_cache["t"] is not None)
        for tag in _MODEL_TAGS:
            tr_pts = _saved_trails.get(tag, [])
            m_vis = bool(vars_map[tag].get()) and tcp_en and not (sim_active_now and tag == "calc")
            trail_arts[tag].set_visible(m_vis)
            if m_vis and len(tr_pts):
                n_tp, prev_nw = len(tr_pts), _last_trail_draw_sig_w.get(f"_n_{tag}", 0)
                _last_trail_draw_sig_w[f"_n_{tag}"] = n_tp
                is_inc_w = (_win_lod_state["dt_call"] < 0.045) and (0 <= (n_tp - prev_nw) <= 8) and not lod_w
                if _last_trail_draw_sig_w.get(tag) != (draw_sig_w := _trail_end_sig(tr_pts, lod_w, is_inc_w and n_tp > 2000)):
                    _last_trail_draw_sig_w[tag] = draw_sig_w
                    need_restore |= _draw_single_trail(tag, tr_pts, lod_w, is_inc_w, dh_sig=dh_sig)
            else:
                _last_trail_draw_sig_w[tag] = None
                _clear_3d_lines(trail_arts[tag], trail_lift_arts[tag], hide=True)
        _draw_sim_artists()
        if need_restore and not _win_state["closing"]:
            _cancel_after_keys(win, _win_lod_state, "stream_after_id")
            if _tk_alive(win):
                with suppress(Exception): _win_lod_state["stream_after_id"] = win.after(150, _restore_stream_full_trails)
        _update_overlays(eff)
        q_safe = next((eff[t] for t in ("enc", "calc", "stm") if vars_map[t].get() and eff[t] is not None and len(eff[t]) >= 6), next((eff[t] for t in ("enc", "calc", "stm") if eff[t] is not None and len(eff[t]) >= 6), None))
        s_lvl, s_warn, j_lvls = _eval_3d_safety_warnings(q_safe)
        _safety_hud_state.update(level=s_lvl, text=s_warn, joint_levels=j_lvls)
        for axis in range(6):
            if _last_axis_fg[axis] != (fg_a := _JOINT_WARN_FG[j_lvls[axis]]):
                _last_axis_fg[axis] = fg_a
                axis_name_labels[axis].configure(foreground=fg_a)
        if vars_map["error_hud"].get():
            if not hud_card.winfo_manager(): hud_card.grid()
            try:
                tcps = get_tcp_positions()
                _dist = lambda a, b: math.dist(a, b) if (a is not None and b is not None) else None
                d_cs, d_ce, d_se = _dist(tcps["calc"], tcps["stm"]), _dist(tcps["calc"], tcps["enc"]), _dist(tcps["stm"], tcps["enc"])
                _dk = lambda dv: int(dv * 1000.0) if dv is not None else None
                if (hud_key := (_dk(d_cs), _dk(d_ce), _dk(d_se), s_lvl, s_warn)) != _last_hud_key_win:
                    _last_hud_key_win = hud_key
                    _df = lambda dv: f"{dv:6.3f}" if dv is not None else "     —"
                    base_txt = f"ĐỘ LỆCH EUCLID TCP (mm)\nTính toán - Encoder: {_df(d_ce)}"
                    _apply_safety_hud_style(hud_artist, s_lvl, f"{base_txt}\n{s_warn}" if s_warn else base_txt)
                    tuple(hv.set(f"{dv:.3f}" if dv is not None else "—") for hv, dv in zip(hud_val_vars, (d_cs, d_ce, d_se)))
                    hud_warn_var.set(s_warn)
                    (hud_warn_lbl.configure(fg=_JOINT_WARN_FG[s_lvl]), hud_warn_lbl.grid(row=2, column=0, columnspan=2, sticky="ew", padx=8, pady=(0, 6))) if s_warn else hud_warn_lbl.grid_remove()
            except Exception:
                _last_hud_key_win = None
                hud_artist.set_text("")
                hud_warn_lbl.grid_remove()
                tuple(hv.set("—") for hv in hud_val_vars)
        else:
            if hud_card.winfo_manager(): hud_card.grid_remove()
            if _last_hud_key_win is not None:
                _last_hud_key_win = None
                hud_artist.set_text("")
        cur_roll = float(getattr(ax, "roll", 0.0) or 0.0)
        if (ax.elev, ax.azim, cur_roll) != saved_cam[:3]:
            try:
                ax.view_init(elev=saved_cam[0], azim=saved_cam[1], roll=saved_cam[2])
            except TypeError:
                ax.view_init(elev=saved_cam[0], azim=saved_cam[1])
        if (ax.get_xlim3d(), ax.get_ylim3d(), ax.get_zlim3d()) != saved_cam[3:]:
            ax.set(xlim=saved_cam[3], ylim=saved_cam[4], zlim=saved_cam[5])
        _render_3d_fc(_live_3d_blit, canvas, dirty=(bool(force_dirty) or bool(legend_changed)))
    _all_line_arts = [*robot_arts.values(), *trail_arts.values(), *trail_lift_arts.values(), *ghost_arts.values(), *vel_arts.values(), sim_ref_path_line, sim_ref_lift_line, sim_trail_line, sim_tcp_marker, ellipsoid_artist, envelope_artist, *tcp_frame_arts]
    _live_3d_blit = win.fast_cache = FastBlitAxisCache(ax, canvas, [*_all_line_arts, curvature_collection, speed_heatmap_collection, hud_artist])
    def _poll_once_telemetry(*, force_dirty: bool = False):
        _refresh_sim_trajectory()
        if get_telemetry_cb is None:
            return
        with suppress(Exception):
            if (data := get_telemetry_cb()) is not None:
                if isinstance(data, dict):
                    q_c = next((data[k] for k in ("q_calc", "q_target", "target") if data.get(k) is not None), None)
                    q_s = data.get("q_stm")
                    q_e = next((data[k] for k in ("q_enc", "q_actual", "actual") if data.get(k) is not None), q_c)
                    tr_norm, tr_times, m_mode = _normalize_3d_trails_arg(data.get("trails")), data.get("trail_times"), data.get("motion_mode")
                elif isinstance(data, (tuple, list)):
                    q_c, q_s, q_e = (data[i] if i < len(data) else None for i in range(3))
                    tr_norm, tr_times, m_mode = (_normalize_3d_trails_arg(data[3]) if len(data) > 3 else None), (data[4] if len(data) > 4 else None), (data[5] if len(data) > 5 else None)
                else:
                    q_c = q_s = q_e = tr_norm = tr_times = m_mode = None
                if q_c is not None:
                    _live_calc_backup[0] = q_c
                if sim_state["active"] and _is_live_robot_moving_3d(m_mode):
                    _exit_sim_to_live(redraw=False)
                    force_dirty = True
                q_c_eff = sim_cache["q"][sim_state["idx"]] if (sim_state["active"] and sim_cache["t"] is not None) else q_c
                q_sig = lambda qi: tuple(round(float(v), 4) for v in qi[:6]) if (qi is not None and hasattr(qi, "__len__")) else None
                tr_sig = None if tr_norm is None else tuple((0, None) if (ti is None or not hasattr(ti, "__len__") or len(ti) == 0) else (len(ti), tuple(round(float(c), 3) if math.isfinite(float(c)) else None for c in ti[-1][:3])) for ti in tr_norm[:3])
                toggle_sig = tuple(bool(vars_map[k].get()) for k in ("calc", "enc", "tcp", "envelope", "ghost", "velocity", "ellipsoid", "curvature", "speed_heatmap", "error_hud", "tcp_frame"))
                sim_sig = (bool(sim_state["active"]), int(sim_state["idx"]))
                sig = (q_sig(q_c_eff), q_sig(q_s), q_sig(q_e), tr_sig, m_mode if isinstance(m_mode, (str, int, float, bool, type(None))) else str(m_mode), toggle_sig, sim_sig, _dh_geom_sig())
                if force_dirty or sig != _win_state["last_telemetry_sig"]:
                    _win_state["last_telemetry_sig"] = sig
                    _t_d0 = time.perf_counter()
                    update_view(q_calc=q_c_eff, q_stm=q_s, q_enc=q_e, trails=tr_norm, trail_times=tr_times, motion_mode=m_mode, force_dirty=force_dirty)
                    _win_state["last_draw_ms"] = (time.perf_counter() - _t_d0) * 1000.0
    def poll():
        _win_state["poll_id"] = None
        if _win_state["closing"] or not _tk_alive(win): return
        _poll_once_telemetry()
        if not _win_state["closing"] and _tk_alive(win):
            poll_ms = int(max(33, min(80, float(_win_state.get("last_draw_ms", 16.0)) * 2.0)))
            with suppress(Exception): _win_state["poll_id"] = win.after(poll_ms, poll)
    def _restore_stream_full_trails():
        _win_lod_state["stream_after_id"] = None
        if not _win_lod_state["active"] and not _win_state["closing"] and _tk_alive(win):
            for tag in _MODEL_TAGS: _last_trail_draw_sig_w.pop(tag, None)
            sim_cache["ref_sig"] = None
            _win_lod_state["last_call_t"] = 0.0
            update_view()
    def _apply_win_lod(active_f):
        for tag in _MODEL_TAGS:
            _last_trail_draw_sig_w.pop(tag, None)
            if vars_map[tag].get() and vars_map["tcp"].get() and not (sim_state["active"] and tag == "calc") and len(tr_p := _saved_trails.get(tag, [])) > 0:
                _draw_single_trail(tag, tr_p, active_f, False, dh_sig=_dh_geom_sig())
        if sim_state["active"] and sim_cache["t"] is not None:
            sim_cache["ref_sig"] = None
            _draw_sim_artists()
    _cancel_win_lod = _attach_3d_drag_lod(win, ax, canvas, _cb_cids, lambda: _live_3d_blit, _win_lod_state, lambda: _win_state["closing"], get_max_pts=lambda: max(len(sim_cache["full"]) if (sim_state["active"] and sim_cache["full"] is not None) else 0, max((len(_saved_trails.get(t, ())) for t in _MODEL_TAGS), default=0)), get_disp_pts=lambda: max((len(getattr(ta, "_verts3d", ((),))[0]) for ta in (*trail_arts.values(), sim_ref_path_line)), default=0), apply_cb=_apply_win_lod, threshold=DRAG_LOD_POINT_THRESHOLD, max_segments=DRAG_LOD_MAX_SEGMENTS, restore_ms=DRAG_LOD_RESTORE_MS)
    def _pre_close_3d():
        sim_state["playing"] = False
        sim_state["active"] = False
        sim_cache.clear()
        for d in (_cached_tcp_views, _saved_trails, _trail_timestamps, _last_angles, _hm_cache_state, _last_trail_ingest_sig_w, _last_trail_draw_sig_w, _overlay_cache, _pen_plane_cache):
            d.clear()
    _bind_3d_close(win, _win_state, _cancel_win_lod, ("poll_id", "sim_tick_id"), fig, ax, canvas, lambda: win.toolbar, _cb_cids, _live_3d_blit, (curvature_collection, speed_heatmap_collection), _all_line_arts, pre_close=_pre_close_3d)
    _refresh_sim_trajectory(force=True)
    if get_telemetry_cb is not None:
        poll()
    elif sim_cache["q"] is not None and len(sim_cache["q"]) > 0:
        update_view(q_calc=sim_cache["q"][0], force_dirty=True)
    else:
        canvas.draw_idle()
    return _set_win_attrs(win, ax=ax, fig=fig, canvas=canvas, vars_map=vars_map, toggle_buttons=toggle_btns, robot_artists=robot_arts, trail_artists=trail_arts, joint_labels=joint_labels, update_view=update_view, set_preset_view=set_preset_view, reset_view=reset_view, clear_trails=on_clear_trails, get_tcp_positions=get_tcp_positions, speed_heatmap_vmax=None, speed_heatmap_robot="calc", speed_heatmap_collection=speed_heatmap_collection, tcp_frame_length=90.0, set_motion_mode_info=set_robot3d_motion_mode_info, hud_artist=hud_artist, hud_card=hud_card, table_frame=table_frame, hud_warn_lbl=hud_warn_lbl, get_safety_hud_state=lambda: dict(_safety_hud_state), sim_bar=sim_bar, sim_slider=sim_slider, sim_slider_var=sim_slider_var, sim_time_var=sim_time_var, btn_sim_play=btn_sim_play, btn_sim_reset=btn_sim_reset, btn_sim_speed=btn_sim_speed, btn_sim_live=btn_sim_live, sim_scrub_to=sim_scrub_to, sim_reset=sim_reset, sim_state=sim_state)
