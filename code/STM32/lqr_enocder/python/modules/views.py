# v493
"""Offline and online views of robot kinematics and telemetry.
Provides MATLAB-standard interactive 3D robot visualizations and joint/Cartesian graphs.
"""
import gc
import math
import time
class _LazyTk:
    def __getattr__(self, item):
        import tkinter as _tk
        globals()["tk"] = _tk
        return getattr(_tk, item)
class _LazyTtk:
    def __getattr__(self, item):
        from tkinter import ttk as _ttk
        globals()["ttk"] = _ttk
        return getattr(_ttk, item)
tk = _LazyTk()
ttk = _LazyTtk()
class _LazyNumpy:
    def __getattr__(self, item):
        import numpy as _np
        globals()["np"] = _np
        return getattr(_np, item)
np = _LazyNumpy()
class _LazyMplAttr:
    def __init__(self, mod_name, attr_name):
        self._mod_name = mod_name
        self._attr_name = attr_name
        self._target = None
    def _resolve(self):
        if self._target is None:
            _ensure_mpl_vn_fonts()
            import importlib as _imp
            mod = _imp.import_module(self._mod_name)
            self._target = getattr(mod, self._attr_name)
        return self._target
    def __call__(self, *args, **kwargs):
        return self._resolve()(*args, **kwargs)
    def __getattr__(self, item):
        return getattr(self._resolve(), item)
Figure = _LazyMplAttr("matplotlib.figure", "Figure")
FigureCanvasTkAgg = _LazyMplAttr("matplotlib.backends.backend_tkagg", "FigureCanvasTkAgg")
NavigationToolbar2Tk = _LazyMplAttr("matplotlib.backends.backend_tkagg", "NavigationToolbar2Tk")
class _LazyPyplot:
    def __getattr__(self, item):
        _ensure_mpl_vn_fonts()
        import matplotlib.pyplot as _plt
        globals()['plt'] = _plt
        return getattr(_plt, item)
plt = _LazyPyplot()
_DH_EXPORTS = frozenset(("fk_all", "fk_all_joints_batch", "fk_batch", "fk_tcp_batch"))
_PLOT_DATA_EXPORTS = frozenset((
    "_close_mpl_figure", "_teardown_mpl_tk_widgets", "format_motion_mode_badge",
    "CuaSoRobot3D", "MoPhong3D", "DoThiKhop", "DoThiDescartes",
    "open_robot_3d_window", "open_joint_plot_window", "open_cartesian_plot_window",
    "quantities", "cartesian_quantities", "planned_kinematics", "plot_samples", "decimate_peaks",
    "smooth_quantized_derivatives", "_smooth_quantized_derivative", "_is_quantized_staircase",
    "decimate_min_max_pixels", "compute_trajectory_curvature", "compute_tcp_speed_profile", "lttb_downsampling",
    "align_series_to_time", "align_joint_series_to_time",
    "_sanitize_monotonic_time", "_safe_time_gradient",
    "get_cached_workspace_wireframe", "compute_link_proximity_segments_batch",
    "_SPEED_HEATMAP_LUT_256", "_get_speed_heatmap_lut", "_get_speed_heatmap_lut_256",
    "map_speeds_to_rgba_lut", "map_speed_heatmap_rgba_lut", "PlotData", "LqrVibTelemetryRing", "compute_tracking_rms_deg",
    "DRAG_LOD_POINT_THRESHOLD", "DRAG_LOD_MAX_SEGMENTS", "DRAG_LOD_RESTORE_MS", "decimate_drag_lod_points",
    "_configure_2d_axis_plain_no_offset", "_autoscale_2d_y_with_floor",
    "MIN_Y_SPAN_ANGLE_DEG", "MIN_Y_SPAN_XYZ_MM", "MIN_Y_SPAN_VELOCITY", "MIN_Y_SPAN_ACCEL",
    "resolve_step_scales", "steps_to_degrees_batch", "commanded_steps_to_deg", "compute_home_steps_for_scales",
))
def __getattr__(name):
    if name in _PLOT_DATA_EXPORTS:
        from . import plot_data as _pd
        val = getattr(_pd, name)
        globals()[name] = val
        return val
    if name in _DH_EXPORTS:
        from . import dh_thuan as _dh
        val = getattr(_dh, name)
        globals()[name] = val
        return val
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
_MPL_VN_FONT_DONE = False
def _ensure_mpl_vn_fonts():
    global _MPL_VN_FONT_DONE
    if _MPL_VN_FONT_DONE:
        return
    _MPL_VN_FONT_DONE = True
    try:
        import matplotlib as _mpl
        cur = list(_mpl.rcParams.get("font.sans-serif", []))
        pref = ["Segoe UI", "Arial", "Tahoma", "DejaVu Sans"]
        _mpl.rcParams["font.sans-serif"] = pref + [f for f in cur if f not in pref]
        _mpl.rcParams["axes.unicode_minus"] = False
    except Exception:
        pass
class FastBlitAxisCache:
    def __init__(self, ax, canvas, dynamic_artists=None):
        if hasattr(ax, 'copy_from_bbox') and not hasattr(canvas, 'copy_from_bbox'):
            ax, canvas = canvas, ax
        self.ax = ax
        self.canvas = canvas
        self.dynamic_artists = list(dynamic_artists or [])
        self.bg_cache = None
        self.last_view_sig = None
        self._col_proj_cache = {}
        self.drag_fast_mode = False
        self._drag_bg_cache = None
        self._drag_bg_bbox_sig = None
        self.is_dirty = True
        self._has_3d_zlim = hasattr(ax, 'get_zlim')
        self._supports_blit = hasattr(canvas, 'copy_from_bbox') and hasattr(canvas, 'restore_region')
        self._cids = []
        self._connect_events()
    def _get_view_sig(self):
        ax = self.ax
        try:
            bbox = ax.bbox
            leg = ax.get_legend()
            leg_vis = bool(leg.get_visible()) if leg is not None else False
            return (
                ax.get_xlim(),
                ax.get_ylim(),
                ax.get_zlim() if self._has_3d_zlim else (0, 0),
                getattr(ax, 'elev', 0.0),
                getattr(ax, 'azim', 0.0),
                bbox.width,
                bbox.height,
                leg_vis,
            )
        except Exception:
            return None
    def _connect_events(self):
        try:
            canvas = self.canvas if self.canvas is not None else self.ax.figure.canvas
            if canvas is not None:
                for evt in ('button_press_event', 'button_release_event', 'scroll_event', 'resize_event'):
                    self._cids.append(canvas.mpl_connect(evt, self.mark_dirty))
        except Exception:
            pass
    def close(self):
        canvas = self.canvas
        if canvas is None and self.ax is not None and getattr(self.ax, 'figure', None) is not None:
            canvas = self.ax.figure.canvas
        if self._cids and canvas is not None:
            for cid in list(self._cids):
                try:
                    canvas.mpl_disconnect(cid)
                except Exception:
                    pass
            self._cids.clear()
        self.bg_cache = None
        self._drag_bg_cache = None
        self.dynamic_artists.clear()
    disconnect = close
    def set_drag_fast_mode(self, enabled=True):
        en = bool(enabled)
        if self.drag_fast_mode != en:
            self.drag_fast_mode = en
            if not en:
                self._drag_bg_cache = None
                self.mark_dirty()
    def mark_dirty(self, *args):
        self.is_dirty = True
        self.bg_cache = None
        self._col_proj_cache.clear()
    def render_frame(self, artists=None):
        arts = artists if artists is not None else self.dynamic_artists
        if self.drag_fast_mode and self._has_3d_zlim and self._supports_blit:
            try:
                bbox = self.ax.bbox
                b_sig = (round(float(bbox.width), 1), round(float(bbox.height), 1))
                if self._drag_bg_cache is None or self._drag_bg_bbox_sig != b_sig:
                    old_ax3d = getattr(self.ax, "_axis3don", True)
                    leg = self.ax.get_legend()
                    old_leg_vis = bool(leg.get_visible()) if leg is not None else False
                    vis_states = [bool(getattr(a, "get_visible", lambda: True)()) for a in arts]
                    self.ax._axis3don = False
                    if leg is not None:
                        leg.set_visible(False)
                    for a in arts:
                        if hasattr(a, "set_visible"):
                            a.set_visible(False)
                    self.canvas.draw()
                    self._drag_bg_cache = self.canvas.copy_from_bbox(bbox)
                    self._drag_bg_bbox_sig = b_sig
                    self.ax._axis3don = old_ax3d
                    if leg is not None:
                        leg.set_visible(old_leg_vis)
                    for a, v in zip(arts, vis_states):
                        if hasattr(a, "set_visible"):
                            a.set_visible(v)
                self.canvas.restore_region(self._drag_bg_cache)
                if hasattr(self.ax, "get_proj"):
                    self.ax.M = self.ax.get_proj()
                for a in arts:
                    if getattr(a, "get_visible", lambda: True)():
                        if hasattr(a, "do_3d_projection"):
                            a.do_3d_projection()
                        self.ax.draw_artist(a)
                self.canvas.blit(bbox)
                self.is_dirty = True
                return True
            except Exception:
                self._drag_bg_cache = None
        sig = self._get_view_sig()
        if sig != self.last_view_sig:
            self.last_view_sig = sig
            self.is_dirty = True
        if not self._supports_blit:
            self.canvas.draw_idle()
            return False
        try:
            if self.is_dirty or self.bg_cache is None:
                vis_states = [bool(getattr(a, 'get_visible', lambda: True)()) for a in arts]
                pinned_arts = list(getattr(self.ax, '_pinned_cursor_artists', ()) or ())
                pinned_vis = [bool(getattr(p, 'get_visible', lambda: False)()) for p in pinned_arts]
                hover_arts = list(getattr(self.ax, '_hover_cursor_artists', ()) or ())
                hover_vis = [bool(getattr(h, 'get_visible', lambda: False)()) for h in hover_arts]
                for a in arts:
                    if hasattr(a, 'set_visible'):
                        a.set_visible(False)
                for p in pinned_arts:
                    if hasattr(p, 'set_visible'):
                        p.set_visible(False)
                for h in hover_arts:
                    if hasattr(h, 'set_visible'):
                        h.set_visible(False)
                self.canvas.draw()
                self.bg_cache = self.canvas.copy_from_bbox(self.ax.bbox)
                for a, v in zip(arts, vis_states):
                    if hasattr(a, 'set_visible'):
                        a.set_visible(v)
                for p, pv in zip(pinned_arts, pinned_vis):
                    if hasattr(p, 'set_visible'):
                        p.set_visible(pv)
                for h, hv in zip(hover_arts, hover_vis):
                    if hasattr(h, 'set_visible'):
                        h.set_visible(hv)
                self.is_dirty = False
            self.canvas.restore_region(self.bg_cache)
            proj_cache = self._col_proj_cache
            for a in arts:
                if getattr(a, 'get_visible', lambda: True)():
                    if self._has_3d_zlim and hasattr(a, 'set_segments') and hasattr(a, 'do_3d_projection'):
                        p_key = (sig, getattr(a, '_proj_ver', None))
                        if proj_cache.get(id(a)) != p_key or p_key[1] is None:
                            a.do_3d_projection()
                            if p_key[1] is not None:
                                proj_cache[id(a)] = p_key
                    self.ax.draw_artist(a)
            for p in (getattr(self.ax, '_pinned_cursor_artists', ()) or ()):
                if getattr(p, 'get_visible', lambda: False)():
                    self.ax.draw_artist(p)
            for h in (getattr(self.ax, '_hover_cursor_artists', ()) or ()):
                if getattr(h, 'get_visible', lambda: False)():
                    self.ax.draw_artist(h)
            self.canvas.blit(self.ax.bbox)
            return True
        except Exception:
            self.is_dirty = True
            self.canvas.draw_idle()
            return False
class FastCursorScrubber:
    def __init__(self, marker_artist, trail_artist=None, sample_indexes=None, path_points=None):
        self.marker_artist = marker_artist
        self.trail_artist = trail_artist
        self.sample_indexes = sample_indexes
        self.path_points = path_points
        self.last_reached_count = -1
        self._pt_x = np.zeros(1, dtype=np.float64)
        self._pt_y = np.zeros(1, dtype=np.float64)
        self._pt_z = np.zeros(1, dtype=np.float64)
        self._has_3d = hasattr(marker_artist, "set_data_3d")
        self._trail_has_3d = hasattr(trail_artist, "set_data_3d") if trail_artist is not None else False
    def update_point_fast(self, x, y, z=None):
        self._pt_x[0] = x
        self._pt_y[0] = y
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
            pts = np.asarray(self.path_points)
            if pts.ndim != 2 or pts.shape[0] == 0 or pts.shape[1] < 2:
                return
            count = int(self.sample_indexes.searchsorted(index, side="right"))
            if count != self.last_reached_count:
                self.last_reached_count = count
                sub = pts[:count]
                if len(sub) == 0:
                    if self._trail_has_3d:
                        self.trail_artist.set_data_3d([], [], [])
                    else:
                        self.trail_artist.set_data([], [])
                elif self._trail_has_3d and pts.shape[1] >= 3:
                    self.trail_artist.set_data_3d(sub[:, 0], sub[:, 1], sub[:, 2])
                else:
                    self.trail_artist.set_data(sub[:, 0], sub[:, 1])
_L_ROT_MM_PER_RAD = 180.0 / math.pi

def _rpy_deg_to_quat_batch(rpy_deg):
    """Chuyen chuoi (N, 3) goc Roll-Pitch-Yaw (do, quy uoc ZYX R=Rz*Ry*Rx) sang quaternion don vi lien tuc ban cau."""
    rpy_arr = np.asarray(rpy_deg, dtype=np.float64).reshape((-1, 3))
    n = len(rpy_arr)
    if n == 0:
        return np.empty((0, 4), dtype=np.float64)
    half_rad = np.radians(rpy_arr) * 0.5
    cx, sx = np.cos(half_rad[:, 0]), np.sin(half_rad[:, 0])
    cy, sy = np.cos(half_rad[:, 1]), np.sin(half_rad[:, 1])
    cz, sz = np.cos(half_rad[:, 2]), np.sin(half_rad[:, 2])
    quats = np.empty((n, 4), dtype=np.float64)
    quats[:, 0] = cz * cy * cx + sz * sy * sx
    quats[:, 1] = cz * cy * sx - sz * sy * cx
    quats[:, 2] = cz * sy * cx + sz * cy * sx
    quats[:, 3] = sz * cy * cx - cz * sy * sx
    norms = np.maximum(np.linalg.norm(quats, axis=1), 1e-15)
    quats /= norms[:, None]
    for k in range(1, n):
        if float(np.dot(quats[k - 1], quats[k])) < 0.0:
            quats[k] = -quats[k]
    return quats

def _quat_to_R_batch(quats):
    """Chuyen chuoi (N, 4) quaternion don vi (w, x, y, z) sang ma tran xoay SO(3) (N, 3, 3)."""
    q = np.asarray(quats, dtype=np.float64).reshape((-1, 4))
    n = len(q)
    if n == 0:
        return np.empty((0, 3, 3), dtype=np.float64)
    q = q / np.maximum(np.linalg.norm(q, axis=1), 1e-15)[:, None]
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    R = np.empty((n, 3, 3), dtype=np.float64)
    R[:, 0, 0] = 1.0 - 2.0 * (yy + zz)
    R[:, 0, 1] = 2.0 * (xy - wz)
    R[:, 0, 2] = 2.0 * (xz + wy)
    R[:, 1, 0] = 2.0 * (xy + wz)
    R[:, 1, 1] = 1.0 - 2.0 * (xx + zz)
    R[:, 1, 2] = 2.0 * (yz - wx)
    R[:, 2, 0] = 2.0 * (xz - wy)
    R[:, 2, 1] = 2.0 * (yz + wx)
    R[:, 2, 2] = 1.0 - 2.0 * (xx + yy)
    return R

def _quat_batch_to_rpy_deg(quats, rpy_ref_deg=None):
    """Chuyen (N, 4) quaternion sang chuoi RPY (do) lien tuc khong nhay +-360 deg tai moc +-180 deg."""
    R = _quat_to_R_batch(quats)
    if len(R) == 0:
        return np.empty((0, 3), dtype=np.float64), R
    from .plot_data import _R_batch_to_unwrapped_rpy_deg
    init_rad = np.radians(np.asarray(rpy_ref_deg[0], dtype=np.float64)) if (rpy_ref_deg is not None and len(rpy_ref_deg) > 0) else None
    rpy_deg = _R_batch_to_unwrapped_rpy_deg(R, init_rpy_rad=init_rad)
    if init_rad is not None:
        rpy_deg[0] = np.asarray(rpy_ref_deg[0], dtype=np.float64)
    return rpy_deg, R

def _se3_arc_length(xyz, quats, l_rot=_L_ROT_MM_PER_RAD):
    """Tinh do dai cung ghep doi SE(3) ds_eff = sqrt(||dP||^2 + (L_rot * dTheta_SO3)^2) ho tro ca xoay tai cho dXYZ=0."""
    n = len(xyz)
    s = np.zeros(n, dtype=np.float64)
    if n < 2:
        return s
    dp = np.diff(xyz, axis=0)
    dp_sq = np.einsum("ij,ij->i", dp, dp)
    dots = np.abs(np.sum(quats[:-1] * quats[1:], axis=1))
    dtheta = 2.0 * np.arccos(np.clip(dots, 0.0, 1.0))
    ds = np.sqrt(dp_sq + (l_rot * dtheta) ** 2)
    np.cumsum(ds, out=s[1:])
    return s

def _slerp_quats(u_new, u_old, q_knots):
    """Noi suy Quaternion SLERP duong ngan nhat SO(3) theo tham so u_old tang don dieu."""
    m = len(u_new)
    if m == 0:
        return np.empty((0, 4), dtype=np.float64)
    if len(q_knots) == 1:
        return np.tile(q_knots[0], (m, 1))
    n_seg = max(0, len(u_old) - 2)
    idx = np.clip(np.searchsorted(u_old, u_new, side="right") - 1, 0, n_seg)
    du = np.maximum(u_old[idx + 1] - u_old[idx], 1e-15)
    tau = np.clip((u_new - u_old[idx]) / du, 0.0, 1.0)
    q0 = q_knots[idx]
    q1 = q_knots[idx + 1].copy()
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

def _build_triad_segments(pts, R_mats, axis_len=30.0, max_markers=12):
    """Tao 3 tap doan thang ngan cach NaN cho 3 truc TCP X(do)/Y(xanh la)/Z(xanh duong), gioi han mat do sach se."""
    n = len(pts)
    if n == 0 or R_mats is None or len(R_mats) != n:
        empty = np.empty((0, 3), dtype=np.float64)
        return empty, empty, empty
    cap = max(2, int(max_markers))
    if n > cap:
        dp = np.diff(pts, axis=0)
        dp_sq = np.einsum("ij,ij->i", dp, dp)
        dR = R_mats[1:] - R_mats[:-1]
        d_frob = np.sqrt(np.einsum("ijk,ijk->i", dR, dR))
        dtheta = 2.0 * np.arcsin(np.clip(d_frob / (2.0 * math.sqrt(2.0)), 0.0, 1.0))
        ds = np.sqrt(dp_sq + (_L_ROT_MM_PER_RAD * dtheta) ** 2)
        s = np.zeros(n, dtype=np.float64)
        np.cumsum(ds, out=s[1:])
        if s[-1] > 1e-12:
            targets = np.linspace(0.0, s[-1], cap)
            idx = np.unique(np.clip(np.searchsorted(s, targets, side="left"), 0, n - 1))
            if idx[-1] != n - 1:
                idx = np.append(idx, n - 1)
        else:
            idx = np.unique(np.linspace(0, n - 1, cap).astype(int))
    else:
        idx = np.arange(n, dtype=int)
    p_s = pts[idx]
    r_s = R_mats[idx]
    m = len(idx)
    out = []
    for col in range(3):
        buf = np.full((m * 3, 3), np.nan, dtype=np.float64)
        buf[0::3] = p_s
        buf[1::3] = p_s + float(axis_len) * r_s[:, :, col]
        out.append(buf)
    return out[0], out[1], out[2]

def _normalize_trajectory_poses_for_3d(points, min_points=2, need_joints=True):
    from .dh_thuan import fk_batch
    if isinstance(points, dict):
        if "csv_points" in points and points["csv_points"] is not None:
            return _normalize_trajectory_poses_for_3d(points["csv_points"], min_points=min_points, need_joints=need_joints)
        if "points" in points and points["points"] is not None:
            return _normalize_trajectory_poses_for_3d(points["points"], min_points=min_points, need_joints=need_joints)
        p_in = points.get("input_P") if "input_P" in points else (points.get("P") if "P" in points else points.get("poses"))
        rpy_in = points.get("input_RPY") if "input_RPY" in points else points.get("RPY")
        if p_in is not None:
            p_arr = np.asarray(p_in, dtype=float)
            if p_arr.ndim != 2 or p_arr.shape[1] < 3 or len(p_arr) < 2 or not np.isfinite(p_arr).all():
                raise ValueError(f"Cần ít nhất {min_points} điểm quỹ đạo hữu hạn")
            xyz = p_arr[:, :3].copy()
            if rpy_in is not None:
                rpy_arr = np.asarray(rpy_in, dtype=float)[:, :3].copy()
            elif p_arr.shape[1] >= 6:
                rpy_arr = p_arr[:, 3:6].copy()
            else:
                rpy_arr = np.tile(np.array([180.0, 0.0, 0.0], dtype=float), (len(xyz), 1))
            if not np.isfinite(rpy_arr).all():
                raise ValueError("Góc định hướng Roll/Pitch/Yaw phải hữu hạn")
            q_knots = _rpy_deg_to_quat_batch(rpy_arr)
            if len(xyz) < min_points:
                s_old = _se3_arc_length(xyz, q_knots)
                u_old = (s_old / s_old[-1]) if s_old[-1] > 1e-12 else np.linspace(0.0, 1.0, len(xyz))
                u_new = np.linspace(0.0, 1.0, min_points)
                xyz = np.column_stack([np.interp(u_new, u_old, xyz[:, c]) for c in range(3)])
                q_interp = _slerp_quats(u_new, u_old, q_knots)
                rpy_arr, rs = _quat_batch_to_rpy_deg(q_interp, rpy_ref_deg=rpy_arr)
            else:
                rs = _quat_to_R_batch(q_knots)
            if not need_joints:
                q_deg = None
                R_tcp = rs
            else:
                try:
                    from . import dh_nghich as _ik_mod
                    from .thong_so_robot import Q_HOME_RAD as _q_home_rad
                    q_rad, loi, _ = _ik_mod.ik_lien_tuc(rs, xyz, _q_home_rad)
                    if not loi and len(q_rad) == len(xyz):
                        q_deg = np.degrees(q_rad)
                        T_fk = fk_batch(q_rad, return_full=True)
                        R_tcp = T_fk[:, :3, :3].copy()
                    else:
                        q_deg = np.tile(np.degrees(_q_home_rad), (len(xyz), 1))
                        R_tcp = rs
                except Exception:
                    q_deg = np.tile(np.array([0.0, 90.0, 0.0, 0.0, -90.0, 0.0], dtype=float), (len(xyz), 1))
                    R_tcp = rs
            t = np.linspace(0.0, max(0.5, 0.05 * (len(xyz) - 1)), len(xyz))
            return t, q_deg, xyz, R_tcp, rpy_arr
    if isinstance(points, (tuple, list)) and len(points) == 2:
        try:
            p_elem = np.asarray(points[0], dtype=float)
            ori_elem = np.asarray(points[1], dtype=float)
        except Exception:
            p_elem = None
            ori_elem = None
        if p_elem is not None and p_elem.ndim == 2 and p_elem.shape[1] >= 3:
            if ori_elem is not None and ori_elem.ndim == 2 and ori_elem.shape[1] >= 3 and len(ori_elem) == len(p_elem):
                return _normalize_trajectory_poses_for_3d({"input_P": p_elem[:, :3], "input_RPY": ori_elem[:, :3]}, min_points=min_points, need_joints=need_joints)
            if ori_elem is not None and ori_elem.ndim == 3 and ori_elem.shape[1:] == (3, 3) and len(ori_elem) == len(p_elem):
                if len(p_elem) < 2 or not (np.isfinite(p_elem).all() and np.isfinite(ori_elem).all()):
                    raise ValueError(f"Cần ít nhất {min_points} điểm quỹ đạo hữu hạn")
                xyz = p_elem[:, :3].copy()
                R_tcp = ori_elem.copy()
                if not need_joints:
                    q_deg = None
                else:
                    try:
                        from . import dh_nghich as _ik_mod
                        from .thong_so_robot import Q_HOME_RAD as _q_home_rad
                        q_rad, loi, _ = _ik_mod.ik_lien_tuc(R_tcp, xyz, _q_home_rad)
                        q_deg = np.degrees(q_rad) if (not loi and len(q_rad) == len(xyz)) else np.tile(np.degrees(_q_home_rad), (len(xyz), 1))
                    except Exception:
                        q_deg = np.tile(np.array([0.0, 90.0, 0.0, 0.0, -90.0, 0.0], dtype=float), (len(xyz), 1))
                t = np.linspace(0.0, max(0.5, 0.05 * (len(xyz) - 1)), len(xyz))
                return t, q_deg, xyz, R_tcp, None
    if hasattr(points, "data") and isinstance(points.data, np.ndarray):
        points = points.data
    data = np.asarray(points, dtype=float)
    if data.ndim != 2 or len(data) < 2 or not np.isfinite(data).all():
        raise ValueError(f"Cần ít nhất {min_points} điểm quỹ đạo hữu hạn")
    cols = data.shape[1]
    if cols == 7:
        t = data[:, 0].copy()
        q_deg = data[:, 1:7].copy()
        if len(data) < min_points:
            raise ValueError(f"Cần ít nhất {min_points} điểm quỹ đạo hợp lệ")
        if not np.all(np.diff(t) > 0):
            if np.any(np.diff(t) < 0):
                raise ValueError("Quỹ đạo mô phỏng phải hữu hạn và thời gian phải tăng")
            t = np.linspace(0.0, max(0.5, 0.05 * (len(q_deg) - 1)), len(q_deg))
        T_fk = fk_batch(np.radians(q_deg), return_full=True)
        xyz = T_fk[:, :3, 3].copy()
        R_tcp = T_fk[:, :3, :3].copy()
        return t, q_deg, xyz, R_tcp, None
    if cols == 6:
        q_deg = data.copy()
        if len(q_deg) < min_points:
            u_old = np.linspace(0.0, 1.0, len(q_deg))
            u_new = np.linspace(0.0, 1.0, min_points)
            q_deg = np.column_stack([np.interp(u_new, u_old, q_deg[:, c]) for c in range(6)])
        t = np.linspace(0.0, max(0.5, 0.05 * (len(q_deg) - 1)), len(q_deg))
        T_fk = fk_batch(np.radians(q_deg), return_full=True)
        xyz = T_fk[:, :3, 3].copy()
        R_tcp = T_fk[:, :3, :3].copy()
        return t, q_deg, xyz, R_tcp, None
    if cols == 3:
        return _normalize_trajectory_poses_for_3d({"input_P": data}, min_points=min_points)
    raise ValueError(f"Cần ít nhất {min_points} điểm quỹ đạo hợp lệ")

def _normalize_trajectory_points_for_3d(points, min_points=2):
    t, q_deg, xyz, _, _ = _normalize_trajectory_poses_for_3d(points, min_points=min_points)
    return t, q_deg, xyz

def _bind_plot_tooltip(widget, text_or_fn):
    tip_state = {"win": None}
    def _hide(_evt=None):
        tw = tip_state.get("win")
        tip_state["win"] = None
        if tw is not None:
            try:
                tw.destroy()
            except Exception:
                pass
    def _show(_evt=None):
        _hide()
        txt = text_or_fn() if callable(text_or_fn) else str(text_or_fn or "")
        txt = txt.strip()
        if not txt:
            return
        try:
            tw = tk.Toplevel(widget)
            tw.wm_overrideredirect(True)
            x = widget.winfo_rootx() + 12
            y = widget.winfo_rooty() + widget.winfo_height() + 4
            tw.wm_geometry(f"+{x}+{y}")
            lbl = tk.Label(
                tw, text=txt, justify="left", anchor="w",
                background="#f8fafc", foreground="#0f172a",
                relief="solid", borderwidth=1, padx=10, pady=6,
                font=("Segoe UI", 9), wraplength=680,
            )
            lbl.pack()
            tip_state["win"] = tw
        except Exception:
            tip_state["win"] = None
    try:
        widget.bind("<Enter>", _show, add="+")
        widget.bind("<Leave>", _hide, add="+")
        widget.bind("<Destroy>", _hide, add="+")
    except Exception:
        pass

def attach_unified_view_controls(win, fig, axes_or_ax, canvas, *, is_3d=False, reset_cb=None, parent_frame=None, cids_out=None, legend_cb=None):
    if isinstance(axes_or_ax, dict):
        axes_list = list(axes_or_ax.values())
    elif isinstance(axes_or_ax, (list, tuple)):
        axes_list = list(axes_or_ax)
    else:
        axes_list = [axes_or_ax]
    if not is_3d:
        for _ax_item in axes_list:
            if _ax_item is not None:
                try:
                    _ax_item.ticklabel_format(axis="both", style="plain", useOffset=False)
                except Exception:
                    pass
                for _axis_obj in (getattr(_ax_item, "xaxis", None), getattr(_ax_item, "yaxis", None)):
                    if _axis_obj is not None:
                        try:
                            _fmt = _axis_obj.get_major_formatter()
                            if hasattr(_fmt, "set_useOffset"):
                                _fmt.set_useOffset(False)
                            if hasattr(_fmt, "set_scientific"):
                                _fmt.set_scientific(False)
                        except Exception:
                            pass
    def _mark_dothi_manual_view():
        if is_3d:
            return
        dothi_obj = getattr(win, "dothi", None)
        if dothi_obj is not None:
            dothi_obj._user_view_locked = True
            if hasattr(dothi_obj, "_chrome_dirty"):
                dothi_obj._chrome_dirty = True
            for _fc in getattr(dothi_obj, "fast_caches", ()):
                if hasattr(_fc, "mark_dirty"):
                    _fc.mark_dirty()
    ctrl_bar = parent_frame if parent_frame is not None else ttk.Frame(win, padding=(14, 6, 14, 4))
    if parent_frame is None:
        ctrl_bar.pack(fill="x", padx=(14, 14), pady=(6, 4))
    legend_var = tk.BooleanVar(master=win, value=True)
    def set_legend_visible(visible=True):
        vis = bool(visible)
        try:
            legend_var.set(vis)
        except Exception:
            pass
        if callable(legend_cb):
            try:
                legend_cb(vis)
            except Exception:
                pass
        else:
            dothi_obj = getattr(win, "dothi", None)
            if dothi_obj is not None and hasattr(dothi_obj, "set_legend_visible"):
                try:
                    dothi_obj.set_legend_visible(vis)
                except Exception:
                    pass
        for ax in dict.fromkeys(axes_list):
            if ax is None:
                continue
            leg = ax.get_legend()
            if leg is None and vis:
                has_labeled = any(
                    ln.get_visible() and not str(ln.get_label()).startswith("_")
                    for ln in ax.get_lines()
                )
                if has_labeled:
                    try:
                        leg = ax.legend(fontsize=8)
                    except Exception:
                        leg = None
            if leg is not None:
                leg.set_visible(vis)
        fc = getattr(win, "fast_cache", None)
        if fc is not None and hasattr(fc, "mark_dirty"):
            try:
                fc.mark_dirty()
                if fc.render_frame():
                    return vis
            except Exception:
                pass
        if canvas is not None:
            canvas.draw_idle()
        return vis
    def get_legend_visible():
        try:
            return bool(legend_var.get())
        except Exception:
            return True
    def toggle_legend():
        return set_legend_visible(not get_legend_visible())
    def zoom_view(sx=0.85, sy=0.85, sz=0.85):
        if is_3d:
            for ax in axes_list:
                if ax is None:
                    continue
                for scale_val, getter, setter in (
                    (sx, ax.get_xlim3d, ax.set_xlim3d),
                    (sy, ax.get_ylim3d, ax.set_ylim3d),
                    (sz, ax.get_zlim3d, ax.set_zlim3d),
                ):
                    if scale_val != 1.0:
                        lo, hi = getter()
                        mid = 0.5 * (lo + hi)
                        half = max(5.0, 0.5 * (hi - lo) * float(scale_val))
                        setter(mid - half, mid + half)
        else:
            for ax in axes_list:
                if ax is None or not ax.get_visible():
                    continue
                if sx != 1.0:
                    x0, x1 = ax.get_xlim()
                    cx = 0.5 * (x0 + x1)
                    hw = max(1e-6, 0.5 * (x1 - x0) * float(sx))
                    ax.set_xlim(cx - hw, cx + hw)
                if sy != 1.0:
                    y0, y1 = ax.get_ylim()
                    cy = 0.5 * (y0 + y1)
                    hh = max(1e-6, 0.5 * (y1 - y0) * float(sy))
                    ax.set_ylim(cy - hh, cy + hh)
            _mark_dothi_manual_view()
        if canvas is not None:
            canvas.draw_idle()
    def zoom_in():
        zoom_view(0.85, 0.85, 0.85)
    def zoom_out():
        inv = 1.0 / 0.85
        zoom_view(inv, inv, inv)
    def zoom_x_in():
        zoom_view(0.85, 1.0, 1.0)
    def zoom_x_out():
        zoom_view(1.0 / 0.85, 1.0, 1.0)
    def zoom_y_in():
        zoom_view(1.0, 0.85, 1.0)
    def zoom_y_out():
        zoom_view(1.0, 1.0 / 0.85, 1.0)
    def pan_view(dx_frac=0.0, dy_frac=0.0, dz_frac=0.0):
        if is_3d:
            for ax in axes_list:
                if ax is None:
                    continue
                for frac, getter, setter in (
                    (dx_frac, ax.get_xlim3d, ax.set_xlim3d),
                    (dy_frac, ax.get_ylim3d, ax.set_ylim3d),
                    (dz_frac, ax.get_zlim3d, ax.set_zlim3d),
                ):
                    if frac:
                        lo, hi = getter()
                        shift = (hi - lo) * float(frac)
                        setter(lo + shift, hi + shift)
        else:
            for ax in axes_list:
                if ax is None or not ax.get_visible():
                    continue
                if dx_frac:
                    x0, x1 = ax.get_xlim()
                    dx = (x1 - x0) * float(dx_frac)
                    ax.set_xlim(x0 + dx, x1 + dx)
                if dy_frac:
                    y0, y1 = ax.get_ylim()
                    dy = (y1 - y0) * float(dy_frac)
                    ax.set_ylim(y0 + dy, y1 + dy)
            _mark_dothi_manual_view()
        if canvas is not None:
            canvas.draw_idle()
    def pan_left():
        pan_view(dx_frac=-0.12)
    def pan_right():
        pan_view(dx_frac=0.12)
    def pan_up():
        pan_view(dz_frac=0.12 if is_3d else 0.0, dy_frac=0.0 if is_3d else 0.12)
    def pan_down():
        pan_view(dz_frac=-0.12 if is_3d else 0.0, dy_frac=0.0 if is_3d else -0.12)
    def rotate_view(delev=0.0, dazim=0.0):
        if is_3d:
            for ax in axes_list:
                if ax is not None and hasattr(ax, "view_init"):
                    elev = float(getattr(ax, "elev", 25.0)) + float(delev)
                    azim = ((float(getattr(ax, "azim", -60.0)) + float(dazim) + 180.0) % 360.0) - 180.0
                    ax.view_init(elev=max(-90.0, min(90.0, elev)), azim=azim)
            if canvas is not None:
                canvas.draw_idle()
    def flip_view():
        if is_3d:
            for ax in axes_list:
                if ax is not None and hasattr(ax, "view_init"):
                    elev = -float(getattr(ax, "elev", 25.0))
                    azim = ((float(getattr(ax, "azim", -60.0)) + 180.0 + 180.0) % 360.0) - 180.0
                    ax.view_init(elev=elev, azim=azim)
        else:
            for ax in axes_list:
                if ax is not None and ax.get_visible():
                    y0, y1 = ax.get_ylim()
                    ax.set_ylim(y1, y0)
            _mark_dothi_manual_view()
        if canvas is not None:
            canvas.draw_idle()
    def do_reset():
        if callable(reset_cb):
            reset_cb()
        elif canvas is not None:
            canvas.draw_idle()
    ttk.Checkbutton(
        ctrl_bar,
        text="Ẩn/Hiện chú thích (Legend)",
        variable=legend_var,
        command=lambda: set_legend_visible(legend_var.get()),
    ).pack(side="left", padx=4)
    ttk.Button(ctrl_bar, text="Zoom +", width=7, command=zoom_in).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="Zoom -", width=7, command=zoom_out).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="X+", width=4, command=zoom_x_in).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="X-", width=4, command=zoom_x_out).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="Y+", width=4, command=zoom_y_in).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="Y-", width=4, command=zoom_y_out).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="←", width=3, command=pan_left).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="→", width=3, command=pan_right).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="↑", width=3, command=pan_up).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="↓", width=3, command=pan_down).pack(side="left", padx=1)
    if is_3d:
        ttk.Button(ctrl_bar, text="Xoay ↻", width=7, command=lambda: rotate_view(0.0, 20.0)).pack(side="left", padx=1)
    ttk.Button(ctrl_bar, text="Lật hướng", width=9, command=flip_view).pack(side="left", padx=1)
    if callable(reset_cb):
        ttk.Button(ctrl_bar, text="Reset View", width=10, command=do_reset).pack(side="left", padx=3)
    if cids_out is not None and canvas is not None:
        def _on_wheel(event):
            step = getattr(event, "step", 0) or (1 if getattr(event, "button", "") == "up" else -1)
            scale = 0.86 if step > 0 else (1.0 / 0.86)
            key = str(getattr(event, "key", "") or "").lower()
            sx = 1.0 if "shift" in key else scale
            sy = 1.0 if ("control" in key or "ctrl" in key) else scale
            zoom_view(sx, sy, scale)
        try:
            cids_out.append(canvas.mpl_connect("scroll_event", _on_wheel))
        except Exception:
            pass
    try:
        win.bind("<l>", lambda e: toggle_legend())
        win.bind("<L>", lambda e: toggle_legend())
        win.bind("<f>", lambda e: flip_view())
        win.bind("<F>", lambda e: flip_view())
        win.bind("<plus>", lambda e: zoom_in())
        win.bind("<equal>", lambda e: zoom_in())
        win.bind("<minus>", lambda e: zoom_out())
        win.bind("<Left>", lambda e: pan_left())
        win.bind("<Right>", lambda e: pan_right())
        win.bind("<Up>", lambda e: pan_up())
        win.bind("<Down>", lambda e: pan_down())
    except Exception:
        pass
    win.legend_var = legend_var
    win.set_legend_visible = set_legend_visible
    win.get_legend_visible = get_legend_visible
    win.toggle_legend = toggle_legend
    win.zoom_in = zoom_in
    win.zoom_out = zoom_out
    win.zoom_x_in = zoom_x_in
    win.zoom_x_out = zoom_x_out
    win.zoom_y_in = zoom_y_in
    win.zoom_y_out = zoom_y_out
    win.pan_view = pan_view
    win.pan_left = pan_left
    win.pan_right = pan_right
    win.pan_up = pan_up
    win.pan_down = pan_down
    win.rotate_view = rotate_view
    win.flip_view = flip_view
    try:
        win._unified_plot_ctrl_bar = ctrl_bar
    except Exception:
        pass
    return ctrl_bar

def _clip_polyline_to_3d_box(xyz, bmin, bmax):
    pts = np.asarray(xyz, dtype=np.float64)
    n = len(pts)
    if n == 0:
        return np.empty((0, 3), dtype=np.float64)
    in_box = np.all((pts >= bmin) & (pts <= bmax), axis=1)
    if bool(np.all(in_box)):
        return pts.copy()
    out = []
    nan_pt = (np.nan, np.nan, np.nan)
    has_open = False
    for i in range(n - 1):
        p0 = pts[i]
        p1 = pts[i + 1]
        if in_box[i] and in_box[i + 1]:
            if not has_open:
                out.append((float(p0[0]), float(p0[1]), float(p0[2])))
                has_open = True
            out.append((float(p1[0]), float(p1[1]), float(p1[2])))
            continue
        u0, u1 = 0.0, 1.0
        ok = True
        for c in range(3):
            d = float(p1[c] - p0[c])
            if abs(d) < 1e-12:
                if float(p0[c]) < float(bmin[c]) or float(p0[c]) > float(bmax[c]):
                    ok = False
                    break
            else:
                t_lo = (float(bmin[c]) - float(p0[c])) / d
                t_hi = (float(bmax[c]) - float(p0[c])) / d
                if t_lo > t_hi:
                    t_lo, t_hi = t_hi, t_lo
                if t_lo > u0:
                    u0 = t_lo
                if t_hi < u1:
                    u1 = t_hi
                if u0 > u1:
                    ok = False
                    break
        if ok and u0 <= u1:
            q0 = p0 + u0 * (p1 - p0)
            q1 = p0 + u1 * (p1 - p0)
            if u0 > 1e-9 or not has_open:
                if has_open:
                    out.append(nan_pt)
                out.append((float(q0[0]), float(q0[1]), float(q0[2])))
            out.append((float(q1[0]), float(q1[1]), float(q1[2])))
            if u1 < 1.0 - 1e-9:
                out.append(nan_pt)
                has_open = False
            else:
                has_open = True
        elif has_open:
            out.append(nan_pt)
            has_open = False
    if out and not np.isfinite(out[-1][0]):
        out.pop()
    return np.asarray(out, dtype=np.float64) if out else np.empty((0, 3), dtype=np.float64)

def _split_pen_strokes_and_lifts_3d(xyz, z_thresh=0.5, max_xy_jump=15.0):
    pts = np.asarray(xyz, dtype=np.float64)
    z_vals = pts[:, 2]
    pen_down = z_vals <= float(z_thresh)
    down_rows = []
    up_rows = []
    nan_pt = (np.nan, np.nan, np.nan)
    down_open = False
    up_open = False
    for i in range(len(pts) - 1):
        p0 = (float(pts[i, 0]), float(pts[i, 1]), float(pts[i, 2]))
        p1 = (float(pts[i + 1, 0]), float(pts[i + 1, 1]), float(pts[i + 1, 2]))
        if pen_down[i] and pen_down[i + 1] and math.hypot(p1[0] - p0[0], p1[1] - p0[1]) <= max_xy_jump:
            if up_open:
                up_rows.append(nan_pt)
                up_open = False
            if not down_open:
                down_rows.append(p0)
                down_open = True
            down_rows.append(p1)
        else:
            if down_open:
                down_rows.append(nan_pt)
                down_open = False
            if np.isfinite(p0[0]) and np.isfinite(p1[0]):
                if not up_open:
                    up_rows.append(p0)
                    up_open = True
                up_rows.append(p1)
            elif up_open:
                up_rows.append(nan_pt)
                up_open = False
    if down_rows and not np.isfinite(down_rows[-1][0]):
        down_rows.pop()
    if up_rows and not np.isfinite(up_rows[-1][0]):
        up_rows.pop()
    down_arr = np.asarray(down_rows, dtype=np.float64) if down_rows else np.empty((0, 3), dtype=np.float64)
    up_arr = np.asarray(up_rows, dtype=np.float64) if up_rows else np.empty((0, 3), dtype=np.float64)
    return down_arr, up_arr, pen_down

def show_path(root, points):
    from matplotlib.ticker import MaxNLocator
    from .plot_data import _close_mpl_figure, _teardown_mpl_tk_widgets, decimate_min_max_pixels
    _, _, xyz, R_tcp, _ = _normalize_trajectory_poses_for_3d(points, min_points=2, need_joints=False)
    win = tk.Toplevel(root); win.title('OFFLINE · Đường quỹ đạo TCP theo thông số DH'); win.geometry('1020x760')
    top_ctrl = ttk.Frame(win, padding=(14, 6, 14, 4))
    top_ctrl.pack(fill='x')
    fig = Figure(figsize=(9, 6)); ax = fig.add_subplot(111, projection='3d')
    fig.subplots_adjust(left=0.04, right=0.96, bottom=0.06, top=0.90)

    z_vals = xyz[:, 2]
    z_min_all = float(np.min(z_vals))
    z_max_all = float(np.max(z_vals))
    z_write_thr = 0.5
    pen_down_mask = z_vals <= z_write_thr
    is_writing_traj = bool(np.count_nonzero(pen_down_mask) >= 4 and np.any(z_vals > z_write_thr) and (z_max_all - z_min_all) > 1.0)

    if is_writing_traj:
        down_idx = np.flatnonzero(pen_down_mask)
        p_down = xyz[down_idx]
        z_interior = z_vals[int(down_idx[0]) : int(down_idx[-1]) + 1]
        z_lift_ref = float(np.percentile(z_interior, 98.0)) if len(z_interior) >= 4 else float(np.max(z_interior))
        z_lift_top = max(float(np.max(p_down[:, 2])) + 4.0, min(max(z_lift_ref, 8.0), 45.0))
        w_min = p_down.min(axis=0)
        w_max = p_down.max(axis=0)
        mid = 0.5 * (w_min + w_max)
        span_x = max(20.0, float(w_max[0] - w_min[0]) * 1.14)
        span_y = max(20.0, float(w_max[1] - w_min[1]) * 1.18)
        z_span_eff = max(12.0, z_lift_top - float(w_min[2]))
        span_z = max(20.0, z_span_eff * 1.55)
        init_xlim = (float(mid[0] - 0.5 * span_x), float(mid[0] + 0.5 * span_x))
        init_ylim = (float(mid[1] - 0.5 * span_y), float(mid[1] + 0.5 * span_y))
        init_zlim = (float(w_min[2] - 0.20 * span_z), float(w_min[2] + 0.80 * span_z))
        bmin = np.array([init_xlim[0], init_ylim[0], init_zlim[0]], dtype=np.float64)
        bmax = np.array([init_xlim[1], init_ylim[1], init_zlim[1]], dtype=np.float64)

        down_arr, up_raw_arr, _ = _split_pen_strokes_and_lifts_3d(xyz, z_thresh=z_write_thr, max_xy_jump=15.0)
        up_clipped = _clip_polyline_to_3d_box(up_raw_arr, bmin, bmax) if len(up_raw_arr) else up_raw_arr
        if len(up_clipped) >= 2:
            ax.plot(
                up_clipped[:, 0], up_clipped[:, 1], up_clipped[:, 2],
                color='#2563eb', linestyle='--', linewidth=0.75, alpha=0.22, zorder=3,
                label='Đường nhấc bút (Z > 0.5 mm)',
            )
        if len(down_arr) >= 2:
            ax.plot(
                down_arr[:, 0], down_arr[:, 1], down_arr[:, 2],
                color='#dc2626', linewidth=2.4, alpha=0.98, zorder=12,
                label='Nét viết chữ hạ bút (TCP)',
            )
        ax.plot(*p_down[[0, -1]].T, linestyle='None', marker='x', color='#16a34a', markersize=6.5, zorder=13, label='Đầu và cuối')

        in_box_mask = np.all((xyz >= bmin) & (xyz <= bmax), axis=1)
        xyz_triad = xyz[in_box_mask] if np.count_nonzero(in_box_mask) >= 2 else p_down
        R_triad = R_tcp[in_box_mask] if (R_tcp is not None and len(R_tcp) == len(xyz) and np.count_nonzero(in_box_mask) >= 2) else R_tcp
        raw_span = max(span_x, span_y)
        raw_radius = 0.5 * raw_span
        max_xy = max(span_x, span_y, 1.0)
        box_aspect = (
            max(0.28, span_x / max_xy),
            max(0.28, span_y / max_xy),
            max(0.22, min(0.42, span_z / max_xy)),
        )
        k_sl = max(4, min(40, len(p_down) // 8))
        c_start = np.median(p_down[:k_sl, :2], axis=0)
        c_end = np.median(p_down[-k_sl:, :2], axis=0)
        dx_lr = float(c_end[0] - c_start[0])
        dy_lr = float(c_end[1] - c_start[1])
        init_azim = math.degrees(math.atan2(-dx_lr, dy_lr)) if math.hypot(dx_lr, dy_lr) > 5.0 else (-90.0 if span_x >= span_y else 180.0)
        init_elev = 62.0
        middle = np.array([0.5 * (init_xlim[0] + init_xlim[1]), 0.5 * (init_ylim[0] + init_ylim[1]), 0.5 * (init_zlim[0] + init_zlim[1])], dtype=np.float64)
        exp_xlim, exp_ylim, exp_zlim = init_xlim, init_ylim, init_zlim
        win._clean_pen_3d_ready = True
    else:
        if len(xyz) > 2000:
            _, xyz_line = decimate_min_max_pixels(np.arange(len(xyz), dtype=np.float64), xyz, pixel_width=950)
        else:
            xyz_line = xyz
        ax.plot(*xyz_line.T, label='Đường TCP kế hoạch')
        pts_scat = xyz if len(xyz) <= 1500 else xyz[np.unique(np.linspace(0, len(xyz) - 1, 1500).astype(int))]
        ax.plot(*pts_scat.T, linestyle='None', marker='o', markersize=2.2, label='Điểm đã kiểm tra')
        ax.plot(*xyz[[0, -1]].T, linestyle='None', marker='x', markersize=6.5, label='Đầu và cuối')
        xyz_triad = xyz
        R_triad = R_tcp
        raw_span = float(np.ptp(xyz, axis=0).max())
        raw_radius = max(10.0, 0.5 * raw_span) * 1.05
        middle = (xyz.min(axis=0) + xyz.max(axis=0)) / 2.0
        box_aspect = (1, 1, 1)
        init_elev, init_azim = 30.0, -60.0
        win._clean_pen_3d_ready = False

    has_ori_var = bool(R_tcp is not None and len(R_tcp) >= 2 and float(np.max(np.linalg.norm(R_tcp - R_tcp[0], axis=(1, 2)))) > 0.015)
    triad_len = min(35.0, max(4.0, 0.14 * raw_radius)) if raw_span > 1e-3 else 20.0
    tx_seg, ty_seg, tz_seg = _build_triad_segments(xyz_triad, R_triad, axis_len=triad_len, max_markers=12)
    triad_labels = ('Trục TCP X (Đỏ)', 'Trục TCP Y (Xanh lá)', 'Trục TCP Z (Mũi công cụ)')
    show_ori_init = bool(has_ori_var and not is_writing_traj)
    triad_x, = ax.plot(tx_seg[:, 0], tx_seg[:, 1], tx_seg[:, 2], color='#ef4444', lw=1.3, alpha=0.85, label=triad_labels[0] if show_ori_init else ('_' + triad_labels[0]))
    triad_y, = ax.plot(ty_seg[:, 0], ty_seg[:, 1], ty_seg[:, 2], color='#22c55e', lw=1.3, alpha=0.85, label=triad_labels[1] if show_ori_init else ('_' + triad_labels[1]))
    triad_z, = ax.plot(tz_seg[:, 0], tz_seg[:, 1], tz_seg[:, 2], color='#2563eb', lw=1.5, alpha=0.90, label=triad_labels[2] if show_ori_init else ('_' + triad_labels[2]))
    show_ori_var = tk.BooleanVar(master=win, value=show_ori_init)
    for _ta in (triad_x, triad_y, triad_z):
        _ta.set_visible(show_ori_init)
    _orig_ax_legend = ax.legend
    def _clean_dedup_legend(*l_args, **l_kwargs):
        if not l_args:
            h_all, lb_all = ax.get_legend_handles_labels()
            seen_lb = set()
            h_keep, lb_keep = [], []
            for h_i, lb_i in zip(h_all, lb_all):
                if not lb_i or lb_i.startswith('_') or not getattr(h_i, 'get_visible', lambda: True)():
                    continue
                if lb_i not in seen_lb:
                    seen_lb.add(lb_i)
                    h_keep.append(h_i)
                    lb_keep.append(lb_i)
            if h_keep:
                return _orig_ax_legend(h_keep, lb_keep, **l_kwargs)
        return _orig_ax_legend(*l_args, **l_kwargs)
    ax.legend = _clean_dedup_legend
    if not is_writing_traj:
        radius = max(raw_radius, triad_len * 1.35) if has_ori_var else raw_radius
        exp_radius = max(raw_radius, triad_len * 1.35)
        init_xlim = (float(middle[0] - radius), float(middle[0] + radius))
        init_ylim = (float(middle[1] - radius), float(middle[1] + radius))
        init_zlim = (float(middle[2] - radius), float(middle[2] + radius))
        exp_xlim = (float(middle[0] - exp_radius), float(middle[0] + exp_radius))
        exp_ylim = (float(middle[1] - exp_radius), float(middle[1] + exp_radius))
        exp_zlim = (float(middle[2] - exp_radius), float(middle[2] + exp_radius))
    def _toggle_ori_arrows():
        vis = bool(show_ori_var.get())
        for _ta, _tlb in zip((triad_x, triad_y, triad_z), triad_labels):
            _ta.set_visible(vis)
            _ta.set_label(_tlb if vis else ('_' + _tlb))
        if vis:
            ax.set(xlim=exp_xlim, ylim=exp_ylim, zlim=exp_zlim)
        leg_cur = ax.get_legend()
        leg_vis = bool(leg_cur.get_visible()) if leg_cur is not None else True
        new_leg = ax.legend(fontsize=8, loc='upper right')
        if new_leg is not None:
            new_leg.set_visible(leg_vis)
        canvas.draw_idle()
    ttk.Checkbutton(top_ctrl, text='Hướng TCP (RPY)', variable=show_ori_var, command=_toggle_ori_arrows).pack(side='left', padx=4)
    ax.set_xlabel('X (mm)', labelpad=9)
    ax.set_ylabel('Y (mm)', labelpad=11)
    ax.set_zlabel('Z (mm)', labelpad=9)
    ax.xaxis.set_major_locator(MaxNLocator(nbins=5))
    ax.yaxis.set_major_locator(MaxNLocator(nbins=5))
    ax.zaxis.set_major_locator(MaxNLocator(nbins=4))
    ax.tick_params(axis='x', pad=3)
    ax.tick_params(axis='y', pad=4)
    ax.tick_params(axis='z', pad=4)
    ax.set(xlim=init_xlim, ylim=init_ylim, zlim=init_zlim)
    ax.set_box_aspect(box_aspect)
    ax.view_init(elev=init_elev, azim=init_azim)
    ax.legend(fontsize=8, loc='upper right')
    fig.suptitle('MÔ PHỎNG / OFFLINE · Đường quỹ đạo TCP 3D kế hoạch')
    canvas = FigureCanvasTkAgg(fig, master=win); canvas.get_tk_widget().pack(fill='both', expand=True)
    toolbar = NavigationToolbar2Tk(canvas, win)
    _cids_path = []
    def _reset_path_view():
        ax.set(xlim=init_xlim, ylim=init_ylim, zlim=init_zlim)
        ax.view_init(elev=init_elev, azim=init_azim)
        canvas.draw_idle()
    try:
        ax.mouse_init()
    except Exception:
        pass
    attach_unified_view_controls(
        win, fig, ax, canvas, is_3d=True, reset_cb=_reset_path_view, parent_frame=top_ctrl, cids_out=_cids_path
    )
    win.reset_view = _reset_path_view
    win.ax = ax
    win.fig = fig
    win.canvas = canvas
    canvas.draw_idle()
    _closing_path = False
    def on_close_path():
        nonlocal _closing_path
        if _closing_path:
            return
        _closing_path = True
        _teardown_mpl_tk_widgets(canvas, toolbar, _cids_path, ax3d=ax)
        try:
            ax.cla()
        except Exception:
            pass
        _close_mpl_figure(fig)
        try:
            _orig_destroy_path()
        except Exception:
            pass
        gc.collect(0)
    _orig_destroy_path = win.destroy
    win.protocol("WM_DELETE_WINDOW", on_close_path)
    win.destroy = on_close_path
    return win
def show_simulation(root, points, on_complete=None):
    from .dh_thuan import fk_all_joints_batch
    from .plot_data import (
        DRAG_LOD_MAX_SEGMENTS,
        DRAG_LOD_POINT_THRESHOLD,
        DRAG_LOD_RESTORE_MS,
        _close_mpl_figure,
        _get_speed_heatmap_lut,
        _teardown_mpl_tk_widgets,
        compute_tcp_speed_profile,
        decimate_drag_lod_points,
        map_speeds_to_rgba_lut,
    )
    from mpl_toolkits.mplot3d.art3d import Line3DCollection
    t, q, tcp_all = _normalize_trajectory_points_for_3d(points, min_points=3)
    _fk_sim_res = fk_all_joints_batch(np.radians(q), return_transforms=True)
    if isinstance(_fk_sim_res, tuple) and len(_fk_sim_res) == 2:
        all_frames_3d, all_T_batch = _fk_sim_res
    else:
        all_T_batch = _fk_sim_res
        all_frames_3d = all_T_batch[:, :, :3, 3]
    win = tk.Toplevel(root)
    win.title("MÔ PHỎNG / OFFLINE · Khung dây Robot 3D theo quỹ đạo kế hoạch")
    win.geometry("1080x780+20+20")
    top_ctrl = ttk.Frame(win, padding=(14, 6, 14, 4))
    top_ctrl.pack(fill="x")
    fig = Figure(figsize=(9, 6), dpi=100)
    ax = fig.add_subplot(111, projection="3d")
    ax.set(xlim=(-1100, 1100), ylim=(-1100, 1100), zlim=(-500, 1500),
           xlabel="X (mm)", ylabel="Y (mm)", zlabel="Z (mm)")
    ax.set_autoscale_on(False)
    ax.set_box_aspect((2200, 2200, 2000))
    full_sim_idx = np.unique(np.linspace(0, len(t) - 1, min(4000, len(t))).astype(int))
    tcp_full_sim = tcp_all[full_sim_idx]
    sample_indexes = np.unique(np.linspace(0, len(t) - 1, min(500, len(t))).astype(int))
    tcp_path = tcp_all[sample_indexes]
    sim_t_sub = t[sample_indexes]
    sim_speeds = compute_tcp_speed_profile(tcp_path, timestamps=sim_t_sub, dt_s=0.04)
    ref_path_line, = ax.plot(tcp_full_sim[:, 0], tcp_full_sim[:, 1], tcp_full_sim[:, 2],
            color="#9ca3af", linewidth=1, linestyle="--", label="Quỹ đạo TCP dự kiến")
    sim_speed_collection = Line3DCollection([], lw=2.8, alpha=0.95)
    try:
        ax.add_collection3d(sim_speed_collection, autolim=False)
    except TypeError:
        ax.add_collection3d(sim_speed_collection)
    if len(tcp_path) >= 2 and len(sim_speeds) > 0:
        sim_segs = np.stack([tcp_path[:-1], tcp_path[1:]], axis=1)
        sim_speed_collection.set_segments(sim_segs)
        sim_speed_collection.set_color(map_speeds_to_rgba_lut(sim_speeds))
    sim_speed_collection.set_visible(False)
    robot_line, = ax.plot([], [], [], "o-", color="#2563eb", linewidth=3, label="Robot mô phỏng")
    trail_line, = ax.plot([], [], [], ".-", color="#ea580c", linewidth=2, markersize=3, label="Đường TCP đã mô phỏng")
    tcp_marker, = ax.plot([], [], [], "o", color="#dc2626", markersize=6)
    tcp_x_line, = ax.plot([], [], [], "-", color="#ef4444", linewidth=2.0, label="Trục TCP X (Đỏ)")
    tcp_y_line, = ax.plot([], [], [], "-", color="#22c55e", linewidth=2.0, label="Trục TCP Y (Xanh lá)")
    tcp_z_line, = ax.plot([], [], [], "-", color="#2563eb", linewidth=2.2, label="Trục TCP Z (Mũi công cụ)")
    show_ori_sim_var = tk.BooleanVar(master=win, value=True)
    show_speed_sim_var = tk.BooleanVar(master=win, value=False)
    ax.legend(loc="upper left", fontsize=8)
    canvas = FigureCanvasTkAgg(fig, master=win)
    canvas.get_tk_widget().pack(fill="both", expand=True)
    _cids_sim = []
    def _reset_sim_view():
        ax.set(xlim=(-1100, 1100), ylim=(-1100, 1100), zlim=(-500, 1500))
        ax.view_init(elev=25, azim=-60)
        fast_cache.mark_dirty()
        canvas.draw_idle()
    try:
        ax.mouse_init()
    except Exception:
        pass
    attach_unified_view_controls(
        win, fig, ax, canvas, is_3d=True, reset_cb=_reset_sim_view, parent_frame=top_ctrl, cids_out=_cids_sim
    )
    win.reset_view = _reset_sim_view
    win.ax = ax
    win.fig = fig
    win.canvas = canvas
    status = ttk.Label(
        win, text="MÔ PHỎNG NGOẠI TUYẾN · không kết nối và không gửi lệnh tới STM32",
        foreground="#9a3412",
    )
    status.pack(fill="x", padx=(14, 14), pady=(6, 4))
    slider_value = tk.DoubleVar(value=0)
    slider = ttk.Scale(win, from_=0, to=len(t) - 1, variable=slider_value)
    slider.pack(fill="x", padx=(14, 14), pady=(0, 6))
    state = {"playing": False, "started": 0.0, "offset": 0.0}
    _tick_id = None
    _closing = False
    import time
    fast_cache = FastBlitAxisCache(ax, canvas, [ref_path_line, sim_speed_collection, robot_line, trail_line, tcp_marker, tcp_x_line, tcp_y_line, tcp_z_line])
    win.fast_cache = fast_cache
    scrubber = FastCursorScrubber(tcp_marker, trail_line, sample_indexes, tcp_path)
    _sim_tri_buf = np.empty((3, 3, 2), dtype=np.float64)
    def draw(*_):
        if _closing:
            return
        index = min(len(t) - 1, max(0, round(slider_value.get())))
        frames = all_frames_3d[index]
        robot_line.set_data_3d(frames[:, 0], frames[:, 1], frames[:, 2])
        scrubber.scrub_to(index, frames[-1])
        if show_ori_sim_var.get():
            p6 = frames[-1]
            R6 = all_T_batch[index, -1, :3, :3]
            l_tri = 80.0
            for _ax_ln, _col_i in ((tcp_x_line, 0), (tcp_y_line, 1), (tcp_z_line, 2)):
                _ax_ln.set_visible(True)
                tb = _sim_tri_buf[_col_i]
                tb[:, 0] = p6
                tb[:, 1] = p6 + l_tri * R6[:, _col_i]
                _ax_ln.set_data_3d(tb[0], tb[1], tb[2])
        else:
            for _ax_ln in (tcp_x_line, tcp_y_line, tcp_z_line):
                _ax_ln.set_visible(False)
                _ax_ln.set_data_3d([], [], [])
        status.configure(
            text=f"MÔ PHỎNG NGOẠI TUYẾN · t={t[index]:.2f}/{t[-1]:.2f} s · chưa gửi lệnh tới STM32"
        )
        if not fast_cache.render_frame():
            canvas.draw_idle()
    ttk.Checkbutton(top_ctrl, text="Hướng TCP (RPY)", variable=show_ori_sim_var, command=draw).pack(side="left", padx=4)
    def _toggle_sim_speed_heatmap():
        sim_speed_collection.set_visible(bool(show_speed_sim_var.get()))
        fast_cache.mark_dirty()
        draw()
    ttk.Checkbutton(top_ctrl, text="Bản đồ nhiệt ||V_tcp||", variable=show_speed_sim_var, command=_toggle_sim_speed_heatmap).pack(side="left", padx=4)
    def _set_sim_speed_heatmap(enable=True, vmax_mm_s=None):
        if vmax_mm_s is not None and float(vmax_mm_s) > 1e-6 and len(sim_speeds) > 0:
            sim_speed_collection.set_color(map_speeds_to_rgba_lut(sim_speeds, vmax_mm_s=vmax_mm_s))
        show_speed_sim_var.set(bool(enable))
        _toggle_sim_speed_heatmap()
    def _get_sim_speed_heatmap_values():
        if len(sim_speeds) == 0:
            return {"points_count": len(tcp_path), "min_speed_mm_s": 0.0, "max_speed_mm_s": 0.0, "mean_speed_mm_s": 0.0, "speed_array": []}
        return {
            "points_count": int(len(tcp_path)),
            "min_speed_mm_s": float(np.min(sim_speeds)),
            "max_speed_mm_s": float(np.max(sim_speeds)),
            "mean_speed_mm_s": float(np.mean(sim_speeds)),
            "speed_array": sim_speeds.tolist(),
        }
    win.speed_heatmap_collection = sim_speed_collection
    win.set_show_speed_heatmap = _set_sim_speed_heatmap
    win.set_show_tcp_speed_heatmap = _set_sim_speed_heatmap
    win.get_show_speed_heatmap = lambda: bool(show_speed_sim_var.get())
    win.get_show_tcp_speed_heatmap = win.get_show_speed_heatmap
    win.get_tcp_speed_heatmap_values = _get_sim_speed_heatmap_values
    win.get_speed_heatmap_values = _get_sim_speed_heatmap_values
    _sim_lod = {"active": False, "down": False, "after_id": None}
    def _cancel_sim_lod():
        aid = _sim_lod["after_id"]
        _sim_lod["after_id"] = None
        if aid is not None:
            try:
                win.after_cancel(aid)
            except Exception:
                pass
    def _set_sim_drag_lod_active(active=True):
        _cancel_sim_lod()
        _sim_lod["active"] = bool(active)
        fast_cache.set_drag_fast_mode(_sim_lod["active"])
        pts_lod = decimate_drag_lod_points(tcp_full_sim, active_drag=_sim_lod["active"])
        ref_path_line.set_data_3d(pts_lod[:, 0], pts_lod[:, 1], pts_lod[:, 2])
        fast_cache.mark_dirty()
        if not _closing:
            if not fast_cache.render_frame():
                canvas.draw_idle()
        return _get_sim_drag_lod_state()
    def _get_sim_drag_lod_state():
        v3d = getattr(ref_path_line, "_verts3d", None)
        disp_n = len(v3d[0]) if (v3d is not None and len(v3d) > 0) else len(tcp_full_sim)
        return {
            "active": bool(_sim_lod["active"]),
            "full_segments": max(0, int(len(tcp_full_sim)) - 1),
            "displayed_segments": max(0, int(disp_n) - 1),
            "threshold": DRAG_LOD_POINT_THRESHOLD,
            "max_segments": DRAG_LOD_MAX_SEGMENTS,
            "restore_ms": DRAG_LOD_RESTORE_MS,
        }
    def _sim_on_press(evt):
        if getattr(evt, "inaxes", ax) is not ax and getattr(evt, "inaxes", None) is not None:
            return
        _sim_lod["down"] = True
        _cancel_sim_lod()
    def _sim_on_motion(_evt):
        if _sim_lod["down"] and len(tcp_full_sim) > DRAG_LOD_POINT_THRESHOLD and not _sim_lod["active"]:
            _set_sim_drag_lod_active(True)
    def _sim_on_release(_evt):
        _sim_lod["down"] = False
        if _sim_lod["active"]:
            _cancel_sim_lod()
            try:
                _sim_lod["after_id"] = win.after(DRAG_LOD_RESTORE_MS, lambda: _set_sim_drag_lod_active(False))
                return
            except Exception:
                pass
            _set_sim_drag_lod_active(False)
    try:
        _cids_sim.append(canvas.mpl_connect("button_press_event", _sim_on_press))
        _cids_sim.append(canvas.mpl_connect("motion_notify_event", _sim_on_motion))
        _cids_sim.append(canvas.mpl_connect("button_release_event", _sim_on_release))
    except Exception:
        pass
    win.set_drag_lod_active = _set_sim_drag_lod_active
    win.get_drag_lod_state = _get_sim_drag_lod_state
    slider.configure(command=draw)
    def tick():
        nonlocal _tick_id
        _tick_id = None
        if _closing or not state["playing"]:
            return
        try:
            if not win.winfo_exists():
                return
        except Exception:
            return
        elapsed = state["offset"] + time.monotonic() - state["started"]
        if elapsed >= t[-1]:
            slider_value.set(len(t) - 1)
            draw()
            state["playing"] = False
            button.configure(text="Phát lại mô phỏng")
            if on_complete is not None:
                on_complete()
            return
        slider_value.set(int(np.searchsorted(t, elapsed, side="right") - 1))
        draw()
        if not _closing and state["playing"]:
            try:
                if win.winfo_exists():
                    _tick_id = win.after(16, tick)
            except Exception:
                _tick_id = None
    def toggle_play():
        nonlocal _tick_id
        if state["playing"]:
            state["offset"] += time.monotonic() - state["started"]
            state["playing"] = False
            if _tick_id is not None:
                try:
                    win.after_cancel(_tick_id)
                except Exception:
                    pass
                _tick_id = None
            button.configure(text="Tiếp tục mô phỏng")
            return
        if _tick_id is not None:
            try:
                win.after_cancel(_tick_id)
            except Exception:
                pass
            _tick_id = None
        index = round(slider_value.get())
        if index >= len(t) - 1:
            slider_value.set(0)
            index = 0
            state["offset"] = 0.0
        else:
            state["offset"] = float(t[index])
        state["started"] = time.monotonic()
        state["playing"] = True
        button.configure(text="Tạm dừng")
        tick()
    button = ttk.Button(win, text="Phát mô phỏng", command=toggle_play)
    button.pack(pady=(4, 8))
    draw()
    def on_close_sim():
        nonlocal _closing, _tick_id
        if _closing:
            return
        _closing = True
        _cancel_sim_lod()
        state["playing"] = False
        if _tick_id is not None:
            try:
                win.after_cancel(_tick_id)
            except Exception:
                pass
            _tick_id = None
        try:
            sim_speed_collection.set_segments([])
            fast_cache.close()
        except Exception:
            pass
        _teardown_mpl_tk_widgets(canvas, None, _cids_sim, ax3d=ax)
        try:
            ax.cla()
        except Exception:
            pass
        _close_mpl_figure(fig)
        try:
            _orig_destroy_sim()
        except Exception:
            pass
        gc.collect(0)
    _orig_destroy_sim = win.destroy
    win.protocol("WM_DELETE_WINDOW", on_close_sim)
    win.destroy = on_close_sim
    return win
def show_3d_robot(root, get_telemetry_cb=None, title="Mô phỏng 3D Cánh tay Robot"):
    from .dh_thuan import fk_all, fk_all_joints_batch
    from .plot_data import (
        _close_mpl_figure,
        _decimate_trail_with_timestamps,
        _ensure_geom_wire_constants,
        _get_speed_heatmap_lut,
        _teardown_mpl_tk_widgets,
        compute_link_proximity_segments_batch,
        compute_tcp_speed_profile,
        compute_trajectory_curvature,
        decimate_drag_lod_points,
        decimate_peaks,
        get_cached_workspace_wireframe,
        map_speeds_to_rgba_lut,
        DRAG_LOD_MAX_SEGMENTS,
        DRAG_LOD_POINT_THRESHOLD,
        DRAG_LOD_RESTORE_MS,
    )
    win = tk.Toplevel(root)
    win.title(title)
    win.geometry(_compute_dpi_safe_geometry(root, 1180, 740, 20, 20))
    top_ctrl = ttk.Frame(win, padding=(10, 4, 10, 2))
    top_ctrl.pack(fill="x")
    top_ctrl_row1 = ttk.Frame(top_ctrl)
    top_ctrl_row1.pack(fill="x", pady=(0, 2))
    top_ctrl_row2 = ttk.Frame(top_ctrl)
    top_ctrl_row2.pack(fill="x", pady=(0, 2))
    top_ctrl_row3 = ttk.Frame(top_ctrl)
    top_ctrl_row3.pack(fill="x")
    win.top_ctrl = top_ctrl
    win.top_ctrl_row1 = top_ctrl_row1
    win.top_ctrl_row2 = top_ctrl_row2
    win.top_ctrl_row3 = top_ctrl_row3
    show_calc = tk.BooleanVar(value=True)
    show_stm = tk.BooleanVar(value=True)
    show_enc = tk.BooleanVar(value=True)
    show_tcp = tk.BooleanVar(value=True)
    def _on_toggle_visibility():
        update_view()
    ttk.Checkbutton(top_ctrl_row1, text="[■ Xanh dương] Tính toán", variable=show_calc, command=_on_toggle_visibility).pack(side="left", padx=3)
    ttk.Checkbutton(top_ctrl_row1, text="[■ Xanh lá] STM32", variable=show_stm, command=_on_toggle_visibility).pack(side="left", padx=3)
    ttk.Checkbutton(top_ctrl_row1, text="[■ Cam] Encoder", variable=show_enc, command=_on_toggle_visibility).pack(side="left", padx=3)
    ttk.Checkbutton(top_ctrl_row1, text="Quỹ đạo TCP", variable=show_tcp, command=_on_toggle_visibility).pack(side="left", padx=3)
    show_envelope = tk.BooleanVar(value=False)
    ttk.Checkbutton(top_ctrl_row2, text="Vùng bao", variable=show_envelope, command=_on_toggle_visibility).pack(side="left", padx=3)
    show_ghost = tk.BooleanVar(value=False)
    ttk.Checkbutton(top_ctrl_row2, text="Ghost", variable=show_ghost, command=_on_toggle_visibility).pack(side="left", padx=3)
    show_velocity = tk.BooleanVar(value=False)
    show_vel_gradient = tk.BooleanVar(value=True)
    ttk.Checkbutton(top_ctrl_row2, text="Vector vận tốc TCP", variable=show_velocity, command=_on_toggle_visibility).pack(side="left", padx=3)
    show_ellipsoid = tk.BooleanVar(value=False)
    ttk.Checkbutton(top_ctrl_row2, text="Elip linh hoạt", variable=show_ellipsoid, command=_on_toggle_visibility).pack(side="left", padx=3)
    show_curvature = tk.BooleanVar(value=False)
    ttk.Checkbutton(top_ctrl_row3, text="Độ cong (Heatmap)", variable=show_curvature, command=_on_toggle_visibility).pack(side="left", padx=3)
    show_speed_heatmap = tk.BooleanVar(value=False)
    ttk.Checkbutton(top_ctrl_row3, text="Tốc độ TCP (Heatmap)", variable=show_speed_heatmap, command=_on_toggle_visibility).pack(side="left", padx=3)
    show_error_hud = tk.BooleanVar(value=True)
    ttk.Checkbutton(top_ctrl_row3, text="Bảng sai lệch (HUD)", variable=show_error_hud, command=_on_toggle_visibility).pack(side="left", padx=3)
    show_tcp_frame = tk.BooleanVar(value=False)
    ttk.Checkbutton(top_ctrl_row3, text="Tam diện TCP", variable=show_tcp_frame, command=_on_toggle_visibility).pack(side="left", padx=3)
    robot3d_mode_badge_var = tk.StringVar(master=win, value="")
    ttk.Label(top_ctrl_row3, textvariable=robot3d_mode_badge_var, foreground="#0f766e").pack(side="left", padx=6)
    _ellip_t_arr = np.linspace(0.0, 2.0 * 3.141592653589793, 36)
    _ellip_cos_t = np.cos(_ellip_t_arr)
    _ellip_sin_t = np.sin(_ellip_t_arr)
    _ellip_nan_pt = np.full((1, 3), np.nan)
    view_ctrl = ttk.LabelFrame(top_ctrl_row1, text="Góc nhìn MATLAB", padding=2)
    view_ctrl.pack(side="left", padx=4)
    def set_preset_view(elev, azim):
        ax.view_init(elev=elev, azim=azim)
        canvas.draw_idle()
    def reset_view():
        ax.set(xlim=(-1100, 1100), ylim=(-1100, 1100), zlim=(-500, 1500))
        ax.set_autoscale_on(False)
        set_preset_view(25, -60)
    ttk.Button(view_ctrl, text="3D ISO", width=6, command=lambda: set_preset_view(25, -60)).pack(side="left", padx=1)
    ttk.Button(view_ctrl, text="Top (XY)", width=7, command=lambda: set_preset_view(90, -90)).pack(side="left", padx=1)
    ttk.Button(view_ctrl, text="Front (XZ)", width=8, command=lambda: set_preset_view(0, -90)).pack(side="left", padx=1)
    ttk.Button(view_ctrl, text="Side (YZ)", width=7, command=lambda: set_preset_view(0, 0)).pack(side="left", padx=1)
    ttk.Button(view_ctrl, text="Reset View", width=9, command=reset_view).pack(side="left", padx=1)
    def on_clear_trails():
        for tag in ("calc", "stm", "enc"):
            _saved_trails[tag].clear()
            _trail_timestamps[tag].clear()
        _last_trail_ingest_sig_w.clear()
        _last_trail_draw_sig_w.clear()
        _hm_cache_state["speed_sig"] = None
        _hm_cache_state["curv_sig"] = None
        trail_calc.set_data_3d([], [], [])
        trail_stm.set_data_3d([], [], [])
        trail_enc.set_data_3d([], [], [])
        ghost_calc.set_data_3d([], [], [])
        ghost_stm.set_data_3d([], [], [])
        ghost_enc.set_data_3d([], [], [])
        vel_calc.set_data_3d([], [], [])
        vel_stm.set_data_3d([], [], [])
        vel_enc.set_data_3d([], [], [])
        ellipsoid_artist.set_data_3d([], [], [])
        curvature_collection.set_segments([])
        curvature_collection.set_visible(False)
        speed_heatmap_collection.set_segments([])
        speed_heatmap_collection.set_visible(False)
        _live_3d_blit.mark_dirty()
        if not show_error_hud.get():
            hud_artist.set_text("")
        nonlocal _last_hud_key_win
        _last_hud_key_win = None
        canvas.draw_idle()
    ttk.Button(top_ctrl_row1, text="Xóa vết TCP", command=on_clear_trails).pack(side="left", padx=4)
    try:
        win.bind("<Key-1>", lambda e: set_preset_view(25, -60))
        win.bind("<Key-2>", lambda e: set_preset_view(90, -90))
        win.bind("<Key-3>", lambda e: set_preset_view(0, -90))
        win.bind("<Key-4>", lambda e: set_preset_view(0, 0))
        win.bind("<c>", lambda e: on_clear_trails())
        win.bind("<C>", lambda e: on_clear_trails())
        win.bind("<r>", lambda e: reset_view())
        win.bind("<R>", lambda e: reset_view())
    except Exception:
        pass
    main_frame = ttk.Frame(win)
    main_frame.pack(fill="both", expand=True)
    fig = Figure(figsize=(8.5, 6), dpi=100)
    ax = fig.add_subplot(111, projection="3d")
    ax.set_title("Mô hình 3D Cánh tay Robot & Quỹ đạo TCP", fontsize=11, fontweight="bold")
    ax.set(xlim=(-1100, 1100), ylim=(-1100, 1100), zlim=(-500, 1500),
           xlabel="X (mm)", ylabel="Y (mm)", zlabel="Z (mm)")
    ax.set_autoscale_on(False)
    ax.set_box_aspect((2200, 2200, 2000))
    ax.view_init(elev=25, azim=-60)
    ax.grid(True, linestyle=":", alpha=0.6)
    robot_calc, = ax.plot([], [], [], "o-", lw=3.0, color="#2563eb", label="Robot Tính toán")
    robot_stm, = ax.plot([], [], [], "o-", lw=2.5, color="#16a34a", label="Robot STM32")
    robot_enc, = ax.plot([], [], [], "o-", lw=2.0, color="#ea580c", label="Robot Encoder")
    trail_calc, = ax.plot([], [], [], "--", lw=1.5, color="#3b82f6", label="TCP Tính toán")
    trail_stm, = ax.plot([], [], [], ":", lw=1.5, color="#22c55e", label="TCP STM32")
    trail_enc, = ax.plot([], [], [], "-.", lw=1.5, color="#f97316", label="TCP Encoder")
    ghost_calc, = ax.plot([], [], [], "-", lw=3.5, color="#3b82f6", alpha=0.35, label="Ghost Tính toán")
    ghost_stm, = ax.plot([], [], [], "-", lw=3.5, color="#22c55e", alpha=0.35, label="Ghost STM32")
    ghost_enc, = ax.plot([], [], [], "-", lw=3.5, color="#f97316", alpha=0.35, label="Ghost Encoder")
    ghost_calc.set_visible(False)
    ghost_stm.set_visible(False)
    ghost_enc.set_visible(False)
    vel_calc, = ax.plot([], [], [], "-", lw=2.5, color="#ec4899", label="Vận tốc TCP Tính toán")
    vel_stm, = ax.plot([], [], [], "-", lw=2.0, color="#10b981", label="Vận tốc TCP STM32")
    vel_enc, = ax.plot([], [], [], "-", lw=2.0, color="#f59e0b", label="Vận tốc TCP Encoder")
    vel_calc.set_visible(False)
    vel_stm.set_visible(False)
    vel_enc.set_visible(False)
    ellipsoid_artist, = ax.plot([], [], [], ":", color="#a855f7", lw=1.2, alpha=0.7, label="Elip Linh Hoạt")
    ellipsoid_artist.set_visible(False)
    from mpl_toolkits.mplot3d.art3d import Line3DCollection
    import matplotlib.colors as mcolors
    curv_cmap = mcolors.LinearSegmentedColormap.from_list("curv_rgb", ["#22c55e", "#eab308", "#ef4444"])
    vel_cmap = mcolors.LinearSegmentedColormap.from_list("vel_grad", ["#06b6d4", "#eab308", "#e11d48"])
    curvature_collection = Line3DCollection([], cmap=curv_cmap, lw=2.5, alpha=0.9)
    try:
        ax.add_collection3d(curvature_collection, autolim=False)
    except TypeError:
        ax.add_collection3d(curvature_collection)
    curvature_collection.set_visible(False)
    speed_heatmap_cmap = mcolors.LinearSegmentedColormap.from_list(
        "tcp_speed_heatmap_win", ["#0284c7", "#10b981", "#f59e0b", "#ef4444"]
    )
    speed_heatmap_collection = Line3DCollection([], cmap=speed_heatmap_cmap, lw=2.8, alpha=0.95)
    try:
        ax.add_collection3d(speed_heatmap_collection, autolim=False)
    except TypeError:
        ax.add_collection3d(speed_heatmap_collection)
    speed_heatmap_collection.set_visible(False)
    envelope_artist, = ax.plot([], [], [], ":", lw=1.2, color="#64748b", alpha=0.7, label="Vùng bao không gian")
    tcp_frame_x, = ax.plot([], [], [], "-", lw=2.0, color="#ef4444", label="Trục TCP X (Đỏ)")
    tcp_frame_y, = ax.plot([], [], [], "-", lw=2.0, color="#22c55e", label="Trục TCP Y (Xanh lá)")
    tcp_frame_z, = ax.plot([], [], [], "-", lw=2.2, color="#2563eb", label="Trục TCP Z (Mũi công cụ)")
    for _tf_art in (tcp_frame_x, tcp_frame_y, tcp_frame_z):
        _tf_art.set_visible(False)
    hud_artist = ax.text2D(
        0.98, 0.96, "",
        transform=ax.transAxes,
        horizontalalignment="right",
        verticalalignment="top",
        fontsize=8,
        family="sans-serif",
        bbox=dict(boxstyle="round,pad=0.5", facecolor="#0f172a", edgecolor="#475569", alpha=0.85),
        color="#f8fafc",
        zorder=100
    )
    ax.legend(loc="upper left", fontsize=8)
    table_frame = ttk.LabelFrame(main_frame, text="Bảng góc khớp trực tiếp (°)", padding=6)
    table_frame.pack(side="right", fill="y", padx=6, pady=4)
    for col, h in enumerate(("Khớp", "Tính toán", "STM32", "Encoder")):
        ttk.Label(table_frame, text=h, font=("Segoe UI", 9, "bold")).grid(row=0, column=col, padx=4, pady=3)
    joint_labels = []
    for axis in range(6):
        ttk.Label(table_frame, text=f"θ{axis+1}").grid(row=axis+1, column=0, padx=4, pady=2)
        l_calc = ttk.Label(table_frame, text="0.000°", foreground="#2563eb")
        l_calc.grid(row=axis+1, column=1, padx=4, pady=2)
        l_stm = ttk.Label(table_frame, text="0.000°", foreground="#16a34a")
        l_stm.grid(row=axis+1, column=2, padx=4, pady=2)
        l_enc = ttk.Label(table_frame, text="0.000°", foreground="#ea580c")
        l_enc.grid(row=axis+1, column=3, padx=4, pady=2)
        joint_labels.append((l_calc, l_stm, l_enc))
    canvas = FigureCanvasTkAgg(fig, master=main_frame)
    canvas.get_tk_widget().pack(side="left", fill="both", expand=True)
    toolbar = NavigationToolbar2Tk(canvas, win)
    toolbar.update()
    _cb_cids = []
    def _on_scroll_3d_win(event):
        step = getattr(event, "step", 0) or (1 if getattr(event, "button", "") == "up" else -1)
        scale = 0.88 if step > 0 else (1.0 / 0.88)
        for getter, setter in ((ax.get_xlim3d, ax.set_xlim3d),
                               (ax.get_ylim3d, ax.set_ylim3d),
                               (ax.get_zlim3d, ax.set_zlim3d)):
            lo, hi = getter()
            mid = 0.5 * (lo + hi)
            half = max(10.0, 0.5 * (hi - lo) * scale)
            setter(mid - half, mid + half)
        canvas.draw_idle()
    try:
        ax.mouse_init()
        _cb_cids.append(canvas.mpl_connect("scroll_event", _on_scroll_3d_win))
    except Exception:
        pass
    nav_ctrl = ttk.Frame(win, padding=(14, 4, 14, 4))
    nav_ctrl.pack(fill="x", before=main_frame)
    attach_unified_view_controls(
        win, fig, ax, canvas, is_3d=True, reset_cb=reset_view, parent_frame=nav_ctrl
    )
    status = ttk.Label(win, text="Đồ họa 3D Robot 6-DOF  |  3 Mô hình: Kế hoạch · Xung STM32 · Encoder")
    status.pack(side="bottom", anchor="w", padx=(14, 14), pady=(6, 4))
    _last_angles = {"calc": None, "stm": None, "enc": None}
    _saved_trails = {"calc": [], "stm": [], "enc": []}
    _trail_timestamps = {"calc": [], "stm": [], "enc": []}
    _last_trail_ingest_sig_w = {}
    _last_trail_draw_sig_w = {}
    _hm_cache_state = {"speed_sig": None, "curv_sig": None, "segs_buf": None, "rgba_buf": None}
    _last_label_texts = [["0.000°", "0.000°", "0.000°"] for _ in range(6)]
    _last_hud_key_win = None
    _closing = False
    def _extract_tag_timestamps(trail_times_arg, tag, idx_tag, n_new):
        if trail_times_arg is None or n_new <= 0:
            return None
        t_src = None
        if isinstance(trail_times_arg, dict):
            t_src = trail_times_arg.get(tag)
            if t_src is None and tag == "calc":
                t_src = trail_times_arg.get("cmd")
        elif isinstance(trail_times_arg, (tuple, list)):
            if len(trail_times_arg) == 3 and all(
                item is None or hasattr(item, "__len__") or isinstance(item, np.ndarray)
                for item in trail_times_arg
            ) and not all(isinstance(item, (int, float, np.number)) for item in trail_times_arg):
                t_src = trail_times_arg[idx_tag]
            else:
                t_src = trail_times_arg
        elif hasattr(trail_times_arg, "__len__"):
            t_src = trail_times_arg
        if t_src is None:
            return None
        try:
            t_arr = np.asarray(t_src, dtype=np.float64).ravel()
        except Exception:
            return None
        if len(t_arr) >= n_new:
            return t_arr[-n_new:].tolist()
        return None
    _win_lod_state = {"active": False, "down": False, "after_id": None, "last_call_t": 0.0, "dt_call": 1.0}
    def update_view(q_calc=None, q_stm=None, q_enc=None, trails=None, trail_times=None, motion_mode=None):
        if motion_mode is not None:
            set_robot3d_motion_mode_info(motion_mode)
        if _closing:
            return
        try:
            if not win.winfo_exists():
                return
        except Exception:
            return
        _now_uv = time.monotonic()
        _win_lod_state["dt_call"] = _now_uv - _win_lod_state["last_call_t"]
        _win_lod_state["last_call_t"] = _now_uv
        saved_cam = (ax.elev, ax.azim, ax.get_xlim3d(), ax.get_ylim3d(), ax.get_zlim3d())
        if q_calc is not None: _last_angles["calc"] = q_calc
        if q_stm is not None: _last_angles["stm"] = q_stm
        if q_enc is not None: _last_angles["enc"] = q_enc
        eff_calc = _last_angles["calc"]
        eff_stm = _last_angles["stm"]
        eff_enc = _last_angles["enc"]
        for axis in range(6):
            raw_c = float(eff_calc[axis]) if eff_calc is not None and len(eff_calc) > axis else 0.0
            raw_s = float(eff_stm[axis]) if eff_stm is not None and len(eff_stm) > axis else 0.0
            raw_e = float(eff_enc[axis]) if eff_enc is not None and len(eff_enc) > axis else 0.0
            c_val = raw_c if raw_c == raw_c and abs(raw_c) != float("inf") else 0.0
            s_val = raw_s if raw_s == raw_s and abs(raw_s) != float("inf") else 0.0
            e_val = raw_e if raw_e == raw_e and abs(raw_e) != float("inf") else 0.0
            tc, ts, te = f"{c_val:+.3f}°", f"{s_val:+.3f}°", f"{e_val:+.3f}°"
            prev_row = _last_label_texts[axis]
            if prev_row[0] != tc:
                prev_row[0] = tc
                joint_labels[axis][0].config(text=tc)
            if prev_row[1] != ts:
                prev_row[1] = ts
                joint_labels[axis][1].config(text=ts)
            if prev_row[2] != te:
                prev_row[2] = te
                joint_labels[axis][2].config(text=te)
        active_models = []
        for tag, flag_var, eff_q, artist in (
            ("calc", show_calc, eff_calc, robot_calc),
            ("stm", show_stm, eff_stm, robot_stm),
            ("enc", show_enc, eff_enc, robot_enc),
        ):
            is_vis = bool(flag_var.get())
            artist.set_visible(is_vis)
            if is_vis and eff_q is not None and len(eff_q) >= 6:
                active_models.append((tag, np.asarray(eff_q[:6], dtype=np.float64), artist))
            else:
                artist.set_data_3d([], [], [])
        if len(active_models) > 1:
            q_batch_rad = np.radians(np.stack([m[1] for m in active_models], axis=0))
            pts_batch = fk_all_joints_batch(q_batch_rad)
            for idx, (tag, q_vec, artist) in enumerate(active_models):
                xyz = pts_batch[idx]
                artist.set_data_3d(xyz[:, 0], xyz[:, 1], xyz[:, 2])
                _cached_tcp_views[tag] = (tuple(q_vec.tolist()), xyz[-1])
        elif len(active_models) == 1:
            tag, q_vec, artist = active_models[0]
            xyz = fk_all_joints_batch(np.radians(q_vec[None, :]))[0]
            artist.set_data_3d(xyz[:, 0], xyz[:, 1], xyz[:, 2])
            _cached_tcp_views[tag] = (tuple(q_vec.tolist()), xyz[-1])
        if trails is not None:
            now_mono = time.monotonic()
            c_tr, s_tr, e_tr = trails
            dt_default = 0.04
            batch_lens = [len(src) for src in (c_tr, s_tr, e_tr) if src is not None and len(src) > 0]
            max_batch_n = max(batch_lens) if batch_lens else 0
            t_origin = now_mono - max(0, max_batch_n - 1) * dt_default
            for idx_tag, (tag, src_tr) in enumerate((("calc", c_tr), ("stm", s_tr), ("enc", e_tr))):
                n_src = len(src_tr) if src_tr is not None else 0
                if n_src > 0:
                    p_first_w = src_tr[0]
                    p_last_w = src_tr[-1]
                    in_sig_w = (
                        n_src,
                        round(float(p_first_w[0]), 4),
                        round(float(p_last_w[0]), 4),
                        round(float(p_last_w[1]), 4),
                        round(float(p_last_w[2]), 4),
                    )
                    if in_sig_w == _last_trail_ingest_sig_w.get(tag) and len(_saved_trails[tag]) == n_src:
                        continue
                    _last_trail_ingest_sig_w[tag] = in_sig_w
                else:
                    if _last_trail_ingest_sig_w.get(tag) == (0,) and len(_saved_trails[tag]) == 0:
                        continue
                    _last_trail_ingest_sig_w[tag] = (0,)
                new_list = (
                    src_tr[:, :3].copy()
                    if (isinstance(src_tr, np.ndarray) and src_tr.ndim == 2 and src_tr.shape[1] >= 3)
                    else (list(src_tr) if n_src > 0 else [])
                )
                prev_ts = _trail_timestamps[tag]
                n_new = len(new_list)
                n_old = len(prev_ts)
                ts_override = _extract_tag_timestamps(trail_times, tag, idx_tag, n_new)
                if n_new == 0:
                    prev_ts.clear()
                elif ts_override is not None:
                    _trail_timestamps[tag] = ts_override
                elif n_new == n_old + 1 and n_old > 0:
                    prev_ts.append(now_mono)
                elif n_new != n_old:
                    _trail_timestamps[tag] = [t_origin + idx * dt_default for idx in range(n_new)]
                elif n_new >= 2 and len(_saved_trails[tag]) == n_new:
                    p_last_old = _saved_trails[tag][-1]
                    p_last_new = new_list[-1]
                    if (float(p_last_new[0]) != float(p_last_old[0]) or float(p_last_new[1]) != float(p_last_old[1]) or float(p_last_new[2]) != float(p_last_old[2])):
                        prev_ts[:-1] = prev_ts[1:]
                        prev_ts[-1] = now_mono
                _saved_trails[tag] = new_list
                _last_trail_draw_sig_w.pop(tag, None)
        tcp_vis = bool(show_tcp.get())
        if tcp_vis:
            for tag, flag_var, t_art in (
                ("calc", show_calc, trail_calc),
                ("stm", show_stm, trail_stm),
                ("enc", show_enc, trail_enc),
            ):
                tr_pts = _saved_trails.get(tag, [])
                m_vis = bool(flag_var.get())
                t_art.set_visible(m_vis)
                if m_vis and len(tr_pts):
                    last_tp = tr_pts[-1]
                    n_tp = len(tr_pts)
                    prev_nw = _last_trail_draw_sig_w.get(f"_n_{tag}", 0)
                    _last_trail_draw_sig_w[f"_n_{tag}"] = n_tp
                    lod_w = bool(_win_lod_state["active"])
                    is_inc_w = (_win_lod_state["dt_call"] < 0.045) and (0 <= (n_tp - prev_nw) <= 8) and not lod_w
                    draw_sig_w = (
                        (n_tp // 4, lod_w, True)
                        if (n_tp > 200 and is_inc_w)
                        else (n_tp, round(float(last_tp[0]), 4), round(float(last_tp[1]), 4), round(float(last_tp[2]), 4), lod_w, is_inc_w)
                    )
                    if _last_trail_draw_sig_w.get(tag) != draw_sig_w:
                        _last_trail_draw_sig_w[tag] = draw_sig_w
                        p = tr_pts if (isinstance(tr_pts, np.ndarray) and tr_pts.dtype == np.float64) else np.asarray(tr_pts, dtype=np.float64)
                        if p.size > 0 and not (float(np.sum(p)) * 0.0 == 0.0):
                            p = p[np.all(np.isfinite(p), axis=1)]
                        if is_inc_w and len(p) > 120:
                            p = p[np.linspace(0, len(p) - 1, 120, dtype=np.intp)]
                        else:
                            p = decimate_drag_lod_points(p, active_drag=lod_w)
                        t_art.set_data_3d(p[:, 0], p[:, 1], p[:, 2])
                else:
                    _last_trail_draw_sig_w[tag] = None
                    t_art.set_data_3d([], [], [])
        else:
            for tag, t_art in (("calc", trail_calc), ("stm", trail_stm), ("enc", trail_enc)):
                _last_trail_draw_sig_w[tag] = None
                t_art.set_visible(False)
                t_art.set_data_3d([], [], [])
        if show_envelope.get():
            c_tr = _saved_trails.get("calc", [])
            if len(c_tr) > 0:
                pts = np.asarray(c_tr, dtype=float)
                min_xyz = np.min(pts, axis=0) - 15.0
                max_xyz = np.max(pts, axis=0) + 15.0
                x0, x1 = min_xyz[0], max_xyz[0]
                y0, y1 = min_xyz[1], max_xyz[1]
                z0, z1 = min_xyz[2], max_xyz[2]
            else:
                x0, x1, y0, y1, z0, z1 = -700.0, 700.0, -700.0, 700.0, -200.0, 1000.0
            wire = get_cached_workspace_wireframe(bounds=(x0, x1, y0, y1, z0, z1), include_cylinder=False)
            envelope_artist.set_data_3d(wire[:, 0], wire[:, 1], wire[:, 2])
        else:
            envelope_artist.set_data_3d([], [], [])
        if show_ghost.get():
            for tag, art, show_flag in (("calc", ghost_calc, show_calc), ("stm", ghost_stm, show_stm), ("enc", ghost_enc, show_enc)):
                tr = _saved_trails.get(tag, [])
                if show_flag.get() and len(tr) > 0:
                    art.set_visible(True)
                    p = tr if (isinstance(tr, np.ndarray) and tr.dtype == np.float64) else np.asarray(tr, dtype=np.float64)
                    if len(p) > 300:
                        t_dummy = np.arange(len(p), dtype=np.float64)
                        _, p = decimate_peaks(t_dummy, p, max_points=300)
                    art.set_data_3d(p[:, 0], p[:, 1], p[:, 2])
                else:
                    art.set_visible(False)
                    art.set_data_3d([], [], [])
        else:
            ghost_calc.set_visible(False)
            ghost_stm.set_visible(False)
            ghost_enc.set_visible(False)
            ghost_calc.set_data_3d([], [], [])
            ghost_stm.set_data_3d([], [], [])
            ghost_enc.set_data_3d([], [], [])
        if show_velocity.get():
            for tag, art, show_flag in (("calc", vel_calc, show_calc), ("stm", vel_stm, show_stm), ("enc", vel_enc, show_enc)):
                tr = _saved_trails.get(tag, [])
                if show_flag.get() and len(tr) >= 2:
                    art.set_visible(True)
                    p0 = tr[-1]
                    p_prev = tr[-2]
                    ts_list = _trail_timestamps.get(tag, [])
                    dt_raw = (float(ts_list[-1]) - float(ts_list[-2])) if len(ts_list) >= 2 else 0.04
                    if dt_raw <= 1e-6:
                        vx, vy, vz, speed = 0.0, 0.0, 0.0, 0.0
                    else:
                        inv_dt = 1.0 / dt_raw
                        vx = (float(p0[0]) - float(p_prev[0])) * inv_dt
                        vy = (float(p0[1]) - float(p_prev[1])) * inv_dt
                        vz = (float(p0[2]) - float(p_prev[2])) * inv_dt
                        speed = (vx * vx + vy * vy + vz * vz) ** 0.5
                    scale_v = float(getattr(win, "tcp_velocity_scale", 1.0))
                    p0x, p0y, p0z = float(p0[0]), float(p0[1]), float(p0[2])
                    art.set_data_3d([p0x, p0x + vx * scale_v], [p0y, p0y + vy * scale_v], [p0z, p0z + vz * scale_v])
                    if show_vel_gradient.get():
                        norm_speed = min(max(speed / 300.0, 0.0), 1.0)
                        art.set_color(vel_cmap(norm_speed))
                else:
                    art.set_visible(False)
                    art.set_data_3d([], [], [])
        else:
            vel_calc.set_visible(False)
            vel_stm.set_visible(False)
            vel_enc.set_visible(False)
            vel_calc.set_data_3d([], [], [])
            vel_stm.set_data_3d([], [], [])
            vel_enc.set_data_3d([], [], [])
        if show_ellipsoid.get():
            try:
                from .trajectory_legacy import tinh_jacobian
                qc = _last_angles.get("calc")
                if qc is not None and len(qc) >= 6:
                    q_arr = np.asarray(qc, dtype=float)
                    J = tinh_jacobian(np.radians(q_arr))
                    Jv = J[:3, :]
                    U, S, _ = np.linalg.svd(Jv)
                    p_tcp = fk_all(np.radians(q_arr))[-1, :3, 3]
                    from .plot_data import _ensure_geom_wire_constants
                    wire = (_ensure_geom_wire_constants() @ (U * (0.1 * S)).T) + p_tcp
                    ellipsoid_artist.set_visible(True)
                    ellipsoid_artist.set_data_3d(wire[:, 0], wire[:, 1], wire[:, 2])
                else:
                    ellipsoid_artist.set_visible(False)
                    ellipsoid_artist.set_data_3d([], [], [])
            except Exception:
                ellipsoid_artist.set_visible(False)
                ellipsoid_artist.set_data_3d([], [], [])
        else:
            ellipsoid_artist.set_visible(False)
            ellipsoid_artist.set_data_3d([], [], [])
        if show_curvature.get():
            tr = _saved_trails.get("calc", [])
            if len(tr) >= 3:
                lp_c = tr[-1]
                curv_sig_w = (len(tr), round(float(lp_c[0]), 4), round(float(lp_c[1]), 4), round(float(lp_c[2]), 4), True)
                if _hm_cache_state["curv_sig"] != curv_sig_w:
                    _hm_cache_state["curv_sig"] = curv_sig_w
                    pts = np.asarray(tr, dtype=float)
                    if len(pts) > 160:
                        pts = pts[np.linspace(0, len(pts) - 1, 160, dtype=np.intp)]
                    kappa = compute_trajectory_curvature(pts)
                    segments = np.stack([pts[:-1], pts[1:]], axis=1)
                    vmax = max(0.005, float(np.percentile(kappa, 95)) if len(kappa) > 0 else 0.01)
                    colors = curv_cmap(np.clip(kappa / vmax, 0.0, 1.0))
                    curvature_collection.set_segments(segments)
                    curvature_collection.set_color(colors)
                    curvature_collection._proj_ver = getattr(curvature_collection, "_proj_ver", 0) + 1
                curvature_collection.set_visible(True)
            else:
                _hm_cache_state["curv_sig"] = None
                curvature_collection.set_segments([])
                curvature_collection.set_visible(False)
        else:
            _hm_cache_state["curv_sig"] = None
            curvature_collection.set_segments([])
            curvature_collection.set_visible(False)
        if show_speed_heatmap.get():
            spd_tag_w = getattr(win, "speed_heatmap_robot", "calc")
            if spd_tag_w not in ("calc", "stm", "enc"):
                spd_tag_w = "calc"
            tr_spd_w = _saved_trails.get(spd_tag_w, [])
            if len(tr_spd_w) >= 2:
                lp_s = tr_spd_w[-1]
                vmax_cfg_w = getattr(win, "speed_heatmap_vmax", None)
                n_sw_full = len(tr_spd_w)
                if n_sw_full > 160:
                    spd_sig_w = (spd_tag_w, n_sw_full // 6, True, vmax_cfg_w)
                else:
                    spd_sig_w = (
                        spd_tag_w,
                        n_sw_full,
                        round(float(lp_s[0]), 4),
                        round(float(lp_s[1]), 4),
                        round(float(lp_s[2]), 4),
                        True,
                        vmax_cfg_w,
                    )
                if _hm_cache_state["speed_sig"] != spd_sig_w:
                    _hm_cache_state["speed_sig"] = spd_sig_w
                    pts_sw, ts_sw = _decimate_trail_with_timestamps(
                        tr_spd_w, _trail_timestamps.get(spd_tag_w), max_points=108
                    )
                    speeds_w = compute_tcp_speed_profile(pts_sw, timestamps=ts_sw, dt_s=0.04)
                    n_seg_w = len(speeds_w)
                    if n_seg_w > 0:
                        sb = _hm_cache_state["segs_buf"]
                        if sb is None or len(sb) < n_seg_w:
                            sb = np.empty((max(160, n_seg_w), 2, 3), dtype=np.float64)
                            _hm_cache_state["segs_buf"] = sb
                        segs_sw = sb[:n_seg_w]
                        segs_sw[:, 0, :] = pts_sw[:-1]
                        segs_sw[:, 1, :] = pts_sw[1:]
                        rb = _hm_cache_state["rgba_buf"]
                        if rb is None or len(rb) < n_seg_w:
                            rb = np.empty((max(160, n_seg_w), 4), dtype=np.float32)
                            _hm_cache_state["rgba_buf"] = rb
                        colors_sw = map_speeds_to_rgba_lut(speeds_w, vmax_mm_s=vmax_cfg_w, out=rb[:n_seg_w])
                        speed_heatmap_collection.set_segments(segs_sw)
                        speed_heatmap_collection.set_color(colors_sw)
                        speed_heatmap_collection._proj_ver = getattr(speed_heatmap_collection, "_proj_ver", 0) + 1
                    else:
                        speed_heatmap_collection.set_segments([])
                speed_heatmap_collection.set_visible(len(speed_heatmap_collection._segments3d) > 0)
            else:
                _hm_cache_state["speed_sig"] = None
                speed_heatmap_collection.set_segments([])
                speed_heatmap_collection.set_visible(False)
        else:
            _hm_cache_state["speed_sig"] = None
            speed_heatmap_collection.set_segments([])
            speed_heatmap_collection.set_visible(False)
        if show_error_hud.get():
            try:
                tcps = get_tcp_positions()
                p_c = tcps["calc"]
                p_s = tcps["stm"]
                p_e = tcps["enc"]
                dx_cs, dy_cs, dz_cs = float(p_c[0]) - float(p_s[0]), float(p_c[1]) - float(p_s[1]), float(p_c[2]) - float(p_s[2])
                dx_ce, dy_ce, dz_ce = float(p_c[0]) - float(p_e[0]), float(p_c[1]) - float(p_e[1]), float(p_c[2]) - float(p_e[2])
                dx_se, dy_se, dz_se = float(p_s[0]) - float(p_e[0]), float(p_s[1]) - float(p_e[1]), float(p_s[2]) - float(p_e[2])
                d_cs = (dx_cs * dx_cs + dy_cs * dy_cs + dz_cs * dz_cs) ** 0.5
                d_ce = (dx_ce * dx_ce + dy_ce * dy_ce + dz_ce * dz_ce) ** 0.5
                d_se = (dx_se * dx_se + dy_se * dy_se + dz_se * dz_se) ** 0.5
                nonlocal _last_hud_key_win
                hud_key = (int(d_cs * 1000.0), int(d_ce * 1000.0), int(d_se * 1000.0))
                if hud_key != _last_hud_key_win:
                    _last_hud_key_win = hud_key
                    hud_artist.set_text(
                        "ĐỘ LỆCH EUCLID TCP (mm)\n"
                        f"Lý thuyết - STM32:   {d_cs:6.3f}\n"
                        f"Lý thuyết - Encoder: {d_ce:6.3f}\n"
                        f"STM32 - Encoder:     {d_se:6.3f}"
                    )
                hud_artist.set_visible(True)
            except Exception:
                _last_hud_key_win = None
                hud_artist.set_text("")
                hud_artist.set_visible(False)
        else:
            if _last_hud_key_win is not None:
                _last_hud_key_win = None
                hud_artist.set_text("")
                hud_artist.set_visible(False)
        if show_tcp_frame.get():
            q_ori_src = (
                eff_calc if (show_calc.get() and eff_calc is not None and len(eff_calc) >= 6)
                else (eff_stm if (show_stm.get() and eff_stm is not None and len(eff_stm) >= 6)
                      else (eff_enc if (show_enc.get() and eff_enc is not None and len(eff_enc) >= 6) else None))
            )
            if q_ori_src is not None and len(q_ori_src) >= 6:
                T_tcp_6 = fk_all(np.radians(np.asarray(q_ori_src[:6], dtype=np.float64)))[-1]
                p_tcp_6 = T_tcp_6[:3, 3]
                R_tcp_6 = T_tcp_6[:3, :3]
                l_tf = float(getattr(win, "tcp_frame_length", 90.0))
                for _tf_art, _ci in ((tcp_frame_x, 0), (tcp_frame_y, 1), (tcp_frame_z, 2)):
                    _tf_art.set_visible(True)
                    _end = p_tcp_6 + l_tf * R_tcp_6[:, _ci]
                    _tf_art.set_data_3d([p_tcp_6[0], _end[0]], [p_tcp_6[1], _end[1]], [p_tcp_6[2], _end[2]])
            else:
                for _tf_art in (tcp_frame_x, tcp_frame_y, tcp_frame_z):
                    _tf_art.set_visible(False)
                    _tf_art.set_data_3d([], [], [])
        else:
            for _tf_art in (tcp_frame_x, tcp_frame_y, tcp_frame_z):
                _tf_art.set_visible(False)
                _tf_art.set_data_3d([], [], [])
        if ax.elev != saved_cam[0] or ax.azim != saved_cam[1]:
            ax.view_init(elev=saved_cam[0], azim=saved_cam[1])
        if ax.get_xlim3d() != saved_cam[2]:
            ax.set_xlim3d(saved_cam[2])
        if ax.get_ylim3d() != saved_cam[3]:
            ax.set_ylim3d(saved_cam[3])
        if ax.get_zlim3d() != saved_cam[4]:
            ax.set_zlim3d(saved_cam[4])
        if not show_envelope.get():
            if not _live_3d_blit.render_frame():
                canvas.draw_idle()
        else:
            _live_3d_blit.mark_dirty()
            canvas.draw_idle()
    _live_3d_blit = FastBlitAxisCache(
        ax, canvas,
        [robot_calc, robot_stm, robot_enc, trail_calc, trail_stm, trail_enc,
         ghost_calc, ghost_stm, ghost_enc, vel_calc, vel_stm, vel_enc,
         ellipsoid_artist, curvature_collection, speed_heatmap_collection,
         tcp_frame_x, tcp_frame_y, tcp_frame_z, hud_artist],
    )
    win.fast_cache = _live_3d_blit
    _poll_id = None
    _last_telemetry_sig = None
    def poll():
        nonlocal _poll_id, _last_telemetry_sig
        _poll_id = None
        if _closing:
            return
        try:
            if not win.winfo_exists():
                return
        except Exception:
            return
        if get_telemetry_cb is not None:
            try:
                data = get_telemetry_cb()
                if data is not None:
                    def _q_sig(q_item):
                        if q_item is None or not hasattr(q_item, "__len__"):
                            return None
                        return tuple(round(float(v), 4) for v in q_item[:6])
                    def _tr_sig(tr_group):
                        if tr_group is None or not hasattr(tr_group, "__len__"):
                            return None
                        out_s = []
                        for tr_item in tr_group[:3]:
                            if tr_item is None or not hasattr(tr_item, "__len__") or len(tr_item) == 0:
                                out_s.append((0, None))
                            else:
                                last_pt = tr_item[-1]
                                out_s.append((len(tr_item), tuple(round(float(c), 3) for c in last_pt[:3])))
                        return tuple(out_s)
                    d_len = len(data) if hasattr(data, "__len__") else 0
                    sig = (
                        d_len,
                        _q_sig(data[0]) if d_len > 0 else None,
                        _q_sig(data[1]) if d_len > 1 else None,
                        _q_sig(data[2]) if d_len > 2 else None,
                        _tr_sig(data[3]) if d_len > 3 else None,
                        (
                            bool(show_envelope.get()),
                            bool(show_ghost.get()),
                            bool(show_velocity.get()),
                            bool(show_ellipsoid.get()),
                            bool(show_curvature.get()),
                            bool(show_speed_heatmap.get()),
                            bool(show_error_hud.get()),
                            bool(show_tcp_frame.get()),
                        ),
                    )
                    if sig != _last_telemetry_sig:
                        _last_telemetry_sig = sig
                        update_view(*data)
            except Exception:
                pass
        if not _closing:
            try:
                if win.winfo_exists():
                    _poll_id = win.after(16, poll)
            except Exception:
                _poll_id = None
    _cached_tcp_views = {}
    def _cancel_win_lod():
        aid = _win_lod_state["after_id"]
        _win_lod_state["after_id"] = None
        if aid is not None:
            try:
                win.after_cancel(aid)
            except Exception:
                pass
    def _set_win_drag_lod_active(active=True):
        _cancel_win_lod()
        _win_lod_state["active"] = bool(active)
        _live_3d_blit.set_drag_fast_mode(_win_lod_state["active"])
        for _tg, _fv, _ta in (("calc", show_calc, trail_calc), ("stm", show_stm, trail_stm), ("enc", show_enc, trail_enc)):
            _last_trail_draw_sig_w.pop(_tg, None)
            _tr_p = _saved_trails.get(_tg, [])
            if bool(_fv.get()) and bool(show_tcp.get()) and len(_tr_p) > 0:
                _arr_p = _tr_p if (isinstance(_tr_p, np.ndarray) and _tr_p.dtype == np.float64) else np.asarray(_tr_p, dtype=np.float64)
                if _arr_p.size > 0 and not (float(np.sum(_arr_p)) * 0.0 == 0.0):
                    _arr_p = _arr_p[np.all(np.isfinite(_arr_p), axis=1)]
                _p_lod = decimate_drag_lod_points(_arr_p, active_drag=_win_lod_state["active"])
                _ta.set_data_3d(_p_lod[:, 0], _p_lod[:, 1], _p_lod[:, 2])
        _live_3d_blit.mark_dirty()
        if not _closing:
            if not _live_3d_blit.render_frame():
                canvas.draw_idle()
        return _get_win_drag_lod_state()
    def _get_win_drag_lod_state():
        full_n = max((len(_saved_trails.get(t, ())) for t in ("calc", "stm", "enc")), default=0)
        disp_n = 0
        for _ta in (trail_calc, trail_stm, trail_enc):
            v3d = getattr(_ta, "_verts3d", None)
            if v3d is not None and len(v3d) > 0:
                disp_n = max(disp_n, len(v3d[0]))
        return {
            "active": bool(_win_lod_state["active"]),
            "full_segments": max(0, int(full_n) - 1),
            "displayed_segments": max(0, int(disp_n) - 1),
            "threshold": DRAG_LOD_POINT_THRESHOLD,
            "max_segments": DRAG_LOD_MAX_SEGMENTS,
            "restore_ms": DRAG_LOD_RESTORE_MS,
        }
    def _win_on_press(evt):
        if getattr(evt, "inaxes", ax) is not ax and getattr(evt, "inaxes", None) is not None:
            return
        _win_lod_state["down"] = True
        _cancel_win_lod()
    def _win_on_motion(_evt):
        if not _win_lod_state["down"]:
            return
        max_pts_w = max((len(_saved_trails.get(t, ())) for t in ("calc", "stm", "enc")), default=0)
        if max_pts_w > DRAG_LOD_POINT_THRESHOLD and not _win_lod_state["active"]:
            _set_win_drag_lod_active(True)
    def _win_on_release(_evt):
        _win_lod_state["down"] = False
        if _win_lod_state["active"]:
            _cancel_win_lod()
            try:
                _win_lod_state["after_id"] = win.after(DRAG_LOD_RESTORE_MS, lambda: _set_win_drag_lod_active(False))
                return
            except Exception:
                pass
            _set_win_drag_lod_active(False)
    try:
        _cb_cids.append(canvas.mpl_connect("button_press_event", _win_on_press))
        _cb_cids.append(canvas.mpl_connect("motion_notify_event", _win_on_motion))
        _cb_cids.append(canvas.mpl_connect("button_release_event", _win_on_release))
    except Exception:
        pass
    def on_close_robot():
        nonlocal _closing, _poll_id
        if _closing:
            return
        _closing = True
        _cancel_win_lod()
        if _poll_id is not None:
            try:
                win.after_cancel(_poll_id)
            except Exception:
                pass
            _poll_id = None
        _cached_tcp_views.clear()
        _saved_trails.clear()
        _last_angles.clear()
        try:
            _live_3d_blit.close()
        except Exception:
            pass
        try:
            curvature_collection.set_segments([])
            speed_heatmap_collection.set_segments([])
            for _art in (robot_calc, robot_stm, robot_enc, trail_calc, trail_stm, trail_enc, ghost_calc, ghost_stm, ghost_enc, vel_calc, vel_stm, vel_enc, ellipsoid_artist, tcp_frame_x, tcp_frame_y, tcp_frame_z):
                _art.set_data_3d([], [], [])
        except Exception:
            pass
        _teardown_mpl_tk_widgets(canvas, toolbar, _cb_cids, ax3d=ax)
        try:
            ax.cla()
        except Exception:
            pass
        _close_mpl_figure(fig)
        try:
            _orig_destroy_robot()
        except Exception:
            pass
        gc.collect(0)
    _orig_destroy_robot = win.destroy
    win.protocol("WM_DELETE_WINDOW", on_close_robot)
    win.destroy = on_close_robot
    if get_telemetry_cb is not None:
        poll()
    else:
        canvas.draw_idle()
    def get_tcp_positions():
        res = {}
        for tag in ("calc", "stm", "enc"):
            q_val = _last_angles.get(tag)
            if q_val is not None:
                q_key = tuple(q_val)
                cached = _cached_tcp_views.get(tag)
                if cached is not None and cached[0] == q_key:
                    tcp = cached[1]
                else:
                    tcp = fk_tcp_batch(np.radians(np.asarray(q_val[:6], dtype=np.float64)[None, :]))[0]
                    _cached_tcp_views[tag] = (q_key, tcp)
                res[tag] = tuple(np.round(tcp, 4).tolist())
            else:
                res[tag] = (0.0, 0.0, 0.0)
        return res
    def export_tcp_trail_csv(robot_type, filepath):
        pts = np.asarray(_saved_trails.get(robot_type, []), dtype=float)
        if len(pts) < 1:
            return False
        import csv
        try:
            with open(filepath, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(["x_mm", "y_mm", "z_mm"])
                writer.writerows(pts[:, :3])
            return True
        except (OSError, ValueError):
            return False
    def get_workspace_envelope(robot_type="calc"):
        pts = np.asarray(_saved_trails.get(robot_type, []), dtype=float)
        if len(pts) == 0:
            return None
        if pts.ndim == 2:
            pts = pts[np.isfinite(pts).all(axis=1)]
            if len(pts) == 0:
                return None
        min_xyz = np.min(pts, axis=0)
        max_xyz = np.max(pts, axis=0)
        return (float(min_xyz[0]), float(max_xyz[0]),
                float(min_xyz[1]), float(max_xyz[1]),
                float(min_xyz[2]), float(max_xyz[2]))
    def export_all_models_csv(filepath):
        max_len = max(len(_saved_trails["calc"]), len(_saved_trails["stm"]), len(_saved_trails["enc"]))
        if max_len == 0:
            return False
        import csv
        try:
            with open(filepath, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(["step", "x_calc", "y_calc", "z_calc", "x_stm", "y_stm", "z_stm", "x_enc", "y_enc", "z_enc"])
                for idx in range(max_len):
                    row = [idx]
                    for tag in ("calc", "stm", "enc"):
                        tr = _saved_trails[tag]
                        if idx < len(tr):
                            row.extend(tr[idx][:3])
                        else:
                            row.extend([np.nan, np.nan, np.nan])
                    writer.writerow(row)
            return True
        except (OSError, ValueError):
            return False
    def get_ghost_deviation_stats():
        c_tr = np.asarray(_saved_trails.get("calc", []), dtype=float)
        s_tr = np.asarray(_saved_trails.get("stm", []), dtype=float)
        e_tr = np.asarray(_saved_trails.get("enc", []), dtype=float)
        c_ts = np.asarray(_trail_timestamps.get("calc", []), dtype=float).ravel()
        s_ts = np.asarray(_trail_timestamps.get("stm", []), dtype=float).ravel()
        e_ts = np.asarray(_trail_timestamps.get("enc", []), dtype=float).ravel()
        res = {
            "calc_vs_stm": {"points": 0, "current_dev_mm": 0.0, "max_dev_mm": 0.0, "mean_dev_mm": 0.0, "rms_dev_mm": 0.0},
            "calc_vs_enc": {"points": 0, "current_dev_mm": 0.0, "max_dev_mm": 0.0, "mean_dev_mm": 0.0, "rms_dev_mm": 0.0},
            "stm_vs_calc": {"points": 0, "current_dev_mm": 0.0, "max_dev_mm": 0.0, "mean_dev_mm": 0.0, "rms_dev_mm": 0.0},
            "enc_vs_calc": {"points": 0, "current_dev_mm": 0.0, "max_dev_mm": 0.0, "mean_dev_mm": 0.0, "rms_dev_mm": 0.0},
        }
        def _clean_time_series(pts_arr, t_arr):
            if len(pts_arr) < 2 or len(t_arr) != len(pts_arr):
                return None, None
            fin_mask = np.isfinite(t_arr) & np.all(np.isfinite(pts_arr), axis=1)
            if int(np.sum(fin_mask)) < 2:
                return None, None
            t_f = t_arr[fin_mask]
            p_f = pts_arr[fin_mask]
            run_max = np.maximum.accumulate(t_f)
            keep = np.concatenate(([True], t_f[1:] > run_max[:-1] + 1e-9))
            t_c = t_f[keep]
            p_c = p_f[keep]
            if len(t_c) < 2 or float(t_c[-1] - t_c[0]) <= 1e-9:
                return None, None
            return t_c, p_c

        def _calc_pair_stats(ref_pts, ref_t, cmp_pts, cmp_t):
            n_min = min(len(ref_pts), len(cmp_pts))
            if n_min == 0:
                return None
            ref_u, ref_pts_u = _clean_time_series(ref_pts, ref_t)
            cmp_u, cmp_pts_u = _clean_time_series(cmp_pts, cmp_t)
            if ref_u is not None and cmp_u is not None:
                t_lo = max(float(ref_u[0]), float(cmp_u[0]))
                t_hi = min(float(ref_u[-1]), float(cmp_u[-1]))
                if t_hi > t_lo + 1e-9:
                    mask_t = (cmp_u >= t_lo - 1e-12) & (cmp_u <= t_hi + 1e-12)
                    t_eval = cmp_u[mask_t]
                    cmp_sub = cmp_pts_u[mask_t]
                    if len(t_eval) >= 1:
                        ref_interp = np.column_stack([
                            np.interp(t_eval, ref_u, ref_pts_u[:, col])
                            for col in range(min(3, ref_pts_u.shape[1]))
                        ])
                        diffs = np.linalg.norm(ref_interp - cmp_sub[:, :ref_interp.shape[1]], axis=1)
                        return {
                            "points": int(len(diffs)),
                            "current_dev_mm": float(diffs[-1]),
                            "max_dev_mm": float(np.max(diffs)),
                            "mean_dev_mm": float(np.mean(diffs)),
                            "rms_dev_mm": float(np.sqrt(np.mean(diffs ** 2))),
                        }
            return {
                "points": 0,
                "current_dev_mm": 0.0,
                "max_dev_mm": 0.0,
                "mean_dev_mm": 0.0,
                "rms_dev_mm": 0.0,
            }
        st_s = _calc_pair_stats(c_tr, c_ts, s_tr, s_ts)
        if st_s is not None:
            res["calc_vs_stm"] = st_s
            res["stm_vs_calc"] = dict(st_s)
        st_e = _calc_pair_stats(c_tr, c_ts, e_tr, e_ts)
        if st_e is not None:
            res["calc_vs_enc"] = st_e
            res["enc_vs_calc"] = dict(st_e)
        return res
    def get_tcp_velocity_vector(robot_type="calc", dt_s=None):
        tr = _saved_trails.get(robot_type, [])
        if len(tr) < 2:
            return {"vx_mm_s": 0.0, "vy_mm_s": 0.0, "vz_mm_s": 0.0, "speed_mm_s": 0.0, "vector": (0.0, 0.0, 0.0)}
        p0 = np.asarray(tr[-1], dtype=float)
        p_prev = np.asarray(tr[-2], dtype=float)
        if dt_s is None:
            ts_list = _trail_timestamps.get(robot_type, [])
            dt_eff = (float(ts_list[-1]) - float(ts_list[-2])) if len(ts_list) >= 2 else 0.04
        else:
            dt_eff = float(dt_s)
        if dt_eff <= 1e-6:
            return {"vx_mm_s": 0.0, "vy_mm_s": 0.0, "vz_mm_s": 0.0, "speed_mm_s": 0.0, "vector": (0.0, 0.0, 0.0)}
        v = (p0 - p_prev) / dt_eff
        speed = float(np.linalg.norm(v))
        return {
            "vx_mm_s": float(v[0]),
            "vy_mm_s": float(v[1]),
            "vz_mm_s": float(v[2]),
            "speed_mm_s": speed,
            "vector": (float(v[0]), float(v[1]), float(v[2])),
        }
    def get_manipulability_axes(robot_type="calc"):
        from .trajectory_legacy import tinh_jacobian
        qc = _last_angles.get(robot_type)
        if qc is None or len(qc) < 6:
            return {"sigma": (0.0, 0.0, 0.0), "axes_lengths": (0.0, 0.0, 0.0), "yoshikawa_index": 0.0, "condition_number": 1.0}
        q_arr = np.asarray(qc, dtype=float)
        J = tinh_jacobian(np.radians(q_arr))
        Jv = J[:3, :]
        U, S, _ = np.linalg.svd(Jv)
        w = float(np.prod(S))
        cond = float(S[0] / max(1e-9, S[2]))
        return {
            "sigma": (float(S[0]), float(S[1]), float(S[2])),
            "axes_lengths": (float(S[0]), float(S[1]), float(S[2])),
            "yoshikawa_index": w,
            "condition_number": cond,
        }
    def get_curvature_values(robot_type="calc"):
        tr = _saved_trails.get(robot_type, [])
        if len(tr) < 3:
            return {"points_count": len(tr), "max_curvature": 0.0, "mean_curvature": 0.0, "curvature_array": []}
        pts = np.asarray(tr, dtype=float)
        kappa = compute_trajectory_curvature(pts)
        return {
            "points_count": len(pts),
            "max_curvature": float(np.max(kappa)) if len(kappa) > 0 else 0.0,
            "mean_curvature": float(np.mean(kappa)) if len(kappa) > 0 else 0.0,
            "curvature_array": kappa.tolist(),
        }
    def get_joint_angle_columns():
        def _finite_6(seq):
            res = []
            for i in range(6):
                v = float(seq[i]) if seq is not None and len(seq) > i else 0.0
                res.append(v if v == v and abs(v) != float("inf") else 0.0)
            return tuple(res)
        return {
            "calc": _finite_6(_last_angles.get("calc")),
            "stm": _finite_6(_last_angles.get("stm")),
            "enc": _finite_6(_last_angles.get("enc")),
        }
    def get_joint_angles_table():
        cols = get_joint_angle_columns()
        return [
            {
                "joint": i + 1,
                "label": f"θ{i + 1}",
                "calc_deg": cols["calc"][i],
                "stm_deg": cols["stm"][i],
                "enc_deg": cols["enc"][i],
            }
            for i in range(6)
        ]
    def set_model_visibility(robot_type, visible):
        key = str(robot_type).lower()
        vis = bool(visible)
        if key in ("calc", "ly_thuyet", "theory", "tinh_toan", "1"):
            show_calc.set(vis)
        elif key in ("stm", "xung_stm32", "stm32", "pulse", "2"):
            show_stm.set(vis)
        elif key in ("enc", "encoder", "3"):
            show_enc.set(vis)
        else:
            raise ValueError(f"Loại robot không hợp lệ: {robot_type}")
        update_view()
    def get_model_visible(robot_type):
        key = str(robot_type).lower()
        if key in ("calc", "ly_thuyet", "theory", "tinh_toan", "1"):
            return bool(show_calc.get())
        if key in ("stm", "xung_stm32", "stm32", "pulse", "2"):
            return bool(show_stm.get())
        if key in ("enc", "encoder", "3"):
            return bool(show_enc.get())
        raise ValueError(f"Loại robot không hợp lệ: {robot_type}")
    def get_active_visibility():
        return {
            "calc": bool(show_calc.get()),
            "stm": bool(show_stm.get()),
            "enc": bool(show_enc.get()),
        }
    win.ax = ax
    win.fig = fig
    win.canvas = canvas
    win.robot_artists = {"calc": robot_calc, "stm": robot_stm, "enc": robot_enc}
    win.trail_artists = {"calc": trail_calc, "stm": trail_stm, "enc": trail_enc}
    win.update_view = update_view
    win.update_pose = update_view
    win.set_poses = update_view
    win.set_model_visibility = set_model_visibility
    win.set_model_visible = set_model_visibility
    win.set_visibility = set_model_visibility
    win.get_model_visible = get_model_visible
    win.get_active_visibility = get_active_visibility
    win.set_preset_view = set_preset_view
    win.reset_view = reset_view
    win.reset_camera_view = reset_view
    win.get_matlab_view = lambda: (ax.elev, ax.azim)
    win.clear_trails = on_clear_trails
    win.get_tcp_positions = get_tcp_positions
    win.get_joint_angle_columns = get_joint_angle_columns
    win.get_joint_angles_table = get_joint_angles_table
    win.set_drag_lod_active = _set_win_drag_lod_active
    win.get_drag_lod_state = _get_win_drag_lod_state
    win.joint_labels = joint_labels
    win.export_tcp_trail_csv = export_tcp_trail_csv
    win.get_workspace_envelope = get_workspace_envelope
    win.export_all_models_csv = export_all_models_csv
    win.set_show_envelope = lambda val: (show_envelope.set(bool(val)), update_view())
    win.get_show_envelope = lambda: show_envelope.get()
    win.set_show_ghost = lambda val: (show_ghost.set(bool(val)), update_view())
    win.get_show_ghost = lambda: show_ghost.get()
    win.get_ghost_deviation_stats = get_ghost_deviation_stats
    win.set_show_tcp_velocity = lambda val: (show_velocity.set(bool(val)), update_view())
    win.get_show_tcp_velocity = lambda: show_velocity.get()
    win.get_tcp_velocity_vector = get_tcp_velocity_vector
    win.set_velocity_gradient_mode = lambda val: (show_vel_gradient.set(bool(val)), update_view())
    win.get_velocity_gradient_mode = lambda: show_vel_gradient.get()
    win.set_show_manipulability_ellipsoid = lambda val: (show_ellipsoid.set(bool(val)), update_view())
    win.get_show_manipulability_ellipsoid = lambda: show_ellipsoid.get()
    win.get_manipulability_axes = get_manipulability_axes
    win.set_show_curvature_heatmap = lambda val: (show_curvature.set(bool(val)), update_view())
    win.get_show_curvature_heatmap = lambda: show_curvature.get()
    win.get_curvature_values = get_curvature_values
    win.speed_heatmap_vmax = None
    win.speed_heatmap_robot = "calc"
    win.speed_heatmap_collection = speed_heatmap_collection
    def set_show_speed_heatmap_win(enable=True, vmax_mm_s=None, robot_type="calc"):
        key = str(robot_type).lower() if robot_type is not None else "calc"
        win.speed_heatmap_robot = "calc" if key in ("calc", "ly_thuyet", "theory", "tinh_toan", "1") else (
            "stm" if key in ("stm", "xung_stm32", "stm32", "pulse", "2") else "enc"
        )
        win.speed_heatmap_vmax = float(vmax_mm_s) if (vmax_mm_s is not None and float(vmax_mm_s) > 0.0) else None
        _hm_cache_state["speed_sig"] = None
        show_speed_heatmap.set(bool(enable))
        update_view()
    def get_tcp_speed_heatmap_values_win(robot_type=None, dt_s=0.04):
        key = str(robot_type).lower() if robot_type is not None else getattr(win, "speed_heatmap_robot", "calc")
        tag = "calc" if key in ("calc", "ly_thuyet", "theory", "tinh_toan", "1") else (
            "stm" if key in ("stm", "xung_stm32", "stm32", "pulse", "2") else "enc"
        )
        tr = _saved_trails.get(tag, [])
        if len(tr) < 2:
            return {"points_count": len(tr), "min_speed_mm_s": 0.0, "max_speed_mm_s": 0.0, "mean_speed_mm_s": 0.0, "speed_array": []}
        pts = np.asarray(tr, dtype=np.float64)
        speeds = compute_tcp_speed_profile(pts, timestamps=_trail_timestamps.get(tag), dt_s=dt_s)
        if len(speeds) == 0:
            return {"points_count": len(pts), "min_speed_mm_s": 0.0, "max_speed_mm_s": 0.0, "mean_speed_mm_s": 0.0, "speed_array": []}
        return {
            "points_count": int(len(pts)),
            "min_speed_mm_s": float(np.min(speeds)),
            "max_speed_mm_s": float(np.max(speeds)),
            "mean_speed_mm_s": float(np.mean(speeds)),
            "speed_array": speeds.tolist(),
        }
    win.set_show_speed_heatmap = set_show_speed_heatmap_win
    win.set_show_tcp_speed_heatmap = set_show_speed_heatmap_win
    win.get_show_speed_heatmap = lambda: bool(show_speed_heatmap.get())
    win.get_show_tcp_speed_heatmap = win.get_show_speed_heatmap
    win.get_tcp_speed_heatmap_values = get_tcp_speed_heatmap_values_win
    win.get_speed_heatmap_values = get_tcp_speed_heatmap_values_win
    def set_trajectory(calc_pts=None, stm_pts=None, enc_pts=None, dt_s=0.04, trail_times=None, *, calc_trail=None, stm_trail=None, enc_trail=None):
        if calc_pts is None and calc_trail is not None:
            calc_pts = calc_trail
        if stm_pts is None and stm_trail is not None:
            stm_pts = stm_trail
        if enc_pts is None and enc_trail is not None:
            enc_pts = enc_trail
        now_mono = time.monotonic()
        dt_step = float(dt_s)
        batch_lens = [len(p_in) for p_in in (calc_pts, stm_pts, enc_pts) if p_in is not None and len(p_in) > 0]
        max_n = max(batch_lens) if batch_lens else 0
        t_origin = now_mono - max(0, max_n - 1) * max(0.0, dt_step)
        for idx_tag, (tag, pts_in) in enumerate((("calc", calc_pts), ("stm", stm_pts), ("enc", enc_pts))):
            if pts_in is not None:
                _last_trail_ingest_sig_w.pop(tag, None)
                _last_trail_draw_sig_w.pop(tag, None)
                _hm_cache_state["speed_sig"] = None
                _hm_cache_state["curv_sig"] = None
                pts_list = np.asarray(pts_in, dtype=float).reshape((-1, 3)).tolist()
                _saved_trails[tag] = pts_list
                n_pts = len(pts_list)
                ts_override = _extract_tag_timestamps(trail_times, tag, idx_tag, n_pts)
                if ts_override is not None:
                    _trail_timestamps[tag] = ts_override
                else:
                    _trail_timestamps[tag] = [t_origin + idx * dt_step for idx in range(n_pts)]
        update_view()
    def _compute_hud_errors():
        tcps = get_tcp_positions()
        p_c = np.asarray(tcps["calc"], dtype=float)
        p_s = np.asarray(tcps["stm"], dtype=float)
        p_e = np.asarray(tcps["enc"], dtype=float)
        return {
            "calc_stm_mm": float(np.linalg.norm(p_c - p_s)),
            "calc_enc_mm": float(np.linalg.norm(p_c - p_e)),
            "stm_enc_mm": float(np.linalg.norm(p_s - p_e)),
        }
    win.set_trajectory = set_trajectory
    win.set_trails = set_trajectory
    win.set_show_error_hud = lambda val: (show_error_hud.set(bool(val)), update_view())
    win.get_show_error_hud = lambda: show_error_hud.get()
    win.get_hud_errors = _compute_hud_errors
    win.tcp_frame_length = 90.0
    def set_show_tcp_frame(enable=True, axis_length_mm=90.0):
        win.tcp_frame_length = max(10.0, float(axis_length_mm))
        show_tcp_frame.set(bool(enable))
        update_view()
    def get_tcp_orientation(robot_type="calc"):
        key = str(robot_type).lower()
        tag = "calc" if key in ("calc", "ly_thuyet", "theory", "1") else ("stm" if key in ("stm", "xung_stm32", "pulse", "2") else "enc")
        q_val = _last_angles.get(tag)
        if q_val is None or len(q_val) < 6:
            q_val = (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
        R = fk_all(np.radians(np.asarray(q_val[:6], dtype=np.float64)))[-1, :3, :3]
        cy = math.hypot(float(R[0, 0]), float(R[1, 0]))
        if cy < 1e-6:
            pitch = math.copysign(math.pi * 0.5, -float(R[2, 0]))
            yaw = 0.0
            roll = math.atan2(-float(R[1, 2]), float(R[1, 1]))
        else:
            pitch = math.atan2(-float(R[2, 0]), cy)
            roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
            yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
        return {"rot_matrix": R.copy(), "roll_deg": math.degrees(roll), "pitch_deg": math.degrees(pitch), "yaw_deg": math.degrees(yaw)}
    def get_tcp_pose(robot_type="calc"):
        pos = get_tcp_positions()
        key = str(robot_type).lower()
        tag = "calc" if key in ("calc", "ly_thuyet", "theory", "1") else ("stm" if key in ("stm", "xung_stm32", "pulse", "2") else "enc")
        p = pos[tag]
        ori = get_tcp_orientation(tag)
        return {"x_mm": float(p[0]), "y_mm": float(p[1]), "z_mm": float(p[2]), "roll_deg": float(ori["roll_deg"]), "pitch_deg": float(ori["pitch_deg"]), "yaw_deg": float(ori["yaw_deg"])}
    def set_robot3d_motion_mode_info(info=None):
        from .plot_data import format_motion_mode_badge
        txt = format_motion_mode_badge(info) if info is not None else ""
        robot3d_mode_badge_var.set(txt)
        return txt
    win.set_motion_mode_info = set_robot3d_motion_mode_info
    win.set_show_tcp_frame = set_show_tcp_frame
    win.get_show_tcp_frame = lambda: (bool(show_tcp_frame.get()), float(win.tcp_frame_length))
    win.get_tcp_orientation = get_tcp_orientation
    win.get_tcp_pose = get_tcp_pose
    return win
def _extract_times(payload):
    if isinstance(payload, dict):
        for k in ("times", "t_plan", "t_calc", "calc_times", "t_stm", "stm_times", "t_enc", "enc_times"):
            v = payload.get(k)
            if v is not None:
                return v
        return None
    if isinstance(payload, (tuple, list)) and len(payload) > 0:
        return payload[0]
    return None
def _compute_dpi_safe_geometry(root, base_w=1180, base_h=780, off_x=32, off_y=28):
    try:
        dpi_val = float(root.winfo_fpixels("1i"))
        dpi_scale = max(1.0, min(1.5, dpi_val / 96.0)) if (math.isfinite(dpi_val) and dpi_val > 0.0) else 1.0
    except Exception:
        dpi_scale = 1.0
    try:
        sw = max(800, int(root.winfo_screenwidth()))
        sh = max(600, int(root.winfo_screenheight()))
    except Exception:
        sw, sh = 1366, 768
    w = min(sw - 36, int(round(base_w * dpi_scale)))
    h = min(sh - 64, int(round(base_h * dpi_scale)))
    x = min(off_x, max(4, sw - w - 16))
    y = min(off_y, max(4, sh - h - 40))
    return f"{w}x{h}+{x}+{y}"
def _is_shift_event(event):
    if "shift" in str(getattr(event, "key", "") or "").lower():
        return True
    gui_ev = getattr(event, "guiEvent", None)
    try:
        return bool(int(getattr(gui_ev, "state", 0) or 0) & 0x0001)
    except Exception:
        return False
def _attach_matlab_data_cursor(win, dothi, *, is_cartesian=False, status_var=None, enabled_var=None, pan_state=None, custom_axes_meta=None):
    canvas = getattr(dothi, "canvas", None)
    if canvas is None:
        return None
    if custom_axes_meta is not None:
        sub_items = list(dothi.axes.items()) if isinstance(dothi.axes, dict) else [(i, dothi.axes[i]) for i in range(len(dothi.axes))]
    elif is_cartesian:
        sub_items = list(dothi.axes.items())
    else:
        sub_items = [(i, dothi.axes[i]) for i in range(len(dothi.axes))]
    ax_to_key = {ax: key for key, ax in sub_items}
    hint_default = "Di chuột lên đường vẽ để bắt điểm  |  Shift+Click hoặc Chuột phải: Ghim điểm  |  Cuộn: Zoom  |  Kéo trái: Pan  |  Double-click / R: Reset"
    if status_var is not None:
        try:
            status_var.set(hint_default)
        except Exception:
            pass
    hover_pool = {}
    def _cur_fs(ax_ref):
        try:
            fig_r = ax_ref.figure
            return max(0.58, min(1.0, float(fig_r.get_figwidth()) / 11.4, float(fig_r.get_figheight()) / 5.6))
        except Exception:
            return 1.0
    for _, ax in sub_items:
        fs_h = _cur_fs(ax)
        vl = ax.axvline(0.0, color="#64748B", ls=":", lw=0.9, alpha=0.80, zorder=15, visible=False, animated=True)
        hl = ax.axhline(0.0, color="#64748B", ls=":", lw=0.9, alpha=0.80, zorder=15, visible=False, animated=True)
        mk, = ax.plot([], [], marker="o", markersize=6.0 * fs_h + 0.5, markerfacecolor="#2563EB", markeredgecolor="#FFFFFF", markeredgewidth=1.4, linestyle="None", zorder=16, visible=False, scalex=False, scaley=False, animated=True)
        try:
            ax.ignore_existing_data_limits = True
        except Exception:
            pass
        ann = ax.annotate(
            "", xy=(0.0, 0.0), xytext=(12, 12), textcoords="offset points",
            fontsize=7.6 * fs_h, fontfamily="Segoe UI", color="#FFFFFF",
            bbox=dict(boxstyle="round,pad=0.32", facecolor="#0F172A", edgecolor="#2563EB", linewidth=1.1, alpha=0.94),
            zorder=17, visible=False, animated=True,
        )
        ax._hover_cursor_artists = (vl, hl, mk, ann)
        ax._pinned_cursor_artists = []
        hover_pool[ax] = (vl, hl, mk, ann)
    pinned_records = []
    pinned_artists = []
    win._pinned_records = pinned_records
    win._pinned_artists = pinned_artists
    _last_hover = {"t": 0.0, "active_ax": None, "snap": None}
    def _get_custom_meta(sub_key):
        if custom_axes_meta is None:
            return None
        m_v = custom_axes_meta(sub_key) if callable(custom_axes_meta) else custom_axes_meta.get(sub_key)
        return m_v if isinstance(m_v, dict) else {}
    def _get_y_unit(sub_key):
        if custom_axes_meta is not None:
            return str((_get_custom_meta(sub_key) or {}).get("y_unit", ""))
        if is_cartesian:
            is_rpy = str(getattr(dothi, "display_space", "xyz")).strip().lower() == "rpy"
            if is_rpy:
                return {"vi_tri": "°", "van_toc": "°/s", "gia_toc": "°/s²"}.get(sub_key, "°")
            return {"vi_tri": "mm", "van_toc": "mm/s", "gia_toc": "mm/s²"}.get(sub_key, "mm")
        m = str(getattr(dothi, "che_do", "vi_tri") or "vi_tri").strip().lower()
        return {"vi_tri": "°", "van_toc": "°/s", "gia_toc": "°/s²"}.get(m, "°")
    def _iter_candidate_lines(ax, sub_key):
        if custom_axes_meta is not None:
            skip_ids = {id(a) for a in hover_pool.get(ax, ())} | {id(a) for a in (getattr(ax, "_pinned_cursor_artists", ()) or ())}
            for ln in ax.get_lines():
                if id(ln) in skip_ids or not ln.get_visible():
                    continue
                lbl = str(ln.get_label() or "")
                if not lbl or lbl.startswith("_"):
                    continue
                yield sub_key, lbl, ln
            return
        if is_cartesian:
            is_rpy = str(getattr(dothi, "display_space", "xyz")).strip().lower() == "rpy"
            comp_names = (
                {"vi_tri": {"x": "Roll", "y": "Pitch", "z": "Yaw", "tangential": "Tổng góc"},
                 "van_toc": {"x": "dRoll/dt", "y": "dPitch/dt", "z": "dYaw/dt", "tangential": "|ω_rpy|"},
                 "gia_toc": {"x": "ddRoll", "y": "ddPitch", "z": "ddYaw", "tangential": "|α_rpy|"}}
                if is_rpy else
                {"vi_tri": {"x": "X", "y": "Y", "z": "Z", "tangential": "Cung s"},
                 "van_toc": {"x": "vx", "y": "vy", "z": "vz", "tangential": "|V_tcp|"},
                 "gia_toc": {"x": "ax", "y": "ay", "z": "az", "tangential": "|A_tcp|"}}
            ).get(sub_key, {})
            for src_lbl, src_map in (("Lý thuyết", dothi.lines), ("STM32", getattr(dothi, "stm_lines", {})), ("Encoder", getattr(dothi, "enc_lines", {}))):
                t_map = src_map.get(sub_key, {}) if isinstance(src_map, dict) else {}
                for comp in ("x", "y", "z", "tangential"):
                    ln = t_map.get(comp)
                    if ln is not None and ln.get_visible():
                        yield sub_key, f"{comp_names.get(comp, comp)} ({src_lbl})", ln
        else:
            is_comb = bool(getattr(dothi, "combine_axes", False) or getattr(dothi, "selected_joint", None) == "combined")
            src_names = {"calc": "Lý thuyết", "stm": "STM32", "enc": "Encoder"}
            j_list = [j for j in range(6) if dothi.subplot_visible[j]] if is_comb else [sub_key]
            for j in j_list:
                l_map = dothi.lines.get(j, {})
                for tag in ("calc", "stm", "enc"):
                    ln = l_map.get(tag)
                    if ln is not None and ln.get_visible() and dothi.single_line_visible[j].get(tag, True):
                        yield j, f"Khớp {j+1} · {src_names[tag]}", ln
    def _find_nearest_point(ax, event, max_px=28.0):
        sub_key = ax_to_key.get(ax)
        if sub_key is None or not ax.get_visible():
            return None
        ex = getattr(event, "x", None)
        ey = getattr(event, "y", None)
        if ex is None or ey is None:
            return None
        ex, ey = float(ex), float(ey)
        x0, x1 = ax.get_xlim()
        y0, y1 = ax.get_ylim()
        dx_span = x1 - x0
        dy_span = y1 - y0
        if abs(dx_span) < 1e-12 or abs(dy_span) < 1e-12:
            return None
        bbox = ax.bbox
        bw = float(bbox.width)
        bh = float(bbox.height)
        if bw < 2.0 or bh < 2.0:
            return None
        bx0, by0 = float(bbox.x0), float(bbox.y0)
        sx = bw / dx_span
        sy = bh / dy_span
        x_lo, x_hi = (x0, x1) if x0 <= x1 else (x1, x0)
        best_d2 = float(max_px) ** 2
        best_res = None
        for real_sub_key, lbl, ln in _iter_candidate_lines(ax, sub_key):
            xd = ln.get_xdata()
            yd = ln.get_ydata()
            if xd is None or yd is None or len(xd) == 0 or len(yd) == 0:
                continue
            xa = np.asarray(xd, dtype=np.float64)
            ya = np.asarray(yd, dtype=np.float64)
            n = min(len(xa), len(ya))
            if n == 0:
                continue
            xa, ya = xa[:n], ya[:n]
            fin = np.isfinite(xa) & np.isfinite(ya) & (xa >= x_lo) & (xa <= x_hi)
            if not np.any(fin):
                continue
            xf = xa[fin]
            yf = ya[fin]
            px = bx0 + (xf - x0) * sx
            py = by0 + (yf - y0) * sy
            d2 = (px - ex) ** 2 + (py - ey) ** 2
            k = int(np.argmin(d2))
            if float(d2[k]) <= best_d2:
                best_d2 = float(d2[k])
                c_meta = _get_custom_meta(real_sub_key) or {}
                best_res = {
                    "sub_key": real_sub_key,
                    "ax": ax,
                    "label": lbl,
                    "color": str(ln.get_color() or "#0284c7"),
                    "x": float(xf[k]),
                    "y": float(yf[k]),
                    "px": float(px[k]),
                    "py": float(py[k]),
                    "unit": _get_y_unit(real_sub_key),
                    "x_name": str(c_meta.get("x_name", "t")),
                    "x_unit": str(c_meta.get("x_unit", "s")),
                }
        return best_res
    def _calc_tip_offset(ax, px, py):
        bbox = ax.bbox
        scale = float(ax.figure.get_dpi() or 100.0) / 100.0 if ax.figure is not None else 1.0
        tip_w_px = 175.0 * scale
        tip_h_px = 58.0 * scale
        pad_px = 14.0 * scale
        flip_x = (px + pad_px + tip_w_px) > float(bbox.x1)
        if flip_x and (px - pad_px - tip_w_px) < float(bbox.x0):
            flip_x = (px - float(bbox.x0)) >= (float(bbox.x1) - px)
        flip_y = (py + pad_px + tip_h_px) > float(bbox.y1)
        if flip_y and (py - pad_px - tip_h_px) < float(bbox.y0):
            flip_y = (py - float(bbox.y0)) >= (float(bbox.y1) - py)
        ox = -12 if flip_x else 12
        oy = -12 if flip_y else 12
        ha = "right" if flip_x else "left"
        va = "top" if flip_y else "bottom"
        return (ox, oy), ha, va
    def _hide_hover(redraw=False):
        changed = False
        for vl, hl, mk, ann in hover_pool.values():
            for art in (vl, hl, mk, ann):
                if art.get_visible():
                    art.set_visible(False)
                    changed = True
        _last_hover["active_ax"] = None
        _last_hover["snap"] = None
        if status_var is not None and changed:
            try:
                status_var.set(hint_default)
            except Exception:
                pass
        if redraw and changed and dothi.canvas is not None:
            dothi.canvas.draw_idle()
    placed_pin_boxes = []
    def _rate_unit(unit):
        u = str(unit or "").strip()
        return {
            "°": "°/s",
            "°/s": "°/s²",
            "°/s²": "°/s³",
            "mm": "mm/s",
            "mm/s": "mm/s²",
            "mm/s²": "mm/s³",
        }.get(u, f"{u}/s" if u else "/s")
    def _cur_mode_space():
        return (
            str(getattr(dothi, "che_do", "vi_tri") or "vi_tri").strip().lower(),
            str(getattr(dothi, "display_space", "xyz") or "xyz").strip().lower(),
        )
    def _find_prev_pin_same_sub(sub_key, rec_list):
        cur_m, cur_sp = _cur_mode_space()
        for r_prev in reversed(rec_list):
            if (
                r_prev.get("sub_key") == sub_key
                and r_prev.get("mode", cur_m) == cur_m
                and r_prev.get("space", cur_sp) == cur_sp
            ):
                return r_prev
        return None
    def _draw_pinned_record(rec, idx_num, prev_rec=None):
        sub_key = rec["sub_key"]
        if custom_axes_meta is not None:
            ax = dothi.axes.get(sub_key) if isinstance(dothi.axes, dict) else (dothi.axes[sub_key] if 0 <= sub_key < len(dothi.axes) else None)
        elif is_cartesian:
            ax = dothi.axes.get(sub_key)
        else:
            is_comb = bool(getattr(dothi, "combine_axes", False) or getattr(dothi, "selected_joint", None) == "combined")
            ax = dothi.axes[dothi._primary_visible_axis_index()] if is_comb else (dothi.axes[sub_key] if 0 <= sub_key < len(dothi.axes) else None)
        if ax is None or not ax.get_visible():
            return
        x_v, y_v, col, unit = rec["x"], rec["y"], rec["color"], rec["unit"]
        x_nm, x_u = rec.get("x_name", "t"), rec.get("x_unit", "s")
        mk, = ax.plot([x_v], [y_v], marker="o", markersize=7.0, markerfacecolor=col, markeredgecolor="#FFFFFF", markeredgewidth=1.6, linestyle="None", zorder=18, animated=False, scalex=False, scaley=False)
        lines_txt = [f"#{idx_num} {rec['label']}", f"{x_nm} = {x_v:.4f} {x_u}  |  y = {y_v:.3f} {unit}"]
        if prev_rec is not None and prev_rec.get("sub_key") == sub_key:
            dt = x_v - prev_rec["x"]
            dy = y_v - prev_rec["y"]
            if abs(dt) > 1e-9:
                rate = dy / dt
                rate_u = _rate_unit(unit)
                lines_txt.append(f"Δt={dt:+.3f}s  Δy={dy:+.3f}{unit}  ({rate:+.2f} {rate_u})")
            else:
                lines_txt.append(f"Δt={dt:+.3f}s  Δy={dy:+.3f}{unit}")
        bbox = ax.bbox
        x0, x1 = ax.get_xlim()
        y0, y1 = ax.get_ylim()
        bw, bh = max(1.0, float(bbox.width)), max(1.0, float(bbox.height))
        px = float(bbox.x0) + (x_v - x0) * bw / max(1e-12, abs(x1 - x0)) * (1.0 if x1 >= x0 else -1.0)
        py = float(bbox.y0) + (y_v - y0) * bh / max(1e-12, abs(y1 - y0)) * (1.0 if y1 >= y0 else -1.0)
        ox = -12 if (px > (float(bbox.x0) + 0.56 * bw)) else 12
        oy = -16 if (idx_num % 2 == 0) else 14
        fs_p = _cur_fs(ax)
        dpi_p = float(ax.figure.get_dpi() or 100.0) if ax.figure is not None else 100.0
        pin_w_px = (220.0 if len(lines_txt) >= 3 else 165.0) * fs_p * (dpi_p / 100.0)
        pin_h_px = (50.0 if len(lines_txt) >= 3 else 38.0) * fs_p * (dpi_p / 100.0)
        pad_px = 6.0
        same_ax_pins = [p for p in placed_pin_boxes if p["ax"] is ax]
        fw_frac = min(0.92, pin_w_px / bw)
        fh_frac = min(0.90, pin_h_px / bh)
        fx_pt = (px - float(bbox.x0)) / bw
        fy_pt = (py - float(bbox.y0)) / bh
        def _clamp_f(fx_v, fy_v):
            fx_c = max(0.02, min(max(0.02, 0.98 - fw_frac), fx_v))
            fy_c = max(0.03, min(max(0.03, 0.97 - fh_frac), fy_v))
            return fx_c, fy_c
        def _f_rect(fx_c, fy_c):
            x0b = float(bbox.x0) + fx_c * bw
            y0b = float(bbox.y0) + fy_c * bh
            return x0b, y0b, x0b + pin_w_px, y0b + pin_h_px
        def _ov_rect(a, b):
            return max(0.0, min(a[2], b[2]) - max(a[0], b[0])) * max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
        dx_f = 12.0 / bw
        dy_f = 12.0 / bh
        raw_cands = [
            (fx_pt + dx_f, fy_pt + dy_f),
            (fx_pt + dx_f, fy_pt - fh_frac - dy_f),
            (fx_pt - fw_frac - dx_f, fy_pt - fh_frac - dy_f),
            (fx_pt - fw_frac - dx_f, fy_pt + dy_f),
            (0.03, 0.04),
            (0.97 - fw_frac, 0.04),
            (0.03, 0.96 - fh_frac),
            (0.97 - fw_frac, 0.96 - fh_frac),
        ]
        if idx_num % 2 == 0:
            raw_cands = [raw_cands[1], raw_cands[2], raw_cands[0], raw_cands[3]] + raw_cands[4:]
        best_score = None
        best_choice = None
        for r_fx, r_fy in raw_cands:
            fx_c, fy_c = _clamp_f(r_fx, r_fy)
            rect = _f_rect(fx_c, fy_c)
            ov_sum = sum(_ov_rect(rect, p["rect"]) for p in same_ax_pins)
            dist_c = math.hypot((rect[0] + 0.5 * pin_w_px) - px, (rect[1] + 0.5 * pin_h_px) - py)
            score = (ov_sum, dist_c)
            if best_score is None or score < best_score:
                best_score = score
                best_choice = (fx_c, fy_c, rect)
            if ov_sum == 0.0 and dist_c < 220.0:
                break
        fx_final, fy_final, chosen_rect = best_choice
        placed_pin_boxes.append({"ax": ax, "px": px, "py": py, "rect": chosen_rect})
        ann = ax.annotate(
            "\n".join(lines_txt), xy=(x_v, y_v), xytext=(fx_final, fy_final), textcoords="axes fraction",
            ha="left", va="bottom", fontsize=7.5 * fs_p, fontfamily="Segoe UI", color="#0F172A",
            bbox=dict(boxstyle="round,pad=0.30", facecolor="#FFFBEB", edgecolor=col, linewidth=1.1, alpha=0.95),
            arrowprops=dict(arrowstyle="-", color=col, lw=0.85),
            zorder=19, animated=False,
        )
        pinned_artists.extend([mk, ann])
        if not hasattr(ax, "_pinned_cursor_artists") or ax._pinned_cursor_artists is None:
            ax._pinned_cursor_artists = []
        ax._pinned_cursor_artists.extend([mk, ann])
    def _rebuild_pinned_tips():
        for art in list(pinned_artists):
            try:
                art.remove()
            except Exception:
                pass
        pinned_artists.clear()
        placed_pin_boxes.clear()
        for _, ax_p in sub_items:
            ax_p._pinned_cursor_artists = []
        seen_recs = []
        cur_m, cur_sp = _cur_mode_space()
        for idx_r, rec in enumerate(pinned_records, 1):
            if rec.get("mode", cur_m) != cur_m or rec.get("space", cur_sp) != cur_sp:
                continue
            prev_r = _find_prev_pin_same_sub(rec["sub_key"], seen_recs)
            _draw_pinned_record(rec, idx_r, prev_rec=prev_r)
            seen_recs.append(rec)
        dothi._chrome_dirty = True
        for _fc in getattr(dothi, "fast_caches", ()):
            if hasattr(_fc, "mark_dirty"):
                _fc.mark_dirty()
        if dothi.canvas is not None:
            dothi.canvas.draw_idle()
    def _pin_point(snap):
        if snap is None:
            return None
        cur_m, cur_sp = _cur_mode_space()
        rec = {
            "sub_key": snap["sub_key"],
            "label": snap["label"],
            "color": snap["color"],
            "x": snap["x"],
            "y": snap["y"],
            "unit": snap["unit"],
            "x_name": snap.get("x_name", "t"),
            "x_unit": snap.get("x_unit", "s"),
            "mode": cur_m,
            "space": cur_sp,
        }
        prev_r = _find_prev_pin_same_sub(rec["sub_key"], pinned_records)
        pinned_records.append(rec)
        _draw_pinned_record(rec, len(pinned_records), prev_rec=prev_r)
        if status_var is not None:
            delta_s = ""
            if prev_r is not None:
                dt = rec["x"] - prev_r["x"]
                dy = rec["y"] - prev_r["y"]
                rate_s = f" ({dy / dt:+.2f} {_rate_unit(rec['unit'])})" if abs(dt) > 1e-9 else ""
                delta_s = f"  |  Δt={dt:+.3f}s  Δy={dy:+.3f}{rec['unit']}{rate_s}"
            try:
                status_var.set(f"[GHIM #{len(pinned_records)}] {rec['label']}  |  t = {rec['x']:.4f} s  |  y = {rec['y']:.3f} {rec['unit']}{delta_s}")
            except Exception:
                pass
        dothi._chrome_dirty = True
        for _fc in getattr(dothi, "fast_caches", ()):
            if hasattr(_fc, "mark_dirty"):
                _fc.mark_dirty()
        if dothi.canvas is not None:
            dothi.canvas.draw_idle()
        return rec
    def clear_pinned_cursors():
        pinned_records.clear()
        placed_pin_boxes.clear()
        for _, ax_p in sub_items:
            ax_p._pinned_cursor_artists = []
        for art in list(pinned_artists):
            try:
                art.remove()
            except Exception:
                pass
        pinned_artists.clear()
        if status_var is not None:
            try:
                status_var.set(hint_default)
            except Exception:
                pass
        dothi._chrome_dirty = True
        for _fc in getattr(dothi, "fast_caches", ()):
            if hasattr(_fc, "mark_dirty"):
                _fc.mark_dirty()
        if dothi.canvas is not None:
            dothi.canvas.draw_idle()
    def _on_hover_motion(event):
        if enabled_var is not None:
            try:
                if not bool(enabled_var.get()):
                    _hide_hover(redraw=True)
                    return
            except Exception:
                pass
        if pan_state is not None and pan_state.get("active"):
            _hide_hover(redraw=False)
            return
        tb = getattr(dothi, "toolbar", None)
        if tb is not None and getattr(tb, "mode", ""):
            _hide_hover(redraw=False)
            return
        now = time.perf_counter()
        if (now - _last_hover["t"]) < 0.016:
            return
        _last_hover["t"] = now
        ax = getattr(event, "inaxes", None)
        if ax is None or ax not in hover_pool:
            _hide_hover(redraw=True)
            return
        is_comb_h = (custom_axes_meta is None) and (not is_cartesian) and bool(getattr(dothi, "combine_axes", False) or getattr(dothi, "selected_joint", None) == "combined")
        leg_ax_h = dothi.axes[dothi._primary_visible_axis_index()] if is_comb_h else ax
        leg = leg_ax_h.get_legend()
        if leg is not None and leg.get_visible():
            try:
                if leg.contains(event)[0]:
                    _hide_hover(redraw=True)
                    return
            except Exception:
                pass
        if is_comb_h:
            ax = leg_ax_h
        snap = _find_nearest_point(ax, event, max_px=28.0)
        if snap is None:
            _hide_hover(redraw=True)
            return
        for other_ax, (ovl, ohl, omk, oann) in hover_pool.items():
            if other_ax is not ax:
                for a_o in (ovl, ohl, omk, oann):
                    a_o.set_visible(False)
        vl, hl, mk, ann = hover_pool[ax]
        x_v, y_v, col, unit = snap["x"], snap["y"], snap["color"], snap["unit"]
        x_nm, x_u = snap.get("x_name", "t"), snap.get("x_unit", "s")
        vl.set_xdata([x_v, x_v]); vl.set_visible(True)
        hl.set_ydata([y_v, y_v]); hl.set_visible(True)
        mk.set_data([x_v], [y_v]); mk.set_markerfacecolor(col); mk.set_visible(True)
        off_xy, ha, va = _calc_tip_offset(ax, snap["px"], snap["py"])
        tip_txt = f"{snap['label']}\n{x_nm} = {x_v:.4f} {x_u}\ny = {y_v:.3f} {unit}"
        ann.xy = (x_v, y_v)
        ann.xyann = off_xy
        ann.set_ha(ha)
        ann.set_va(va)
        ann.set_text(tip_txt)
        try:
            ann.get_bbox_patch().set_edgecolor(col)
        except Exception:
            pass
        ann.set_visible(True)
        _last_hover["active_ax"] = ax
        _last_hover["snap"] = snap
        if status_var is not None:
            delta_s = ""
            pr = _find_prev_pin_same_sub(snap["sub_key"], pinned_records)
            if pr is not None:
                dt = x_v - pr["x"]
                dy = y_v - pr["y"]
                rate_s = f" ({dy / dt:+.2f} {_rate_unit(unit)})" if (abs(dt) > 1e-9 and x_u == "s") else ""
                delta_s = f"  |  Δ{x_nm}={dt:+.3f}{x_u}  Δy={dy:+.3f}{unit}{rate_s}"
            try:
                status_var.set(f"{snap['label']}  |  {x_nm} = {x_v:.4f} {x_u}  |  y = {y_v:.3f} {unit}{delta_s}   [Shift+Click: Ghim]")
            except Exception:
                pass
        if dothi.canvas is not None:
            dothi.canvas.draw_idle()
    def _on_leave(event):
        _hide_hover(redraw=True)
    def _on_draw_hover_overlay(event):
        for ax_h, h_arts in hover_pool.items():
            if not ax_h.get_visible():
                continue
            for ha in h_arts:
                if getattr(ha, "get_visible", lambda: False)():
                    try:
                        ax_h.draw_artist(ha)
                    except Exception:
                        pass
    try:
        cids = getattr(dothi, "_cb_cids", None)
        new_cids = [
            canvas.mpl_connect("motion_notify_event", _on_hover_motion),
            canvas.mpl_connect("axes_leave_event", _on_leave),
            canvas.mpl_connect("figure_leave_event", _on_leave),
            canvas.mpl_connect("draw_event", _on_draw_hover_overlay),
        ]
        if isinstance(cids, list):
            cids.extend(new_cids)
    except Exception:
        pass
    cursor_api = {
        "find_nearest": _find_nearest_point,
        "pin_point": _pin_point,
        "clear_pins": clear_pinned_cursors,
        "rebuild_pins": _rebuild_pinned_tips,
        "hide_hover": _hide_hover,
        "on_hover_motion": _on_hover_motion,
        "on_leave": _on_leave,
        "hover_pool": hover_pool,
        "pinned_records": pinned_records,
        "pinned_artists": pinned_artists,
        "last_hover": _last_hover,
    }
    win.clear_pinned_cursors = clear_pinned_cursors
    win._cursor_api = cursor_api
    dothi._cursor_api = cursor_api
    return cursor_api
def _attach_2d_subplot_ux(win, dothi, *, is_cartesian=False, status_var=None, cursor_enabled_var=None):
    canvas = getattr(dothi, "canvas", None)
    if canvas is None:
        return None
    if is_cartesian:
        sub_items = list(dothi.axes.items())
        line_order = ("x", "y", "z", "tangential")
        sub_titles_xyz = {"vi_tri": "Vị trí TCP", "van_toc": "Vận tốc TCP", "gia_toc": "Gia tốc TCP"}
        sub_titles_rpy = {"vi_tri": "Góc hướng RPY", "van_toc": "Vận tốc góc RPY", "gia_toc": "Gia tốc góc RPY"}
        line_labels_xyz = {
            "vi_tri": {"x": "X", "y": "Y", "z": "Z", "tangential": "Độ dài cung s"},
            "van_toc": {"x": "vx", "y": "vy", "z": "vz", "tangential": "|V_tcp| (vt)"},
            "gia_toc": {"x": "ax", "y": "ay", "z": "az", "tangential": "|A_tcp| (at)"},
        }
        line_labels_rpy = {
            "vi_tri": {"x": "Roll", "y": "Pitch", "z": "Yaw", "tangential": "Góc quay tổng"},
            "van_toc": {"x": "w_roll", "y": "w_pitch", "z": "w_yaw", "tangential": "|ω_tcp|"},
            "gia_toc": {"x": "a_roll", "y": "a_pitch", "z": "a_yaw", "tangential": "|α_tcp|"},
        }
        sub_titles = sub_titles_xyz
        line_labels = line_labels_xyz
    else:
        sub_items = [(i, dothi.axes[i]) for i in range(len(dothi.axes))]
        line_order = ("calc", "stm", "enc")
        sub_titles = {i: f"Khớp {i+1} (θ{i+1})" for i in range(len(dothi.axes))}
        line_labels = {i: {"calc": "Lý thuyết", "stm": "STM32", "enc": "Encoder"} for i in range(len(dothi.axes))}
    ax_to_key = {ax: key for key, ax in sub_items}
    legend_pick_map = {}
    def _mark_dirty_and_redraw():
        dothi._chrome_dirty = True
        for _fc in getattr(dothi, "fast_caches", ()):
            if hasattr(_fc, "mark_dirty"):
                _fc.mark_dirty()
        if dothi.canvas is not None:
            dothi.canvas.draw_idle()
    def _sync_legend_pickers():
        legend_pick_map.clear()
        is_comb = (not is_cartesian) and (getattr(dothi, "combine_axes", False) or getattr(dothi, "selected_joint", None) == "combined")
        for sub_key, ax in sub_items:
            leg = ax.get_legend()
            if leg is None:
                continue
            handles = getattr(leg, "legend_handles", None)
            if handles is None:
                handles = getattr(leg, "legendHandles", [])
            texts = leg.get_texts()
            comb_keys = getattr(ax, "_combined_legend_keys", None) if is_comb else None
            if comb_keys:
                key_pairs = list(comb_keys)
            else:
                key_pairs = [(sub_key, lk) for lk in line_order]
            for idx_item, (target_sub, line_key) in enumerate(key_pairs):
                vis = bool(dothi.get_single_line_visible(target_sub, line_key))
                a_val = 1.0 if vis else 0.25
                if idx_item < len(handles):
                    h = handles[idx_item]
                    try:
                        h.set_picker(5)
                        h.set_alpha(a_val)
                    except Exception:
                        pass
                    legend_pick_map[h] = (target_sub, line_key)
                if idx_item < len(texts):
                    t_art = texts[idx_item]
                    try:
                        t_art.set_picker(5)
                        t_art.set_alpha(a_val)
                    except Exception:
                        pass
                    legend_pick_map[t_art] = (target_sub, line_key)
    def _on_legend_pick(event):
        artist = getattr(event, "artist", None)
        target = legend_pick_map.get(artist)
        if target is None:
            return
        sub_key, line_key = target
        cur_vis = bool(dothi.get_single_line_visible(sub_key, line_key))
        dothi.set_single_line_visibility(sub_key, line_key, not cur_vis)
        _sync_legend_pickers()
        _mark_dirty_and_redraw()
    _pan = {"active": False, "dragging": False, "ax": None, "x_px": 0.0, "y_px": 0.0, "xlim": None, "ylim": None, "bbox": None}
    cursor_api = _attach_matlab_data_cursor(
        win, dothi, is_cartesian=is_cartesian, status_var=status_var, enabled_var=cursor_enabled_var, pan_state=_pan
    )
    def _build_context_menu(sub_key, ax, event=None):
        menu = tk.Menu(win, tearoff=0)
        is_rpy = is_cartesian and str(getattr(dothi, "display_space", "xyz")).strip().lower() == "rpy"
        cur_sub_titles = sub_titles_rpy if is_rpy else sub_titles
        cur_line_labels = line_labels_rpy if is_rpy else line_labels
        menu.add_command(label=cur_sub_titles.get(sub_key, str(sub_key)), state="disabled")
        menu.add_separator()
        lbl_map = cur_line_labels.get(sub_key, {})
        for lk in line_order:
            cur_v = bool(dothi.get_single_line_visible(sub_key, lk))
            var_item = tk.BooleanVar(master=win, value=cur_v)
            def _make_toggle(sk=sub_key, key=lk, v=var_item):
                def _cb():
                    dothi.set_single_line_visibility(sk, key, bool(v.get()))
                    _sync_legend_pickers()
                    _mark_dirty_and_redraw()
                return _cb
            menu.add_checkbutton(label=lbl_map.get(lk, lk), variable=var_item, command=_make_toggle())
        menu.add_separator()
        if cursor_api is not None:
            def _do_pin_here():
                snap = cursor_api["find_nearest"](ax, event, max_px=28.0) if event is not None else cursor_api["last_hover"].get("snap")
                if snap is not None:
                    cursor_api["pin_point"](snap)
            menu.add_command(label="Ghim điểm tại đây (Shift+Click)", command=_do_pin_here)
            menu.add_command(label="Xóa toàn bộ ghim", command=cursor_api["clear_pins"])
            menu.add_separator()
        is_comb_m = (not is_cartesian) and bool(getattr(dothi, "combine_axes", False) or getattr(dothi, "selected_joint", None) == "combined")
        leg_ax_m = dothi.axes[dothi._primary_visible_axis_index()] if is_comb_m else ax
        leg = leg_ax_m.get_legend()
        leg_vis = bool(leg.get_visible()) if leg is not None else bool(getattr(dothi, "show_legend", True))
        leg_var = tk.BooleanVar(master=win, value=leg_vis)
        def _toggle_sub_legend():
            lg = leg_ax_m.get_legend()
            want = bool(leg_var.get())
            if lg is None and want:
                lg = leg_ax_m.legend(fontsize=(8.0 if is_cartesian else 7.4), loc="lower right", bbox_to_anchor=(1.0, 1.01), ncol=(4 if is_cartesian else 3), frameon=True, fancybox=True, facecolor="#FFFFFF", edgecolor="#CBD5E1", framealpha=0.92)
            if lg is not None:
                lg.set_visible(want)
            _sync_legend_pickers()
            _mark_dirty_and_redraw()
        menu.add_checkbutton(label="Ẩn/Hiện chú thích (Legend) đồ thị này", variable=leg_var, command=_toggle_sub_legend)
        def _do_reset():
            dothi.reset_time_window()
            _sync_legend_pickers()
            _mark_dirty_and_redraw()
        menu.add_command(label="Reset Zoom (R)", command=_do_reset)
        return menu
    def _show_context_menu(event, ax):
        sub_key = ax_to_key.get(ax)
        if sub_key is None:
            return None
        menu = _build_context_menu(sub_key, ax, event=event)
        gui_ev = getattr(event, "guiEvent", None)
        if gui_ev is not None and hasattr(gui_ev, "x_root") and hasattr(gui_ev, "y_root"):
            try:
                menu.tk_popup(int(gui_ev.x_root), int(gui_ev.y_root))
            finally:
                try:
                    menu.grab_release()
                except Exception:
                    pass
        return menu
    def _on_press(event):
        ax = getattr(event, "inaxes", None)
        if ax is None or ax not in ax_to_key:
            return
        if hasattr(ax, "get_xlim3d"):
            return
        btn = getattr(event, "button", None)
        if btn == 3:
            _pan["active"] = False
            _pan["dragging"] = False
            _pan["ax"] = None
            _show_context_menu(event, ax)
            return
        tb = getattr(dothi, "toolbar", None)
        if tb is not None and getattr(tb, "mode", ""):
            return
        if btn != 1:
            return
        is_comb_p = (not is_cartesian) and bool(getattr(dothi, "combine_axes", False) or getattr(dothi, "selected_joint", None) == "combined")
        leg_ax_p = dothi.axes[dothi._primary_visible_axis_index()] if is_comb_p else ax
        leg = leg_ax_p.get_legend()
        if leg is not None and leg.get_visible():
            try:
                hit, _ = leg.contains(event)
                if hit:
                    return
            except Exception:
                pass
        if getattr(event, "dblclick", False):
            _pan["active"] = False
            _pan["dragging"] = False
            _pan["ax"] = None
            if is_cartesian:
                dothi.reset_time_window()
                _mark_dirty_and_redraw()
            return
        if _is_shift_event(event) and cursor_api is not None:
            _pan["active"] = False
            _pan["dragging"] = False
            _pan["ax"] = None
            cursor_on = True
            if cursor_enabled_var is not None:
                try:
                    cursor_on = bool(cursor_enabled_var.get())
                except Exception:
                    cursor_on = True
            if cursor_on:
                snap = cursor_api["find_nearest"](leg_ax_p, event, max_px=28.0)
                if snap is not None:
                    cursor_api["pin_point"](snap)
            return
        _pan["active"] = True
        _pan["dragging"] = False
        _pan["ax"] = ax
        _pan["x_px"] = float(getattr(event, "x", 0.0) or 0.0)
        _pan["y_px"] = float(getattr(event, "y", 0.0) or 0.0)
        _pan["xlim"] = ax.get_xlim()
        _pan["ylim"] = ax.get_ylim()
        _pan["bbox"] = ax.bbox
    def _on_motion(event):
        if not _pan["active"] or _pan["ax"] is None or _pan["bbox"] is None:
            return
        ex = getattr(event, "x", None)
        ey = getattr(event, "y", None)
        if ex is None or ey is None:
            return
        dx_px = float(ex) - _pan["x_px"]
        dy_px = float(ey) - _pan["y_px"]
        if not _pan["dragging"]:
            if math.hypot(dx_px, dy_px) < 4.0:
                return
            _pan["dragging"] = True
        ax = _pan["ax"]
        x0, x1 = _pan["xlim"]
        y0, y1 = _pan["ylim"]
        bw = max(1.0, float(_pan["bbox"].width))
        bh = max(1.0, float(_pan["bbox"].height))
        dx_data = -dx_px * (x1 - x0) / bw
        dy_data = -dy_px * (y1 - y0) / bh
        if (not is_cartesian) and (getattr(dothi, "combine_axes", False) or getattr(dothi, "selected_joint", None) == "combined"):
            dothi._syncing_combined_limits = True
            try:
                for a_i in dothi.axes:
                    a_i.set_xlim(x0 + dx_data, x1 + dx_data)
                    a_i.set_ylim(y0 + dy_data, y1 + dy_data)
            finally:
                dothi._syncing_combined_limits = False
        else:
            ax.set_xlim(x0 + dx_data, x1 + dx_data)
            ax.set_ylim(y0 + dy_data, y1 + dy_data)
        dothi._user_view_locked = True
        _mark_dirty_and_redraw()
    def _on_release(event):
        _pan["active"] = False
        _pan["dragging"] = False
        _pan["ax"] = None
    _sync_legend_pickers()
    for _wrap_name in ("set_selected_joint", "set_che_do", "set_display_space", "set_line_visibility", "set_legend_visible", "reflow_visible_axes"):
        _orig_fn = getattr(dothi, _wrap_name, None)
        if callable(_orig_fn):
            def _make_wrapped(fn, name=_wrap_name):
                def _wrapped(*args, **kwargs):
                    res = fn(*args, **kwargs)
                    _sync_legend_pickers()
                    if cursor_api is not None:
                        if name in ("set_che_do", "set_display_space"):
                            cursor_api["clear_pins"]()
                            cursor_api["hide_hover"](redraw=False)
                        elif name in ("set_selected_joint", "reflow_visible_axes") and cursor_api["pinned_records"]:
                            cursor_api["rebuild_pins"]()
                    return res
                return _wrapped
            setattr(dothi, _wrap_name, _make_wrapped(_orig_fn))
    try:
        cids = getattr(dothi, "_cb_cids", None)
        new_cids = [
            canvas.mpl_connect("pick_event", _on_legend_pick),
            canvas.mpl_connect("button_press_event", _on_press),
            canvas.mpl_connect("motion_notify_event", _on_motion),
            canvas.mpl_connect("button_release_event", _on_release),
        ]
        if isinstance(cids, list):
            cids.extend(new_cids)
    except Exception:
        pass
    handlers = {
        "pick": _on_legend_pick,
        "press": _on_press,
        "motion": _on_motion,
        "release": _on_release,
        "build_context_menu": _build_context_menu,
        "show_context_menu": _show_context_menu,
        "sync_legend_pickers": _sync_legend_pickers,
        "legend_pick_map": legend_pick_map,
    }
    dothi._sync_legend_pickers = _sync_legend_pickers
    win._sync_legend_pickers = _sync_legend_pickers
    win._ux_handlers = handlers
    return handlers
def show_joint_graph(root, che_do="vi_tri", get_data_cb=None, initial_joint=None):
    from .plot_data import DoThiKhop, lttb_downsampling
    mode_map = {
        "Góc": "vi_tri", "vi_tri": "vi_tri", "Vị trí": "vi_tri",
        "Vận tốc góc": "van_toc", "van_toc": "van_toc", "Vận tốc": "van_toc",
        "Gia tốc góc": "gia_toc", "gia_toc": "gia_toc", "Gia tốc": "gia_toc"
    }
    mode_key = mode_map.get(che_do, "vi_tri")
    title_map = {
        "vi_tri": "ĐỒ THỊ VỊ TRÍ GÓC KHỚP (ĐỘ)",
        "van_toc": "ĐỒ THỊ VẬN TỐC GÓC KHỚP (ĐỘ/S)",
        "gia_toc": "ĐỒ THỊ GIA TỐC GÓC KHỚP (ĐỘ/S²)"
    }
    win = tk.Toplevel(root)
    win.title(title_map.get(mode_key, "ĐỒ THỊ KHÔNG GIAN KHỚP"))
    win.geometry(_compute_dpi_safe_geometry(root, 1180, 780, 32, 28))
    top_ctrl = ttk.Frame(win, padding=(10, 4, 10, 2))
    top_ctrl.pack(fill="x")
    top_ctrl_row1 = ttk.Frame(top_ctrl)
    top_ctrl_row1.pack(fill="x", pady=(0, 3))
    top_ctrl_row2 = ttk.Frame(top_ctrl)
    top_ctrl_row2.pack(fill="x")
    win.top_ctrl = top_ctrl
    win.top_ctrl_row1 = top_ctrl_row1
    win.top_ctrl_row2 = top_ctrl_row2
    joint_status_var = tk.StringVar(master=win, value="")
    joint_status_bar = tk.Label(win, textvariable=joint_status_var, width=1, anchor="w", bg="#F1F5F9", fg="#0F172A", font=("Segoe UI", 9), padx=10, pady=3)
    joint_status_bar.pack(side="bottom", fill="x")
    win.status_bar = joint_status_bar
    win.status_var = joint_status_var
    dothi = DoThiKhop(che_do=mode_key, master=win)
    mode_ctrl = ttk.LabelFrame(top_ctrl_row1, text="Đại lượng", padding=(4, 1))
    mode_ctrl.pack(side="left", padx=3)
    mode_var = tk.StringVar(value=mode_key)
    def on_change_mode():
        m = mode_var.get()
        dothi.set_che_do(m)
        win.title(title_map.get(m, "ĐỒ THỊ KHÔNG GIAN KHỚP"))
    ttk.Radiobutton(mode_ctrl, text="Vị trí (°)", variable=mode_var, value="vi_tri", command=on_change_mode).pack(side="left", padx=2)
    ttk.Radiobutton(mode_ctrl, text="Vận tốc (°/s)", variable=mode_var, value="van_toc", command=on_change_mode).pack(side="left", padx=2)
    ttk.Radiobutton(mode_ctrl, text="Gia tốc (°/s²)", variable=mode_var, value="gia_toc", command=on_change_mode).pack(side="left", padx=2)
    line_ctrl = ttk.LabelFrame(top_ctrl_row1, text="Tín hiệu", padding=(4, 1))
    line_ctrl.pack(side="left", padx=3)
    v_calc = tk.BooleanVar(value=True)
    v_stm = tk.BooleanVar(value=True)
    v_enc = tk.BooleanVar(value=True)
    def on_toggle_line(tag, var):
        dothi.set_line_visibility(tag, var.get())
    ttk.Checkbutton(line_ctrl, text="Lý thuyết", variable=v_calc,
                    command=lambda: on_toggle_line("calc", v_calc)).pack(side="left", padx=3)
    ttk.Checkbutton(line_ctrl, text="STM32", variable=v_stm,
                    command=lambda: on_toggle_line("stm", v_stm)).pack(side="left", padx=3)
    ttk.Checkbutton(line_ctrl, text="Encoder", variable=v_enc,
                    command=lambda: on_toggle_line("enc", v_enc)).pack(side="left", padx=3)
    cursor_en_var = tk.BooleanVar(master=win, value=True)
    ttk.Checkbutton(top_ctrl_row1, text="Bắt điểm", variable=cursor_en_var).pack(side="left", padx=(6, 2))
    ttk.Button(top_ctrl_row1, text="Xóa ghim", width=9, command=lambda: getattr(win, "clear_pinned_cursors", lambda: None)()).pack(side="left", padx=2)
    joint_ctrl = ttk.LabelFrame(top_ctrl_row2, text="Khớp hiển thị (tự phóng to khi tắt bớt)", padding=(4, 1))
    joint_ctrl.pack(side="left", padx=3)
    joint_vars = [tk.BooleanVar(value=True) for _ in range(6)]
    pill_btns = []
    sel_joint_var = tk.StringVar(value="all")
    def _refresh_joint_pills():
        for j_i in range(6):
            vis_j = bool(dothi.get_subplot_visible(j_i))
            joint_vars[j_i].set(vis_j)
            if j_i < len(pill_btns):
                pill_btns[j_i].configure(text=f"{'●' if vis_j else '○'} K{j_i+1}")
    def _apply_joint_select(val):
        sel_joint_var.set(str(val))
        dothi.set_selected_joint(val)
        _refresh_joint_pills()
    def _toggle_joint_pill(idx):
        if getattr(dothi, "combine_axes", False) or getattr(dothi, "selected_joint", None) == "combined":
            dothi.set_subplot_visibility(idx, not dothi.get_subplot_visible(idx))
        else:
            cur_v = dothi.get_subplot_visible(idx)
            if cur_v and sum(1 for j_k in range(6) if dothi.get_subplot_visible(j_k)) <= 1:
                return
            dothi.selected_joint = "all"
            dothi.set_subplot_visibility(idx, not cur_v)
        _refresh_joint_pills()
    ttk.Button(joint_ctrl, text="Hiện hết", width=8, command=lambda: _apply_joint_select("all")).pack(side="left", padx=2)
    ttk.Button(joint_ctrl, text="Gộp 6 khớp", width=10, command=lambda: _apply_joint_select("combined")).pack(side="left", padx=2)
    for j in range(6):
        pb = ttk.Button(joint_ctrl, text=f"● K{j+1}", width=6, command=lambda idx=j: _toggle_joint_pill(idx))
        pb.pack(side="left", padx=2)
        pill_btns.append(pb)
    win.joint_pill_buttons = pill_btns
    if initial_joint is not None:
        _apply_joint_select(initial_joint)
    else:
        dothi.reflow_visible_axes()
    def _open_detached_single_joint():
        cur_s = getattr(dothi, "selected_joint", "all")
        j_idx = cur_s if isinstance(cur_s, int) and 0 <= cur_s <= 5 else 0
        sub_w = show_joint_graph(root, che_do=mode_var.get(), get_data_cb=get_data_cb, initial_joint=j_idx)
        if getattr(dothi, "_last_data", None) is not None:
            t_s, t_e = getattr(dothi, "_last_time_axes", (None, None))
            t_lim = getattr(dothi, "t_end_limit", None)
            qr, tr = getattr(dothi, "_last_raw", (None, None))
            mm = getattr(dothi, "motion_mode_info", None)
            sub_w.dothi.set_data(*dothi._last_data, t_stm=t_s, t_enc=t_e, t_end=t_lim, motion_mode=mm, q_raw=qr, raw_times=tr)
            if mm is not None:
                sub_w.set_motion_mode_info(mm)
        return sub_w
    ttk.Button(top_ctrl_row2, text="+ Mở riêng", width=10, command=_open_detached_single_joint).pack(side="left", padx=3)
    ttk.Button(top_ctrl_row2, text="Reset View", width=10, command=dothi.reset_time_window).pack(side="left", padx=2)
    nav_ctrl_joint = ttk.Frame(win, padding=(10, 2, 10, 2))
    nav_ctrl_joint.pack(fill="x", before=dothi.canvas.get_tk_widget() if dothi.canvas is not None else None)
    attach_unified_view_controls(
        win, dothi.fig, dothi.axes, dothi.canvas, is_3d=False, reset_cb=dothi.reset_time_window,
        parent_frame=nav_ctrl_joint, legend_cb=lambda vis: (dothi.set_legend_visible(vis), getattr(dothi, "_sync_legend_pickers", lambda: None)())
    )
    _attach_2d_subplot_ux(win, dothi, is_cartesian=False, status_var=joint_status_var, cursor_enabled_var=cursor_en_var)
    _orig_set_sel_j = dothi.set_selected_joint
    def _synced_set_sel_j(*a_s, **kw_s):
        r_s = _orig_set_sel_j(*a_s, **kw_s)
        _refresh_joint_pills()
        return r_s
    dothi.set_selected_joint = _synced_set_sel_j
    try:
        win.bind("<r>", lambda e: dothi.reset_time_window())
        win.bind("<R>", lambda e: dothi.reset_time_window())
    except Exception:
        pass
    mode_badge_var = tk.StringVar(master=win, value="")
    _joint_badge_tip = [""]
    mode_badge_lbl = ttk.Label(top_ctrl_row1, textvariable=mode_badge_var, foreground="#0f766e", font=("Segoe UI", 9, "bold"))
    mode_badge_lbl.pack(side="left", padx=(6, 2))
    _bind_plot_tooltip(mode_badge_lbl, lambda: _joint_badge_tip[0])
    def set_motion_mode_info(info=None):
        from .plot_data import format_motion_mode_tooltip
        txt = dothi.set_motion_mode_info(info) or ""
        _joint_badge_tip[0] = format_motion_mode_tooltip(info) or txt
        short_txt = txt if len(txt) <= 38 else (txt[:35].rstrip() + "…")
        mode_badge_var.set(short_txt)
        return txt
    _poll_id = None
    _closing = False
    _last_joint_sig = None
    def _res_content_sig(res_tuple, t_len, t_last):
        parts = [t_len, round(float(t_last), 6)]
        if isinstance(res_tuple, dict):
            seq = [res_tuple.get(k) for k in ("times", "t_plan", "t_calc", "calc_times", "q_calc", "q_stm", "q_enc", "q_raw", "t_stm", "t_enc", "t_end", "motion_mode")]
        else:
            seq = res_tuple[1:7]
        for item in seq:
            if item is None:
                parts.append(None)
            elif isinstance(item, str):
                parts.append(item)
            elif isinstance(item, dict):
                parts.append(tuple(sorted((str(k), str(v)) for k, v in item.items())))
            elif isinstance(item, (int, float)):
                parts.append(round(float(item), 6))
            elif not hasattr(item, "__len__") or len(item) == 0:
                parts.append(None)
            else:
                arr = np.asarray(item, dtype=np.float64)
                r = np.ravel(arr)
                parts.append((arr.shape, round(float(r[0]), 4), round(float(r[len(r) >> 1]), 4), round(float(r[-1]), 4), round(float(np.sum(r)), 3)))
        return tuple(parts)
    def poll_joint():
        nonlocal _poll_id, _last_joint_sig
        if _closing:
            return
        try:
            if not win.winfo_exists():
                return
        except Exception:
            return
        if get_data_cb is not None:
            try:
                res = get_data_cb()
                if res is not None:
                    t = _extract_times(res)
                    t_len = len(t) if hasattr(t, '__len__') else 0
                    try:
                        t_tail = t[-1]
                        t_last = float(t_tail) if isinstance(t_tail, (int, float)) else float(np.ravel(t_tail)[-1]) if t_len > 0 else 0.0
                    except (TypeError, ValueError, IndexError):
                        t_last = 0.0
                    sig = _res_content_sig(res, t_len, t_last)
                    if sig != _last_joint_sig:
                        _last_joint_sig = sig
                        transfer_decimated_telemetry_to_joint(dothi, res)
                        if isinstance(res, dict) and res.get("motion_mode") is not None:
                            set_motion_mode_info(res.get("motion_mode"))
                        if hasattr(dothi, "_sync_legend_pickers"):
                            dothi._sync_legend_pickers()
                        if dothi.canvas is not None:
                            dothi.canvas.draw_idle()
            except Exception:
                pass
        try:
            if not _closing and win.winfo_exists():
                _poll_id = win.after(200, poll_joint)
        except Exception:
            pass
    _orig_destroy_joint = win.destroy
    def on_close_joint():
        nonlocal _closing, _poll_id
        if _closing:
            return
        _closing = True
        try:
            if _poll_id is not None:
                win.after_cancel(_poll_id)
                _poll_id = None
        except Exception:
            pass
        try:
            dothi.close()
        except Exception:
            pass
        try:
            _orig_destroy_joint()
        except Exception:
            pass
    win.protocol("WM_DELETE_WINDOW", on_close_joint)
    win.destroy = on_close_joint
    if get_data_cb is not None:
        poll_joint()
    win.dothi = dothi
    win.axes = dothi.axes
    win.lines = dothi.lines
    win.export_csv = dothi.export_csv
    win.set_time_window = dothi.set_time_window
    win.reset_time_window = dothi.reset_time_window
    win.reset_view = dothi.reset_time_window
    win.set_line_visibility = dothi.set_line_visibility
    win.set_line_visible = dothi.set_line_visibility
    win.get_line_visible = dothi.get_line_visible
    win.set_subplot_visibility = dothi.set_subplot_visibility
    win.set_subplot_visible = dothi.set_subplot_visibility
    win.get_subplot_visible = dothi.get_subplot_visible
    win.set_single_line_visibility = dothi.set_single_line_visibility
    win.set_single_line_visible = dothi.set_single_line_visibility
    win.get_single_line_visible = dothi.get_single_line_visible
    win.set_selected_joint = dothi.set_selected_joint
    win.set_joint_filter = dothi.set_selected_joint
    win.set_motion_mode_info = set_motion_mode_info
    win.open_single_joint_window = lambda idx=0: (dothi.set_selected_joint(idx), _open_detached_single_joint())[1]
    win.downsample_signal = lambda t, y, max_pts=1000: lttb_downsampling(t, y, n_bins=max_pts)
    return win
def show_cartesian_graph(root, mode="vi_tri", get_data_cb=None, single_table=False, initial_comp=None):
    from .plot_data import DoThiDescartes, lttb_downsampling
    win = tk.Toplevel(root)
    win.title("ĐỒ THỊ KHÔNG GIAN DESCARTES (TCP)")
    win.geometry(_compute_dpi_safe_geometry(root, 1180, 800, 40, 32))
    top_ctrl = ttk.Frame(win, padding=(10, 4, 10, 2))
    top_ctrl.pack(fill="x")
    top_ctrl_row1 = ttk.Frame(top_ctrl)
    top_ctrl_row1.pack(fill="x", pady=(0, 3))
    top_ctrl_row2 = ttk.Frame(top_ctrl)
    top_ctrl_row2.pack(fill="x")
    win.top_ctrl = top_ctrl
    win.top_ctrl_row1 = top_ctrl_row1
    win.top_ctrl_row2 = top_ctrl_row2
    cart_status_var = tk.StringVar(master=win, value="")
    cart_status_bar = tk.Label(win, textvariable=cart_status_var, width=1, anchor="w", bg="#F1F5F9", fg="#0F172A", font=("Segoe UI", 9), padx=10, pady=3)
    cart_status_bar.pack(side="bottom", fill="x")
    win.status_bar = cart_status_bar
    win.status_var = cart_status_var
    dothi = DoThiDescartes(master=win)
    line_ctrl = ttk.LabelFrame(top_ctrl_row1, text="Đường tín hiệu", padding=(4, 1))
    line_ctrl.pack(side="left", padx=3)
    vars_comp = {
        "x": tk.BooleanVar(value=True),
        "y": tk.BooleanVar(value=True),
        "z": tk.BooleanVar(value=True),
        "tangential": tk.BooleanVar(value=True)
    }
    labels_comp_xyz = {"x": "X / vx / ax", "y": "Y / vy / ay",
                       "z": "Z / vz / az", "tangential": "|V| / |A| / s"}
    labels_comp_rpy = {"x": "Roll / dR / ddR", "y": "Pitch / dP / ddP",
                       "z": "Yaw / dY / ddY", "tangential": "|ω| / |α|"}
    comp_checks = {}
    for k in ("x", "y", "z", "tangential"):
        def make_line_cb(key, var):
            return lambda: dothi.set_line_visibility(key, var.get())
        cb_w = ttk.Checkbutton(line_ctrl, text=labels_comp_xyz[k], variable=vars_comp[k],
                               command=make_line_cb(k, vars_comp[k]))
        cb_w.pack(side="left", padx=3)
        comp_checks[k] = cb_w
    win.comp_checks = comp_checks
    cart_cursor_en_var = tk.BooleanVar(master=win, value=True)
    ttk.Checkbutton(top_ctrl_row1, text="Bắt điểm", variable=cart_cursor_en_var).pack(side="left", padx=(6, 2))
    ttk.Button(top_ctrl_row1, text="Xóa ghim", width=9, command=lambda: getattr(win, "clear_pinned_cursors", lambda: None)()).pack(side="left", padx=2)
    table_ctrl = ttk.LabelFrame(top_ctrl_row2, text="Ẩn/Hiện bảng thành phần", padding=2)
    table_ctrl.pack(side="left", padx=4)
    tbl_vars = {"vi_tri": tk.BooleanVar(value=True), "van_toc": tk.BooleanVar(value=True), "gia_toc": tk.BooleanVar(value=True)}
    tbl_names = {"vi_tri": "Vị trí", "van_toc": "Vận tốc", "gia_toc": "Gia tốc"}
    for t_key in ("vi_tri", "van_toc", "gia_toc"):
        def make_tbl_cb(k, var):
            return lambda: dothi.set_subplot_visibility(k, var.get())
        ttk.Checkbutton(table_ctrl, text=tbl_names[t_key], variable=tbl_vars[t_key],
                        command=make_tbl_cb(t_key, tbl_vars[t_key])).pack(side="left", padx=3)
    mode_norm_map = {
        "van_toc": "van_toc", "vận tốc": "van_toc", "v_tcp": "van_toc",
        "gia_toc": "gia_toc", "gia tốc": "gia_toc", "a_tcp": "gia_toc",
        "vi_tri": "vi_tri", "vị trí": "vi_tri", "xyz": "vi_tri", "tcp": "vi_tri",
        "rpy": "rpy", "roll_pitch_yaw": "rpy", "huong": "rpy",
        "goc_rpy": "rpy", "góc r-p-y": "rpy", "góc rpy": "rpy",
    }
    mode_norm = mode_norm_map.get(str(mode or "vi_tri").strip().lower(), "vi_tri")
    win.active_mode = mode_norm
    space_ctrl = ttk.LabelFrame(top_ctrl_row2, text="Hệ tọa độ", padding=2)
    space_ctrl.pack(side="left", padx=4)
    space_var = tk.StringVar(master=win, value="rpy" if mode_norm == "rpy" else "xyz")
    def _on_space_change():
        sp = space_var.get()
        dothi.set_display_space(sp)
        lbl_set = labels_comp_rpy if sp == "rpy" else labels_comp_xyz
        for ck_k, ck_w in comp_checks.items():
            try:
                ck_w.configure(text=lbl_set[ck_k])
            except Exception:
                pass
        if sp == "rpy":
            win.title("ĐỒ THỊ HƯỚNG ĐẦU CÔNG TÁC TCP (ROLL / PITCH / YAW)")
        else:
            win.title("ĐỒ THỊ KHÔNG GIAN DESCARTES (TCP)")
    ttk.Radiobutton(space_ctrl, text="XYZ (mm)", variable=space_var, value="xyz", command=_on_space_change).pack(side="left", padx=2)
    ttk.Radiobutton(space_ctrl, text="RPY (độ)", variable=space_var, value="rpy", command=_on_space_change).pack(side="left", padx=2)
    if mode_norm == "rpy":
        _on_space_change()
        if single_table:
            for t_key in ("vi_tri", "van_toc", "gia_toc"):
                is_act = (t_key == "vi_tri")
                tbl_vars[t_key].set(is_act)
                dothi.set_subplot_visibility(t_key, is_act)
    elif single_table or mode_norm in ("van_toc", "gia_toc"):
        target_tbl = mode_norm if mode_norm in ("vi_tri", "van_toc", "gia_toc") else "vi_tri"
        for t_key in ("vi_tri", "van_toc", "gia_toc"):
            is_act = (t_key == target_tbl)
            tbl_vars[t_key].set(is_act)
            dothi.set_subplot_visibility(t_key, is_act)
    if initial_comp is not None:
        comp_norm = dothi._resolve_comp_key(initial_comp)
        if comp_norm in vars_comp:
            for c_k in ("x", "y", "z", "tangential"):
                is_c = (c_k == comp_norm)
                vars_comp[c_k].set(is_c)
                dothi.set_line_visibility(c_k, is_c)
    if hasattr(dothi, "reflow_visible_axes"):
        dothi.reflow_visible_axes()
    ttk.Button(top_ctrl_row2, text="Reset View", command=dothi.reset_time_window).pack(side="left", padx=4)
    cart_mode_badge_var = tk.StringVar(master=win, value="")
    _cart_badge_tip = [""]
    cart_mode_badge_lbl = ttk.Label(top_ctrl_row2, textvariable=cart_mode_badge_var, foreground="#0f766e", font=("Segoe UI", 9, "bold"))
    cart_mode_badge_lbl.pack(side="left", padx=(6, 2))
    _bind_plot_tooltip(cart_mode_badge_lbl, lambda: _cart_badge_tip[0])
    def set_cart_motion_mode_info(info=None):
        from .plot_data import format_motion_mode_tooltip
        txt = dothi.set_motion_mode_info(info) or ""
        _cart_badge_tip[0] = format_motion_mode_tooltip(info) or txt
        short_txt = txt if len(txt) <= 38 else (txt[:35].rstrip() + "…")
        cart_mode_badge_var.set(short_txt)
        return txt
    nav_ctrl_joint = ttk.Frame(win, padding=(14, 4, 14, 4))
    nav_ctrl_joint.pack(fill="x", before=dothi.canvas.get_tk_widget() if dothi.canvas is not None else None)
    attach_unified_view_controls(
        win, dothi.fig, dothi.axes, dothi.canvas, is_3d=False, reset_cb=dothi.reset_time_window,
        parent_frame=nav_ctrl_joint, legend_cb=lambda vis: (dothi.set_legend_visible(vis), getattr(dothi, "_sync_legend_pickers", lambda: None)())
    )
    _attach_2d_subplot_ux(win, dothi, is_cartesian=True, status_var=cart_status_var, cursor_enabled_var=cart_cursor_en_var)
    try:
        win.bind("<r>", lambda e: dothi.reset_time_window())
        win.bind("<R>", lambda e: dothi.reset_time_window())
    except Exception:
        pass
    _poll_id = None
    _closing = False
    _last_cart_sig = None
    _CART_SIG_KEYS = (
        "t_plan", "t_calc", "calc_times", "times", "xyz_plan", "xyz_calc", "calc_xyz", "xyz_points",
        "t_stm", "stm_times", "xyz_stm", "stm_xyz",
        "t_enc", "enc_times", "xyz_enc", "enc_xyz",
        "rpy_plan", "rpy_calc", "rpy_stm", "rpy_enc",
        "q_plan", "q_calc", "q_stm", "q_enc", "t_end", "preserve_view", "motion_mode",
    )
    def _sig_val(item):
        if item is None:
            return None
        if isinstance(item, bool):
            return item
        if isinstance(item, (int, float)):
            fv = float(item)
            return round(fv, 6) if math.isfinite(fv) else "nan"
        if not hasattr(item, "__len__") or len(item) == 0:
            return None
        arr = np.asarray(item, dtype=np.float64)
        r = np.ravel(arr)
        v0 = round(float(r[0]), 4) if math.isfinite(float(r[0])) else "nan"
        vm = round(float(r[len(r) >> 1]), 4) if math.isfinite(float(r[len(r) >> 1])) else "nan"
        vl = round(float(r[-1]), 4) if math.isfinite(float(r[-1])) else "nan"
        vs_raw = float(np.nansum(r))
        vs = round(vs_raw, 3) if math.isfinite(vs_raw) else "nan"
        n_fin = int(np.count_nonzero(np.isfinite(r)))
        return (arr.shape, n_fin, v0, vm, vl, vs)
    def _extract_cart_times(payload):
        if isinstance(payload, dict):
            for k in ("times", "t_plan", "t_calc", "calc_times", "t_stm", "stm_times", "t_enc", "enc_times"):
                v = payload.get(k)
                if v is not None:
                    return v
            return None
        if isinstance(payload, (tuple, list)) and len(payload) > 0:
            return payload[0]
        return None
    def _cart_content_sig(res_payload, t_len, t_last):
        parts = [t_len, round(float(t_last), 6) if math.isfinite(float(t_last)) else "nan"]
        if isinstance(res_payload, dict):
            for k in _CART_SIG_KEYS:
                if k in res_payload:
                    parts.append((k, _sig_val(res_payload.get(k))))
        else:
            for item in res_payload[1:8]:
                parts.append(_sig_val(item))
        return tuple(parts)
    def poll():
        nonlocal _poll_id, _last_cart_sig
        if _closing:
            return
        try:
            if not win.winfo_exists():
                return
        except Exception:
            return
        if get_data_cb is not None:
            try:
                res = get_data_cb()
                if res is not None:
                    t = _extract_cart_times(res)
                    t_len = len(t) if hasattr(t, '__len__') else 0
                    try:
                        t_tail = t[-1]
                        t_last = float(t_tail) if isinstance(t_tail, (int, float)) else float(np.ravel(t_tail)[-1]) if t_len > 0 else 0.0
                    except (TypeError, ValueError, IndexError):
                        t_last = 0.0
                    sig = _cart_content_sig(res, t_len, t_last)
                    if sig != _last_cart_sig:
                        _last_cart_sig = sig
                        transfer_decimated_telemetry_to_cartesian(dothi, res)
                        if isinstance(res, dict) and res.get("motion_mode") is not None:
                            set_cart_motion_mode_info(res.get("motion_mode"))
                        if hasattr(dothi, "_sync_legend_pickers"):
                            dothi._sync_legend_pickers()
                        if dothi.canvas is not None:
                            dothi.canvas.draw_idle()
            except Exception:
                pass
        try:
            if not _closing and win.winfo_exists():
                _poll_id = win.after(200, poll)
        except Exception:
            pass
    _orig_destroy_cart = win.destroy
    def on_close_cart():
        nonlocal _closing, _poll_id
        if _closing:
            return
        _closing = True
        try:
            if _poll_id is not None:
                win.after_cancel(_poll_id)
                _poll_id = None
        except Exception:
            pass
        try:
            dothi.close()
        except Exception:
            pass
        try:
            _orig_destroy_cart()
        except Exception:
            pass
    win.protocol("WM_DELETE_WINDOW", on_close_cart)
    win.destroy = on_close_cart
    if get_data_cb is not None:
        poll()
    win.dothi = dothi
    win.axes = dothi.axes
    win.lines = dothi.lines
    win.export_csv = dothi.export_csv
    win.set_time_window = dothi.set_time_window
    win.reset_time_window = dothi.reset_time_window
    win.reset_view = dothi.reset_time_window
    win.set_line_visibility = dothi.set_line_visibility
    win.set_line_visible = dothi.set_line_visibility
    win.get_line_visible = dothi.get_line_visible
    win.set_subplot_visibility = dothi.set_subplot_visibility
    win.set_subplot_visible = dothi.set_subplot_visibility
    win.get_subplot_visible = dothi.get_subplot_visible
    win.set_single_line_visibility = dothi.set_single_line_visibility
    win.set_single_line_visible = dothi.set_single_line_visibility
    win.get_single_line_visible = dothi.get_single_line_visible
    win.set_motion_mode_info = set_cart_motion_mode_info
    win.downsample_signal = lambda t, y, max_pts=1000: lttb_downsampling(t, y, n_bins=max_pts)
    return win
def downsample_signal(times, values, max_points=1000):
    from .plot_data import lttb_downsampling
    return lttb_downsampling(times, values, n_bins=max_points)
def open_joint_kinematics(root, points_or_t=None, q_calc=None, *, che_do="vi_tri", dt_or_t=None, get_data_cb=None):
    from .plot_data import planned_kinematics
    win = show_joint_graph(root, che_do=che_do, get_data_cb=get_data_cb)
    if points_or_t is not None:
        if q_calc is not None:
            kin = planned_kinematics(q_calc, dt_or_t=points_or_t)
        else:
            kin = planned_kinematics(points_or_t, dt_or_t=dt_or_t)
        win.dothi.set_data(kin["t"], kin["q_deg"])
        win.kinematics = kin
    return win
def open_cartesian_kinematics(root, points_or_t=None, q_or_xyz=None, *, mode="vi_tri", dt_or_t=None, get_data_cb=None):
    from .plot_data import planned_kinematics
    win = show_cartesian_graph(root, mode=mode, get_data_cb=get_data_cb)
    if points_or_t is not None:
        if q_or_xyz is not None:
            arr = np.asarray(q_or_xyz, dtype=np.float64)
            if arr.ndim == 2 and arr.shape[1] == 3:
                t_arr = np.asarray(points_or_t, dtype=np.float64).ravel()
                win.dothi.set_data(t_arr, arr)
                return win
            kin = planned_kinematics(arr, dt_or_t=points_or_t)
        else:
            kin = planned_kinematics(points_or_t, dt_or_t=dt_or_t)
        win.dothi.set_data(kin["t"], kin["xyz_mm"], rpy_calc=kin.get("rpy_deg"))
        win.kinematics = kin
    return win
def open_custom_graph(root, points_or_t=None, values=None, *, graph_type="joint", che_do="vi_tri", dt_or_t=None, get_data_cb=None):
    gt = str(graph_type or "joint").strip().lower()
    if gt in ("cartesian", "descartes", "tcp", "xyz", "v_tcp", "a_tcp"):
        return open_cartesian_kinematics(
            root, points_or_t=points_or_t, q_or_xyz=values, mode=che_do, dt_or_t=dt_or_t, get_data_cb=get_data_cb
        )
    return open_joint_kinematics(
        root, points_or_t=points_or_t, q_calc=values, che_do=che_do, dt_or_t=dt_or_t, get_data_cb=get_data_cb
    )
def transfer_decimated_telemetry_to_joint(dothi, telemetry_data, *, preserve_view=False):
    if dothi is None or telemetry_data is None:
        return
    kw = {"preserve_view": True} if preserve_view else {}
    if isinstance(telemetry_data, (tuple, list)):
        n = len(telemetry_data)
        if n == 2:
            dothi.set_data(telemetry_data[0], telemetry_data[1], **kw)
        elif n == 3:
            dothi.set_data(telemetry_data[0], telemetry_data[1], telemetry_data[2], **kw)
        elif n == 4:
            dothi.set_data(telemetry_data[0], telemetry_data[1], telemetry_data[2], telemetry_data[3], **kw)
        elif n >= 7:
            if telemetry_data[6] is not None:
                kw["t_end"] = telemetry_data[6]
            dothi.set_data(
                telemetry_data[0], telemetry_data[1], telemetry_data[2], telemetry_data[3],
                t_stm=telemetry_data[4], t_enc=telemetry_data[5], **kw,
            )
        elif n == 6:
            dothi.set_data(
                telemetry_data[0], telemetry_data[1], telemetry_data[2], telemetry_data[3],
                t_stm=telemetry_data[4], t_enc=telemetry_data[5], **kw,
            )
        elif n == 5:
            dothi.set_data(
                telemetry_data[0], telemetry_data[1], telemetry_data[2], telemetry_data[3],
                t_stm=telemetry_data[4], **kw,
            )
    elif isinstance(telemetry_data, dict):
        if telemetry_data.get("preserve_view"):
            kw["preserve_view"] = True
        if telemetry_data.get("t_end") is not None:
            kw["t_end"] = telemetry_data.get("t_end")
        if telemetry_data.get("motion_mode") is not None:
            kw["motion_mode"] = telemetry_data.get("motion_mode")
        if telemetry_data.get("q_raw") is not None:
            kw["q_raw"] = telemetry_data.get("q_raw")
        if telemetry_data.get("t_raw") is not None:
            kw["raw_times"] = telemetry_data.get("t_raw")
        elif telemetry_data.get("raw_times") is not None:
            kw["raw_times"] = telemetry_data.get("raw_times")
        for _sc_k in ("step_scales", "enc_scales", "commanded_steps", "stm_steps", "encoder_counts", "enc_counts", "ppr", "k6_ppr"):
            if telemetry_data.get(_sc_k) is not None:
                kw[_sc_k] = telemetry_data.get(_sc_k)
        times_val = _extract_times(telemetry_data)
        t_stm = telemetry_data.get("t_stm") if telemetry_data.get("t_stm") is not None else telemetry_data.get("stm_times")
        t_enc = telemetry_data.get("t_enc") if telemetry_data.get("t_enc") is not None else telemetry_data.get("enc_times")
        if t_stm is not None or t_enc is not None:
            dothi.set_data(
                times_val,
                telemetry_data.get("q_calc"),
                telemetry_data.get("q_stm"),
                telemetry_data.get("q_enc"),
                t_stm=t_stm,
                t_enc=t_enc,
                **kw,
            )
        else:
            dothi.set_data(
                times_val,
                telemetry_data.get("q_calc"),
                telemetry_data.get("q_stm"),
                telemetry_data.get("q_enc"),
                **kw,
            )
def transfer_decimated_telemetry_to_cartesian(dothi, telemetry_data, *, preserve_view=False):
    if dothi is None or telemetry_data is None:
        return
    kw = {"preserve_view": True} if preserve_view else {}
    if isinstance(telemetry_data, (tuple, list)):
        n = len(telemetry_data)
        if n == 2:
            dothi.set_data(telemetry_data[0], telemetry_data[1], **kw)
        elif n == 3:
            dothi.set_data(telemetry_data[0], telemetry_data[1], t_xyz=telemetry_data[2], **kw)
        elif n == 4:
            dothi.set_data(
                telemetry_data[0], telemetry_data[1],
                xyz_calc=telemetry_data[1], stm_xyz=telemetry_data[2], enc_xyz=telemetry_data[3], **kw,
            )
        elif n == 5:
            if telemetry_data[4] is not None and not hasattr(telemetry_data[4], "__len__"):
                kw["t_end"] = telemetry_data[4]
            dothi.set_data(
                telemetry_data[0], telemetry_data[1],
                xyz_calc=telemetry_data[1], stm_xyz=telemetry_data[2], enc_xyz=telemetry_data[3], **kw,
            )
        elif n >= 6:
            if n >= 7 and telemetry_data[6] is not None:
                kw["t_end"] = telemetry_data[6]
            dothi.set_data(
                telemetry_data[0], telemetry_data[1],
                xyz_calc=telemetry_data[1], stm_xyz=telemetry_data[2], enc_xyz=telemetry_data[3],
                stm_times=telemetry_data[4], enc_times=telemetry_data[5], **kw,
            )
    elif isinstance(telemetry_data, dict):
        if telemetry_data.get("preserve_view"):
            kw["preserve_view"] = True
        if telemetry_data.get("t_end") is not None:
            kw["t_end"] = telemetry_data.get("t_end")
        if telemetry_data.get("motion_mode") is not None:
            kw["motion_mode"] = telemetry_data.get("motion_mode")
        times_val = _extract_times(telemetry_data)
        for opt_k in ("t_xyz", "xyz_calc", "calc_xyz", "stm_xyz", "xyz_stm", "enc_xyz", "xyz_enc", "rpy_calc", "rpy_stm", "rpy_enc", "stm_times", "t_stm", "enc_times", "t_enc", "calc_times", "t_calc", "q_calc", "q_stm", "q_enc", "joint_angles", "step_scales", "enc_scales", "commanded_steps", "stm_steps", "encoder_counts", "enc_counts", "ppr", "k6_ppr"):
            if opt_k in telemetry_data and telemetry_data.get(opt_k) is not None:
                kw[opt_k] = telemetry_data.get(opt_k)
            elif opt_k in ("xyz_calc", "calc_xyz") and opt_k in telemetry_data:
                kw[opt_k] = telemetry_data.get(opt_k)
        if "xyz_calc" not in kw and "calc_xyz" not in kw and "xyz_plan" in telemetry_data:
            kw["xyz_calc"] = telemetry_data.get("xyz_plan")
        if "calc_times" not in kw and "t_calc" not in kw and telemetry_data.get("t_plan") is not None:
            kw["t_calc"] = telemetry_data.get("t_plan")
        if "rpy_calc" not in kw and telemetry_data.get("rpy_plan") is not None:
            kw["rpy_calc"] = telemetry_data.get("rpy_plan")
        if "q_calc" not in kw and telemetry_data.get("q_plan") is not None:
            kw["q_calc"] = telemetry_data.get("q_plan")
        eff_qc = kw.get("q_calc") if kw.get("q_calc") is not None else kw.get("joint_angles")
        eff_qs = kw.get("q_stm")
        eff_qe = kw.get("q_enc")
        if (kw.get("rpy_calc") is None and eff_qc is not None) or (kw.get("rpy_stm") is None and eff_qs is not None) or (kw.get("rpy_enc") is None and eff_qe is not None):
            from .plot_data import extract_tcp_rpy_deg_from_joints
            if kw.get("rpy_calc") is None and eff_qc is not None:
                kw["rpy_calc"] = extract_tcp_rpy_deg_from_joints(eff_qc, unwrap=True)
            if kw.get("rpy_stm") is None and eff_qs is not None:
                kw["rpy_stm"] = extract_tcp_rpy_deg_from_joints(eff_qs, unwrap=True)
            if kw.get("rpy_enc") is None and eff_qe is not None:
                kw["rpy_enc"] = extract_tcp_rpy_deg_from_joints(eff_qe, unwrap=True)
        pts = telemetry_data.get("xyz_points")
        if pts is None:
            for p_k in ("xyz_calc", "calc_xyz", "xyz_plan"):
                if telemetry_data.get(p_k) is not None:
                    pts = telemetry_data.get(p_k)
                    break
        if pts is None and kw.get("xyz_calc") is None and kw.get("calc_xyz") is None and eff_qc is not None:
            try:
                from .plot_data import fk_tcp_batch
                qc_fk = np.asarray(eff_qc, dtype=np.float64).reshape((-1, 6))
                if len(qc_fk) >= 2:
                    calc_xyz_fk = np.full((len(qc_fk), 3), np.nan, dtype=np.float64)
                    fin_qc = np.all(np.isfinite(qc_fk), axis=1)
                    if np.any(fin_qc):
                        calc_xyz_fk[fin_qc] = fk_tcp_batch(np.radians(qc_fk[fin_qc]))
                    pts = calc_xyz_fk
                    kw["xyz_calc"] = calc_xyz_fk
            except Exception:
                pass
        dothi.set_data(times_val, pts, **kw)
def slice_viewport_window(times, *signal_arrays, t_min=None, t_max=None):
    if times is None or len(times) == 0:
        return (times,) + signal_arrays
    t_arr = np.asarray(times)
    n = len(t_arr)
    if n == 0:
        return (times,) + signal_arrays
    i_start = 0
    i_end = n
    if t_min is not None:
        i_start = int(np.searchsorted(t_arr, t_min, side="left"))
        if i_start > 0:
            i_start -= 1
    if t_max is not None:
        i_end = int(np.searchsorted(t_arr, t_max, side="right"))
        if i_end < n:
            i_end += 1
    if i_start >= i_end:
        i_start = max(0, min(i_start, n - 1))
        i_end = min(n, i_start + 1)
    t_slice = t_arr[i_start:i_end]
    res_signals = []
    for sig in signal_arrays:
        if sig is None:
            res_signals.append(None)
        else:
            s_arr = np.asarray(sig)
            if len(s_arr) == n:
                res_signals.append(s_arr[i_start:i_end])
            else:
                res_signals.append(sig)
    return (t_slice, *res_signals)
def decimate_minmax_envelope_batch(times, values, target_points=2000):
    t = times if (isinstance(times, np.ndarray) and times.dtype == np.float64 and times.ndim == 1) else np.asarray(times, dtype=np.float64).ravel()
    y = values if (isinstance(values, np.ndarray) and values.dtype == np.float64) else np.asarray(values, dtype=np.float64)
    n = len(t)
    target_pts = max(16, int(target_points))
    if n <= target_pts or n <= 4:
        return t, y
    is_1d = (y.ndim == 1)
    y_2d = y[:, None] if is_1d else y
    cols = y_2d.shape[1]
    s_chk = float(np.sum(y_2d)) + float(np.sum(t))
    all_fin = bool(np.isfinite(s_chk) or (np.all(np.isfinite(y_2d)) and np.all(np.isfinite(t))))
    fin_mask = None if all_fin else (np.isfinite(y_2d) & np.isfinite(t)[:, None])
    y_min_work = y_2d if all_fin else np.where(fin_mask, y_2d, np.inf)
    y_max_work = y_2d if all_fin else np.where(fin_mask, y_2d, -np.inf)
    nonfin_parts = []
    if not all_fin:
        nonfin_idx = np.flatnonzero(~np.all(fin_mask, axis=1))
        if len(nonfin_idx) > 0:
            nonfin_parts.append(nonfin_idx)
            prev_idx = nonfin_idx[nonfin_idx > 0] - 1
            next_idx = nonfin_idx[nonfin_idx < (n - 1)] + 1
            if len(prev_idx) > 0:
                nonfin_parts.append(prev_idx)
            if len(next_idx) > 0:
                nonfin_parts.append(next_idx)
    nonfin_unique = np.unique(np.concatenate(nonfin_parts)) if nonfin_parts else np.empty(0, dtype=np.intp)
    if target_pts >= 256:
        tail_span = min(max(16, int(round(0.12 * n))), max(target_pts // 4, int(round(0.10 * n))))
        tail_budget = min(tail_span, max(160, int(round(0.24 * target_pts))))
        tail_start = max(0, n - tail_span)
        tail_grid = np.linspace(tail_start, n - 1, tail_budget, dtype=np.intp)
    else:
        tail_grid = np.array([n - 1], dtype=np.intp)
    nf_cap = min(len(nonfin_unique), target_pts // 3)
    budget = max(4, target_pts - 2 - nf_cap - (len(tail_grid) if len(tail_grid) > 1 else 0))
    n_bins = max(2, min(n // 2, budget // 2 if cols == 1 else max(budget // max(2, 2 * cols), budget // 3)))
    bin_sz = max(1, (n + n_bins - 1) // n_bins)
    nb = max(1, n // bin_sz)
    usable = nb * bin_sz
    base_off = (np.arange(nb, dtype=np.intp) * bin_sz)[:, None]
    idx_min = (base_off + np.argmin(y_min_work[:usable].reshape(nb, bin_sz, cols), axis=1)).ravel()
    idx_max = (base_off + np.argmax(y_max_work[:usable].reshape(nb, bin_sz, cols), axis=1)).ravel()
    parts = [np.array([0, n - 1], dtype=np.intp), idx_min, idx_max, tail_grid]
    if usable < n:
        parts.append(np.arange(usable, n, dtype=np.intp))
    if len(nonfin_unique) > 0:
        parts.append(nonfin_unique)
    keep_idx = np.unique(np.concatenate(parts))
    min_floor = min(n, int(np.ceil(0.80 * target_pts)))
    if len(keep_idx) < min_floor:
        grid_idx = np.linspace(0, n - 1, target_pts, dtype=np.intp)
        keep_idx = np.unique(np.concatenate((keep_idx, grid_idx)))
    if len(keep_idx) > target_pts:
        mand_parts = [
            np.array([0, n - 1], dtype=np.intp),
            np.argmin(y_min_work, axis=0).ravel(),
            np.argmax(y_max_work, axis=0).ravel(),
        ]
        if len(nonfin_unique) > 0:
            rem_nf = max(0, min(len(nonfin_unique), max(2, target_pts // 3)))
            if rem_nf > 0:
                mand_parts.append(nonfin_unique[np.linspace(0, len(nonfin_unique) - 1, rem_nf, dtype=np.intp)])
        if len(tail_grid) > 1:
            cur_m = len(np.unique(np.concatenate(mand_parts)))
            allow_tail = max(0, min(len(tail_grid), int(0.30 * target_pts), target_pts - cur_m))
            if allow_tail > 1:
                mand_parts.append(tail_grid[np.linspace(0, len(tail_grid) - 1, allow_tail, dtype=np.intp)])
        mand = np.unique(np.concatenate(mand_parts))
        if len(mand) >= target_pts:
            sel_m = np.linspace(0, len(mand) - 1, target_pts, dtype=np.intp)
            keep_idx = mand[sel_m]
            keep_idx[0] = 0
            keep_idx[-1] = n - 1
            keep_idx = np.unique(keep_idx)
        else:
            rem_cand = keep_idx[~np.isin(keep_idx, mand)]
            need = target_pts - len(mand)
            if len(rem_cand) > need:
                picked = rem_cand[np.linspace(0, len(rem_cand) - 1, need, dtype=np.intp)]
                keep_idx = np.unique(np.concatenate((mand, picked)))
            else:
                keep_idx = np.unique(np.concatenate((mand, rem_cand)))
    return t[keep_idx], (y_2d[keep_idx, 0] if is_1d else y_2d[keep_idx])


# ISA-101 MATLAB Light Diagnostic Toplevels: LQR Comparison, Live LQR, FFT
_DIAG_AXIS_COLORS = ("#0284c7", "#dc2626", "#15803d", "#b45309", "#0f766e", "#334155")
_LEG_KW = dict(frameon=True, facecolor="#ffffff", edgecolor="#cbd5e1", framealpha=0.92)


def _style_matlab_light_ax(ax, title="", xlabel="", ylabel=""):
    ax.set_facecolor("#ffffff")
    ax.grid(True, color="#e2e8f0", linestyle="-", linewidth=0.75)
    ax.set_axisbelow(True)
    for sp in ax.spines.values():
        sp.set_color("#cbd5e1")
        sp.set_linewidth(0.85)
    ax.tick_params(axis="both", which="major", labelsize=8.4, colors="#334155", length=3.2)
    if title:
        ax.set_title(title, fontsize=9.4, fontweight="bold", color="#0f172a", pad=6)
    if xlabel:
        ax.set_xlabel(xlabel, fontsize=8.4, color="#334155")
    if ylabel:
        ax.set_ylabel(ylabel, fontsize=8.4, color="#334155")
    try:
        ax.ticklabel_format(axis="both", style="plain", useOffset=False)
    except Exception:
        pass


class _DiagCursorAdapter:
    __slots__ = ("axes", "canvas", "lines", "_cb_cids", "_chrome_dirty", "fast_caches", "che_do", "display_space", "toolbar", "_cursor_api")

    def __init__(self, axes, canvas, cids):
        self.axes, self.canvas, self.lines, self._cb_cids = axes, canvas, {}, cids
        self._chrome_dirty, self.fast_caches, self.che_do, self.display_space, self.toolbar, self._cursor_api = False, (), "diag", "diag", None, None


def _attach_diag_ux(win, fig, axes_list, canvas, nav_bar, status_var, cursor_en_var, meta_map, reset_cb, lock_cb=None):
    cids, pan_state, ax_set = [], {"active": False, "ax": None}, set(axes_list)
    adapter = _DiagCursorAdapter(axes_list, canvas, cids)
    cursor_api = _attach_matlab_data_cursor(
        win, adapter, is_cartesian=False, status_var=status_var,
        enabled_var=cursor_en_var, pan_state=pan_state, custom_axes_meta=meta_map,
    )
    attach_unified_view_controls(win, fig, axes_list, canvas, is_3d=False, reset_cb=reset_cb, parent_frame=nav_bar, cids_out=cids)

    def _on_press(ev):
        ax = getattr(ev, "inaxes", None)
        if ax is None or ax not in ax_set or not ax.get_visible():
            return
        btn = getattr(ev, "button", None)
        if btn == 3 and cursor_api is not None:
            pan_state["active"] = False
            snap = cursor_api["find_nearest"](ax, ev, max_px=28.0)
            if snap is not None:
                cursor_api["pin_point"](snap)
            return
        if btn != 1:
            return
        if getattr(ev, "dblclick", False):
            pan_state["active"] = False
            reset_cb()
            return
        if _is_shift_event(ev) and cursor_api is not None:
            pan_state["active"] = False
            if cursor_en_var is None or bool(cursor_en_var.get()):
                snap = cursor_api["find_nearest"](ax, ev, max_px=28.0)
                if snap is not None:
                    cursor_api["pin_point"](snap)
            return
        pan_state.update(
            active=True, ax=ax, x_px=float(getattr(ev, "x", 0.0) or 0.0), y_px=float(getattr(ev, "y", 0.0) or 0.0),
            xlim=ax.get_xlim(), ylim=ax.get_ylim(), bbox=ax.bbox,
        )

    def _on_motion(ev):
        if not pan_state.get("active") or pan_state.get("ax") is None:
            return
        ex, ey = getattr(ev, "x", None), getattr(ev, "y", None)
        if ex is None or ey is None or math.hypot(float(ex) - pan_state["x_px"], float(ey) - pan_state["y_px"]) < 4.0:
            return
        ax, (x0, x1), (y0, y1) = pan_state["ax"], pan_state["xlim"], pan_state["ylim"]
        dx_d = -(float(ex) - pan_state["x_px"]) * (x1 - x0) / max(1.0, float(pan_state["bbox"].width))
        dy_d = -(float(ey) - pan_state["y_px"]) * (y1 - y0) / max(1.0, float(pan_state["bbox"].height))
        ax.set_xlim(x0 + dx_d, x1 + dx_d)
        ax.set_ylim(y0 + dy_d, y1 + dy_d)
        if callable(lock_cb):
            lock_cb()
        canvas.draw_idle()

    def _on_release(_ev):
        pan_state["active"] = False
        pan_state["ax"] = None

    try:
        cids.extend([
            canvas.mpl_connect("button_press_event", _on_press),
            canvas.mpl_connect("motion_notify_event", _on_motion),
            canvas.mpl_connect("button_release_event", _on_release),
        ])
        win.bind("<r>", lambda _e: reset_cb())
        win.bind("<R>", lambda _e: reset_cb())
    except Exception:
        pass
    return cids, cursor_api


def _bind_diag_lifecycle(win, fig, canvas, cids, poll_cb=None, interval_ms=250):
    state = {"closing": False, "poll_id": None}
    orig_destroy = win.destroy

    def _on_close():
        if state["closing"]:
            return
        state["closing"] = True
        if state["poll_id"] is not None:
            try:
                win.after_cancel(state["poll_id"])
            except Exception:
                pass
            state["poll_id"] = None
        try:
            from .plot_data import _close_mpl_figure, _teardown_mpl_tk_widgets
            _teardown_mpl_tk_widgets(canvas, None, cids)
            _close_mpl_figure(fig)
        except Exception:
            pass
        try:
            orig_destroy()
        except Exception:
            pass

    win.protocol("WM_DELETE_WINDOW", _on_close)
    win.destroy = _on_close
    if callable(poll_cb):
        def _loop():
            if state["closing"]:
                return
            try:
                if not win.winfo_exists():
                    return
            except Exception:
                return
            poll_cb()
            try:
                if not state["closing"] and win.winfo_exists():
                    state["poll_id"] = win.after(interval_ms, _loop)
            except Exception:
                pass
        _loop()
    else:
        canvas.draw_idle()


def _pick_first_arr(d, keys, cols=None):
    if not isinstance(d, dict):
        return None
    for k in keys:
        v = d.get(k)
        if v is not None:
            arr = np.asarray(v, dtype=np.float64)
            if arr.size == 0:
                continue
            if cols is not None:
                if arr.ndim == 2 and arr.shape[1] >= cols:
                    return arr[:, :cols]
                continue
            return arr.ravel()
    return None


def _autoscale_y_safe(ax, y_vals, *, min_span=0.1, floor_zero=False):
    fin = y_vals[np.isfinite(y_vals)] if y_vals is not None and len(y_vals) > 0 else np.empty(0, dtype=np.float64)
    if len(fin) == 0:
        ax.set_ylim(0.0 if floor_zero else -min_span, min_span)
        return
    lo, hi = float(np.min(fin)), float(np.max(fin))
    pad = max(0.08 * (hi - lo), 0.5 * min_span if (hi - lo) < min_span else 0.0)
    y0 = 0.0 if floor_zero else (lo - pad)
    y1 = max(y0 + max(min_span, 0.1), hi + max(pad, 0.08 * max(abs(hi), min_span)))
    ax.set_ylim(y0, y1)


def show_lqr_comparison_window(
    root,
    comp_result,
    title="So sánh PD vs LQR vs Deep-LQR V6 Encoder",
):
    """Hiển thị đối chiếu 2×2 MATLAB Light giữa PD cố định, LQR tuyến tính và Deep-LQR V6 Encoder."""
    _ensure_mpl_vn_fonts()
    res = comp_result if isinstance(comp_result, dict) else {}
    t_s = _pick_first_arr(res, ("t_s", "times", "t", "time_s"))
    tcp_ref = _pick_first_arr(res, ("tcp_ref_mm", "tcp_ref", "xyz_ref_mm"), cols=3)
    tcp_pd = _pick_first_arr(res, ("tcp_pd_mm", "tcp_pd", "tcp_open_mm", "tcp_uncomp_mm"), cols=3)
    tcp_deep = _pick_first_arr(res, ("tcp_deep_mm", "tcp_deep_lqr_mm", "tcp_deep_lqr_enc_mm", "tcp_lqr_enc_mm", "tcp_v6_mm"), cols=3)
    if tcp_deep is not None:
        tcp_lqr = _pick_first_arr(res, ("tcp_lqr_mm", "tcp_lqr_lin_mm", "tcp_linear_lqr_mm"), cols=3)
    else:
        tcp_lqr = _pick_first_arr(res, ("tcp_lqr_lin_mm", "tcp_linear_lqr_mm"), cols=3)
        tcp_deep = _pick_first_arr(res, ("tcp_lqr_mm",), cols=3)
    for k_sub, var_nm in (("pd", "pd"), ("lqr", "lqr"), ("deep_lqr", "deep")):
        if isinstance(res.get(k_sub), dict):
            arr_n = _pick_first_arr(res[k_sub], ("tcp_mm", "tcp_link_mm"), cols=3)
            if var_nm == "pd" and tcp_pd is None:
                tcp_pd = arr_n
            elif var_nm == "lqr" and tcp_lqr is None:
                tcp_lqr = arr_n
            elif var_nm == "deep" and tcp_deep is None:
                tcp_deep = arr_n

    n_pts = next((len(a) for a in (t_s, tcp_ref, tcp_deep, tcp_pd, tcp_lqr) if a is not None and len(a) > 0), 1)
    if t_s is None:
        t_s = np.arange(n_pts, dtype=np.float64) * 0.001

    def _err3(keys, tcp_a):
        ea = _pick_first_arr(res, keys)
        if ea is not None:
            return ea
        if tcp_a is not None and tcp_ref is not None:
            m = min(len(tcp_a), len(tcp_ref))
            return np.linalg.norm(tcp_a[:m] - tcp_ref[:m], axis=1)
        return None

    err_pd = _err3(("err_pd_mm", "err_open_mm"), tcp_pd)
    err_deep = _err3(("err_deep_mm", "err_deep_lqr_mm", "err_lqr_enc_mm"), tcp_deep)
    err_lqr = _err3(("err_lqr_mm", "err_lqr_lin_mm"), tcp_lqr) if tcp_lqr is not None else _pick_first_arr(res, ("err_lqr_lin_mm",))
    rmse_map = res.get("rmse_mm") if isinstance(res.get("rmse_mm"), dict) else {}

    def _rmse(keys, sub_k, ea):
        for k in keys:
            v = res.get(k)
            if v is not None and math.isfinite(float(v)):
                return float(v)
        if rmse_map.get(sub_k) is not None and math.isfinite(float(rmse_map[sub_k])):
            return float(rmse_map[sub_k])
        return float(np.sqrt(np.mean(ea * ea))) if (ea is not None and len(ea) > 0) else float("nan")

    rmse_pd = _rmse(("rmse_pd_mm", "rmse_open_mm"), "pd", err_pd)
    rmse_deep = _rmse(("rmse_deep_mm", "rmse_deep_lqr_mm", "rmse_deep_lqr_enc_mm", "rmse_lqr_enc_mm"), "deep_lqr_enc", err_deep)
    if not math.isfinite(rmse_deep) and res.get("rmse_lqr_mm") is not None and tcp_lqr is None:
        rmse_deep = float(res["rmse_lqr_mm"])
    rmse_lqr = _rmse(("rmse_lqr_lin_mm", "rmse_lqr_mm") if tcp_lqr is not None else ("rmse_lqr_lin_mm",), "lqr", err_lqr)
    improve_x = (rmse_pd / rmse_deep) if (math.isfinite(rmse_pd) and math.isfinite(rmse_deep) and rmse_deep > 1e-9) else float("nan")
    d_raw = res.get("max_abs_drift_steps")
    if d_raw is None and res.get("drift_steps") is not None:
        da = np.asarray(res["drift_steps"], dtype=np.float64).ravel()
        drift_steps = int(round(float(np.max(np.abs(da))))) if da.size else 0
    else:
        drift_steps = int(d_raw or 0)
    tau_nm = _pick_first_arr(res, ("tau_deep_nm", "tau_nm", "tau_cmd_nm", "tau_lqr_nm"), cols=6)
    d_hat_nm = _pick_first_arr(res, ("d_hat_nm", "d_hat_deep_nm", "dob_nm"), cols=6)

    win = tk.Toplevel(root)
    win.title(title)
    win.configure(bg="#f8fafc")
    win.geometry(_compute_dpi_safe_geometry(root, 1220, 800, 28, 24))

    kpi_card = tk.Frame(win, bg="#f8fafc", highlightbackground="#cbd5e1", highlightthickness=1, padx=10, pady=5)
    kpi_card.pack(fill="x", padx=10, pady=(8, 4))
    fmt_mm = lambda v: f"{v:.3f} mm" if math.isfinite(v) else "—"
    is_trunc = bool(comp_result.get("truncated", False))
    drift_txt = "0 step (OK)" if drift_steps == 0 else ("Mẫu 10s (cắt đoạn)" if is_trunc else f"{drift_steps} step")
    drift_col = "#15803d" if drift_steps == 0 else ("#b45309" if is_trunc else "#dc2626")
    kpi_items = (
        ("RMSE PD:", fmt_mm(rmse_pd), "#dc2626"),
        ("RMSE LQR:", fmt_mm(rmse_lqr), "#b45309"),
        ("RMSE Deep-LQR-Enc:", fmt_mm(rmse_deep), "#15803d"),
        ("Cải thiện:", f"{improve_x:.2f}×" if math.isfinite(improve_x) else "—", "#0369a1"),
        ("Trôi xung:", drift_txt, drift_col),
    )
    for idx_k, (lt, vt, cv) in enumerate(kpi_items):
        if idx_k > 0:
            tk.Label(kpi_card, text="|", bg="#f8fafc", fg="#cbd5e1", font=("Consolas", 10, "bold")).pack(side="left", padx=6)
        tk.Label(kpi_card, text=lt, bg="#f8fafc", fg="#334155", font=("Consolas", 10, "bold")).pack(side="left", padx=(0, 3))
        tk.Label(kpi_card, text=vt, bg="#f8fafc", fg=cv, font=("Consolas", 10, "bold")).pack(side="left")

    ctrl_bar = ttk.Frame(win, padding=(10, 2, 10, 2))
    ctrl_bar.pack(fill="x")
    ttk.Label(ctrl_bar, text="Trục τ / DOB:", font=("Segoe UI", 9, "bold")).pack(side="left", padx=(0, 4))
    axis_choices = ("K1+K2+K3 (Chính)", "K1", "K2", "K3", "K4", "K5", "K6")
    axis_var = tk.StringVar(master=win, value=axis_choices[0])
    cmb_axis = ttk.Combobox(ctrl_bar, textvariable=axis_var, values=axis_choices, state="readonly", width=20)
    cmb_axis.pack(side="left", padx=(0, 8))
    cursor_en_var = tk.BooleanVar(master=win, value=True)
    ttk.Checkbutton(ctrl_bar, text="Bắt điểm", variable=cursor_en_var).pack(side="left", padx=4)
    ttk.Button(ctrl_bar, text="Xóa ghim", width=9, command=lambda: getattr(win, "clear_pinned_cursors", lambda: None)()).pack(side="left", padx=2)
    nav_bar = ttk.Frame(win, padding=(10, 2, 10, 2))
    nav_bar.pack(fill="x")
    status_var = tk.StringVar(master=win, value="")
    tk.Label(win, textvariable=status_var, width=1, anchor="w", bg="#f1f5f9", fg="#0f172a", font=("Segoe UI", 9), padx=10, pady=3).pack(side="bottom", fill="x")

    fig = Figure(figsize=(11.6, 6.8), dpi=100, facecolor="#f8fafc")
    ax_xy, ax_z, ax_err, ax_tau = [fig.add_subplot(2, 2, i) for i in (1, 2, 3, 4)]
    axes_list = [ax_xy, ax_z, ax_err, ax_tau]
    _style_matlab_light_ax(ax_xy, "Nét chữ XY sau hộp số (mm)", "X (mm)", "Y (mm)")
    _style_matlab_light_ax(ax_z, "Độ võng trọng lực Z(t) (mm)", "Thời gian t (s)", "Z (mm)")
    _style_matlab_light_ax(ax_err, "Sai số bám 3D ‖e_TCP(t)‖ (mm)", "Thời gian t (s)", "‖e_TCP‖ (mm)")
    _style_matlab_light_ax(ax_tau, "Mô-men τ_LQR & Nhiễu ước lượng DOB d̂ (N·m)", "Thời gian t (s)", "Mô-men (N·m)")

    for lbl_s, arr_s, col_s, ls_s, lw_s in (
        ("Mẫu tham chiếu", tcp_ref, "#0f172a", "-", 1.6),
        ("PD cố định", tcp_pd, "#dc2626", ":", 1.4),
        ("LQR tuyến tính", tcp_lqr, "#b45309", "--", 1.5),
        ("Deep-LQR V6 Enc", tcp_deep, "#0284c7", "-", 2.0),
    ):
        if arr_s is not None and len(arr_s) > 0:
            m_xy = len(arr_s)
            idx_xy = np.linspace(0, m_xy - 1, 1800, dtype=np.intp) if m_xy > 1800 else slice(None)
            ax_xy.plot(arr_s[idx_xy, 0], arr_s[idx_xy, 1], color=col_s, linestyle=ls_s, linewidth=lw_s, label=lbl_s)
            ts_d, zs_d = decimate_minmax_envelope_batch(t_s[:m_xy], arr_s[:, 2], target_points=1400)
            ax_z.plot(ts_d, zs_d, color=col_s, linestyle=ls_s, linewidth=lw_s, label=lbl_s)
    xy_pts = [arr_s[:, :2] for arr_s in (tcp_ref, tcp_pd, tcp_lqr, tcp_deep) if arr_s is not None and len(arr_s) > 0]
    if xy_pts:
        cat_xy = np.vstack(xy_pts)
        fin_xy = np.all(np.isfinite(cat_xy), axis=1)
        if np.any(fin_xy):
            c_xy = cat_xy[fin_xy]
            xmn, xmx = float(np.min(c_xy[:, 0])), float(np.max(c_xy[:, 0]))
            ymn, ymx = float(np.min(c_xy[:, 1])), float(np.max(c_xy[:, 1]))
            cx_m, cy_m = 0.5 * (xmn + xmx), 0.5 * (ymn + ymx)
            half_s = max(15.0, 0.58 * max(xmx - xmn, ymx - ymn))
            ax_xy.set_xlim(cx_m - half_s, cx_m + half_s)
            ax_xy.set_ylim(cy_m - half_s, cy_m + half_s)
    ax_xy.set_aspect("equal", adjustable="box")

    err_all = []
    for lbl_e, ea, rm_v, col_e, lw_e, rls in (
        ("PD cố định", err_pd, rmse_pd, "#dc2626", 1.3, ":"),
        ("LQR tuyến tính", err_lqr, rmse_lqr, "#b45309", 1.4, "--"),
        ("Deep-LQR V6 Enc", err_deep, rmse_deep, "#0284c7", 1.9, "-."),
    ):
        if ea is not None and len(ea) > 0:
            te_d, ee_d = decimate_minmax_envelope_batch(t_s[:len(ea)], ea, target_points=1400)
            ax_err.plot(te_d, ee_d, color=col_e, linewidth=lw_e, label=lbl_e)
            err_all.append(ee_d)
            if math.isfinite(rm_v):
                ax_err.axhline(rm_v, color=("#15803d" if "Deep" in lbl_e else col_e), linestyle=rls, linewidth=1.1, alpha=0.82, label=f"RMSE {lbl_e}: {rm_v:.3f} mm")
    if err_all:
        _autoscale_y_safe(ax_err, np.concatenate(err_all), min_span=0.2, floor_zero=True)
    for ax_r in (ax_xy, ax_z, ax_err):
        if any(not str(l.get_label()).startswith("_") for l in ax_r.get_lines()):
            ax_r.legend(fontsize=7.4, loc="best", **_LEG_KW)

    fig.subplots_adjust(left=0.065, right=0.985, top=0.93, bottom=0.08, wspace=0.20, hspace=0.34)
    canvas = FigureCanvasTkAgg(fig, master=win)
    canvas.get_tk_widget().pack(fill="both", expand=True)
    orig_limits = {}

    def _draw_tau_dob(*_args):
        sel = axis_var.get()
        hover_keep = set(getattr(ax_tau, "_hover_cursor_artists", ()) or ())
        for ln in list(ax_tau.get_lines()):
            if ln not in hover_keep:
                ln.remove()
        ax_tau.axhline(0.0, color="#cbd5e1", linestyle="--", linewidth=0.8, label="_zero")
        plotted = []
        if sel.startswith("K") and len(sel) == 2 and sel[1].isdigit():
            ai = int(sel[1]) - 1
            if tau_nm is not None and len(tau_nm) > 0:
                tt, tv = decimate_minmax_envelope_batch(t_s[:len(tau_nm)], tau_nm[:, ai], target_points=1400)
                ax_tau.plot(tt, tv, color="#0284c7", linewidth=1.8, label=f"τ_LQR K{ai+1} (N·m)")
                plotted.append(tv)
            if d_hat_nm is not None and len(d_hat_nm) > 0:
                td, dv = decimate_minmax_envelope_batch(t_s[:len(d_hat_nm)], d_hat_nm[:, ai], target_points=1400)
                ax_tau.plot(td, dv, color="#b45309", linestyle="--", linewidth=1.5, label=f"d̂_DOB K{ai+1} (N·m)")
                plotted.append(dv)
            ax_tau.set_title(f"Mô-men τ_LQR & Nhiễu DOB d̂ — Trục K{ai+1} (N·m)", fontsize=9.4, fontweight="bold", color="#0f172a", pad=6)
        else:
            for ai, ca in ((0, "#0284c7"), (1, "#dc2626"), (2, "#15803d")):
                if tau_nm is not None and len(tau_nm) > 0:
                    tt, tv = decimate_minmax_envelope_batch(t_s[:len(tau_nm)], tau_nm[:, ai], target_points=1200)
                    ax_tau.plot(tt, tv, color=ca, linewidth=1.6, label=f"τ K{ai+1}")
                    plotted.append(tv)
                if d_hat_nm is not None and len(d_hat_nm) > 0:
                    td, dv = decimate_minmax_envelope_batch(t_s[:len(d_hat_nm)], d_hat_nm[:, ai], target_points=1200)
                    ax_tau.plot(td, dv, color=ca, linestyle="--", linewidth=1.2, alpha=0.80, label=f"d̂ K{ai+1}")
                    plotted.append(dv)
            ax_tau.set_title("Mô-men τ_LQR & Nhiễu ước lượng DOB d̂ — K1/K2/K3 (N·m)", fontsize=9.4, fontweight="bold", color="#0f172a", pad=6)
        if len(t_s) >= 2:
            ax_tau.set_xlim(float(t_s[0]), max(float(t_s[-1]), float(t_s[0]) + 1e-3))
        if plotted:
            _autoscale_y_safe(ax_tau, np.concatenate(plotted), min_span=0.5)
        leg = ax_tau.legend(fontsize=7.4, loc="best", ncol=2, **_LEG_KW)
        if leg is not None and hasattr(win, "legend_var"):
            leg.set_visible(bool(win.legend_var.get()))
        orig_limits[ax_tau] = (ax_tau.get_xlim(), ax_tau.get_ylim())
        canvas.draw_idle()

    _draw_tau_dob()
    for ar in axes_list:
        orig_limits[ar] = (ar.get_xlim(), ar.get_ylim())

    def _reset_view():
        for ar, (xl, yl) in orig_limits.items():
            ar.set_xlim(*xl)
            ar.set_ylim(*yl)
        canvas.draw_idle()

    meta_map = {
        0: {"x_name": "X", "x_unit": "mm", "y_unit": "mm"},
        1: {"x_name": "t", "x_unit": "s", "y_unit": "mm"},
        2: {"x_name": "t", "x_unit": "s", "y_unit": "mm"},
        3: {"x_name": "t", "x_unit": "s", "y_unit": "N·m"},
    }
    cids, _ = _attach_diag_ux(win, fig, axes_list, canvas, nav_bar, status_var, cursor_en_var, meta_map, _reset_view)
    cmb_axis.bind("<<ComboboxSelected>>", _draw_tau_dob)
    _bind_diag_lifecycle(win, fig, canvas, cids)
    win.fig, win.axes, win.canvas, win.axis_var, win.reset_view = fig, axes_list, canvas, axis_var, _reset_view
    win.kpi_metrics = {"rmse_pd_mm": rmse_pd, "rmse_lqr_mm": rmse_lqr, "rmse_deep_mm": rmse_deep, "improvement_x": improve_x, "drift_steps": drift_steps}
    return win


def show_lqr_live_window(
    root,
    get_lqr_data_cb=None,
    title="Giám sát LQR Torque / DOB / Trim & Sai số Encoder",
):
    """Cửa sổ giám sát trực tiếp 2×3 MATLAB Light (4 Hz) cho τ, DOB d̂, sai số Encoder và w_trim."""
    _ensure_mpl_vn_fonts()
    modes = {
        "tau": ("Mô-men τ (N·m)", "tau_nm", "N·m", "τ (N·m)", 0.5),
        "dob": ("Nhiễu DOB d̂ (N·m)", "d_hat_nm", "N·m", "d̂ (N·m)", 0.2),
        "enc_err": ("Sai số Encoder (°)", "enc_err_deg", "°", "e_enc (°)", 0.05),
        "w_trim": ("Bù tốc w_trim (°/s)", "w_trim_deg_s", "°/s", "w_trim (°/s)", 0.5),
    }

    win = tk.Toplevel(root)
    win.title(title)
    win.configure(bg="#f8fafc")
    win.geometry(_compute_dpi_safe_geometry(root, 1220, 790, 36, 30))

    top_bar = ttk.Frame(win, padding=(10, 5, 10, 2))
    top_bar.pack(fill="x")
    mode_var = tk.StringVar(master=win, value="tau")
    mode_box = ttk.LabelFrame(top_bar, text="Kênh giám sát LQR", padding=(4, 1))
    mode_box.pack(side="left", padx=(0, 8))
    for mk, (ml, *_r) in modes.items():
        ttk.Radiobutton(mode_box, text=ml, variable=mode_var, value=mk, command=lambda: _on_mode_change()).pack(side="left", padx=4)
    cursor_en_var = tk.BooleanVar(master=win, value=True)
    ttk.Checkbutton(top_bar, text="Bắt điểm", variable=cursor_en_var).pack(side="left", padx=4)
    ttk.Button(top_bar, text="Xóa ghim", width=9, command=lambda: getattr(win, "clear_pinned_cursors", lambda: None)()).pack(side="left", padx=2)
    kpi_var = tk.StringVar(master=win, value="Mẫu: 0  |  WCET: 0.0 µs  |  Peak: 0.000")
    tk.Label(top_bar, textvariable=kpi_var, bg="#f8fafc", fg="#0f172a", font=("Consolas", 9, "bold"), padx=8).pack(side="right")

    nav_bar = ttk.Frame(win, padding=(10, 2, 10, 2))
    nav_bar.pack(fill="x")
    status_var = tk.StringVar(master=win, value="")
    tk.Label(win, textvariable=status_var, width=1, anchor="w", bg="#f1f5f9", fg="#0f172a", font=("Segoe UI", 9), padx=10, pady=3).pack(side="bottom", fill="x")

    fig = Figure(figsize=(11.6, 6.7), dpi=100, facecolor="#f8fafc")
    axes_list = [fig.add_subplot(2, 3, i + 1) for i in range(6)]
    lines, badges = [], []
    for i, ax in enumerate(axes_list):
        _style_matlab_light_ax(ax, f"Khớp K{i+1}", "t (s)" if i >= 3 else "", "τ (N·m)")
        ax.axhline(0.0, color="#cbd5e1", linestyle="--", linewidth=0.8, label="_zero")
        ln, = ax.plot([], [], color=_DIAG_AXIS_COLORS[i], linewidth=1.6, label=f"K{i+1} τ (N·m)")
        lines.append(ln)
        badges.append(ax.text(
            0.98, 0.96, "", transform=ax.transAxes, ha="right", va="top", fontsize=7.5, fontfamily="Consolas",
            color="#334155", bbox=dict(boxstyle="round,pad=0.22", facecolor="#f8fafc", edgecolor="#cbd5e1", alpha=0.92),
        ))
        ax.legend(fontsize=7.3, loc="upper left", **_LEG_KW)
    fig.subplots_adjust(left=0.06, right=0.985, top=0.93, bottom=0.08, wspace=0.22, hspace=0.30)
    canvas = FigureCanvasTkAgg(fig, master=win)
    canvas.get_tk_widget().pack(fill="both", expand=True)

    st = {"locked": False, "last_sig": None, "last_snap": None}

    def _render_snap(snap, *, force_rescale=False):
        if not isinstance(snap, dict):
            return
        m_lbl, field_k, unit, ylab, min_span = modes[mode_var.get()]
        t_arr = np.asarray(snap.get("t_s", ()), dtype=np.float64).ravel()
        y_raw = snap.get(field_k)
        y_arr = np.asarray(y_raw, dtype=np.float64) if y_raw is not None else np.empty((0, 6), dtype=np.float64)
        wcet = np.asarray(snap.get("wcet_us", ()), dtype=np.float64).ravel()
        n = min(len(t_arr), len(y_arr)) if (y_arr.ndim == 2 and y_arr.shape[1] >= 6) else 0
        if n == 0:
            for i, ax in enumerate(axes_list):
                lines[i].set_data([], [])
                lines[i].set_label(f"K{i+1} {ylab}")
                ax.set_ylabel(ylab, fontsize=8.4, color="#334155")
                badges[i].set_text("Chưa có dữ liệu")
            kpi_var.set(f"Mẫu: 0  |  Chế độ: {m_lbl}")
            canvas.draw_idle()
            return
        t_use, y_use = decimate_minmax_envelope_batch(t_arr[:n], y_arr[:n, :6], target_points=1200)
        x0, x1 = float(t_use[0]), max(float(t_use[-1]), float(t_use[0]) + 0.05)
        peak_all = 0.0
        leg_vis = bool(win.legend_var.get()) if hasattr(win, "legend_var") else True
        for i, ax in enumerate(axes_list):
            yi = y_use[:, i]
            lines[i].set_data(t_use, yi)
            lines[i].set_label(f"K{i+1} {ylab}")
            ax.set_ylabel(ylab, fontsize=8.4, color="#334155")
            fin = y_arr[:n, i][np.isfinite(y_arr[:n, i])]
            if len(fin) > 0:
                pk_i, rms_i = float(np.max(np.abs(fin))), float(np.sqrt(np.mean(fin * fin)))
                peak_all = max(peak_all, pk_i)
                badges[i].set_text(f"Pk {pk_i:.3f} | RMS {rms_i:.3f} {unit}")
            else:
                badges[i].set_text("—")
            if force_rescale or not st["locked"]:
                ax.set_xlim(x0, x1)
                _autoscale_y_safe(ax, yi, min_span=min_span)
            leg = ax.legend(fontsize=7.3, loc="upper left", **_LEG_KW)
            if leg is not None:
                leg.set_visible(leg_vis)
        wc_last = float(wcet[-1]) if len(wcet) > 0 and math.isfinite(float(wcet[-1])) else 0.0
        kpi_var.set(f"Mẫu: {n}  |  WCET: {wc_last:.1f} µs  |  Peak: {peak_all:.3f} {unit}")
        canvas.draw_idle()

    def _reset_view():
        st["locked"] = False
        if st["last_snap"] is not None:
            _render_snap(st["last_snap"], force_rescale=True)
        else:
            canvas.draw_idle()

    def _poll_once():
        if get_lqr_data_cb is None:
            return
        try:
            raw = get_lqr_data_cb()
            snap = raw.snapshot() if hasattr(raw, "snapshot") else raw
            if not isinstance(snap, dict):
                return
            t_a = snap.get("t_s")
            n_t = len(t_a) if t_a is not None else 0
            mk = mode_var.get()
            fld = snap.get(modes[mk][1])
            sig = (mk, n_t, round(float(t_a[-1]), 6) if n_t > 0 else 0.0, round(float(np.sum(fld[-1])), 5) if (fld is not None and len(fld) > 0) else 0.0)
            st["last_snap"] = snap
            if sig != st["last_sig"]:
                st["last_sig"] = sig
                _render_snap(snap)
        except Exception:
            pass

    cids, cursor_api = _attach_diag_ux(
        win, fig, axes_list, canvas, nav_bar, status_var, cursor_en_var,
        lambda _k: {"x_name": "t", "x_unit": "s", "y_unit": modes[mode_var.get()][2]},
        _reset_view, lambda: st.__setitem__("locked", True),
    )

    def _on_mode_change():
        st["locked"] = False
        st["last_sig"] = None
        if cursor_api is not None:
            cursor_api["clear_pins"]()
            cursor_api["hide_hover"](redraw=False)
        if st["last_snap"] is not None:
            _render_snap(st["last_snap"], force_rescale=True)
        else:
            _poll_once()

    _bind_diag_lifecycle(win, fig, canvas, cids, poll_cb=_poll_once if get_lqr_data_cb is not None else None, interval_ms=250)
    win.fig, win.axes, win.lines, win.canvas, win.mode_var, win.reset_view, win.refresh_now = fig, axes_list, lines, canvas, mode_var, _reset_view, _poll_once
    return win


def show_vibration_fft_window(
    root,
    get_fft_cb=None,
    initial_fft=None,
    shaper_cfg=None,
    title="Phổ Dao động FFT & Độ nhạy Input Shaper",
):
    """Cửa sổ MATLAB Light hiển thị phổ FFT 6 trục K1..K6 (4 Hz) và Đường cong độ nhạy Input Shaper V(f)."""
    _ensure_mpl_vn_fonts()
    cfg = dict(shaper_cfg) if isinstance(shaper_cfg, dict) else {}
    fn1, zeta1 = float(cfg.get("fn1_hz", 12.252) or 12.252), float(cfg.get("zeta1", 0.035) or 0.035)
    fn2, zeta2 = float(cfg.get("fn2_hz", 14.539) or 14.539), float(cfg.get("zeta2", 0.048) or 0.048)
    fn3, fn4 = float(cfg.get("fn3_hz", 16.60) or 16.60), float(cfg.get("fn4_hz", 25.79) or 25.79)
    v_tol = float(cfg.get("v_tol", 0.05) or 0.05)
    init_m = str(cfg.get("mode", cfg.get("shaper_mode", "ZVD")) or "ZVD").strip()
    if init_m.upper() in ("OFF", "0", "NONE", ""):
        init_m = "ZVD"

    win = tk.Toplevel(root)
    win.title(title)
    win.configure(bg="#f8fafc")
    win.geometry(_compute_dpi_safe_geometry(root, 1220, 790, 44, 34))

    top_bar = ttk.Frame(win, padding=(10, 5, 10, 2))
    top_bar.pack(fill="x")
    show_sens_var = tk.BooleanVar(master=win, value=False)
    shaper_choices = ("ZV", "ZVD", "EI", "2-Mode ZVD", "2H-EI")
    shaper_mode_var = tk.StringVar(master=win, value=init_m if init_m in shaper_choices else "ZVD")
    btn_sens = tk.Button(
        top_bar, text="Đường cong độ nhạy Shaper V(f)",
        bg="#334155", fg="#ffffff", activebackground="#0369a1", activeforeground="#ffffff",
        font=("Segoe UI", 9, "bold"), relief="flat", padx=10, pady=3, cursor="hand2",
        command=lambda: _toggle_sensitivity(),
    )
    btn_sens.pack(side="left", padx=(0, 8))
    ttk.Label(top_bar, text="Shaper:", font=("Segoe UI", 9, "bold")).pack(side="left", padx=(2, 3))
    cmb_shaper = ttk.Combobox(top_bar, textvariable=shaper_mode_var, values=shaper_choices, state="readonly", width=12)
    cmb_shaper.pack(side="left", padx=(0, 8))
    cursor_en_var = tk.BooleanVar(master=win, value=True)
    ttk.Checkbutton(top_bar, text="Bắt điểm", variable=cursor_en_var).pack(side="left", padx=4)
    ttk.Button(top_bar, text="Xóa ghim", width=9, command=lambda: getattr(win, "clear_pinned_cursors", lambda: None)()).pack(side="left", padx=2)
    summary_var = tk.StringVar(master=win, value=f"fn1={fn1:.2f} | fn2={fn2:.2f} | J3={fn3:.2f} | m3={fn4:.2f} Hz")
    tk.Label(top_bar, textvariable=summary_var, bg="#f8fafc", fg="#0f172a", font=("Consolas", 9, "bold"), padx=6).pack(side="right")

    nav_bar = ttk.Frame(win, padding=(10, 2, 10, 2))
    nav_bar.pack(fill="x")
    status_var = tk.StringVar(master=win, value="")
    tk.Label(win, textvariable=status_var, width=1, anchor="w", bg="#f1f5f9", fg="#0f172a", font=("Segoe UI", 9), padx=10, pady=3).pack(side="bottom", fill="x")

    fig = Figure(figsize=(11.6, 6.7), dpi=100, facecolor="#f8fafc")
    fft_axes = [fig.add_subplot(2, 3, i + 1) for i in range(6)]
    sens_ax = fig.add_axes([0.07, 0.11, 0.90, 0.80])
    sens_ax.set_visible(False)
    all_axes = fft_axes + [sens_ax]

    def _draw_bands(ax_t, *, show_labels=False):
        y_stagger = (0.78, 0.66, 0.54, 0.78)
        for idx_b, (fv, fl) in enumerate(((fn1, "f1"), (fn2, "f2"), (fn3, "J3"), (fn4, "f3"))):
            if fv > 0.0:
                ax_t.axvspan(fv * 0.94, fv * 1.06, color="#fef3c7", alpha=0.62, zorder=1)
                ax_t.axvline(fv, color="#b45309", linestyle="--", linewidth=1.0, alpha=0.85, zorder=2, label="_res")
                if show_labels:
                    ax_t.text(
                        fv, y_stagger[idx_b], f"{fl}={fv:.1f}", transform=ax_t.get_xaxis_transform(),
                        ha="center", va="top", fontsize=6.8, color="#92400e", fontweight="bold",
                        bbox=dict(boxstyle="round,pad=0.12", facecolor="#fffbeb", edgecolor="#f59e0b", alpha=0.88),
                    )

    fft_lines, fft_badges = [], []
    for i, ax in enumerate(fft_axes):
        _style_matlab_light_ax(ax, f"Phổ FFT Khớp K{i+1}", "Tần số f (Hz)" if i >= 3 else "", "Biên độ (°)")
        _draw_bands(ax, show_labels=(i == 0))
        ln, = ax.plot([], [], color=_DIAG_AXIS_COLORS[i], linewidth=1.6, zorder=4, label=f"K{i+1} FFT (°)")
        fft_lines.append(ln)
        fft_badges.append(ax.text(
            0.98, 0.95, "Chưa có dữ liệu", transform=ax.transAxes, ha="right", va="top", fontsize=7.4, fontfamily="Consolas",
            color="#334155", bbox=dict(boxstyle="round,pad=0.22", facecolor="#f8fafc", edgecolor="#cbd5e1", alpha=0.92),
        ))
        ax.set_xlim(0.0, 28.0)
        ax.set_ylim(0.0, 0.1)
        ax.legend(fontsize=7.2, loc="upper left", **_LEG_KW)
    _style_matlab_light_ax(sens_ax, "Đường cong độ nhạy Input Shaper V(f) (%)", "Tần số f (Hz)", "Dao động dư V(f) (%)")
    fig.subplots_adjust(left=0.06, right=0.985, top=0.93, bottom=0.08, wspace=0.22, hspace=0.30)
    canvas = FigureCanvasTkAgg(fig, master=win)
    canvas.get_tk_widget().pack(fill="both", expand=True)

    st = {"locked": False, "last_sig": None, "last_fft": None}
    mode_map = {"ZV": "ZV", "ZVD": "ZVD", "EI": "EI", "2-Mode ZVD": "2MODE", "2H-EI": "two_hump_ei"}

    def _compute_shaper_curve(m_lbl):
        m_arg = mode_map.get(m_lbl, m_lbl)
        try:
            from . import vibration_shaper as _vs
            des = _vs.design_shaper(m_arg, fn1_hz=fn1, zeta1=zeta1, fn2_hz=fn2, zeta2=zeta2, v_tol=v_tol)
            return des, _vs.compute_sensitivity_curve(des["amplitudes"], des["times_s"], f_min=1.0, f_max=28.0, zeta=zeta1, n_pts=271)
        except Exception:
            freqs = np.linspace(1.0, 28.0, 271, dtype=np.float64)
            sq = math.sqrt(max(1.0 - zeta1 * zeta1, 1e-12))
            K, td = math.exp(-zeta1 * math.pi / sq), 1.0 / max(fn1 * sq, 1e-6)
            A = np.array([1.0 / ((1.0 + K) ** 2), 2.0 * K / ((1.0 + K) ** 2), (K * K) / ((1.0 + K) ** 2)], dtype=np.float64)
            t_i = np.array([0.0, 0.5 * td, td], dtype=np.float64)
            wn = 2.0 * math.pi * freqs[:, None]
            w_eff = np.exp(-zeta1 * wn * (td - t_i[None, :])) * A[None, :]
            ang = (wn * sq) * t_i[None, :]
            return {"mode_name": m_lbl, "duration_s": td, "group_delay_s": float(np.sum(A * t_i)), "sensitivity_at_fn1_pct": 0.0, "sensitivity_at_fn2_pct": 0.0}, {"freqs_hz": freqs, "vib_pct": 100.0 * np.hypot(np.sum(w_eff * np.cos(ang), axis=1), np.sum(w_eff * np.sin(ang), axis=1))}

    def _render_sens(*_args):
        keep = set(getattr(sens_ax, "_hover_cursor_artists", ()) or ())
        for grp in (sens_ax.get_lines(), sens_ax.patches, sens_ax.collections, sens_ax.texts):
            for art in list(grp):
                if art not in keep:
                    try:
                        art.remove()
                    except Exception:
                        pass
        _draw_bands(sens_ax, show_labels=True)
        sel_m = shaper_mode_var.get()
        des, cm = _compute_shaper_curve(sel_m)
        sens_ax.plot(cm["freqs_hz"], cm["vib_pct"], color="#0284c7", linewidth=2.2, zorder=5, label=f"Đang chọn: {des.get('mode_name', sel_m)}")
        for rm, cr, lsr in (("ZVD", "#15803d", "--"), ("EI", "#0f766e", "-.")):
            if rm != sel_m:
                _, cref = _compute_shaper_curve(rm)
                sens_ax.plot(cref["freqs_hz"], cref["vib_pct"], color=cr, linestyle=lsr, linewidth=1.3, alpha=0.80, zorder=4, label=f"Tham chiếu {rm}")
        sens_ax.axhline(5.0, color="#dc2626", linestyle="--", linewidth=1.3, zorder=4, label="Ngưỡng 5% (V_tol)")
        sens_ax.set_xlim(1.0, 28.0)
        sens_ax.set_ylim(0.0, 105.0)
        sens_ax.set_title(
            f"Độ nhạy V(f) — {des.get('mode_name', sel_m)}  |  T={float(des.get('duration_s', 0.0))*1000:.1f} ms  |  "
            f"Trễ nhóm={float(des.get('group_delay_s', 0.0))*1000:.1f} ms  |  V(fn1)={float(des.get('sensitivity_at_fn1_pct', 0.0)):.2f}%  V(fn2)={float(des.get('sensitivity_at_fn2_pct', 0.0)):.2f}%",
            fontsize=9.3, fontweight="bold", color="#0f172a", pad=6,
        )
        leg = sens_ax.legend(fontsize=8.0, loc="upper right", **_LEG_KW)
        if leg is not None and hasattr(win, "legend_var"):
            leg.set_visible(bool(win.legend_var.get()))
        canvas.draw_idle()

    def _apply_fft(data, *, force_rescale=False):
        if not isinstance(data, dict) or not data:
            return
        freqs = np.asarray(data.get("freqs_hz", data.get("freq_hz", ())), dtype=np.float64).ravel()
        spec_raw = data.get("amp_deg")
        if spec_raw is None:
            spec_raw = data.get("spectrum_deg", data.get("fft_amp_deg", data.get("mag_deg")))
        if len(freqs) == 0 or spec_raw is None:
            return
        spec = np.asarray(spec_raw, dtype=np.float64)
        if spec.ndim == 2 and spec.shape[1] == 6 and spec.shape[0] != 6:
            spec = spec.T
        if spec.ndim != 2 or spec.shape[0] < 6:
            return
        nf = min(len(freqs), spec.shape[1])
        f_use = freqs[:nf]
        pk_f, pk_a, rms_v = data.get("peak_freq_hz"), data.get("peak_amp_deg"), data.get("vib_rms_deg", data.get("rms_deg"))
        x_hi = max(28.0, min(float(f_use[-1]) if nf > 0 else 28.0, 50.0))
        for i, ax in enumerate(fft_axes):
            ai = spec[i, :nf]
            fft_lines[i].set_data(f_use, ai)
            fp = float(pk_f[i]) if (pk_f is not None and len(pk_f) > i) else (float(f_use[int(np.argmax(ai[1:])) + 1]) if nf > 1 else 0.0)
            ap = float(pk_a[i]) if (pk_a is not None and len(pk_a) > i) else (float(np.max(ai[1:])) if nf > 1 else 0.0)
            ri = float(rms_v[i]) if (rms_v is not None and len(rms_v) > i) else 0.0
            fft_badges[i].set_text(f"f_pk={fp:.2f} Hz ({ap:.3f}°)\nRMS={ri:.3f}°")
            if force_rescale or not st["locked"]:
                ax.set_xlim(0.0, x_hi)
                _autoscale_y_safe(ax, ai, min_span=0.02, floor_zero=True)
        summary_var.set(
            f"Trục chính: {data.get('dominant_axis_name', 'K1')}  |  f_pk={float(data.get('dominant_freq_hz', 0.0)):.2f} Hz  |  "
            f"RMS={float(data.get('dominant_rms_deg', 0.0)):.3f}°  |  fs={float(data.get('fs_hz', 0.0)):.1f} Hz"
        )
        if not show_sens_var.get():
            canvas.draw_idle()

    def _reset_view():
        st["locked"] = False
        if show_sens_var.get():
            sens_ax.set_xlim(1.0, 28.0)
            sens_ax.set_ylim(0.0, 105.0)
            canvas.draw_idle()
        elif st["last_fft"] is not None:
            _apply_fft(st["last_fft"], force_rescale=True)
        else:
            for ax in fft_axes:
                ax.set_xlim(0.0, 28.0)
                ax.set_ylim(0.0, 0.1)
            canvas.draw_idle()

    meta_map = {i: {"x_name": "f", "x_unit": "Hz", "y_unit": "°"} for i in range(6)}
    meta_map[6] = {"x_name": "f", "x_unit": "Hz", "y_unit": "%"}
    cids, cursor_api = _attach_diag_ux(
        win, fig, all_axes, canvas, nav_bar, status_var, cursor_en_var,
        meta_map, _reset_view, lambda: st.__setitem__("locked", True),
    )

    def _toggle_sensitivity(force=None):
        want = (not show_sens_var.get()) if force is None else bool(force)
        show_sens_var.set(want)
        btn_sens.configure(bg="#0369a1" if want else "#334155")
        for ax in fft_axes:
            ax.set_visible(not want)
        sens_ax.set_visible(want)
        if cursor_api is not None:
            cursor_api["clear_pins"]()
            cursor_api["hide_hover"](redraw=False)
        _render_sens() if want else canvas.draw_idle()

    cmb_shaper.bind("<<ComboboxSelected>>", lambda _e: _render_sens() if show_sens_var.get() else None)
    if initial_fft is not None:
        st["last_fft"] = initial_fft
        _apply_fft(initial_fft, force_rescale=True)

    def _poll_fft_once():
        if get_fft_cb is None:
            return
        try:
            raw = get_fft_cb()
            data = raw.compute_live_fft(fn1, fn2, fn3) if hasattr(raw, "compute_live_fft") else raw
            if not isinstance(data, dict) or not data:
                return
            freqs = data.get("freqs_hz")
            sig = (int(data.get("n_samples", len(freqs) if freqs is not None else 0)), round(float(data.get("dominant_freq_hz", 0.0)), 4), round(float(data.get("dominant_rms_deg", 0.0)), 6))
            st["last_fft"] = data
            if sig != st["last_sig"]:
                st["last_sig"] = sig
                _apply_fft(data)
        except Exception:
            pass

    _bind_diag_lifecycle(win, fig, canvas, cids, poll_cb=_poll_fft_once if get_fft_cb is not None else None, interval_ms=250)
    win.fig, win.fft_axes, win.sens_ax, win.axes, win.canvas = fig, fft_axes, sens_ax, all_axes, canvas
    win.btn_sensitivity_toggle, win.show_sensitivity_var, win.shaper_mode_var = btn_sens, show_sens_var, shaper_mode_var
    win.toggle_sensitivity_curve, win.reset_view, win.refresh_now = _toggle_sensitivity, _reset_view, _poll_fft_once
    return win
