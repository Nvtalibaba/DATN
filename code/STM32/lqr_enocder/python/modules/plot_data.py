# v496
"""Derived plot quantities; encoder derivatives are estimates from angle samples."""
import gc
import math
import sys
import time
class _LazyNumpy:
    def __getattr__(self, item):
        import numpy as _np
        globals()["np"] = _np
        return getattr(_np, item)
np = _LazyNumpy()
_sys_modules_get = sys.modules.get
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
def _close_mpl_figure(fig):
    if fig is None:
        return
    try:
        fig.clear()
    except Exception:
        pass
    _plt = _sys_modules_get("matplotlib.pyplot")
    if _plt is not None:
        try:
            _plt.close(fig)
        except Exception:
            pass
def _teardown_mpl_tk_widgets(canvas, toolbar, cids=None, ax3d=None):
    if cids and canvas is not None:
        for cid in list(cids):
            try:
                canvas.mpl_disconnect(cid)
            except Exception:
                pass
        cids.clear()
    if ax3d is not None and hasattr(ax3d, "disable_mouse_rotation"):
        try:
            ax3d.disable_mouse_rotation()
        except Exception:
            pass
    if toolbar is not None:
        if canvas is not None:
            for attr in ("_id_press", "_id_release", "_id_drag"):
                tid = getattr(toolbar, attr, None)
                if tid is not None:
                    try:
                        canvas.mpl_disconnect(tid)
                    except Exception:
                        pass
        try:
            toolbar.destroy()
        except Exception:
            pass
    if canvas is not None:
        try:
            canvas.get_tk_widget().destroy()
        except Exception:
            pass
class _LazyCm:
    def __getattr__(self, item):
        from matplotlib import cm as _cm
        globals()['_cm_module'] = _cm
        return getattr(_cm, item)
_cm_module = _LazyCm()
_STD_GEAR_RATIOS = (18.0, 70.0, 100.0, 33.0, 21.0, 1.0)
_STD_HOME_DEG = (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
_STD_ENC_COUNTS_PER_DEG = tuple(r * (4000.0 / 360.0) for r in _STD_GEAR_RATIOS)
def resolve_step_scales(step_scales=None, *, ppr=None, k6_ppr=None):
    ratios = _STD_GEAR_RATIOS
    try:
        from . import thong_so_robot as _tsr
        ratios = tuple(float(r) for r in getattr(_tsr, "GEAR_RATIOS", _STD_GEAR_RATIOS))
    except Exception:
        pass
    if step_scales is not None:
        arr = np.asarray(step_scales, dtype=np.float64).ravel()
        if arr.size != 6 or not bool(np.all(np.isfinite(arr) & (arr > 0.0))):
            raise ValueError(f"step_scales phải gồm đúng 6 hệ số dương hữu hạn, nhận {step_scales!r}")
        out = arr.copy()
    else:
        if ppr is None:
            pprs = [400.0] * 6
        elif isinstance(ppr, (list, tuple, np.ndarray)):
            p_arr = np.asarray(ppr, dtype=np.float64).ravel()
            if p_arr.size == 1:
                pprs = [float(p_arr[0])] * 6
            elif p_arr.size == 6:
                pprs = [float(v) for v in p_arr]
            else:
                raise ValueError(f"ppr phải là số vô hướng hoặc dãy 6 phần tử, nhận {ppr!r}")
        else:
            pprs = [float(ppr)] * 6
        if any((not math.isfinite(v) or v <= 0.0) for v in pprs):
            raise ValueError(f"ppr phải dương hữu hạn, nhận {ppr!r}")
        out = np.asarray([ratios[i] * (pprs[i] / 360.0) for i in range(6)], dtype=np.float64)
    if k6_ppr is not None:
        fk6 = float(k6_ppr)
        if not math.isfinite(fk6) or fk6 <= 0.0:
            raise ValueError(f"k6_ppr phải dương hữu hạn, nhận {k6_ppr!r}")
        out[5] = ratios[5] * (fk6 / 360.0)
    return out
def steps_to_degrees_batch(steps, step_scales=None, *, ppr=None, k6_ppr=None, out=None):
    if steps is None:
        return None
    scales = resolve_step_scales(step_scales, ppr=ppr, k6_ppr=k6_ppr)
    inv_scales = 1.0 / scales
    st_arr = steps if (isinstance(steps, np.ndarray) and steps.dtype == np.float64) else np.asarray(steps, dtype=np.float64)
    if st_arr.ndim == 1:
        if st_arr.size != 6:
            st_2d = st_arr.reshape((-1, 6))
            if out is not None and out.shape == st_2d.shape:
                np.multiply(st_2d, inv_scales[None, :], out=out)
                return out
            return st_2d * inv_scales[None, :]
        if out is not None and out.shape == (6,):
            np.multiply(st_arr, inv_scales, out=out)
            return out
        return st_arr * inv_scales
    st_2d = st_arr if (st_arr.ndim == 2 and st_arr.shape[1] == 6) else st_arr.reshape((-1, 6))
    if out is not None and out.shape == st_2d.shape:
        np.multiply(st_2d, inv_scales[None, :], out=out)
        return out
    return st_2d * inv_scales[None, :]
commanded_steps_to_deg = steps_to_degrees_batch
def compute_home_steps_for_scales(step_scales=None, *, ppr=None, k6_ppr=None, q_home_deg=None):
    scales = resolve_step_scales(step_scales, ppr=ppr, k6_ppr=k6_ppr)
    if q_home_deg is None:
        qh = _STD_HOME_DEG
        try:
            from . import thong_so_robot as _tsr
            qh = tuple(float(x) for x in getattr(_tsr, "Q_HOME_DO", _STD_HOME_DEG))
        except Exception:
            pass
    else:
        qh = tuple(float(x) for x in q_home_deg)
        if len(qh) != 6:
            raise ValueError("q_home_deg phải gồm đúng 6 góc khớp")
    return tuple(int(round(qh[i] * float(scales[i]))) for i in range(6))
def _format_ppr_badge_token(ppr, k6_ppr=None):
    if ppr is None and k6_ppr is None:
        return ""
    if isinstance(ppr, str):
        s_p = ppr.strip()
        if not s_p:
            return f"K6 {int(round(float(k6_ppr)))} PPR" if k6_ppr else ""
        base_lbl = s_p if "ppr" in s_p.lower() else f"{s_p} PPR"
        if k6_ppr is not None:
            try:
                k6_i = int(round(float(k6_ppr)))
                if str(k6_i) not in base_lbl:
                    return f"{base_lbl} · K6 {k6_i} PPR"
            except (TypeError, ValueError):
                pass
        return base_lbl
    if isinstance(ppr, (list, tuple, np.ndarray)):
        vals = [int(round(float(x))) for x in np.asarray(ppr, dtype=np.float64).ravel() if math.isfinite(float(x)) and float(x) > 0.0]
        if not vals:
            return ""
        if len(vals) == 6 and k6_ppr is not None:
            vals[5] = int(round(float(k6_ppr)))
        if len(set(vals)) == 1:
            return f"{vals[0]} PPR"
        if len(vals) == 6 and len(set(vals[:5])) == 1:
            return f"{vals[0]} PPR · K6 {vals[5]} PPR"
        return "/".join(str(v) for v in vals) + " PPR"
    p_i = int(round(float(ppr))) if ppr is not None else 400
    if k6_ppr is not None:
        k6_i = int(round(float(k6_ppr)))
        if k6_i != p_i:
            return f"{p_i} PPR · K6 {k6_i} PPR"
    return f"{p_i} PPR"
def format_motion_mode_badge(mode_info):
    if mode_info is None:
        return ""
    if isinstance(mode_info, str):
        txt = " ".join(mode_info.replace("\r", " ").replace("\n", " · ").split()).strip(" ·|")
        return txt if (not txt or txt.startswith("Chế độ:")) else f"Chế độ: {txt}"
    if isinstance(mode_info, dict):
        lbl = mode_info.get("label")
        if lbl:
            return " ".join(str(lbl).replace("\r", " ").replace("\n", " · ").split()).strip(" ·|")
        parts = []
        mode = str(mode_info.get("mode") or mode_info.get("control_mode") or "").strip()
        if mode:
            parts.append(mode)
        shaper = str(mode_info.get("shaper") or "").strip()
        if shaper:
            parts.append(shaper)
        planner = str(mode_info.get("planner") or "").strip()
        if planner:
            parts.append(planner)
        core = " + ".join(parts)
        ppr = mode_info.get("ppr", mode_info.get("ppr_per_axis"))
        k6_ppr = mode_info.get("k6_ppr")
        slot_us = mode_info.get("slot_us")
        tail = []
        ppr_lbl = _format_ppr_badge_token(ppr, k6_ppr=k6_ppr)
        if ppr_lbl:
            tail.append(ppr_lbl)
        if slot_us:
            tail.append(f"{float(slot_us):g} µs/slot")
        if core and tail:
            return f"Chế độ: {core} ({', '.join(tail)})"
        if core:
            return f"Chế độ: {core}"
        if tail:
            return f"Chế độ: {', '.join(tail)}"
    return ""
def format_motion_mode_tooltip(mode_info):
    if mode_info is None:
        return ""
    if isinstance(mode_info, str):
        return mode_info.strip()
    if isinstance(mode_info, dict):
        lines = []
        badge = format_motion_mode_badge(mode_info)
        if badge:
            lines.append(badge)
        for k, title in (
            ("detail", "Chi tiết"),
            ("lag_mm", "Bù trễ đầu bút (mm)"),
            ("corner_blend_mm", "Bo góc G2 (mm)"),
            ("dt_s", "Chu kỳ khung (s)"),
            ("segments", "Số đoạn"),
        ):
            val = mode_info.get(k)
            if val not in (None, "", 0, 0.0):
                lines.append(f"{title}: {val}")
        return "\n".join(lines)
    return str(mode_info).strip()
def format_compact_graph_status(
    *,
    online=False,
    mode_badge="",
    mcu_samples=0,
    duration_s=0.0,
    has_plan=False,
    has_stm=False,
    has_enc=False,
):
    head = "ROBOT THẬT" if online else "MÔ PHỎNG / OFFLINE"
    mb = " ".join(str(mode_badge or "").replace("Chế độ:", "").split()).strip(" ·|")
    if mb:
        head = f"{head} · {mb}"
    srcs = []
    if has_plan:
        srcs.append("Kế hoạch")
    if has_stm:
        srcs.append("Xung STM32")
    if has_enc:
        srcs.append("Encoder")
    src_txt = " · ".join(srcs) if srcs else "Chưa có dữ liệu"
    if int(mcu_samples or 0) > 0:
        return f"{head}  |  Mẫu MCU: {int(mcu_samples)}  |  Thời gian: {float(duration_s):.2f} s  |  Nguồn: {src_txt}"
    return f"{head}  |  Mẫu MCU: 0  |  Nguồn: {src_txt}"
def _apply_figure_mode_badge(plot_obj, mode_info):
    plot_obj.motion_mode_info = mode_info
    txt = format_motion_mode_badge(mode_info) if mode_info is not None else ""
    plot_obj._mode_badge_text = txt
    art = getattr(plot_obj, "_mode_badge_artist", None)
    if art is not None and art.get_text() != txt:
        art.set_text(txt)
        plot_obj._chrome_dirty = True
        for _fc in getattr(plot_obj, "fast_caches", ()):
            _fc.mark_dirty()
        if getattr(plot_obj, "canvas", None) is not None:
            plot_obj.canvas.draw_idle()
    return txt
class _LazyPyplot:
    def __getattr__(self, item):
        import matplotlib.pyplot as _plt
        globals()['_plt_module'] = _plt
        return getattr(_plt, item)
_plt_module = _LazyPyplot()
def fk_all(q_rad):
    from .dh_thuan import fk_all as _fk
    globals()["fk_all"] = _fk
    return _fk(q_rad)
def fk_all_joints_batch(q_batch_rad, out=None, return_transforms=False):
    from .dh_thuan import fk_all_joints_batch as _fkb
    globals()["fk_all_joints_batch"] = _fkb
    return _fkb(q_batch_rad, out=out, return_transforms=return_transforms)
def fk_batch(q_batch_rad, return_full=False, out=None, workspace=None, all_links=False):
    from .dh_thuan import fk_batch as _fkb_full
    globals()["fk_batch"] = _fkb_full
    return _fkb_full(q_batch_rad, return_full=return_full, out=out, workspace=workspace, all_links=all_links)
def fk_tcp_batch(q_batch_rad, out=None, return_full=False, return_rot=False, workspace=None):
    from . import dh_thuan as _dh
    fn = getattr(_dh, "fk_tcp_batch", None)
    if fn is not None:
        globals()["fk_tcp_batch"] = fn
        return fn(q_batch_rad, out=out, return_full=return_full, return_rot=return_rot, workspace=workspace)
    pts = _dh.fk_all_joints_batch(q_batch_rad)[:, -1, :]
    if out is not None:
        out[:len(pts)] = pts
        return out
    return pts
def _R_batch_to_unwrapped_rpy_deg(R_batch, init_rpy_rad=None):
    """Trich xuat chuoi goc (Roll, Pitch, Yaw) (do) lien tuc khong nhay +-360 deg tai +-180 deg tu (N, 3, 3) SO(3)."""
    R = np.asarray(R_batch, dtype=np.float64)
    n = len(R)
    if n == 0:
        return np.empty((0, 3), dtype=np.float64)
    r00, r01, r10, r11 = R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1]
    r20, r21, r22 = R[:, 2, 0], R[:, 2, 1], R[:, 2, 2]
    sy_v = np.clip(-r20, -1.0, 1.0)
    pitch_c = np.arcsin(sy_v)
    sing_p = np.hypot(r00, r10) < 1e-6
    roll_c = np.arctan2(r21, r22)
    yaw_c = np.arctan2(r10, r00)
    roll_a = np.arctan2(-r21, -r22)
    pitch_a = np.where(pitch_c >= 0.0, math.pi - pitch_c, -math.pi - pitch_c)
    yaw_a = np.arctan2(-r10, -r00)
    delta_sing = np.arctan2(np.where(sy_v >= 0.0, r01, -r01), r11)
    sing_l = sing_p.tolist()
    rc, pc, yc = roll_c.tolist(), pitch_c.tolist(), yaw_c.tolist()
    ra, pa, ya = roll_a.tolist(), pitch_a.tolist(), yaw_a.tolist()
    ds, sy_l = delta_sing.tolist(), sy_v.tolist()
    pi = math.pi
    two_pi = 2.0 * pi
    if init_rpy_rad is not None:
        pr, pp, py = float(init_rpy_rad[0]), float(init_rpy_rad[1]), float(init_rpy_rad[2])
    elif sing_l[0]:
        py = 0.0
        for k0 in range(1, n):
            if not sing_l[k0]:
                py = yc[k0]
                break
        pp = pc[0]
        pr = (py + ds[0]) if sy_l[0] >= 0.0 else (ds[0] - py)
        pr = ((pr + pi) % two_pi) - pi
    else:
        pr, pp, py = rc[0], pc[0], yc[0]
    out_r = [0.0] * n
    out_p = [0.0] * n
    out_y = [0.0] * n
    for k in range(n):
        if sing_l[k]:
            p_k = pp + ((pc[k] - pp + pi) % two_pi - pi)
            y_k = py
            dsk = ds[k]
            r_raw = (y_k + dsk) if sy_l[k] >= 0.0 else (dsk - y_k)
            r_k = pr + ((r_raw - pr + pi) % two_pi - pi)
        else:
            dr1 = (rc[k] - pr + pi) % two_pi - pi
            dp1 = (pc[k] - pp + pi) % two_pi - pi
            dy1 = (yc[k] - py + pi) % two_pi - pi
            dr2 = (ra[k] - pr + pi) % two_pi - pi
            dp2 = (pa[k] - pp + pi) % two_pi - pi
            dy2 = (ya[k] - py + pi) % two_pi - pi
            if (dr1 * dr1 + dp1 * dp1 + dy1 * dy1) <= (dr2 * dr2 + dp2 * dp2 + dy2 * dy2):
                r_k = pr + dr1
                p_k = pp + dp1
                y_k = py + dy1
            else:
                r_k = pr + dr2
                p_k = pp + dp2
                y_k = py + dy2
        out_r[k] = r_k
        out_p[k] = p_k
        out_y[k] = y_k
        pr, pp, py = r_k, p_k, y_k
    rpy_rad = np.empty((n, 3), dtype=np.float64)
    rpy_rad[:, 0] = out_r
    rpy_rad[:, 1] = out_p
    rpy_rad[:, 2] = out_y
    return np.degrees(rpy_rad)
def _unwrap_rpy_deg_finite(arr):
    """Unwrap Roll/Pitch/Yaw (do) theo tung doan huu han lien tuc voi chu ky 360 deg, giu nguyen NaN."""
    if arr is None:
        return None
    a = np.asarray(arr, dtype=np.float64)
    if a.size == 0:
        return a.copy()
    is_1d = (a.ndim == 1)
    out = np.array(a[:, None] if is_1d else a, dtype=np.float64, copy=True)
    if _fast_all_finite(out):
        unw = np.unwrap(out, period=360.0, axis=0)
        return unw[:, 0] if is_1d else unw
    n_rows, n_cols = out.shape
    for c in range(n_cols):
        col = out[:, c]
        fin = np.isfinite(col)
        if not np.any(fin):
            continue
        if np.all(fin):
            out[:, c] = np.unwrap(col, period=360.0)
            continue
        padded = np.empty(n_rows + 2, dtype=bool)
        padded[0] = False
        padded[1:-1] = fin
        padded[-1] = False
        diff = np.diff(padded.astype(np.int8))
        starts = np.flatnonzero(diff == 1)
        ends = np.flatnonzero(diff == -1)
        for s, e in zip(starts, ends):
            if e - s >= 2:
                col[s:e] = np.unwrap(col[s:e], period=360.0)
    return out[:, 0] if is_1d else out
def extract_tcp_rpy_deg_from_joints(q_deg, *, unwrap=True):
    """Tinh (Roll, Pitch, Yaw) (do) tu chuoi goc khop (N, 6), ho tro NaN va unwrap lien tuc qua +-180 deg."""
    q_arr = np.asarray(q_deg, dtype=np.float64).reshape((-1, 6))
    n = len(q_arr)
    if n == 0:
        return np.empty((0, 3), dtype=np.float64)
    out = np.full((n, 3), np.nan, dtype=np.float64)
    valid = np.all(np.isfinite(q_arr), axis=1)
    if not np.any(valid):
        return out
    T_v = fk_batch(np.radians(q_arr[valid]), return_full=True)
    R_v = T_v[:, :3, :3]
    if unwrap:
        out[valid] = _R_batch_to_unwrapped_rpy_deg(R_v)
    else:
        cy = np.hypot(R_v[:, 0, 0], R_v[:, 1, 0])
        sing_p = cy < 1e-6
        pitch = np.arctan2(-R_v[:, 2, 0], cy)
        roll = np.where(
            sing_p,
            np.arctan2(-R_v[:, 1, 2], R_v[:, 1, 1]),
            np.arctan2(R_v[:, 2, 1], R_v[:, 2, 2]),
        )
        yaw = np.where(sing_p, 0.0, np.arctan2(R_v[:, 1, 0], R_v[:, 0, 0]))
        out[valid] = np.degrees(np.column_stack((roll, pitch, yaw)))
    return out
_UNIT_ELLIPSOID_WIRE = None
_NAN_PT = None
_COS_CYL = None
_SIN_CYL = None
def _ensure_geom_wire_constants():
    global _UNIT_ELLIPSOID_WIRE, _NAN_PT, _COS_CYL, _SIN_CYL
    if _UNIT_ELLIPSOID_WIRE is None:
        t_el = np.linspace(0.0, 2.0 * math.pi, 36)
        c1d, s1d = np.cos(t_el), np.sin(t_el)
        w = np.zeros((110, 3), dtype=np.float64)
        w[0:36, 0], w[0:36, 1] = c1d, s1d
        w[36, :] = np.nan
        w[37:73, 0], w[37:73, 2] = c1d, s1d
        w[73, :] = np.nan
        w[74:110, 1], w[74:110, 2] = c1d, s1d
        _UNIT_ELLIPSOID_WIRE = w
        _NAN_PT = w[36:37]
        t_cyl = np.linspace(0.0, 2.0 * math.pi, 49)
        _COS_CYL, _SIN_CYL = np.cos(t_cyl), np.sin(t_cyl)
    return _UNIT_ELLIPSOID_WIRE
_WORKSPACE_WIREFRAME_CACHE = {}
def get_cached_workspace_wireframe(
    bounds=(-700.0, 700.0, -700.0, 700.0, -200.0, 1000.0),
    r_inner=180.0,
    r_outer=850.0,
    z_min=-200.0,
    z_max=1000.0,
    include_cylinder=True,
):
    b_tuple = tuple(round(float(v), 2) for v in bounds) if bounds is not None else (-700.0, 700.0, -700.0, 700.0, -200.0, 1000.0)
    key = (b_tuple, round(float(r_inner), 2), round(float(r_outer), 2), round(float(z_min), 2), round(float(z_max), 2), bool(include_cylinder))
    cached = _WORKSPACE_WIREFRAME_CACHE.get(key)
    if cached is not None:
        return cached
    x0, x1, y0, y1, zb0, zb1 = b_tuple
    box_xs = np.array([x0, x1, x1, x0, x0, np.nan, x0, x1, x1, x0, x0, np.nan, x0, x0, np.nan, x1, x1, np.nan, x1, x1, np.nan, x0, x0], dtype=np.float64)
    box_ys = np.array([y0, y0, y1, y1, y0, np.nan, y0, y0, y1, y1, y0, np.nan, y0, y0, np.nan, y0, y0, np.nan, y1, y1, np.nan, y1, y1], dtype=np.float64)
    box_zs = np.array([zb0, zb0, zb0, zb0, zb0, np.nan, zb1, zb1, zb1, zb1, zb1, np.nan, zb0, zb1, np.nan, zb0, zb1, np.nan, zb0, zb1, np.nan, zb0, zb1], dtype=np.float64)
    box_wire = np.column_stack([box_xs, box_ys, box_zs])
    if not include_cylinder:
        wire = np.ascontiguousarray(box_wire, dtype=np.float64)
    else:
        _ensure_geom_wire_constants()
        parts = [box_wire]
        for r in (float(r_inner), float(r_outer)):
            if r > 0.0:
                cx = r * _COS_CYL
                cy = r * _SIN_CYL
                cz_bot = np.full_like(cx, float(z_min))
                cz_top = np.full_like(cx, float(z_max))
                ring_bot = np.column_stack([cx, cy, cz_bot])
                ring_top = np.column_stack([cx, cy, cz_top])
                pillars = []
                for ang_idx in (0, 12, 24, 36):
                    px, py = cx[ang_idx], cy[ang_idx]
                    pillars.append(np.array([[px, py, float(z_min)], [px, py, float(z_max)], [np.nan, np.nan, np.nan]], dtype=np.float64))
                parts.extend([_NAN_PT, ring_bot, _NAN_PT, ring_top, _NAN_PT] + pillars)
        wire = np.ascontiguousarray(np.vstack(parts), dtype=np.float64)
    if len(_WORKSPACE_WIREFRAME_CACHE) > 32:
        _WORKSPACE_WIREFRAME_CACHE.clear()
    _WORKSPACE_WIREFRAME_CACHE[key] = wire
    return wire
_NON_ADJ_PAIR_I = (0, 0, 0, 0, 1, 1, 1, 2, 2, 3)
_NON_ADJ_PAIR_J = (2, 3, 4, 5, 3, 4, 5, 4, 5, 5)
def compute_link_proximity_segments_batch(pts_or_q_batch, threshold_mm=160.0, out_segments_buf=None):
    arr = np.asarray(pts_or_q_batch, dtype=np.float64)
    if arr.ndim == 1 and arr.size == 6:
        pts_batch = fk_all(np.radians(arr))[None, :, :3, 3]
    elif arr.ndim == 2 and arr.shape == (7, 3):
        pts_batch = arr[None, :, :]
    elif arr.ndim == 2 and arr.shape[1] == 6:
        pts_batch = fk_all_joints_batch(np.radians(arr))
    elif arr.ndim == 3 and arr.shape[1:] == (7, 3):
        pts_batch = arr
    else:
        pts_batch = arr.reshape((-1, 7, 3))
    midpoints = 0.5 * (pts_batch[:, :-1, :] + pts_batch[:, 1:, :])
    p_i = midpoints[:, _NON_ADJ_PAIR_I, :]
    p_j = midpoints[:, _NON_ADJ_PAIR_J, :]
    diffs = p_i - p_j
    dists_sq = np.einsum("ijk,ijk->ij", diffs, diffs)
    dists = np.sqrt(dists_sq, out=dists_sq)
    min_dist = float(np.min(dists)) if dists.size > 0 else float("inf")
    mask = dists < float(threshold_mm)
    count = int(np.count_nonzero(mask))
    if out_segments_buf is None:
        out_segments_buf = np.empty((max(1, pts_batch.shape[0] * 10), 2, 3), dtype=np.float64)
    if count > 0:
        cap = min(count, len(out_segments_buf))
        if cap == count:
            out_segments_buf[:cap, 0, :] = p_i[mask]
            out_segments_buf[:cap, 1, :] = p_j[mask]
        else:
            r_idx, p_idx = np.nonzero(mask)
            out_segments_buf[:cap, 0, :] = p_i[r_idx[:cap], p_idx[:cap]]
            out_segments_buf[:cap, 1, :] = p_j[r_idx[:cap], p_idx[:cap]]
        segs_view = out_segments_buf[:cap]
    else:
        segs_view = out_segments_buf[:0]
    return {
        "segments": segs_view,
        "count": count,
        "min_dist_mm": min_dist,
        "pair_distances": dists,
    }
def compute_trajectory_curvature(points):
    pts = np.asarray(points, dtype=float)
    n = len(pts)
    if n < 3:
        return np.zeros(max(0, n - 1), dtype=float)
    diffs = pts[1:] - pts[:-1]
    norms = np.sqrt(np.einsum("ij,ij->i", diffs, diffs))
    norms_safe = np.maximum(norms, 1e-6)
    dot = np.einsum("ij,ij->i", diffs[:-1], diffs[1:])
    cos_theta = dot / (norms_safe[:-1] * norms_safe[1:])
    np.clip(cos_theta, -1.0, 1.0, out=cos_theta)
    theta = np.arccos(cos_theta)
    ds_safe = np.maximum(0.5 * (norms[:-1] + norms[1:]), 1e-6)
    kappa_nodes = theta / ds_safe
    kappa_segs = np.zeros(n - 1, dtype=float)
    if len(kappa_nodes) > 0:
        kappa_segs[0] = kappa_nodes[0]
        kappa_segs[1:-1] = 0.5 * (kappa_nodes[:-1] + kappa_nodes[1:])
        kappa_segs[-1] = kappa_nodes[-1]
    return kappa_segs
_CURVATURE_LUT = None
_SPEED_HEATMAP_LUT = None
def _get_curvature_lut():
    global _CURVATURE_LUT
    if _CURVATURE_LUT is None:
        u = np.linspace(0.0, 1.0, 256, dtype=np.float32)
        lut = np.ones((256, 4), dtype=np.float32)
        lo = u <= 0.5
        t_lo = u[lo] * 2.0
        t_hi = (u[~lo] - 0.5) * 2.0
        lut[lo, 0] = 0.1333 + (0.9176 - 0.1333) * t_lo
        lut[lo, 1] = 0.7725 + (0.7020 - 0.7725) * t_lo
        lut[lo, 2] = 0.3686 + (0.0314 - 0.3686) * t_lo
        lut[~lo, 0] = 0.9176 + (0.9373 - 0.9176) * t_hi
        lut[~lo, 1] = 0.7020 + (0.2667 - 0.7020) * t_hi
        lut[~lo, 2] = 0.0314 + (0.2667 - 0.0314) * t_hi
        lut[:, 3] = 0.92
        _CURVATURE_LUT = lut
    return _CURVATURE_LUT
def _get_speed_heatmap_lut():
    global _SPEED_HEATMAP_LUT
    if _SPEED_HEATMAP_LUT is None:
        u = np.linspace(0.0, 1.0, 256, dtype=np.float32)
        lut = np.ones((256, 4), dtype=np.float32)
        stops_u = np.array([0.0, 0.35, 0.70, 1.0], dtype=np.float32)
        stops_r = np.array([0.0078, 0.0627, 0.9608, 0.9373], dtype=np.float32)
        stops_g = np.array([0.5176, 0.7255, 0.6196, 0.2667], dtype=np.float32)
        stops_b = np.array([0.7804, 0.5059, 0.0431, 0.2667], dtype=np.float32)
        lut[:, 0] = np.interp(u, stops_u, stops_r)
        lut[:, 1] = np.interp(u, stops_u, stops_g)
        lut[:, 2] = np.interp(u, stops_u, stops_b)
        lut[:, 3] = 0.95
        lut = np.ascontiguousarray(lut, dtype=np.float32)
        lut.flags.writeable = False
        _SPEED_HEATMAP_LUT = lut
    return _SPEED_HEATMAP_LUT
_get_speed_heatmap_lut_256 = _get_speed_heatmap_lut
def map_speeds_to_rgba_lut(speeds, vmax_mm_s=None, out=None, *, vmax=None):
    """Map 1D TCP speeds (N,) -> (N, 4) float32 RGBA via static 256x4 LUT in O(1)/elem (< 2 ms for 10,000 segments)."""
    lut = _get_speed_heatmap_lut()
    sp = np.asarray(speeds, dtype=np.float32).ravel()
    n = len(sp)
    if n == 0:
        return np.empty((0, 4), dtype=np.float32) if out is None else out[:0]
    vm = vmax_mm_s if vmax_mm_s is not None else vmax
    if vm is not None and float(vm) > 1e-6:
        vmax_val = float(vm)
    elif _fast_all_finite(sp):
        vmax_val = max(1.0, float(sp.max()))
    else:
        fin = np.isfinite(sp)
        vmax_val = max(1.0, float(sp[fin].max())) if np.any(fin) else 1.0
    scale = np.float32(255.0 / max(1.0, vmax_val))
    scaled = np.multiply(sp, scale)
    if not _fast_all_finite(scaled):
        scaled = np.where(np.isfinite(scaled), scaled, np.where(scaled > 0.0, np.float32(255.0), np.float32(0.0)))
    np.clip(scaled, 0.0, 255.0, out=scaled)
    idx = scaled.astype(np.intp)
    if out is not None and len(out) >= n:
        return np.take(lut, idx, axis=0, out=out[:n])
    return np.take(lut, idx, axis=0)
map_speed_heatmap_rgba_lut = map_speeds_to_rgba_lut
DRAG_LOD_POINT_THRESHOLD = 1500
DRAG_LOD_MAX_SEGMENTS = 600
DRAG_LOD_RESTORE_MS = 80
def decimate_drag_lod_points(pts, *, active_drag=True, threshold=DRAG_LOD_POINT_THRESHOLD, max_segments=DRAG_LOD_MAX_SEGMENTS):
    """Uniform-stride O(1) subsample to <= max_segments when active_drag and len(pts) > threshold (Mục 10.4 > 90 FPS)."""
    arr = pts if isinstance(pts, np.ndarray) else np.asarray(pts, dtype=np.float64)
    n = len(arr)
    max_seg = max(1, int(max_segments))
    if not active_drag or n <= max(int(threshold), max_seg + 1):
        return arr
    step = max(2, (n - 1 + max_seg - 1) // max_seg)
    sub = arr[::step]
    if len(sub) > max_seg + 1 or len(sub) < 2 or not np.array_equal(sub[-1], arr[-1]):
        idx = np.linspace(0, n - 1, max_seg + 1, dtype=np.intp)
        return arr[idx]
    return sub
def compute_tcp_speed_profile(points, timestamps=None, dt_s=0.04):
    """Tinh van toc dai doan thang ||V_tcp|| (mm/s) doc chuoi diem 3D (N, 3) -> mang (max(0, N-1),)."""
    pts = np.asarray(points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] < 3 or len(pts) < 2:
        return np.zeros(0, dtype=np.float64)
    pts3 = pts[:, :3]
    diffs = pts3[1:] - pts3[:-1]
    ds = np.sqrt(np.einsum("ij,ij->i", diffs, diffs))
    ds = np.where(np.isfinite(ds), ds, 0.0)
    dt_fallback = max(float(dt_s) if dt_s is not None else 0.04, 1e-4)
    if timestamps is not None:
        ts = np.asarray(timestamps, dtype=np.float64).ravel()
        if len(ts) == len(pts3):
            dt = np.diff(ts)
            valid_dt = np.isfinite(dt) & (dt > 1e-6)
            if np.all(valid_dt):
                speeds = ds / dt
                return np.where(np.isfinite(speeds), speeds, 0.0)
            if np.any(valid_dt):
                med_dt = float(np.median(dt[valid_dt]))
                dt_safe = np.where(valid_dt, dt, max(med_dt, dt_fallback))
                speeds = ds / dt_safe
                return np.where(np.isfinite(speeds), speeds, 0.0)
    speeds = ds / dt_fallback
    return np.where(np.isfinite(speeds), speeds, 0.0)
def _decimate_trail_with_timestamps(tr, ts_list=None, max_points=108):
    arr = tr.to_array() if isinstance(tr, _CompactTrailRing) else (
        tr if (isinstance(tr, np.ndarray) and tr.dtype == np.float64) else np.asarray(tr, dtype=np.float64)
    )
    n = len(arr)
    if n == 0:
        return np.empty((0, 3), dtype=np.float64), None
    cap = max(8, int(max_points))
    if n <= cap:
        pts_sub = np.asarray(arr[:, :3], dtype=np.float64)
        ts_sub = np.asarray(ts_list, dtype=np.float64).ravel() if (ts_list is not None and len(ts_list) == n) else None
        return pts_sub, ts_sub
    idx = np.linspace(0, n - 1, cap, dtype=np.intp)
    pts_sub = np.asarray(arr[idx, :3], dtype=np.float64)
    if ts_list is not None and len(ts_list) == n:
        if isinstance(ts_list, np.ndarray):
            ts_sub = np.asarray(ts_list[idx], dtype=np.float64).ravel()
        else:
            ts_sub = np.fromiter((float(ts_list[int(k)]) for k in idx), dtype=np.float64, count=len(idx))
    else:
        ts_sub = None
    return pts_sub, ts_sub
_MODE_TITLES = {
    "vi_tri": "Góc khớp θ (độ)",
    "van_toc": "Vận tốc góc khớp (độ/s)",
    "gia_toc": "Gia tốc góc khớp (độ/s²)",
}
_FIG_SUPTITLES = {
    "vi_tri": "ĐỒ THỊ KHÔNG GIAN KHỚP · GÓC KHỚP Θ (ĐỘ)",
    "van_toc": "ĐỒ THỊ KHÔNG GIAN KHỚP · VẬN TỐC GÓC KHỚP (ĐỘ/S)",
    "gia_toc": "ĐỒ THỊ KHÔNG GIAN KHỚP · GIA TỐC GÓC KHỚP (ĐỘ/S²)",
}
def _compute_3robots_segments_batch(q_batch_rad, pts_buf=None, segments_buf=None):
    pts = fk_all_joints_batch(q_batch_rad, out=pts_buf)
    if segments_buf is None:
        segments_buf = np.empty((18, 2, 3), dtype=np.float64)
    segments_buf[:, 0] = pts[:, :-1, :].reshape(18, 3)
    segments_buf[:, 1] = pts[:, 1:, :].reshape(18, 3)
    return pts, segments_buf
def _is_quantized_staircase(values, t_arr=None):
    if values is None or len(values) < 7:
        return False
    arr = values if (isinstance(values, np.ndarray) and values.dtype == np.float64) else np.asarray(values, dtype=np.float64)
    if arr.ndim == 1:
        arr = arr[:, None]
    if len(arr) < 7:
        return False
    if t_arr is not None:
        t_v = t_arr if (isinstance(t_arr, np.ndarray) and t_arr.dtype == np.float64 and t_arr.ndim == 1) else np.asarray(t_arr, dtype=np.float64).ravel()
        if len(t_v) < 7:
            return False
        dt_all = np.diff(t_v)
        pos_dt = dt_all[dt_all > 1e-6]
        if len(pos_dt) == 0 or float(np.median(pos_dt)) > 0.085:
            return False
    else:
        t_v = None
    diffs = np.diff(arr, axis=0)
    if diffs.size == 0:
        return False
    dt_col = np.diff(t_v) if (t_v is not None and len(t_v) == len(arr)) else None
    adiffs = np.abs(diffs)
    col_max = np.max(adiffs, axis=0)
    active_cols = np.flatnonzero(col_max > 1e-6)
    if len(active_cols) == 0:
        return False
    for c in active_cols:
        d = diffs[:, c]
        cd = adiffs[:, c]
        if dt_col is not None and np.all(dt_col > 1e-9):
            slopes = d / dt_col
            if float(np.max(slopes) - np.min(slopes)) <= 1e-6 * max(float(np.max(np.abs(slopes))), 1.0):
                continue
        n_d = len(cd)
        nz = cd[cd > 1e-7]
        if len(nz) < 2:
            if len(nz) == 1:
                idx_jump = int(np.flatnonzero(cd > 1e-7)[0])
                if (
                    idx_jump >= 3
                    and (n_d - 1 - idx_jump) >= 3
                    and bool(np.all(cd[idx_jump - 3 : idx_jump] <= 1e-7))
                    and bool(np.all(cd[idx_jump + 1 : idx_jump + 4] <= 1e-7))
                ):
                    return True
            continue
        is_zero = cd <= 1e-7
        dwell_mask = np.zeros(n_d, dtype=bool)
        if np.any(is_zero):
            padded = np.concatenate(([False], is_zero, [False]))
            edges = np.flatnonzero(padded[1:] != padded[:-1])
            starts = edges[0::2]
            ends = edges[1::2]
            for s_i, e_i in zip(starts, ends):
                if (e_i - s_i) >= 4:
                    dwell_mask[s_i:e_i] = True
        active_idx = np.flatnonzero(~dwell_mask)
        if len(active_idx) < 4:
            active_idx = np.arange(n_d)
        act_cd = cd[active_idx]
        act_nz = act_cd[act_cd > 1e-7]
        if len(act_nz) < 2:
            continue
        internal_zero_ratio = float(np.mean(act_cd <= 1e-7))
        d2_full = np.diff(d)
        ad2_full = np.abs(d2_full)
        act_d2_mask = (~dwell_mask[:-1]) & (~dwell_mask[1:])
        act_d2 = d2_full[act_d2_mask] if np.count_nonzero(act_d2_mask) >= 3 else d2_full
        act_ad2 = np.abs(act_d2)
        med_act_nz = max(float(np.median(act_nz)), 1e-9)
        p75_ad2 = float(np.percentile(act_ad2, 75)) if len(act_ad2) > 0 else 0.0
        max_d2 = float(np.max(act_ad2)) if len(act_ad2) > 0 else float(np.max(ad2_full))
        nz_d2 = act_d2[act_ad2 > 1e-7]
        sign_flip_ratio = float(np.mean((nz_d2[:-1] * nz_d2[1:]) < 0.0)) if len(nz_d2) >= 3 else 0.0
        zero_d2_ratio = float(np.mean(act_ad2 <= 1e-7)) if len(act_ad2) > 0 else 0.0
        if len(act_ad2) >= 4:
            nz2 = act_ad2[act_ad2 > 1e-7]
            if len(nz2) >= 2:
                q_step = float(min(np.percentile(act_nz, 20), np.percentile(nz2, 30)))
                if q_step >= 1e-4:
                    r1 = act_nz / q_step
                    r2 = nz2 / q_step
                    err1 = float(np.median(np.abs(r1 - np.rint(r1))))
                    err2 = float(np.median(np.abs(r2 - np.rint(r2))))
                    if err1 < 0.09 and err2 < 0.09 and (zero_d2_ratio >= 0.10 or sign_flip_ratio >= 0.12 or p75_ad2 >= 0.18 * med_act_nz):
                        return True
            if zero_d2_ratio >= 0.15 and max_d2 >= 0.35 * med_act_nz:
                q_step_nz = float(np.percentile(act_nz, 20))
                if q_step_nz >= 1e-4:
                    r_nz = act_nz / q_step_nz
                    if float(np.median(np.abs(r_nz - np.rint(r_nz)))) < 0.09:
                        return True
        if internal_zero_ratio < 0.05 and sign_flip_ratio < 0.12 and p75_ad2 < 0.22 * med_act_nz:
            continue
        if internal_zero_ratio >= 0.08:
            q_step0 = float(np.percentile(act_nz, 15))
            if q_step0 >= 0.0010:
                ratio0 = act_nz / q_step0
                if float(np.median(np.abs(ratio0 - np.rint(ratio0)))) < 0.12:
                    return True
            alt_act = int(np.sum((act_cd[:-1] <= 1e-7) & (act_cd[1:] > 1e-7)))
            if alt_act >= max(2, len(act_cd) // 7) and max_d2 > 0.45 * med_act_nz:
                return True
            if max_d2 > 2.2 * float(np.median(act_cd)) and p75_ad2 >= 0.25 * med_act_nz:
                return True
        if len(act_ad2) >= 4:
            if sign_flip_ratio >= 0.22 and p75_ad2 >= 0.20 * med_act_nz:
                return True
            if p75_ad2 >= 0.32 * med_act_nz and sign_flip_ratio >= 0.12:
                return True
    return False
_TRICUBE_SG_KERNEL_CACHE = {}
_GAUSS_DERIV_KERNEL_CACHE = {}
def _get_tricube_sg_kernel(hw, poly_deg=2):
    deg = min(int(poly_deg), 2 * int(hw))
    key = (int(hw), deg)
    ker = _TRICUBE_SG_KERNEL_CACHE.get(key)
    if ker is None:
        k = np.arange(-hw, hw + 1, dtype=np.float64)
        u = np.abs(k) / float(hw + 1)
        w = (1.0 - (u ** 3)) ** 3
        x_mat = np.vander(k, N=deg + 1, increasing=True)
        wx_mat = x_mat * w[:, None]
        ker = (np.linalg.pinv(x_mat.T @ wx_mat)[0, :] @ wx_mat.T).ravel()[::-1]
        _TRICUBE_SG_KERNEL_CACHE[key] = ker
    return ker
def _get_gauss_deriv_kernel(hw, sigma_scale=0.45):
    key = (int(hw), round(float(sigma_scale), 3))
    ker = _GAUSS_DERIV_KERNEL_CACHE.get(key)
    if ker is None:
        k = np.arange(-hw, hw + 1, dtype=np.float64)
        sig = max(0.85, float(sigma_scale) * float(hw))
        w = np.exp(-0.5 * (k / sig) ** 2)
        w /= float(np.sum(w))
        _GAUSS_DERIV_KERNEL_CACHE[key] = w
        ker = w
    return ker
def _convolve_1d_padded(col, t_vec, dt_med, weights, *, const_extrap=False):
    n = len(col)
    half_w = len(weights) // 2
    if half_w < 1 or n <= 2 * half_w + 1:
        return col.copy()
    if const_extrap:
        m_edge = min(n, max(2, half_w + 1))
        head_pad = np.full(half_w, float(np.mean(col[:m_edge])), dtype=np.float64)
        tail_pad = np.full(half_w, float(np.mean(col[n - m_edge :])), dtype=np.float64)
    else:
        m_fit = min(n, max(3, min(2 * half_w + 1, half_w + 3)))
        t_h = t_vec[:m_fit] - float(t_vec[0])
        th_c = t_h - float(np.mean(t_h))
        denom_h = float(np.dot(th_c, th_c))
        idx_pad = np.arange(half_w, 0, -1, dtype=np.float64) * dt_med
        idx_tail = np.arange(1, half_w + 1, dtype=np.float64) * dt_med
        if denom_h > 1e-15:
            y_h = col[:m_fit]
            slope_h = float(np.dot(th_c, y_h - float(np.mean(y_h)))) / denom_h
            y0_h = float(np.mean(y_h)) - slope_h * float(np.mean(t_h))
            head_pad = y0_h - slope_h * idx_pad
        else:
            head_pad = np.full(half_w, float(col[0]), dtype=np.float64)
        t_t = t_vec[n - m_fit :] - float(t_vec[-1])
        tt_c = t_t - float(np.mean(t_t))
        denom_t = float(np.dot(tt_c, tt_c))
        if denom_t > 1e-15:
            y_t = col[n - m_fit :]
            slope_t = float(np.dot(tt_c, y_t - float(np.mean(y_t)))) / denom_t
            y0_t = float(np.mean(y_t)) - slope_t * float(np.mean(t_t))
            tail_pad = y0_t + slope_t * idx_tail
        else:
            tail_pad = np.full(half_w, float(col[-1]), dtype=np.float64)
    return np.convolve(np.concatenate((head_pad, col, tail_pad)), weights, mode="valid")
def _reconstruct_single_active_stroke(t_sub, col_sub, dt_med, q_step, *, pin_head=False, pin_tail=False):
    n = len(t_sub)
    if n < 4:
        return col_sub.copy(), 0.0
    dy = np.diff(col_sub)
    ady = np.abs(dy)
    nz_idx = np.flatnonzero(ady > 1e-7)
    if len(nz_idx) == 0:
        return col_sub.copy(), -1.0
    if len(nz_idx) == 1:
        i0 = int(nz_idx[0])
        t_tr = 0.5 * float(t_sub[i0] + t_sub[i0 + 1])
        half_span = min(0.24, max(0.18 if q_step >= 0.35 else 4.0 * dt_med, 0.48 * float(t_sub[-1] - t_sub[0])))
        u = np.clip((t_sub - (t_tr - half_span)) / max(1e-6, 2.0 * half_span), 0.0, 1.0)
        s = (u ** 3) * (10.0 + u * (-15.0 + 6.0 * u))
        return float(col_sub[0]) + float(col_sub[-1] - col_sub[0]) * s, max(0.18, half_span)
    t_trans = 0.5 * (t_sub[nz_idx] + t_sub[nz_idx + 1])
    y_trans = 0.5 * (col_sub[nz_idx] + col_sub[nz_idx + 1])
    dt_steps = np.diff(t_trans)
    pos_step_dt = dt_steps[dt_steps > 1e-6]
    if len(pos_step_dt) == 0:
        return col_sub.copy(), 0.0
    med_step_dt = float(np.median(pos_step_dt))
    p25_step_dt = float(np.percentile(pos_step_dt, 25))
    zero_ratio = 1.0 - (float(len(nz_idx)) / float(n - 1))
    if (zero_ratio < 0.35 or p25_step_dt <= 2.2 * dt_med) and q_step <= 0.30:
        b_edges = np.concatenate(([0], nz_idx + 1, [n]))
        r_lens = b_edges[1:] - b_edges[:-1]
        s_idx = b_edges[:-1]
        e_idx = b_edges[1:] - 1
        t_mid = 0.5 * (t_sub[s_idx] + t_sub[e_idx])
        y_mid = col_sub[s_idx].astype(np.float64, copy=True)
        t_mid[0] = float(t_sub[0])
        t_mid[-1] = float(t_sub[-1])
        y_dense = np.interp(t_sub, t_mid, y_mid) if len(t_mid) >= 2 else col_sub.copy()
        eff_dt = max(p25_step_dt, 0.052, min(0.080, 0.55 * float(np.percentile(r_lens, 92)) * dt_med))
        hw_d = min(max(3, int(round(eff_dt / max(1e-4, dt_med)))), max(1, (n - 1) // 3))
        y_dense = _convolve_1d_padded(y_dense, t_sub, dt_med, _get_tricube_sg_kernel(hw_d, 2))
        if pin_head or pin_tail:
            tap = min(hw_d + 2, n // 3)
            if tap >= 2:
                w_tap = np.linspace(0.0, 1.0, tap, dtype=np.float64)
                if pin_head:
                    y_dense[:tap] = float(col_sub[0]) * (1.0 - w_tap) + y_dense[:tap] * w_tap
                if pin_tail:
                    y_dense[n - tap :] = y_dense[n - tap :] * w_tap[::-1] + float(col_sub[-1]) * (1.0 - w_tap[::-1])
        return y_dense, eff_dt
    first_step_dt = float(t_trans[1] - t_trans[0])
    last_step_dt = float(t_trans[-1] - t_trans[-2])
    lead_wait = float(t_trans[0] - t_sub[0])
    tail_wait = float(t_sub[-1] - t_trans[-1])
    dy_steps = np.diff(y_trans)
    if (
        not pin_head
        and not pin_tail
        and len(t_trans) >= 4
        and bool(np.all(dy_steps > 0.0) or np.all(dy_steps < 0.0))
        and (float(np.max(pos_step_dt)) - float(np.min(pos_step_dt))) <= 1.15 * dt_med
        and lead_wait <= 1.40 * max(first_step_dt, med_step_dt)
        and tail_wait <= 1.40 * max(last_step_dt, med_step_dt)
    ):
        t_c = t_trans - float(np.mean(t_trans))
        y_c = y_trans - float(np.mean(y_trans))
        denom_l = float(np.dot(t_c, t_c))
        if denom_l > 1e-12:
            slope_l = float(np.dot(t_c, y_c)) / denom_l
            y_line = float(np.mean(y_trans)) + slope_l * (t_sub - float(np.mean(t_trans)))
            if float(np.max(np.abs(y_trans - (float(np.mean(y_trans)) + slope_l * t_c)))) <= 0.30 * q_step:
                return y_line, med_step_dt
    slope_first = float(y_trans[1] - y_trans[0]) / max(1e-6, first_step_dt)
    slope_last = float(y_trans[-1] - y_trans[-2]) / max(1e-6, last_step_dt)
    knots_t = [float(t_sub[0])]
    knots_y = []
    if not pin_head and lead_wait <= 1.35 * max(first_step_dt, med_step_dt):
        y0_ext = float(y_trans[0]) - slope_first * lead_wait
        lo_0 = min(float(col_sub[0]), float(y_trans[0])) - 0.55 * q_step
        hi_0 = max(float(col_sub[0]), float(y_trans[0])) + 0.55 * q_step
        knots_y.append(min(max(y0_ext, lo_0), hi_0))
    else:
        t_pre = max(float(t_sub[0]) + 1e-6, float(t_trans[0]) - min(0.22, 0.85 * first_step_dt))
        knots_y.append(float(col_sub[0]))
        if t_pre > float(t_sub[0]) + 1e-5:
            knots_t.append(t_pre)
            knots_y.append(float(col_sub[0]))
    knots_t.extend(t_trans.tolist())
    knots_y.extend(y_trans.tolist())
    if not pin_tail and tail_wait <= 1.35 * max(last_step_dt, med_step_dt):
        y1_ext = float(y_trans[-1]) + slope_last * tail_wait
        lo_1 = min(float(col_sub[-1]), float(y_trans[-1])) - 0.55 * q_step
        hi_1 = max(float(col_sub[-1]), float(y_trans[-1])) + 0.55 * q_step
        knots_t.append(float(t_sub[-1]))
        knots_y.append(min(max(y1_ext, lo_1), hi_1))
    else:
        t_post = min(float(t_sub[-1]) - 1e-6, float(t_trans[-1]) + min(0.22, 0.85 * last_step_dt))
        if t_post < float(t_sub[-1]) - 1e-5:
            knots_t.append(t_post)
            knots_y.append(float(col_sub[-1]))
        knots_t.append(float(t_sub[-1]))
        knots_y.append(float(col_sub[-1]))
    kt = np.asarray(knots_t, dtype=np.float64)
    ky = np.asarray(knots_y, dtype=np.float64)
    m_k = len(kt)
    if m_k >= 5:
        k_neigh = min(m_k, max(5, min(11 if q_step < 0.35 else 6, int(round(0.45 * m_k)))))
        diff_mat = kt[None, :] - t_sub[:, None]
        abs_diff = np.abs(diff_mat)
        h_vec = np.partition(abs_diff, k_neigh - 1, axis=1)[:, k_neigh - 1]
        h_floor = max(2.2 * med_step_dt, 4.0 * dt_med)
        h_cap = 0.55 if q_step >= 0.35 else 1.50
        h_vec = np.clip(h_vec * 1.15, h_floor, max(h_floor, h_cap))
        u_mat = np.clip(abs_diff / h_vec[:, None], 0.0, 1.0)
        w_mat = (1.0 - (u_mat ** 3)) ** 3
        d1 = diff_mat
        d2 = d1 * d1
        s0 = np.sum(w_mat, axis=1)
        s1 = np.sum(w_mat * d1, axis=1)
        s2 = np.sum(w_mat * d2, axis=1)
        s3 = np.sum(w_mat * d2 * d1, axis=1)
        s4 = np.sum(w_mat * d2 * d2, axis=1)
        sy0 = np.sum(w_mat * ky[None, :], axis=1)
        sy1 = np.sum(w_mat * d1 * ky[None, :], axis=1)
        sy2 = np.sum(w_mat * d2 * ky[None, :], axis=1)
        m00 = s2 * s4 - s3 * s3
        m01 = s1 * s4 - s2 * s3
        m02 = s1 * s3 - s2 * s2
        det = s0 * m00 - s1 * m01 + s2 * m02
        valid = np.abs(det) > 1e-18
        y_lin = np.interp(t_sub, kt, ky)
        y_interp = np.where(valid, (sy0 * m00 - sy1 * m01 + sy2 * m02) / np.where(valid, det, 1.0), y_lin)
    else:
        y_interp = np.interp(t_sub, kt, ky)
    max_step_dt = float(np.max(pos_step_dt))
    cap_dt = 0.20 if q_step >= 0.35 else 0.28
    eff_step_dt = max(med_step_dt, min(cap_dt, 0.72 * max_step_dt))
    hw_s = min(max(2, int(round(0.95 * eff_step_dt / max(1e-4, dt_med)))), max(1, (n - 1) // 3))
    y_interp = _convolve_1d_padded(y_interp, t_sub, dt_med, _get_tricube_sg_kernel(hw_s, 2))
    if q_step < 0.35 and med_step_dt > 3.0 * dt_med:
        y_interp = _convolve_1d_padded(y_interp, t_sub, dt_med, _get_gauss_deriv_kernel(hw_s, 0.55))
    if pin_head or pin_tail:
        tap = min(hw_s + 2, n // 3)
        if tap >= 2:
            w_tap = np.linspace(0.0, 1.0, tap, dtype=np.float64)
            if pin_head:
                y_interp[:tap] = float(col_sub[0]) * (1.0 - w_tap) + y_interp[:tap] * w_tap
            if pin_tail:
                y_interp[n - tap :] = y_interp[n - tap :] * w_tap[::-1] + float(col_sub[-1]) * (1.0 - w_tap[::-1])
    return y_interp, eff_step_dt
def _reconstruct_staircase_col_with_quantum(t_vec, col, dt_med):
    n = len(t_vec)
    if n < 5:
        return col, 0.0, 0.0
    dy = np.diff(col)
    ady = np.abs(dy)
    nz_idx = np.flatnonzero(ady > 1e-7)
    if len(nz_idx) == 0:
        return col, -1.0, 0.0
    if len(nz_idx) == 1:
        idx_j = int(nz_idx[0])
        q_1 = float(ady[idx_j])
        if idx_j >= 3 and (n - 2 - idx_j) >= 3 and q_1 >= 1e-5:
            y_1, edt_1 = _reconstruct_single_active_stroke(t_vec, col, dt_med, q_1)
            return y_1, max(edt_1, 3.0 * dt_med), q_1
        return col, 0.0, 0.0
    zero_ratio = 1.0 - (float(len(nz_idx)) / float(n - 1))
    if zero_ratio < 0.06:
        return col, 0.0, 0.0
    nz_vals = ady[nz_idx]
    q_step = float(np.percentile(nz_vals, 20))
    if q_step < 1e-5:
        return col, 0.0, 0.0
    ratios = nz_vals / q_step
    q_err = float(np.median(np.abs(ratios - np.rint(ratios))))
    max_ratio_lim = 32.0 if q_err <= 0.08 else 5.5
    if q_err > 0.14 or float(np.max(ratios)) > max_ratio_lim:
        return col, 0.0, 0.0
    t_trans = 0.5 * (t_vec[nz_idx] + t_vec[nz_idx + 1])
    dt_trans = np.diff(t_trans)
    pos_dt_tr = dt_trans[dt_trans > 1e-6]
    if len(pos_dt_tr) == 0:
        return col, 0.0, 0.0
    p25_act_dt = float(np.percentile(pos_dt_tr, 25))
    if zero_ratio < 0.25 and p25_act_dt <= 1.6 * dt_med and q_err > 0.08:
        return col, 0.0, 0.0
    dwell_s = max(0.34 if (q_step < 0.35 and p25_act_dt <= 2.5 * dt_med) else (0.48 if q_step < 0.35 else 0.58), 10.0 * dt_med)
    split_ks = np.flatnonzero(dt_trans > dwell_s)
    if len(split_ks) == 0 and (t_trans[0] - t_vec[0]) <= dwell_s and (t_vec[-1] - t_trans[-1]) <= dwell_s:
        y_rec, eff_dt = _reconstruct_single_active_stroke(t_vec, col, dt_med, q_step)
        return y_rec, eff_dt, q_step
    y_out = col.astype(np.float64, copy=True)
    grp_starts = np.concatenate(([0], split_ks + 1))
    grp_ends = np.concatenate((split_ks, [len(nz_idx) - 1]))
    margin_samples = max(4, int(round((0.12 if q_step < 0.35 else 0.26) / max(1e-4, dt_med))))
    prev_end_idx = 0
    for gs, ge in zip(grp_starts, grp_ends):
        i_first = int(nz_idx[gs])
        i_last = int(nz_idx[ge]) + 1
        has_lead_dwell = (gs > 0) or ((t_trans[0] - t_vec[0]) > dwell_s)
        has_tail_dwell = (ge + 1 < len(nz_idx)) or ((t_vec[-1] - t_trans[-1]) > dwell_s)
        s_i = max(prev_end_idx, i_first - margin_samples) if has_lead_dwell else 0
        if ge + 1 < len(nz_idx):
            next_first = int(nz_idx[ge + 1])
            e_i = min(n, max(i_last + 1, min(i_last + margin_samples + 1, (i_last + next_first) // 2 + 1)))
        else:
            e_i = min(n, i_last + margin_samples + 1) if has_tail_dwell else n
        if e_i - s_i >= 4:
            y_sub, _ = _reconstruct_single_active_stroke(
                t_vec[s_i:e_i],
                col[s_i:e_i],
                dt_med,
                q_step,
                pin_head=has_lead_dwell,
                pin_tail=has_tail_dwell,
            )
            y_out[s_i:e_i] = y_sub
        prev_end_idx = e_i
    act_tr = pos_dt_tr[pos_dt_tr <= dwell_s]
    agg_eff_dt = p25_act_dt if (q_step < 0.35 and p25_act_dt <= 2.4 * dt_med) else (float(np.median(act_tr)) if len(act_tr) > 0 else p25_act_dt)
    return y_out, agg_eff_dt, q_step
def _reconstruct_sparse_staircase_col(t_vec, col, dt_med):
    y_rec, eff_dt, _ = _reconstruct_staircase_col_with_quantum(t_vec, col, dt_med)
    return y_rec, max(0.0, eff_dt)
def _smooth_segment_derivatives_continuous(t_seg, q_seg, order=1, window_s=0.075, grid=None):
    n = len(t_seg)
    if n < 3:
        return np.zeros_like(q_seg)
    is_1d = (q_seg.ndim == 1)
    q2 = q_seg[:, None] if is_1d else q_seg
    if grid is None:
        grid = _prepare_time_diff_grid(t_seg)
    t_vec = grid[0]
    dt_arr = np.diff(t_vec)
    pos_dt = dt_arr[dt_arr > 1e-6]
    dt_med = max(1e-4, float(np.median(pos_dt)) if len(pos_dt) > 0 else 0.01)
    cols = q2.shape[1]
    out = np.zeros_like(q2, dtype=np.float64)
    max_hw3 = max(1, (n - 1) // 3)
    max_hw2 = max(1, (n - 1) // 2)
    for c in range(cols):
        y_rec, eff_dt, q_step = _reconstruct_staircase_col_with_quantum(t_vec, q2[:, c], dt_med)
        if eff_dt < 0.0:
            continue
        if eff_dt == 0.0 or (eff_dt <= 2.4 * dt_med and q_step <= 0.30):
            hw_pos = min(max(3, int(round(0.052 / dt_med))), max_hw3)
            y_sm = _convolve_1d_padded(y_rec, t_vec, dt_med, _get_tricube_sg_kernel(hw_pos, 2)) if eff_dt == 0.0 else y_rec
            vc = _apply_time_diff_grid(y_sm, grid)
            hw_d1 = min(max(2, int(round(0.032 / dt_med))), max_hw3)
            if hw_d1 >= 2 and n > 2 * hw_d1 + 1:
                vc = _convolve_1d_padded(vc, t_vec, dt_med, _get_tricube_sg_kernel(hw_d1, 2), const_extrap=True)
            if int(order) <= 1:
                out[:, c] = vc
            else:
                ac = _apply_time_diff_grid(vc, grid)
                hw_d2 = min(max(2, int(round(0.038 / dt_med))), max_hw3)
                if hw_d2 >= 2 and n > 2 * hw_d2 + 1:
                    ac = _convolve_1d_padded(ac, t_vec, dt_med, _get_tricube_sg_kernel(hw_d2, 2), const_extrap=True)
                out[:, c] = ac
        elif q_step >= 0.35:
            win_c = min(0.18, max(0.095, 1.05 * eff_dt))
            hw_s = min(max(2, int(round(0.5 * win_c / dt_med))), max_hw3)
            ker_s = _get_tricube_sg_kernel(hw_s, 2)
            y_sm = _convolve_1d_padded(y_rec, t_vec, dt_med, ker_s)
            vc = _apply_time_diff_grid(y_sm, grid)
            vc = _convolve_1d_padded(vc, t_vec, dt_med, ker_s, const_extrap=True)
            if int(order) <= 1:
                out[:, c] = vc
            else:
                ac = _apply_time_diff_grid(vc, grid)
                ac = _convolve_1d_padded(ac, t_vec, dt_med, ker_s, const_extrap=True)
                out[:, c] = ac
        else:
            win_c = min(0.22, max(0.075, float(window_s), 1.35 * eff_dt))
            hw_g = min(max(2, int(round(0.5 * win_c / dt_med))), max_hw2)
            ker_g = _get_gauss_deriv_kernel(hw_g, 0.45)
            y_sm = _convolve_1d_padded(y_rec, t_vec, dt_med, ker_g)
            vc = _apply_time_diff_grid(y_sm, grid)
            vc = _convolve_1d_padded(vc, t_vec, dt_med, ker_g, const_extrap=True)
            if int(order) <= 1:
                out[:, c] = vc
            else:
                ac = _apply_time_diff_grid(vc, grid)
                ac = _convolve_1d_padded(ac, t_vec, dt_med, ker_g, const_extrap=True)
                out[:, c] = ac
    return out[:, 0] if is_1d else out
def smooth_quantized_derivatives(t_arr, q_arr, v_arr=None, a_arr=None, *, order=1, window_s=0.075, grid=None, max_gap_s=0.045):
    return_pair = False
    if isinstance(v_arr, (int, float)) and a_arr is None and order == 1:
        order = int(v_arr)
        v_arr = None
    elif v_arr is not None or a_arr is not None:
        return_pair = True
    t = np.asarray(t_arr, dtype=np.float64).ravel()
    q = np.asarray(q_arr, dtype=np.float64)
    n = len(t)
    if n < 3:
        z = np.zeros_like(q)
        return (z, z.copy()) if return_pair else z
    is_1d = (q.ndim == 1)
    q2 = q[:, None] if is_1d else q
    dt_all = np.diff(t)
    pos_dt = dt_all[dt_all > 1e-6]
    med_dt = float(np.median(pos_dt)) if len(pos_dt) > 0 else 0.01
    eff_window_s = max(float(window_s), 3.5 * med_dt)
    base_gap = float(max_gap_s) if (max_gap_s is not None and float(max_gap_s) > 0.0) else 0.045
    eff_gap = max(base_gap, 2.5 * med_dt)
    gap_splits = np.flatnonzero(dt_all > eff_gap) + 1
    if return_pair:
        v_out = np.zeros_like(q2) if v_arr is None else np.array(v_arr, dtype=np.float64, copy=True).reshape(q2.shape)
        a_out = np.zeros_like(q2) if a_arr is None else np.array(a_arr, dtype=np.float64, copy=True).reshape(q2.shape)
        for seg in np.split(np.arange(n), gap_splits):
            if len(seg) < 3:
                continue
            t_s = t[seg]
            q_s = q2[seg]
            g_s = grid if (len(gap_splits) == 0 and grid is not None) else _prepare_time_diff_grid(t_s)
            v_out[seg] = _smooth_segment_derivatives_continuous(t_s, q_s, order=1, window_s=eff_window_s, grid=g_s)
            a_out[seg] = _smooth_segment_derivatives_continuous(t_s, q_s, order=2, window_s=eff_window_s, grid=g_s)
        if is_1d:
            return v_out[:, 0], a_out[:, 0]
        return v_out, a_out
    out = np.zeros_like(q2)
    for seg in np.split(np.arange(n), gap_splits):
        if len(seg) < 3:
            if len(seg) == 2:
                dt_2 = max(1e-6, float(t[seg[1]] - t[seg[0]]))
                if int(order) == 1:
                    slope = (q2[seg[1]] - q2[seg[0]]) / dt_2
                    out[seg[0]] = slope
                    out[seg[1]] = slope
            continue
        t_s = t[seg]
        q_s = q2[seg]
        g_s = grid if (len(gap_splits) == 0 and grid is not None) else _prepare_time_diff_grid(t_s)
        out[seg] = _smooth_segment_derivatives_continuous(t_s, q_s, order=order, window_s=eff_window_s, grid=g_s)
    return out[:, 0] if is_1d else out
def _smooth_quantized_derivative(q_arr, t_arr, order=1, window_s=0.075, grid=None, max_gap_s=0.045):
    return smooth_quantized_derivatives(t_arr, q_arr, order=order, window_s=window_s, grid=grid, max_gap_s=max_gap_s)
def _rpy_rates_to_so3_omega_deg_s(rpy_deg, drpy_deg_s):
    """Chuyen (dRoll/dt, dPitch/dt, dYaw/dt) (do/s) theo quy uoc ZYX sang vector van toc goc SO(3) (do/s)."""
    rpy = np.asarray(rpy_deg, dtype=np.float64)
    drpy = np.asarray(drpy_deg_s, dtype=np.float64)
    phi = np.radians(rpy[:, 0])
    theta = np.radians(rpy[:, 1])
    c_phi, s_phi = np.cos(phi), np.sin(phi)
    c_theta, s_theta = np.cos(theta), np.sin(theta)
    dphi, dtheta, dpsi = drpy[:, 0], drpy[:, 1], drpy[:, 2]
    wx = dphi - dpsi * s_theta
    wy = dtheta * c_phi + dpsi * s_phi * c_theta
    wz = -dtheta * s_phi + dpsi * c_phi * c_theta
    return np.column_stack((wx, wy, wz))
def _regularize_rpy_rates_near_gimbal_lock(rpy_deg, drpy_deg_s, grid=None, use_smooth=False, window_s=0.075):
    """On SO(3), regularize Euler ZYX rate amplification (1/cos(pitch)) when |cos(pitch)| < 0.05."""
    rpy = np.asarray(rpy_deg, dtype=np.float64)
    drpy = np.asarray(drpy_deg_s, dtype=np.float64)
    n = len(rpy)
    if n < 3 or grid is None:
        return drpy, None, False
    theta = np.radians(rpy[:, 1])
    cos_th = np.cos(theta)
    abs_cos = np.abs(cos_th)
    sing_mask = abs_cos < 0.05
    if not np.any(sing_mask):
        return drpy, None, False
    phi = np.radians(rpy[:, 0])
    psi = np.radians(rpy[:, 2])
    c_phi, s_phi = np.cos(phi), np.sin(phi)
    c_psi, s_psi = np.cos(psi), np.sin(psi)
    s_th = np.sin(theta)
    R_arr = np.empty((n, 3, 3), dtype=np.float64)
    R_arr[:, 0, 0] = c_psi * cos_th
    R_arr[:, 0, 1] = c_psi * s_th * s_phi - s_psi * c_phi
    R_arr[:, 0, 2] = c_psi * s_th * c_phi + s_psi * s_phi
    R_arr[:, 1, 0] = s_psi * cos_th
    R_arr[:, 1, 1] = s_psi * s_th * s_phi + c_psi * c_phi
    R_arr[:, 1, 2] = s_psi * s_th * c_phi - c_psi * s_phi
    R_arr[:, 2, 0] = -s_th
    R_arr[:, 2, 1] = cos_th * s_phi
    R_arr[:, 2, 2] = cos_th * c_phi
    R_flat = R_arr.reshape((n, 9))
    t_seg = grid[0] if isinstance(grid, tuple) else np.arange(n, dtype=np.float64) * 0.01
    if use_smooth:
        dR_flat = _smooth_segment_derivatives_continuous(t_seg, R_flat, order=1, window_s=window_s, grid=grid)
    else:
        dR_flat = _apply_time_diff_grid(R_flat, grid)
    dR = dR_flat.reshape((n, 3, 3))
    omega_rad_body = np.einsum("nji,njk->nik", R_arr, dR)
    wx = np.degrees(0.5 * (omega_rad_body[:, 2, 1] - omega_rad_body[:, 1, 2]))
    wy = np.degrees(0.5 * (omega_rad_body[:, 0, 2] - omega_rad_body[:, 2, 0]))
    wz = np.degrees(0.5 * (omega_rad_body[:, 1, 0] - omega_rad_body[:, 0, 1]))
    omega_body = np.column_stack((wx, wy, wz))
    lam = 0.05
    dtheta_so3 = c_phi * wy - s_phi * wz
    s_perp = s_phi * wy + c_phi * wz
    dpsi_reg = s_perp * (cos_th / (cos_th * cos_th + lam * lam))
    dphi_reg = wx + s_th * dpsi_reg
    drpy_so3_reg = np.column_stack((dphi_reg, dtheta_so3, dpsi_reg))
    alpha_blend = np.clip((0.05 - abs_cos) / 0.03, 0.0, 1.0)[:, None]
    drpy_out = (1.0 - alpha_blend) * drpy + alpha_blend * drpy_so3_reg
    omega_world_Exact = np.einsum("nij,nj->ni", R_arr, omega_body)
    return drpy_out, omega_world_Exact, True
def quantities(times, angles, mode='Góc', *, model_verified=True, max_gap_s=None, include_path=False, smooth_quantized=None, quantized=None, window_s=0.075):
    if smooth_quantized is None and quantized is not None:
        smooth_quantized = bool(quantized)
    t = np.asarray(times, dtype=float)
    arr_in = np.asarray(angles, dtype=float)
    spatial = mode in ('XYZ', 'Vận tốc XYZ', 'Gia tốc XYZ')
    is_rpy = mode in ('RPY', 'Vận tốc RPY', 'Gia tốc RPY')
    if arr_in.ndim == 2 and arr_in.shape[1] in (3, 4) and (spatial or is_rpy):
        if arr_in.shape[1] == 4:
            result = np.full((len(arr_in), 4), np.nan)
            if model_verified:
                result[:] = arr_in
                if is_rpy:
                    result[:, :3] = _unwrap_rpy_deg_finite(result[:, :3])
        else:
            cols = 4 if include_path else 3
            result = np.full((len(arr_in), cols), np.nan)
            if model_verified:
                result[:, :3] = _unwrap_rpy_deg_finite(arr_in) if is_rpy else arr_in
                if include_path and len(arr_in) > 0:
                    result[:, 3] = _compute_segmented_arc_length(result[:, :3])
        q = result
    else:
        q = arr_in.reshape((-1, 6))
        if spatial or is_rpy:
            cols = 4 if include_path else 3
            result = np.full((len(q), cols), np.nan)
            if not model_verified:
                return result
            if is_rpy:
                result[:, :3] = _unwrap_rpy_deg_finite(extract_tcp_rpy_deg_from_joints(q, unwrap=True))
            else:
                valid_rows = np.all(np.isfinite(q), axis=1)
                if np.any(valid_rows):
                    result[valid_rows, :3] = fk_tcp_batch(np.radians(q[valid_rows]))
            if include_path and len(q) > 0:
                result[:, 3] = _compute_segmented_arc_length(result[:, :3])
            q = result
    order = {'Góc': 0, 'Vận tốc': 1, 'Vận tốc góc': 1,
             'Gia tốc': 2, 'Gia tốc góc': 2,
             'XYZ': 0, 'Vận tốc XYZ': 1, 'Gia tốc XYZ': 2,
             'RPY': 0, 'Vận tốc RPY': 1, 'Gia tốc RPY': 2}[mode]
    if order and (len(t) < 3 or np.any(np.diff(t) < 0)):
        return np.full(q.shape, np.nan)
    if order:
        if np.any(np.diff(t) <= 1e-9):
            t_u, q_u, inv_q = _coalesce_duplicate_time_samples(t, q)
            if len(t_u) < 3:
                return np.full(q.shape, np.nan)
            res_u = quantities(
                t_u,
                q_u,
                mode=mode,
                model_verified=True,
                max_gap_s=max_gap_s,
                include_path=(q_u.ndim == 2 and q_u.shape[1] == 4),
                smooth_quantized=smooth_quantized,
                window_s=window_s,
            )
            return res_u[inv_q] if inv_q is not None else res_u
        result = np.full(q.shape, np.nan)
        valid = np.isfinite(q).all(axis=1)
        dt_all = np.diff(t)
        pos_dt = dt_all[dt_all > 1e-9]
        med_dt = float(np.median(pos_dt)) if len(pos_dt) > 0 else 0.01
        eff_gap = max(float(max_gap_s), 2.5 * med_dt) if (max_gap_s is not None and float(max_gap_s) > 0.0) else max(0.045, 2.5 * med_dt)
        eff_win_s = max(float(window_s), 3.5 * med_dt)
        gaps = np.flatnonzero(dt_all > eff_gap) + 1
        auto_stair = _is_quantized_staircase(q[valid], t[valid]) if (smooth_quantized is None and np.count_nonzero(valid) >= 7) else False
        for block in np.split(np.arange(len(t)), gaps):
            for segment in np.split(block, np.flatnonzero(~valid[block]) + 1):
                segment = segment[valid[segment]]
                if len(segment) < 3:
                    continue
                values = q[segment]
                t_seg = t[segment]
                grid_seg = _prepare_time_diff_grid(t_seg, min_dt=1e-9)
                use_smooth = bool(smooth_quantized) if smooth_quantized is not None else (auto_stair or _is_quantized_staircase(values, t_seg))
                if is_rpy:
                    rpy_seg = values[:, :3] if values.shape[1] == 4 else values
                    if use_smooth:
                        drpy_seg = _smooth_segment_derivatives_continuous(t_seg, rpy_seg, order=1, window_s=eff_win_s, grid=grid_seg)
                    else:
                        drpy_seg = _apply_time_diff_grid(rpy_seg, grid_seg)
                    drpy_seg, omega_exact, had_gl = _regularize_rpy_rates_near_gimbal_lock(
                        rpy_seg, drpy_seg, grid=grid_seg, use_smooth=use_smooth, window_s=eff_win_s
                    )
                    omega_seg = omega_exact if had_gl else _rpy_rates_to_so3_omega_deg_s(rpy_seg, drpy_seg)
                    if order == 1:
                        if include_path and values.shape[1] == 4:
                            vals_out = np.empty((len(segment), 4), dtype=np.float64)
                            vals_out[:, :3] = drpy_seg
                            vals_out[:, 3] = np.sqrt(omega_seg[:, 0] ** 2 + omega_seg[:, 1] ** 2 + omega_seg[:, 2] ** 2)
                        else:
                            vals_out = drpy_seg
                    else:
                        if use_smooth and not had_gl:
                            ddrpy_seg = _smooth_segment_derivatives_continuous(t_seg, rpy_seg, order=2, window_s=eff_win_s, grid=grid_seg)
                            alpha_seg = _smooth_segment_derivatives_continuous(t_seg, omega_seg, order=1, window_s=eff_win_s, grid=grid_seg)
                        else:
                            ddrpy_seg = _apply_time_diff_grid(drpy_seg, grid_seg)
                            alpha_seg = _apply_time_diff_grid(omega_seg, grid_seg)
                        if include_path and values.shape[1] == 4:
                            vals_out = np.empty((len(segment), 4), dtype=np.float64)
                            vals_out[:, :3] = ddrpy_seg
                            vals_out[:, 3] = np.sqrt(alpha_seg[:, 0] ** 2 + alpha_seg[:, 1] ** 2 + alpha_seg[:, 2] ** 2)
                        else:
                            vals_out = ddrpy_seg
                    result[segment] = vals_out
                else:
                    diff_in = values[:, :3] if (spatial and values.shape[1] == 4) else values
                    if use_smooth:
                        diff_out = _smooth_segment_derivatives_continuous(t_seg, diff_in, order=order, window_s=eff_win_s, grid=grid_seg)
                    else:
                        diff_out = diff_in
                        for _ in range(order):
                            diff_out = _apply_time_diff_grid(diff_out, grid_seg)
                    if spatial and values.shape[1] == 4:
                        vals_out = np.empty((len(segment), 4), dtype=np.float64)
                        vals_out[:, :3] = diff_out
                        vals_out[:, 3] = np.linalg.norm(diff_out, axis=1)
                        result[segment] = vals_out
                    else:
                        result[segment] = diff_out
        q = result
    return q
def planned_kinematics(points_or_q, dt_or_t=None, *, model_verified=True):
    arr = np.asarray(points_or_q, dtype=np.float64)
    if arr.ndim == 2 and arr.shape[1] >= 7 and dt_or_t is None:
        t_raw = np.ascontiguousarray(arr[:, 0], dtype=np.float64)
        q_deg = np.ascontiguousarray(arr[:, 1:7], dtype=np.float64)
    else:
        q_deg = np.ascontiguousarray(arr.reshape((-1, 6)), dtype=np.float64)
        n_pts = len(q_deg)
        if dt_or_t is None:
            t_raw = np.arange(n_pts, dtype=np.float64) * 0.02
        else:
            dt_arr = np.asarray(dt_or_t, dtype=np.float64).ravel()
            if dt_arr.size == 1:
                step_s = float(dt_arr[0])
                if step_s > 100.0:
                    step_s *= 1e-6
                t_raw = np.arange(n_pts, dtype=np.float64) * max(step_s, 1e-6)
            elif dt_arr.size == n_pts:
                if dt_arr[0] == 0.0 and np.all(np.diff(dt_arr) > 0.0):
                    t_raw = dt_arr
                else:
                    scale = 1e-6 if float(np.median(dt_arr)) > 100.0 else 1.0
                    t_raw = np.empty(n_pts, dtype=np.float64)
                    t_raw[0] = 0.0
                    np.cumsum(np.maximum(dt_arr[:-1] * scale, 1e-6), out=t_raw[1:])
            elif dt_arr.size == max(0, n_pts - 1):
                scale = 1e-6 if (dt_arr.size > 0 and float(np.median(dt_arr)) > 100.0) else 1.0
                t_raw = np.empty(n_pts, dtype=np.float64)
                t_raw[0] = 0.0
                if dt_arr.size > 0:
                    np.cumsum(np.maximum(dt_arr * scale, 1e-6), out=t_raw[1:])
            else:
                t_raw = np.linspace(0.0, max(1e-3, float(n_pts - 1) * 0.02), n_pts, dtype=np.float64)
    n = len(q_deg)
    if n == 0:
        z6 = np.empty((0, 6), dtype=np.float64)
        z3 = np.empty((0, 3), dtype=np.float64)
        z1 = np.empty(0, dtype=np.float64)
        return {
            "t": z1,
            "dt_s": z1,
            "q_deg": z6,
            "dq_deg_s": z6,
            "ddq_deg_s2": z6,
            "xyz_mm": z3,
            "rpy_deg": z3,
            "drpy_deg_s": z3,
            "ddrpy_deg_s2": z3,
            "v_tcp_mm_s": z3,
            "a_tcp_mm_s2": z3,
            "v_tcp_norm_mm_s": z1,
            "a_tcp_norm_mm_s2": z1,
            "vt_mm_s": z1,
            "at_mm_s2": z1,
            "tcp_speed_mm_s": z1,
            "tcp_accel_mm_s2": z1,
            "s_arc_mm": z1,
        }
    t_u, q_u, inv_pk = _coalesce_duplicate_time_samples(t_raw, q_deg)
    grid = _prepare_time_diff_grid(t_u)
    t_safe_u = grid[0]
    t_safe = _sanitize_monotonic_time(t_raw) if inv_pk is not None else t_safe_u
    dt_s = np.diff(t_safe, prepend=t_safe[0])
    if n > 1:
        dt_s[0] = dt_s[1]
    dq_u = _apply_time_diff_grid(q_u, grid)
    ddq_u = _apply_time_diff_grid(dq_u, grid)
    dq_deg_s = dq_u[inv_pk] if inv_pk is not None else dq_u
    ddq_deg_s2 = ddq_u[inv_pk] if inv_pk is not None else ddq_u
    if model_verified:
        T_full = fk_batch(np.radians(q_deg), return_full=True)
        xyz_mm = np.ascontiguousarray(T_full[:, :3, 3], dtype=np.float64)
        rpy_deg = _R_batch_to_unwrapped_rpy_deg(T_full[:, :3, :3])
        if inv_pk is None:
            xyz_u = xyz_mm
            rpy_u = rpy_deg
        else:
            T_u = fk_batch(np.radians(q_u), return_full=True)
            xyz_u = np.ascontiguousarray(T_u[:, :3, 3], dtype=np.float64)
            rpy_u = _R_batch_to_unwrapped_rpy_deg(T_u[:, :3, :3])
    else:
        xyz_mm = np.zeros((n, 3), dtype=np.float64)
        rpy_deg = np.zeros((n, 3), dtype=np.float64)
        xyz_u = np.zeros((len(t_u), 3), dtype=np.float64)
        rpy_u = np.zeros((len(t_u), 3), dtype=np.float64)
    drpy_u = _apply_time_diff_grid(rpy_u, grid)
    drpy_u, _, _ = _regularize_rpy_rates_near_gimbal_lock(rpy_u, drpy_u, grid=grid, use_smooth=False)
    ddrpy_u = _apply_time_diff_grid(drpy_u, grid)
    drpy_deg_s = drpy_u[inv_pk] if inv_pk is not None else drpy_u
    ddrpy_deg_s2 = ddrpy_u[inv_pk] if inv_pk is not None else ddrpy_u
    v_tcp_u = _apply_time_diff_grid(xyz_u, grid)
    a_tcp_u = _apply_time_diff_grid(v_tcp_u, grid)
    v_norm_u = np.sqrt(np.einsum("ij,ij->i", v_tcp_u, v_tcp_u))
    at_u = _apply_time_diff_grid(v_norm_u, grid)
    v_tcp_mm_s = v_tcp_u[inv_pk] if inv_pk is not None else v_tcp_u
    a_tcp_mm_s2 = a_tcp_u[inv_pk] if inv_pk is not None else a_tcp_u
    v_tcp_norm = np.sqrt(np.einsum("ij,ij->i", v_tcp_mm_s, v_tcp_mm_s))
    a_tcp_norm = np.sqrt(np.einsum("ij,ij->i", a_tcp_mm_s2, a_tcp_mm_s2))
    at_mm_s2 = at_u[inv_pk] if inv_pk is not None else at_u
    s_arc = np.empty(n, dtype=np.float64)
    s_arc[0] = 0.0
    if n > 1:
        dp = np.diff(xyz_mm, axis=0)
        np.cumsum(np.sqrt(np.einsum("ij,ij->i", dp, dp)), out=s_arc[1:])
    return {
        "t": t_safe,
        "dt_s": dt_s,
        "q_deg": q_deg,
        "dq_deg_s": dq_deg_s,
        "ddq_deg_s2": ddq_deg_s2,
        "xyz_mm": xyz_mm,
        "rpy_deg": rpy_deg,
        "drpy_deg_s": drpy_deg_s,
        "ddrpy_deg_s2": ddrpy_deg_s2,
        "v_tcp_mm_s": v_tcp_mm_s,
        "a_tcp_mm_s2": a_tcp_mm_s2,
        "v_tcp_norm_mm_s": v_tcp_norm,
        "a_tcp_norm_mm_s2": a_tcp_norm,
        "vt_mm_s": v_tcp_norm,
        "at_mm_s2": at_mm_s2,
        "tcp_speed_mm_s": v_tcp_norm,
        "tcp_accel_mm_s2": a_tcp_norm,
        "s_arc_mm": s_arc,
    }
def _fast_all_finite(arr):
    if arr.size == 0:
        return True
    s = float(np.sum(arr))
    if math.isfinite(s):
        return True
    return bool(np.all(np.isfinite(arr)))
def _coalesce_duplicate_time_samples(t_arr, y_arr=None, min_dt=1e-9):
    t = t_arr if (isinstance(t_arr, np.ndarray) and t_arr.dtype == np.float64 and t_arr.ndim == 1) else np.asarray(t_arr, dtype=np.float64).ravel()
    n = len(t)
    if n < 2 or not _fast_all_finite(t):
        return t, y_arr, None
    dt = np.diff(t)
    if float(np.min(dt)) > min_dt:
        return t, y_arr, None
    run_max = np.maximum.accumulate(t)
    keep = np.empty(n, dtype=bool)
    keep[0] = True
    keep[1:] = t[1:] > (run_max[:-1] + min_dt)
    if int(np.sum(keep)) < 2:
        return t, y_arr, None
    inv_idx = np.cumsum(keep) - 1
    t_u = t[keep]
    y_u = y_arr[keep] if (y_arr is not None and len(y_arr) == n) else y_arr
    return t_u, y_u, inv_idx
def _sanitize_monotonic_time(times, min_dt=1e-4):
    if isinstance(times, np.ndarray) and times.dtype == np.float64 and times.ndim == 1:
        t = times
    else:
        t = np.asarray(times, dtype=np.float64).ravel()
    n = len(t)
    floor_dt = float(min_dt) if min_dt > 0.0 else 1e-4
    if n < 2:
        return t if _fast_all_finite(t) else np.zeros(n, dtype=np.float64)
    if math.isfinite(float(t[0])) and math.isfinite(float(t[-1])):
        dt = np.diff(t)
        if float(np.min(dt)) > 1e-9:
            return t
        if _fast_all_finite(t):
            t0 = float(t[0])
        else:
            t_clean = np.where(np.isfinite(t), t, 0.0)
            dt = np.diff(t_clean)
            t0 = float(t_clean[0])
    else:
        t_clean = np.where(np.isfinite(t), t, 0.0)
        dt = np.diff(t_clean)
        t0 = float(t_clean[0])
    pos_dt = dt[dt > floor_dt]
    fill_dt = float(np.median(pos_dt)) if len(pos_dt) > 0 else floor_dt
    dt_safe = np.where(dt > floor_dt, dt, fill_dt)
    t_out = np.empty(n, dtype=np.float64)
    t_out[0] = t0
    np.cumsum(dt_safe, out=t_out[1:])
    t_out[1:] += t_out[0]
    return t_out
def _prepare_time_diff_grid(t_raw, min_dt=1e-4):
    if isinstance(t_raw, np.ndarray) and t_raw.dtype == np.float64 and t_raw.ndim == 1:
        r = t_raw
    else:
        r = np.asarray(t_raw, dtype=np.float64).ravel()
    n = len(r)
    floor_dt = float(min_dt) if min_dt > 0.0 else 1e-4
    if n < 2:
        ts = r if _fast_all_finite(r) else np.zeros(n, dtype=np.float64)
        return ts, True, 1.0, None, False, False
    sanitized = False
    if math.isfinite(float(r[0])) and math.isfinite(float(r[-1])):
        dt = np.diff(r)
        dt_min = float(np.min(dt))
        if dt_min > 1e-9:
            ts = r
            dt_max = float(np.max(dt))
            if (dt_max - dt_min) <= 1e-9 * max(dt_max, 1.0):
                inv_dt = 1.0 / (0.5 * (dt_min + dt_max))
                return ts, True, inv_dt, None, False, False
        else:
            sanitized = True
    else:
        sanitized = True
    if sanitized:
        t_clean = r if _fast_all_finite(r) else np.where(np.isfinite(r), r, 0.0)
        dt_raw = np.diff(t_clean)
        pos_dt = dt_raw[dt_raw > floor_dt]
        fill_dt = float(np.median(pos_dt)) if len(pos_dt) > 0 else floor_dt
        dt = np.where(dt_raw > floor_dt, dt_raw, fill_dt)
        ts = np.empty(n, dtype=np.float64)
        ts[0] = float(t_clean[0])
        np.cumsum(dt, out=ts[1:])
        ts[1:] += ts[0]
        fix_head = (n >= 3) and not (math.isfinite(float(r[1] - r[0])) and float(r[1] - r[0]) > 0.0)
        fix_tail = (n >= 3) and not (math.isfinite(float(r[-1] - r[-2])) and float(r[-1] - r[-2]) > 0.0)
        dt_min = float(np.min(dt))
        dt_max = float(np.max(dt))
        if (dt_max - dt_min) <= 1e-9 * max(dt_max, 1.0):
            inv_dt = 1.0 / (0.5 * (dt_min + dt_max))
            return ts, True, inv_dt, None, fix_head, fix_tail
    else:
        fix_head = False
        fix_tail = False
    if n > 2:
        hs = dt[:-1]
        hd = dt[1:]
        denom = hs * hd * (hs + hd)
        hd2 = hd * hd
        hs2 = hs * hs
        w_prev = -hd2 / denom
        w_curr = (hd2 - hs2) / denom
        w_next = hs2 / denom
        weights = (w_prev, w_curr, w_next)
    else:
        weights = None
    return ts, False, (1.0 / float(dt[0]), 1.0 / float(dt[-1])), weights, fix_head, fix_tail
def _apply_time_diff_grid(arr, grid, out=None, scratch=None):
    ts, is_uniform, edge_inv, weights, fix_head, fix_tail = grid
    n = len(arr)
    res = np.empty_like(arr) if out is None else out
    if n < 2:
        res.fill(0.0)
        return res
    if is_uniform:
        inv_dt = edge_inv
        inv_2dt = 0.5 * inv_dt
        if n > 2:
            np.subtract(arr[2:], arr[:-2], out=res[1:-1])
            res[1:-1] *= inv_2dt
            res[0] = (-3.0 * arr[0] + 4.0 * arr[1] - arr[2]) * inv_2dt
            res[-1] = (arr[-3] - 4.0 * arr[-2] + 3.0 * arr[-1]) * inv_2dt
        else:
            res[0] = (arr[1] - arr[0]) * inv_dt
            res[-1] = (arr[-1] - arr[-2]) * inv_dt
    else:
        inv_0, inv_end = edge_inv
        if n > 2:
            w_prev, w_curr, w_next = weights
            if arr.ndim == 1:
                tmp = np.empty(n - 2, dtype=np.float64) if (scratch is None or scratch.shape != (n - 2,)) else scratch
                np.multiply(arr[:-2], w_prev, out=res[1:-1])
                np.multiply(arr[1:-1], w_curr, out=tmp)
                res[1:-1] += tmp
                np.multiply(arr[2:], w_next, out=tmp)
                res[1:-1] += tmp
            else:
                wp = w_prev[:, None]
                wc = w_curr[:, None]
                wn = w_next[:, None]
                tmp = np.empty((n - 2, arr.shape[1]), dtype=np.float64) if (scratch is None or scratch.shape != (n - 2, arr.shape[1])) else scratch
                np.multiply(arr[:-2], wp, out=res[1:-1])
                np.multiply(arr[1:-1], wc, out=tmp)
                res[1:-1] += tmp
                np.multiply(arr[2:], wn, out=tmp)
                res[1:-1] += tmp
            t0, t1, t2 = float(ts[0]), float(ts[1]), float(ts[2])
            d01, d02, d12 = t0 - t1, t0 - t2, t1 - t2
            if abs(d01) > 1e-12 and abs(d02) > 1e-12 and abs(d12) > 1e-12:
                res[0] = (
                    arr[0] * ((2.0 * t0 - t1 - t2) / (d01 * d02))
                    + arr[1] * ((t0 - t2) / ((-d01) * d12))
                    + arr[2] * ((t0 - t1) / ((-d02) * (-d12)))
                )
            else:
                res[0] = (arr[1] - arr[0]) * inv_0
            tm2, tm1, tn = float(ts[-3]), float(ts[-2]), float(ts[-1])
            dn0, dn1, de01 = tn - tm2, tn - tm1, tm2 - tm1
            if abs(dn0) > 1e-12 and abs(dn1) > 1e-12 and abs(de01) > 1e-12:
                res[-1] = (
                    arr[-3] * ((tn - tm1) / (de01 * (-dn0)))
                    + arr[-2] * ((tn - tm2) / ((-de01) * (-dn1)))
                    + arr[-1] * ((2.0 * tn - tm2 - tm1) / (dn0 * dn1))
                )
            else:
                res[-1] = (arr[-1] - arr[-2]) * inv_end
        else:
            res[0] = (arr[1] - arr[0]) * inv_0
            res[-1] = (arr[-1] - arr[-2]) * inv_end
    if fix_head:
        res[0] = res[1]
    if fix_tail:
        res[-1] = res[-2]
    if not _fast_all_finite(res):
        res[~np.isfinite(res)] = 0.0
    return res
def _safe_time_gradient(values, t_raw, t_safe=None, min_dt=1e-4):
    arr = values if (isinstance(values, np.ndarray) and values.dtype == np.float64) else np.asarray(values, dtype=np.float64)
    if not _fast_all_finite(arr):
        return _compute_segmented_derivative(t_safe if t_safe is not None else t_raw, arr, order=1)
    n = len(arr)
    if n < 2:
        return np.zeros_like(arr)
    t_u, arr_u, inv_g = _coalesce_duplicate_time_samples(t_raw, arr)
    if inv_g is not None and len(t_u) >= 2:
        grid_u = _prepare_time_diff_grid(t_u, min_dt=min_dt)
        return _apply_time_diff_grid(arr_u, grid_u)[inv_g]
    if t_safe is not None and t_safe is t_raw:
        grid = _prepare_time_diff_grid(t_safe, min_dt=min_dt)
    elif t_safe is not None:
        grid_ts = _prepare_time_diff_grid(t_safe, min_dt=min_dt)
        r = t_raw if (isinstance(t_raw, np.ndarray) and t_raw.dtype == np.float64 and t_raw.ndim == 1) else np.asarray(t_raw, dtype=np.float64).ravel()
        fix_h = (n >= 3) and not (math.isfinite(float(r[1] - r[0])) and float(r[1] - r[0]) > 0.0)
        fix_t = (n >= 3) and not (math.isfinite(float(r[-1] - r[-2])) and float(r[-1] - r[-2]) > 0.0)
        grid = (grid_ts[0], grid_ts[1], grid_ts[2], grid_ts[3], fix_h, fix_t)
    else:
        grid = _prepare_time_diff_grid(t_raw, min_dt=min_dt)
    return _apply_time_diff_grid(arr, grid)
def _compute_segmented_derivative(t_arr, values, *, order=1, smooth_staircase=False, window_s=0.075, grid=None, max_gap_s=None):
    t = t_arr if (isinstance(t_arr, np.ndarray) and t_arr.dtype == np.float64 and t_arr.ndim == 1) else np.asarray(t_arr, dtype=np.float64).ravel()
    q = values if (isinstance(values, np.ndarray) and values.dtype == np.float64) else np.asarray(values, dtype=np.float64)
    n = len(t)
    if int(order) <= 0:
        return q
    if n < 3 or len(q) != n:
        return np.full_like(q, np.nan)
    is_1d = (q.ndim == 1)
    q2 = q[:, None] if is_1d else q
    if _fast_all_finite(q2) and _fast_all_finite(t):
        t_u, q2_u, inv_c = _coalesce_duplicate_time_samples(t, q2)
        if inv_c is not None and len(t_u) >= 3:
            g_u = _prepare_time_diff_grid(t_u)
            if smooth_staircase and _is_quantized_staircase(q2_u, g_u[0]):
                res_u = smooth_quantized_derivatives(g_u[0], q2_u, order=order, window_s=window_s, grid=g_u, max_gap_s=max_gap_s or 0.045)
            else:
                res_u = _apply_time_diff_grid(q2_u, g_u)
                if int(order) >= 2:
                    res_u = _apply_time_diff_grid(res_u, g_u)
            res = res_u[inv_c]
            return res[:, 0] if is_1d else res
        g = grid if grid is not None else _prepare_time_diff_grid(t)
        if smooth_staircase and _is_quantized_staircase(q2, g[0]):
            res = smooth_quantized_derivatives(g[0], q2, order=order, window_s=window_s, grid=g, max_gap_s=max_gap_s or 0.045)
            return res[:, 0] if is_1d else res
        res = _apply_time_diff_grid(q2, g)
        if int(order) >= 2:
            res = _apply_time_diff_grid(res, g)
        return res[:, 0] if is_1d else res
    result = np.full(q2.shape, np.nan, dtype=np.float64)
    valid_t = np.isfinite(t)
    valid_rows = valid_t & np.all(np.isfinite(q2), axis=1)
    if np.count_nonzero(valid_rows) >= 3:
        t_v = t[valid_t]
        dt_all = np.diff(t_v) if len(t_v) > 1 else np.empty(0, dtype=np.float64)
        pos_dt = dt_all[dt_all > 1e-9]
        med_dt = float(np.median(pos_dt)) if len(pos_dt) > 0 else 0.01
        eff_gap = max(float(max_gap_s), 2.5 * med_dt) if (max_gap_s is not None and float(max_gap_s) > 0.0) else max(0.045, 2.5 * med_dt)
        eff_win_s = max(float(window_s), 3.5 * med_dt)
        dt_full = np.diff(t)
        gaps = np.flatnonzero(~np.isfinite(dt_full) | (dt_full > eff_gap)) + 1
        auto_stair = _is_quantized_staircase(q2[valid_rows], t[valid_rows]) if (smooth_staircase and np.count_nonzero(valid_rows) >= 7) else False
        for block in np.split(np.arange(n), gaps):
            for segment in np.split(block, np.flatnonzero(~valid_rows[block]) + 1):
                segment = segment[valid_rows[segment]]
                if len(segment) < 3:
                    continue
                vals = q2[segment]
                t_seg = t[segment]
                grid_seg = _prepare_time_diff_grid(t_seg)
                use_sm = bool(smooth_staircase) and (auto_stair or _is_quantized_staircase(vals, t_seg))
                if use_sm:
                    vals = _smooth_segment_derivatives_continuous(t_seg, vals, order=order, window_s=eff_win_s, grid=grid_seg)
                else:
                    for _ in range(int(order)):
                        vals = _apply_time_diff_grid(vals, grid_seg)
                result[segment] = vals
    return result[:, 0] if is_1d else result
def _compute_segmented_arc_length(p_arr, out=None):
    p = p_arr if (isinstance(p_arr, np.ndarray) and p_arr.dtype == np.float64) else np.asarray(p_arr, dtype=np.float64)
    n = len(p)
    s_arc = np.empty(n, dtype=np.float64) if (out is None or out.shape != (n,)) else out
    if n == 0:
        return s_arc
    if _fast_all_finite(p):
        s_arc[0] = 0.0
        if n > 1:
            diff_p = np.diff(p, axis=0)
            seg_lens = np.sqrt(diff_p[:, 0] ** 2 + diff_p[:, 1] ** 2 + diff_p[:, 2] ** 2)
            np.cumsum(seg_lens, out=s_arc[1:])
        return s_arc
    s_arc.fill(np.nan)
    valid_idx = np.flatnonzero(np.all(np.isfinite(p), axis=1))
    if len(valid_idx) == 1:
        s_arc[valid_idx[0]] = 0.0
    elif len(valid_idx) > 1:
        diff_p = np.diff(p[valid_idx], axis=0)
        seg_lens = np.sqrt(diff_p[:, 0] ** 2 + diff_p[:, 1] ** 2 + diff_p[:, 2] ** 2)
        s_arc[valid_idx[0]] = 0.0
        s_arc[valid_idx[1:]] = np.cumsum(seg_lens)
    return s_arc
def cartesian_quantities(times, poses, *args, mode='XYZ', model_verified=True, max_gap_s=None, include_path=False, **kwargs):
    if args and isinstance(args[0], str):
        mode = args[0]
    if args and not isinstance(args[0], str):
        xyz_calc = poses
        xyz_stm = args[0]
        xyz_enc = args[1] if len(args) > 1 else None
        is_rpy_multi = mode in ('RPY', 'Vận tốc RPY', 'Gia tốc RPY')
        t = times if (isinstance(times, np.ndarray) and times.dtype == np.float64 and times.ndim == 1) else np.asarray(times, dtype=np.float64).ravel()
        n_t = len(t)
        if n_t > 1:
            t_u_c, _, inv_cq = _coalesce_duplicate_time_samples(t)
            t_safe = _sanitize_monotonic_time(t_u_c)
            grid_ts = _prepare_time_diff_grid(t_safe)
            fix_h = (len(t_u_c) >= 3) and not (math.isfinite(float(t_u_c[1] - t_u_c[0])) and float(t_u_c[1] - t_u_c[0]) > 0.0)
            fix_t = (len(t_u_c) >= 3) and not (math.isfinite(float(t_u_c[-1] - t_u_c[-2])) and float(t_u_c[-1] - t_u_c[-2]) > 0.0)
            grid = (grid_ts[0], grid_ts[1], grid_ts[2], grid_ts[3], fix_h, fix_t)
        else:
            inv_cq = None
            t_safe = t
            grid = None
        def calc_derivatives(p_in, smooth_stair=False):
            if p_in is None:
                return None, None, None
            p = p_in if (isinstance(p_in, np.ndarray) and p_in.dtype == np.float64) else np.asarray(p_in, dtype=np.float64)
            if is_rpy_multi:
                p = _unwrap_rpy_deg_finite(p)
            if grid is not None and len(p) == n_t:
                p_work = p if inv_cq is None else p[np.concatenate(([True], np.diff(np.maximum.accumulate(t)) > 1e-9))]
                if _fast_all_finite(p_work):
                    if smooth_stair and _is_quantized_staircase(p_work, t_safe):
                        v = smooth_quantized_derivatives(t_safe, p_work, order=1, window_s=0.075, grid=grid)
                        a = smooth_quantized_derivatives(t_safe, p_work, order=2, window_s=0.075, grid=grid)
                    else:
                        v = _apply_time_diff_grid(p_work, grid)
                        a = _apply_time_diff_grid(v, grid)
                else:
                    v = _compute_segmented_derivative(t_safe, p_work, order=1, smooth_staircase=smooth_stair, grid=grid, max_gap_s=max_gap_s)
                    a = _compute_segmented_derivative(t_safe, p_work, order=2, smooth_staircase=smooth_stair, grid=grid, max_gap_s=max_gap_s)
                if inv_cq is not None:
                    v = v[inv_cq]
                    a = a[inv_cq]
            else:
                v = np.zeros_like(p)
                a = np.zeros_like(p)
            return p, v, a
        p_c, v_c, a_c = calc_derivatives(xyz_calc, smooth_stair=False)
        p_s, v_s, a_s = calc_derivatives(xyz_stm, smooth_stair=True)
        p_e, v_e, a_e = calc_derivatives(xyz_enc, smooth_stair=True)
        return {
            "vi_tri": {"calc": p_c, "stm": p_s, "enc": p_e},
            "van_toc": {"calc": v_c, "stm": v_s, "enc": v_e},
            "gia_toc": {"calc": a_c, "stm": a_s, "enc": a_e},
        }
    return quantities(times, poses, mode, model_verified=model_verified, max_gap_s=max_gap_s, include_path=include_path, **kwargs)
def break_gaps(times, values, max_gap_s=.015, *, adaptive=None):
    if times is None:
        return None, values
    t = np.asarray(times, dtype=float).reshape(-1)
    if values is None:
        return t, None
    v_arr = np.asarray(values, dtype=float)
    if v_arr.ndim == 0:
        return t, None
    if len(t) < 2 or len(v_arr) != len(t):
        return t, v_arr
    dt_all = np.diff(t)
    pos_dt = dt_all[np.isfinite(dt_all) & (dt_all > 1e-9)]
    if max_gap_s is None:
        eff_gap = max(0.015, 2.5 * float(np.median(pos_dt))) if len(pos_dt) >= 2 else 0.015
    else:
        base_gap = float(max_gap_s)
        if adaptive is True:
            eff_gap = max(base_gap, 2.5 * float(np.median(pos_dt))) if len(pos_dt) >= 2 else base_gap
        elif adaptive is None and abs(base_gap - 0.015) <= 1e-9 and len(pos_dt) >= 4:
            med_dt = float(np.median(pos_dt))
            if 0.012 < med_dt <= 0.065 and float(np.mean(pos_dt >= 0.8 * med_dt)) >= 0.70:
                eff_gap = max(base_gap, 2.5 * med_dt)
            else:
                eff_gap = base_gap
        else:
            eff_gap = base_gap
    gaps = np.flatnonzero(dt_all > eff_gap) + 1
    if len(gaps) == 0:
        return t, v_arr
    return np.insert(t, gaps, np.nan), np.insert(v_arr, gaps, np.nan, axis=0)
def _decimate_minmax_budget(t, y, target_pts):
    n = len(t)
    target_pts = max(4, int(target_pts))
    if n <= target_pts or n <= 4:
        return t, y
    is_1d = (y.ndim == 1)
    y_2d = y[:, None] if is_1d else y
    cols = y_2d.shape[1]
    all_fin = _fast_all_finite(y_2d) and _fast_all_finite(t)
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
    cut_min = y_min_work[:usable].reshape(nb, bin_sz, cols)
    cut_max = y_max_work[:usable].reshape(nb, bin_sz, cols)
    idx_min = (base_off + np.argmin(cut_min, axis=1)).ravel()
    idx_max = (base_off + np.argmax(cut_max, axis=1)).ravel()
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
                nf_pick = nonfin_unique[np.linspace(0, len(nonfin_unique) - 1, rem_nf, dtype=np.intp)]
                mand_parts.append(nf_pick)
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
def plot_samples(times, values, max_points=1500, view=None):
    t = times if (isinstance(times, np.ndarray) and times.dtype == np.float64 and times.ndim == 1) else np.asarray(times, dtype=np.float64).ravel()
    y = values if (isinstance(values, np.ndarray) and values.dtype == np.float64) else np.asarray(values, dtype=np.float64)
    max_pts = max(4, int(max_points))
    if view is not None:
        fin_idx = np.flatnonzero(np.isfinite(t))
        if fin_idx.size == 0:
            return t[:0], y[:0]
        t_fin = t[fin_idx]
        v_lo = float(min(view[0], view[1]))
        v_hi = float(max(view[0], view[1]))
        if float(t_fin[-1]) < v_lo or float(t_fin[0]) > v_hi:
            return t[:0], y[:0]
        fi0 = max(0, int(np.searchsorted(t_fin, v_lo, side="left")) - 1)
        fi1 = min(int(fin_idx.size) - 1, int(np.searchsorted(t_fin, v_hi, side="right")))
        first = int(fin_idx[fi0])
        last = int(fin_idx[fi1]) + 1
        t = t[first:last]
        y = y[first:last]
    if len(t) <= max_pts:
        return t, y
    return _decimate_minmax_budget(t, y, max_pts)
def decimate_min_max_pixels(times, values, pixel_width=800, target_pixels=None):
    if target_pixels is not None:
        pixel_width = target_pixels
    t = times if (isinstance(times, np.ndarray) and times.dtype == np.float64 and times.ndim == 1) else np.asarray(times, dtype=np.float64).ravel()
    y = values if (isinstance(values, np.ndarray) and values.dtype == np.float64) else np.asarray(values, dtype=np.float64)
    n = len(t)
    pw = max(1, int(pixel_width))
    max_pts = 2 * pw
    if n <= max_pts:
        return t, y
    return _decimate_minmax_budget(t, y, max_pts)
_DOWNSAMPLE_CACHE = {}
def lttb_downsampling(times, values, n_bins=1000, pixel_width=None):
    if pixel_width is not None:
        n_bins = pixel_width
    t = np.asarray(times, dtype=np.float64)
    y = np.asarray(values, dtype=np.float64)
    n = len(t)
    if n <= n_bins or n <= 2:
        return t, y
    fin_el = np.isfinite(y)
    if np.any(fin_el):
        y_fin_vals = y[fin_el]
        s_sum = float(np.sum(y_fin_vals))
        s_abs = float(np.sum(np.abs(y_fin_vals)))
        s_max = float(np.max(y_fin_vals))
        s_min = float(np.min(y_fin_vals))
    else:
        s_sum = s_abs = s_max = s_min = 0.0
    sig = (
        n, n_bins, y.shape, int(np.count_nonzero(fin_el)),
        float(t[0]) if np.isfinite(t[0]) else None,
        float(t[n >> 1]) if np.isfinite(t[n >> 1]) else None,
        float(t[-1]) if np.isfinite(t[-1]) else None,
        s_sum, s_abs, s_max, s_min,
        tuple((float(v) if math.isfinite(float(v)) else None) for v in np.ravel(y[0])),
        tuple((float(v) if math.isfinite(float(v)) else None) for v in np.ravel(y[n >> 2])),
        tuple((float(v) if math.isfinite(float(v)) else None) for v in np.ravel(y[n >> 1])),
        tuple((float(v) if math.isfinite(float(v)) else None) for v in np.ravel(y[(3 * n) >> 2])),
        tuple((float(v) if math.isfinite(float(v)) else None) for v in np.ravel(y[-1])),
    )
    cached = _DOWNSAMPLE_CACHE.get(sig)
    if cached is not None:
        c_t, c_y, c_res = cached
        if np.array_equal(c_y, y, equal_nan=True) and np.array_equal(c_t, t, equal_nan=True):
            return c_res
    is_1d = (y.ndim == 1)
    y_2d = y[:, None] if is_1d else y
    cols = y_2d.shape[1]
    fin_all_orig = np.isfinite(t) & np.all(np.isfinite(y_2d), axis=1)
    all_fin_orig = bool(np.all(fin_all_orig))
    if n > 50000:
        step = n // (2 * n_bins)
        usable_n = (n // step) * step
        y_cut = y_2d[:usable_n].reshape(-1, step, cols)
        if all_fin_orig:
            idx_min = np.argmin(y_cut, axis=1)
            idx_max = np.argmax(y_cut, axis=1)
        else:
            fin_cut = np.isfinite(y_cut)
            idx_min = np.argmin(np.where(fin_cut, y_cut, np.inf), axis=1)
            idx_max = np.argmax(np.where(fin_cut, y_cut, -np.inf), axis=1)
        base = (np.arange(len(y_cut)) * step)[:, None]
        g_min = (base + idx_min).ravel()
        g_max = (base + idx_max).ravel()
        keep_parts = [np.array([0], dtype=np.intp), g_min, g_max, np.array([n - 1], dtype=np.intp)]
        if not all_fin_orig:
            nf_idx = np.flatnonzero(~fin_all_orig)
            if len(nf_idx) > 0:
                nf_starts = nf_idx[np.r_[True, np.diff(nf_idx) > 1]]
                keep_parts.append(nf_starts[: max(1, n_bins // 4)])
        keep_idx = np.unique(np.concatenate(keep_parts))
        t_sub = t[keep_idx]
        y_sub = y_2d[keep_idx]
    else:
        t_sub = t
        y_sub = y_2d
    n_sub = len(t_sub)
    if n_sub <= n_bins:
        res = (t_sub, y_sub[:, 0] if is_1d else y_sub)
        if len(_DOWNSAMPLE_CACHE) > 32:
            _DOWNSAMPLE_CACHE.clear()
        _DOWNSAMPLE_CACHE[sig] = (t.copy(), y.copy(), res)
        return res
    fin_row = np.isfinite(t_sub) & np.all(np.isfinite(y_sub), axis=1)
    all_fin = bool(np.all(fin_row))
    fin_indices = None if all_fin else np.flatnonzero(fin_row)
    if not all_fin and (fin_indices is None or len(fin_indices) == 0):
        sel = np.linspace(0, n_sub - 1, n_bins, dtype=np.int64)
        res = (t_sub[sel], y_sub[sel, 0] if is_1d else y_sub[sel])
        if len(_DOWNSAMPLE_CACHE) > 32:
            _DOWNSAMPLE_CACHE.clear()
        _DOWNSAMPLE_CACHE[sig] = (t.copy(), y.copy(), res)
        return res
    bucket_size = (n_sub - 2) / (n_bins - 2)
    selected_indices = np.zeros(n_bins, dtype=np.int64)
    selected_indices[0] = 0 if (all_fin or fin_row[0]) else int(fin_indices[0])
    selected_indices[-1] = (n_sub - 1) if (all_fin or fin_row[-1]) else int(fin_indices[-1])
    a_idx = int(selected_indices[0])
    _floor = math.floor
    for i in range(n_bins - 2):
        b_start = _floor(i * bucket_size) + 1
        b_end = _floor((i + 1) * bucket_size) + 1
        if b_end > n_sub - 1:
            b_end = n_sub - 1
        if b_start >= b_end:
            b_start = max(1, b_end - 1)
        c_start = _floor((i + 1) * bucket_size) + 1
        c_end = _floor((i + 2) * bucket_size) + 1
        if c_end > n_sub:
            c_end = n_sub
        if c_start >= c_end:
            c_start = max(1, c_end - 1)
        if all_fin:
            c_t = float(np.mean(t_sub[c_start:c_end]))
            a_t = float(t_sub[a_idx])
            b_t_arr = t_sub[b_start:b_end]
            b_y_arr = y_sub[b_start:b_end]
            dt_ac = a_t - c_t
            dt_ab = a_t - b_t_arr
            if cols == 1:
                a_y0 = float(y_sub[a_idx, 0])
                c_y0 = float(np.mean(y_sub[c_start:c_end, 0]))
                areas = np.abs(dt_ac * (b_y_arr[:, 0] - a_y0) - dt_ab * (c_y0 - a_y0))
            else:
                c_y = np.mean(y_sub[c_start:c_end], axis=0)
                a_y = y_sub[a_idx]
                dy_ba = b_y_arr - a_y
                dy_ca = c_y - a_y
                areas = np.sum(np.abs(dt_ac * dy_ba - dt_ab[:, None] * dy_ca), axis=1)
            max_idx = int(np.argmax(areas))
            best_b = b_start + max_idx
        else:
            b_fin_mask = fin_row[b_start:b_end]
            if not np.any(b_fin_mask):
                best_b = b_start
                selected_indices[i + 1] = best_b
                continue
            c_fin_mask = fin_row[c_start:c_end]
            if np.any(c_fin_mask):
                c_t = float(np.mean(t_sub[c_start:c_end][c_fin_mask]))
                c_y_vec = np.mean(y_sub[c_start:c_end][c_fin_mask], axis=0)
            else:
                pos_next = int(np.searchsorted(fin_indices, c_end, side="left"))
                nxt_fin = int(fin_indices[pos_next]) if pos_next < len(fin_indices) else a_idx
                c_t = float(t_sub[nxt_fin])
                c_y_vec = y_sub[nxt_fin]
            a_t = float(t_sub[a_idx])
            b_t_arr = t_sub[b_start:b_end]
            b_y_arr = y_sub[b_start:b_end]
            dt_ac = a_t - c_t
            dt_ab = a_t - b_t_arr
            b_t_safe = np.where(b_fin_mask, b_t_arr, a_t)
            dt_ab = a_t - b_t_safe
            if cols == 1:
                a_y0 = float(y_sub[a_idx, 0])
                c_y0 = float(c_y_vec[0])
                b_y0_safe = np.where(b_fin_mask, b_y_arr[:, 0], a_y0)
                areas = np.abs(dt_ac * (b_y0_safe - a_y0) - dt_ab * (c_y0 - a_y0))
            else:
                a_y = y_sub[a_idx]
                b_y_safe = np.where(b_fin_mask[:, None], b_y_arr, a_y)
                dy_ba = b_y_safe - a_y
                dy_ca = c_y_vec - a_y
                areas = np.sum(np.abs(dt_ac * dy_ba - dt_ab[:, None] * dy_ca), axis=1)
            areas = np.where(b_fin_mask, areas, -1.0)
            max_idx = int(np.argmax(areas))
            best_b = b_start + max_idx
        selected_indices[i + 1] = best_b
        a_idx = best_b
    if all_fin:
        sel = np.unique(selected_indices)
    else:
        nf_sub = np.flatnonzero(~fin_row)
        gap_markers = nf_sub[np.r_[True, np.diff(nf_sub) > 1]] if len(nf_sub) > 0 else np.empty(0, dtype=np.int64)
        if len(gap_markers) > max(1, n_bins // 6):
            gap_markers = gap_markers[np.linspace(0, len(gap_markers) - 1, max(1, n_bins // 6), dtype=np.int64)]
        sel = np.unique(np.concatenate([selected_indices, gap_markers]))
    res = (t_sub[sel], y_sub[sel, 0] if is_1d else y_sub[sel])
    if len(_DOWNSAMPLE_CACHE) > 32:
        _DOWNSAMPLE_CACHE.clear()
    _DOWNSAMPLE_CACHE[sig] = (t.copy(), y.copy(), res)
    return res
def decimate_peaks(times, values, max_points=1000):
    t = np.asarray(times, dtype=float)
    y = np.asarray(values, dtype=float)
    n = len(t)
    if n <= max_points:
        return t, y
    cols = y.shape[1] if y.ndim == 2 else 1
    bins = max(1, max_points // (2 * cols + 2))
    keep = {0, n - 1}
    blocks = np.array_split(np.arange(n), bins)
    y_2d = y.reshape((n, cols))
    for block in blocks:
        if len(block) == 0:
            continue
        keep.add(int(block[0]))
        keep.add(int(block[-1]))
        b_vals = y_2d[block]
        for c in range(cols):
            finite_idx = np.flatnonzero(np.isfinite(b_vals[:, c]))
            if len(finite_idx) > 0:
                keep.add(int(block[finite_idx[np.argmin(b_vals[finite_idx, c])]]))
                keep.add(int(block[finite_idx[np.argmax(b_vals[finite_idx, c])]]))
    chosen = np.fromiter(sorted(keep), dtype=int)
    return t[chosen], y[chosen]
class _CompactTrailRing:
    __slots__ = (
        'capacity', '_buf', '_size', '_min_x', '_max_x', '_min_y', '_max_y',
        '_min_z', '_max_z', '_has_bounds', '_rgba_buf', '_min_dist_sq',
        '_decimated_cache', '_decimated_cache_size', '_decimated_cache_ver',
        '_decimated_cache_max_pts', '_version'
    )
    def __init__(self, capacity=10000, min_dist_sq=0.0):
        self.capacity = max(100, int(capacity))
        self._buf = np.empty((self.capacity, 3), dtype=np.float32)
        self._size = 0
        self._min_x = self._max_x = 0.0
        self._min_y = self._max_y = 0.0
        self._min_z = self._max_z = 0.0
        self._has_bounds = False
        self._rgba_buf = None
        self._min_dist_sq = float(min_dist_sq)
        self._decimated_cache = None
        self._decimated_cache_size = -1
        self._decimated_cache_ver = -1
        self._decimated_cache_max_pts = -1
        self._version = 0
    def append(self, pt):
        sz = self._size
        x, y, z = float(pt[0]), float(pt[1]), float(pt[2])
        is_nan = math.isnan(x) or math.isnan(y) or math.isnan(z)
        if not is_nan and self._min_dist_sq > 0.0 and sz > 0:
            lx, ly, lz = float(self._buf[sz - 1, 0]), float(self._buf[sz - 1, 1]), float(self._buf[sz - 1, 2])
            if not (math.isnan(lx) or math.isnan(ly) or math.isnan(lz)):
                dx, dy, dz = x - lx, y - ly, z - lz
                if (dx * dx + dy * dy + dz * dz) < self._min_dist_sq:
                    return
        if not is_nan:
            if not self._has_bounds:
                self._min_x = self._max_x = x
                self._min_y = self._max_y = y
                self._min_z = self._max_z = z
                self._has_bounds = True
            else:
                if x < self._min_x: self._min_x = x
                elif x > self._max_x: self._max_x = x
                if y < self._min_y: self._min_y = y
                elif y > self._max_y: self._max_y = y
                if z < self._min_z: self._min_z = z
                elif z > self._max_z: self._max_z = z
        self._version += 1
        if sz < self.capacity:
            self._buf[sz, 0] = x
            self._buf[sz, 1] = y
            self._buf[sz, 2] = z
            self._size = sz + 1
        else:
            half = self.capacity // 2
            self._buf[:half] = self._buf[: 2 * half : 2]
            self._buf[half, 0] = x
            self._buf[half, 1] = y
            self._buf[half, 2] = z
            self._size = half + 1
            self._recompute_bounds()
    def extend(self, pts):
        arr = pts if (isinstance(pts, np.ndarray) and pts.dtype == np.float32 and pts.ndim == 2 and pts.shape[1] == 3) else np.asarray(pts, dtype=np.float32).reshape((-1, 3))
        m = len(arr)
        if m == 0:
            return
        cap = self.capacity
        pos = 0
        while pos < m:
            space = cap - self._size
            if space == 0:
                half = cap // 2
                self._buf[:half] = self._buf[: 2 * half : 2]
                self._size = half
                space = cap - half
            take = min(space, m - pos)
            self._buf[self._size : self._size + take] = arr[pos : pos + take]
            self._size += take
            pos += take
        self._version += 1
        self._recompute_bounds()
    def _recompute_bounds(self):
        sz = self._size
        if sz == 0:
            self._has_bounds = False
            return
        arr = self._buf[:sz]
        if _fast_all_finite(arr):
            min_vals = np.min(arr, axis=0)
            max_vals = np.max(arr, axis=0)
            self._min_x = float(min_vals[0])
            self._max_x = float(max_vals[0])
            self._min_y = float(min_vals[1])
            self._max_y = float(max_vals[1])
            self._min_z = float(min_vals[2])
            self._max_z = float(max_vals[2])
            self._has_bounds = True
            return
        valid_mask = ~np.isnan(arr).any(axis=1)
        if not np.any(valid_mask):
            self._has_bounds = False
            return
        v_pts = arr[valid_mask]
        min_vals = np.min(v_pts, axis=0)
        max_vals = np.max(v_pts, axis=0)
        self._min_x = float(min_vals[0])
        self._max_x = float(max_vals[0])
        self._min_y = float(min_vals[1])
        self._max_y = float(max_vals[1])
        self._min_z = float(min_vals[2])
        self._max_z = float(max_vals[2])
        self._has_bounds = True
    def get_bounds(self):
        if not self._has_bounds or self._size == 0:
            return None
        return (self._min_x, self._max_x, self._min_y, self._max_y, self._min_z, self._max_z)
    def get_decimated_cached(self, max_points=300):
        sz = self._size
        if sz == 0:
            return self._buf[:0]
        max_pts = max(8, int(max_points))
        if sz <= max_pts:
            return self._buf[:sz]
        if (
            self._decimated_cache is not None
            and self._decimated_cache_ver == self._version
            and self._decimated_cache_max_pts == max_pts
        ):
            return self._decimated_cache
        arr = self._buf[:sz]
        has_nan = not _fast_all_finite(arr)
        work = np.where(np.isfinite(arr), arr, 0.0) if has_nan else arr
        bins = max(1, (max_pts - 2) // 6)
        bin_size = max(1, (sz + bins - 1) // bins)
        actual_bins = max(1, sz // bin_size)
        usable = actual_bins * bin_size
        cut = work[:usable].reshape(actual_bins, bin_size, 3)
        base = (np.arange(actual_bins, dtype=np.intp) * bin_size)[:, None]
        g_min = (base + np.argmin(cut, axis=1)).ravel()
        g_max = (base + np.argmax(cut, axis=1)).ravel()
        if usable == sz and not has_nan:
            ordered = np.empty(6 * actual_bins + 2, dtype=np.intp)
            ordered[0] = 0
            ordered[1 : 1 + 3 * actual_bins] = g_min
            ordered[1 + 3 * actual_bins : 1 + 6 * actual_bins] = g_max
            ordered[-1] = sz - 1
            chosen = np.unique(ordered)
        else:
            parts = [[0], g_min, g_max]
            if usable < sz:
                tail = work[usable:]
                parts.append(usable + np.argmin(tail, axis=0))
                parts.append(usable + np.argmax(tail, axis=0))
            if has_nan:
                nan_rows = np.flatnonzero(~np.isfinite(arr).all(axis=1))
                if len(nan_rows) > 0:
                    parts.append(nan_rows)
            parts.append([sz - 1])
            chosen = np.unique(np.concatenate(parts))
        tr_draw = arr[chosen]
        self._decimated_cache = tr_draw
        self._decimated_cache_size = sz
        self._decimated_cache_ver = self._version
        self._decimated_cache_max_pts = max_pts
        return tr_draw
    def get_rgba_buffer(self, n):
        if self._rgba_buf is None or len(self._rgba_buf) < n:
            self._rgba_buf = np.empty((max(self.capacity, int(n)), 4), dtype=np.float32)
        return self._rgba_buf[:n]
    def __len__(self):
        return self._size
    def __getitem__(self, idx):
        sz = self._size
        if isinstance(idx, slice):
            arr = self._buf[:sz]
            return arr[idx].tolist()
        if idx < 0:
            idx += sz
        if idx < 0 or idx >= sz:
            raise IndexError("trail index out of range")
        return [float(self._buf[idx, 0]), float(self._buf[idx, 1]), float(self._buf[idx, 2])]
    def clear(self):
        self._size = 0
        self._min_x = self._max_x = 0.0
        self._min_y = self._max_y = 0.0
        self._min_z = self._max_z = 0.0
        self._has_bounds = False
        self._decimated_cache = None
        self._decimated_cache_size = -1
        self._decimated_cache_ver = -1
        self._decimated_cache_max_pts = -1
        self._version += 1
    def to_array(self):
        return self._buf[:self._size]
    to_numpy = to_array
    def set_capacity(self, new_cap):
        new_cap = max(100, int(new_cap))
        if new_cap == self.capacity:
            return
        new_buf = np.empty((new_cap, 3), dtype=np.float32)
        if self._size > 0:
            if self._size <= new_cap:
                new_buf[:self._size] = self._buf[:self._size]
            else:
                step = int(np.ceil(self._size / new_cap))
                dec = self._buf[:self._size:step][:new_cap]
                self._size = len(dec)
                new_buf[:self._size] = dec
        self.capacity = new_cap
        self._buf = new_buf
        self._recompute_bounds()
        self._decimated_cache = None
        self._decimated_cache_size = -1
        self._decimated_cache_ver = -1
        self._decimated_cache_max_pts = -1
        self._version += 1
    def __array__(self, dtype=None):
        arr = self._buf[:self._size]
        return arr.astype(dtype) if dtype else arr
    def __bool__(self):
        return self._size > 0
    def __iter__(self):
        for i in range(self._size):
            yield [float(self._buf[i, 0]), float(self._buf[i, 1]), float(self._buf[i, 2])]
class CuaSoRobot3D:
    def __init__(self, master=None, figsize=(10, 7), *, width=None, height=None, dpi=100, **_kwargs):
        self.master = master
        eff_dpi = max(1, int(dpi or 100))
        if width is not None and height is not None:
            figsize = (float(width) / float(eff_dpi), float(height) / float(eff_dpi))
        _ensure_mpl_vn_fonts()
        from matplotlib.figure import Figure
        self.fig = Figure(figsize=figsize, dpi=eff_dpi)
        self.ax = self.fig.add_subplot(111, projection='3d')
        self.ax.set_title("Robot 3D · 3 Mô hình: Lý thuyết / Xung STM32 / Encoder")
        self.ax.set(xlim=(-1100, 1100), ylim=(-1100, 1100), zlim=(-500, 1500),
                    xlabel="X (mm)", ylabel="Y (mm)", zlabel="Z (mm)")
        self.ax.set_autoscale_on(False)
        self.ax.set_box_aspect((2200, 2200, 2000))
        self.ax.view_init(elev=25, azim=-60)
        self.ax.grid(True, linestyle=":", alpha=0.6)
        self.robot_artists = {
            "calc": self.ax.plot([], [], [], "o-", color="#2563eb", lw=3.0, label="Robot Lý thuyết")[0],
            "stm": self.ax.plot([], [], [], "o-", color="#16a34a", lw=2.5, label="Robot Xung STM32")[0],
            "enc": self.ax.plot([], [], [], "o-", color="#ea580c", lw=2.0, label="Robot Encoder")[0],
        }
        from mpl_toolkits.mplot3d.art3d import Line3DCollection
        self._robot_segments_buf = np.zeros((18, 2, 3), dtype=np.float64)
        self._robot_collection_rgba = np.array(
            [[0.145, 0.388, 0.922, 1.0]] * 6
            + [[0.086, 0.639, 0.290, 1.0]] * 6
            + [[0.918, 0.345, 0.047, 1.0]] * 6,
            dtype=np.float32,
        )
        self._robot_lines_collection = Line3DCollection([], colors=self._robot_collection_rgba, linewidths=[3.0]*6 + [2.5]*6 + [2.0]*6)
        self._robot_lines_collection.set_visible(False)
        self.ax.add_collection3d(self._robot_lines_collection, autolim=False)
        self.trail_artists = {
            "calc": self.ax.plot([], [], [], "--", color="#93c5fd", lw=1.5, label="TCP Lý thuyết")[0],
            "stm": self.ax.plot([], [], [], ":", color="#86efac", lw=1.5, label="TCP Xung STM32")[0],
            "enc": self.ax.plot([], [], [], "-.", color="#fdba74", lw=1.5, label="TCP Encoder")[0],
        }
        self.show_ghost_trajectory = False
        self.ghost_alpha = 0.35
        self.ghost_lw = 3.5
        self.ghost_artists = {
            "calc": self.ax.plot([], [], [], "-", color="#3b82f6", alpha=self.ghost_alpha, lw=self.ghost_lw, label="Ghost Lý thuyết")[0],
            "stm": self.ax.plot([], [], [], "-", color="#22c55e", alpha=self.ghost_alpha, lw=self.ghost_lw, label="Ghost Xung STM32")[0],
            "enc": self.ax.plot([], [], [], "-", color="#f97316", alpha=self.ghost_alpha, lw=self.ghost_lw, label="Ghost Encoder")[0],
        }
        for art in self.ghost_artists.values():
            art.set_visible(False)
        self._ghost_colors_buf = np.array(
            [[0.231, 0.510, 0.965, self.ghost_alpha],
             [0.133, 0.773, 0.369, self.ghost_alpha],
             [0.976, 0.451, 0.086, self.ghost_alpha]],
            dtype=np.float32
        )
        self.show_tcp_frame = False
        self.tcp_frame_length = 100.0
        self.tcp_frame_artists = {
            "x": self.ax.plot([], [], [], color="#ef4444", lw=2.0)[0],
            "y": self.ax.plot([], [], [], color="#22c55e", lw=2.0)[0],
            "z": self.ax.plot([], [], [], color="#3b82f6", lw=2.0)[0],
        }
        self._tcp_triad_coords = np.zeros((3, 3, 2), dtype=np.float64)
        self.show_workspace_envelope = False
        self.envelope_artist, = self.ax.plot([], [], [], ":", color="#64748b", lw=1.2, alpha=0.7, label="Vùng bao không gian")
        self.show_tcp_velocity = False
        self.tcp_velocity_scale = 1.0
        self.velocity_gradient_mode = True
        import matplotlib.colors as mcolors
        self.velocity_cmap = mcolors.LinearSegmentedColormap.from_list(
            "vel_gradient", ["#06b6d4", "#eab308", "#e11d48"]
        )
        self.tcp_velocity_artists = {
            "calc": self.ax.plot([], [], [], "-", color="#ec4899", lw=2.5, label="Vận tốc TCP Lý thuyết")[0],
            "stm": self.ax.plot([], [], [], "-", color="#10b981", lw=2.0, label="Vận tốc TCP STM32")[0],
            "enc": self.ax.plot([], [], [], "-", color="#f59e0b", lw=2.0, label="Vận tốc TCP Encoder")[0],
        }
        for art in self.tcp_velocity_artists.values():
            art.set_visible(False)
        self.show_manipulability_ellipsoid = False
        self.ellipsoid_scale = 0.1
        self.ellipsoid_artist, = self.ax.plot([], [], [], ":", color="#a855f7", lw=1.2, alpha=0.7, label="Elip Linh Hoạt")
        from mpl_toolkits.mplot3d.art3d import Line3DCollection
        import matplotlib.colors as mcolors
        self.show_curvature_heatmap = False
        self.curvature_cmap = mcolors.LinearSegmentedColormap.from_list(
            "curvature_rgb", ["#22c55e", "#eab308", "#ef4444"]
        )
        self.curvature_collection = Line3DCollection([], cmap=self.curvature_cmap, lw=2.5, alpha=0.9)
        self.ax.add_collection3d(self.curvature_collection, autolim=False)
        self.curvature_collection.set_visible(False)
        self.show_speed_heatmap = False
        self.speed_heatmap_vmax = None
        self.speed_heatmap_robot = "calc"
        self.speed_heatmap_cmap = mcolors.LinearSegmentedColormap.from_list(
            "tcp_speed_heatmap", ["#0284c7", "#10b981", "#f59e0b", "#ef4444"]
        )
        self.speed_heatmap_collection = Line3DCollection([], cmap=self.speed_heatmap_cmap, lw=2.8, alpha=0.95)
        self.ax.add_collection3d(self.speed_heatmap_collection, autolim=False)
        self.speed_heatmap_collection.set_visible(False)
        self._speed_rgba_buf = None
        self._speed_segs_buf = None
        self._last_speed_hm_sig = None
        self._last_curv_hm_sig = None
        self._last_trail_ingest_sig = {}
        self._last_trail_draw_sig = {}
        self._static_full_trails = {}
        self._last_stream_call_t = 0.0
        self._last_stream_len = {}
        self._drag_lod_active = False
        self._drag_mouse_down = False
        self._drag_lod_after_id = None
        self.ax.legend(loc="upper left", fontsize=8)
        self.show_legend = True
        self.show_error_hud = True
        self.hud_text = self.ax.text2D(
            0.98, 0.96, "",
            transform=self.ax.transAxes,
            horizontalalignment="right",
            verticalalignment="top",
            fontsize=8,
            family="sans-serif",
            bbox=dict(boxstyle="round,pad=0.5", facecolor="#0f172a", edgecolor="#475569", alpha=0.85),
            color="#f8fafc",
            zorder=100
        )
        self._last_hud_errors = {
            "calc_stm_mm": 0.0,
            "calc_enc_mm": 0.0,
            "stm_enc_mm": 0.0,
        }
        self._hud_stats = {
            "calc_stm": {"n": 0, "sum": 0.0, "sq_sum": 0.0, "max": 0.0},
            "calc_enc": {"n": 0, "sum": 0.0, "sq_sum": 0.0, "max": 0.0},
            "stm_enc": {"n": 0, "sum": 0.0, "sq_sum": 0.0, "max": 0.0},
        }
        self._last_hud_q_key = None
        self._tcp_cache = {}
        self._3robots_pts_buf = np.empty((3, 7, 3), dtype=np.float64)
        self._draw_throttle_s = 0.0
        self._last_draw_time = 0.0
        self._data_version = 0
        self._cb_cids = []
        self.current_q = {
            "calc": [0.0] * 6,
            "stm": [0.0] * 6,
            "enc": [0.0] * 6,
        }
        self._pose_initialized = {
            "calc": False,
            "stm": False,
            "enc": False,
        }
        self._max_trail_points = 10000
        self.trails = {
            "calc": _CompactTrailRing(self._max_trail_points, min_dist_sq=0.04),
            "stm": _CompactTrailRing(self._max_trail_points, min_dist_sq=0.04),
            "enc": _CompactTrailRing(self._max_trail_points, min_dist_sq=0.04),
        }
        self._trail_points = self.trails
        self._trail_timestamps = {
            "calc": [],
            "stm": [],
            "enc": [],
        }
        self.visibilities = {
            "calc": True,
            "stm": True,
            "enc": True,
        }
        self.show_tcp_trail = True
        self._user_camera_modified = False
        self.canvas = None
        self.toolbar = None
        self.fast_cache = None
        if master is not None:
            from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
            from .views import FastBlitAxisCache
            self.canvas = FigureCanvasTkAgg(self.fig, master=master)
            self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=(14, 14), pady=(2, 2))
            self.toolbar = NavigationToolbar2Tk(self.canvas, master)
            dyn_arts = [
                self._robot_lines_collection,
                *self.robot_artists.values(),
                *self.trail_artists.values(),
                *getattr(self, "ghost_artists", {}).values(),
                *getattr(self, "tcp_frame_artists", {}).values(),
                *getattr(self, "tcp_velocity_artists", {}).values(),
                self.curvature_collection,
                self.speed_heatmap_collection,
            ]
            if hasattr(self, "hud_text"):
                dyn_arts.append(self.hud_text)
            self.fast_cache = FastBlitAxisCache(self.ax, self.canvas, dyn_arts)
            try:
                self.ax.mouse_init()
                self._cb_cids.append(self.canvas.mpl_connect("scroll_event", self._on_scroll_3d))
                self._cb_cids.append(self.canvas.mpl_connect("button_press_event", self._on_3d_mouse_press))
                self._cb_cids.append(self.canvas.mpl_connect("motion_notify_event", self._on_3d_mouse_motion))
                self._cb_cids.append(self.canvas.mpl_connect("button_release_event", self._on_3d_mouse_release))
            except Exception:
                pass
            self._bind_shortcuts(master)
            self.canvas.draw_idle()
    def _cancel_drag_lod_timer(self):
        aid = getattr(self, "_drag_lod_after_id", None)
        self._drag_lod_after_id = None
        if aid is not None and self.master is not None:
            try:
                self.master.after_cancel(aid)
            except Exception:
                pass
    def _on_3d_mouse_press(self, event):
        if getattr(event, "inaxes", self.ax) is not self.ax and getattr(event, "inaxes", None) is not None:
            return
        self._drag_mouse_down = True
        self._cancel_drag_lod_timer()
    def _on_3d_mouse_motion(self, _event):
        if not getattr(self, "_drag_mouse_down", False):
            return
        max_pts = max((len(self.trails[t]) for t in ("calc", "stm", "enc")), default=0)
        if max_pts > DRAG_LOD_POINT_THRESHOLD and not self._drag_lod_active:
            self.set_drag_lod_active(True)
    def _on_3d_mouse_release(self, _event):
        self._drag_mouse_down = False
        if getattr(self, "_drag_lod_active", False):
            self._cancel_drag_lod_timer()
            if self.master is not None:
                try:
                    self._drag_lod_after_id = self.master.after(
                        DRAG_LOD_RESTORE_MS, lambda: self.set_drag_lod_active(False)
                    )
                    return
                except Exception:
                    pass
            self.set_drag_lod_active(False)
    def _get_full_trail_array(self, tag):
        tr = self.trails.get(tag, [])
        n = len(tr)
        if n == 0:
            return np.empty((0, 3), dtype=np.float64)
        st = getattr(self, "_static_full_trails", {}).get(tag)
        if st is not None and len(st) == n:
            return st
        if isinstance(tr, _CompactTrailRing):
            return tr.to_array()
        return np.asarray(tr, dtype=np.float64).reshape((-1, 3))
    def set_drag_lod_active(self, active=True):
        self._cancel_drag_lod_timer()
        self._drag_lod_active = bool(active)
        if getattr(self, "fast_cache", None) is not None and hasattr(self.fast_cache, "set_drag_fast_mode"):
            self.fast_cache.set_drag_fast_mode(self._drag_lod_active)
        if hasattr(self, "_last_trail_draw_sig"):
            self._last_trail_draw_sig.clear()
        for tag in ("calc", "stm", "enc"):
            arr = self._get_full_trail_array(tag)
            if len(arr) > 0 and self.visibilities.get(tag, True) and self.show_tcp_trail:
                draw_arr = decimate_drag_lod_points(arr, active_drag=self._drag_lod_active)
                self.trail_artists[tag].set_data_3d(draw_arr[:, 0], draw_arr[:, 1], draw_arr[:, 2])
        if self.canvas is not None:
            if getattr(self, "fast_cache", None) is not None:
                self.fast_cache.mark_dirty()
                if not self.fast_cache.render_frame():
                    self.canvas.draw_idle()
            else:
                self.canvas.draw_idle()
        return self.get_drag_lod_state()
    def get_drag_lod_state(self):
        full_pts = max((len(self.trails.get(t, ())) for t in ("calc", "stm", "enc")), default=0)
        disp_pts = 0
        for t in ("calc", "stm", "enc"):
            art = self.trail_artists.get(t)
            v3d = getattr(art, "_verts3d", None) if art is not None else None
            if v3d is not None and len(v3d) > 0:
                disp_pts = max(disp_pts, len(v3d[0]))
        return {
            "active": bool(getattr(self, "_drag_lod_active", False)),
            "full_segments": max(0, int(full_pts) - 1),
            "displayed_segments": max(0, int(disp_pts) - 1),
            "threshold": DRAG_LOD_POINT_THRESHOLD,
            "max_segments": DRAG_LOD_MAX_SEGMENTS,
            "restore_ms": DRAG_LOD_RESTORE_MS,
        }
    def _on_scroll_3d(self, event):
        step = getattr(event, "step", 0)
        if not step:
            step = 1 if getattr(event, "button", "") == "up" else -1
        scale = 0.88 if step > 0 else (1.0 / 0.88)
        for getter, setter in ((self.ax.get_xlim3d, self.ax.set_xlim3d),
                               (self.ax.get_ylim3d, self.ax.set_ylim3d),
                               (self.ax.get_zlim3d, self.ax.set_zlim3d)):
            lo, hi = getter()
            mid = 0.5 * (lo + hi)
            half = max(10.0, 0.5 * (hi - lo) * scale)
            setter(mid - half, mid + half)
        self._user_camera_modified = True
        if self.canvas is not None:
            self.canvas.draw_idle()
    def _bind_shortcuts(self, widget):
        try:
            widget.bind("<Key-1>", lambda e: self.set_matlab_view("iso"))
            widget.bind("<Key-2>", lambda e: self.set_matlab_view("top"))
            widget.bind("<Key-3>", lambda e: self.set_matlab_view("front"))
            widget.bind("<Key-4>", lambda e: self.set_matlab_view("side"))
            widget.bind("<c>", lambda e: self.clear_trails())
            widget.bind("<C>", lambda e: self.clear_trails())
            widget.bind("<r>", lambda e: self.reset_view())
            widget.bind("<R>", lambda e: self.reset_view())
            widget.bind("<l>", lambda e: self.toggle_legend())
            widget.bind("<L>", lambda e: self.toggle_legend())
            widget.bind("<f>", lambda e: self.flip_view())
            widget.bind("<F>", lambda e: self.flip_view())
            widget.bind("<plus>", lambda e: self.zoom_in())
            widget.bind("<equal>", lambda e: self.zoom_in())
            widget.bind("<minus>", lambda e: self.zoom_out())
            widget.bind("<Left>", lambda e: self.pan_left())
            widget.bind("<Right>", lambda e: self.pan_right())
            widget.bind("<Up>", lambda e: self.pan_up())
            widget.bind("<Down>", lambda e: self.pan_down())
        except Exception:
            pass
    def set_legend_visible(self, visible=True):
        vis = bool(visible)
        self.show_legend = vis
        leg = self.ax.get_legend()
        if leg is None and vis:
            leg = self.ax.legend(loc="upper left", fontsize=8)
        if leg is not None:
            leg.set_visible(vis)
        if self.canvas is not None:
            self.canvas.draw_idle()
        return vis
    def get_legend_visible(self):
        return bool(getattr(self, "show_legend", True))
    def toggle_legend(self):
        return self.set_legend_visible(not self.get_legend_visible())
    def zoom_3d(self, scale=0.88, axes_mask=(True, True, True)):
        for use_ax, (getter, setter) in zip(
            axes_mask,
            ((self.ax.get_xlim3d, self.ax.set_xlim3d),
             (self.ax.get_ylim3d, self.ax.set_ylim3d),
             (self.ax.get_zlim3d, self.ax.set_zlim3d)),
        ):
            if not use_ax:
                continue
            lo, hi = getter()
            mid = 0.5 * (lo + hi)
            half = max(10.0, 0.5 * (hi - lo) * float(scale))
            setter(mid - half, mid + half)
        self._user_camera_modified = True
        if self.canvas is not None:
            self.canvas.draw_idle()
    def zoom_in(self):
        self.zoom_3d(0.85, (True, True, True))
    def zoom_out(self):
        self.zoom_3d(1.0 / 0.85, (True, True, True))
    def zoom_x(self, factor=0.85):
        self.zoom_3d(factor, (True, False, False))
    def zoom_y(self, factor=0.85):
        self.zoom_3d(factor, (False, True, False))
    def zoom_z(self, factor=0.85):
        self.zoom_3d(factor, (False, False, True))
    def pan_view(self, dx_frac=0.0, dy_frac=0.0, dz_frac=0.0):
        for frac, (getter, setter) in (
            (dx_frac, (self.ax.get_xlim3d, self.ax.set_xlim3d)),
            (dy_frac, (self.ax.get_ylim3d, self.ax.set_ylim3d)),
            (dz_frac, (self.ax.get_zlim3d, self.ax.set_zlim3d)),
        ):
            if frac:
                lo, hi = getter()
                shift = (hi - lo) * float(frac)
                setter(lo + shift, hi + shift)
        self._user_camera_modified = True
        if self.canvas is not None:
            self.canvas.draw_idle()
    def pan_left(self):
        self.pan_view(dx_frac=-0.12)
    def pan_right(self):
        self.pan_view(dx_frac=0.12)
    def pan_up(self):
        self.pan_view(dz_frac=0.12)
    def pan_down(self):
        self.pan_view(dz_frac=-0.12)
    def rotate_view(self, delev=0.0, dazim=0.0):
        elev = float(getattr(self.ax, "elev", 25.0)) + float(delev)
        azim = ((float(getattr(self.ax, "azim", -60.0)) + float(dazim) + 180.0) % 360.0) - 180.0
        self.ax.view_init(elev=max(-90.0, min(90.0, elev)), azim=azim)
        self._user_camera_modified = True
        if self.canvas is not None:
            self.canvas.draw_idle()
    def flip_view(self):
        elev = -float(getattr(self.ax, "elev", 25.0))
        azim = ((float(getattr(self.ax, "azim", -60.0)) + 180.0 + 180.0) % 360.0) - 180.0
        self.ax.view_init(elev=elev, azim=azim)
        self._user_camera_modified = True
        if self.canvas is not None:
            self.canvas.draw_idle()
    def reset_view(self):
        self._user_camera_modified = False
        self.ax.set(xlim=(-1100, 1100), ylim=(-1100, 1100), zlim=(-500, 1500))
        self.ax.set_autoscale_on(False)
        self.set_matlab_view("iso")
    def reset_camera_view(self):
        self.reset_view()
    @staticmethod
    def _resolve_robot_tag(robot_type):
        key = str(robot_type).lower()
        if key in ("calc", "ly_thuyet", "theory", "tinh_toan", "1"):
            return "calc"
        if key in ("stm", "xung_stm32", "stm32", "pulse", "2"):
            return "stm"
        if key in ("enc", "encoder", "3"):
            return "enc"
        raise ValueError(f"Loại robot không hợp lệ: {robot_type}. Chọn 'calc', 'stm', 'enc'.")
    def set_visibility(self, robot_type, visible):
        saved_cam = (self.ax.elev, self.ax.azim, self.ax.get_xlim3d(), self.ax.get_ylim3d(), self.ax.get_zlim3d())
        tag = self._resolve_robot_tag(robot_type)
        self.visibilities[tag] = bool(visible)
        self.robot_artists[tag].set_visible(self.visibilities[tag])
        self.trail_artists[tag].set_visible(self.visibilities[tag] and getattr(self, "show_tcp_trail", True))
        if hasattr(self, "_robot_collection_rgba") and hasattr(self, "_robot_lines_collection"):
            r_idx = {"calc": 0, "stm": 1, "enc": 2}[tag]
            self._robot_collection_rgba[r_idx * 6 : (r_idx + 1) * 6, 3] = 1.0 if self.visibilities[tag] else 0.0
            self._robot_lines_collection.set_color(self._robot_collection_rgba)
        if hasattr(self, "ghost_artists") and tag in self.ghost_artists:
            self.ghost_artists[tag].set_visible(self.visibilities[tag] and getattr(self, "show_ghost_trajectory", False))
        if hasattr(self, "tcp_velocity_artists") and tag in self.tcp_velocity_artists:
            self.tcp_velocity_artists[tag].set_visible(self.visibilities[tag] and getattr(self, "show_tcp_velocity", False))
        self._restore_camera_if_drifted(saved_cam)
        if getattr(self, "show_speed_heatmap", False) or getattr(self, "show_curvature_heatmap", False):
            self.update_pose()
            return
        if self.canvas is not None:
            self.canvas.draw_idle()
    def set_model_visibility(self, robot_type, visible):
        self.set_visibility(robot_type, visible)
    def set_model_visible(self, robot_type, visible):
        self.set_visibility(robot_type, visible)
    def get_model_visible(self, robot_type):
        tag = self._resolve_robot_tag(robot_type)
        return bool(self.visibilities.get(tag, True))
    def set_tcp_trail_visibility(self, visible):
        saved_cam = (self.ax.elev, self.ax.azim, self.ax.get_xlim3d(), self.ax.get_ylim3d(), self.ax.get_zlim3d())
        self.show_tcp_trail = bool(visible)
        for tag, art in self.trail_artists.items():
            art.set_visible(self.visibilities.get(tag, True) and self.show_tcp_trail)
        self._restore_camera_if_drifted(saved_cam)
        if getattr(self, "show_speed_heatmap", False) or getattr(self, "show_curvature_heatmap", False):
            self.update_pose()
            return
        if self.canvas is not None:
            self.canvas.draw_idle()
    def _restore_camera_if_drifted(self, saved_cam):
        elev, azim, xl, yl, zl = saved_cam
        if self.ax.elev != elev or self.ax.azim != azim:
            self.ax.view_init(elev=elev, azim=azim)
        if self.ax.get_xlim3d() != xl:
            self.ax.set_xlim3d(xl)
        if self.ax.get_ylim3d() != yl:
            self.ax.set_ylim3d(yl)
        if self.ax.get_zlim3d() != zl:
            self.ax.set_zlim3d(zl)
    def get_joint_angles_table(self):
        calc = self.current_q.get("calc") or [0.0] * 6
        stm = self.current_q.get("stm") or [0.0] * 6
        enc = self.current_q.get("enc") or [0.0] * 6
        return [
            {
                "joint": i + 1,
                "label": f"θ{i + 1}",
                "calc_deg": float(calc[i]) if i < len(calc) and math.isfinite(float(calc[i])) else 0.0,
                "stm_deg": float(stm[i]) if i < len(stm) and math.isfinite(float(stm[i])) else 0.0,
                "enc_deg": float(enc[i]) if i < len(enc) and math.isfinite(float(enc[i])) else 0.0,
            }
            for i in range(6)
        ]
    def set_matlab_view(self, preset="iso"):
        p = str(preset).lower()
        if any(k in p for k in ("iso", "3d", "isometric", "home", "1")):
            self.ax.view_init(elev=25, azim=-60)
        elif any(k in p for k in ("top", "xy", "2d", "chieu_bang", "2")):
            self.ax.view_init(elev=90, azim=-90)
        elif any(k in p for k in ("front", "xz", "chieu_dung", "3")):
            self.ax.view_init(elev=0, azim=-90)
        elif any(k in p for k in ("side", "yz", "chieu_canh", "4")):
            self.ax.view_init(elev=0, azim=0)
        if self.canvas is not None:
            self.canvas.draw_idle()
    def get_active_visibility(self):
        return dict(self.visibilities)
    def get_matlab_view(self):
        return (self.ax.elev, self.ax.azim)
    @staticmethod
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
    def set_poses(self, q_calc=None, q_stm=None, q_enc=None, trails=None, trail_times=None):
        self.update_pose(q_calc=q_calc, q_stm=q_stm, q_enc=q_enc, trails=trails, trail_times=trail_times)
    def update_angles(self, q_calc=None, q_stm=None, q_enc=None, trails=None, trail_times=None):
        self.update_pose(q_calc=q_calc, q_stm=q_stm, q_enc=q_enc, trails=trails, trail_times=trail_times)
    def update_pose(self, q_calc=None, q_stm=None, q_enc=None, trails=None, trail_times=None, *, calc_q=None, stm_q=None, enc_q=None):
        if q_calc is None and calc_q is not None:
            q_calc = calc_q
        if q_stm is None and stm_q is not None:
            q_stm = stm_q
        if q_enc is None and enc_q is not None:
            q_enc = enc_q
        saved_cam = (self.ax.elev, self.ax.azim, self.ax.get_xlim3d(), self.ax.get_ylim3d(), self.ax.get_zlim3d())
        self._data_version += 1
        now_mono = time.monotonic()
        if trails is not None:
            c_tr, s_tr, e_tr = trails
            dt_default = 0.04
            batch_lens = [len(src) for src in (c_tr, s_tr, e_tr) if src is not None and len(src) > 0]
            max_batch_n = max(batch_lens) if batch_lens else 0
            t_origin = now_mono - max(0, max_batch_n - 1) * dt_default
            ingest_cache = getattr(self, "_last_trail_ingest_sig", None)
            if ingest_cache is None:
                ingest_cache = {}
                self._last_trail_ingest_sig = ingest_cache
            for idx_tag, (tag, src_tr) in enumerate((("calc", c_tr), ("stm", s_tr), ("enc", e_tr))):
                n_src = len(src_tr) if src_tr is not None else 0
                if n_src > 0:
                    p_first_in = src_tr[0]
                    p_last_in = src_tr[-1]
                    in_sig = (
                        n_src,
                        round(float(p_first_in[0]), 4),
                        round(float(p_last_in[0]), 4),
                        round(float(p_last_in[1]), 4),
                        round(float(p_last_in[2]), 4),
                    )
                    if in_sig == ingest_cache.get(tag) and len(self.trails[tag]) == n_src:
                        continue
                    ingest_cache[tag] = in_sig
                else:
                    if ingest_cache.get(tag) == (0,) and len(self.trails[tag]) == 0:
                        continue
                    ingest_cache[tag] = (0,)
                prev_ts = self._trail_timestamps[tag]
                n_new = n_src
                n_old = len(prev_ts)
                ts_override = self._extract_tag_timestamps(trail_times, tag, idx_tag, n_new)
                if n_new == 0:
                    prev_ts.clear()
                elif ts_override is not None:
                    self._trail_timestamps[tag] = ts_override
                elif n_new == n_old + 1 and n_old > 0:
                    prev_ts.append(now_mono)
                elif n_new != n_old:
                    self._trail_timestamps[tag] = [t_origin + idx * dt_default for idx in range(n_new)]
                elif n_new >= 2 and len(self.trails[tag]) == n_new:
                    p_last_old = self.trails[tag][-1]
                    p_last_new = src_tr[-1]
                    if (float(p_last_new[0]) != float(p_last_old[0]) or float(p_last_new[1]) != float(p_last_old[1]) or float(p_last_new[2]) != float(p_last_old[2])):
                        prev_ts[:-1] = prev_ts[1:]
                        prev_ts[-1] = now_mono
                tr_obj = self.trails[tag]
                if isinstance(tr_obj, _CompactTrailRing):
                    tr_obj.clear()
                    if n_new > 0:
                        arr_f32 = np.asarray(src_tr, dtype=np.float32)
                        if arr_f32.ndim == 2 and arr_f32.shape[1] > 3:
                            arr_f32 = np.ascontiguousarray(arr_f32[:, :3])
                        old_md = tr_obj._min_dist_sq
                        tr_obj._min_dist_sq = 0.0
                        tr_obj.extend(arr_f32)
                        tr_obj._min_dist_sq = old_md
                else:
                    self.trails[tag] = [list(pt[:3]) for pt in src_tr] if n_new > 0 else []
        tags_to_update = []
        for tag, q_val in (("calc", q_calc), ("stm", q_stm), ("enc", q_enc)):
            if q_val is not None:
                q_arr = np.asarray(q_val, dtype=float).flatten()[:6]
                if not _fast_all_finite(q_arr):
                    q_arr = np.where(np.isfinite(q_arr), q_arr, 0.0)
                init_flag = getattr(self, "_pose_initialized", {}).get(tag, False)
                curr = self.current_q.get(tag)
                if not init_flag or curr is None or any(abs(q_arr[i] - curr[i]) > 1e-6 for i in range(6)):
                    if not hasattr(self, "_pose_initialized"):
                        self._pose_initialized = {}
                    self._pose_initialized[tag] = True
                    self.current_q[tag] = q_arr.tolist()
                    tags_to_update.append((tag, q_arr))
        if tags_to_update:
            tag_map = {"calc": 0, "stm": 1, "enc": 2}
            if len(tags_to_update) == 3:
                q_batch = np.array([item[1] for item in tags_to_update], dtype=np.float64)
                pts_batch, self._robot_segments_buf = _compute_3robots_segments_batch(
                    np.radians(q_batch), self._3robots_pts_buf, self._robot_segments_buf
                )
                for idx, (tag, _) in enumerate(tags_to_update):
                    frames = pts_batch[idx]
                    self.robot_artists[tag].set_data_3d(frames[:, 0], frames[:, 1], frames[:, 2])
                    tcp_arr = frames[-1].copy()
                    self._tcp_cache[tag] = (tuple(self.current_q[tag]), tcp_arr)
                    tr = self.trails[tag]
                    if trails is None:
                        prev_len = len(tr)
                        if isinstance(tr, _CompactTrailRing):
                            tr.append(tcp_arr)
                            if len(tr) > prev_len:
                                self._trail_timestamps[tag].append(now_mono)
                            elif len(tr) == tr.capacity // 2 + 1 and prev_len == tr.capacity:
                                self._trail_timestamps[tag] = self._trail_timestamps[tag][: 2 * (tr.capacity // 2) : 2] + [now_mono]
                        else:
                            tcp = tcp_arr.tolist()
                            if len(tr) == 0:
                                tr.append(tcp)
                                self._trail_timestamps[tag].append(now_mono)
                            else:
                                last = tr[-1]
                                dx = tcp[0] - last[0]
                                dy = tcp[1] - last[1]
                                dz = tcp[2] - last[2]
                                if (dx*dx + dy*dy + dz*dz) >= 0.04:
                                    tr.append(tcp)
                                    self._trail_timestamps[tag].append(now_mono)
                                    max_pts = getattr(self, '_max_trail_points', 10000)
                                    if len(tr) > max_pts:
                                        self.trails[tag] = tr[::2]
                                        self._trail_timestamps[tag] = self._trail_timestamps[tag][::2]
                if hasattr(self, "_robot_lines_collection") and self._robot_lines_collection.get_visible():
                    self._robot_lines_collection.set_segments(self._robot_segments_buf)
            elif len(tags_to_update) > 1:
                q_batch = np.array([item[1] for item in tags_to_update], dtype=np.float64)
                pts_batch = fk_all_joints_batch(np.radians(q_batch))
                for idx, (tag, _) in enumerate(tags_to_update):
                    frames = pts_batch[idx]
                    self.robot_artists[tag].set_data_3d(frames[:, 0], frames[:, 1], frames[:, 2])
                    r_idx = tag_map.get(tag, -1)
                    if r_idx >= 0 and len(frames) >= 7:
                        self._robot_segments_buf[r_idx*6 : (r_idx+1)*6, 0] = frames[:-1]
                        self._robot_segments_buf[r_idx*6 : (r_idx+1)*6, 1] = frames[1:]
                    tcp_arr = frames[-1].copy()
                    self._tcp_cache[tag] = (tuple(self.current_q[tag]), tcp_arr)
                    tr = self.trails[tag]
                    if trails is None:
                        prev_len = len(tr)
                        if isinstance(tr, _CompactTrailRing):
                            tr.append(tcp_arr)
                            if len(tr) > prev_len:
                                self._trail_timestamps[tag].append(now_mono)
                            elif len(tr) == tr.capacity // 2 + 1 and prev_len == tr.capacity:
                                self._trail_timestamps[tag] = self._trail_timestamps[tag][: 2 * (tr.capacity // 2) : 2] + [now_mono]
                        else:
                            tcp = tcp_arr.tolist()
                            if len(tr) == 0:
                                tr.append(tcp)
                                self._trail_timestamps[tag].append(now_mono)
                            else:
                                last = tr[-1]
                                dx = tcp[0] - last[0]
                                dy = tcp[1] - last[1]
                                dz = tcp[2] - last[2]
                                if (dx*dx + dy*dy + dz*dz) >= 0.04:
                                    tr.append(tcp)
                                    self._trail_timestamps[tag].append(now_mono)
                                    max_pts = getattr(self, '_max_trail_points', 10000)
                                    if len(tr) > max_pts:
                                        self.trails[tag] = tr[::2]
                                        self._trail_timestamps[tag] = self._trail_timestamps[tag][::2]
                self._robot_lines_collection.set_segments(self._robot_segments_buf)
            else:
                tag, q_arr = tags_to_update[0]
                frames = fk_all_joints_batch(np.radians(q_arr[None, :]), out=self._3robots_pts_buf[:1])[0]
                self.robot_artists[tag].set_data_3d(frames[:, 0], frames[:, 1], frames[:, 2])
                r_idx = tag_map.get(tag, -1)
                if r_idx >= 0 and len(frames) >= 7:
                    self._robot_segments_buf[r_idx*6 : (r_idx+1)*6, 0] = frames[:-1]
                    self._robot_segments_buf[r_idx*6 : (r_idx+1)*6, 1] = frames[1:]
                    self._robot_lines_collection.set_segments(self._robot_segments_buf)
                tcp_arr = frames[-1].copy()
                self._tcp_cache[tag] = (tuple(self.current_q[tag]), tcp_arr)
                tr = self.trails[tag]
                if trails is None:
                    prev_len = len(tr)
                    if isinstance(tr, _CompactTrailRing):
                        tr.append(tcp_arr)
                        if len(tr) > prev_len:
                            self._trail_timestamps[tag].append(now_mono)
                        elif len(tr) == tr.capacity // 2 + 1 and prev_len == tr.capacity:
                            self._trail_timestamps[tag] = self._trail_timestamps[tag][: 2 * (tr.capacity // 2) : 2] + [now_mono]
                    else:
                        tcp = tcp_arr.tolist()
                        if len(tr) == 0:
                            tr.append(tcp)
                            self._trail_timestamps[tag].append(now_mono)
                        else:
                            last = tr[-1]
                            dx = tcp[0] - last[0]
                            dy = tcp[1] - last[1]
                            dz = tcp[2] - last[2]
                            if (dx*dx + dy*dy + dz*dz) >= 0.04:
                                tr.append(tcp)
                                self._trail_timestamps[tag].append(now_mono)
                                max_pts = getattr(self, '_max_trail_points', 10000)
                                if len(tr) > max_pts:
                                    self.trails[tag] = tr[::2]
                                    self._trail_timestamps[tag] = self._trail_timestamps[tag][::2]
        draw_sig_cache = getattr(self, "_last_trail_draw_sig", None)
        if draw_sig_cache is None:
            draw_sig_cache = {}
            self._last_trail_draw_sig = draw_sig_cache
        ghost_on = bool(getattr(self, "show_ghost_trajectory", False))
        now_draw_t = time.monotonic()
        dt_stream_call = now_draw_t - getattr(self, "_last_stream_call_t", 0.0)
        self._last_stream_call_t = now_draw_t
        last_stream_len = getattr(self, "_last_stream_len", None)
        if last_stream_len is None:
            last_stream_len = {}
            self._last_stream_len = last_stream_len
        lod_on = bool(getattr(self, "_drag_lod_active", False))
        for tag in ("calc", "stm", "enc"):
            vis_tag = bool(self.visibilities.get(tag, True))
            self.robot_artists[tag].set_visible(vis_tag)
            self.trail_artists[tag].set_visible(vis_tag and self.show_tcp_trail)
            r_idx = {"calc": 0, "stm": 1, "enc": 2}[tag]
            self._robot_collection_rgba[r_idx * 6 : (r_idx + 1) * 6, 3] = 1.0 if vis_tag else 0.0
            tr = self.trails[tag]
            n_tr_cur = len(tr)
            prev_n_cur = last_stream_len.get(tag, 0)
            last_stream_len[tag] = n_tr_cur
            is_rapid_inc = (dt_stream_call < 0.045) and (0 <= (n_tr_cur - prev_n_cur) <= 8) and not lod_on
            if n_tr_cur > 0:
                tr_ver_key = (getattr(tr, "_version", id(tr)) // 4, n_tr_cur // 4) if (n_tr_cur > 200 and is_rapid_inc) else (getattr(tr, "_version", id(tr)), n_tr_cur)
                tr_ver_sig = (tr_ver_key, ghost_on and vis_tag, lod_on, is_rapid_inc)
                if draw_sig_cache.get(tag) != tr_ver_sig:
                    draw_sig_cache[tag] = tr_ver_sig
                    if is_rapid_inc:
                        if isinstance(tr, _CompactTrailRing):
                            tr_draw = tr.get_decimated_cached(max_points=120)
                        else:
                            tr_pts = np.asarray(tr, dtype=np.float64)
                            if len(tr_pts) > 120:
                                t_dummy = np.arange(len(tr_pts), dtype=np.float64)
                                _, tr_draw = decimate_min_max_pixels(t_dummy, tr_pts, pixel_width=60)
                            else:
                                tr_draw = tr_pts
                    else:
                        full_arr = self._get_full_trail_array(tag)
                        tr_draw = decimate_drag_lod_points(full_arr, active_drag=lod_on)
                    self.trail_artists[tag].set_data_3d(tr_draw[:, 0], tr_draw[:, 1], tr_draw[:, 2])
                    if ghost_on and vis_tag:
                        self.ghost_artists[tag].set_data_3d(tr_draw[:, 0], tr_draw[:, 1], tr_draw[:, 2])
                    elif hasattr(self, "ghost_artists") and tag in self.ghost_artists:
                        self.ghost_artists[tag].set_data_3d([], [], [])
            else:
                if draw_sig_cache.get(tag) != (0,):
                    draw_sig_cache[tag] = (0,)
                    self.trail_artists[tag].set_data_3d([], [], [])
                    if hasattr(self, "ghost_artists") and tag in self.ghost_artists:
                        self.ghost_artists[tag].set_data_3d([], [], [])
        if hasattr(self, "_robot_lines_collection") and hasattr(self, "_robot_collection_rgba") and self._robot_lines_collection.get_visible():
            self._robot_lines_collection.set_color(self._robot_collection_rgba)
        if getattr(self, "show_tcp_frame", False):
            active_tag = next((k for k in ("calc", "stm", "enc") if self.visibilities.get(k, True)), None)
            if active_tag is not None:
                q_ref = np.asarray(self.current_q[active_tag], dtype=float)
                T_end = fk_all(np.radians(q_ref))[-1]
                p0 = T_end[:3, 3]
                L = getattr(self, "tcp_frame_length", 100.0)
                if not hasattr(self, "_tcp_triad_coords"):
                    self._tcp_triad_coords = np.zeros((3, 3, 2), dtype=np.float64)
                tb = self._tcp_triad_coords
                tb[0, :, 0] = p0; tb[0, :, 1] = p0 + L * T_end[:3, 0]
                tb[1, :, 0] = p0; tb[1, :, 1] = p0 + L * T_end[:3, 1]
                tb[2, :, 0] = p0; tb[2, :, 1] = p0 + L * T_end[:3, 2]
                for art in self.tcp_frame_artists.values():
                    art.set_visible(True)
                self.tcp_frame_artists["x"].set_data_3d(tb[0, 0], tb[0, 1], tb[0, 2])
                self.tcp_frame_artists["y"].set_data_3d(tb[1, 0], tb[1, 1], tb[1, 2])
                self.tcp_frame_artists["z"].set_data_3d(tb[2, 0], tb[2, 1], tb[2, 2])
            else:
                for art in self.tcp_frame_artists.values():
                    art.set_visible(False)
                    art.set_data_3d([], [], [])
        elif hasattr(self, "tcp_frame_artists"):
            for art in self.tcp_frame_artists.values():
                art.set_visible(False)
                art.set_data_3d([], [], [])
        if getattr(self, "show_workspace_envelope", False):
            env = self.get_workspace_envelope("calc")
            if env is not None:
                x0, x1, y0, y1, z0, z1 = env
                pad = 15.0
                b_use = (x0 - pad, x1 + pad, y0 - pad, y1 + pad, z0 - pad, z1 + pad)
            else:
                b_use = (-700.0, 700.0, -700.0, 700.0, -200.0, 1000.0)
            wire = get_cached_workspace_wireframe(
                bounds=b_use,
                include_cylinder=bool(getattr(self, "show_safety_cylinder", False)),
            )
            self.envelope_artist.set_data_3d(wire[:, 0], wire[:, 1], wire[:, 2])
        if getattr(self, "show_tcp_velocity", False):
            ts_dict = getattr(self, "_trail_timestamps", {})
            for tag in ("calc", "stm", "enc"):
                art = self.tcp_velocity_artists[tag]
                tr = self.trails.get(tag, [])
                if self.visibilities.get(tag, True) and len(tr) >= 2:
                    p0 = tr[-1]
                    p_prev = tr[-2]
                    ts_list = ts_dict.get(tag, [])
                    dt_raw = (float(ts_list[-1]) - float(ts_list[-2])) if len(ts_list) >= 2 else 0.04
                    if dt_raw <= 1e-6:
                        vx, vy, vz, speed = 0.0, 0.0, 0.0, 0.0
                    else:
                        inv_dt = 1.0 / dt_raw
                        vx = (float(p0[0]) - float(p_prev[0])) * inv_dt
                        vy = (float(p0[1]) - float(p_prev[1])) * inv_dt
                        vz = (float(p0[2]) - float(p_prev[2])) * inv_dt
                        speed = math.sqrt(vx * vx + vy * vy + vz * vz)
                    scale = getattr(self, "tcp_velocity_scale", 1.0)
                    p0x, p0y, p0z = float(p0[0]), float(p0[1]), float(p0[2])
                    art.set_data_3d([p0x, p0x + vx * scale], [p0y, p0y + vy * scale], [p0z, p0z + vz * scale])
                    if getattr(self, "velocity_gradient_mode", False) and hasattr(self, "velocity_cmap"):
                        norm_speed = min(max(speed / 300.0, 0.0), 1.0)
                        art.set_color(self.velocity_cmap(norm_speed))
                    art.set_visible(True)
                else:
                    art.set_data_3d([], [], [])
                    art.set_visible(False)
        elif hasattr(self, "tcp_velocity_artists"):
            for art in self.tcp_velocity_artists.values():
                art.set_data_3d([], [], [])
                art.set_visible(False)
        if getattr(self, "show_manipulability_ellipsoid", False):
            try:
                from .trajectory_legacy import tinh_jacobian
                q_calc_arr = np.asarray(self.current_q["calc"], dtype=float)
                J = tinh_jacobian(np.radians(q_calc_arr))
                Jv = J[:3, :]
                U, S, _ = np.linalg.svd(Jv)
                p_tcp = fk_all(np.radians(q_calc_arr))[-1, :3, 3]
                scale = getattr(self, "ellipsoid_scale", 0.1)
                wire = (_ensure_geom_wire_constants() @ (U * (scale * S)).T) + p_tcp
                self.ellipsoid_artist.set_data_3d(wire[:, 0], wire[:, 1], wire[:, 2])
            except Exception:
                self.ellipsoid_artist.set_data_3d([], [], [])
        elif hasattr(self, "ellipsoid_artist"):
            self.ellipsoid_artist.set_data_3d([], [], [])
        self._refresh_curvature_heatmap_artist()
        self._refresh_speed_heatmap_artist()
        pos = {}
        for tag in ("calc", "stm", "enc"):
            if self.trails.get(tag):
                pos[tag] = self.trails[tag][-1]
            else:
                pos[tag] = self._get_cached_tcp(tag)
        pc, ps, pe = pos["calc"], pos["stm"], pos["enc"]
        dx1, dy1, dz1 = pc[0] - ps[0], pc[1] - ps[1], pc[2] - ps[2]
        d_cs = math.sqrt(dx1*dx1 + dy1*dy1 + dz1*dz1)
        dx2, dy2, dz2 = pc[0] - pe[0], pc[1] - pe[1], pc[2] - pe[2]
        d_ce = math.sqrt(dx2*dx2 + dy2*dy2 + dz2*dz2)
        dx3, dy3, dz3 = ps[0] - pe[0], ps[1] - pe[1], ps[2] - pe[2]
        d_se = math.sqrt(dx3*dx3 + dy3*dy3 + dz3*dz3)
        self._last_hud_errors = {
            "calc_stm_mm": d_cs,
            "calc_enc_mm": d_ce,
            "stm_enc_mm": d_se,
        }
        for k_stat, v_stat in (("calc_stm", d_cs), ("calc_enc", d_ce), ("stm_enc", d_se)):
            st = self._hud_stats[k_stat]
            st["n"] += 1
            st["sum"] += v_stat
            st["sq_sum"] += v_stat * v_stat
            if v_stat > st["max"]:
                st["max"] = v_stat
        if getattr(self, "show_error_hud", False) and hasattr(self, "hud_text"):
            q_key = (int(d_cs * 100), int(d_ce * 100), int(d_se * 100))
            if self._last_hud_q_key != q_key:
                self._last_hud_q_key = q_key
                txt = (
                    "ĐỘ LỆCH EUCLID TCP (mm)\n"
                    f"Lý thuyết - STM32:   {d_cs:6.3f}\n"
                    f"Lý thuyết - Encoder: {d_ce:6.3f}\n"
                    f"STM32 - Encoder:     {d_se:6.3f}"
                )
                self._last_hud_txt = txt
                self.hud_text.set_text(txt)
            self.hud_text.set_visible(True)
        elif hasattr(self, "hud_text"):
            self.hud_text.set_text("")
            self.hud_text.set_visible(False)
        for tag in ("calc", "stm", "enc"):
            vis_model = self.visibilities.get(tag, True)
            self.robot_artists[tag].set_visible(vis_model)
            self.trail_artists[tag].set_visible(vis_model and self.show_tcp_trail)
        self._restore_camera_if_drifted(saved_cam)
        if self.canvas is not None:
            now = time.perf_counter()
            throttle = self._draw_throttle_s
            if throttle <= 0.0 or (now - self._last_draw_time) >= throttle:
                self._last_draw_time = now
                if (
                    self.fast_cache is not None
                    and not getattr(self, "show_workspace_envelope", False)
                    and not getattr(self, "show_manipulability_ellipsoid", False)
                ):
                    if not self.fast_cache.render_frame():
                        self.canvas.draw_idle()
                else:
                    if self.fast_cache is not None:
                        self.fast_cache.mark_dirty()
                    self.canvas.draw_idle()
    def _get_cached_tcp(self, tag):
        q_tuple = tuple(self.current_q.get(tag, (0, 0, 0, 0, 0, 0)))
        cached = self._tcp_cache.get(tag)
        if cached is not None and cached[0] == q_tuple:
            return cached[1]
        q_arr = np.asarray(q_tuple, dtype=np.float64)[None, :]
        tcp = fk_tcp_batch(np.radians(q_arr))[0].copy()
        self._tcp_cache[tag] = (q_tuple, tcp)
        return tcp
    def get_hud_stats(self, pair=None):
        if not hasattr(self, "_hud_stats"):
            return {}
        if pair is not None:
            st = self._hud_stats.get(pair)
            if not st or st["n"] == 0:
                return {"n": 0, "mean": 0.0, "rms": 0.0, "max": 0.0}
            n = st["n"]
            return {"n": n, "mean": st["sum"] / n, "rms": math.sqrt(st["sq_sum"] / n), "max": st["max"]}
        out = {}
        for p, st in self._hud_stats.items():
            n = st["n"]
            if n == 0:
                out[p] = {"n": 0, "mean": 0.0, "rms": 0.0, "max": 0.0}
            else:
                out[p] = {"n": n, "mean": st["sum"] / n, "rms": math.sqrt(st["sq_sum"] / n), "max": st["max"]}
        return out
    def clear_trails(self):
        if hasattr(self, "_tcp_cache"):
            self._tcp_cache.clear()
        if hasattr(self, "_last_trail_ingest_sig"):
            self._last_trail_ingest_sig.clear()
        if hasattr(self, "_last_trail_draw_sig"):
            self._last_trail_draw_sig.clear()
        if getattr(self, "fast_cache", None) is not None:
            self.fast_cache.mark_dirty()
        if hasattr(self, "_pose_initialized"):
            self._pose_initialized = {"calc": False, "stm": False, "enc": False}
        if hasattr(self, "_hud_stats"):
            for st in self._hud_stats.values():
                st["n"] = 0
                st["sum"] = 0.0
                st["sq_sum"] = 0.0
                st["max"] = 0.0
        self._last_hud_q_key = None
        for tag in ("calc", "stm", "enc"):
            self.trails[tag].clear()
            if hasattr(self, "_trail_timestamps") and tag in self._trail_timestamps:
                self._trail_timestamps[tag].clear()
            self.trail_artists[tag].set_data_3d([], [], [])
            if hasattr(self, "ghost_artists") and tag in self.ghost_artists:
                self.ghost_artists[tag].set_data_3d([], [], [])
            if hasattr(self, "tcp_velocity_artists") and tag in self.tcp_velocity_artists:
                self.tcp_velocity_artists[tag].set_data_3d([], [], [])
        if hasattr(self, "ellipsoid_artist"):
            self.ellipsoid_artist.set_data_3d([], [], [])
        if hasattr(self, "curvature_collection"):
            self._last_curv_hm_sig = None
            self.curvature_collection.set_segments([])
            self.curvature_collection.set_visible(False)
        if hasattr(self, "speed_heatmap_collection"):
            self._last_speed_hm_sig = None
            self.speed_heatmap_collection.set_segments([])
            self.speed_heatmap_collection.set_visible(False)
        if getattr(self, "show_tcp_frame", False):
            for art in self.tcp_frame_artists.values():
                art.set_data_3d([], [], [])
        if getattr(self, "show_workspace_envelope", False):
            self.envelope_artist.set_data_3d([], [], [])
        if self.canvas is not None:
            self.canvas.draw_idle()
    def set_trails(self, calc_pts=None, stm_pts=None, enc_pts=None, dt_s=0.04, trail_times=None, *, calc_trail=None, stm_trail=None, enc_trail=None):
        if calc_pts is None and calc_trail is not None:
            calc_pts = calc_trail
        if stm_pts is None and stm_trail is not None:
            stm_pts = stm_trail
        if enc_pts is None and enc_trail is not None:
            enc_pts = enc_trail
        saved_cam = (self.ax.elev, self.ax.azim, self.ax.get_xlim3d(), self.ax.get_ylim3d(), self.ax.get_zlim3d())
        now_mono = time.monotonic()
        dt_step = float(dt_s)
        batch_lens = [len(p_in) for p_in in (calc_pts, stm_pts, enc_pts) if p_in is not None and len(p_in) > 0]
        max_n = max(batch_lens) if batch_lens else 0
        t_origin = now_mono - max(0, max_n - 1) * max(0.0, dt_step)
        for idx_tag, (tag, pts) in enumerate((("calc", calc_pts), ("stm", stm_pts), ("enc", enc_pts))):
            if pts is None:
                continue
            if hasattr(self, "_last_trail_ingest_sig"):
                self._last_trail_ingest_sig.pop(tag, None)
            if hasattr(self, "_last_trail_draw_sig"):
                self._last_trail_draw_sig.pop(tag, None)
            tr = self.trails[tag]
            tr.clear()
            arr = np.asarray(pts, dtype=np.float64).reshape((-1, 3))
            if not _fast_all_finite(arr):
                arr = arr[np.all(np.isfinite(arr), axis=1)]
            n_pts = len(arr)
            ts_override = self._extract_tag_timestamps(trail_times, tag, idx_tag, n_pts)
            if ts_override is not None:
                self._trail_timestamps[tag] = ts_override
            else:
                self._trail_timestamps[tag] = [t_origin + idx * dt_step for idx in range(n_pts)]
            if n_pts > 0:
                if hasattr(self, "_static_full_trails"):
                    self._static_full_trails[tag] = arr
                if isinstance(tr, _CompactTrailRing):
                    old_md = tr._min_dist_sq
                    tr._min_dist_sq = 0.0
                    tr.extend(arr.astype(np.float32))
                    tr._min_dist_sq = old_md
                else:
                    self.trails[tag] = arr.tolist()
            elif hasattr(self, "_static_full_trails"):
                self._static_full_trails.pop(tag, None)
            if len(tr) > 0:
                tr_draw = decimate_drag_lod_points(arr, active_drag=bool(getattr(self, "_drag_lod_active", False)))
                self.trail_artists[tag].set_data_3d(tr_draw[:, 0], tr_draw[:, 1], tr_draw[:, 2])
            else:
                self.trail_artists[tag].set_data_3d([], [], [])
        self._restore_camera_if_drifted(saved_cam)
        if getattr(self, "show_speed_heatmap", False) or getattr(self, "show_curvature_heatmap", False):
            self.update_pose()
            return
        if self.canvas is not None:
            self.canvas.draw_idle()
    def set_trajectory(self, calc_pts=None, stm_pts=None, enc_pts=None, dt_s=0.04, trail_times=None, *, calc_trail=None, stm_trail=None, enc_trail=None):
        self.set_trails(calc_pts=calc_pts, stm_pts=stm_pts, enc_pts=enc_pts, dt_s=dt_s, trail_times=trail_times, calc_trail=calc_trail, stm_trail=stm_trail, enc_trail=enc_trail)
    def cap_nhat_tcp(self, calc_pts=None, stm_pts=None, enc_pts=None, **kwargs):
        return self.set_trajectory(calc_pts=calc_pts, stm_pts=stm_pts, enc_pts=enc_pts, **kwargs)
    def get_tcp_distance_traveled(self, robot_type="calc"):
        tag = self._resolve_robot_tag(robot_type)
        pts = np.asarray(self.trails.get(tag, []), dtype=float)
        if len(pts) < 2:
            return 0.0
        return float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
    def get_tcp_positions(self):
        res = {}
        for tag in ("calc", "stm", "enc"):
            tcp = self._get_cached_tcp(tag)
            res[tag] = tuple(np.round(tcp, 4).tolist())
        return res
    def set_show_tcp_velocity(self, enable=True, scale=1.0):
        self.show_tcp_velocity = bool(enable)
        self.tcp_velocity_scale = max(0.01, float(scale))
        for tag, art in self.tcp_velocity_artists.items():
            art.set_visible(self.show_tcp_velocity and self.visibilities.get(tag, True))
            if not self.show_tcp_velocity:
                art.set_data_3d([], [], [])
        if self.show_tcp_velocity:
            self.update_pose()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def get_show_tcp_velocity(self):
        return (getattr(self, "show_tcp_velocity", False),
                getattr(self, "tcp_velocity_scale", 1.0))
    def set_velocity_gradient_mode(self, enable=True):
        self.velocity_gradient_mode = bool(enable)
        if getattr(self, "show_tcp_velocity", False):
            self.update_pose()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def get_velocity_gradient_mode(self):
        return bool(getattr(self, "velocity_gradient_mode", False))
    def get_tcp_velocity_vector(self, robot_type="calc", dt_s=None):
        tag = "calc" if str(robot_type).lower() in ("calc", "ly_thuyet", "theory", "1") else (
            "stm" if str(robot_type).lower() in ("stm", "xung_stm32", "pulse", "2") else "enc"
        )
        tr = self.trails.get(tag, [])
        if len(tr) < 2:
            return {"vx_mm_s": 0.0, "vy_mm_s": 0.0, "vz_mm_s": 0.0, "speed_mm_s": 0.0, "vector": (0.0, 0.0, 0.0)}
        if dt_s is None:
            ts_list = getattr(self, "_trail_timestamps", {}).get(tag, [])
            dt_eff = (float(ts_list[-1]) - float(ts_list[-2])) if len(ts_list) >= 2 else 0.04
        else:
            dt_eff = float(dt_s)
        if dt_eff <= 1e-6:
            return {"vx_mm_s": 0.0, "vy_mm_s": 0.0, "vz_mm_s": 0.0, "speed_mm_s": 0.0, "vector": (0.0, 0.0, 0.0)}
        p0 = np.asarray(tr[-1], dtype=float)
        p_prev = np.asarray(tr[-2], dtype=float)
        v = (p0 - p_prev) / dt_eff
        speed = float(np.linalg.norm(v))
        return {
            "vx_mm_s": float(v[0]),
            "vy_mm_s": float(v[1]),
            "vz_mm_s": float(v[2]),
            "speed_mm_s": speed,
            "vector": (float(v[0]), float(v[1]), float(v[2])),
        }
    def set_show_manipulability_ellipsoid(self, enable=True, scale=0.1):
        self.show_manipulability_ellipsoid = bool(enable)
        self.ellipsoid_scale = max(0.001, float(scale))
        self.ellipsoid_artist.set_visible(self.show_manipulability_ellipsoid)
        if not self.show_manipulability_ellipsoid:
            self.ellipsoid_artist.set_data_3d([], [], [])
        else:
            self.update_pose()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def get_show_manipulability_ellipsoid(self):
        return (getattr(self, "show_manipulability_ellipsoid", False),
                getattr(self, "ellipsoid_scale", 0.1))
    def get_manipulability_axes(self, robot_type="calc"):
        tag = "calc" if str(robot_type).lower() in ("calc", "ly_thuyet", "theory", "1") else (
            "stm" if str(robot_type).lower() in ("stm", "xung_stm32", "pulse", "2") else "enc"
        )
        from .trajectory_legacy import tinh_jacobian
        q_arr = np.asarray(self.current_q[tag], dtype=float)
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
            "principal_axes": U.copy(),
        }
    def _refresh_curvature_heatmap_artist(self):
        if not hasattr(self, "curvature_collection"):
            return
        if not getattr(self, "show_curvature_heatmap", False):
            self._last_curv_hm_sig = None
            self.curvature_collection.set_segments([])
            self.curvature_collection.set_visible(False)
            return
        tr = self.trails.get("calc", [])
        n_tr = len(tr)
        if not self.visibilities.get("calc", True) or n_tr < 3:
            self._last_curv_hm_sig = None
            self.curvature_collection.set_segments([])
            self.curvature_collection.set_visible(False)
            return
        last_pt = tr[-1]
        curv_sig = (n_tr, round(float(last_pt[0]), 4), round(float(last_pt[1]), 4), round(float(last_pt[2]), 4), True)
        if curv_sig != getattr(self, "_last_curv_hm_sig", None):
            self._last_curv_hm_sig = curv_sig
            if isinstance(tr, _CompactTrailRing):
                pts = tr.get_decimated_cached(max_points=160)
            else:
                pts = np.asarray(tr, dtype=np.float64)
                if len(pts) > 160:
                    pts = pts[np.linspace(0, len(pts) - 1, 160, dtype=np.intp)]
            kappa = compute_trajectory_curvature(pts)
            segments = np.stack([pts[:-1], pts[1:]], axis=1)
            vmax = max(0.005, float(np.percentile(kappa, 95)) if len(kappa) > 0 else 0.01)
            idx = np.clip((np.clip(kappa / vmax, 0.0, 1.0) * 255.0).astype(np.int32), 0, 255)
            curv_lut = _get_curvature_lut()
            if isinstance(tr, _CompactTrailRing):
                rgba_buf = tr.get_rgba_buffer(len(idx))
                colors = np.take(curv_lut, idx, axis=0, out=rgba_buf)
            else:
                colors = curv_lut[idx]
            self.curvature_collection.set_segments(segments)
            self.curvature_collection.set_color(colors)
            self.curvature_collection._proj_ver = getattr(self.curvature_collection, "_proj_ver", 0) + 1
        self.curvature_collection.set_visible(len(self.curvature_collection._segments3d) > 0)
    def _refresh_speed_heatmap_artist(self):
        if not hasattr(self, "speed_heatmap_collection"):
            return
        if not getattr(self, "show_speed_heatmap", False):
            self._last_speed_hm_sig = None
            self.speed_heatmap_collection.set_segments([])
            self.speed_heatmap_collection.set_visible(False)
            return
        spd_tag = getattr(self, "speed_heatmap_robot", "calc")
        if spd_tag not in ("calc", "stm", "enc"):
            spd_tag = "calc"
        tr_spd = self.trails.get(spd_tag, [])
        n_tr = len(tr_spd)
        if not self.visibilities.get(spd_tag, True) or n_tr < 2:
            self._last_speed_hm_sig = None
            self.speed_heatmap_collection.set_segments([])
            self.speed_heatmap_collection.set_visible(False)
            return
        last_pt = tr_spd[-1]
        vmax_cfg = getattr(self, "speed_heatmap_vmax", None)
        if n_tr > 160:
            spd_sig = (spd_tag, n_tr // 6, getattr(tr_spd, "_version", n_tr) // 6, True, vmax_cfg)
        else:
            spd_sig = (
                spd_tag,
                n_tr,
                round(float(last_pt[0]), 4),
                round(float(last_pt[1]), 4),
                round(float(last_pt[2]), 4),
                True,
                vmax_cfg,
            )
        if spd_sig != getattr(self, "_last_speed_hm_sig", None):
            self._last_speed_hm_sig = spd_sig
            ts_spd_raw = getattr(self, "_trail_timestamps", {}).get(spd_tag)
            pts_s, ts_s = _decimate_trail_with_timestamps(tr_spd, ts_spd_raw, max_points=108)
            speeds = compute_tcp_speed_profile(pts_s, timestamps=ts_s, dt_s=0.04)
            n_seg_s = len(speeds)
            if n_seg_s > 0:
                if self._speed_segs_buf is None or len(self._speed_segs_buf) < n_seg_s:
                    self._speed_segs_buf = np.empty((max(160, n_seg_s), 2, 3), dtype=np.float64)
                segs_view = self._speed_segs_buf[:n_seg_s]
                segs_view[:, 0, :] = pts_s[:-1]
                segs_view[:, 1, :] = pts_s[1:]
                if self._speed_rgba_buf is None or len(self._speed_rgba_buf) < n_seg_s:
                    self._speed_rgba_buf = np.empty((max(160, n_seg_s), 4), dtype=np.float32)
                colors_s = map_speeds_to_rgba_lut(speeds, vmax_mm_s=vmax_cfg, out=self._speed_rgba_buf[:n_seg_s])
                self.speed_heatmap_collection.set_segments(segs_view)
                self.speed_heatmap_collection.set_color(colors_s)
                self.speed_heatmap_collection._proj_ver = getattr(self.speed_heatmap_collection, "_proj_ver", 0) + 1
            else:
                self.speed_heatmap_collection.set_segments([])
        self.speed_heatmap_collection.set_visible(len(self.speed_heatmap_collection._segments3d) > 0)
    def set_show_curvature_heatmap(self, enable=True):
        self.show_curvature_heatmap = bool(enable)
        self._last_curv_hm_sig = None
        self._refresh_curvature_heatmap_artist()
        if self.canvas is not None:
            if getattr(self, "fast_cache", None) is not None and self.fast_cache.render_frame():
                return
            self.canvas.draw_idle()
    def get_show_curvature_heatmap(self):
        return bool(getattr(self, "show_curvature_heatmap", False))
    def get_curvature_values(self, robot_type="calc"):
        tag = "calc" if str(robot_type).lower() in ("calc", "ly_thuyet", "theory", "1") else (
            "stm" if str(robot_type).lower() in ("stm", "xung_stm32", "pulse", "2") else "enc"
        )
        tr = self.trails.get(tag, [])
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
    def set_show_speed_heatmap(self, enable=True, vmax_mm_s=None, robot_type="calc"):
        self.show_speed_heatmap = bool(enable)
        self.speed_heatmap_vmax = float(vmax_mm_s) if (vmax_mm_s is not None and float(vmax_mm_s) > 0.0) else None
        self.speed_heatmap_robot = self._resolve_robot_tag(robot_type) if robot_type is not None else "calc"
        self._last_speed_hm_sig = None
        self._refresh_speed_heatmap_artist()
        if self.canvas is not None:
            if getattr(self, "fast_cache", None) is not None and self.fast_cache.render_frame():
                return
            self.canvas.draw_idle()
    set_show_tcp_speed_heatmap = set_show_speed_heatmap
    def get_show_speed_heatmap(self):
        return bool(getattr(self, "show_speed_heatmap", False))
    get_show_tcp_speed_heatmap = get_show_speed_heatmap
    def get_tcp_speed_heatmap_values(self, robot_type=None, dt_s=0.04):
        tag = self._resolve_robot_tag(robot_type) if robot_type is not None else getattr(self, "speed_heatmap_robot", "calc")
        tr = self.trails.get(tag, [])
        if len(tr) < 2:
            return {
                "points_count": len(tr),
                "min_speed_mm_s": 0.0,
                "max_speed_mm_s": 0.0,
                "mean_speed_mm_s": 0.0,
                "speed_array": [],
            }
        pts = tr.to_array() if isinstance(tr, _CompactTrailRing) else np.asarray(tr, dtype=np.float64)
        ts_list = getattr(self, "_trail_timestamps", {}).get(tag)
        speeds = compute_tcp_speed_profile(pts, timestamps=ts_list, dt_s=dt_s)
        if len(speeds) == 0:
            return {
                "points_count": len(pts),
                "min_speed_mm_s": 0.0,
                "max_speed_mm_s": 0.0,
                "mean_speed_mm_s": 0.0,
                "speed_array": [],
            }
        return {
            "points_count": int(len(pts)),
            "min_speed_mm_s": float(np.min(speeds)),
            "max_speed_mm_s": float(np.max(speeds)),
            "mean_speed_mm_s": float(np.mean(speeds)),
            "speed_array": speeds.tolist(),
        }
    get_speed_heatmap_values = get_tcp_speed_heatmap_values
    def get_tcp_tracking_errors(self):
        pos = self.get_tcp_positions()
        pc, ps, pe = pos["calc"], pos["stm"], pos["enc"]
        dx1, dy1, dz1 = float(pc[0]) - float(ps[0]), float(pc[1]) - float(ps[1]), float(pc[2]) - float(ps[2])
        dx2, dy2, dz2 = float(pc[0]) - float(pe[0]), float(pc[1]) - float(pe[1]), float(pc[2]) - float(pe[2])
        dx3, dy3, dz3 = float(ps[0]) - float(pe[0]), float(ps[1]) - float(pe[1]), float(ps[2]) - float(pe[2])
        return {
            "stm_tcp_err_mm": math.sqrt(dx1 * dx1 + dy1 * dy1 + dz1 * dz1),
            "enc_tcp_err_mm": math.sqrt(dx2 * dx2 + dy2 * dy2 + dz2 * dz2),
            "stm_enc_tcp_err_mm": math.sqrt(dx3 * dx3 + dy3 * dy3 + dz3 * dz3),
        }
    def set_show_error_hud(self, enable=True):
        self.show_error_hud = bool(enable)
        if hasattr(self, "hud_text"):
            self.hud_text.set_visible(self.show_error_hud)
            if not self.show_error_hud:
                self.hud_text.set_text("")
        if self.canvas is not None:
            self.canvas.draw_idle()
    def get_show_error_hud(self):
        return getattr(self, "show_error_hud", False)
    def get_hud_errors(self):
        return getattr(self, "_last_hud_errors", {
            "calc_stm_mm": 0.0,
            "calc_enc_mm": 0.0,
            "stm_enc_mm": 0.0,
        })
    def set_draw_throttle(self, interval_s=0.03):
        self._draw_throttle_s = max(0.0, float(interval_s))
    def get_draw_throttle(self):
        return getattr(self, "_draw_throttle_s", 0.0)
    def export_tcp_trail_csv(self, robot_type, filepath):
        tag = self._resolve_robot_tag(robot_type)
        pts = np.asarray(self.trails.get(tag, []), dtype=float)
        if len(pts) < 1:
            return False
        if not _fast_all_finite(pts):
            pts = pts[np.all(np.isfinite(pts), axis=1)]
            if len(pts) < 1:
                return False
        diffs = np.diff(pts, axis=0)
        seg_lens = np.linalg.norm(diffs, axis=1) if len(pts) > 1 else np.array([])
        arc_lens = np.concatenate([[0.0], np.cumsum(seg_lens)]).reshape((-1, 1)) if len(pts) > 1 else np.zeros((1, 1))
        data = np.hstack([pts, arc_lens])
        import csv
        try:
            with open(filepath, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(["x_mm", "y_mm", "z_mm", "s_arc_mm"])
                writer.writerows(data)
            return True
        except (OSError, ValueError):
            return False
    def set_trail_max_points(self, max_points=10000):
        self._max_trail_points = max(100, int(max_points))
        if hasattr(self, "trails"):
            for tr in self.trails.values():
                if isinstance(tr, _CompactTrailRing):
                    tr.set_capacity(self._max_trail_points)
    def get_workspace_envelope(self, robot_type="calc"):
        tag = self._resolve_robot_tag(robot_type)
        tr = self.trails.get(tag)
        if isinstance(tr, _CompactTrailRing):
            b = tr.get_bounds()
            if b is not None:
                return b
        pts = np.asarray(tr or [], dtype=float)
        if len(pts) == 0:
            return None
        valid_mask = ~np.isnan(pts).any(axis=1) if pts.ndim == 2 else np.ones(len(pts), dtype=bool)
        if not np.any(valid_mask):
            return None
        v_pts = pts[valid_mask]
        min_xyz = np.min(v_pts, axis=0)
        max_xyz = np.max(v_pts, axis=0)
        return (float(min_xyz[0]), float(max_xyz[0]),
                float(min_xyz[1]), float(max_xyz[1]),
                float(min_xyz[2]), float(max_xyz[2]))
    def set_show_workspace_envelope(self, enable=True):
        self.show_workspace_envelope = bool(enable)
        self.envelope_artist.set_visible(self.show_workspace_envelope)
        if not self.show_workspace_envelope:
            self.envelope_artist.set_data_3d([], [], [])
        else:
            self.update_pose()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def get_show_workspace_envelope(self):
        return getattr(self, "show_workspace_envelope", False)
    def get_workspace_envelope_stats(self, robot_type="calc"):
        env = self.get_workspace_envelope(robot_type)
        if env is None:
            return None
        xmin, xmax, ymin, ymax, zmin, zmax = env
        dx = xmax - xmin
        dy = ymax - ymin
        dz = zmax - zmin
        vol_liters = (dx * dy * dz) * 1e-6
        return {
            "bounds": env,
            "dx_mm": float(dx),
            "dy_mm": float(dy),
            "dz_mm": float(dz),
            "volume_liters": float(vol_liters),
        }
    def set_show_ghost_trajectory(self, enable=True, alpha=0.35, lw=3.5):
        self.show_ghost_trajectory = bool(enable)
        self.ghost_alpha = float(alpha)
        self.ghost_lw = float(lw)
        if hasattr(self, "_ghost_colors_buf"):
            self._ghost_colors_buf[:, 3] = self.ghost_alpha
        for tag, art in self.ghost_artists.items():
            art.set_visible(self.show_ghost_trajectory and self.visibilities.get(tag, True))
            art.set_alpha(self.ghost_alpha)
            art.set_linewidth(self.ghost_lw)
            if not self.show_ghost_trajectory:
                art.set_data_3d([], [], [])
        if self.show_ghost_trajectory:
            self.update_pose()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def get_show_ghost_trajectory(self):
        return (getattr(self, "show_ghost_trajectory", False),
                getattr(self, "ghost_alpha", 0.35),
                getattr(self, "ghost_lw", 3.5))
    def get_ghost_deviation_stats(self):
        def _get_arr(tr):
            if hasattr(tr, "to_array"):
                return np.asarray(tr.to_array(), dtype=np.float64)
            return np.asarray(tr, dtype=np.float64)
        c_tr = _get_arr(self.trails.get("calc", []))
        s_tr = _get_arr(self.trails.get("stm", []))
        e_tr = _get_arr(self.trails.get("enc", []))
        ts_dict = getattr(self, "_trail_timestamps", {})
        c_ts = np.asarray(ts_dict.get("calc", []), dtype=np.float64).ravel()
        s_ts = np.asarray(ts_dict.get("stm", []), dtype=np.float64).ravel()
        e_ts = np.asarray(ts_dict.get("enc", []), dtype=np.float64).ravel()
        res = {
            "calc_vs_stm": {"points": 0, "current_dev_mm": 0.0, "max_dev_mm": 0.0, "mean_dev_mm": 0.0, "rms_dev_mm": 0.0},
            "calc_vs_enc": {"points": 0, "current_dev_mm": 0.0, "max_dev_mm": 0.0, "mean_dev_mm": 0.0, "rms_dev_mm": 0.0},
            "stm_vs_calc": {"points": 0, "current_dev_mm": 0.0, "max_dev_mm": 0.0, "mean_dev_mm": 0.0, "rms_dev_mm": 0.0},
            "enc_vs_calc": {"points": 0, "current_dev_mm": 0.0, "max_dev_mm": 0.0, "mean_dev_mm": 0.0, "rms_dev_mm": 0.0},
        }
        def _clean_ts(pts_arr, t_arr):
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
        def _pair_stats(ref_pts, ref_t, cmp_pts, cmp_t):
            n_min = min(len(ref_pts), len(cmp_pts))
            if n_min == 0:
                return None
            ref_u, ref_pts_u = _clean_ts(ref_pts, ref_t)
            cmp_u, cmp_pts_u = _clean_ts(cmp_pts, cmp_t)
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
        st_s = _pair_stats(c_tr, c_ts, s_tr, s_ts)
        if st_s is not None:
            res["calc_vs_stm"] = st_s
            res["stm_vs_calc"] = dict(st_s)
        st_e = _pair_stats(c_tr, c_ts, e_tr, e_ts)
        if st_e is not None:
            res["calc_vs_enc"] = st_e
            res["enc_vs_calc"] = dict(st_e)
        return res
    def export_all_models_csv(self, filepath):
        max_len = max(len(self.trails["calc"]), len(self.trails["stm"]), len(self.trails["enc"]))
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
                        tr = self.trails[tag]
                        if idx < len(tr):
                            row.extend(tr[idx][:3])
                        else:
                            row.extend([np.nan, np.nan, np.nan])
                    writer.writerow(row)
            return True
        except (OSError, ValueError):
            return False
    def set_show_tcp_frame(self, enable=True, axis_length_mm=100.0):
        self.show_tcp_frame = bool(enable)
        self.tcp_frame_length = max(10.0, float(axis_length_mm))
        for art in self.tcp_frame_artists.values():
            art.set_visible(self.show_tcp_frame)
        if not self.show_tcp_frame:
            for art in self.tcp_frame_artists.values():
                art.set_data_3d([], [], [])
        else:
            self.update_pose()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def get_show_tcp_frame(self):
        return (self.show_tcp_frame, self.tcp_frame_length)
    def get_tcp_orientation(self, robot_type="calc"):
        tag = "calc" if robot_type.lower() in ("calc", "ly_thuyet", "theory", "1") else (
            "stm" if robot_type.lower() in ("stm", "xung_stm32", "pulse", "2") else "enc"
        )
        q_arr = np.asarray(self.current_q[tag], dtype=float)
        T6 = fk_all(np.radians(q_arr))[-1]
        R = T6[:3, :3]
        cy = math.hypot(float(R[0, 0]), float(R[1, 0]))
        if cy < 1e-6:
            pitch = math.copysign(math.pi * 0.5, -float(R[2, 0]))
            yaw = 0.0
            roll = math.atan2(-float(R[1, 2]), float(R[1, 1]))
        else:
            pitch = math.atan2(-float(R[2, 0]), cy)
            roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
            yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
        return {
            "rot_matrix": R.copy(),
            "roll_deg": float(np.degrees(roll)),
            "pitch_deg": float(np.degrees(pitch)),
            "yaw_deg": float(np.degrees(yaw)),
        }
    def get_tcp_pose(self, robot_type="calc"):
        pos = self.get_tcp_positions()
        tag = "calc" if robot_type.lower() in ("calc", "ly_thuyet", "theory", "1") else (
            "stm" if robot_type.lower() in ("stm", "xung_stm32", "pulse", "2") else "enc"
        )
        p = pos[tag]
        ori = self.get_tcp_orientation(tag)
        return {
            "x_mm": float(p[0]),
            "y_mm": float(p[1]),
            "z_mm": float(p[2]),
            "roll_deg": float(ori["roll_deg"]),
            "pitch_deg": float(ori["pitch_deg"]),
            "yaw_deg": float(ori["yaw_deg"]),
        }
    def get_joint_angle_columns(self):
        return {
            tag: tuple(float(v) if math.isfinite(float(v)) else 0.0 for v in self.current_q[tag][:6])
            for tag in ("calc", "stm", "enc")
        }
    def get_formatted_joint_table(self):
        cols = self.get_joint_angle_columns()
        header = f"{'Khớp':<8}{'Lý thuyết (°)':<18}{'Xung STM32 (°)':<18}{'Encoder (°)':<18}"
        lines = [header, "-" * 62]
        for i in range(6):
            c_val = cols['calc'][i]
            s_val = cols['stm'][i]
            e_val = cols['enc'][i]
            lines.append(f"θ{i+1:<7}{c_val:+12.2f}      {s_val:+12.2f}      {e_val:+12.2f}")
        return "\n".join(lines)
    def close(self):
        self._cancel_drag_lod_timer()
        if hasattr(self, "_static_full_trails"):
            self._static_full_trails.clear()
        if hasattr(self, "trails"):
            for tag in self.trails:
                self.trails[tag].clear()
        if hasattr(self, "_tcp_cache"):
            self._tcp_cache.clear()
        if getattr(self, "fast_cache", None) is not None:
            try:
                self.fast_cache.close()
            except Exception:
                pass
            self.fast_cache = None
        _teardown_mpl_tk_widgets(
            getattr(self, "canvas", None),
            getattr(self, "toolbar", None),
            getattr(self, "_cb_cids", None),
            ax3d=getattr(self, "ax", None),
        )
        self.toolbar = None
        self.canvas = None
        try:
            if getattr(self, "ax", None) is not None:
                self.ax.cla()
        except Exception:
            pass
        _close_mpl_figure(getattr(self, "fig", None))
        gc.collect(0)
    def destroy_view(self):
        self.close()
    def dong(self):
        self.close()
def align_series_to_time(times, values, src_times=None, cols=None, out=None):
    if values is None or times is None:
        return None
    t = times if (isinstance(times, np.ndarray) and times.dtype == np.float64 and times.ndim == 1) else _sanitize_monotonic_time(np.asarray(times, dtype=np.float64).ravel())
    n = len(t)
    if n == 0:
        return None
    if cols is not None:
        if isinstance(values, np.ndarray) and values.dtype == np.float64 and values.ndim == 2 and values.shape[1] == cols:
            arr = values
        else:
            try:
                arr = np.asarray(values, dtype=np.float64).reshape((-1, cols))
            except (ValueError, TypeError):
                return None
    else:
        arr = values if (isinstance(values, np.ndarray) and values.dtype == np.float64) else np.asarray(values, dtype=np.float64)
        if arr.ndim == 1:
            arr = arr[:, None]
    m = len(arr)
    if m == 0:
        return None
    if src_times is None and m == n:
        return arr
    if m < 2 or n < 2:
        return None
    m_orig = m
    nan_t_spans = []
    nan_pos_spans = []
    ts_v = None
    if src_times is not None:
        ts_cand = np.asarray(src_times, dtype=np.float64).ravel()
        if len(ts_cand) == m_orig:
            ts_v = ts_cand
    if not _fast_all_finite(arr) or (ts_v is not None and not _fast_all_finite(ts_v)):
        valid_r = np.all(np.isfinite(arr), axis=1)
        if ts_v is not None:
            valid_r = valid_r & np.isfinite(ts_v)
        if np.count_nonzero(valid_r) >= 2:
            invalid_idx = np.flatnonzero(~valid_r)
            if len(invalid_idx) > 0:
                valid_idx = np.flatnonzero(valid_r)
                if ts_v is not None:
                    t_v = ts_v[valid_idx]
                    for bad_i in invalid_idx:
                        pos_v = int(np.searchsorted(valid_idx, bad_i))
                        t_lo = float(t_v[pos_v - 1]) if pos_v > 0 else float(ts_v[bad_i])
                        t_hi = float(t_v[pos_v]) if pos_v < len(valid_idx) else float(ts_v[bad_i])
                        nan_t_spans.append((t_lo, t_hi, pos_v == 0, pos_v == len(valid_idx)))
                else:
                    span_den = float(max(1, m_orig - 1))
                    for bad_i in invalid_idx:
                        pos_v = int(np.searchsorted(valid_idx, bad_i))
                        u_lo = (float(valid_idx[pos_v - 1]) / span_den) if pos_v > 0 else 0.0
                        u_hi = (float(valid_idx[pos_v]) / span_den) if pos_v < len(valid_idx) else 1.0
                        nan_pos_spans.append((u_lo, u_hi, pos_v == 0, pos_v == len(valid_idx)))
            if ts_v is not None:
                src_times = ts_v[valid_r]
            arr = arr[valid_r]
            m = len(arr)
        else:
            d_nan = arr.shape[1]
            if out is None or out.shape != (n, d_nan):
                out = np.full((n, d_nan), np.nan, dtype=np.float64)
            else:
                out.fill(np.nan)
            return out
    d = arr.shape[1]
    if out is None or out.shape != (n, d):
        out = np.empty((n, d), dtype=np.float64)
    if src_times is not None:
        ts_raw = np.asarray(src_times, dtype=np.float64).ravel()
        if len(ts_raw) == m:
            ts = _sanitize_monotonic_time(ts_raw)
            idx = np.clip(np.searchsorted(ts, t, side="right") - 1, 0, m - 2)
            dt_ts = ts[idx + 1] - ts[idx]
            denom = np.maximum(dt_ts, 1e-12)
            frac = np.clip((t - ts[idx]) / denom, 0.0, 1.0)[:, None]
            np.subtract(arr[idx + 1], arr[idx], out=out)
            out *= frac
            out += arr[idx]
            dt_all_ts = np.diff(ts)
            pos_dt_ts = dt_all_ts[dt_all_ts > 1e-9]
            if len(pos_dt_ts) >= 2:
                eff_gap_ts = max(0.045, 2.5 * float(np.median(pos_dt_ts)))
                gap_mask = (dt_ts > eff_gap_ts) & (t > (ts[idx] + 1e-9)) & (t < (ts[idx + 1] - 1e-9))
                if np.any(gap_mask):
                    out[gap_mask] = np.nan
                tail_hold_tol = max(0.25, 4.0 * eff_gap_ts)
                if float(t[-1]) > float(ts[-1]) + tail_hold_tol:
                    out[t > (float(ts[-1]) + eff_gap_ts)] = np.nan
            if nan_t_spans:
                for t_lo, t_hi, at_start, at_end in nan_t_spans:
                    if at_start:
                        out[t < t_hi - 1e-9] = np.nan
                    elif at_end:
                        out[t > t_lo + 1e-9] = np.nan
                    else:
                        out[(t > t_lo + 1e-9) & (t < t_hi - 1e-9)] = np.nan
            return out
    span = float(t[-1] - t[0])
    if span > 1e-12:
        pos = (t - t[0]) * ((m - 1) / span)
        np.clip(pos, 0.0, float(m - 1), out=pos)
    else:
        pos = np.linspace(0.0, float(m - 1), n)
    idx = np.minimum(pos.astype(np.intp), m - 2)
    frac = (pos - idx)[:, None]
    np.subtract(arr[idx + 1], arr[idx], out=out)
    out *= frac
    out += arr[idx]
    if nan_pos_spans:
        u_out = ((t - t[0]) / span) if span > 1e-12 else np.linspace(0.0, 1.0, n)
        for u_lo, u_hi, at_start, at_end in nan_pos_spans:
            if at_start:
                out[u_out < u_hi - 1e-9] = np.nan
            elif at_end:
                out[u_out > u_lo + 1e-9] = np.nan
            else:
                out[(u_out > u_lo + 1e-9) & (u_out < u_hi - 1e-9)] = np.nan
    return out
def align_joint_series_to_time(times, q_series, src_times=None, out=None):
    return align_series_to_time(times, q_series, src_times=src_times, cols=6, out=out)
MIN_Y_SPAN_ANGLE_DEG = 2.0
MIN_Y_SPAN_XYZ_MM = 4.0
MIN_Y_SPAN_VELOCITY = 4.0
MIN_Y_SPAN_ACCEL = 20.0
def _configure_2d_axis_plain_no_offset(ax):
    if ax is None:
        return
    try:
        ax.ticklabel_format(axis="both", style="plain", useOffset=False)
    except Exception:
        pass
    for axis_obj in (getattr(ax, "xaxis", None), getattr(ax, "yaxis", None)):
        if axis_obj is None:
            continue
        try:
            fmt = axis_obj.get_major_formatter()
            if hasattr(fmt, "set_useOffset"):
                fmt.set_useOffset(False)
            if hasattr(fmt, "set_scientific"):
                fmt.set_scientific(False)
        except Exception:
            pass
def _compute_visible_lines_yrange(ax):
    y_lo = math.inf
    y_hi = -math.inf
    if ax is None:
        return y_lo, y_hi
    for ln in getattr(ax, "lines", ()):
        if not ln.get_visible():
            continue
        yd = ln.get_ydata(orig=False)
        if yd is None or len(yd) == 0:
            continue
        arr = yd if (isinstance(yd, np.ndarray) and yd.dtype.kind in ("f", "i", "u")) else np.asarray(yd, dtype=np.float64)
        fin = arr if _fast_all_finite(arr) else arr[np.isfinite(arr)]
        if len(fin) == 0:
            continue
        lo_v = float(np.min(fin))
        hi_v = float(np.max(fin))
        if lo_v < y_lo:
            y_lo = lo_v
        if hi_v > y_hi:
            y_hi = hi_v
    return y_lo, y_hi
def _compute_padded_ylim_with_floor(y_lo, y_hi, min_span, pad_ratio=0.05):
    span_d = max(0.0, float(y_hi) - float(y_lo))
    pad_y = float(pad_ratio) * span_d
    tgt_y0 = float(y_lo) - pad_y
    tgt_y1 = float(y_hi) + pad_y
    eff_min = float(min_span) if (min_span is not None and float(min_span) > 0.0) else 0.0
    if (tgt_y1 - tgt_y0) < eff_min:
        cy = 0.5 * (float(y_lo) + float(y_hi))
        half_s = 0.5 * eff_min
        tgt_y0 = cy - half_s
        tgt_y1 = cy + half_s
    elif (tgt_y1 - tgt_y0) <= 1e-12:
        cy = 0.5 * (float(y_lo) + float(y_hi))
        tgt_y0 = cy - 1.0
        tgt_y1 = cy + 1.0
    return tgt_y0, tgt_y1
def _autoscale_2d_y_with_floor(ax, min_span, pad_ratio=0.05):
    if ax is None:
        return False
    _configure_2d_axis_plain_no_offset(ax)
    y_lo, y_hi = _compute_visible_lines_yrange(ax)
    if y_lo <= y_hi and math.isfinite(y_lo) and math.isfinite(y_hi):
        tgt_y0, tgt_y1 = _compute_padded_ylim_with_floor(y_lo, y_hi, min_span, pad_ratio=pad_ratio)
        ax.set_ylim(tgt_y0, tgt_y1, auto=None)
        return True
    ax.relim(visible_only=True)
    ax.autoscale_view(scalex=False, scaley=True)
    cur_y0, cur_y1 = ax.get_ylim()
    eff_min = float(min_span) if (min_span is not None and float(min_span) > 0.0) else 0.0
    if eff_min > 0.0 and abs(cur_y1 - cur_y0) < eff_min:
        cy = 0.5 * (cur_y0 + cur_y1)
        half_s = 0.5 * eff_min
        if cur_y1 >= cur_y0:
            ax.set_ylim(cy - half_s, cy + half_s, auto=None)
        else:
            ax.set_ylim(cy + half_s, cy - half_s, auto=None)
    return True
MoPhong3D = CuaSoRobot3D
def _resolve_effective_dpi(master, dpi=None):
    if dpi is not None:
        try:
            return max(96.0, min(144.0, float(dpi)))
        except Exception:
            return 100.0
    if master is not None:
        try:
            fpix = float(master.winfo_fpixels("1i"))
            if math.isfinite(fpix) and fpix > 0.0:
                return max(96.0, min(144.0, fpix))
        except Exception:
            pass
    return 100.0
def _fig_font_scale(fig):
    try:
        return max(0.58, min(1.0, float(fig.get_figwidth()) / 11.4, float(fig.get_figheight()) / 5.6))
    except Exception:
        return 1.0
def _style_matlab_axes(ax, fs=None):
    try:
        s = _fig_font_scale(ax.figure) if fs is None else float(fs)
        ax.set_facecolor("#FFFFFF")
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
        for sp_k in ("left", "bottom"):
            ax.spines[sp_k].set_visible(True)
            ax.spines[sp_k].set_color("#CBD5E1")
            ax.spines[sp_k].set_linewidth(0.9)
        ax.minorticks_on()
        ax.grid(True, which="major", color="#E2E8F0", linestyle="-", linewidth=0.75, alpha=0.85)
        ax.grid(True, which="minor", color="#F1F5F9", linestyle="-", linewidth=0.5, alpha=0.75)
        ax.tick_params(axis="both", which="major", labelsize=8.2 * s, colors="#475569", length=3.5)
        ax.tick_params(axis="both", which="minor", length=0)
    except Exception:
        pass
def _make_header_strip_legend(ax, *, ncol=3, fontsize=7.2, handles=None, labels=None):
    s = _fig_font_scale(ax.figure)
    kw = dict(
        loc="lower right",
        bbox_to_anchor=(1.0, 1.01),
        ncol=ncol,
        fontsize=float(fontsize) * s,
        borderaxespad=0.1,
        borderpad=0.22,
        handlelength=1.0,
        handletextpad=0.30,
        columnspacing=0.45,
        frameon=True,
        fancybox=True,
        facecolor="#FFFFFF",
        edgecolor="#CBD5E1",
        framealpha=0.92,
    )
    if handles is not None and labels is not None:
        return ax.legend(handles, labels, **kw)
    return ax.legend(**kw)
class DoThiKhop:
    def __init__(self, che_do="vi_tri", master=None, figsize=(12, 8), dpi=None):
        self.che_do = che_do
        self.master = master
        self._last_data = None
        self._last_time_axes = (None, None)
        from matplotlib.figure import Figure
        eff_dpi = _resolve_effective_dpi(master, dpi=dpi)
        eff_figsize = (float(figsize[0]) * (100.0 / eff_dpi), float(figsize[1]) * (100.0 / eff_dpi)) if (master is not None and eff_dpi > 100.0) else figsize
        self.fig = Figure(figsize=eff_figsize, dpi=eff_dpi)
        self.fig.patch.set_facecolor("#F8FAFC")
        fs_k = _fig_font_scale(self.fig)
        self.fig.subplots_adjust(left=0.088, right=0.985, top=0.84, bottom=0.135, hspace=0.52, wspace=0.28)
        y_label = _MODE_TITLES.get(che_do, "Góc khớp (độ)")
        self._suptitle_text = self.fig.suptitle(
            _FIG_SUPTITLES.get(che_do, f"ĐỒ THỊ KHÔNG GIAN KHỚP · {y_label.upper()}"),
            fontsize=11.0 * fs_k, fontweight="bold", color="#0F172A",
        )
        self.motion_mode_info = None
        self._mode_badge_text = ""
        self._mode_badge_artist = self.fig.text(0.5, 0.925, "", ha="center", va="top", fontsize=8.0 * fs_k, color="#0f766e", fontweight="bold")
        self._empty_notice_artist = self.fig.text(0.5, 0.5, "", ha="center", va="center", fontsize=11, fontweight="bold", color="#64748B", visible=False)
        self._force_reset_ylim_once = False
        try:
            _orig_sf_khop = self.fig.savefig
            def _wrapped_sf_khop(*args, **kwargs):
                _h_saved = []
                for _ax_h in getattr(self, "axes", ()):
                    for _ha in getattr(_ax_h, "_hover_cursor_artists", ()):
                        if hasattr(_ha, "set_visible"):
                            _h_saved.append((_ha, bool(_ha.get_visible())))
                            _ha.set_visible(False)
                try:
                    return _orig_sf_khop(*args, **kwargs)
                finally:
                    for _ha, _hv in _h_saved:
                        _ha.set_visible(_hv)
            self.fig.savefig = _wrapped_sf_khop
        except Exception:
            pass
        self.axes = []
        self.lines = {}
        self.raw_lines = []
        for i in range(6):
            ax = self.fig.add_subplot(2, 3, i + 1)
            ax.set_title(f"K{i+1} (θ{i+1})", loc="left", pad=5, fontsize=9.5 * fs_k, fontweight="bold", color="#1E293B")
            ax.set_xlabel("Thời gian (s)", fontsize=8.8 * fs_k, color="#334155")
            ax.set_ylabel(y_label, fontsize=8.8 * fs_k, color="#334155")
            _style_matlab_axes(ax, fs=fs_k)
            _configure_2d_axis_plain_no_offset(ax)
            l_calc, = ax.plot([], [], color="#2563EB", lw=1.85, antialiased=True, label="Lý thuyết")
            l_stm, = ax.plot([], [], color="#059669", lw=1.65, linestyle="--", antialiased=True, label="STM32")
            l_enc, = ax.plot([], [], color="#EA580C", lw=1.60, linestyle=":", antialiased=True, label="Encoder")
            l_raw, = ax.plot([], [], color="#64748B", lw=1.2, linestyle="-.", alpha=0.78, antialiased=True, label="_nolegend_")
            l_raw.set_visible(False)
            _make_header_strip_legend(ax, ncol=3, fontsize=7.2)
            self.axes.append(ax)
            self.lines[i] = {"calc": l_calc, "stm": l_stm, "enc": l_enc}
            self.raw_lines.append(l_raw)
        self._ylabel_artists = [ax.yaxis.label for ax in self.axes]
        self._grid_positions = [ax.get_position().frozen() for ax in self.axes]
        self.selected_joint = "all"
        self.combine_axes = False
        self._syncing_combined_limits = False
        for ax in self.axes:
            try:
                ax.callbacks.connect("xlim_changed", self._on_combined_xlim_changed)
                ax.callbacks.connect("ylim_changed", self._on_combined_ylim_changed)
            except Exception:
                pass
        self.t_end_limit = None
        self._stream_plot_frozen = False
        self.subplot_visible = [True] * 6
        self.show_legend = True
        self.line_visible = {"calc": True, "stm": True, "enc": True}
        self.single_line_visible = {i: {"calc": True, "stm": True, "enc": True} for i in range(6)}
        self._time_window = None
        self._custom_time_window = None
        self._user_view_locked = False
        self._stream_plot_frozen = False
        self._explicit_stream_freeze = False
        self._auto_limits = {i: (self.axes[i].get_xlim(), self.axes[i].get_ylim()) for i in range(6)}
        self._t_cache = None
        self.display_space = "rpy" if str(self.che_do).strip().lower() in ("rpy", "orientation", "huong") else "xyz"
        self.canvas = None
        self.toolbar = None
        self.fast_caches = []
        self._chrome_dirty = True
        self._cb_cids = []
        if master is not None:
            from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
            from .views import FastBlitAxisCache
            self.canvas = FigureCanvasTkAgg(self.fig, master=master)
            self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=(14, 14), pady=(2, 2))
            self.toolbar = NavigationToolbar2Tk(self.canvas, master)
            try:
                def _wrapped_tb_home(*_a, **_kw):
                    self.reset_time_window()
                    return None
                self.toolbar.home = _wrapped_tb_home
            except Exception:
                pass
            self.fast_caches = [
                FastBlitAxisCache(self.axes[i], self.canvas, [*self.lines[i].values(), self.raw_lines[i]])
                for i in range(6)
            ]
            try:
                self._cb_cids.append(self.canvas.mpl_connect("scroll_event", self._on_scroll_2d))
                self._cb_cids.append(self.canvas.mpl_connect("button_release_event", self._on_mouse_release_2d))
                self._cb_cids.append(self.canvas.mpl_connect("button_press_event", self._on_dblclick_2d))
            except Exception:
                pass
            self.canvas.draw_idle()
    def _on_dblclick_2d(self, event):
        if not getattr(event, "dblclick", False) or getattr(event, "button", 1) != 1:
            return
        if self.toolbar is not None and getattr(self.toolbar, "mode", ""):
            return
        ax = getattr(event, "inaxes", None)
        if ax not in self.axes:
            return
        idx = self.axes.index(ax)
        any_zoomed = (
            bool(getattr(self, "_user_view_locked", False))
            or (getattr(self, "_custom_time_window", None) is not None)
            or any(self._is_axis_user_zoomed(j) for j in range(len(self.axes)) if self.subplot_visible[j])
        )
        if any_zoomed:
            self.reset_time_window()
            return
        if getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined":
            return
        if self.selected_joint == idx:
            self.set_selected_joint("all")
        else:
            self.set_selected_joint(idx)
    _COMBINED_JOINT_COLORS = ("#2563EB", "#DC2626", "#059669", "#D97706", "#7C3AED", "#0891B2")
    _DEFAULT_SOURCE_COLORS = {"calc": "#2563EB", "stm": "#059669", "enc": "#EA580C"}
    _DEFAULT_SOURCE_LABELS = {"calc": "Lý thuyết", "stm": "STM32", "enc": "Encoder"}
    def _get_min_y_span(self):
        m = str(getattr(self, "che_do", "vi_tri") or "vi_tri").strip().lower()
        if m == "gia_toc":
            return MIN_Y_SPAN_ACCEL
        if m == "van_toc":
            return MIN_Y_SPAN_VELOCITY
        return MIN_Y_SPAN_ANGLE_DEG
    def _primary_visible_axis_index(self):
        vis_list = getattr(self, "subplot_visible", None)
        if vis_list:
            for idx, is_vis in enumerate(vis_list):
                if is_vis:
                    return idx
        return 0
    def _restore_axes_decorations(self, combined=False):
        y_label = _MODE_TITLES.get(self.che_do, "Góc khớp (độ)")
        primary_idx = self._primary_visible_axis_index() if combined else -1
        for i in range(6):
            if combined:
                jc = self._COMBINED_JOINT_COLORS[i]
                self.lines[i]["calc"].set_color(jc)
                self.lines[i]["calc"].set_linestyle("-")
                self.lines[i]["calc"].set_label(f"Khớp {i+1} (Lý thuyết)")
                self.lines[i]["stm"].set_color(jc)
                self.lines[i]["stm"].set_linestyle("--")
                self.lines[i]["stm"].set_label(f"Khớp {i+1} (STM32)")
                self.lines[i]["enc"].set_color(jc)
                self.lines[i]["enc"].set_linestyle(":")
                self.lines[i]["enc"].set_label(f"Khớp {i+1} (Encoder)")
            else:
                for tag in ("calc", "stm", "enc"):
                    self.lines[i][tag].set_color(self._DEFAULT_SOURCE_COLORS[tag])
                    self.lines[i][tag].set_label(self._DEFAULT_SOURCE_LABELS[tag])
                self.lines[i]["calc"].set_linestyle("-")
                self.lines[i]["stm"].set_linestyle("--")
                self.lines[i]["enc"].set_linestyle(":")
        bg_idx = -1
        if combined:
            vis_list_c = [j for j in range(6) if self.subplot_visible[j]]
            if vis_list_c:
                bg_idx = vis_list_c[-1] if len(vis_list_c) > 1 else vis_list_c[0]
        for i, ax in enumerate(self.axes):
            if combined and i != primary_idx:
                ax.set_zorder(1 if i == bg_idx else 2)
                ax.set_navigate(False)
                ax.patch.set_visible(i == bg_idx)
                if i == bg_idx:
                    ax.set_facecolor("#FFFFFF")
                ax.grid(False)
                ax.set_title("")
                ax.set_xlabel("")
                ax.set_ylabel("")
                ax.tick_params(left=False, bottom=False, labelleft=False, labelbottom=False)
                for sp in ax.spines.values():
                    sp.set_visible(False)
                leg = ax.get_legend()
                if leg is not None:
                    leg.set_visible(False)
            else:
                ax.set_zorder(10 if combined else 1)
                ax.set_navigate(True)
                ax.patch.set_visible((not combined) or (i == bg_idx))
                _style_matlab_axes(ax)
                if combined and i != bg_idx:
                    ax.patch.set_visible(False)
                n_vis_cur = sum(1 for _v in getattr(self, "subplot_visible", [True] * 6) if _v)
                use_short_t = (not combined) and (n_vis_cur in (3, 5, 6))
                ax.set_title(
                    "Gộp cả 6 khớp (θ1..θ6)" if combined else (f"K{i+1} (θ{i+1})" if use_short_t else f"Khớp {i+1} (θ{i+1})"),
                    loc="left", pad=6, fontsize=(9.5 if use_short_t else 10), fontweight="bold", color="#1E293B",
                )
                ax.set_xlabel("Thời gian (s)", fontsize=9.5, color="#334155")
                ax.set_ylabel(y_label, fontsize=9.5, color="#334155")
                ax.tick_params(left=True, bottom=True, labelleft=True, labelbottom=True)
                _configure_2d_axis_plain_no_offset(ax)
                if combined:
                    handles = []
                    labels = []
                    comb_keys = []
                    for j in range(6):
                        if not getattr(self, "subplot_visible", [True] * 6)[j]:
                            continue
                        for tag in ("calc", "stm", "enc"):
                            ln = self.lines[j][tag]
                            handles.append(ln)
                            labels.append(ln.get_label())
                            comb_keys.append((j, tag))
                    leg = ax.legend(
                        handles, labels, fontsize=7.5, loc="upper right", ncol=3,
                        frameon=True, fancybox=True, facecolor="#FFFFFF", edgecolor="#CBD5E1", framealpha=0.92,
                    ) if handles else ax.legend(fontsize=7.5, loc="upper right", ncol=3)
                    ax._combined_legend_keys = comb_keys
                    if leg is not None and comb_keys:
                        l_handles = getattr(leg, "legend_handles", None)
                        if l_handles is None:
                            l_handles = getattr(leg, "legendHandles", [])
                        l_texts = leg.get_texts()
                        for idx_k, (kj, ktag) in enumerate(comb_keys):
                            a_v = 1.0 if self.single_line_visible[kj].get(ktag, True) else 0.25
                            if idx_k < len(l_handles):
                                try:
                                    l_handles[idx_k].set_alpha(a_v)
                                except Exception:
                                    pass
                            if idx_k < len(l_texts):
                                try:
                                    l_texts[idx_k].set_alpha(a_v)
                                except Exception:
                                    pass
                else:
                    ax._combined_legend_keys = None
                    leg = _make_header_strip_legend(ax, ncol=3, fontsize=7.4)
                if leg is not None:
                    leg.set_visible(bool(getattr(self, "show_legend", True)))
    def _sync_combined_ylim(self):
        y_min = float("inf")
        y_max = float("-inf")
        x_min = float("inf")
        x_max = float("-inf")
        for i in range(6):
            if not self.subplot_visible[i]:
                continue
            for tag in ("calc", "stm", "enc"):
                ln = self.lines[i][tag]
                if ln.get_visible() and self.single_line_visible[i].get(tag, True):
                    xd = ln.get_xdata()
                    if xd is not None and len(xd) > 0:
                        arr_x = np.asarray(xd, dtype=np.float64)
                        fin_x = arr_x[np.isfinite(arr_x)]
                        if len(fin_x) > 0:
                            xlo = float(np.min(fin_x))
                            xhi = float(np.max(fin_x))
                            if xlo < x_min:
                                x_min = xlo
                            if xhi > x_max:
                                x_max = xhi
                    yd = ln.get_ydata()
                    if yd is not None and len(yd) > 0:
                        arr_y = np.asarray(yd, dtype=np.float64)
                        fin = arr_y[np.isfinite(arr_y)]
                        if len(fin) > 0:
                            lo = float(np.min(fin))
                            hi = float(np.max(fin))
                            if lo < y_min:
                                y_min = lo
                            if hi > y_max:
                                y_max = hi
        primary_idx = self._primary_visible_axis_index()
        xl = self.axes[primary_idx].get_xlim()
        if math.isfinite(y_min) and math.isfinite(y_max):
            yl0, yl1 = _compute_padded_ylim_with_floor(
                y_min, y_max, self._get_min_y_span(), pad_ratio=0.06
            )
            yl = (yl0, yl1 + 0.22 * max(1e-6, yl1 - yl0))
            self._syncing_combined_limits = True
            try:
                for i, ax in enumerate(self.axes):
                    ax.set_xlim(xl)
                    ax.set_ylim(yl)
                    self._auto_limits[i] = (xl, yl)
            finally:
                self._syncing_combined_limits = False
    def _on_combined_xlim_changed(self, src_ax):
        if getattr(self, "_syncing_combined_limits", False):
            return
        if not (getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined"):
            return
        new_xl = src_ax.get_xlim()
        self._syncing_combined_limits = True
        try:
            for ax in self.axes:
                if ax is not src_ax and not self._pair_matches(ax.get_xlim(), new_xl):
                    ax.set_xlim(new_xl)
        finally:
            self._syncing_combined_limits = False
    def _on_combined_ylim_changed(self, src_ax):
        if getattr(self, "_syncing_combined_limits", False):
            return
        if not (getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined"):
            return
        new_yl = src_ax.get_ylim()
        self._syncing_combined_limits = True
        try:
            for ax in self.axes:
                if ax is not src_ax and not self._pair_matches(ax.get_ylim(), new_yl):
                    ax.set_ylim(new_yl)
        finally:
            self._syncing_combined_limits = False
    def _propagate_combined_limits_from(self, src_ax=None):
        if not (getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined"):
            return
        ref_ax = src_ax if src_ax in self.axes else self.axes[0]
        xl = ref_ax.get_xlim()
        yl = ref_ax.get_ylim()
        self._syncing_combined_limits = True
        try:
            for ax in self.axes:
                if not self._pair_matches(ax.get_xlim(), xl):
                    ax.set_xlim(xl)
                if not self._pair_matches(ax.get_ylim(), yl):
                    ax.set_ylim(yl)
        finally:
            self._syncing_combined_limits = False
    def _update_empty_notice(self):
        notice = getattr(self, "_empty_notice_artist", None)
        if notice is None:
            return
        any_vis = any(bool(v) for v in getattr(self, "subplot_visible", ()))
        if not any_vis:
            notice.set_text("Đang ẩn tất cả đồ thị khớp — bấm nút K1..K6 hoặc [Hiện hết] phía trên để bật lại.")
            notice.set_visible(True)
        else:
            notice.set_visible(False)
    def reflow_visible_axes(self):
        self._update_empty_notice()
        if getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined":
            return
        vis_indices = [i for i in range(6) if i < len(self.axes) and self.subplot_visible[i]]
        n = len(vis_indices)
        if n > 0:
            from matplotlib.gridspec import GridSpec
            fs = _fig_font_scale(self.fig)
            if getattr(self, "_suptitle_text", None) is not None:
                self._suptitle_text.set_fontsize(11.0 * fs)
            gs = GridSpec(2, 6, figure=self.fig, left=0.088, right=0.985, top=0.84, bottom=0.135, hspace=0.52, wspace=0.55)
            if n == 1:
                slots = [gs[:, :]]
                bottom_row_pos = {0}
                left_col_pos = {0}
            elif n == 2:
                slots = [gs[:, 0:3], gs[:, 3:6]]
                bottom_row_pos = {0, 1}
                left_col_pos = {0}
            elif n == 3:
                slots = [gs[:, 0:2], gs[:, 2:4], gs[:, 4:6]]
                bottom_row_pos = {0, 1, 2}
                left_col_pos = {0}
            elif n == 4:
                slots = [gs[0, 0:3], gs[0, 3:6], gs[1, 0:3], gs[1, 3:6]]
                bottom_row_pos = {2, 3}
                left_col_pos = {0, 2}
            elif n == 5:
                slots = [gs[0, 0:2], gs[0, 2:4], gs[0, 4:6], gs[1, 0:3], gs[1, 3:6]]
                bottom_row_pos = {3, 4}
                left_col_pos = {0, 3}
            else:
                slots = [gs[0, 0:2], gs[0, 2:4], gs[0, 4:6], gs[1, 0:2], gs[1, 2:4], gs[1, 4:6]]
                bottom_row_pos = {3, 4, 5}
                left_col_pos = {0, 3}
            use_short_title = n in (3, 5, 6)
            y_label_cur = _MODE_TITLES.get(self.che_do, "Góc khớp (độ)")
            for pos_i, (idx_j, slot) in enumerate(zip(vis_indices, slots)):
                ax = self.axes[idx_j]
                try:
                    ax.set_subplotspec(slot)
                except Exception:
                    pass
                ax.set_position(slot.get_position(self.fig))
                _style_matlab_axes(ax, fs=fs)
                ax.set_title(
                    f"K{idx_j+1} (θ{idx_j+1})" if use_short_title else f"Khớp {idx_j+1} (θ{idx_j+1})",
                    loc="left", pad=5, fontsize=(9.5 if use_short_title else 10.0) * fs, fontweight="bold", color="#1E293B",
                )
                is_bot = pos_i in bottom_row_pos
                ax.set_xlabel("Thời gian (s)" if is_bot else "", fontsize=8.8 * fs, color="#334155")
                ax.set_ylabel(y_label_cur if (pos_i in left_col_pos) else "", fontsize=8.8 * fs, color="#334155")
                ax.tick_params(axis="x", which="major", labelbottom=is_bot, labelsize=8.2 * fs)
                ax.tick_params(axis="y", which="major", labelsize=8.2 * fs)
                leg_j = ax.get_legend()
                leg_vis_j = bool(leg_j.get_visible()) if leg_j is not None else bool(getattr(self, "show_legend", True))
                leg_new = _make_header_strip_legend(ax, ncol=3, fontsize=7.2)
                if leg_new is not None:
                    leg_new.set_visible(leg_vis_j)
        self._chrome_dirty = True
        for _fc in getattr(self, "fast_caches", ()):
            if hasattr(_fc, "mark_dirty"):
                _fc.mark_dirty()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def set_selected_joint(self, sel="all"):
        was_combined = bool(getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined")
        full_box = [0.068, 0.11, 0.917, 0.75]
        s_norm = str(sel).strip().lower() if sel is not None else "all"
        if sel is None or s_norm in ("all", "tat_ca", "tất cả", "tất cả 6 khớp", "6 khớp", "luoi", "grid"):
            self.selected_joint = "all"
            self.combine_axes = False
            if was_combined:
                self._force_reset_ylim_once = True
            self._restore_axes_decorations(combined=False)
            for i, ax in enumerate(self.axes):
                self.subplot_visible[i] = True
                ax.set_visible(True)
            self.reflow_visible_axes()
        elif s_norm in ("combined", "gop", "gộp", "gộp 6 khớp", "1 trục"):
            self.selected_joint = "combined"
            self.combine_axes = True
            for i, ax in enumerate(self.axes):
                ax.set_position(full_box)
                self.subplot_visible[i] = True
                ax.set_visible(True)
            self._update_empty_notice()
            self._restore_axes_decorations(combined=True)
            self._sync_combined_ylim()
        else:
            s_txt = str(sel).strip().upper().replace("KHỚP", "").replace("KHOP", "").replace("K", "").strip()
            try:
                idx = int(sel) if isinstance(sel, int) and 0 <= sel <= 5 else (int(s_txt) - 1 if 1 <= int(s_txt) <= 6 else int(s_txt))
            except (ValueError, TypeError):
                idx = 0
            idx = max(0, min(5, idx))
            self.selected_joint = idx
            self.combine_axes = False
            if was_combined:
                self._force_reset_ylim_once = True
            self._restore_axes_decorations(combined=False)
            for i, ax in enumerate(self.axes):
                vis = (i == idx)
                self.subplot_visible[i] = vis
                ax.set_visible(vis)
            self.reflow_visible_axes()
        if self._last_data is not None:
            self._redraw_last_data()
        elif self.canvas is not None:
            self.canvas.draw_idle()
        return self.selected_joint
    set_joint_filter = select_joint = set_selected_joint
    def set_t_end_limit(self, t_end=None):
        self.t_end_limit = float(t_end) if (t_end is not None and float(t_end) > 0.0) else None
        self._explicit_stream_freeze = False
        if self.t_end_limit is None:
            self._stream_plot_frozen = False
        return self.t_end_limit
    def freeze_stream_plot(self, frozen=True):
        f_bool = bool(frozen)
        self._stream_plot_frozen = f_bool
        self._explicit_stream_freeze = f_bool
        return self._stream_plot_frozen
    @staticmethod
    def _pair_matches(a, b):
        return abs(float(a[0]) - float(b[0])) <= 1e-9 and abs(float(a[1]) - float(b[1])) <= 1e-9
    def _is_axis_user_zoomed(self, idx):
        auto_map = getattr(self, "_auto_limits", None)
        if not auto_map or idx not in auto_map:
            return False
        ax = self.axes[idx]
        saved_x, saved_y = auto_map[idx]
        return not (self._pair_matches(ax.get_xlim(), saved_x) and self._pair_matches(ax.get_ylim(), saved_y))
    def _on_mouse_release_2d(self, event):
        if self.toolbar is not None and getattr(self.toolbar, "mode", ""):
            self._user_view_locked = True
            self._propagate_combined_limits_from(getattr(event, "inaxes", None))
    def _on_scroll_2d(self, event):
        ax = getattr(event, "inaxes", None)
        if ax not in self.axes:
            return
        step = getattr(event, "step", 0) or (1 if getattr(event, "button", "") == "up" else -1)
        scale = 0.85 if step > 0 else (1.0 / 0.85)
        key = str( getattr(event, "key", "") or "" ).lower()
        x0, x1 = ax.get_xlim()
        y0, y1 = ax.get_ylim()
        xdata = getattr(event, "xdata", None)
        ydata = getattr(event, "ydata", None)
        cx = xdata if xdata is not None else 0.5 * (x0 + x1)
        cy = ydata if ydata is not None else 0.5 * (y0 + y1)
        new_xl = (cx - (cx - x0) * scale, cx + (x1 - cx) * scale) if "shift" not in key else (x0, x1)
        new_yl = (cy - (cy - y0) * scale, cy + (y1 - cy) * scale) if ("control" not in key and "ctrl" not in key) else (y0, y1)
        if getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined":
            self._syncing_combined_limits = True
            try:
                for a_i in self.axes:
                    if "shift" not in key:
                        a_i.set_xlim(*new_xl)
                    if "control" not in key and "ctrl" not in key:
                        a_i.set_ylim(*new_yl)
            finally:
                self._syncing_combined_limits = False
        else:
            if "shift" not in key:
                ax.set_xlim(*new_xl)
            if "control" not in key and "ctrl" not in key:
                ax.set_ylim(*new_yl)
        self._user_view_locked = True
        self._chrome_dirty = True
        for _fc in getattr(self, "fast_caches", ()):
            _fc.mark_dirty()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def set_legend_visible(self, visible=True):
        vis = bool(visible)
        self.show_legend = vis
        for ax in self.axes:
            leg = ax.get_legend()
            if leg is None and vis:
                leg = ax.legend(fontsize=8.0, loc="upper right", framealpha=0.88)
            if leg is not None:
                leg.set_visible(vis)
        self._chrome_dirty = True
        for _fc in getattr(self, "fast_caches", ()):
            _fc.mark_dirty()
        if self.canvas is not None:
            self.canvas.draw_idle()
        return vis
    def get_legend_visible(self):
        return bool(getattr(self, "show_legend", True))
    def toggle_legend(self):
        return self.set_legend_visible(not self.get_legend_visible())
    def zoom_2d(self, sx=0.85, sy=0.85):
        for i, ax in enumerate(self.axes):
            if not self.subplot_visible[i]:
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
        self._user_view_locked = True
        self._chrome_dirty = True
        for _fc in getattr(self, "fast_caches", ()):
            _fc.mark_dirty()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def zoom_in(self):
        self.zoom_2d(0.85, 0.85)
    def zoom_out(self):
        self.zoom_2d(1.0 / 0.85, 1.0 / 0.85)
    def zoom_x(self, factor=0.85):
        self.zoom_2d(factor, 1.0)
    def zoom_y(self, factor=0.85):
        self.zoom_2d(1.0, factor)
    def pan_2d(self, dx_frac=0.0, dy_frac=0.0):
        for i, ax in enumerate(self.axes):
            if not self.subplot_visible[i]:
                continue
            if dx_frac:
                x0, x1 = ax.get_xlim()
                dx = (x1 - x0) * float(dx_frac)
                ax.set_xlim(x0 + dx, x1 + dx)
            if dy_frac:
                y0, y1 = ax.get_ylim()
                dy = (y1 - y0) * float(dy_frac)
                ax.set_ylim(y0 + dy, y1 + dy)
        self._user_view_locked = True
        self._chrome_dirty = True
        for _fc in getattr(self, "fast_caches", ()):
            _fc.mark_dirty()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def pan_left(self):
        self.pan_2d(dx_frac=-0.15)
    def pan_right(self):
        self.pan_2d(dx_frac=0.15)
    def pan_up(self):
        self.pan_2d(dy_frac=0.15)
    def pan_down(self):
        self.pan_2d(dy_frac=-0.15)
    def flip_view(self):
        for i, ax in enumerate(self.axes):
            if self.subplot_visible[i]:
                y0, y1 = ax.get_ylim()
                ax.set_ylim(y1, y0)
        self._user_view_locked = True
        self._chrome_dirty = True
        for _fc in getattr(self, "fast_caches", ()):
            _fc.mark_dirty()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def _redraw_last_data(self):
        if self._last_data is not None:
            t_s, t_e = getattr(self, "_last_time_axes", (None, None))
            qr, tr = getattr(self, "_last_raw", (None, None))
            mm = getattr(self, "motion_mode_info", None)
            self.set_data(*self._last_data, t_stm=t_s, t_enc=t_e, motion_mode=mm, q_raw=qr, raw_times=tr)
    def close(self):
        self._last_data = None
        self._last_time_axes = (None, None)
        self._t_cache = None
        self._time_window = None
        for _attr in ("_q_align_buf", "_dq_buf", "_ddq_buf", "_work_buf1", "_work_buf2", "_grad_scratch"):
            if hasattr(self, _attr):
                setattr(self, _attr, None)
        for _fc in getattr(self, "fast_caches", ()):
            try:
                _fc.close()
            except Exception:
                pass
        self.fast_caches = []
        _teardown_mpl_tk_widgets(
            getattr(self, "canvas", None),
            getattr(self, "toolbar", None),
            getattr(self, "_cb_cids", None),
        )
        self.toolbar = None
        self.canvas = None
        try:
            for ax in self.axes:
                try:
                    ax.callbacks.callbacks.clear()
                except Exception:
                    pass
                ax.cla()
        except Exception:
            pass
        _close_mpl_figure(getattr(self, "fig", None))
        gc.collect(0)
    def dong(self):
        self.close()
    def set_che_do(self, new_mode):
        if self.che_do == new_mode:
            return
        self.che_do = new_mode
        self._chrome_dirty = True
        for _fc in getattr(self, "fast_caches", ()):
            _fc.mark_dirty()
        y_label = _MODE_TITLES.get(new_mode, "Góc khớp (độ)")
        if hasattr(self, "_suptitle_text") and self._suptitle_text is not None:
            self._suptitle_text.set_text(_FIG_SUPTITLES.get(new_mode, f"ĐỒ THỊ KHÔNG GIAN KHỚP · {y_label.upper()}"))
        else:
            self._suptitle_text = self.fig.suptitle(_FIG_SUPTITLES.get(new_mode, f"ĐỒ THỊ KHÔNG GIAN KHỚP · {y_label.upper()}"))
        if hasattr(self, "_ylabel_artists") and self._ylabel_artists:
            for lbl in self._ylabel_artists:
                lbl.set_text(y_label)
        else:
            for ax in self.axes:
                ax.set_ylabel(y_label, fontsize=9)
        for ax in self.axes:
            _configure_2d_axis_plain_no_offset(ax)
        if self._last_data is not None:
            saved_win = self._time_window
            if saved_win is not None:
                self.set_time_window(*saved_win)
            else:
                self._redraw_last_data()
                min_y_span = self._get_min_y_span()
                for i, ax in enumerate(self.axes):
                    if self.subplot_visible[i] and any(self.single_line_visible[i].values()):
                        ax.set_autoscaley_on(True)
                        _autoscale_2d_y_with_floor(ax, min_y_span)
                        self._auto_limits[i] = (ax.get_xlim(), ax.get_ylim())
                if getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined":
                    self._sync_combined_ylim()
                if self.canvas is not None:
                    self.canvas.draw_idle()
        elif self.canvas is not None:
            self.canvas.draw_idle()
    @staticmethod
    def _resolve_line_key(line_type):
        raw_k = str(line_type).lower()
        return (
            "calc" if raw_k in ("calc", "ly_thuyet", "theory", "tinh_toan")
            else "stm" if raw_k in ("stm", "xung_stm32", "stm32", "pulse")
            else "enc" if raw_k in ("enc", "encoder")
            else line_type
        )
    def set_subplot_visibility(self, joint_idx, visible):
        idx = int(joint_idx)
        if 0 <= idx < 6:
            vis = bool(visible)
            self.subplot_visible[idx] = vis
            self.axes[idx].set_visible(vis)
            is_combined = bool(getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined")
            if is_combined:
                self._update_empty_notice()
                self._restore_axes_decorations(combined=True)
            else:
                self.reflow_visible_axes()
            if vis and self._last_data is not None:
                saved_win = self._time_window
                if saved_win is not None:
                    self.set_time_window(*saved_win)
                else:
                    self._redraw_last_data()
            else:
                if is_combined:
                    self._sync_combined_ylim()
                if self.canvas is not None:
                    self.canvas.draw_idle()
    def set_subplot_visible(self, joint_idx, visible):
        self.set_subplot_visibility(joint_idx, visible)
    def get_subplot_visible(self, joint_idx):
        idx = int(joint_idx)
        return bool(self.subplot_visible[idx]) if 0 <= idx < 6 else False
    def set_line_visible(self, line_type, visible):
        self.set_line_visibility(line_type, visible)
    def get_line_visible(self, line_type):
        key = self._resolve_line_key(line_type)
        return bool(self.line_visible.get(key, False))
    def set_single_line_visible(self, joint_idx, line_type, visible):
        self.set_single_line_visibility(joint_idx, line_type, visible)
    def get_single_line_visible(self, joint_idx, line_type):
        idx = int(joint_idx)
        key = self._resolve_line_key(line_type)
        return bool(self.single_line_visible[idx].get(key, False)) if 0 <= idx < 6 else False
    def set_line_visibility(self, line_type, visible):
        key = self._resolve_line_key(line_type)
        if key in self.line_visible:
            vis = bool(visible)
            self.line_visible[key] = vis
            for i in range(6):
                self.single_line_visible[i][key] = vis
                self.lines[i][key].set_visible(vis)
                if key == "calc" and hasattr(self, "raw_lines") and i < len(self.raw_lines):
                    has_r = bool(getattr(self, "_last_raw", (None, None))[0] is not None and len(self.raw_lines[i].get_xdata()) > 0)
                    self.raw_lines[i].set_visible(bool(vis and self.subplot_visible[i] and has_r))
            if vis and self._last_data is not None:
                saved_win = self._time_window
                if saved_win is not None:
                    self.set_time_window(*saved_win)
                else:
                    self._redraw_last_data()
            else:
                if not getattr(self, "_user_view_locked", False):
                    min_y_span = self._get_min_y_span()
                    for i, ax in enumerate(self.axes):
                        if self.subplot_visible[i] and any(self.single_line_visible[i].values()):
                            ax.set_autoscaley_on(True)
                            _autoscale_2d_y_with_floor(ax, min_y_span)
                            self._auto_limits[i] = (ax.get_xlim(), ax.get_ylim())
                for _fc in getattr(self, "fast_caches", ()):
                    _fc.mark_dirty()
                if self.canvas is not None:
                    self.canvas.draw_idle()
    def set_single_line_visibility(self, joint_idx, line_type, visible):
        idx = int(joint_idx)
        key = self._resolve_line_key(line_type)
        if 0 <= idx < 6 and key in self.single_line_visible[idx]:
            vis = bool(visible)
            self.single_line_visible[idx][key] = vis
            self.line_visible[key] = any(self.single_line_visible[j][key] for j in range(6))
            self.lines[idx][key].set_visible(vis)
            if key == "calc" and hasattr(self, "raw_lines") and idx < len(self.raw_lines):
                has_r = bool(getattr(self, "_last_raw", (None, None))[0] is not None and len(self.raw_lines[idx].get_xdata()) > 0)
                self.raw_lines[idx].set_visible(bool(vis and self.subplot_visible[idx] and has_r))
            if vis and self._last_data is not None and len(self.lines[idx][key].get_xdata()) == 0:
                saved_win = self._time_window
                if saved_win is not None:
                    self.set_time_window(*saved_win)
                else:
                    self._redraw_last_data()
                return
            if self.subplot_visible[idx] and not getattr(self, "_user_view_locked", False) and any(self.single_line_visible[idx].values()):
                ax = self.axes[idx]
                ax.set_autoscaley_on(True)
                _autoscale_2d_y_with_floor(ax, self._get_min_y_span())
                self._auto_limits[idx] = (ax.get_xlim(), ax.get_ylim())
            self._chrome_dirty = True
            if idx < len(getattr(self, "fast_caches", ())):
                self.fast_caches[idx].mark_dirty()
            if self.canvas is not None:
                self.canvas.draw_idle()
    def clear(self):
        for i in range(6):
            for tag in ("calc", "stm", "enc"):
                self.lines[i][tag].set_data([], [])
            if hasattr(self, "raw_lines") and i < len(self.raw_lines):
                need_leg = self.raw_lines[i].get_label() != "_nolegend_"
                self.raw_lines[i].set_label("_nolegend_")
                self.raw_lines[i].set_visible(False)
                self.raw_lines[i].set_data([], [])
                if need_leg:
                    leg = self.axes[i].legend(fontsize=7, loc="upper right")
                    if leg is not None:
                        leg.set_visible(bool(getattr(self, "show_legend", True)))
            self.axes[i].set_autoscalex_on(True)
            self.axes[i].set_autoscaley_on(True)
            self.axes[i].relim()
            self.axes[i].autoscale_view()
        for _fc in getattr(self, "fast_caches", ()):
            _fc.mark_dirty()
        self._last_data = None
        self._last_raw = (None, None)
        self.t_end_limit = None
        self._last_time_axes = (None, None)
        self._t_cache = None
        self._time_window = None
        self._custom_time_window = None
        self._user_view_locked = False
        self._stream_plot_frozen = False
        self._explicit_stream_freeze = False
        self._auto_limits = {i: (self.axes[i].get_xlim(), self.axes[i].get_ylim()) for i in range(6)}
        if self.canvas is not None:
            self.canvas.draw_idle()
    def _render_raw_zvd_overlay(self, t, n, eff_limit, *, window=None, grid=None, work_buf1=None, work_buf2=None, grad_scratch=None):
        if not hasattr(self, "raw_lines") or len(self.raw_lines) != 6:
            return
        q_raw_val, t_raw_val = getattr(self, "_last_raw", (None, None))
        is_comb = bool(getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined")
        def _clear_raw():
            for i, lr in enumerate(self.raw_lines):
                need_leg = lr.get_label() != "_nolegend_"
                lr.set_label("_nolegend_")
                if lr.get_visible() or len(lr.get_xdata()) > 0:
                    lr.set_visible(False); lr.set_data([], [])
                if need_leg and not is_comb:
                    leg = self.axes[i].legend(fontsize=7, loc="upper right")
                    if leg is not None:
                        leg.set_visible(bool(getattr(self, "show_legend", True)))
        if q_raw_val is None:
            _clear_raw()
            return
        try:
            qr_arr = np.asarray(q_raw_val, dtype=np.float64).reshape((-1, 6))
            nr = len(qr_arr)
            if nr < 2:
                _clear_raw()
                return
            if t_raw_val is not None:
                tr_arr = np.asarray(t_raw_val, dtype=np.float64).ravel()
                if len(tr_arr) != nr:
                    tr_arr = np.linspace(float(tr_arr[0]), float(tr_arr[-1]), nr) if len(tr_arr) >= 2 else (float(t[0]) + np.arange(nr, dtype=np.float64) * max(1e-6, float(t[-1] - t[0]) / max(1, n - 1)))
            elif nr == n:
                tr_arr = t
            else:
                diffs = np.diff(t)
                pos_diffs = diffs[diffs > 0.0]
                dt_est = float(np.median(pos_diffs)) if len(pos_diffs) > 0 else max(1e-6, float(t[-1] - t[0]) / max(1, n - 1))
                tr_arr = float(t[0]) + np.arange(nr, dtype=np.float64) * dt_est
            if eff_limit is not None and float(eff_limit) > 0.0:
                m_lim = tr_arr <= (float(eff_limit) + 1e-9)
                if int(np.count_nonzero(m_lim)) >= 2:
                    tr_arr, qr_arr = tr_arr[m_lim], qr_arr[m_lim]
                else:
                    _clear_raw()
                    return
            need_grad = self.che_do in ("van_toc", "gia_toc")
            if window is not None:
                lo, eff_hi = window
                r0 = max(0, int(np.searchsorted(tr_arr, lo, side="left")) - 1)
                r1 = min(len(tr_arr), int(np.searchsorted(tr_arr, eff_hi, side="right")) + 1)
                if r1 - r0 < 2:
                    r0 = max(0, min(r0, len(tr_arr) - 2))
                    r1 = min(len(tr_arr), r0 + 2)
                gr0 = max(0, r0 - 2) if need_grad else r0
                gr1 = min(len(tr_arr), r1 + 2) if need_grad else r1
                rt0, rt1 = r0 - gr0, (r0 - gr0) + (r1 - r0)
                if need_grad:
                    grid_r = _prepare_time_diff_grid(tr_arr[gr0:gr1])
                    tr_sub = grid_r[0][rt0:rt1]
                    qr_sl = qr_arr[gr0:gr1]
                    if self.che_do == "van_toc":
                        yr_sub = _apply_time_diff_grid(qr_sl, grid_r)[rt0:rt1]
                    else:
                        yr_sub = _apply_time_diff_grid(_apply_time_diff_grid(qr_sl, grid_r), grid_r)[rt0:rt1]
                else:
                    tr_sub, yr_sub = tr_arr[r0:r1], qr_arr[r0:r1]
            else:
                tr_sub = tr_arr
                if self.che_do == "vi_tri":
                    yr_sub = qr_arr
                else:
                    same_n = (len(qr_arr) == n)
                    grid_r = grid if (same_n and grid is not None) else _prepare_time_diff_grid(tr_arr)
                    if self.che_do == "van_toc":
                        yr_sub = _apply_time_diff_grid(qr_arr, grid_r, out=(work_buf1 if same_n else None), scratch=(grad_scratch if same_n else None))
                    elif self.che_do == "gia_toc":
                        v_r = _apply_time_diff_grid(qr_arr, grid_r, out=(work_buf1 if same_n else None), scratch=(grad_scratch if same_n else None))
                        yr_sub = _apply_time_diff_grid(v_r, grid_r, out=(work_buf2 if same_n else None), scratch=(grad_scratch if same_n else None))
                    else:
                        yr_sub = qr_arr
            tr_p, yr_p = decimate_min_max_pixels(tr_sub, yr_sub, pixel_width=800) if len(tr_sub) > 1500 else (tr_sub, yr_sub)
            for i in range(6):
                vis_r = bool(self.subplot_visible[i] and self.single_line_visible[i]["calc"])
                need_leg = self.raw_lines[i].get_label() != "Trước lọc ZVD"
                self.raw_lines[i].set_label("Trước lọc ZVD")
                self.raw_lines[i].set_visible(vis_r)
                self.raw_lines[i].set_data(tr_p, yr_p[:, i])
                if need_leg and not is_comb:
                    leg = self.axes[i].legend(fontsize=7, loc="upper right")
                    if leg is not None:
                        leg.set_visible(bool(getattr(self, "show_legend", True)))
        except (ValueError, TypeError):
            _clear_raw()
    def set_step_scales(self, step_scales=None, *, ppr=None, k6_ppr=None, enc_scales=None):
        self.step_scales = resolve_step_scales(step_scales, ppr=ppr, k6_ppr=k6_ppr) if (step_scales is not None or ppr is not None or k6_ppr is not None) else None
        if enc_scales is not None:
            self.enc_scales = resolve_step_scales(enc_scales)
        return self.step_scales
    def set_motion_mode_info(self, mode_info=None):
        return _apply_figure_mode_badge(self, mode_info)
    def set_data(self, times, q_calc=None, q_stm=None, q_enc=None, t_stm=None, t_enc=None, *, preserve_view=False, t_end=None, motion_mode=None, q_raw=None, raw_times=None, **kwargs):
        if motion_mode is not None or "motion_mode" in kwargs:
            self.set_motion_mode_info(motion_mode)
        if any(k in kwargs for k in ("step_scales", "ppr", "k6_ppr", "enc_scales")):
            if kwargs.get("step_scales") is not None or kwargs.get("ppr") is not None or kwargs.get("k6_ppr") is not None:
                self.step_scales = resolve_step_scales(kwargs.get("step_scales"), ppr=kwargs.get("ppr"), k6_ppr=kwargs.get("k6_ppr"))
            if kwargs.get("enc_scales") is not None:
                self.enc_scales = resolve_step_scales(kwargs.get("enc_scales"))
        cmd_steps_in = kwargs.get("commanded_steps") if kwargs.get("commanded_steps") is not None else kwargs.get("stm_steps")
        if q_stm is None and cmd_steps_in is not None:
            eff_sc = getattr(self, "step_scales", None)
            q_stm = steps_to_degrees_batch(cmd_steps_in, step_scales=eff_sc)
        enc_cnt_in = kwargs.get("encoder_counts") if kwargs.get("encoder_counts") is not None else kwargs.get("enc_counts")
        if q_enc is None and enc_cnt_in is not None:
            eff_esc = getattr(self, "enc_scales", None)
            if eff_esc is None:
                eff_esc = _STD_ENC_COUNTS_PER_DEG
            q_enc = steps_to_degrees_batch(enc_cnt_in, step_scales=eff_esc)
        t_raw_arg = raw_times if raw_times is not None else kwargs.get("t_raw")
        self._last_raw = (q_raw, t_raw_arg)
        if t_end is not None and float(t_end) > 0.0:
            self.t_end_limit = float(t_end)
            self._stream_plot_frozen = True
        eff_t_end = float(t_end) if (t_end is not None and float(t_end) > 0.0) else getattr(self, "t_end_limit", None)
        if times is None:
            self.clear()
            return
        t_raw = times if (isinstance(times, np.ndarray) and times.dtype == np.float64 and times.ndim == 1) else np.asarray(times, dtype=np.float64).ravel()
        n_full = len(t_raw)
        if n_full < 2:
            self._last_data = (times, q_calc, q_stm, q_enc)
            self._last_time_axes = (t_stm, t_enc)
            for i in range(6):
                for tag in ("calc", "stm", "enc"):
                    self.lines[i][tag].set_data([], [])
            if self.canvas is not None:
                self.canvas.draw_idle()
            return
        if eff_t_end is not None and eff_t_end > 0.0:
            mask_t = t_raw <= (eff_t_end + 1e-9)
            n_keep = int(np.count_nonzero(mask_t))
            if n_keep < 2:
                self._stream_plot_frozen = True
                t_raw = t_raw[:0]
                q_calc = None
                if t_stm is None:
                    q_stm = None
                if t_enc is None:
                    q_enc = None
            elif n_keep < n_full:
                t_raw = t_raw[mask_t]
                if q_calc is not None and len(q_calc) == n_full:
                    q_calc = np.asarray(q_calc, dtype=np.float64)[mask_t]
                if q_stm is not None and t_stm is None and len(q_stm) == n_full:
                    q_stm = np.asarray(q_stm, dtype=np.float64)[mask_t]
                if q_enc is not None and t_enc is None and len(q_enc) == n_full:
                    q_enc = np.asarray(q_enc, dtype=np.float64)[mask_t]
            if t_stm is not None and q_stm is not None:
                st_arr = np.asarray(t_stm, dtype=np.float64).ravel()
                qs_arr = np.asarray(q_stm, dtype=np.float64).reshape((-1, 6))
                if len(st_arr) == len(qs_arr):
                    m_st = st_arr <= (eff_t_end + 1e-9)
                    if int(np.count_nonzero(m_st)) < 2:
                        q_stm = None
                        t_stm = None
                    elif int(np.count_nonzero(m_st)) < len(st_arr):
                        t_stm = st_arr[m_st]
                        q_stm = qs_arr[m_st]
            if t_enc is not None and q_enc is not None:
                et_arr = np.asarray(t_enc, dtype=np.float64).ravel()
                qe_arr = np.asarray(q_enc, dtype=np.float64).reshape((-1, 6))
                if len(et_arr) == len(qe_arr):
                    m_et = et_arr <= (eff_t_end + 1e-9)
                    if int(np.count_nonzero(m_et)) < 2:
                        q_enc = None
                        t_enc = None
                    elif int(np.count_nonzero(m_et)) < len(et_arr):
                        t_enc = et_arr[m_et]
                        q_enc = qe_arr[m_et]
            if len(t_raw) >= 2 and float(t_raw[-1]) >= eff_t_end - 1e-6:
                self._stream_plot_frozen = True
        self._last_data = (t_raw, q_calc, q_stm, q_enc)
        self._last_time_axes = (t_stm, t_enc)
        if len(t_raw) < 2 and q_stm is None and q_enc is None:
            self._t_cache = None
            for i in range(6):
                for tag in ("calc", "stm", "enc"):
                    self.lines[i][tag].set_data([], [])
            if eff_t_end is not None and eff_t_end > 0.0:
                hi_empty = max(float(eff_t_end), 1e-3)
                for i, ax in enumerate(self.axes):
                    ax.set_xlim(0.0, hi_empty)
                    self._auto_limits[i] = (ax.get_xlim(), ax.get_ylim())
            if self.canvas is not None:
                self.canvas.draw_idle()
            return
        if getattr(self, "_custom_time_window", None) is not None:
            self.set_time_window(*self._custom_time_window)
            return
        n = len(t_raw)
        if n < 2:
            self._t_cache = None
            for i in range(6):
                for tag in ("calc", "stm", "enc"):
                    self.lines[i][tag].set_data([], [])
            if eff_t_end is not None and eff_t_end > 0.0:
                hi_empty = max(float(eff_t_end), 1e-3)
                for i, ax in enumerate(self.axes):
                    ax.set_xlim(0.0, hi_empty)
                    self._auto_limits[i] = (ax.get_xlim(), ax.get_ylim())
            if self.canvas is not None:
                self.canvas.draw_idle()
            return
        if _fast_all_finite(t_raw) and float(np.min(np.diff(t_raw))) <= 1e-9:
            run_max = np.maximum.accumulate(t_raw)
            keep_m = np.empty(n, dtype=bool)
            keep_m[0] = True
            keep_m[1:] = t_raw[1:] > (run_max[:-1] + 1e-9)
            if int(np.sum(keep_m)) >= 2:
                t_raw = t_raw[keep_m]
                if q_calc is not None and len(q_calc) == n:
                    q_calc = np.asarray(q_calc, dtype=np.float64)[keep_m]
                if q_stm is not None and t_stm is None and len(q_stm) == n:
                    q_stm = np.asarray(q_stm, dtype=np.float64)[keep_m]
                if q_enc is not None and t_enc is None and len(q_enc) == n:
                    q_enc = np.asarray(q_enc, dtype=np.float64)[keep_m]
                n = len(t_raw)
        t_sig = (n, float(t_raw[0]), float(t_raw[n >> 2]), float(t_raw[n >> 1]), float(t_raw[(3 * n) >> 2]), float(t_raw[-1]), float(t_raw[1] - t_raw[0]))
        need_grad = self.che_do in ("van_toc", "gia_toc")
        if need_grad:
            grid = _prepare_time_diff_grid(t_raw)
            t = grid[0]
        elif self._t_cache is not None and self._t_cache[0] == t_sig and (self._t_cache[2] is times or np.array_equal(self._t_cache[3], t_raw)):
            t = self._t_cache[1]
            grid = None
        else:
            t = _sanitize_monotonic_time(t_raw)
            grid = None
        self._t_cache = (t_sig, t, times, t_raw)
        use_decimation = n > 1500
        work_buf1 = None
        work_buf2 = None
        grad_scratch = None
        if need_grad:
            buf1 = getattr(self, "_work_buf1", None)
            if buf1 is None or buf1.shape != (n, 6):
                buf1 = np.empty((n, 6), dtype=np.float64)
                self._work_buf1 = buf1
            work_buf1 = buf1
            if self.che_do == "gia_toc":
                buf2 = getattr(self, "_work_buf2", None)
                if buf2 is None or buf2.shape != (n, 6):
                    buf2 = np.empty((n, 6), dtype=np.float64)
                    self._work_buf2 = buf2
                work_buf2 = buf2
            if not grid[1] and n > 2:
                gs = getattr(self, "_grad_scratch", None)
                if gs is None or gs.shape != (n - 2, 6):
                    gs = np.empty((n - 2, 6), dtype=np.float64)
                    self._grad_scratch = gs
                grad_scratch = gs
        dataset = (("calc", q_calc, None), ("stm", q_stm, t_stm), ("enc", q_enc, t_enc))
        for tag, q_val, src_t in dataset:
            if q_val is None:
                for i in range(6):
                    self.lines[i][tag].set_data([], [])
                continue
            if isinstance(q_val, np.ndarray) and q_val.dtype == np.float64 and q_val.ndim == 2 and q_val.shape[1] == 6:
                q_arr = q_val
            else:
                try:
                    q_arr = np.asarray(q_val, dtype=np.float64).reshape((-1, 6))
                except (ValueError, TypeError):
                    for i in range(6):
                        self.lines[i][tag].set_data([], [])
                    continue
            if src_t is None and len(q_arr) == n:
                pass
            elif len(q_arr) >= 2:
                if src_t is not None and eff_t_end is not None and eff_t_end > 0.0:
                    st_arr = np.asarray(src_t, dtype=np.float64).ravel()
                    if len(st_arr) == len(q_arr):
                        m_st = st_arr <= (eff_t_end + 1e-9)
                        if int(np.count_nonzero(m_st)) < 2:
                            for i in range(6):
                                self.lines[i][tag].set_data([], [])
                            continue
                        src_t = st_arr[m_st]
                        q_arr = q_arr[m_st]
                abuf = getattr(self, "_align_buf", None)
                if abuf is None or abuf.shape != (n, 6):
                    abuf = np.empty((n, 6), dtype=np.float64)
                    self._align_buf = abuf
                q_arr = align_series_to_time(t, q_arr, src_times=src_t, cols=6, out=abuf)
                if q_arr is None:
                    for i in range(6):
                        self.lines[i][tag].set_data([], [])
                    continue
            else:
                for i in range(6):
                    self.lines[i][tag].set_data([], [])
                continue
            q_all_fin = _fast_all_finite(q_arr)
            if self.che_do == "vi_tri":
                y_data = q_arr
            elif self.che_do == "van_toc":
                if not q_all_fin:
                    y_data = _compute_segmented_derivative(t, q_arr, order=1, smooth_staircase=(tag in ("stm", "enc")), window_s=0.075, grid=grid)
                elif tag in ("stm", "enc") and _is_quantized_staircase(q_arr, t):
                    y_data = smooth_quantized_derivatives(t, q_arr, order=1, window_s=0.075, grid=grid)
                else:
                    y_data = _apply_time_diff_grid(q_arr, grid, out=work_buf1, scratch=grad_scratch)
            elif self.che_do == "gia_toc":
                if not q_all_fin:
                    y_data = _compute_segmented_derivative(t, q_arr, order=2, smooth_staircase=(tag in ("stm", "enc")), window_s=0.075, grid=grid)
                elif tag in ("stm", "enc") and _is_quantized_staircase(q_arr, t):
                    y_data = smooth_quantized_derivatives(t, q_arr, order=2, window_s=0.075, grid=grid)
                else:
                    v_arr = _apply_time_diff_grid(q_arr, grid, out=work_buf1, scratch=grad_scratch)
                    y_data = _apply_time_diff_grid(v_arr, grid, out=work_buf2, scratch=grad_scratch)
            else:
                y_data = q_arr
            if use_decimation:
                t_plot, y_plot = decimate_min_max_pixels(t, y_data, pixel_width=1200)
            else:
                t_plot, y_plot = t, y_data
            for i in range(6):
                vis_line = bool(self.subplot_visible[i] and self.single_line_visible[i][tag])
                self.lines[i][tag].set_visible(vis_line)
                self.lines[i][tag].set_data(t_plot, y_plot[:, i])
        self._render_raw_zvd_overlay(t, n, eff_t_end, grid=grid, work_buf1=work_buf1, work_buf2=work_buf2, grad_scratch=grad_scratch)
        toolbar_busy = bool(self.toolbar is not None and getattr(self.toolbar, "mode", ""))
        view_locked = bool(preserve_view or toolbar_busy or getattr(self, "_user_view_locked", False))
        limits_changed = False
        if not view_locked:
            min_t = max(0.0, float(t[0]))
            max_t = min(float(t[-1]), float(eff_t_end)) if (eff_t_end is not None and eff_t_end > 0.0) else float(t[-1])
            if max_t <= min_t + 1e-9:
                min_t = 0.0
                max_t = max(float(eff_t_end) if (eff_t_end is not None and eff_t_end > 0.0) else float(t[-1]), 1e-3)
            pad_x = 0.0 if (eff_t_end is not None and eff_t_end > 0.0) else (max(0.05 * (max_t - min_t), 1e-3) if max_t > min_t else 0.1)
            for i in range(6):
                if self.subplot_visible[i] and not self._is_axis_user_zoomed(i):
                    ax = self.axes[i]
                    cur_xlim = ax.get_xlim()
                    if min_t < cur_xlim[0] or max_t > cur_xlim[1] or cur_xlim[1] > max_t + max(2.0 * pad_x, 1e-6) or abs(cur_xlim[0] - min_t) > 1e-6:
                        ax.set_xlim(min_t, max_t + pad_x)
                        limits_changed = True
                    y_lo_d, y_hi_d = math.inf, -math.inf
                    for tag_k, ln_obj in self.lines[i].items():
                        if self.single_line_visible[i].get(tag_k, True):
                            yd = ln_obj.get_ydata(orig=False)
                            if len(yd) > 0:
                                fin_yd = yd if _fast_all_finite(yd) else yd[np.isfinite(yd)]
                                if len(fin_yd) > 0:
                                    lo_v = float(np.min(fin_yd))
                                    hi_v = float(np.max(fin_yd))
                                    if lo_v < y_lo_d:
                                        y_lo_d = lo_v
                                    if hi_v > y_hi_d:
                                        y_hi_d = hi_v
                    raw_ln = self.raw_lines[i] if i < len(self.raw_lines) else None
                    if raw_ln is not None and raw_ln.get_visible():
                        ryd = raw_ln.get_ydata(orig=False)
                        if len(ryd) > 0:
                            fin_ryd = ryd if _fast_all_finite(ryd) else ryd[np.isfinite(ryd)]
                            if len(fin_ryd) > 0:
                                lo_r = float(np.min(fin_ryd))
                                hi_r = float(np.max(fin_ryd))
                                if lo_r < y_lo_d:
                                    y_lo_d = lo_r
                                if hi_r > y_hi_d:
                                    y_hi_d = hi_r
                    if y_lo_d <= y_hi_d:
                        min_y_span = self._get_min_y_span()
                        tgt_y0, tgt_y1 = _compute_padded_ylim_with_floor(y_lo_d, y_hi_d, min_y_span, pad_ratio=0.05)
                        cur_y0, cur_y1 = ax.get_ylim()
                        cur_span = cur_y1 - cur_y0
                        force_yl = bool(getattr(self, "_force_reset_ylim_once", False))
                        if (
                            force_yl
                            or cur_span <= 1e-9
                            or cur_span < min_y_span - 1e-6
                            or y_lo_d < cur_y0 + 0.01 * cur_span
                            or y_hi_d > cur_y1 - 0.01 * cur_span
                            or (tgt_y1 - tgt_y0) < 0.60 * cur_span
                        ):
                            _configure_2d_axis_plain_no_offset(ax)
                            ax.set_ylim(tgt_y0, tgt_y1)
                            limits_changed = True
                    self._auto_limits[i] = (ax.get_xlim(), ax.get_ylim())
            self._force_reset_ylim_once = False
            if getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined":
                self._sync_combined_ylim()
                limits_changed = True
        if self.canvas is not None:
            is_combined = bool(getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined")
            if self.fast_caches and not is_combined and not limits_changed and not toolbar_busy:
                if not self._render_fast_blit_6axes():
                    self.canvas.draw_idle()
            else:
                self._chrome_dirty = True
                for fc in self.fast_caches:
                    fc.mark_dirty()
                self.canvas.draw_idle()
    def _render_fast_blit_6axes(self):
        if self.canvas is None or not self.fast_caches:
            return False
        vis_fcs = [(i, self.fast_caches[i]) for i in range(min(6, len(self.fast_caches))) if self.subplot_visible[i]]
        if not vis_fcs:
            return False
        for _, fc in vis_fcs:
            if not getattr(fc, "_supports_blit", False):
                return False
            sig = fc._get_view_sig()
            if sig != fc.last_view_sig:
                fc.last_view_sig = sig
                fc.is_dirty = True
        any_dirty = bool(getattr(self, "_chrome_dirty", False)) or any(
            fc.is_dirty or fc.bg_cache is None for _, fc in vis_fcs
        )
        try:
            if any_dirty:
                saved_vis = []
                for _, fc in vis_fcs:
                    for a in (
                        list(fc.dynamic_artists)
                        + list(getattr(fc.ax, "_pinned_cursor_artists", ()) or ())
                        + list(getattr(fc.ax, "_hover_cursor_artists", ()) or ())
                    ):
                        if hasattr(a, "set_visible"):
                            saved_vis.append((a, bool(a.get_visible())))
                            a.set_visible(False)
                self.canvas.draw()
                self._chrome_dirty = False
                for _, fc in vis_fcs:
                    fc.bg_cache = self.canvas.copy_from_bbox(fc.ax.bbox)
                    fc.is_dirty = False
                    fc.last_view_sig = fc._get_view_sig()
                for a, v in saved_vis:
                    a.set_visible(v)
            for _, fc in vis_fcs:
                self.canvas.restore_region(fc.bg_cache)
                for a in fc.dynamic_artists:
                    if getattr(a, "get_visible", lambda: True)():
                        fc.ax.draw_artist(a)
                for a in (getattr(fc.ax, "_pinned_cursor_artists", ()) or ()):
                    if getattr(a, "get_visible", lambda: False)():
                        fc.ax.draw_artist(a)
                for a in (getattr(fc.ax, "_hover_cursor_artists", ()) or ()):
                    if getattr(a, "get_visible", lambda: False)():
                        fc.ax.draw_artist(a)
                self.canvas.blit(fc.ax.bbox)
            return True
        except Exception:
            self._chrome_dirty = True
            for _, fc in vis_fcs:
                fc.is_dirty = True
                fc.bg_cache = None
            return False
    def _compute_aligned_diff(self, q_ref, q_other, src_t=None):
        if q_ref is None or q_other is None:
            return None
        c_arr = np.asarray(q_ref, dtype=np.float64).reshape((-1, 6))
        o_arr = np.asarray(q_other, dtype=np.float64).reshape((-1, 6))
        if not _fast_all_finite(c_arr):
            c_arr = np.where(np.isfinite(c_arr), c_arr, 0.0)
        if not _fast_all_finite(o_arr):
            o_arr = np.where(np.isfinite(o_arr), o_arr, 0.0)
        if src_t is None and len(c_arr) == len(o_arr):
            return c_arr - o_arr
        t_raw = self._last_data[0] if self._last_data is not None else None
        if t_raw is not None:
            t_vec = _sanitize_monotonic_time(np.asarray(t_raw, dtype=np.float64).ravel())
            if len(t_vec) >= 2 and len(c_arr) >= 2 and len(o_arr) >= 2:
                c_al = c_arr if len(c_arr) == len(t_vec) else align_series_to_time(t_vec, c_arr, cols=6)
                o_al = align_series_to_time(t_vec, o_arr, src_times=src_t, cols=6)
                if c_al is not None and o_al is not None:
                    return c_al - o_al
        if len(c_arr) >= 2 and len(o_arr) >= 2:
            t_grid = np.linspace(0.0, 1.0, len(c_arr))
            o_al = align_series_to_time(t_grid, o_arr, src_times=src_t, cols=6)
            if o_al is not None:
                return c_arr - o_al
        m_min = min(len(c_arr), len(o_arr))
        if m_min >= 1:
            return c_arr[:m_min] - o_arr[:m_min]
        return None
    def get_tracking_errors(self):
        if self._last_data is None:
            return None
        _, q_c, q_s, q_e = self._last_data
        t_s, t_e = getattr(self, "_last_time_axes", (None, None))
        result = {}
        diff_cs = self._compute_aligned_diff(q_c, q_s, src_t=t_s)
        if diff_cs is not None and diff_cs.size > 0:
            result["stm_max_err"] = float(np.max(np.abs(diff_cs)))
            result["stm_rms_err"] = float(np.sqrt(np.mean(diff_cs**2)))
        diff_ce = self._compute_aligned_diff(q_c, q_e, src_t=t_e)
        if diff_ce is not None and diff_ce.size > 0:
            result["enc_max_err"] = float(np.max(np.abs(diff_ce)))
            result["enc_rms_err"] = float(np.sqrt(np.mean(diff_ce**2)))
        return result
    def export_csv(self, filepath):
        if self._last_data is None:
            return False
        t, q_c, q_s, q_e = self._last_data
        t_s, t_e = getattr(self, "_last_time_axes", (None, None))
        t_raw = np.asarray(t, dtype=np.float64).ravel()
        if len(t_raw) == 0:
            return False
        t_safe = _sanitize_monotonic_time(t_raw)
        t_arr = t_safe.reshape((-1, 1))
        cols = [t_arr]
        headers = ["time_s"]
        for prefix, arr, src_t in (("calc", q_c, None), ("stm", q_s, t_s), ("enc", q_e, t_e)):
            if arr is None:
                continue
            q_val = np.asarray(arr, dtype=np.float64).reshape((-1, 6))
            if src_t is None and len(q_val) == len(t_raw):
                pass
            elif len(q_val) >= 2 and len(t_safe) >= 2:
                q_val = align_series_to_time(t_safe, q_val, src_times=src_t, cols=6)
                if q_val is None:
                    continue
            else:
                continue
            cols.append(q_val)
            headers.extend([f"q{j+1}_{prefix}" for j in range(6)])
        data = np.hstack(cols)
        import csv
        try:
            with open(filepath, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(headers)
                writer.writerows(data)
            return True
        except (OSError, ValueError):
            return False
    def get_peak_kinematics(self):
        if self._last_data is None:
            return None
        t, q_c, q_s, q_e = self._last_data
        t_s, t_e = getattr(self, "_last_time_axes", (None, None))
        if q_c is not None:
            q_src, src_t = q_c, None
        elif q_s is not None:
            q_src, src_t = q_s, t_s
        else:
            q_src, src_t = q_e, t_e
        if q_src is None or t is None or len(t) < 3:
            return None
        t_raw = np.asarray(t, dtype=np.float64).ravel()
        q_arr = np.asarray(q_src, dtype=np.float64).reshape((-1, 6))
        if src_t is not None or len(q_arr) != len(t_raw):
            if len(q_arr) < 2:
                return None
            q_arr = align_series_to_time(_sanitize_monotonic_time(t_raw), q_arr, src_times=src_t, cols=6)
            if q_arr is None:
                return None
        if not _fast_all_finite(q_arr):
            v_arr = _compute_segmented_derivative(t_raw, q_arr, order=1)
            a_arr = _compute_segmented_derivative(t_raw, q_arr, order=2)
            v_arr = np.where(np.isfinite(v_arr), v_arr, 0.0)
            a_arr = np.where(np.isfinite(a_arr), a_arr, 0.0)
        else:
            t_u, q_u, _ = _coalesce_duplicate_time_samples(t_raw, q_arr)
            grid = _prepare_time_diff_grid(t_u)
            v_arr = _apply_time_diff_grid(q_u, grid)
            a_arr = _apply_time_diff_grid(v_arr, grid)
        max_v_axis = np.max(np.abs(v_arr), axis=0).tolist()
        max_a_axis = np.max(np.abs(a_arr), axis=0).tolist()
        return {
            "max_velocity_deg_s": max_v_axis,
            "max_accel_deg_s2": max_a_axis,
            "peak_v_overall": float(np.max(max_v_axis)),
            "peak_a_overall": float(np.max(max_a_axis)),
        }
    def set_time_window(self, t_min, t_max):
        lo = float(t_min)
        hi = float(t_max)
        if lo > hi:
            lo, hi = hi, lo
        self._time_window = (lo, hi)
        self._custom_time_window = (lo, hi)
        self._user_view_locked = True
        eff_limit = getattr(self, "t_end_limit", None)
        eff_hi = min(hi, float(eff_limit)) if (eff_limit is not None and float(eff_limit) > 0.0) else hi
        if self._last_data is not None:
            times, q_calc, q_stm, q_enc = self._last_data
            t_stm, t_enc = getattr(self, "_last_time_axes", (None, None))
            t_raw = times if (isinstance(times, np.ndarray) and times.dtype == np.float64 and times.ndim == 1) else np.asarray(times, dtype=np.float64).ravel()
            if eff_limit is not None and float(eff_limit) > 0.0 and len(t_raw) > 0:
                m_lim = t_raw <= (float(eff_limit) + 1e-9)
                if int(np.count_nonzero(m_lim)) < 2:
                    t_raw = t_raw[:0]
                    q_calc = None
                elif int(np.count_nonzero(m_lim)) < len(t_raw):
                    n_prev_t = len(t_raw)
                    t_raw = t_raw[m_lim]
                    if q_calc is not None and len(q_calc) == n_prev_t:
                        q_calc = np.asarray(q_calc, dtype=np.float64)[m_lim]
                    if q_stm is not None and t_stm is None and len(q_stm) == n_prev_t:
                        q_stm = np.asarray(q_stm, dtype=np.float64)[m_lim]
                    if q_enc is not None and t_enc is None and len(q_enc) == n_prev_t:
                        q_enc = np.asarray(q_enc, dtype=np.float64)[m_lim]
            n_orig = len(t_raw)
            keep_win = None
            if n_orig >= 2 and _fast_all_finite(t_raw) and float(np.min(np.diff(t_raw))) <= 1e-9:
                run_max_w = np.maximum.accumulate(t_raw)
                keep_w = np.empty(n_orig, dtype=bool)
                keep_w[0] = True
                keep_w[1:] = t_raw[1:] > (run_max_w[:-1] + 1e-9)
                if int(np.sum(keep_w)) >= 2:
                    t_raw = t_raw[keep_w]
                    keep_win = keep_w
            n = len(t_raw)
            if n >= 2:
                t_sig = (n, float(t_raw[0]), float(t_raw[n >> 2]), float(t_raw[n >> 1]), float(t_raw[(3 * n) >> 2]), float(t_raw[-1]), float(t_raw[1] - t_raw[0]))
                if self._t_cache is not None and self._t_cache[0] == t_sig:
                    t = self._t_cache[1]
                else:
                    t = _sanitize_monotonic_time(t_raw)
                    self._t_cache = (t_sig, t, times, t_raw)
                i0 = int(np.searchsorted(t, lo, side="left"))
                i1 = int(np.searchsorted(t, eff_hi, side="right"))
                s0 = max(0, i0 - 1)
                s1 = min(n, i1 + 1)
                if eff_limit is not None and float(eff_limit) > 0.0:
                    s1 = min(s1, int(np.searchsorted(t, float(eff_limit) + 1e-9, side="right")))
                if s1 - s0 < 2:
                    if eff_limit is not None and float(eff_limit) > 0.0 and int(np.count_nonzero(t <= float(eff_limit) + 1e-9)) < 2:
                        for i in range(6):
                            for tag in ("calc", "stm", "enc"):
                                self.lines[i][tag].set_data([], [])
                        s1 = s0
                    else:
                        s0 = max(0, min(s0, n - 2))
                        s1 = min(n, s0 + 2)
                if s1 - s0 >= 2:
                    need_grad = self.che_do in ("van_toc", "gia_toc")
                    g0 = max(0, s0 - 2) if need_grad else s0
                    g1 = min(n, s1 + 2) if need_grad else s1
                    trim0 = s0 - g0
                    trim1 = trim0 + (s1 - s0)
                    grid_sub = _prepare_time_diff_grid(t[g0:g1]) if need_grad else None
                    t_sub = grid_sub[0][trim0:trim1] if need_grad else t[s0:s1]
                    use_dec = (s1 - s0) > 1500
                    for tag, q_val, src_t in (("calc", q_calc, None), ("stm", q_stm, t_stm), ("enc", q_enc, t_enc)):
                        if q_val is None:
                            for i in range(6):
                                self.lines[i][tag].set_data([], [])
                            continue
                        q_arr = q_val if (isinstance(q_val, np.ndarray) and q_val.dtype == np.float64 and q_val.ndim == 2 and q_val.shape[1] == 6) else np.asarray(q_val, dtype=np.float64).reshape((-1, 6))
                        if keep_win is not None and src_t is None and len(q_arr) == n_orig:
                            q_arr = q_arr[keep_win]
                        if src_t is not None or len(q_arr) != n:
                            if len(q_arr) < 2:
                                for i in range(6):
                                    self.lines[i][tag].set_data([], [])
                                continue
                            align_buf = getattr(self, "_align_buf", None)
                            if align_buf is None or align_buf.shape != (n, 6):
                                align_buf = np.empty((n, 6), dtype=np.float64)
                                self._align_buf = align_buf
                            q_arr = align_series_to_time(t, q_arr, src_times=src_t, cols=6, out=align_buf)
                            if q_arr is None:
                                for i in range(6):
                                    self.lines[i][tag].set_data([], [])
                                continue
                        q_slice = q_arr[g0:g1]
                        slice_fin = _fast_all_finite(q_slice)
                        if self.che_do == "van_toc":
                            if not slice_fin:
                                y_sub = _compute_segmented_derivative(grid_sub[0], q_slice, order=1, smooth_staircase=(tag in ("stm", "enc")), window_s=0.075, grid=grid_sub)[trim0:trim1]
                            elif tag in ("stm", "enc") and _is_quantized_staircase(q_slice, grid_sub[0]):
                                y_sub = smooth_quantized_derivatives(grid_sub[0], q_slice, order=1, window_s=0.075, grid=grid_sub)[trim0:trim1]
                            else:
                                m_pad = len(q_slice)
                                win_v = getattr(self, "_win_v_buf", None)
                                if win_v is None or win_v.shape != (m_pad, 6):
                                    win_v = np.empty((m_pad, 6), dtype=np.float64)
                                    self._win_v_buf = win_v
                                y_sub = _apply_time_diff_grid(q_slice, grid_sub, out=win_v)[trim0:trim1]
                        elif self.che_do == "gia_toc":
                            if not slice_fin:
                                y_sub = _compute_segmented_derivative(grid_sub[0], q_slice, order=2, smooth_staircase=(tag in ("stm", "enc")), window_s=0.075, grid=grid_sub)[trim0:trim1]
                            elif tag in ("stm", "enc") and _is_quantized_staircase(q_slice, grid_sub[0]):
                                y_sub = smooth_quantized_derivatives(grid_sub[0], q_slice, order=2, window_s=0.075, grid=grid_sub)[trim0:trim1]
                            else:
                                m_pad = len(q_slice)
                                win_v = getattr(self, "_win_v_buf", None)
                                if win_v is None or win_v.shape != (m_pad, 6):
                                    win_v = np.empty((m_pad, 6), dtype=np.float64)
                                    self._win_v_buf = win_v
                                win_a = getattr(self, "_win_a_buf", None)
                                if win_a is None or win_a.shape != (m_pad, 6):
                                    win_a = np.empty((m_pad, 6), dtype=np.float64)
                                    self._win_a_buf = win_a
                                v_sub = _apply_time_diff_grid(q_slice, grid_sub, out=win_v)
                                y_sub = _apply_time_diff_grid(v_sub, grid_sub, out=win_a)[trim0:trim1]
                        else:
                            y_sub = q_slice
                        if use_dec:
                            t_plot, y_plot = decimate_min_max_pixels(t_sub, y_sub, pixel_width=1200)
                        else:
                            t_plot, y_plot = t_sub, y_sub
                        for i in range(6):
                            vis_line = bool(self.subplot_visible[i] and self.single_line_visible[i][tag])
                            self.lines[i][tag].set_visible(vis_line)
                            self.lines[i][tag].set_data(t_plot, y_plot[:, i])
                    self._render_raw_zvd_overlay(t, n, eff_limit, window=(lo, eff_hi))
            else:
                for i in range(6):
                    for tag in ("calc", "stm", "enc"):
                        self.lines[i][tag].set_data([], [])
        x_lo, x_hi = (lo, eff_hi) if eff_hi > lo else (lo, lo + 0.1)
        min_y_span = self._get_min_y_span()
        for i, ax in enumerate(self.axes):
            ax.set_xlim(x_lo, x_hi)
            if self.subplot_visible[i] and any(self.single_line_visible[i].values()):
                ax._autoscaley_on = True
                _autoscale_2d_y_with_floor(ax, min_y_span)
        if getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined":
            self._sync_combined_ylim()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def reset_time_window(self):
        self._time_window = None
        self._custom_time_window = None
        self._user_view_locked = False
        self._stream_plot_frozen = False
        self._explicit_stream_freeze = False
        self._auto_limits = {i: (self.axes[i].get_xlim(), self.axes[i].get_ylim()) for i in range(6)}
        eff_lim = getattr(self, "t_end_limit", None)
        if self._last_data is not None:
            self._redraw_last_data()
            t_full = self._t_cache[1] if (self._t_cache is not None and len(self._t_cache) > 1) else None
            if t_full is not None and len(t_full) >= 2:
                lo, hi = max(0.0, float(t_full[0])), float(t_full[-1])
                if eff_lim is not None and float(eff_lim) > 0.0:
                    hi = min(hi, float(eff_lim))
                    pad = 0.0
                else:
                    pad = 0.05 * (hi - lo) if hi > lo else 0.1
                if hi + pad <= lo + 1e-9:
                    lo = 0.0
                    hi = max(float(eff_lim) if (eff_lim is not None and float(eff_lim) > 0.0) else float(t_full[-1]), 1e-3)
                    pad = 0.0
                min_y_span = self._get_min_y_span()
                for i, ax in enumerate(self.axes):
                    ax.set_xlim(lo, hi + pad)
                    if self.subplot_visible[i]:
                        ax.set_autoscaley_on(True)
                        _autoscale_2d_y_with_floor(ax, min_y_span)
                    self._auto_limits[i] = (ax.get_xlim(), ax.get_ylim())
                if getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined":
                    self._sync_combined_ylim()
            elif eff_lim is not None and float(eff_lim) > 0.0:
                hi_empty = max(float(eff_lim), 1e-3)
                for i, ax in enumerate(self.axes):
                    ax.set_xlim(0.0, hi_empty)
                    self._auto_limits[i] = (ax.get_xlim(), ax.get_ylim())
            for _fc in getattr(self, "fast_caches", ()):
                _fc.mark_dirty()
            if self.canvas is not None:
                self.canvas.draw_idle()
        else:
            min_y_span = self._get_min_y_span()
            for i, ax in enumerate(self.axes):
                if eff_lim is not None and float(eff_lim) > 0.0:
                    ax.set_xlim(0.0, max(float(eff_lim), 1e-3))
                    ax.set_autoscaley_on(True)
                    _autoscale_2d_y_with_floor(ax, min_y_span)
                else:
                    ax.set_autoscalex_on(True)
                    ax.set_autoscaley_on(True)
                    ax.relim(visible_only=True)
                    ax.autoscale_view()
                    _autoscale_2d_y_with_floor(ax, min_y_span)
                self._auto_limits[i] = (ax.get_xlim(), ax.get_ylim())
            if getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined":
                self._sync_combined_ylim()
            for _fc in getattr(self, "fast_caches", ()):
                _fc.mark_dirty()
            if self.canvas is not None:
                self.canvas.draw_idle()
    def reset_view(self):
        self.reset_time_window()
    def get_joint_rms_errors(self):
        if self._last_data is None:
            return None
        _, q_c, q_s, q_e = self._last_data
        t_s, t_e = getattr(self, "_last_time_axes", (None, None))
        res = {}
        diff_cs = self._compute_aligned_diff(q_c, q_s, src_t=t_s)
        if diff_cs is not None and diff_cs.size > 0:
            res["stm_joint_rms"] = np.sqrt(np.mean(diff_cs**2, axis=0)).tolist()
        diff_ce = self._compute_aligned_diff(q_c, q_e, src_t=t_e)
        if diff_ce is not None and diff_ce.size > 0:
            res["enc_joint_rms"] = np.sqrt(np.mean(diff_ce**2, axis=0)).tolist()
        return res
    def get_motion_summary(self):
        peaks = self.get_peak_kinematics()
        rms = self.get_joint_rms_errors()
        dur = 0.0
        if self._last_data is not None and len(self._last_data) > 0 and self._last_data[0] is not None:
            t = _sanitize_monotonic_time(np.asarray(self._last_data[0], dtype=float).ravel())
            if len(t) > 1:
                dur = max(0.0, float(t[-1] - t[0]))
        return {
            "duration_s": dur,
            "peaks": peaks,
            "rms_errors": rms,
        }
    def compute_tracking_rms_deg(self, window=200):
        if self._last_data is None:
            return (0.0, 0.0)
        _, q_c, q_s, q_e = self._last_data
        t_s, t_e = getattr(self, "_last_time_axes", (None, None))
        if q_e is not None and q_s is not None:
            diff = self._compute_aligned_diff(q_s, q_e, src_t=t_e) if t_s is None else None
            if diff is None:
                return compute_tracking_rms_deg(q_s, q_e, window=window)
        elif q_e is not None and q_c is not None:
            diff = self._compute_aligned_diff(q_c, q_e, src_t=t_e)
        elif q_s is not None and q_c is not None:
            diff = self._compute_aligned_diff(q_c, q_s, src_t=t_s)
        else:
            return (0.0, 0.0)
        if diff is None or diff.size == 0:
            return (0.0, 0.0)
        w = max(1, int(window)) if window is not None else len(diff)
        sub = diff[-w:]
        fin = np.isfinite(sub)
        if not np.any(fin):
            return (0.0, 0.0)
        vals = sub[fin]
        rms_val = float(math.sqrt(float(np.dot(vals, vals)) / float(vals.size)))
        max_val = float(np.max(np.abs(vals)))
        return (rms_val, max_val)
class DoThiDescartes:
    def __init__(self, master=None, figsize=(12, 9), che_do=None, dpi=None, **_kwargs):
        self.che_do = che_do or _kwargs.get("mode", "vi_tri")
        self.master = master
        self._last_data = None
        from matplotlib.figure import Figure
        eff_dpi = _resolve_effective_dpi(master, dpi=dpi)
        eff_figsize = (float(figsize[0]) * (100.0 / eff_dpi), float(figsize[1]) * (100.0 / eff_dpi)) if (master is not None and eff_dpi > 100.0) else figsize
        self.fig = Figure(figsize=eff_figsize, dpi=eff_dpi)
        self.fig.patch.set_facecolor("#F8FAFC")
        fs_c = _fig_font_scale(self.fig)
        self.fig.subplots_adjust(left=0.088, right=0.985, top=0.84, bottom=0.135, hspace=0.56)
        self._suptitle_text = self.fig.suptitle(
            "ĐỒ THỊ TỌA ĐỘ DESCARTES (TCP)  [— Lý thuyết | -- STM32 | ·· Encoder]",
            fontsize=10.5 * fs_c, fontweight="bold", color="#0F172A",
        )
        self.motion_mode_info = None
        self._mode_badge_text = ""
        self._mode_badge_artist = self.fig.text(0.5, 0.925, "", ha="center", va="top", fontsize=8.0 * fs_c, color="#0f766e", fontweight="bold")
        self._empty_notice_artist = self.fig.text(0.5, 0.5, "", ha="center", va="center", fontsize=11, fontweight="bold", color="#64748B", visible=False)
        try:
            _orig_sf_cart = self.fig.savefig
            def _wrapped_sf_cart(*args, **kwargs):
                _h_saved = []
                for _ax_h in getattr(self, "axes", {}).values():
                    for _ha in getattr(_ax_h, "_hover_cursor_artists", ()):
                        if hasattr(_ha, "set_visible"):
                            _h_saved.append((_ha, bool(_ha.get_visible())))
                            _ha.set_visible(False)
                try:
                    return _orig_sf_cart(*args, **kwargs)
                finally:
                    for _ha, _hv in _h_saved:
                        _ha.set_visible(_hv)
            self.fig.savefig = _wrapped_sf_cart
        except Exception:
            pass
        self.tables = ["vi_tri", "van_toc", "gia_toc"]
        titles = [
            "Vị trí đầu công tác TCP (mm)",
            "Vận tốc đầu công tác TCP (mm/s)",
            "Gia tốc đầu công tác TCP (mm/s²)",
        ]
        y_labels = ["Vị trí (mm)", "Vận tốc (mm/s)", "Gia tốc (mm/s²)"]
        self.axes = {}
        self.lines = {}
        self.stm_lines = {}
        self.enc_lines = {}
        self.source_lines = {"calc": self.lines, "stm": self.stm_lines, "enc": self.enc_lines}
        colors = {"x": "#DC2626", "y": "#059669", "z": "#2563EB", "tangential": "#7C3AED"}
        lws_calc = {"x": 1.65, "y": 1.65, "z": 1.85, "tangential": 1.65}
        labels = {
            "vi_tri": {"x": "X", "y": "Y", "z": "Z", "tangential": "Độ dài cung s"},
            "van_toc": {"x": "vx", "y": "vy", "z": "vz", "tangential": "Vận tốc dài |V_tcp| (vt)"},
            "gia_toc": {"x": "ax", "y": "ay", "z": "az", "tangential": "Gia tốc dài |A_tcp| (at)"},
        }
        for idx, tbl in enumerate(self.tables):
            ax = self.fig.add_subplot(3, 1, idx + 1)
            ax.set_title(titles[idx], loc="left", pad=6, fontsize=10, fontweight="bold", color="#1E293B")
            ax.set_xlabel("Thời gian (s)", fontsize=9.5, color="#334155")
            ax.set_ylabel(y_labels[idx], fontsize=9.5, color="#334155")
            _style_matlab_axes(ax)
            _configure_2d_axis_plain_no_offset(ax)
            self.axes[tbl] = ax
            self.lines[tbl] = {}
            self.stm_lines[tbl] = {}
            self.enc_lines[tbl] = {}
            for comp in ("x", "y", "z", "tangential"):
                l, = ax.plot([], [], color=colors[comp], lw=lws_calc[comp], antialiased=True, label=labels[tbl][comp])
                self.lines[tbl][comp] = l
                l_stm, = ax.plot([], [], color=colors[comp], lw=1.65, linestyle="--", alpha=0.90, antialiased=True, label="_nolegend_")
                l_stm.set_visible(False)
                self.stm_lines[tbl][comp] = l_stm
                l_enc, = ax.plot([], [], color=colors[comp], lw=1.60, linestyle=":", alpha=0.90, antialiased=True, label="_nolegend_")
                l_enc.set_visible(False)
                self.enc_lines[tbl][comp] = l_enc
            _make_header_strip_legend(ax, ncol=4, fontsize=8.0)
        self._default_table_positions = {tbl: self.axes[tbl].get_position().frozen() for tbl in self.tables}
        self.table_visible = {tbl: True for tbl in self.tables}
        self.show_legend = True
        self.line_visible = {"x": True, "y": True, "z": True, "tangential": True}
        self.single_line_visible = {tbl: {"x": True, "y": True, "z": True, "tangential": True} for tbl in self.tables}
        self.t_end_limit = None
        self._stream_plot_frozen = False
        self._last_extra_sources = {}
        self._last_multi_data = {}
        self._time_window = None
        self._custom_time_window = None
        self._user_view_locked = False
        self._stream_plot_frozen = False
        self._explicit_stream_freeze = False
        self._auto_limits = {tbl: (self.axes[tbl].get_xlim(), self.axes[tbl].get_ylim()) for tbl in self.tables}
        self._t_cache = None
        self.display_space = "rpy" if str(self.che_do).strip().lower() in ("rpy", "orientation", "huong") else "xyz"
        self.canvas = None
        self.toolbar = None
        self.fast_caches = []
        self._chrome_dirty = True
        self._cb_cids = []
        if master is not None:
            from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
            self.canvas = FigureCanvasTkAgg(self.fig, master=master)
            self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=(14, 14), pady=(2, 2))
            self.toolbar = NavigationToolbar2Tk(self.canvas, master)
            try:
                def _wrapped_tb_home(*_a, **_kw):
                    self.reset_time_window()
                    return None
                self.toolbar.home = _wrapped_tb_home
            except Exception:
                pass
            try:
                self._cb_cids.append(self.canvas.mpl_connect("scroll_event", self._on_scroll_2d))
                self._cb_cids.append(self.canvas.mpl_connect("button_release_event", self._on_mouse_release_2d))
            except Exception:
                pass
        self.set_display_space(self.display_space)
    def _get_min_y_span(self, tbl="vi_tri"):
        t_key = str(tbl or "vi_tri").strip().lower()
        if t_key == "gia_toc":
            return MIN_Y_SPAN_ACCEL
        if t_key == "van_toc":
            return MIN_Y_SPAN_VELOCITY
        if str(getattr(self, "display_space", "xyz")).strip().lower() == "rpy":
            return MIN_Y_SPAN_ANGLE_DEG
        return MIN_Y_SPAN_XYZ_MM
    @staticmethod
    def _pair_matches(a, b):
        return abs(float(a[0]) - float(b[0])) <= 1e-9 and abs(float(a[1]) - float(b[1])) <= 1e-9
    def _is_axis_user_zoomed(self, tbl):
        auto_map = getattr(self, "_auto_limits", None)
        if not auto_map or tbl not in auto_map:
            return False
        ax = self.axes[tbl]
        saved_x, saved_y = auto_map[tbl]
        return not (self._pair_matches(ax.get_xlim(), saved_x) and self._pair_matches(ax.get_ylim(), saved_y))
    def _on_mouse_release_2d(self, event):
        if self.toolbar is not None and getattr(self.toolbar, "mode", ""):
            self._user_view_locked = True
    def _on_scroll_2d(self, event):
        ax = getattr(event, "inaxes", None)
        if ax not in self.axes.values():
            return
        step = getattr(event, "step", 0) or (1 if getattr(event, "button", "") == "up" else -1)
        scale = 0.85 if step > 0 else (1.0 / 0.85)
        key = str(getattr(event, "key", "") or "").lower()
        x0, x1 = ax.get_xlim()
        y0, y1 = ax.get_ylim()
        xdata = getattr(event, "xdata", None)
        ydata = getattr(event, "ydata", None)
        cx = xdata if xdata is not None else 0.5 * (x0 + x1)
        cy = ydata if ydata is not None else 0.5 * (y0 + y1)
        if "shift" not in key:
            ax.set_xlim(cx - (cx - x0) * scale, cx + (x1 - cx) * scale)
        if "control" not in key and "ctrl" not in key:
            ax.set_ylim(cy - (cy - y0) * scale, cy + (y1 - cy) * scale)
        self._user_view_locked = True
        self._chrome_dirty = True
        for _fc in getattr(self, "fast_caches", ()):
            _fc.mark_dirty()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def set_legend_visible(self, visible=True):
        vis = bool(visible)
        self.show_legend = vis
        for tbl in self.tables:
            ax = self.axes[tbl]
            leg = ax.get_legend()
            if leg is None and vis:
                leg = ax.legend(fontsize=8.5, loc="upper right", ncol=4, framealpha=0.88)
            if leg is not None:
                leg.set_visible(vis)
        self._chrome_dirty = True
        for _fc in getattr(self, "fast_caches", ()):
            _fc.mark_dirty()
        if self.canvas is not None:
            self.canvas.draw_idle()
        return vis
    def get_legend_visible(self):
        return bool(getattr(self, "show_legend", True))
    def toggle_legend(self):
        return self.set_legend_visible(not self.get_legend_visible())
    def zoom_2d(self, sx=0.85, sy=0.85):
        for tbl in self.tables:
            if not self.table_visible.get(tbl, True):
                continue
            ax = self.axes[tbl]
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
        self._user_view_locked = True
        self._chrome_dirty = True
        for _fc in getattr(self, "fast_caches", ()):
            _fc.mark_dirty()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def zoom_in(self):
        self.zoom_2d(0.85, 0.85)
    def zoom_out(self):
        self.zoom_2d(1.0 / 0.85, 1.0 / 0.85)
    def zoom_x(self, factor=0.85):
        self.zoom_2d(factor, 1.0)
    def zoom_y(self, factor=0.85):
        self.zoom_2d(1.0, factor)
    def pan_2d(self, dx_frac=0.0, dy_frac=0.0):
        for tbl in self.tables:
            if not self.table_visible.get(tbl, True):
                continue
            ax = self.axes[tbl]
            if dx_frac:
                x0, x1 = ax.get_xlim()
                dx = (x1 - x0) * float(dx_frac)
                ax.set_xlim(x0 + dx, x1 + dx)
            if dy_frac:
                y0, y1 = ax.get_ylim()
                dy = (y1 - y0) * float(dy_frac)
                ax.set_ylim(y0 + dy, y1 + dy)
        self._user_view_locked = True
        self._chrome_dirty = True
        for _fc in getattr(self, "fast_caches", ()):
            _fc.mark_dirty()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def pan_left(self):
        self.pan_2d(dx_frac=-0.15)
    def pan_right(self):
        self.pan_2d(dx_frac=0.15)
    def pan_up(self):
        self.pan_2d(dy_frac=0.15)
    def pan_down(self):
        self.pan_2d(dy_frac=-0.15)
    def flip_view(self):
        for tbl in self.tables:
            if self.table_visible.get(tbl, True):
                ax = self.axes[tbl]
                y0, y1 = ax.get_ylim()
                ax.set_ylim(y1, y0)
        self._user_view_locked = True
        self._chrome_dirty = True
        for _fc in getattr(self, "fast_caches", ()):
            _fc.mark_dirty()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def _redraw_last_data(self):
        if self._last_data is not None:
            extra_kw = dict(getattr(self, "_last_extra_sources", None) or {})
            self.set_data(*self._last_data, t_xyz=getattr(self, "_last_t_xyz", None), **extra_kw)
    def set_display_space(self, space="xyz"):
        sp = "rpy" if str(space or "xyz").strip().lower() in ("rpy", "orientation", "huong") else "xyz"
        self.display_space = sp
        self._t_cache = None
        fs_sp = _fig_font_scale(self.fig)
        if sp == "rpy":
            self._suptitle_text = self.fig.suptitle(
                "ĐỒ THỊ HƯỚNG TCP (ROLL / PITCH / YAW)  [— Lý thuyết | -- STM32 | ·· Encoder]",
                fontsize=10.5 * fs_sp, fontweight="bold", color="#0F172A",
            )
            meta = {
                "vi_tri": ("Góc định hướng TCP (độ)", "Góc (°)", {"x": "Roll", "y": "Pitch", "z": "Yaw", "tangential": "Tổng góc biến thiên"}),
                "van_toc": ("Tốc độ góc định hướng TCP (độ/s)", "Tốc độ (°/s)", {"x": "dRoll/dt", "y": "dPitch/dt", "z": "dYaw/dt", "tangential": "|ω_rpy|"}),
                "gia_toc": ("Gia tốc góc định hướng TCP (độ/s²)", "Gia tốc (°/s²)", {"x": "ddRoll/dt²", "y": "ddPitch/dt²", "z": "ddYaw/dt²", "tangential": "|α_rpy|"}),
            }
        else:
            self._suptitle_text = self.fig.suptitle(
                "ĐỒ THỊ TỌA ĐỘ DESCARTES (TCP)  [— Lý thuyết | -- STM32 | ·· Encoder]",
                fontsize=10.5 * fs_sp, fontweight="bold", color="#0F172A",
            )
            meta = {
                "vi_tri": ("Vị trí đầu công tác TCP (mm)", "Vị trí (mm)", {"x": "X", "y": "Y", "z": "Z", "tangential": "Độ dài cung s"}),
                "van_toc": ("Vận tốc đầu công tác TCP (mm/s)", "Vận tốc (mm/s)", {"x": "vx", "y": "vy", "z": "vz", "tangential": "Vận tốc dài |V_tcp| (vt)"}),
                "gia_toc": ("Gia tốc đầu công tác TCP (mm/s²)", "Gia tốc (mm/s²)", {"x": "ax", "y": "ay", "z": "az", "tangential": "Gia tốc dài |A_tcp| (at)"}),
            }
        for tbl in self.tables:
            ax = self.axes[tbl]
            title_t, ylabel_t, comp_lbls = meta[tbl]
            ax.set_title(title_t, loc="left", pad=5, fontsize=9.5 * fs_sp, fontweight="bold", color="#1E293B")
            ax.set_ylabel(ylabel_t, fontsize=8.8 * fs_sp, color="#334155")
            _style_matlab_axes(ax, fs=fs_sp)
            _configure_2d_axis_plain_no_offset(ax)
            for comp, l_text in comp_lbls.items():
                self.lines[tbl][comp].set_label(l_text)
            leg = _make_header_strip_legend(ax, ncol=4, fontsize=7.2)
            if leg is not None:
                leg.set_visible(bool(self.show_legend))
        self._user_view_locked = False
        self._auto_limits = {tbl: (self.axes[tbl].get_xlim(), self.axes[tbl].get_ylim()) for tbl in self.tables}
        self._redraw_last_data()
        for tbl in self.tables:
            ax = self.axes[tbl]
            if self.table_visible.get(tbl, True) and any(self.single_line_visible[tbl].values()):
                _autoscale_2d_y_with_floor(ax, self._get_min_y_span(tbl))
            self._auto_limits[tbl] = (ax.get_xlim(), ax.get_ylim())
        if self.canvas is not None:
            self.canvas.draw_idle()
    def close(self):
        self._last_data = None
        self._last_t_xyz = None
        self._last_extra_sources = {}
        self._last_multi_data = {}
        self._t_cache = None
        self._time_window = None
        for _attr in ("_p_align_buf", "_s_buf", "_v_buf", "_a_buf", "_at_buf", "_grad_scratch_3d", "_grad_scratch_1d", "_aux_align_buf"):
            if hasattr(self, _attr):
                setattr(self, _attr, None)
        _teardown_mpl_tk_widgets(
            getattr(self, "canvas", None),
            getattr(self, "toolbar", None),
            getattr(self, "_cb_cids", None),
        )
        self.toolbar = None
        self.canvas = None
        try:
            for ax in self.axes.values():
                try:
                    ax.callbacks.callbacks.clear()
                except Exception:
                    pass
                ax.cla()
        except Exception:
            pass
        _close_mpl_figure(getattr(self, "fig", None))
        gc.collect(0)
    def dong(self):
        self.close()
    @staticmethod
    def _resolve_table_key(table_name):
        raw_t = str(table_name).lower()
        return (
            "vi_tri" if raw_t in ("vi_tri", "pos", "position", "xyz")
            else "van_toc" if raw_t in ("van_toc", "vel", "velocity", "v")
            else "gia_toc" if raw_t in ("gia_toc", "acc", "accel", "acceleration", "a")
            else table_name
        )
    @staticmethod
    def _resolve_comp_key(comp_name):
        raw_c = str(comp_name).lower()
        if raw_c in ("tangential", "tiep_tuyen", "t", "s", "vt", "at"):
            return "tangential"
        if raw_c in ("vx", "ax"):
            return "x"
        if raw_c in ("vy", "ay"):
            return "y"
        if raw_c in ("vz", "az"):
            return "z"
        return raw_c
    def reflow_visible_axes(self):
        vis_axes = [self.axes[tbl] for tbl in self.tables if tbl in self.axes and self.axes[tbl].get_visible()]
        n = len(vis_axes)
        notice = getattr(self, "_empty_notice_artist", None)
        if notice is not None:
            if n == 0:
                notice.set_text("Đang ẩn tất cả bảng TCP — tích chọn Vị trí / Vận tốc / Gia tốc phía trên để bật lại.")
                notice.set_visible(True)
            else:
                notice.set_visible(False)
        fs = _fig_font_scale(self.fig)
        if getattr(self, "_suptitle_text", None) is not None:
            self._suptitle_text.set_fontsize(10.5 * fs)
        top_m = 0.84
        bot_m = 0.135
        if n == 1:
            vis_axes[0].set_position([0.088, bot_m, 0.895, top_m - bot_m])
        elif n == 2:
            gap = 0.125
            h = 0.5 * ((top_m - bot_m) - gap)
            vis_axes[0].set_position([0.088, bot_m + h + gap, 0.895, h])
            vis_axes[1].set_position([0.088, bot_m, 0.895, h])
        elif n == 3:
            gap = 0.115
            h = ((top_m - bot_m) - 2.0 * gap) / 3.0
            for idx_a, ax_a in enumerate(vis_axes):
                y_b = top_m - (idx_a + 1) * h - idx_a * gap
                ax_a.set_position([0.088, y_b, 0.895, h])
        for idx_a, ax_a in enumerate(vis_axes):
            is_bot = (idx_a == n - 1)
            _style_matlab_axes(ax_a, fs=fs)
            ax_a.set_xlabel("Thời gian (s)" if is_bot else "", fontsize=8.8 * fs, color="#334155")
            ax_a.yaxis.label.set_fontsize(8.8 * fs)
            ax_a._left_title.set_fontsize(9.5 * fs)
            ax_a.tick_params(axis="x", which="major", labelbottom=is_bot, labelsize=8.2 * fs)
            ax_a.tick_params(axis="y", which="major", labelsize=8.2 * fs)
            leg_a = ax_a.get_legend()
            leg_vis_a = bool(leg_a.get_visible()) if leg_a is not None else bool(getattr(self, "show_legend", True))
            leg_new_a = _make_header_strip_legend(ax_a, ncol=4, fontsize=7.2)
            if leg_new_a is not None:
                leg_new_a.set_visible(leg_vis_a)
        self._chrome_dirty = True
        for _fc in getattr(self, "fast_caches", ()):
            if hasattr(_fc, "mark_dirty"):
                _fc.mark_dirty()
        if self.canvas is not None:
            self.canvas.draw_idle()
    def set_subplot_visibility(self, table_name, visible):
        tbl = self._resolve_table_key(table_name)
        if tbl in self.axes:
            vis = bool(visible)
            self.table_visible[tbl] = vis
            self.axes[tbl].set_visible(vis)
            self.reflow_visible_axes()
            if vis and self._last_data is not None:
                saved_win = self._time_window
                if saved_win is not None:
                    self.set_time_window(*saved_win)
                else:
                    self._redraw_last_data()
            elif self.canvas is not None:
                self.canvas.draw_idle()
    def set_table_visibility(self, table_name, visible):
        self.set_subplot_visibility(table_name, visible)
    def set_subplot_visible(self, table_name, visible):
        self.set_subplot_visibility(table_name, visible)
    def get_subplot_visible(self, table_name):
        tbl = self._resolve_table_key(table_name)
        return bool(self.table_visible.get(tbl, False))
    def set_line_visible(self, comp_name, visible):
        self.set_line_visibility(comp_name, visible)
    def get_line_visible(self, comp_name):
        key = self._resolve_comp_key(comp_name)
        return bool(self.line_visible.get(key, False))
    def set_single_line_visible(self, table_name, comp_name, visible):
        self.set_single_line_visibility(table_name, comp_name, visible)
    def get_single_line_visible(self, table_name, comp_name):
        tbl = self._resolve_table_key(table_name)
        key = self._resolve_comp_key(comp_name)
        return bool(self.single_line_visible.get(tbl, {}).get(key, False))
    def set_line_visibility(self, comp_name, visible):
        key = self._resolve_comp_key(comp_name)
        if key in self.line_visible:
            vis = bool(visible)
            self.line_visible[key] = vis
            for tbl in self.tables:
                self.single_line_visible[tbl][key] = vis
                self.lines[tbl][key].set_visible(vis)
                for aux_map in (getattr(self, "stm_lines", None), getattr(self, "enc_lines", None)):
                    if aux_map and tbl in aux_map and key in aux_map[tbl]:
                        has_aux = len(aux_map[tbl][key].get_xdata()) > 0
                        aux_map[tbl][key].set_visible(bool(vis and has_aux and self.table_visible.get(tbl, True)))
            if vis and self._last_data is not None:
                saved_win = self._time_window
                if saved_win is not None:
                    self.set_time_window(*saved_win)
                else:
                    self._redraw_last_data()
            else:
                if not getattr(self, "_user_view_locked", False):
                    for tbl in self.tables:
                        if self.table_visible[tbl] and any(self.single_line_visible[tbl].values()):
                            ax = self.axes[tbl]
                            _autoscale_2d_y_with_floor(ax, self._get_min_y_span(tbl))
                            self._auto_limits[tbl] = (ax.get_xlim(), ax.get_ylim())
                if self.canvas is not None:
                    self.canvas.draw_idle()
    def set_single_line_visibility(self, table_name, comp_name, visible):
        tbl = self._resolve_table_key(table_name)
        key = self._resolve_comp_key(comp_name)
        if tbl in self.single_line_visible and key in self.single_line_visible[tbl]:
            vis = bool(visible)
            self.single_line_visible[tbl][key] = vis
            self.line_visible[key] = any(self.single_line_visible[tb][key] for tb in self.tables)
            self.lines[tbl][key].set_visible(vis)
            for aux_map in (getattr(self, "stm_lines", None), getattr(self, "enc_lines", None)):
                if aux_map and tbl in aux_map and key in aux_map[tbl]:
                    has_aux = len(aux_map[tbl][key].get_xdata()) > 0
                    aux_map[tbl][key].set_visible(bool(vis and has_aux and self.table_visible.get(tbl, True)))
            if vis and self._last_data is not None and len(self.lines[tbl][key].get_xdata()) == 0:
                saved_win = self._time_window
                if saved_win is not None:
                    self.set_time_window(*saved_win)
                else:
                    self._redraw_last_data()
                return
            if self.table_visible.get(tbl, True) and not getattr(self, "_user_view_locked", False) and any(self.single_line_visible[tbl].values()):
                ax = self.axes[tbl]
                _autoscale_2d_y_with_floor(ax, self._get_min_y_span(tbl))
                self._auto_limits[tbl] = (ax.get_xlim(), ax.get_ylim())
            self._chrome_dirty = True
            for _fc in getattr(self, "fast_caches", ()):
                _fc.mark_dirty()
            if self.canvas is not None:
                self.canvas.draw_idle()
    def _clear_lines_map(self, lines_dict):
        if not lines_dict:
            return
        for tbl in self.tables:
            t_map = lines_dict.get(tbl)
            if t_map:
                for comp in ("x", "y", "z", "tangential"):
                    ln = t_map.get(comp)
                    if ln is not None:
                        ln.set_data([], [])
                        if lines_dict is not self.lines:
                            ln.set_visible(False)
    def clear(self):
        self._clear_lines_map(self.lines)
        self._clear_lines_map(getattr(self, "stm_lines", None))
        self._clear_lines_map(getattr(self, "enc_lines", None))
        for tbl in self.tables:
            self.axes[tbl].relim()
            self.axes[tbl].autoscale_view()
        self._last_data = None
        self._last_t_xyz = None
        self._last_extra_sources = {}
        self._last_multi_data = {}
        self._t_cache = None
        self._time_window = None
        self._custom_time_window = None
        self._user_view_locked = False
        self._stream_plot_frozen = False
        self._explicit_stream_freeze = False
        self._auto_limits = {tbl: (self.axes[tbl].get_xlim(), self.axes[tbl].get_ylim()) for tbl in self.tables}
        if self.canvas is not None:
            self.canvas.draw_idle()
    def set_t_end_limit(self, t_end=None):
        self.t_end_limit = float(t_end) if (t_end is not None and float(t_end) > 0.0) else None
        self._explicit_stream_freeze = False
        if self.t_end_limit is None:
            self._stream_plot_frozen = False
        return self.t_end_limit
    def freeze_stream_plot(self, frozen=True):
        f_bool = bool(frozen)
        self._stream_plot_frozen = f_bool
        self._explicit_stream_freeze = f_bool
        return self._stream_plot_frozen
    def _decimate_cartesian_channels(self, t_in, p_in, s_in, v_in, vt_in, a_in, at_in, all_fin, target_pts=2400):
        n_c = len(t_in)
        target_pts = max(64, int(target_pts))
        if n_c <= max(1500, target_pts):
            return t_in, p_in, s_in, v_in, vt_in, a_in, at_in
        tail_span = min(max(16, int(round(0.12 * n_c))), max(target_pts // 4, int(round(0.10 * n_c))))
        tail_budget = min(tail_span, max(180, int(round(0.24 * target_pts))))
        tail_start = max(0, n_c - tail_span)
        tail_grid = np.linspace(tail_start, n_c - 1, tail_budget, dtype=np.intp)
        bins = max(2, min(n_c // 2, 480))
        bin_size = max(1, (n_c + bins - 1) // bins)
        nb = max(1, n_c // bin_size)
        usable_c = nb * bin_size
        base = (np.arange(nb, dtype=np.intp) * bin_size)[:, None]
        base_1d = base[:, 0]
        idx_parts = [np.array([0, n_c - 1], dtype=np.intp), tail_grid]
        if usable_c < n_c:
            idx_parts.append(np.arange(usable_c, n_c, dtype=np.intp))
        for arr_3d in (p_in, v_in, a_in):
            fin3 = None if all_fin else np.isfinite(arr_3d)
            arr3_min = arr_3d if all_fin else np.where(fin3, arr_3d, np.inf)
            arr3_max = arr_3d if all_fin else np.where(fin3, arr_3d, -np.inf)
            cut3_min = arr3_min[:usable_c].reshape(nb, bin_size, 3)
            cut3_max = arr3_max[:usable_c].reshape(nb, bin_size, 3)
            idx_parts.append((base + np.argmin(cut3_min, axis=1)).ravel())
            idx_parts.append((base + np.argmax(cut3_max, axis=1)).ravel())
        for arr_1d in (s_in, vt_in, at_in):
            fin1 = None if all_fin else np.isfinite(arr_1d)
            arr1_min = arr_1d if all_fin else np.where(fin1, arr_1d, np.inf)
            arr1_max = arr_1d if all_fin else np.where(fin1, arr_1d, -np.inf)
            cut1_min = arr1_min[:usable_c].reshape(nb, bin_size)
            cut1_max = arr1_max[:usable_c].reshape(nb, bin_size)
            idx_parts.append(base_1d + np.argmin(cut1_min, axis=1))
            idx_parts.append(base_1d + np.argmax(cut1_max, axis=1))
        nonfin_rows = np.empty(0, dtype=np.intp)
        if not all_fin:
            nonfin_rows = np.flatnonzero(~np.all(np.isfinite(p_in), axis=1))
            if len(nonfin_rows) > 0:
                idx_parts.append(nonfin_rows)
        keep_idx = np.unique(np.concatenate(idx_parts))
        min_floor = min(n_c, int(np.ceil(0.80 * target_pts)))
        if len(keep_idx) < min_floor:
            grid_idx = np.linspace(0, n_c - 1, target_pts, dtype=np.intp)
            keep_idx = np.unique(np.concatenate((keep_idx, grid_idx)))
        if len(keep_idx) > target_pts:
            g_parts = [np.array([0, n_c - 1], dtype=np.intp)]
            for arr_3d in (p_in, v_in, a_in):
                fin3 = None if all_fin else np.isfinite(arr_3d)
                a3_min = arr_3d if all_fin else np.where(fin3, arr_3d, np.inf)
                a3_max = arr_3d if all_fin else np.where(fin3, arr_3d, -np.inf)
                g_parts.append(np.argmin(a3_min, axis=0).ravel())
                g_parts.append(np.argmax(a3_max, axis=0).ravel())
            for arr_1d in (s_in, vt_in, at_in):
                fin1 = None if all_fin else np.isfinite(arr_1d)
                a1_min = arr_1d if all_fin else np.where(fin1, arr_1d, np.inf)
                a1_max = arr_1d if all_fin else np.where(fin1, arr_1d, -np.inf)
                g_parts.append(np.array([int(np.argmin(a1_min)), int(np.argmax(a1_max))], dtype=np.intp))
            if len(nonfin_rows) > 0:
                rem_nf = max(0, min(len(nonfin_rows), (target_pts - 24) // 3))
                if rem_nf > 0:
                    g_parts.append(nonfin_rows[np.linspace(0, len(nonfin_rows) - 1, rem_nf, dtype=np.intp)])
            cur_m = len(np.unique(np.concatenate(g_parts)))
            allow_tail = max(0, min(len(tail_grid), int(0.30 * target_pts), target_pts - cur_m))
            if allow_tail > 1:
                g_parts.append(tail_grid[np.linspace(0, len(tail_grid) - 1, allow_tail, dtype=np.intp)])
            mand = np.unique(np.concatenate(g_parts))
            if len(mand) >= target_pts:
                sel_m = np.linspace(0, len(mand) - 1, target_pts, dtype=np.intp)
                keep_idx = mand[sel_m]
                keep_idx[0] = 0
                keep_idx[-1] = n_c - 1
                keep_idx = np.unique(keep_idx)
            else:
                rem_cand = keep_idx[~np.isin(keep_idx, mand)]
                need = target_pts - len(mand)
                if len(rem_cand) > need:
                    picked = rem_cand[np.linspace(0, len(rem_cand) - 1, need, dtype=np.intp)]
                    keep_idx = np.unique(np.concatenate((mand, picked)))
                else:
                    keep_idx = np.unique(np.concatenate((mand, rem_cand)))
        return t_in[keep_idx], p_in[keep_idx], s_in[keep_idx], v_in[keep_idx], vt_in[keep_idx], a_in[keep_idx], at_in[keep_idx]

    @staticmethod
    def _resolve_rpy_source(rpy_val, q_val=None):
        if rpy_val is not None:
            return _unwrap_rpy_deg_finite(np.asarray(rpy_val, dtype=np.float64).reshape((-1, 3)))
        if q_val is not None:
            return _unwrap_rpy_deg_finite(extract_tcp_rpy_deg_from_joints(q_val, unwrap=True))
        return None

    def _compute_space_kinematics(self, t_work, p_work, grid_work, *, space=None, v_buf=None, a_buf=None, at_buf=None, grad_scratch_3d=None):
        sp = space or getattr(self, "display_space", "xyz")
        p_fin = _fast_all_finite(p_work)
        use_sm = False
        if not p_fin:
            v = _compute_segmented_derivative(t_work, p_work, order=1, smooth_staircase=True, window_s=0.075, grid=grid_work)
            a = _compute_segmented_derivative(t_work, p_work, order=2, smooth_staircase=True, window_s=0.075, grid=grid_work)
            if v_buf is not None:
                v_buf[:] = v
                v = v_buf
            if a_buf is not None:
                a_buf[:] = a
                a = a_buf
        else:
            use_sm = _is_quantized_staircase(p_work, t_work)
            if use_sm:
                v = smooth_quantized_derivatives(t_work, p_work, order=1, window_s=0.075, grid=grid_work)
                a = smooth_quantized_derivatives(t_work, p_work, order=2, window_s=0.075, grid=grid_work)
                if v_buf is not None:
                    v_buf[:] = v
                    v = v_buf
                if a_buf is not None:
                    a_buf[:] = a
                    a = a_buf
            else:
                v = _apply_time_diff_grid(p_work, grid_work, out=v_buf, scratch=grad_scratch_3d)
                a = _apply_time_diff_grid(v, grid_work, out=a_buf, scratch=grad_scratch_3d)
        if sp == "rpy":
            v_reg, omega_exact, had_gl = _regularize_rpy_rates_near_gimbal_lock(
                p_work, v, grid=grid_work, use_smooth=use_sm, window_s=0.075
            )
            if had_gl:
                if v_buf is not None:
                    v_buf[:] = v_reg
                    v = v_buf
                else:
                    v = v_reg
                a = _apply_time_diff_grid(v, grid_work, out=a_buf, scratch=grad_scratch_3d)
            omega = omega_exact if had_gl else _rpy_rates_to_so3_omega_deg_s(p_work, v)
            vt = np.sqrt(omega[:, 0] ** 2 + omega[:, 1] ** 2 + omega[:, 2] ** 2)
            if not _fast_all_finite(omega):
                alpha = _compute_segmented_derivative(t_work, omega, order=1, smooth_staircase=False, window_s=0.075, grid=grid_work)
            elif use_sm and not had_gl:
                alpha = smooth_quantized_derivatives(t_work, omega, order=1, window_s=0.075, grid=grid_work)
            else:
                alpha = _apply_time_diff_grid(omega, grid_work)
            at = np.sqrt(alpha[:, 0] ** 2 + alpha[:, 1] ** 2 + alpha[:, 2] ** 2)
        else:
            vt = np.sqrt(v[:, 0] ** 2 + v[:, 1] ** 2 + v[:, 2] ** 2)
            at = np.sqrt(a[:, 0] ** 2 + a[:, 1] ** 2 + a[:, 2] ** 2)
        if at_buf is not None:
            at_buf[:] = at
            at = at_buf
        return v, vt, a, at, p_fin

    def _plot_aux_cartesian_source(self, target_lines, base_times, pts_src, src_times=None, eff_t_end=None, window_bounds=None):
        if not target_lines:
            return
        if pts_src is None or base_times is None:
            self._clear_lines_map(target_lines)
            return
        try:
            p_raw = pts_src if (isinstance(pts_src, np.ndarray) and pts_src.dtype == np.float64 and pts_src.ndim == 2 and pts_src.shape[1] == 3) else np.asarray(pts_src, dtype=np.float64).reshape((-1, 3))
        except (ValueError, TypeError):
            self._clear_lines_map(target_lines)
            return
        t_src_raw = base_times if src_times is None else src_times
        t_raw = t_src_raw if (isinstance(t_src_raw, np.ndarray) and t_src_raw.dtype == np.float64 and t_src_raw.ndim == 1) else np.asarray(t_src_raw, dtype=np.float64).ravel()
        if len(t_raw) < 2 or len(p_raw) < 2:
            self._clear_lines_map(target_lines)
            return
        if eff_t_end is not None and eff_t_end > 0.0:
            m_end = t_raw <= (eff_t_end + 1e-9)
            cnt_end = int(np.count_nonzero(m_end))
            if cnt_end < 2:
                self._clear_lines_map(target_lines)
                return
            if cnt_end < len(t_raw):
                if len(p_raw) == len(t_raw):
                    p_raw = p_raw[m_end]
                t_raw = t_raw[m_end]
        n_s = len(t_raw)
        if _fast_all_finite(t_raw) and float(np.min(np.diff(t_raw))) <= 1e-9:
            rm = np.maximum.accumulate(t_raw)
            kp = np.empty(n_s, dtype=bool)
            kp[0] = True
            kp[1:] = t_raw[1:] > (rm[:-1] + 1e-9)
            if int(np.count_nonzero(kp)) >= 2:
                if len(p_raw) == n_s:
                    p_raw = p_raw[kp]
                t_raw = t_raw[kp]
                n_s = len(t_raw)
        if n_s < 2 or len(p_raw) < 2:
            self._clear_lines_map(target_lines)
            return
        sp_cur = getattr(self, "display_space", "xyz")
        if sp_cur == "rpy":
            p_raw = _unwrap_rpy_deg_finite(p_raw)
        grid_s = _prepare_time_diff_grid(t_raw)
        t_s = grid_s[0]
        if len(p_raw) != n_s:
            p_s = align_series_to_time(t_s, p_raw, cols=3)
            if p_s is None:
                self._clear_lines_map(target_lines)
                return
        else:
            p_s = p_raw
        s_s = _compute_segmented_arc_length(p_s)
        if window_bounds is not None:
            lo_w, hi_w = window_bounds
            i0 = int(np.searchsorted(t_s, lo_w, side="left"))
            i1 = int(np.searchsorted(t_s, hi_w, side="right"))
            s0 = max(0, i0 - 1)
            s1 = min(n_s, i1 + 1)
            if s1 - s0 < 2:
                s0 = max(0, min(s0, n_s - 2))
                s1 = min(n_s, s0 + 2)
            g0 = max(0, s0 - 2)
            g1 = min(n_s, s1 + 2)
            trim0 = s0 - g0
            trim1 = trim0 + (s1 - s0)
            p_work = p_s[g0:g1]
            grid_work = _prepare_time_diff_grid(t_s[g0:g1])
            t_work = grid_work[0]
            s_sub = s_s[s0:s1]
        else:
            p_work = p_s
            grid_work = grid_s
            t_work = t_s
            trim0 = 0
            trim1 = n_s
            s_sub = s_s
        v_w, vt_w, a_w, at_w, p_fin = self._compute_space_kinematics(t_work, p_work, grid_work, space=sp_cur)
        t_plot = t_work[trim0:trim1]
        p_plot = p_work[trim0:trim1]
        v_plot = v_w[trim0:trim1]
        vt_plot = vt_w[trim0:trim1]
        a_plot = a_w[trim0:trim1]
        at_plot = at_w[trim0:trim1]
        s_plot = s_sub
        if len(t_plot) > 1500:
            t_plot, p_plot, s_plot, v_plot, vt_plot, a_plot, at_plot = self._decimate_cartesian_channels(
                t_plot, p_plot, s_plot, v_plot, vt_plot, a_plot, at_plot, p_fin
            )
        for tbl_k, arr3, arr1 in (("vi_tri", p_plot, s_plot), ("van_toc", v_plot, vt_plot), ("gia_toc", a_plot, at_plot)):
            t_vis = bool(self.table_visible.get(tbl_k, True))
            vis_map = self.single_line_visible[tbl_k]
            l_map = target_lines[tbl_k]
            for c_idx, c_key in enumerate(("x", "y", "z")):
                l_map[c_key].set_visible(bool(t_vis and vis_map[c_key]))
                l_map[c_key].set_data(t_plot, arr3[:, c_idx])
            l_map["tangential"].set_visible(bool(t_vis and vis_map["tangential"]))
            l_map["tangential"].set_data(t_plot, arr1)

    _UNSET_CALC = object()

    def set_step_scales(self, step_scales=None, *, ppr=None, k6_ppr=None, enc_scales=None):
        self.step_scales = resolve_step_scales(step_scales, ppr=ppr, k6_ppr=k6_ppr) if (step_scales is not None or ppr is not None or k6_ppr is not None) else None
        if enc_scales is not None:
            self.enc_scales = resolve_step_scales(enc_scales)
        return self.step_scales
    def set_motion_mode_info(self, mode_info=None):
        return _apply_figure_mode_badge(self, mode_info)
    def set_data(self, times, xyz_points=None, t_xyz=None, *, preserve_view=False, t_end=None, markers=None, stm_times=None, stm_xyz=None, enc_times=None, enc_xyz=None, calc_times=None, calc_xyz=_UNSET_CALC, xyz_calc=_UNSET_CALC, xyz_stm=None, xyz_enc=None, rpy_calc=_UNSET_CALC, rpy_stm=None, rpy_enc=None, q_calc=None, q_stm=None, q_enc=None, joint_angles=None, t_stm=None, t_enc=None, t_calc=None, **kwargs):
        _mm_set = "motion_mode" in kwargs or (isinstance(xyz_points, dict) and "motion_mode" in xyz_points)
        _mm = kwargs.get("motion_mode")
        if _mm is None and isinstance(xyz_points, dict):
            _mm = xyz_points.get("motion_mode")
        if _mm is not None or _mm_set:
            self.set_motion_mode_info(_mm)
        if any(k in kwargs for k in ("step_scales", "ppr", "k6_ppr", "enc_scales")):
            if kwargs.get("step_scales") is not None or kwargs.get("ppr") is not None or kwargs.get("k6_ppr") is not None:
                self.step_scales = resolve_step_scales(kwargs.get("step_scales"), ppr=kwargs.get("ppr"), k6_ppr=kwargs.get("k6_ppr"))
            if kwargs.get("enc_scales") is not None:
                self.enc_scales = resolve_step_scales(kwargs.get("enc_scales"))
        cmd_steps_in = kwargs.get("commanded_steps") if kwargs.get("commanded_steps") is not None else kwargs.get("stm_steps")
        if q_stm is None and cmd_steps_in is not None:
            q_stm = steps_to_degrees_batch(cmd_steps_in, step_scales=getattr(self, "step_scales", None))
        enc_cnt_in = kwargs.get("encoder_counts") if kwargs.get("encoder_counts") is not None else kwargs.get("enc_counts")
        if q_enc is None and enc_cnt_in is not None:
            eff_esc = getattr(self, "enc_scales", None)
            q_enc = steps_to_degrees_batch(enc_cnt_in, step_scales=(eff_esc if eff_esc is not None else _STD_ENC_COUNTS_PER_DEG))
        if t_end is not None and float(t_end) > 0.0:
            self.t_end_limit = float(t_end)
            self._stream_plot_frozen = True
        eff_t_end = float(t_end) if (t_end is not None and float(t_end) > 0.0) else getattr(self, "t_end_limit", None)
        explicit_calc_none = (
            (calc_xyz is None or xyz_calc is None)
            and (calc_xyz is self._UNSET_CALC or calc_xyz is None)
            and (xyz_calc is self._UNSET_CALC or xyz_calc is None)
        )
        if calc_xyz is self._UNSET_CALC:
            calc_xyz = None
        if xyz_calc is self._UNSET_CALC:
            xyz_calc = None
        if rpy_calc is self._UNSET_CALC:
            rpy_calc = None
        if q_calc is None and joint_angles is not None:
            q_calc = joint_angles
        multi_mode = (
            isinstance(xyz_points, dict)
            or calc_xyz is not None
            or xyz_calc is not None
            or stm_xyz is not None
            or xyz_stm is not None
            or enc_xyz is not None
            or xyz_enc is not None
            or rpy_calc is not None
            or rpy_stm is not None
            or rpy_enc is not None
            or q_calc is not None
            or q_stm is not None
            or q_enc is not None
            or explicit_calc_none
        )
        dict_had_calc_key = False
        if isinstance(xyz_points, dict):
            d_pts = xyz_points
            dict_had_calc_key = ("calc" in d_pts or "cmd" in d_pts)
            if calc_xyz is None and xyz_calc is None:
                calc_xyz = d_pts.get("calc") if d_pts.get("calc") is not None else d_pts.get("cmd")
            if stm_xyz is None and xyz_stm is None:
                stm_xyz = d_pts.get("stm")
            if enc_xyz is None and xyz_enc is None:
                enc_xyz = d_pts.get("enc")
            if rpy_calc is None:
                rpy_calc = d_pts.get("rpy_calc")
            if rpy_stm is None:
                rpy_stm = d_pts.get("rpy_stm")
            if rpy_enc is None:
                rpy_enc = d_pts.get("rpy_enc")
            if q_calc is None:
                q_calc = d_pts.get("q_calc") if d_pts.get("q_calc") is not None else d_pts.get("joint_angles")
            if q_stm is None:
                q_stm = d_pts.get("q_stm")
            if q_enc is None:
                q_enc = d_pts.get("q_enc")
            xyz_points = None
        eff_calc_xyz = calc_xyz if calc_xyz is not None else xyz_calc
        eff_stm_xyz = stm_xyz if stm_xyz is not None else xyz_stm
        eff_enc_xyz = enc_xyz if enc_xyz is not None else xyz_enc
        if eff_calc_xyz is None and xyz_points is None and q_calc is not None and not explicit_calc_none and getattr(self, "display_space", "xyz") != "rpy":
            try:
                qc_fk = np.asarray(q_calc, dtype=np.float64).reshape((-1, 6))
                if len(qc_fk) >= 2:
                    eff_calc_xyz = np.full((len(qc_fk), 3), np.nan, dtype=np.float64)
                    fin_qc = np.all(np.isfinite(qc_fk), axis=1)
                    if np.any(fin_qc):
                        eff_calc_xyz[fin_qc] = fk_tcp_batch(np.radians(qc_fk[fin_qc]))
            except Exception:
                pass
        if eff_stm_xyz is None and q_stm is not None and getattr(self, "display_space", "xyz") != "rpy":
            try:
                qs_fk = np.asarray(q_stm, dtype=np.float64).reshape((-1, 6))
                if len(qs_fk) >= 2:
                    eff_stm_xyz = np.full((len(qs_fk), 3), np.nan, dtype=np.float64)
                    fin_qs = np.all(np.isfinite(qs_fk), axis=1)
                    if np.any(fin_qs):
                        eff_stm_xyz[fin_qs] = fk_tcp_batch(np.radians(qs_fk[fin_qs]))
            except Exception:
                pass
        if eff_enc_xyz is None and q_enc is not None and getattr(self, "display_space", "xyz") != "rpy":
            try:
                qe_fk = np.asarray(q_enc, dtype=np.float64).reshape((-1, 6))
                if len(qe_fk) >= 2:
                    eff_enc_xyz = np.full((len(qe_fk), 3), np.nan, dtype=np.float64)
                    fin_qe = np.all(np.isfinite(qe_fk), axis=1)
                    if np.any(fin_qe):
                        eff_enc_xyz[fin_qe] = fk_tcp_batch(np.radians(qe_fk[fin_qe]))
            except Exception:
                pass
        _saved_calc_xyz = eff_calc_xyz if eff_calc_xyz is not None else xyz_points
        _saved_stm_xyz = eff_stm_xyz
        _saved_enc_xyz = eff_enc_xyz
        sp_cur = getattr(self, "display_space", "xyz")
        if sp_cur == "rpy":
            eff_calc_xyz = self._resolve_rpy_source(rpy_calc, q_calc)
            eff_stm_xyz = self._resolve_rpy_source(rpy_stm, q_stm)
            eff_enc_xyz = self._resolve_rpy_source(rpy_enc, q_enc)
            xyz_points = eff_calc_xyz
        eff_calc_t = calc_times if calc_times is not None else t_calc
        eff_stm_t = stm_times if stm_times is not None else t_stm
        eff_enc_t = enc_times if enc_times is not None else t_enc
        if multi_mode and sp_cur != "rpy":
            if eff_calc_xyz is not None:
                xyz_points = eff_calc_xyz
                if t_xyz is None and eff_calc_t is not None:
                    t_xyz = eff_calc_t
            elif xyz_points is not None and not dict_had_calc_key and not explicit_calc_none:
                eff_calc_xyz = xyz_points
            else:
                xyz_points = None
                eff_calc_xyz = None
        elif sp_cur == "rpy" and eff_calc_xyz is not None and t_xyz is None and eff_calc_t is not None:
            t_xyz = eff_calc_t
        has_any_saved = (
            _saved_calc_xyz is not None
            or _saved_stm_xyz is not None
            or _saved_enc_xyz is not None
            or rpy_calc is not None or rpy_stm is not None or rpy_enc is not None
            or q_calc is not None or q_stm is not None or q_enc is not None
        )
        if times is None or (xyz_points is None and eff_stm_xyz is None and eff_enc_xyz is None and not (sp_cur == "rpy" and has_any_saved)):
            self.clear()
            return
        t_raw = times if (isinstance(times, np.ndarray) and times.dtype == np.float64 and times.ndim == 1) else np.asarray(times, dtype=np.float64).ravel()
        n_full = len(t_raw)
        if eff_t_end is not None and eff_t_end > 0.0 and n_full > 0:
            mask_t = t_raw <= (eff_t_end + 1e-9)
            n_keep = int(np.count_nonzero(mask_t))
            if n_keep < 2:
                self._stream_plot_frozen = True
                t_raw = t_raw[:0]
                if t_xyz is None:
                    xyz_points = None
                    eff_calc_xyz = None
                    _saved_calc_xyz = None
                if eff_stm_t is None:
                    eff_stm_xyz = None
                    _saved_stm_xyz = None
                if eff_enc_t is None:
                    eff_enc_xyz = None
                    _saved_enc_xyz = None
            elif n_keep < n_full:
                t_raw = t_raw[mask_t]
                if t_xyz is None:
                    if xyz_points is not None and len(xyz_points) == n_full:
                        xyz_points = np.asarray(xyz_points, dtype=np.float64)[mask_t]
                        eff_calc_xyz = xyz_points
                    if _saved_calc_xyz is not None and len(_saved_calc_xyz) == n_full:
                        _saved_calc_xyz = np.asarray(_saved_calc_xyz, dtype=np.float64)[mask_t]
                if eff_stm_t is None:
                    if eff_stm_xyz is not None and len(eff_stm_xyz) == n_full:
                        eff_stm_xyz = np.asarray(eff_stm_xyz, dtype=np.float64)[mask_t]
                    if _saved_stm_xyz is not None and len(_saved_stm_xyz) == n_full:
                        _saved_stm_xyz = np.asarray(_saved_stm_xyz, dtype=np.float64)[mask_t]
                if eff_enc_t is None:
                    if eff_enc_xyz is not None and len(eff_enc_xyz) == n_full:
                        eff_enc_xyz = np.asarray(eff_enc_xyz, dtype=np.float64)[mask_t]
                    if _saved_enc_xyz is not None and len(_saved_enc_xyz) == n_full:
                        _saved_enc_xyz = np.asarray(_saved_enc_xyz, dtype=np.float64)[mask_t]
            if t_xyz is not None and xyz_points is not None:
                tx_arr = np.asarray(t_xyz, dtype=np.float64).ravel()
                px_arr = np.asarray(xyz_points, dtype=np.float64).reshape((-1, 3))
                if len(tx_arr) == len(px_arr):
                    m_tx = tx_arr <= (eff_t_end + 1e-9)
                    if int(np.count_nonzero(m_tx)) < 2:
                        xyz_points = None
                        eff_calc_xyz = None
                        t_xyz = None
                    elif int(np.count_nonzero(m_tx)) < len(tx_arr):
                        t_xyz = tx_arr[m_tx]
                        xyz_points = px_arr[m_tx]
                        eff_calc_xyz = xyz_points
            if eff_stm_t is not None and eff_stm_xyz is not None:
                ts_arr = np.asarray(eff_stm_t, dtype=np.float64).ravel()
                ps_arr = np.asarray(eff_stm_xyz, dtype=np.float64).reshape((-1, 3))
                if len(ts_arr) == len(ps_arr):
                    m_ts = ts_arr <= (eff_t_end + 1e-9)
                    if int(np.count_nonzero(m_ts)) < 2:
                        eff_stm_xyz = None
                        eff_stm_t = None
                    elif int(np.count_nonzero(m_ts)) < len(ts_arr):
                        eff_stm_t = ts_arr[m_ts]
                        eff_stm_xyz = ps_arr[m_ts]
            if eff_enc_t is not None and eff_enc_xyz is not None:
                te_arr = np.asarray(eff_enc_t, dtype=np.float64).ravel()
                pe_arr = np.asarray(eff_enc_xyz, dtype=np.float64).reshape((-1, 3))
                if len(te_arr) == len(pe_arr):
                    m_te = te_arr <= (eff_t_end + 1e-9)
                    if int(np.count_nonzero(m_te)) < 2:
                        eff_enc_xyz = None
                        eff_enc_t = None
                    elif int(np.count_nonzero(m_te)) < len(te_arr):
                        eff_enc_t = te_arr[m_te]
                        eff_enc_xyz = pe_arr[m_te]
            if len(t_raw) >= 2 and float(t_raw[-1]) >= eff_t_end - 1e-6:
                self._stream_plot_frozen = True
        self._last_data = (t_raw, _saved_calc_xyz if sp_cur == "rpy" else xyz_points)
        self._last_t_xyz = t_xyz
        self._last_extra_sources = {
            "stm_xyz": _saved_stm_xyz,
            "stm_times": eff_stm_t,
            "enc_xyz": _saved_enc_xyz,
            "enc_times": eff_enc_t,
            "calc_xyz": _saved_calc_xyz,
            "calc_times": eff_calc_t,
            "rpy_calc": rpy_calc,
            "rpy_stm": rpy_stm,
            "rpy_enc": rpy_enc,
            "q_calc": q_calc,
            "q_stm": q_stm,
            "q_enc": q_enc,
            "t_end": eff_t_end,
            "multi_mode": multi_mode,
        }
        self._last_multi_data = dict(self._last_extra_sources)
        if getattr(self, "_custom_time_window", None) is not None:
            self.set_time_window(*self._custom_time_window)
            return
        if xyz_points is None:
            if len(t_raw) < 2 and eff_stm_xyz is None and eff_enc_xyz is None:
                self._t_cache = None
            self._clear_lines_map(self.lines)
            self._plot_aux_cartesian_source(getattr(self, "stm_lines", None), t_raw, eff_stm_xyz, src_times=eff_stm_t, eff_t_end=eff_t_end)
            self._plot_aux_cartesian_source(getattr(self, "enc_lines", None), t_raw, eff_enc_xyz, src_times=eff_enc_t, eff_t_end=eff_t_end)
            toolbar_busy = bool(self.toolbar is not None and getattr(self.toolbar, "mode", ""))
            view_locked = bool(preserve_view or toolbar_busy or getattr(self, "_user_view_locked", False))
            if not view_locked and len(t_raw) >= 2:
                min_t = max(0.0, float(t_raw[0]))
                max_t = min(float(t_raw[-1]), float(eff_t_end)) if (eff_t_end is not None and eff_t_end > 0.0) else float(t_raw[-1])
                if max_t <= min_t + 1e-9:
                    min_t = 0.0
                    max_t = max(float(eff_t_end) if (eff_t_end is not None and eff_t_end > 0.0) else float(t_raw[-1]), 1e-3)
                pad_x = 0.0 if (eff_t_end is not None and eff_t_end > 0.0) else (max(0.05 * (max_t - min_t), 1e-3) if max_t > min_t else 0.1)
                for tbl in self.tables:
                    if self.table_visible[tbl] and not self._is_axis_user_zoomed(tbl):
                        ax = self.axes[tbl]
                        ax.set_xlim(min_t, max_t + pad_x)
                        if any(self.single_line_visible[tbl].values()):
                            _autoscale_2d_y_with_floor(ax, self._get_min_y_span(tbl))
                        self._auto_limits[tbl] = (ax.get_xlim(), ax.get_ylim())
            elif not view_locked and eff_t_end is not None and eff_t_end > 0.0:
                hi_empty = max(float(eff_t_end), 1e-3)
                for tbl in self.tables:
                    ax = self.axes[tbl]
                    ax.set_xlim(0.0, hi_empty)
                    self._auto_limits[tbl] = (ax.get_xlim(), ax.get_ylim())
            if self.canvas is not None:
                self.canvas.draw_idle()
            return
        p = xyz_points if (isinstance(xyz_points, np.ndarray) and xyz_points.dtype == np.float64 and xyz_points.ndim == 2 and xyz_points.shape[1] == 3) else np.asarray(xyz_points, dtype=np.float64).reshape((-1, 3))
        if len(t_raw) < 2 or len(p) < 2:
            self._t_cache = None
            self._clear_lines_map(self.lines)
            self._plot_aux_cartesian_source(getattr(self, "stm_lines", None), t_raw, eff_stm_xyz, src_times=eff_stm_t, eff_t_end=eff_t_end)
            self._plot_aux_cartesian_source(getattr(self, "enc_lines", None), t_raw, eff_enc_xyz, src_times=eff_enc_t, eff_t_end=eff_t_end)
            if eff_t_end is not None and eff_t_end > 0.0:
                hi_empty = max(float(eff_t_end), 1e-3)
                for tbl in self.tables:
                    ax = self.axes[tbl]
                    ax.set_xlim(0.0, hi_empty)
                    self._auto_limits[tbl] = (ax.get_xlim(), ax.get_ylim())
            if self.canvas is not None:
                self.canvas.draw_idle()
            return
        n = len(t_raw)
        if _fast_all_finite(t_raw) and float(np.min(np.diff(t_raw))) <= 1e-9:
            run_max_d = np.maximum.accumulate(t_raw)
            keep_d = np.empty(n, dtype=bool)
            keep_d[0] = True
            keep_d[1:] = t_raw[1:] > (run_max_d[:-1] + 1e-9)
            if int(np.sum(keep_d)) >= 2:
                if t_xyz is None and len(p) == n:
                    p = p[keep_d]
                t_raw = t_raw[keep_d]
                n = len(t_raw)
        if sp_cur == "rpy":
            p = _unwrap_rpy_deg_finite(p)
        grid = _prepare_time_diff_grid(t_raw)
        t = grid[0]
        if t_xyz is not None or len(p) != n:
            pbuf = getattr(self, "_p_align_buf", None)
            if pbuf is None or pbuf.shape != (n, 3):
                pbuf = np.empty((n, 3), dtype=np.float64)
                self._p_align_buf = pbuf
            p = align_series_to_time(t, p, src_times=t_xyz, cols=3, out=pbuf)
            if p is None:
                return
        s_arc = getattr(self, "_s_buf", None)
        if s_arc is None or s_arc.shape != (n,):
            s_arc = np.empty(n, dtype=np.float64)
            self._s_buf = s_arc
        s_arc = _compute_segmented_arc_length(p, out=s_arc)
        p_mid = p[n >> 1]
        t_sig = (
            sp_cur, n, len(p),
            float(t_raw[0]), float(t_raw[n >> 2]), float(t_raw[n >> 1]), float(t_raw[(3 * n) >> 2]), float(t_raw[-1]),
            float(p[0, 0]), float(p[0, 1]), float(p[0, 2]),
            float(p_mid[0]), float(p_mid[1]), float(p_mid[2]),
            float(p[-1, 0]), float(p[-1, 1]), float(p[-1, 2]),
        )
        self._t_cache = (t_sig, t, s_arc, p)
        grad_scratch_3d = None
        if not grid[1] and n > 2:
            gs3 = getattr(self, "_grad_scratch_3d", None)
            if gs3 is None or gs3.shape != (n - 2, 3):
                gs3 = np.empty((n - 2, 3), dtype=np.float64)
                self._grad_scratch_3d = gs3
            grad_scratch_3d = gs3
        v_buf = getattr(self, "_v_buf", None)
        if v_buf is None or v_buf.shape != (n, 3):
            v_buf = np.empty((n, 3), dtype=np.float64)
            self._v_buf = v_buf
        a_buf = getattr(self, "_a_buf", None)
        if a_buf is None or a_buf.shape != (n, 3):
            a_buf = np.empty((n, 3), dtype=np.float64)
            self._a_buf = a_buf
        at_buf = getattr(self, "_at_buf", None)
        if at_buf is None or at_buf.shape != (n,):
            at_buf = np.empty(n, dtype=np.float64)
            self._at_buf = at_buf
        v, vt, a, at, p_all_fin = self._compute_space_kinematics(
            t, p, grid, space=sp_cur, v_buf=v_buf, a_buf=a_buf, at_buf=at_buf, grad_scratch_3d=grad_scratch_3d
        )
        use_decimation = n > 1500
        if use_decimation:
            t_plot, p_plot, s_plot, v_plot, vt_plot, a_plot, at_plot = self._decimate_cartesian_channels(
                t, p, s_arc, v, vt, a, at, p_all_fin
            )
        else:
            t_plot = t
            p_plot = p
            s_plot = s_arc
            v_plot = v
            vt_plot = vt
            a_plot = a
            at_plot = at
        for tbl_k, arr3, arr1 in (("vi_tri", p_plot, s_plot), ("van_toc", v_plot, vt_plot), ("gia_toc", a_plot, at_plot)):
            t_vis = bool(self.table_visible.get(tbl_k, True))
            vis_map = self.single_line_visible[tbl_k]
            lines_map = self.lines[tbl_k]
            for c_idx, c_key in enumerate(("x", "y", "z")):
                lines_map[c_key].set_visible(bool(t_vis and vis_map[c_key]))
                lines_map[c_key].set_data(t_plot, arr3[:, c_idx])
            lines_map["tangential"].set_visible(bool(t_vis and vis_map["tangential"]))
            lines_map["tangential"].set_data(t_plot, arr1)
        self._plot_aux_cartesian_source(getattr(self, "stm_lines", None), t_raw, eff_stm_xyz, src_times=eff_stm_t, eff_t_end=eff_t_end)
        self._plot_aux_cartesian_source(getattr(self, "enc_lines", None), t_raw, eff_enc_xyz, src_times=eff_enc_t, eff_t_end=eff_t_end)
        toolbar_busy = bool(self.toolbar is not None and getattr(self.toolbar, "mode", ""))
        view_locked = bool(preserve_view or toolbar_busy or getattr(self, "_user_view_locked", False))
        if not view_locked:
            min_t = max(0.0, float(t_plot[0]))
            max_t = min(float(t_plot[-1]), float(eff_t_end)) if (eff_t_end is not None and eff_t_end > 0.0) else float(t_plot[-1])
            if max_t <= min_t + 1e-9:
                min_t = 0.0
                max_t = max(float(eff_t_end) if (eff_t_end is not None and eff_t_end > 0.0) else float(t_plot[-1]), 1e-3)
            pad_x = 0.0 if (eff_t_end is not None and eff_t_end > 0.0) else (max(0.05 * (max_t - min_t), 1e-3) if max_t > min_t else 0.1)
            for tbl in self.tables:
                if self.table_visible[tbl] and not self._is_axis_user_zoomed(tbl):
                    ax = self.axes[tbl]
                    cur_xlim = ax.get_xlim()
                    if min_t < cur_xlim[0] or max_t > cur_xlim[1] or cur_xlim[1] > max_t + max(2.0 * pad_x, 1e-6) or abs(cur_xlim[0] - min_t) > 1e-6:
                        ax.set_xlim(min_t, max_t + pad_x)
                    if any(self.single_line_visible[tbl].values()):
                        _autoscale_2d_y_with_floor(ax, self._get_min_y_span(tbl))
                    self._auto_limits[tbl] = (ax.get_xlim(), ax.get_ylim())
        if self.canvas is not None:
            self.canvas.draw_idle()
    def get_tcp_path_length(self):
        if self._last_data is None:
            return 0.0
        _, pts = self._last_data
        if pts is None:
            return 0.0
        try:
            p = np.asarray(pts, dtype=float).reshape((-1, 3))
        except (ValueError, TypeError):
            return 0.0
        if len(p) < 2:
            return 0.0
        if not _fast_all_finite(p):
            p = p[np.all(np.isfinite(p), axis=1)]
            if len(p) < 2:
                return 0.0
        return float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)))
    def get_path_efficiency(self):
        if self._last_data is None:
            return 1.0
        _, pts = self._last_data
        if pts is None:
            return 1.0
        try:
            p = np.asarray(pts, dtype=float).reshape((-1, 3))
        except (ValueError, TypeError):
            return 1.0
        if len(p) < 2:
            return 1.0
        if not _fast_all_finite(p):
            p = p[np.all(np.isfinite(p), axis=1)]
            if len(p) < 2:
                return 1.0
        straight_dist = float(np.linalg.norm(p[-1] - p[0]))
        diffs = np.diff(p, axis=0)
        arc_len = float(np.sum(np.linalg.norm(diffs, axis=1)))
        if arc_len <= 1e-9:
            return 1.0
        return float(min(1.0, straight_dist / arc_len))
    def export_csv(self, filepath):
        if self._last_data is None:
            return False
        t, pts = self._last_data
        extra_src = getattr(self, "_last_extra_sources", None) or {}
        sp_cur = getattr(self, "display_space", "xyz")
        is_rpy = (sp_cur == "rpy")
        if is_rpy:
            pts = self._resolve_rpy_source(extra_src.get("rpy_calc"), extra_src.get("q_calc"))
        if pts is None:
            return False
        t_xyz = getattr(self, "_last_t_xyz", None)
        t_raw = np.asarray(t, dtype=np.float64).ravel()
        p = np.asarray(pts, dtype=np.float64).reshape((-1, 3))
        if len(t_raw) == 0 or len(p) == 0:
            return False
        if is_rpy:
            p = _unwrap_rpy_deg_finite(p)
        t_safe = _sanitize_monotonic_time(t_raw)
        if t_xyz is not None or len(t_raw) != len(p):
            if len(t_safe) < 2 or len(p) < 2:
                return False
            p = align_series_to_time(t_safe, p, src_times=t_xyz, cols=3)
            if p is None:
                return False
        t_arr = t_safe.reshape((-1, 1))
        if len(p) > 1:
            s_arc = _compute_segmented_arc_length(p).reshape((-1, 1))
        else:
            s_arc = np.zeros((1, 1), dtype=np.float64)
        if len(p) >= 3:
            grid_exp = _prepare_time_diff_grid(t_safe)
            v, vt, a, at, _ = self._compute_space_kinematics(grid_exp[0], p, grid_exp, space=sp_cur)
        else:
            v = np.zeros_like(p)
            vt = np.zeros(len(p), dtype=np.float64)
            a = np.zeros_like(p)
            at = np.zeros(len(p), dtype=np.float64)
        full = np.hstack([t_arr, p, s_arc, v, vt.reshape((-1, 1)), a, at.reshape((-1, 1))])
        if is_rpy:
            headers = ["time_s", "roll_deg", "pitch_deg", "yaw_deg", "theta_arc_deg", "droll_deg_s", "dpitch_deg_s", "dyaw_deg_s", "omega_rpy_deg_s", "ddroll_deg_s2", "ddpitch_deg_s2", "ddyaw_deg_s2", "alpha_rpy_deg_s2"]
        else:
            headers = ["time_s", "x_mm", "y_mm", "z_mm", "s_mm", "vx_mm_s", "vy_mm_s", "vz_mm_s", "vt_mm_s", "ax_mm_s2", "ay_mm_s2", "az_mm_s2", "at_mm_s2"]
        import csv
        try:
            with open(filepath, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(headers)
                writer.writerows(full)
            return True
        except (OSError, ValueError):
            return False
    def get_kinematic_peaks(self):
        if self._last_data is None:
            return None
        t, pts = self._last_data
        extra_src = getattr(self, "_last_extra_sources", None) or {}
        sp_cur = getattr(self, "display_space", "xyz")
        if sp_cur == "rpy":
            pts = self._resolve_rpy_source(extra_src.get("rpy_calc"), extra_src.get("q_calc"))
        t_xyz = getattr(self, "_last_t_xyz", None)
        if t is None or pts is None or len(t) < 3:
            return None
        t_raw = np.asarray(t, dtype=np.float64).ravel()
        p = np.asarray(pts, dtype=np.float64).reshape((-1, 3))
        if len(p) < 2:
            return None
        if sp_cur == "rpy":
            p = _unwrap_rpy_deg_finite(p)
        t_safe = _sanitize_monotonic_time(t_raw)
        if t_xyz is not None or len(t_raw) != len(p):
            if len(t_safe) < 2 or len(p) < 2:
                return None
            p = align_series_to_time(t_safe, p, src_times=t_xyz, cols=3)
            if p is None:
                return None
        if _fast_all_finite(p):
            t_u_p, p_u_p, _ = _coalesce_duplicate_time_samples(t_raw, p) if len(t_raw) == len(p) else (t_safe, p, None)
            grid = _prepare_time_diff_grid(t_u_p)
            v, vt, a, at, _ = self._compute_space_kinematics(grid[0], p_u_p, grid, space=sp_cur)
        else:
            grid = _prepare_time_diff_grid(t_safe)
            v, vt, a, at, _ = self._compute_space_kinematics(grid[0], p, grid, space=sp_cur)
            v = np.where(np.isfinite(v), v, 0.0)
            a = np.where(np.isfinite(a), a, 0.0)
            vt = np.where(np.isfinite(vt), vt, 0.0)
            at = np.where(np.isfinite(at), at, 0.0)
        norm_a = np.linalg.norm(a, axis=1)
        return {
            "max_tangential_speed_mm_s": float(np.max(vt)),
            "max_tangential_accel_mm_s2": float(np.max(np.abs(at))),
            "max_spatial_accel_mm_s2": float(np.max(norm_a)),
        }
    def set_time_window(self, t_min, t_max):
        lo = float(t_min)
        hi = float(t_max)
        if lo > hi:
            lo, hi = hi, lo
        self._time_window = (lo, hi)
        self._custom_time_window = (lo, hi)
        self._user_view_locked = True
        extra_src = getattr(self, "_last_extra_sources", None) or {}
        eff_end_w = extra_src.get("t_end") if extra_src.get("t_end") is not None else getattr(self, "t_end_limit", None)
        eff_hi = min(hi, float(eff_end_w)) if (eff_end_w is not None and float(eff_end_w) > 0.0) else hi
        if self._last_data is not None:
            times, xyz_points = self._last_data
            sp_cur = getattr(self, "display_space", "xyz")
            if sp_cur == "rpy":
                xyz_points = self._resolve_rpy_source(extra_src.get("rpy_calc"), extra_src.get("q_calc"))
            t_xyz = getattr(self, "_last_t_xyz", None)
            t_raw = times if (isinstance(times, np.ndarray) and times.dtype == np.float64 and times.ndim == 1) else np.asarray(times, dtype=np.float64).ravel()
            if eff_end_w is not None and float(eff_end_w) > 0.0 and len(t_raw) > 0:
                m_lim = t_raw <= (float(eff_end_w) + 1e-9)
                if int(np.count_nonzero(m_lim)) < 2:
                    t_raw = t_raw[:0]
                    if t_xyz is None:
                        xyz_points = None
                elif int(np.count_nonzero(m_lim)) < len(t_raw):
                    n_prev_t = len(t_raw)
                    t_raw = t_raw[m_lim]
                    if xyz_points is not None and t_xyz is None and len(xyz_points) == n_prev_t:
                        xyz_points = np.asarray(xyz_points, dtype=np.float64)[m_lim]
            if xyz_points is None:
                self._clear_lines_map(self.lines)
            else:
                p = xyz_points if (isinstance(xyz_points, np.ndarray) and xyz_points.dtype == np.float64 and xyz_points.ndim == 2 and xyz_points.shape[1] == 3) else np.asarray(xyz_points, dtype=np.float64).reshape((-1, 3))
                n = len(t_raw)
                if n >= 2 and _fast_all_finite(t_raw) and float(np.min(np.diff(t_raw))) <= 1e-9:
                    run_max_dw = np.maximum.accumulate(t_raw)
                    keep_dw = np.empty(n, dtype=bool)
                    keep_dw[0] = True
                    keep_dw[1:] = t_raw[1:] > (run_max_dw[:-1] + 1e-9)
                    if int(np.sum(keep_dw)) >= 2:
                        if t_xyz is None and len(p) == n:
                            p = p[keep_dw]
                        t_raw = t_raw[keep_dw]
                        n = len(t_raw)
                if n >= 2 and len(p) >= 2:
                    if sp_cur == "rpy":
                        p = _unwrap_rpy_deg_finite(p)
                    p_mid = p[len(p) >> 1]
                    t_sig = (
                        sp_cur, n, len(p),
                        float(t_raw[0]), float(t_raw[n >> 2]), float(t_raw[n >> 1]), float(t_raw[(3 * n) >> 2]), float(t_raw[-1]),
                        float(p[0, 0]), float(p[0, 1]), float(p[0, 2]),
                        float(p_mid[0]), float(p_mid[1]), float(p_mid[2]),
                        float(p[-1, 0]), float(p[-1, 1]), float(p[-1, 2]),
                    )
                    if self._t_cache is not None and len(self._t_cache) >= 3 and self._t_cache[0] == t_sig:
                        t = self._t_cache[1]
                        s_arc = self._t_cache[2]
                        if t_xyz is not None or len(p) != n:
                            p_align_buf = getattr(self, "_p_align_buf", None)
                            if p_align_buf is None or p_align_buf.shape != (n, 3):
                                p_align_buf = np.empty((n, 3), dtype=np.float64)
                                self._p_align_buf = p_align_buf
                            p = align_series_to_time(t, p, src_times=t_xyz, cols=3, out=p_align_buf)
                    else:
                        t = _sanitize_monotonic_time(t_raw)
                        if t_xyz is not None or len(p) != n:
                            p_align_buf = getattr(self, "_p_align_buf", None)
                            if p_align_buf is None or p_align_buf.shape != (n, 3):
                                p_align_buf = np.empty((n, 3), dtype=np.float64)
                                self._p_align_buf = p_align_buf
                            p = align_series_to_time(t, p, src_times=t_xyz, cols=3, out=p_align_buf)
                        if p is not None:
                            s_arc = getattr(self, "_s_buf", None)
                            if s_arc is None or s_arc.shape != (n,):
                                s_arc = np.empty(n, dtype=np.float64)
                                self._s_buf = s_arc
                            s_arc = _compute_segmented_arc_length(p, out=s_arc)
                            self._t_cache = (t_sig, t, s_arc, p)
                    if p is None:
                        self._clear_lines_map(self.lines)
                    else:
                        if self._t_cache is not None and len(self._t_cache) >= 4:
                            p = self._t_cache[3]
                        i0 = int(np.searchsorted(t, lo, side="left"))
                        i1 = int(np.searchsorted(t, eff_hi, side="right"))
                        s0 = max(0, i0 - 1)
                        s1 = min(n, i1 + 1)
                        if eff_end_w is not None and float(eff_end_w) > 0.0:
                            s1 = min(s1, int(np.searchsorted(t, float(eff_end_w) + 1e-9, side="right")))
                        if s1 - s0 < 2:
                            if eff_end_w is not None and float(eff_end_w) > 0.0 and int(np.count_nonzero(t <= float(eff_end_w) + 1e-9)) < 2:
                                self._clear_lines_map(self.lines)
                                s1 = s0
                            else:
                                s0 = max(0, min(s0, n - 2))
                                s1 = min(n, s0 + 2)
                        if s1 - s0 >= 2:
                            g0 = max(0, s0 - 2)
                            g1 = min(n, s1 + 2)
                            trim0 = s0 - g0
                            trim1 = trim0 + (s1 - s0)
                            p_pad = p[g0:g1]
                            grid_sub = _prepare_time_diff_grid(t[g0:g1])
                            m_pad = len(p_pad)
                            win_v = getattr(self, "_win_v_buf", None)
                            if win_v is None or win_v.shape != (m_pad, 3):
                                win_v = np.empty((m_pad, 3), dtype=np.float64)
                                self._win_v_buf = win_v
                            win_a = getattr(self, "_win_a_buf", None)
                            if win_a is None or win_a.shape != (m_pad, 3):
                                win_a = np.empty((m_pad, 3), dtype=np.float64)
                                self._win_a_buf = win_a
                            v_pad, vt_pad, a_pad, at_pad, pad_fin = self._compute_space_kinematics(
                                grid_sub[0], p_pad, grid_sub, space=sp_cur, v_buf=win_v, a_buf=win_a
                            )
                            t_sub = grid_sub[0][trim0:trim1]
                            p_sub = p_pad[trim0:trim1]
                            s_sub = s_arc[s0:s1]
                            v_sub = v_pad[trim0:trim1]
                            vt_sub = vt_pad[trim0:trim1]
                            a_sub = a_pad[trim0:trim1]
                            at_sub = at_pad[trim0:trim1]
                            m = s1 - s0
                            if m > 1500:
                                t_plot, p_plot, s_plot, v_plot, vt_plot, a_plot, at_plot = self._decimate_cartesian_channels(
                                    t_sub, p_sub, s_sub, v_sub, vt_sub, a_sub, at_sub, pad_fin
                                )
                            else:
                                t_plot = t_sub
                                p_plot = p_sub
                                s_plot = s_sub
                                v_plot = v_sub
                                vt_plot = vt_sub
                                a_plot = a_sub
                                at_plot = at_sub
                            self.lines["vi_tri"]["x"].set_data(t_plot, p_plot[:, 0])
                            self.lines["vi_tri"]["y"].set_data(t_plot, p_plot[:, 1])
                            self.lines["vi_tri"]["z"].set_data(t_plot, p_plot[:, 2])
                            self.lines["vi_tri"]["tangential"].set_data(t_plot, s_plot)
                            self.lines["van_toc"]["x"].set_data(t_plot, v_plot[:, 0])
                            self.lines["van_toc"]["y"].set_data(t_plot, v_plot[:, 1])
                            self.lines["van_toc"]["z"].set_data(t_plot, v_plot[:, 2])
                            self.lines["van_toc"]["tangential"].set_data(t_plot, vt_plot)
                            self.lines["gia_toc"]["x"].set_data(t_plot, a_plot[:, 0])
                            self.lines["gia_toc"]["y"].set_data(t_plot, a_plot[:, 1])
                            self.lines["gia_toc"]["z"].set_data(t_plot, a_plot[:, 2])
                            self.lines["gia_toc"]["tangential"].set_data(t_plot, at_plot)
                            for tbl in self.tables:
                                self.axes[tbl].set_visible(bool(self.table_visible.get(tbl, True)))
                                vis_map = self.single_line_visible[tbl]
                                for comp in ("x", "y", "z", "tangential"):
                                    self.lines[tbl][comp].set_visible(bool(self.table_visible.get(tbl, True) and vis_map.get(comp, True)))
                else:
                    self._clear_lines_map(self.lines)
            if sp_cur == "rpy":
                stm_src_w = self._resolve_rpy_source(extra_src.get("rpy_stm"), extra_src.get("q_stm"))
                enc_src_w = self._resolve_rpy_source(extra_src.get("rpy_enc"), extra_src.get("q_enc"))
            else:
                stm_src_w = extra_src.get("stm_xyz")
                enc_src_w = extra_src.get("enc_xyz")
            self._plot_aux_cartesian_source(getattr(self, "stm_lines", None), t_raw, stm_src_w, src_times=extra_src.get("stm_times"), eff_t_end=eff_end_w, window_bounds=(lo, eff_hi))
            self._plot_aux_cartesian_source(getattr(self, "enc_lines", None), t_raw, enc_src_w, src_times=extra_src.get("enc_times"), eff_t_end=eff_end_w, window_bounds=(lo, eff_hi))
        x_lo, x_hi = (lo, eff_hi) if eff_hi > lo else (lo, lo + 0.1)
        for tbl, ax in self.axes.items():
            ax.set_xlim(x_lo, x_hi)
            if self.table_visible.get(tbl, True) and any(self.single_line_visible[tbl].values()):
                ax._autoscaley_on = True
                _autoscale_2d_y_with_floor(ax, self._get_min_y_span(tbl))
                self._auto_limits[tbl] = (ax.get_xlim(), ax.get_ylim())
        if self.canvas is not None:
            self.canvas.draw_idle()
    def reset_time_window(self):
        self._time_window = None
        self._custom_time_window = None
        self._user_view_locked = False
        self._stream_plot_frozen = False
        self._explicit_stream_freeze = False
        self._auto_limits = {tbl: (self.axes[tbl].get_xlim(), self.axes[tbl].get_ylim()) for tbl in self.tables}
        extra_src = getattr(self, "_last_extra_sources", None) or {}
        eff_lim = extra_src.get("t_end") if extra_src.get("t_end") is not None else getattr(self, "t_end_limit", None)
        if self._last_data is not None:
            self._redraw_last_data()
            extra_src = getattr(self, "_last_extra_sources", None) or {}
            eff_lim = extra_src.get("t_end") if extra_src.get("t_end") is not None else getattr(self, "t_end_limit", None)
            t_full = self._t_cache[1] if (self._t_cache is not None and len(self._t_cache) > 1) else None
            if t_full is not None and len(t_full) >= 2:
                lo, hi = max(0.0, float(t_full[0])), float(t_full[-1])
                if eff_lim is not None and float(eff_lim) > 0.0:
                    hi = min(hi, float(eff_lim))
                    pad = 0.0
                else:
                    pad = 0.05 * (hi - lo) if hi > lo else 0.1
                if hi + pad <= lo + 1e-9:
                    lo = 0.0
                    hi = max(float(eff_lim) if (eff_lim is not None and float(eff_lim) > 0.0) else float(t_full[-1]), 1e-3)
                    pad = 0.0
                for tbl in self.tables:
                    ax = self.axes[tbl]
                    ax.set_xlim(lo, hi + pad)
                    if self.table_visible[tbl]:
                        _autoscale_2d_y_with_floor(ax, self._get_min_y_span(tbl))
                    self._auto_limits[tbl] = (ax.get_xlim(), ax.get_ylim())
            elif eff_lim is not None and float(eff_lim) > 0.0:
                hi_empty = max(float(eff_lim), 1e-3)
                for tbl in self.tables:
                    ax = self.axes[tbl]
                    ax.set_xlim(0.0, hi_empty)
                    self._auto_limits[tbl] = (ax.get_xlim(), ax.get_ylim())
            if self.canvas is not None:
                self.canvas.draw_idle()
        else:
            for tbl, ax in self.axes.items():
                if eff_lim is not None and float(eff_lim) > 0.0:
                    ax.set_xlim(0.0, max(float(eff_lim), 1e-3))
                    _autoscale_2d_y_with_floor(ax, self._get_min_y_span(tbl))
                else:
                    ax.relim(visible_only=True)
                    ax.autoscale_view()
                    _autoscale_2d_y_with_floor(ax, self._get_min_y_span(tbl))
                self._auto_limits[tbl] = (ax.get_xlim(), ax.get_ylim())
            if self.canvas is not None:
                self.canvas.draw_idle()
    def reset_view(self):
        self.reset_time_window()
def open_robot_3d_window(master, title="Robot 3D · 3 Mô hình"):
    import tkinter as tk
    win = tk.Toplevel(master)
    win.title(title)
    win.geometry("1000x750")
    view = CuaSoRobot3D(master=win)
    _closing = False
    _orig_destroy = win.destroy
    def on_close():
        nonlocal _closing
        if _closing:
            return
        _closing = True
        try:
            view.close()
        except Exception:
            pass
        try:
            _orig_destroy()
        except Exception:
            pass
    win.protocol("WM_DELETE_WINDOW", on_close)
    win.destroy = on_close
    return win, view
def open_joint_plot_window(master, che_do="vi_tri", title="Đồ thị Khớp"):
    import tkinter as tk
    win = tk.Toplevel(master)
    win.title(title)
    win.geometry("1100x800")
    view = DoThiKhop(che_do=che_do, master=win)
    _closing = False
    _orig_destroy = win.destroy
    def on_close():
        nonlocal _closing
        if _closing:
            return
        _closing = True
        try:
            view.close()
        except Exception:
            pass
        try:
            _orig_destroy()
        except Exception:
            pass
    win.protocol("WM_DELETE_WINDOW", on_close)
    win.destroy = on_close
    return win, view
def open_cartesian_plot_window(master, title="Đồ thị Không gian Descartes"):
    import tkinter as tk
    win = tk.Toplevel(master)
    win.title(title)
    win.geometry("1100x800")
    view = DoThiDescartes(master=win)
    _closing = False
    _orig_destroy = win.destroy
    def on_close():
        nonlocal _closing
        if _closing:
            return
        _closing = True
        try:
            view.close()
        except Exception:
            pass
        try:
            _orig_destroy()
        except Exception:
            pass
    win.protocol("WM_DELETE_WINDOW", on_close)
    win.destroy = on_close
    return win, view

_RMS_SCRATCH_CAP = 512
_RMS_SCRATCH_CMD = None
_RMS_SCRATCH_ACT = None
_RMS_SCRATCH_ERR = None
_RMS_SCRATCH_FIN = None

def _ensure_rms_scratch(rows):
    global _RMS_SCRATCH_CAP, _RMS_SCRATCH_CMD, _RMS_SCRATCH_ACT, _RMS_SCRATCH_ERR, _RMS_SCRATCH_FIN
    need = max(int(rows), _RMS_SCRATCH_CAP)
    if _RMS_SCRATCH_ERR is None or len(_RMS_SCRATCH_ERR) < need:
        _RMS_SCRATCH_CAP = max(need, 512)
        _RMS_SCRATCH_CMD = np.empty((_RMS_SCRATCH_CAP, 6), dtype=np.float64)
        _RMS_SCRATCH_ACT = np.empty((_RMS_SCRATCH_CAP, 6), dtype=np.float64)
        _RMS_SCRATCH_ERR = np.empty((_RMS_SCRATCH_CAP, 6), dtype=np.float64)
        _RMS_SCRATCH_FIN = np.empty((_RMS_SCRATCH_CAP, 6), dtype=bool)
    return _RMS_SCRATCH_CMD, _RMS_SCRATCH_ACT, _RMS_SCRATCH_ERR, _RMS_SCRATCH_FIN

def _rms_and_peak_from_err_buf(err_view, fin_buf=None):
    if err_view.size == 0:
        return (0.0, 0.0)
    if _fast_all_finite(err_view):
        sq_sum = float(np.einsum("ij,ij->", err_view, err_view))
        rms_deg = math.sqrt(sq_sum / float(err_view.size))
        np.abs(err_view, out=err_view)
        max_deg = float(err_view.max())
        return (rms_deg, max_deg)
    if fin_buf is None or fin_buf.shape != err_view.shape:
        _, _, _, fin_scr = _ensure_rms_scratch(len(err_view))
        fin_v = fin_scr[:len(err_view)]
    else:
        fin_v = fin_buf
    np.isfinite(err_view, out=fin_v)
    cnt_fin = int(np.count_nonzero(fin_v))
    if cnt_fin == 0:
        return (0.0, 0.0)
    np.logical_not(fin_v, out=fin_v)
    np.copyto(err_view, 0.0, where=fin_v)
    sq_sum = float(np.einsum("ij,ij->", err_view, err_view))
    rms_deg = math.sqrt(sq_sum / float(cnt_fin))
    np.abs(err_view, out=err_view)
    max_deg = float(err_view.max())
    return (rms_deg, max_deg)

class PlotData:
    """Zero-allocation ring buffer for joint tracking error RMS & peak monitoring (Mục 9.3)."""
    __slots__ = ("_cap", "_cmd_buf", "_act_buf", "_err_buf", "_fin_buf", "_head", "_count")

    def __init__(self, capacity: int = 16384):
        cap = max(16, int(capacity))
        self._cap = cap
        self._cmd_buf = np.zeros((cap, 6), dtype=np.float64)
        self._act_buf = np.zeros((cap, 6), dtype=np.float64)
        self._err_buf = np.zeros((cap, 6), dtype=np.float64)
        self._fin_buf = np.empty((cap, 6), dtype=bool)
        self._head = 0
        self._count = 0

    @property
    def size(self) -> int:
        return self._count

    def __len__(self) -> int:
        return self._count

    def clear(self) -> None:
        self._head = 0
        self._count = 0

    def append(self, q_cmd_deg, q_act_deg) -> None:
        if q_cmd_deg is None or q_act_deg is None:
            return
        idx = self._head
        self._cmd_buf[idx, :] = q_cmd_deg[:6]
        self._act_buf[idx, :] = q_act_deg[:6]
        cap = self._cap
        self._head = (idx + 1) % cap
        if self._count < cap:
            self._count += 1

    push = append

    def extend(self, q_cmd_batch, q_act_batch) -> None:
        cmd = np.asarray(q_cmd_batch, dtype=np.float64).reshape((-1, 6))
        act = np.asarray(q_act_batch, dtype=np.float64).reshape((-1, 6))
        n = min(len(cmd), len(act))
        if n <= 0:
            return
        cap = self._cap
        if n >= cap:
            self._cmd_buf[:, :] = cmd[-cap:, :6]
            self._act_buf[:, :] = act[-cap:, :6]
            self._head = 0
            self._count = cap
            return
        head = self._head
        first = min(n, cap - head)
        self._cmd_buf[head:head + first, :] = cmd[:first, :6]
        self._act_buf[head:head + first, :] = act[:first, :6]
        rem = n - first
        if rem > 0:
            self._cmd_buf[:rem, :] = cmd[first:n, :6]
            self._act_buf[:rem, :] = act[first:n, :6]
        self._head = (head + n) % cap
        self._count = min(cap, self._count + n)

    def set_samples(self, q_cmd_batch, q_act_batch) -> None:
        self.clear()
        self.extend(q_cmd_batch, q_act_batch)

    def compute_tracking_rms_deg(self, window: int = 200) -> tuple[float, float]:
        cnt = self._count
        if cnt <= 0:
            return (0.0, 0.0)
        w = cnt if window is None else min(cnt, max(1, int(window)))
        head = self._head
        err_v = self._err_buf[:w]
        if head >= w:
            s = head - w
            np.subtract(self._act_buf[s:head], self._cmd_buf[s:head], out=err_v)
        else:
            tail_n = w - head
            s_tail = self._cap - tail_n
            np.subtract(self._act_buf[s_tail:self._cap], self._cmd_buf[s_tail:self._cap], out=err_v[:tail_n])
            if head > 0:
                np.subtract(self._act_buf[:head], self._cmd_buf[:head], out=err_v[tail_n:w])
        return _rms_and_peak_from_err_buf(err_v, self._fin_buf[:w])

def _has_finite_6(seq_i) -> bool:
    if seq_i is None or len(seq_i) < 6:
        return False
    for j in range(6):
        if math.isfinite(float(seq_i[j])):
            return True
    return False

def compute_tracking_rms_deg(q_cmd_or_hist=None, q_act_deg=None, window: int = 200) -> tuple[float, float]:
    """Compute (rms_deg, peak_abs_deg) over the latest `window` 6-DOF samples in < 0.1 ms with 0 extra allocations."""
    if q_cmd_or_hist is None:
        return (0.0, 0.0)
    if q_act_deg is None and hasattr(q_cmd_or_hist, "compute_tracking_rms_deg"):
        return q_cmd_or_hist.compute_tracking_rms_deg(window=window)
    w_req = 200 if window is None else max(1, int(window))
    if q_act_deg is not None:
        cmd_a = np.asarray(q_cmd_or_hist, dtype=np.float64)
        act_a = np.asarray(q_act_deg, dtype=np.float64)
        if cmd_a.ndim == 1 and cmd_a.size == 6:
            cmd_a = cmd_a.reshape((1, 6))
        if act_a.ndim == 1 and act_a.size == 6:
            act_a = act_a.reshape((1, 6))
        if cmd_a.ndim != 2 or act_a.ndim != 2 or cmd_a.shape[1] < 6 or act_a.shape[1] < 6:
            return (0.0, 0.0)
        n = min(len(cmd_a), len(act_a))
        if n <= 0:
            return (0.0, 0.0)
        w = min(n, w_req)
        _, _, err_scr, fin_scr = _ensure_rms_scratch(w)
        err_v = err_scr[:w]
        np.subtract(act_a[n - w:n, :6], cmd_a[n - w:n, :6], out=err_v)
        return _rms_and_peak_from_err_buf(err_v, fin_scr[:w])
    ring_arr = getattr(q_cmd_or_hist, "_arr", None)
    ring_cnt = getattr(q_cmd_or_hist, "_count", None)
    ring_head = getattr(q_cmd_or_hist, "_head", None)
    if ring_arr is not None and ring_cnt is not None and ring_head is not None:
        cnt = int(ring_cnt)
        if cnt <= 0 or ring_arr.ndim != 2 or ring_arr.shape[1] < 13:
            return (0.0, 0.0)
        w = min(cnt, w_req)
        head = int(ring_head)
        cap = len(ring_arr)
        cmd_scr, act_scr, err_scr, fin_scr = _ensure_rms_scratch(w)
        ref_v = cmd_scr[:w]
        act_v = act_scr[:w]
        err_v = err_scr[:w]
        fin_v = fin_scr[:w]
        has_pln = ring_arr.shape[1] >= 19
        if head >= w:
            s = head - w
            act_v[:, :] = ring_arr[s:head, 1:7]
            if has_pln:
                pln_s = ring_arr[s:head, 13:19]
                tgt_s = ring_arr[s:head, 7:13]
                np.copyto(ref_v, tgt_s)
                np.isfinite(pln_s, out=fin_v)
                if int(np.count_nonzero(fin_v)) > 0:
                    np.copyto(ref_v, pln_s, where=fin_v)
            else:
                ref_v[:, :] = ring_arr[s:head, 7:13]
        else:
            tail_n = w - head
            s_tail = cap - tail_n
            act_v[:tail_n, :] = ring_arr[s_tail:cap, 1:7]
            if head > 0:
                act_v[tail_n:w, :] = ring_arr[:head, 1:7]
            if has_pln:
                pln_t = ring_arr[s_tail:cap, 13:19]
                tgt_t = ring_arr[s_tail:cap, 7:13]
                np.copyto(ref_v[:tail_n], tgt_t)
                np.isfinite(pln_t, out=fin_v[:tail_n])
                if int(np.count_nonzero(fin_v[:tail_n])) > 0:
                    np.copyto(ref_v[:tail_n], pln_t, where=fin_v[:tail_n])
                if head > 0:
                    pln_h = ring_arr[:head, 13:19]
                    tgt_h = ring_arr[:head, 7:13]
                    np.copyto(ref_v[tail_n:w], tgt_h)
                    np.isfinite(pln_h, out=fin_v[tail_n:w])
                    if int(np.count_nonzero(fin_v[tail_n:w])) > 0:
                        np.copyto(ref_v[tail_n:w], pln_h, where=fin_v[tail_n:w])
            else:
                ref_v[:tail_n, :] = ring_arr[s_tail:cap, 7:13]
                if head > 0:
                    ref_v[tail_n:w, :] = ring_arr[:head, 7:13]
        np.subtract(act_v, ref_v, out=err_v)
        if not _fast_all_finite(err_v):
            np.isfinite(err_v, out=fin_v)
            if int(np.count_nonzero(fin_v)) == 0 and has_pln:
                # Open-loop / bench fallback: compare STM32 commanded (7:13) vs planned (13:19)
                if head >= w:
                    s = head - w
                    np.subtract(ring_arr[s:head, 7:13], ring_arr[s:head, 13:19], out=err_v)
                else:
                    tail_n = w - head
                    s_tail = cap - tail_n
                    np.subtract(ring_arr[s_tail:cap, 7:13], ring_arr[s_tail:cap, 13:19], out=err_v[:tail_n])
                    if head > 0:
                        np.subtract(ring_arr[:head, 7:13], ring_arr[:head, 13:19], out=err_v[tail_n:w])
        return _rms_and_peak_from_err_buf(err_v, fin_v)
    if isinstance(q_cmd_or_hist, np.ndarray):
        if q_cmd_or_hist.ndim == 2 and q_cmd_or_hist.shape[1] >= 13 and len(q_cmd_or_hist) > 0:
            w = min(len(q_cmd_or_hist), w_req)
            cmd_scr, _, err_scr, fin_scr = _ensure_rms_scratch(w)
            ref_v = cmd_scr[:w]
            err_v = err_scr[:w]
            fin_v = fin_scr[:w]
            sub = q_cmd_or_hist[-w:]
            np.copyto(ref_v, sub[:, 7:13])
            if sub.shape[1] >= 19:
                pln_sub = sub[:, 13:19]
                np.isfinite(pln_sub, out=fin_v)
                if int(np.count_nonzero(fin_v)) > 0:
                    np.copyto(ref_v, pln_sub, where=fin_v)
            np.subtract(sub[:, 1:7], ref_v, out=err_v)
            if not _fast_all_finite(err_v) and sub.shape[1] >= 19:
                np.isfinite(err_v, out=fin_v)
                if int(np.count_nonzero(fin_v)) == 0:
                    np.subtract(sub[:, 7:13], sub[:, 13:19], out=err_v)
            return _rms_and_peak_from_err_buf(err_v, fin_v)
        return (0.0, 0.0)
    try:
        n_seq = len(q_cmd_or_hist)
    except Exception:
        return (0.0, 0.0)
    if n_seq <= 0:
        return (0.0, 0.0)
    w = min(n_seq, w_req)
    cmd_scr, act_scr, err_scr, fin_scr = _ensure_rms_scratch(w)
    valid_rows = 0
    start_idx = n_seq - w
    for k in range(start_idx, n_seq):
        item = q_cmd_or_hist[k]
        if item is None or len(item) < 3:
            continue
        act_i = item[1]
        tgt_i = item[2]
        pln_i = item[3] if len(item) > 3 else None
        if _has_finite_6(act_i):
            ref_i = pln_i if _has_finite_6(pln_i) else tgt_i
            if not _has_finite_6(ref_i):
                continue
            act_scr[valid_rows, :] = act_i[:6]
            cmd_scr[valid_rows, :] = ref_i[:6]
            valid_rows += 1
        elif _has_finite_6(tgt_i) and _has_finite_6(pln_i):
            act_scr[valid_rows, :] = tgt_i[:6]
            cmd_scr[valid_rows, :] = pln_i[:6]
            valid_rows += 1
    if valid_rows == 0:
        return (0.0, 0.0)
    err_v = err_scr[:valid_rows]
    np.subtract(act_scr[:valid_rows], cmd_scr[:valid_rows], out=err_v)
    return _rms_and_peak_from_err_buf(err_v, fin_scr[:valid_rows])


class LqrVibTelemetryRing:
    """Zero-allocation lazy float64 ring buffer for live Deep-LQR & Vibration FFT telemetry."""
    __slots__ = (
        "_cap", "_se_cap", "_head", "_count", "_se_head", "_se_count",
        "_t", "_tau", "_d_hat", "_enc_err", "_w_trim", "_vib_rms", "_wcet",
        "_t_step_enc", "_q_step", "_q_enc",
    )

    def __init__(self, capacity: int = 8192, step_enc_capacity: int = 2048):
        self._cap = max(16, int(capacity))
        self._se_cap = max(256, min(2048, int(step_enc_capacity)))
        self._head = 0
        self._count = 0
        self._se_head = 0
        self._se_count = 0
        self._t = None
        self._tau = None
        self._d_hat = None
        self._enc_err = None
        self._w_trim = None
        self._vib_rms = None
        self._wcet = None
        self._t_step_enc = None
        self._q_step = None
        self._q_enc = None

    @property
    def capacity(self) -> int:
        return self._cap

    @property
    def lqr_count(self) -> int:
        return self._count

    @property
    def step_enc_count(self) -> int:
        return self._se_count

    def __len__(self) -> int:
        return self._count if self._count > 0 else self._se_count

    def clear(self) -> None:
        self._head = 0
        self._count = 0
        self._se_head = 0
        self._se_count = 0

    def _ensure_lqr_arrays(self) -> None:
        if self._t is None:
            cap = self._cap
            self._t = np.zeros(cap, dtype=np.float64)
            self._tau = np.zeros((cap, 6), dtype=np.float64)
            self._d_hat = np.zeros((cap, 6), dtype=np.float64)
            self._enc_err = np.zeros((cap, 6), dtype=np.float64)
            self._w_trim = np.zeros((cap, 6), dtype=np.float64)
            self._vib_rms = np.zeros((cap, 6), dtype=np.float64)
            self._wcet = np.zeros(cap, dtype=np.float64)

    def _ensure_step_enc_arrays(self) -> None:
        if self._q_step is None:
            scap = self._se_cap
            self._t_step_enc = np.zeros(scap, dtype=np.float64)
            self._q_step = np.zeros((scap, 6), dtype=np.float64)
            self._q_enc = np.zeros((scap, 6), dtype=np.float64)

    @staticmethod
    def _write_6(buf, idx: int, val) -> None:
        if val is None:
            buf[idx, :] = 0.0
        elif isinstance(val, (int, float)):
            buf[idx, :] = float(val)
        else:
            n_v = len(val)
            if n_v >= 6:
                buf[idx, :] = val[:6]
            else:
                buf[idx, :] = 0.0
                if n_v > 0:
                    buf[idx, :n_v] = val

    def push_lqr_diag(
        self,
        t_s: float,
        tau_nm,
        d_hat_nm,
        enc_err_deg,
        w_trim_deg_s,
        vib_rms_deg,
        wcet_us: float = 0.0,
    ) -> None:
        self._ensure_lqr_arrays()
        idx = self._head
        self._t[idx] = float(t_s)
        self._write_6(self._tau, idx, tau_nm)
        self._write_6(self._d_hat, idx, d_hat_nm)
        self._write_6(self._enc_err, idx, enc_err_deg)
        self._write_6(self._w_trim, idx, w_trim_deg_s)
        self._write_6(self._vib_rms, idx, vib_rms_deg)
        self._wcet[idx] = float(wcet_us or 0.0)
        cap = self._cap
        self._head = (idx + 1) % cap
        if self._count < cap:
            self._count += 1

    def push_step_enc(self, t_s: float, q_step_deg, q_enc_deg) -> None:
        self._ensure_step_enc_arrays()
        idx = self._se_head
        self._t_step_enc[idx] = float(t_s)
        self._write_6(self._q_step, idx, q_step_deg)
        self._write_6(self._q_enc, idx, q_enc_deg)
        scap = self._se_cap
        self._se_head = (idx + 1) % scap
        if self._se_count < scap:
            self._se_count += 1

    @staticmethod
    def _ordered_copy(arr, head: int, count: int, cap: int, cols: int = 0):
        if arr is None or count <= 0:
            return np.empty((0, cols), dtype=np.float64) if cols > 0 else np.empty(0, dtype=np.float64)
        if count < cap:
            return np.ascontiguousarray(arr[:count].copy())
        if head == 0:
            return np.ascontiguousarray(arr.copy())
        out = np.empty_like(arr)
        tail = cap - head
        out[:tail] = arr[head:]
        out[tail:] = arr[:head]
        return out

    def snapshot(self) -> dict:
        c, h, cap = self._count, self._head, self._cap
        sc, sh, scap = self._se_count, self._se_head, self._se_cap
        oc = self._ordered_copy
        return {
            "t_s": oc(self._t, h, c, cap, 0),
            "tau_nm": oc(self._tau, h, c, cap, 6),
            "d_hat_nm": oc(self._d_hat, h, c, cap, 6),
            "enc_err_deg": oc(self._enc_err, h, c, cap, 6),
            "w_trim_deg_s": oc(self._w_trim, h, c, cap, 6),
            "vib_rms_deg": oc(self._vib_rms, h, c, cap, 6),
            "wcet_us": oc(self._wcet, h, c, cap, 0),
            "q_step_deg": oc(self._q_step, sh, sc, scap, 6),
            "q_enc_deg": oc(self._q_enc, sh, sc, scap, 6),
            "t_step_enc": oc(self._t_step_enc, sh, sc, scap, 0),
        }

    def compute_live_fft(self, fn1_hz: float = 12.252, fn2_hz: float = 14.539, fn3_hz: float = 16.60) -> dict:
        sc = self._se_count
        if sc < 16 or self._q_step is None or self._q_enc is None:
            return {}
        sh, scap = self._se_head, self._se_cap
        t_se = self._ordered_copy(self._t_step_enc, sh, sc, scap, 0)
        q_step = self._ordered_copy(self._q_step, sh, sc, scap, 6)
        q_enc = self._ordered_copy(self._q_enc, sh, sc, scap, 6)
        fn1, fn2, fn3 = float(fn1_hz), float(fn2_hz), float(fn3_hz)
        try:
            from . import vibration_shaper as _vs
            res = _vs.compute_vibration_fft_rms(
                t_se, q_step, q_enc, fn1_hz=fn1, fn2_hz=fn2, fn3_hz=fn3
            )
            if isinstance(res, dict) and res:
                res["fn1_hz"] = fn1
                res["fn2_hz"] = fn2
                res["fn3_hz"] = fn3
                return res
        except Exception:
            pass
        dt_arr = np.diff(t_se)
        pos_dt = dt_arr[np.isfinite(dt_arr) & (dt_arr > 1e-6)]
        dt_s = float(np.median(pos_dt)) if len(pos_dt) > 0 else 0.01
        if not math.isfinite(dt_s) or dt_s <= 1e-6:
            dt_s = 0.01
        sig = np.where(np.isfinite(q_step - q_enc), q_step - q_enc, 0.0)
        sig = sig - np.mean(sig, axis=0, keepdims=True)
        n_m = len(sig)
        win = np.hanning(n_m)
        freqs = np.fft.rfftfreq(n_m, d=dt_s)
        amp_deg = np.abs(np.fft.rfft(sig * win[:, None], axis=0)).T * (2.0 / max(float(np.sum(win)), 1e-12))
        if amp_deg.shape[1] > 0:
            amp_deg[:, 0] *= 0.5
        pk_idx = (1 + np.argmax(amp_deg[:, 1:], axis=1)) if len(freqs) > 1 else np.zeros(6, dtype=np.intp)
        rms = np.sqrt(np.mean(sig * sig, axis=0))
        dom_ax = int(np.argmax(rms))
        return {
            "valid": True,
            "n_samples": int(n_m),
            "fs_hz": 1.0 / dt_s,
            "vib_rms_deg": tuple(float(x) for x in rms),
            "peak_freq_hz": tuple(float(freqs[k]) for k in pk_idx),
            "peak_amp_deg": tuple(float(amp_deg[i, pk_idx[i]]) for i in range(6)),
            "dominant_axis": dom_ax,
            "dominant_axis_name": f"K{dom_ax + 1}",
            "dominant_freq_hz": float(freqs[pk_idx[dom_ax]]),
            "dominant_rms_deg": float(rms[dom_ax]),
            "freqs_hz": freqs.astype(np.float64),
            "amp_deg": amp_deg.astype(np.float64),
            "fn1_hz": fn1,
            "fn2_hz": fn2,
            "fn3_hz": fn3,
        }


def __getattr__(name):
    if name == "_SPEED_HEATMAP_LUT_256":
        val = _get_speed_heatmap_lut()
        globals()[name] = val
        return val
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
