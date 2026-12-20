# v513-slim
"""Derived plot quantities; encoder derivatives are estimates from angle samples."""
import gc
import math
import sys

from . import thong_so_robot as _tsr
from .thong_so_robot import lru_get as _lru_get, lru_put as _lru_put, make_lazy_np, suppress

np = make_lazy_np(globals())
_sys_modules_get = sys.modules.get
_MPL_VN_FONT_DONE = False

def _as_f64(arr): return arr if (isinstance(arr, np.ndarray) and arr.dtype == np.float64) else np.asarray(arr, dtype=np.float64)

def _as_f64_1d(arr): return arr if (isinstance(arr, np.ndarray) and arr.dtype == np.float64 and arr.ndim == 1) else np.asarray(arr, dtype=np.float64).ravel()

def _as_f64_2d(arr, cols): return arr if (isinstance(arr, np.ndarray) and arr.dtype == np.float64 and arr.ndim == 2 and arr.shape[1] == cols) else np.asarray(arr, dtype=np.float64).reshape((-1, cols))

def _t_sig_basic(t_raw, extra=()):
    n = len(t_raw)
    return (*extra, n, float(t_raw[0]), float(t_raw[n >> 2]), float(t_raw[n >> 1]), float(t_raw[(3 * n) >> 2]), float(t_raw[-1]), float(t_raw[1] - t_raw[0]))

def _fast_all_finite(arr):
    if arr.size == 0: return True
    with np.errstate(invalid="ignore", over="ignore"):
        if math.isfinite(float(np.sum(arr))): return True
    return bool(np.all(np.isfinite(arr)))

def _strict_monotonic_mask(t_raw, min_dt=1e-9):
    n = len(t_raw)
    if n < 2 or not _fast_all_finite(t_raw) or float(np.min(np.diff(t_raw))) > min_dt: return None
    keep = np.empty(n, dtype=bool)
    keep[0] = True
    keep[1:] = t_raw[1:] > (np.maximum.accumulate(t_raw)[:-1] + min_dt)
    return keep if int(np.count_nonzero(keep)) >= 2 else None

def _clip_pair_t_end(t_src, y_src, eff_t_end, cols):
    if t_src is None or y_src is None: return t_src, y_src
    st_arr, ys_arr = _as_f64_1d(t_src), _as_f64_2d(y_src, cols)
    if len(st_arr) != len(ys_arr): return t_src, y_src
    if (cnt := int(np.count_nonzero(m := st_arr <= (eff_t_end + 1e-9)))) < 2: return None, None
    return (st_arr[m], ys_arr[m]) if cnt < len(st_arr) else (t_src, y_src)

def _clip_t_and_aligned(t_raw, eff_t_end, pairs):
    """Clip t_raw <= eff_t_end and mask any (arr, has_own_t) pairs matching len(t_raw)."""
    if eff_t_end is None or float(eff_t_end) <= 0.0 or (n_full := len(t_raw)) == 0: return t_raw, [a for a, _ in pairs], False
    lim = float(eff_t_end) + 1e-9
    if n_full >= 2 and float(t_raw[-1]) <= lim and float(t_raw[0]) <= lim and float(np.max(t_raw)) <= lim:
        return t_raw, [a for a, _ in pairs], False
    if (cnt := int(np.count_nonzero(m := t_raw <= lim))) < 2: return t_raw[:0], [None if not own_t else a for a, own_t in pairs], True
    if cnt < n_full: return t_raw[m], [np.asarray(a, dtype=np.float64)[m] if (a is not None and not own_t and len(a) == n_full) else a for a, own_t in pairs], False
    return t_raw, [a for a, _ in pairs], False

def _compute_window_slice(t, lo, eff_hi, *, eff_limit=None, pad_grad=0):
    n = len(t)
    s0, s1 = max(0, int(np.searchsorted(t, lo, side="left")) - 1), min(n, int(np.searchsorted(t, eff_hi, side="right")) + 1)
    if eff_limit is not None and float(eff_limit) > 0.0: s1 = min(s1, int(np.searchsorted(t, float(eff_limit) + 1e-9, side="right")))
    if s1 - s0 < 2:
        if eff_limit is not None and float(eff_limit) > 0.0 and int(np.count_nonzero(t <= float(eff_limit) + 1e-9)) < 2: return None
        s0, s1 = (s0_c := max(0, min(s0, n - 2))), min(n, s0_c + 2)
    g0, g1 = (max(0, s0 - pad_grad), min(n, s1 + pad_grad)) if pad_grad else (s0, s1)
    return s0, s1, g0, g1, s0 - g0, (s0 - g0) + (s1 - s0)

def _compute_time_xlim(t_first, t_last, eff_t_end):
    has_end = eff_t_end is not None and float(eff_t_end) > 0.0
    min_t, max_t = max(0.0, float(t_first)), (min(float(t_last), float(eff_t_end)) if has_end else float(t_last))
    if max_t <= min_t + 1e-9: min_t, max_t = 0.0, max(float(eff_t_end) if has_end else float(t_last), 1e-3)
    pad_x = ((0.0 if (rem := max(0.0, float(eff_t_end) - max_t)) <= 1e-6 else min(rem, max(0.10 * max(max_t - min_t, 1.0), 0.25))) if has_end else (max(0.10 * (max_t - min_t), 0.20) if max_t > min_t else 0.1))
    return min_t, max_t, pad_x

def _finalize_decimation_indices(keep_idx, mand_parts, nonfin_rows, tail_grid, n, target_pts, nonfin_cap):
    if len(keep_idx) < min(n, int(np.ceil(0.80 * target_pts))): keep_idx = np.unique(np.concatenate((keep_idx, np.linspace(0, n - 1, target_pts, dtype=np.intp))))
    if len(keep_idx) <= target_pts: return keep_idx
    if len(nonfin_rows) > 0 and (rem_nf := max(0, min(len(nonfin_rows), nonfin_cap))) > 0:
        mand_parts.append(nonfin_rows[np.linspace(0, len(nonfin_rows) - 1, rem_nf, dtype=np.intp)])
    if len(tail_grid) > 1 and (allow_t := max(0, min(len(tail_grid), int(0.30 * target_pts), target_pts - len(np.unique(np.concatenate(mand_parts)))))) > 1:
        mand_parts.append(tail_grid[np.linspace(0, len(tail_grid) - 1, allow_t, dtype=np.intp)])
    mand = np.unique(np.concatenate(mand_parts))
    if len(mand) >= target_pts:
        keep_idx = mand[np.linspace(0, len(mand) - 1, target_pts, dtype=np.intp)]
        keep_idx[0], keep_idx[-1] = 0, n - 1
        return np.unique(keep_idx)
    rem, need = keep_idx[~np.isin(keep_idx, mand)], target_pts - len(mand)
    return np.unique(np.concatenate((mand, rem[np.linspace(0, len(rem) - 1, need, dtype=np.intp)] if len(rem) > need else rem)))

def _ensure_mpl_vn_fonts():
    global _MPL_VN_FONT_DONE
    if _MPL_VN_FONT_DONE: return
    _MPL_VN_FONT_DONE = True
    with suppress(Exception):
        import matplotlib as _mpl
        pref = ["Segoe UI", "Arial", "Tahoma", "DejaVu Sans"]
        _mpl.rcParams.update({"font.sans-serif": pref + [f for f in list(_mpl.rcParams.get("font.sans-serif", [])) if f not in pref], "font.size": 9, "axes.unicode_minus": False})

def _close_mpl_figure(fig):
    if fig is None: return
    with suppress(Exception): fig.clear()
    if (_plt := _sys_modules_get("matplotlib.pyplot")) is not None:
        with suppress(Exception): _plt.close(fig)

def _cancel_canvas_idle_draw(canvas):
    if (aid := getattr(canvas, "_idle_draw_id", None)) is not None:
        with suppress(Exception): canvas.get_tk_widget().after_cancel(aid)
        with suppress(Exception): canvas._idle_draw_id = None

def _teardown_mpl_tk_widgets(canvas, toolbar, cids=None, ax3d=None):
    if cids and canvas is not None:
        for cid in list(cids):
            with suppress(Exception): canvas.mpl_disconnect(cid)
        cids.clear()
    if ax3d is not None and hasattr(ax3d, "disable_mouse_rotation"):
        with suppress(Exception): ax3d.disable_mouse_rotation()
    if toolbar is not None:
        for attr in (("_" + s for s in ("id_press", "id_release", "id_drag")) if canvas is not None else ()):
            if (tid := getattr(toolbar, attr, None)) is not None:
                with suppress(Exception): canvas.mpl_disconnect(tid)
        with suppress(Exception): toolbar.destroy()
    if canvas is not None:
        _cancel_canvas_idle_draw(canvas)
        with suppress(Exception): canvas.get_tk_widget().destroy()

_STD_GEAR_RATIOS = _tsr.GEAR_RATIOS
_STD_ENC_COUNTS_PER_DEG = getattr(_tsr, "ENCODER_COUNTS_PER_DEG", tuple(r * (4000.0 / 360.0) for r in _STD_GEAR_RATIOS))

def resolve_step_scales(step_scales=None, *, ppr=None, k6_ppr=None):
    if step_scales is not None:
        arr = np.asarray(step_scales, dtype=np.float64).ravel()
        if arr.size != 6 or not bool(np.all(np.isfinite(arr) & (arr > 0.0))): raise ValueError(f"step_scales phải gồm đúng 6 hệ số dương hữu hạn, nhận {step_scales!r}")
        out = arr.copy()
    else:
        p_in = float(getattr(_tsr, "MOTOR_PULSES_PER_REV", 4000.0)) if ppr is None else (float(pa[0]) if (isinstance(ppr, (list, tuple, np.ndarray)) and (pa := np.asarray(ppr, dtype=np.float64).ravel()).size == 1) else ppr)
        out = np.asarray(_tsr.step_scales(_tsr.normalize_motor_ppr(p_in, name="ppr")), dtype=np.float64)
    if k6_ppr is not None: out[5] = float(_tsr.GEAR_RATIOS[5]) * (_tsr._pos_float(k6_ppr, f"k6_ppr phải dương hữu hạn, nhận {k6_ppr!r}") / 360.0)
    return out

def steps_to_degrees_batch(steps, step_scales=None, *, ppr=None, k6_ppr=None, out=None):
    if steps is None: return None
    inv_scales, st_arr = 1.0 / resolve_step_scales(step_scales, ppr=ppr, k6_ppr=k6_ppr), _as_f64(steps)
    if st_arr.ndim == 1 and st_arr.size == 6: return np.multiply(st_arr, inv_scales, out=out) if (out is not None and out.shape == (6,)) else (st_arr * inv_scales)
    st_2d = st_arr if (st_arr.ndim == 2 and st_arr.shape[1] == 6) else st_arr.reshape((-1, 6))
    return np.multiply(st_2d, inv_scales[None, :], out=out) if (out is not None and out.shape == st_2d.shape) else (st_2d * inv_scales[None, :])

def _format_ppr_badge_token(ppr, k6_ppr=None):
    if ppr is None and k6_ppr is None: return ""
    if isinstance(ppr, str):
        if not (s_p := ppr.strip()): return f"K6 {int(round(float(k6_ppr)))} PPR" if k6_ppr else ""
        base_lbl = s_p if "ppr" in s_p.lower() else f"{s_p} PPR"
        with suppress(TypeError, ValueError):
            if k6_ppr is not None and str(k6_i := int(round(float(k6_ppr)))) not in base_lbl: return f"{base_lbl} · K6 {k6_i} PPR"
        return base_lbl
    if isinstance(ppr, (list, tuple, np.ndarray)):
        vals = [int(round(float(x))) for x in np.asarray(ppr, dtype=np.float64).ravel() if math.isfinite(float(x)) and float(x) > 0.0]
        if not vals: return ""
        if len(vals) == 6 and k6_ppr is not None: vals[5] = int(round(float(k6_ppr)))
        return f"{vals[0]} PPR" if len(set(vals)) == 1 else (f"{vals[0]} PPR · K6 {vals[5]} PPR" if (len(vals) == 6 and len(set(vals[:5])) == 1) else "/".join(str(v) for v in vals) + " PPR")
    p_i = int(round(float(ppr))) if ppr is not None else 400
    return f"{p_i} PPR · K6 {int(round(float(k6_ppr)))} PPR" if (k6_ppr is not None and int(round(float(k6_ppr))) != p_i) else f"{p_i} PPR"

def format_motion_mode_badge(mode_info):
    if isinstance(mode_info, str):
        txt = " ".join(mode_info.replace("\r", " ").replace("\n", " · ").split()).strip(" ·|")
        return txt if (not txt or txt.startswith("Chế độ:")) else f"Chế độ: {txt}"
    if not isinstance(mode_info, dict): return ""
    if mode_info.get("label"): return " ".join(str(mode_info["label"]).replace("\r", " ").replace("\n", " · ").split()).strip(" ·|")
    core = " + ".join(p for p in (str(mode_info.get("mode") or mode_info.get("control_mode") or "").strip(), str(mode_info.get("shaper") or "").strip(), str(mode_info.get("planner") or "").strip()) if p)
    tail = [x for x in (_format_ppr_badge_token(mode_info.get("ppr", mode_info.get("ppr_per_axis")), k6_ppr=mode_info.get("k6_ppr")), f"{float(mode_info['slot_us']):g} µs/slot" if mode_info.get("slot_us") else "") if x]
    return f"Chế độ: {core} ({', '.join(tail)})" if (core and tail) else (f"Chế độ: {core}" if core else (f"Chế độ: {', '.join(tail)}" if tail else ""))

def format_motion_mode_tooltip(mode_info):
    if mode_info is None: return ""
    if not isinstance(mode_info, dict): return str(mode_info).strip()
    lines = ([b] if (b := format_motion_mode_badge(mode_info)) else []) + [f"{t}: {mode_info[k]}" for k, t in (("detail", "Chi tiết"), ("lag_mm", "Bù trễ đầu bút (mm)"), ("corner_blend_mm", "Bo góc G2 (mm)"), ("dt_s", "Chu kỳ khung (s)"), ("segments", "Số đoạn")) if mode_info.get(k) not in (None, "", 0, 0.0)]
    return "\n".join(lines)

def _apply_figure_mode_badge(plot_obj, mode_info):
    plot_obj.motion_mode_info = mode_info
    txt = format_motion_mode_badge(mode_info) if mode_info is not None else ""
    plot_obj._mode_badge_text = txt
    art = getattr(plot_obj, "_mode_badge_artist", None)
    if art is not None and art.get_text() != txt:
        art.set_text(txt)
        plot_obj._chrome_dirty = True
        for fc in getattr(plot_obj, "fast_caches", ()): fc.mark_dirty()
        if getattr(plot_obj, "canvas", None) is not None: plot_obj.canvas.draw_idle()
    return txt

def _make_dh_fwd(fn_name):
    def _fwd(*args, **kwargs):
        from . import dh_thuan as _dht
        fn = getattr(_dht, fn_name)
        globals()[fn_name] = fn
        return fn(*args, **kwargs)
    _fwd.__name__ = fn_name
    return _fwd

for _fn_dh in ("fk_all", "fk_all_joints_batch", "fk_batch", "fk_tcp_batch"):
    globals()[_fn_dh] = _make_dh_fwd(_fn_dh)

def _R_batch_to_unwrapped_rpy_deg(R_batch, init_rpy_rad=None):
    """Trích xuất chuỗi (Roll, Pitch, Yaw) (°) liên tục từ (3, 3) hoặc (N, 3, 3) SO(3) (B1-I06-F10)."""
    R = np.asarray(R_batch, dtype=np.float64)
    if (is_single := (R.ndim == 2 and R.shape == (3, 3))): R = R[None, :, :]
    if (n := len(R)) == 0: return np.empty((0, 3), dtype=np.float64)
    r00, r01, r10, r11, r20, r21, r22 = R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 0], R[:, 2, 1], R[:, 2, 2]
    pitch_c, sing_l = np.arcsin(sy_v := np.clip(-r20, -1.0, 1.0)), (np.hypot(r00, r10) < 1e-6).tolist()
    rc, pc, yc = np.arctan2(r21, r22).tolist(), pitch_c.tolist(), np.arctan2(r10, r00).tolist()
    ra, pa, ya = np.arctan2(-r21, -r22).tolist(), np.where(pitch_c >= 0.0, math.pi - pitch_c, -math.pi - pitch_c).tolist(), np.arctan2(-r10, -r00).tolist()
    ds, sy_l, pi, two_pi = np.arctan2(np.where(sy_v >= 0.0, r01, -r01), r11).tolist(), sy_v.tolist(), math.pi, 2.0 * math.pi
    _wr = lambda d: (d + pi) % two_pi - pi
    if init_rpy_rad is not None: pr, pp, py = (float(v) for v in np.asarray(init_rpy_rad, dtype=np.float64).ravel()[:3])
    elif sing_l[0]:
        py = next((yc[k0] for k0 in range(1, n) if not sing_l[k0]), 0.0)
        pp, pr = pc[0], _wr((py + ds[0]) if sy_l[0] >= 0.0 else (ds[0] - py))
    else: pr, pp, py = rc[0], pc[0], yc[0]
    out_r, out_p, out_y = [0.0] * n, [0.0] * n, [0.0] * n
    for k in range(n):
        if sing_l[k]:
            p_k, y_k, r_k = pp + _wr(pc[k] - pp), py, pr + _wr(((py + ds[k]) if sy_l[k] >= 0.0 else (ds[k] - py)) - pr)
        else:
            d1, d2 = (_wr(rc[k] - pr), _wr(pc[k] - pp), _wr(yc[k] - py)), (_wr(ra[k] - pr), _wr(pa[k] - pp), _wr(ya[k] - py))
            dr, dp, dy = d1 if (d1[0] * d1[0] + d1[1] * d1[1] + d1[2] * d1[2]) <= (d2[0] * d2[0] + d2[1] * d2[1] + d2[2] * d2[2]) else d2
            r_k, p_k, y_k = pr + dr, pp + dp, py + dy
        out_r[k], out_p[k], out_y[k] = pr, pp, py = r_k, p_k, y_k
    rpy_deg = np.degrees(np.column_stack((out_r, out_p, out_y)))
    return rpy_deg[0] if is_single else rpy_deg

def _unwrap_rpy_deg_finite(arr):
    if arr is None: return None
    a = np.asarray(arr, dtype=np.float64)
    if a.size == 0: return a.copy()
    is_1d, a2 = (a.ndim == 1), (a[:, None] if a.ndim == 1 else a)
    if _fast_all_finite(a2):
        unw = a2 if (len(a2) < 2 or float(np.max(np.abs(np.diff(a2, axis=0)))) < 180.0) else np.unwrap(a2, period=360.0, axis=0)
        return unw[:, 0] if is_1d else unw
    out = np.array(a2, dtype=np.float64, copy=True)
    for c in range(out.shape[1]):
        col, fin = out[:, c], np.isfinite(out[:, c])
        if np.all(fin): out[:, c] = np.unwrap(col, period=360.0)
        elif np.any(fin):
            diff = np.diff(np.concatenate(([False], fin, [False])).astype(np.int8))
            for s, e in zip(np.flatnonzero(diff == 1), np.flatnonzero(diff == -1)):
                if e - s >= 2: col[s:e] = np.unwrap(col[s:e], period=360.0)
    return out[:, 0] if is_1d else out

def extract_tcp_rpy_deg_from_joints(q_deg, *, unwrap=True):
    q_arr = np.asarray(q_deg, dtype=np.float64).reshape((-1, 6))
    if (n := len(q_arr)) == 0: return np.empty((0, 3), dtype=np.float64)
    out, valid = np.full((n, 3), np.nan, dtype=np.float64), np.all(np.isfinite(q_arr), axis=1)
    if not np.any(valid): return out
    R_v = fk_batch(np.radians(q_arr[valid]), return_full=True)[:, :3, :3]
    if unwrap: out[valid] = _R_batch_to_unwrapped_rpy_deg(R_v)
    else:
        cy = np.hypot(R_v[:, 0, 0], R_v[:, 1, 0])
        sp = cy < 1e-6
        out[valid] = np.degrees(np.column_stack((np.where(sp, np.arctan2(-R_v[:, 1, 2], R_v[:, 1, 1]), np.arctan2(R_v[:, 2, 1], R_v[:, 2, 2])), np.arctan2(-R_v[:, 2, 0], cy), np.where(sp, 0.0, np.arctan2(R_v[:, 1, 0], R_v[:, 0, 0])))))
    return out

_UNIT_ELLIPSOID_WIRE = _NAN_PT = _COS_CYL = _SIN_CYL = None
_WORKSPACE_WIREFRAME_CACHE = {}

def _ensure_geom_wire_constants():
    global _UNIT_ELLIPSOID_WIRE, _NAN_PT, _COS_CYL, _SIN_CYL
    if _UNIT_ELLIPSOID_WIRE is None:
        t_el, t_cyl = np.linspace(0.0, 2.0 * math.pi, 36), np.linspace(0.0, 2.0 * math.pi, 49)
        c1d, s1d, w = np.cos(t_el), np.sin(t_el), np.zeros((110, 3), dtype=np.float64)
        w[0:36, 0], w[0:36, 1], w[36, :] = c1d, s1d, np.nan
        w[37:73, 0], w[37:73, 2], w[73, :] = c1d, s1d, np.nan
        w[74:110, 1], w[74:110, 2] = c1d, s1d
        _UNIT_ELLIPSOID_WIRE, _NAN_PT, _COS_CYL, _SIN_CYL = w, w[36:37], np.cos(t_cyl), np.sin(t_cyl)
    return _UNIT_ELLIPSOID_WIRE

def get_cached_workspace_wireframe(bounds=(-700.0, 700.0, -700.0, 700.0, -200.0, 1000.0), r_inner=180.0, r_outer=850.0, z_min=-200.0, z_max=1000.0, include_cylinder=True):
    b_tuple = tuple(round(float(v), 2) for v in (bounds if bounds is not None else (-700.0, 700.0, -700.0, 700.0, -200.0, 1000.0)))
    key = (b_tuple, round(float(r_inner), 2), round(float(r_outer), 2), round(float(z_min), 2), round(float(z_max), 2), bool(include_cylinder))
    if (cached := _WORKSPACE_WIREFRAME_CACHE.get(key)) is not None: return cached
    x0, x1, y0, y1, zb0, zb1 = b_tuple
    box_wire = np.column_stack(([x0, x1, x1, x0, x0, np.nan, x0, x1, x1, x0, x0, np.nan, x0, x0, np.nan, x1, x1, np.nan, x1, x1, np.nan, x0, x0], [y0, y0, y1, y1, y0, np.nan, y0, y0, y1, y1, y0, np.nan, y0, y0, np.nan, y0, y0, np.nan, y1, y1, np.nan, y1, y1], [zb0, zb0, zb0, zb0, zb0, np.nan, zb1, zb1, zb1, zb1, zb1, np.nan, zb0, zb1, np.nan, zb0, zb1, np.nan, zb0, zb1, np.nan, zb0, zb1])).astype(np.float64)
    if not include_cylinder: wire = np.ascontiguousarray(box_wire, dtype=np.float64)
    else:
        _ensure_geom_wire_constants()
        parts, z0f, z1f = [box_wire], float(z_min), float(z_max)
        for r in (float(r_inner), float(r_outer)):
            if r > 0.0:
                cx, cy = r * _COS_CYL, r * _SIN_CYL
                parts.extend([_NAN_PT, np.column_stack([cx, cy, np.full_like(cx, z0f)]), _NAN_PT, np.column_stack([cx, cy, np.full_like(cx, z1f)]), _NAN_PT, *(np.array([[cx[a], cy[a], z0f], [cx[a], cy[a], z1f], [np.nan, np.nan, np.nan]], dtype=np.float64) for a in (0, 12, 24, 36))])
        wire = np.ascontiguousarray(np.vstack(parts), dtype=np.float64)
    _lru_put(_WORKSPACE_WIREFRAME_CACHE, key, wire, 32)
    return wire

def compute_trajectory_curvature(points):
    pts = np.asarray(points, dtype=float)
    if (n := len(pts)) < 3: return np.zeros(max(0, n - 1), dtype=float)
    norms = np.sqrt(np.einsum("ij,ij->i", diffs := pts[1:] - pts[:-1], diffs))
    ns, valid = np.maximum(norms, 1e-6), (norms[:-1] > 1e-9) & (norms[1:] > 1e-9)
    with np.errstate(invalid="ignore", divide="ignore"):
        cos_val = np.where(valid, np.clip(np.einsum("ij,ij->i", diffs[:-1], diffs[1:]) / (ns[:-1] * ns[1:]), -1.0, 1.0), 1.0)
        kn = np.where(valid, np.arccos(cos_val) / np.maximum(0.5 * (norms[:-1] + norms[1:]), 1e-6), 0.0)
    ks = np.zeros(n - 1, dtype=float)
    if len(kn) > 0: ks[0], ks[-1], ks[1:-1] = kn[0], kn[-1], 0.5 * (kn[:-1] + kn[1:])
    return ks

_SPEED_HEATMAP_LUT = None

def _get_speed_heatmap_lut():
    global _SPEED_HEATMAP_LUT
    if _SPEED_HEATMAP_LUT is None:
        u, su, lut = np.linspace(0.0, 1.0, 256, dtype=np.float32), np.array([0.0, 0.35, 0.70, 1.0], dtype=np.float32), np.full((256, 4), 0.95, dtype=np.float32)
        for ci, stops in enumerate(([0.0078, 0.0627, 0.9608, 0.9373], [0.5176, 0.7255, 0.6196, 0.2667], [0.7804, 0.5059, 0.0431, 0.2667])): lut[:, ci] = np.interp(u, su, np.array(stops, dtype=np.float32))
        _SPEED_HEATMAP_LUT = np.ascontiguousarray(lut, dtype=np.float32)
        _SPEED_HEATMAP_LUT.flags.writeable = False
    return _SPEED_HEATMAP_LUT

def map_speeds_to_rgba_lut(speeds, vmax_mm_s=None, out=None, *, vmax=None):
    lut, sp = _get_speed_heatmap_lut(), np.asarray(speeds, dtype=np.float32).ravel()
    if (n := len(sp)) == 0: return np.empty((0, 4), dtype=np.float32) if out is None else out[:0]
    vm = vmax_mm_s if vmax_mm_s is not None else vmax
    vmax_val = float(vm) if (vm is not None and float(vm) > 1e-6) else (max(1.0, float(fin_sp.max())) if len(fin_sp := (sp if _fast_all_finite(sp) else sp[np.isfinite(sp)])) else 1.0)
    scaled = np.multiply(sp, np.float32(255.0 / max(1.0, vmax_val)))
    if not _fast_all_finite(scaled): scaled = np.where(np.isfinite(scaled), scaled, np.where(scaled > 0.0, np.float32(255.0), np.float32(0.0)))
    np.clip(scaled, 0.0, 255.0, out=scaled)
    idx = scaled.astype(np.intp)
    return np.take(lut, idx, axis=0, out=out[:n]) if (out is not None and len(out) >= n) else np.take(lut, idx, axis=0)

DRAG_LOD_POINT_THRESHOLD, DRAG_LOD_MAX_SEGMENTS, DRAG_LOD_RESTORE_MS = 1500, 600, 80

def decimate_drag_lod_points(pts, *, active_drag=True, threshold=DRAG_LOD_POINT_THRESHOLD, max_segments=DRAG_LOD_MAX_SEGMENTS):
    arr, max_seg = (pts if isinstance(pts, np.ndarray) else np.asarray(pts, dtype=np.float64)), max(1, int(max_segments))
    if not active_drag or (n := len(arr)) <= max(int(threshold), max_seg + 1): return arr
    sub = arr[::max(2, (n - 1 + max_seg - 1) // max_seg)]
    return arr[np.linspace(0, n - 1, max_seg + 1, dtype=np.intp)] if (len(sub) > max_seg + 1 or len(sub) < 2 or not np.array_equal(sub[-1], arr[-1])) else sub

def compute_tcp_speed_profile(points, timestamps=None, dt_s=0.04):
    pts = np.asarray(points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] < 3 or len(pts) < 2: return np.zeros(0, dtype=np.float64)
    ds = np.sqrt(np.einsum("ij,ij->i", diffs := pts[1:, :3] - pts[:-1, :3], diffs))
    ds, dt_fb = np.where(np.isfinite(ds), ds, 0.0), max(float(dt_s) if dt_s is not None else 0.04, 1e-4)
    dt_eff = (dt if np.all(v_dt := np.isfinite(dt := np.diff(ts)) & (dt > 1e-6)) else (np.where(v_dt, dt, max(float(np.median(dt[v_dt])), dt_fb)) if np.any(v_dt) else dt_fb)) if (timestamps is not None and len(ts := np.asarray(timestamps, dtype=np.float64).ravel()) == len(pts)) else dt_fb
    return np.where(np.isfinite(sp := ds / dt_eff), sp, 0.0)

def _decimate_trail_with_timestamps(tr, ts_list=None, max_points=108):
    arr = _as_f64(tr)
    if (n := len(arr)) == 0: return np.empty((0, 3), dtype=np.float64), None
    cap, has_ts = max(8, int(max_points)), (ts_list is not None and len(ts_list) == n)
    if n <= cap: return np.asarray(arr[:, :3], dtype=np.float64), (np.asarray(ts_list, dtype=np.float64).ravel() if has_ts else None)
    idx = np.linspace(0, n - 1, cap, dtype=np.intp)
    ts_sub = (np.asarray(ts_list[idx], dtype=np.float64).ravel() if isinstance(ts_list, np.ndarray) else np.fromiter((float(ts_list[int(k)]) for k in idx), dtype=np.float64, count=len(idx))) if has_ts else None
    return np.asarray(arr[idx, :3], dtype=np.float64), ts_sub

_MODE_TITLES = {"vi_tri": "Góc khớp θ (độ)", "van_toc": "Vận tốc góc khớp (độ/s)", "gia_toc": "Gia tốc góc khớp (độ/s²)"}
_FIG_SUPTITLES = {
    "vi_tri": "ĐỒ THỊ KHÔNG GIAN KHỚP · GÓC KHỚP Θ (ĐỘ)",
    "van_toc": "ĐỒ THỊ KHÔNG GIAN KHỚP · VẬN TỐC GÓC KHỚP (ĐỘ/S)",
    "gia_toc": "ĐỒ THỊ KHÔNG GIAN KHỚP · GIA TỐC GÓC KHỚP (ĐỘ/S²)",
}

def _quant_err(vals, q_step):
    r = vals / q_step
    return float(np.median(np.abs(r - np.rint(r))))

def _is_quantized_staircase_col(d, cd, dt_col):
    if dt_col is not None and np.all(dt_col > 1e-9) and float(np.max(sl := d / dt_col) - np.min(sl)) <= 1e-6 * max(float(np.max(np.abs(sl))), 1.0): return False
    n_d, nz = len(cd), cd[cd > 1e-7]
    if len(nz) < 2:
        return len(nz) == 1 and (ij := int(np.flatnonzero(cd > 1e-7)[0])) >= 3 and (n_d - 1 - ij) >= 3 and bool(np.all(cd[ij - 3:ij] <= 1e-7)) and bool(np.all(cd[ij + 1:ij + 4] <= 1e-7))
    is_z, dwell = cd <= 1e-7, np.zeros(n_d, dtype=bool)
    if np.any(is_z):
        ed = np.flatnonzero((pz := np.concatenate(([False], is_z, [False])))[1:] != pz[:-1])
        for s_i, e_i in zip(ed[0::2], ed[1::2]):
            if (e_i - s_i) >= 4: dwell[s_i:e_i] = True
    act_idx = np.flatnonzero(~dwell)
    act_cd = cd[act_idx if len(act_idx) >= 4 else np.arange(n_d)]
    if len(act_nz := act_cd[act_cd > 1e-7]) < 2: return False
    iz_ratio, d2_full, act_d2_m = float(np.mean(act_cd <= 1e-7)), np.diff(d), (~dwell[:-1]) & (~dwell[1:])
    act_d2 = d2_full[act_d2_m] if np.count_nonzero(act_d2_m) >= 3 else d2_full
    act_ad2, med_nz = np.abs(act_d2), max(float(np.median(act_nz)), 1e-9)
    p75_d2, max_d2 = (float(np.percentile(act_ad2, 75)) if len(act_ad2) else 0.0), (float(np.max(act_ad2)) if len(act_ad2) else float(np.max(np.abs(d2_full))))
    nz_d2, zero_d2_r = act_d2[act_ad2 > 1e-7], (float(np.mean(act_ad2 <= 1e-7)) if len(act_ad2) else 0.0)
    flip_r = float(np.mean((nz_d2[:-1] * nz_d2[1:]) < 0.0)) if len(nz_d2) >= 3 else 0.0
    if len(act_ad2) >= 4:
        if len(nz2 := act_ad2[act_ad2 > 1e-7]) >= 2 and (qs := float(min(np.percentile(act_nz, 20), np.percentile(nz2, 30)))) >= 1e-4 and _quant_err(act_nz, qs) < 0.09 and _quant_err(nz2, qs) < 0.09 and (zero_d2_r >= 0.10 or flip_r >= 0.12 or p75_d2 >= 0.18 * med_nz): return True
        if zero_d2_r >= 0.15 and max_d2 >= 0.35 * med_nz and (qsn := float(np.percentile(act_nz, 20))) >= 1e-4 and _quant_err(act_nz, qsn) < 0.09: return True
    if iz_ratio < 0.05 and flip_r < 0.12 and p75_d2 < 0.22 * med_nz: return False
    if iz_ratio >= 0.08:
        if (qs0 := float(np.percentile(act_nz, 15))) >= 0.0010 and _quant_err(act_nz, qs0) < 0.12: return True
        if (int(np.sum((act_cd[:-1] <= 1e-7) & (act_cd[1:] > 1e-7))) >= max(2, len(act_cd) // 7) and max_d2 > 0.45 * med_nz) or (max_d2 > 2.2 * float(np.median(act_cd)) and p75_d2 >= 0.25 * med_nz): return True
    return len(act_ad2) >= 4 and ((flip_r >= 0.22 and p75_d2 >= 0.20 * med_nz) or (p75_d2 >= 0.32 * med_nz and flip_r >= 0.12))

def _is_quantized_staircase(values, t_arr=None):
    if values is None or len(values) < 7: return False
    arr = _as_f64(values)
    arr = arr[:, None] if arr.ndim == 1 else arr
    if len(arr) < 7: return False
    with np.errstate(invalid="ignore", divide="ignore"):
        t_v = None
        if t_arr is not None:
            t_v = _as_f64_1d(t_arr)
            if len(t_v) < 7: return False
            pos_dt = (d0 := np.diff(t_v))[d0 > 1e-6]
            if len(pos_dt) == 0 or float(np.median(pos_dt)) > 0.085: return False
        diffs = np.diff(arr, axis=0)
        if diffs.size == 0: return False
        dt_col, adiffs = (np.diff(t_v) if (t_v is not None and len(t_v) == len(arr)) else None), np.abs(diffs)
        for c in np.flatnonzero(np.max(adiffs, axis=0) > 1e-6):
            if _is_quantized_staircase_col(diffs[:, c], adiffs[:, c], dt_col): return True
    return False

_QHIST_LO = _QHIST_HI = None

def _qhist_bounds(h, q_pct):
    global _QHIST_LO, _QHIST_HI
    if _QHIST_LO is None:
        idx = np.arange(384, dtype=np.float64)
        _QHIST_LO = np.where(idx == 0, 0.0, np.exp2(-24.0 + 0.1 * (idx - 1.0)))
        _QHIST_HI = np.where(idx == 0, 1e-7, np.where(idx < 383, np.exp2(-24.0 + 0.1 * idx), math.inf))
    if (tot := int(np.sum(h))) <= 0: return 0.0, 0.0
    cs, pos = np.cumsum(h), (float(q_pct) / 100.0) * float(tot - 1)
    return float(_QHIST_LO[min(int(np.searchsorted(cs, int(math.floor(pos)) + 1, side="left")), 383)]), float(_QHIST_HI[min(int(np.searchsorted(cs, int(math.ceil(pos)) + 1, side="left")), 383)])

def _qhist_bin(v_pos): return np.clip(((np.log2(v_pos) + 24.0) * 10.0).astype(np.intp) + 1, 1, 383)

def _fast_pct(a, q):
    if (n := len(a)) == 0: return 0.0
    if n == 1: return float(a[0])
    pos = (float(q) / 100.0) * float(n - 1)
    lo, hi = int(pos), min(n - 1, int(pos) + 1)
    if lo == hi: return float(np.partition(a, lo)[lo])
    p = np.partition(a, (lo, hi))
    return float(p[lo]) + (pos - lo) * float(p[hi] - p[lo])

class _ChunkQuantTracker:
    """PY31-A01: O(1) incremental staircase detector (B=512, cached interior accumulator) with C28B-1 3-guard soundness."""
    _B = 512
    __slots__ = ("_cols", "_chunks", "_acc_dt", "_acc_col", "_last_res", "_last_seq")

    def __init__(self, cols=6):
        self._cols, self._chunks, self._acc_dt, self._acc_col, self._last_res, self._last_seq = int(cols), {}, None, {}, False, None

    def clear(self):
        self._chunks.clear()
        self._acc_col.clear()
        self._acc_dt, self._last_res, self._last_seq = None, False, None

    @staticmethod
    def _q_counts(vals, with12=False):
        if len(vals) == 0: return (math.inf, 0, 0, 0, 0) if with12 else (math.inf, 0, 0, 0)
        mv, e = (m0 := float(np.min(vals))), np.abs((r := vals / m0) - np.rint(r))
        base = (mv, int(np.count_nonzero(np.abs(vals - mv) <= 1e-9 * max(mv, 1.0))), int(np.count_nonzero(e < 0.089)))
        return (*base, int(np.count_nonzero(e < 0.119)), int(np.count_nonzero(e < 1e-4))) if with12 else (*base, int(np.count_nonzero(e < 1e-4)))

    @staticmethod
    def _mq_step(mv, c_ok, cex, qv):
        if abs(mv - qv) <= 1e-9 * max(qv, 1.0): return c_ok
        return cex if (math.isfinite(mv) and mv > 0.0 and (rq := mv / qv) >= 1.0 and abs(rq - round(rq)) <= 1e-5) else 0

    @staticmethod
    def _edge_z3(arr, ci: int, lo: int, hi: int, from_left: bool) -> int:
        if (m := hi - lo) <= 0: return 0
        d, cnt = np.abs(np.diff(arr[lo:hi + 1, ci])) <= 1e-7, 0
        for j in (range(m - 1, -1, -1) if from_left else range(m)):
            if not d[j]: break
            cnt += 1
        return cnt

    @staticmethod
    def _dt_stats(dt_c):
        if dt_c is None: return False, (0, 0, -math.inf, math.inf)
        with np.errstate(invalid="ignore", divide="ignore"):
            pos = dt_c[dt_c > 1e-6]
            le, gt = pos[pos <= 0.085], pos[pos > 0.085]
            return (_fast_all_finite(dt_c) and bool(np.all(dt_c > 1e-9))), (len(le), len(gt), float(np.max(le)) if len(le) else -math.inf, float(np.min(gt)) if len(gt) else math.inf)

    @classmethod
    def _summarize_col(cls, dc, dt_c, all_dt: bool, lc: int = 0, rc: int = 0):
        L = len(dc)
        with np.errstate(invalid="ignore", divide="ignore"):
            if not _fast_all_finite(dc): return (True,)
            cd, sl_lo, sl_hi = np.abs(dc), *((float(np.min(sl := dc / dt_c)), float(np.max(sl))) if (all_dt and dt_c is not None) else (math.inf, -math.inf))
            is_z = cd <= 1e-7
            if (n_nz := len(np.flatnonzero(~is_z))) == 0:
                dw = (L + lc + rc) >= 4
                n_a, n_d2 = (0 if dw else L), (0 if dw else max(0, L - 1))
                return (False, L, float(np.max(cd)), sl_lo, sl_hi, 0, float(dc[0]), float(dc[-1]), dw, dw, True, True, n_a, n_a, 0, 0, n_d2, n_d2, 0, 0, 0, 0, 0.0, None, np.bincount(np.zeros(n_d2, dtype=np.intp), minlength=384).astype(np.int32) if n_d2 else None, math.inf, 0, 0, 0, 0, math.inf, 0, 0, 0)
            dwell = np.zeros(L, dtype=bool)
            if n_nz < L:
                ed = np.flatnonzero((pz := np.concatenate(([False], is_z, [False])))[1:] != pz[:-1])
                for s_i, e_i in zip(ed[0::2], ed[1::2]):
                    if (e_i - s_i) + (lc if s_i == 0 else 0) + (rc if e_i == L else 0) >= 4: dwell[s_i:e_i] = True
            act_cd, act_d2 = cd[~dwell], ((np.diff(dc)[(~dwell[:-1]) & (~dwell[1:])]) if L > 1 else np.empty(0, dtype=np.float64))
            act_nz, act_ad2 = act_cd[act_cd > 1e-7], np.abs(act_d2)
            n_a, n_az, n_anz, n_d2, n_d2z = len(act_cd), int(np.count_nonzero(act_cd <= 1e-7)), len(act_nz), len(act_ad2), int(np.count_nonzero(act_ad2 <= 1e-7))
            nz_d2, nz2 = act_d2[nz2_m := act_ad2 > 1e-7], act_ad2[nz2_m]
            n_nz2, trans, flips = len(nz2), (int(np.count_nonzero((act_cd[:-1] <= 1e-7) & (act_cd[1:] > 1e-7))) if n_a > 1 else 0), (int(np.count_nonzero((nz_d2[:-1] * nz_d2[1:]) < 0.0)) if len(nz2) >= 2 else 0)
            f_s, l_s = ((1 if nz_d2[0] > 0.0 else -1) if n_nz2 else 0), ((1 if nz_d2[-1] > 0.0 else -1) if n_nz2 else 0)
            h_nz, h_d2 = (np.bincount(_qhist_bin(act_nz), minlength=384).astype(np.int32) if n_anz else None), ((np.bincount(_qhist_bin(nz2), minlength=384).astype(np.int32) if n_nz2 else np.zeros(384, dtype=np.int32)) if n_d2 else None)
            if h_d2 is not None: h_d2[0] += n_d2z
            return (False, L, float(np.max(cd)), sl_lo, sl_hi, n_nz, float(dc[0]), float(dc[-1]), bool(dwell[0]), bool(dwell[-1]), bool(is_z[0]), bool(is_z[-1]), n_a, n_az, n_anz, trans, n_d2, n_d2z, n_nz2, flips, f_s, l_s, float(np.max(act_ad2)) if n_d2 else 0.0, h_nz, h_d2, *cls._q_counts(act_nz, True), *cls._q_counts(nz2))

    @classmethod
    def _merge_cols(cls, cs_c):
        if len(cs_c) == 1: return cs_c[0]
        if any(x[0] for x in cs_c): return (True,)
        L, n_nz, n_a, n_az, n_anz, trans, n_d2, n_d2z, n_nz2 = (sum(x[i] for x in cs_c) for i in (1, 5, 12, 13, 14, 15, 16, 17, 18))
        max_cd, sl_lo, sl_hi, max_d2 = max(x[2] for x in cs_c), min(x[3] for x in cs_c), max(x[4] for x in cs_c), max(x[22] for x in cs_c)
        flips = f_s = prev_s = 0
        seam_nz2, base_d2z = [], n_d2z
        for idx_x, x in enumerate(cs_c):
            if idx_x > 0 and (not (xp := cs_c[idx_x - 1])[9]) and (not x[8]):
                if xp[11] and (not x[10]): trans += 1
                ds, n_d2 = x[6] - xp[7], n_d2 + 1
                max_d2 = max(max_d2, ads := abs(ds))
                if ads <= 1e-7: n_d2z += 1
                else:
                    n_nz2, ss = n_nz2 + 1, (1 if ds > 0.0 else -1)
                    seam_nz2.append(ads)
                    if not f_s: f_s = ss
                    if prev_s and prev_s * ss < 0: flips += 1
                    prev_s = ss
            if x[20]:
                if not f_s: f_s = x[20]
                flips, prev_s = flips + x[19] + (1 if (prev_s and prev_s * x[20] < 0) else 0), x[21]
        h_nz, h_d2 = (np.zeros(384, dtype=np.int32) if n_anz else None), (np.zeros(384, dtype=np.int32) if n_d2 else None)
        for x in cs_c:
            if h_nz is not None and x[23] is not None: h_nz += x[23]
            if h_d2 is not None and x[24] is not None: h_d2 += x[24]
        if h_d2 is not None:
            if seam_nz2: h_d2 += np.bincount(_qhist_bin(np.asarray(seam_nz2, dtype=np.float64)), minlength=384).astype(np.int32)
            h_d2[0] += (n_d2z - base_d2z)
        g_m1, g_m2 = min(x[25] for x in cs_c), (min([x[30] for x in cs_c] + seam_nz2) if n_nz2 else math.inf)
        g_c1 = sum(x[26] for x in cs_c if abs(x[25] - g_m1) <= 1e-9 * max(g_m1, 1.0)) if math.isfinite(g_m1) else 0
        g_c2 = (sum(x[31] for x in cs_c if abs(x[30] - g_m2) <= 1e-9 * max(g_m2, 1.0)) + sum(1 for v in seam_nz2 if abs(v - g_m2) <= 1e-9 * max(g_m2, 1.0))) if math.isfinite(g_m2) else 0
        _mq = lambda qv, ii, ci, ce, is_d2=False, tol=0.089: (0 if (not math.isfinite(qv) or qv <= 0.0) else (sum(cls._mq_step(x[ii], x[ci], x[ce], qv) for x in cs_c) + (sum(1 for v in seam_nz2 if abs((v / qv) - round(v / qv)) < tol) if (is_d2 and seam_nz2) else 0)))
        return (False, L, max_cd, sl_lo, sl_hi, n_nz, cs_c[0][6], cs_c[-1][7], cs_c[0][8], cs_c[-1][9], cs_c[0][10], cs_c[-1][11], n_a, n_az, n_anz, trans, n_d2, n_d2z, n_nz2, flips, f_s, prev_s, max_d2, h_nz, h_d2, g_m1, g_c1, _mq(g_m1, 25, 27, 29), _mq(g_m1, 25, 28, 29), _mq(g_m1, 25, 29, 29), g_m2, g_c2, _mq(g_m2, 30, 32, 33, True, 0.089), _mq(g_m2, 30, 33, 33, True, 1e-4))

    def check(self, t_arr, values, seq0=None, seq1=None):
        if values is None or len(values) < 7: return False
        arr = a0[:, None] if (a0 := _as_f64(values)).ndim == 1 else a0
        if (n := len(arr)) < 7: return False
        if seq0 is None or seq1 is None or (seq1 - seq0) != n or arr.shape[1] != self._cols or n < self._B + 8 or (t_arr is not None and len(t_arr) != n): return _is_quantized_staircase(arr, t_arr)
        sk = (seq0, seq1, t_arr is not None)
        if self._last_seq is not None and self._last_seq[0] == seq0 and self._last_seq[2] == sk[2] and (self._last_seq[1] == seq1 or (n >= 2048 and 0 <= (seq1 - self._last_seq[1]) < 64)): return self._last_res
        if (t_v := _as_f64_1d(t_arr) if t_arr is not None else None) is not None and len(t_v) < 7:
            self._last_seq, self._last_res = sk, False
            return False
        B, d_start, d_end = self._B, seq0, seq1 - 1
        k_first, k_last = (d_start + B - 1) // B, max(0, d_end - 3) // B
        for k in [k for k in self._chunks if k < k_first or k >= k_last]: self._chunks.pop(k, None)
        head_end, tail_start = min(d_end, k_first * B), max(d_start, k_last * B)
        dt_h = np.diff(t_v[:head_end - d_start + 1]) if (t_v is not None and head_end > d_start) else None
        dt_t = np.diff(t_v[tail_start - d_start:]) if (t_v is not None and d_end > tail_start and tail_start >= head_end) else None
        dt_parts = [self._dt_stats(dt_h)] if head_end > d_start else []
        if k_last > k_first:
            if (ik := (k_first, k_last, t_v is not None)) != (self._acc_dt[0] if self._acc_dt is not None else None):
                dts = [(self._chunks.get(k) or self._chunks.setdefault(k, [self._dt_stats(np.diff(t_v[k * B - d_start:k * B - d_start + B + 1]) if t_v is not None else None), {}]))[0] for k in range(k_first, k_last)]
                self._acc_dt = (ik, (all(d[0] for d in dts), (sum(d[1][0] for d in dts), sum(d[1][1] for d in dts), max(d[1][2] for d in dts), min(d[1][3] for d in dts))))
            dt_parts.append(self._acc_dt[1])
        if d_end > tail_start and tail_start >= head_end: dt_parts.append(self._dt_stats(dt_t))
        if not dt_parts or (t_v is not None and ((n_le := sum(d[1][0] for d in dt_parts)) + (n_gt := sum(d[1][1] for d in dt_parts)) == 0 or n_gt > n_le or (n_le == n_gt and 0.5 * (max(d[1][2] for d in dt_parts) + min(d[1][3] for d in dt_parts)) > 0.085))):
            self._last_seq, self._last_res = sk, False
            return False
        all_dt_ok, dt_box, res = ((t_v is not None) and all(d[0] for d in dt_parts)), [None], False

        def _fb_col(ci_f):
            with np.errstate(invalid="ignore", divide="ignore"):
                if not (float(np.max(cd_c := np.abs(d_c := np.diff(arr[:, ci_f])))) > 1e-6): return False
                if dt_box[0] is None and t_v is not None: dt_box[0] = np.diff(t_v)
                return _is_quantized_staircase_col(d_c, cd_c, dt_box[0])

        for ci in range(self._cols):
            parts_c = [self._summarize_col(np.diff(arr[:(i1 := head_end - d_start) + 1, ci]), dt_h, dt_parts[0][0], 0, self._edge_z3(arr, ci, i1, min(n - 1, i1 + 3), False))] if head_end > d_start else []
            if k_last > k_first:
                lz_f, acc_e = self._edge_z3(arr, ci, max(0, (i0_f := k_first * B - d_start) - 3), i0_f, True), self._acc_col.get(ci)
                if (ck := (k_first, k_last, lz_f, t_v is not None)) != (acc_e[0] if acc_e is not None else None):
                    m_list, k_beg = ([acc_e[1]], acc_e[0][1]) if (acc_e is not None and acc_e[0][0] == k_first and acc_e[0][2] == lz_f and acc_e[0][3] == (t_v is not None) and acc_e[0][1] < k_last) else ([], k_first)
                    for k in range(k_beg, k_last):
                        i0, ch = k * B - d_start, self._chunks[k]
                        lz_k = lz_f if k == k_first else self._edge_z3(arr, ci, max(0, i0 - 3), i0, True)
                        if (ce := ch[1].get(ci)) is None or ce[0] != lz_k:
                            ce = ch[1][ci] = (lz_k, self._summarize_col(np.diff(arr[i0:i0 + B + 1, ci]), np.diff(t_v[i0:i0 + B + 1]) if (t_v is not None and ch[0][0]) else None, ch[0][0], lz_k, self._edge_z3(arr, ci, i0 + B, min(n - 1, i0 + B + 3), False)))
                        m_list.append(ce[1])
                    acc_e = self._acc_col[ci] = (ck, self._merge_cols(m_list))
                parts_c.append(acc_e[1])
            if d_end > tail_start and tail_start >= head_end:
                parts_c.append(self._summarize_col(np.diff(arr[(i0_t := tail_start - d_start):, ci]), dt_t, dt_parts[-1][0], self._edge_z3(arr, ci, max(0, i0_t - 3), i0_t, True), 0))
            m = self._merge_cols(parts_c)
            is_flat_lin = (not m[0]) and (m[2] <= 1e-6 or (all_dt_ok and (m[4] - m[3]) <= 1e-6 * max(abs(m[3]), abs(m[4]), 1.0)) or m[5] == 0)
            if m[0] or (not is_flat_lin and (m[5] < 2 or m[12] < 4 or m[16] < 3)):
                if _fb_col(ci):
                    self._last_seq, self._last_res = sk, True
                    return True
                continue
            if is_flat_lin or m[14] < 2: continue
            n_act, n_az, n_anz, trans, n_d2, n_d2z, n_nz2, flips, max_d2, h_nz, h_d2 = m[12], m[13], m[14], m[15], m[16], m[17], m[18], m[19], m[22], m[23], m[24]
            (med_lo, med_hi), (p75_lo, p75_hi) = (tuple(max(v, 1e-9) for v in _qhist_bounds(h_nz, 50.0)), _qhist_bounds(h_d2, 75.0))
            iz_r, z2_r, fl_r = n_az / float(n_act), n_d2z / float(n_d2), (flips / float(n_nz2 - 1) if n_nz2 >= 3 else 0.0)
            if z2_r < 0.10 and fl_r < 0.12 and iz_r < 0.05 and p75_hi < 0.18 * med_lo: continue
            g_m1, g_c1, c1_09, c1_12, c1_ex, g_m2, g_c2, c2_09, c2_ex = m[25:34]
            q_min = min(g_m1, g_m2)
            p_eq = ((abs(g_m1 - q_min) <= 1e-9 * max(q_min, 1.0) and g_c1 >= int(math.ceil(0.20 * (n_anz - 1))) + 1) or (abs(g_m2 - q_min) <= 1e-9 * max(q_min, 1.0) and g_c2 >= int(math.ceil(0.30 * (n_nz2 - 1))) + 1))
            fast_t = ((n_d2 >= 4 and (iz_r >= 0.05 or fl_r >= 0.12 or p75_lo >= 0.22 * med_hi) and ((fl_r >= 0.22 and p75_lo >= 0.20 * med_hi) or (p75_lo >= 0.32 * med_hi and fl_r >= 0.12)))
                      or (n_d2 >= 4 and n_nz2 >= 2 and q_min >= 1e-4 and (z2_r >= 0.10 or fl_r >= 0.12 or p75_lo >= 0.18 * med_hi) and p_eq and self._mq_step(g_m1, c1_09, c1_ex, q_min) > (n_anz >> 1) and self._mq_step(g_m2, c2_09, c2_ex, q_min) > (n_nz2 >> 1))
                      or (n_d2 >= 4 and z2_r >= 0.15 and max_d2 >= 0.35 * med_hi and g_m1 >= 1e-4 and g_c1 >= int(math.ceil(0.20 * (n_anz - 1))) + 1 and c1_09 > (n_anz >> 1))
                      or (iz_r >= 0.08 and ((g_m1 >= 0.0010 and g_c1 >= int(math.ceil(0.15 * (n_anz - 1))) + 1 and c1_12 > (n_anz >> 1)) or (trans >= max(2, n_act // 7) and max_d2 > 0.45 * med_hi))))
            if fast_t or _fb_col(ci):
                res = True
                break
        self._last_seq, self._last_res = sk, res
        return res

_KERNEL_CACHE_MAX = 64
_TRICUBE_SG_KERNEL_CACHE, _GAUSS_DERIV_KERNEL_CACHE = {}, {}

def _get_tricube_sg_kernel(hw, poly_deg=2):
    deg = min(int(poly_deg), 2 * int(hw))
    if (ker := _lru_get(_TRICUBE_SG_KERNEL_CACHE, key := (int(hw), deg))) is not None: return ker
    k = np.arange(-hw, hw + 1, dtype=np.float64)
    wx = (xm := np.vander(k, N=deg + 1, increasing=True)) * ((1.0 - (np.abs(k) / float(hw + 1)) ** 3) ** 3)[:, None]
    ker = (np.linalg.pinv(xm.T @ wx)[0, :] @ wx.T).ravel()[::-1]
    _lru_put(_TRICUBE_SG_KERNEL_CACHE, key, ker, _KERNEL_CACHE_MAX)
    return ker

def _get_gauss_deriv_kernel(hw, sigma_scale=0.45):
    if (ker := _lru_get(_GAUSS_DERIV_KERNEL_CACHE, key := (int(hw), round(float(sigma_scale), 3)))) is not None: return ker
    w = np.exp(-0.5 * (np.arange(-hw, hw + 1, dtype=np.float64) / max(0.85, float(sigma_scale) * float(hw))) ** 2)
    w /= float(np.sum(w))
    _lru_put(_GAUSS_DERIV_KERNEL_CACHE, key, w, _KERNEL_CACHE_MAX)
    return w

def _convolve_2d_cols(mat, t_vec, dt_med, weights, *, const_extrap=False):
    n, hw = mat.shape[0], len(weights) // 2
    if hw < 1 or n <= 2 * hw + 1: return mat.copy()
    if const_extrap:
        m_e = min(n, max(2, hw + 1))
        hp, tp = np.broadcast_to(mat[:m_e].sum(axis=0) / m_e, (hw, mat.shape[1])), np.broadcast_to(mat[n - m_e:].sum(axis=0) / m_e, (hw, mat.shape[1]))
    else:
        m_f = min(n, max(3, min(2 * hw + 1, hw + 3)))
        inv_f = 1.0 / m_f
        def _fe(t_sl, t_ref, y_sl, offs, sgn):
            t_c = (tc := t_sl - t_ref) - (tm := float(tc.sum()) * inv_f)
            if (den := float(np.dot(t_c, t_c))) > 1e-15:
                slp = (t_c @ (y_sl - (ym := y_sl.sum(axis=0) * inv_f))) / den
                return (ym - slp * tm)[None, :] + (sgn * offs)[:, None] * slp[None, :]
            return np.broadcast_to(y_sl[0 if sgn < 0 else -1], (hw, mat.shape[1]))
        hp, tp = _fe(t_vec[:m_f], float(t_vec[0]), mat[:m_f], np.arange(hw, 0, -1, dtype=np.float64) * dt_med, -1.0), _fe(t_vec[n - m_f:], float(t_vec[-1]), mat[n - m_f:], np.arange(1, hw + 1, dtype=np.float64) * dt_med, 1.0)
    if mat.shape[1] == 1: return np.convolve(np.concatenate((hp[:, 0], mat[:, 0], tp[:, 0])), weights, mode="valid")[:, None]
    out = np.empty((n, mat.shape[1]), dtype=np.float64)
    for c in range(mat.shape[1]): out[:, c] = np.convolve(np.concatenate((hp[:, c], mat[:, c], tp[:, c])), weights, mode="valid")
    return out

def _convolve_1d_padded(col, t_vec, dt_med, weights, *, const_extrap=False):
    return col.copy() if (hw := len(weights) // 2) < 1 or len(col) <= 2 * hw + 1 else _convolve_2d_cols(col[:, None], t_vec, dt_med, weights, const_extrap=const_extrap)[:, 0]

def _apply_pin_taper(y_arr, col_sub, hw, pin_head, pin_tail):
    if (pin_head or pin_tail) and (tap := min(hw + 2, len(y_arr) // 3)) >= 2:
        w = np.linspace(0.0, 1.0, tap, dtype=np.float64)
        if pin_head: y_arr[:tap] = float(col_sub[0]) * (1.0 - w) + y_arr[:tap] * w
        if pin_tail: y_arr[len(y_arr) - tap:] = y_arr[len(y_arr) - tap:] * w[::-1] + float(col_sub[-1]) * (1.0 - w[::-1])

def _reconstruct_single_active_stroke(t_sub, col_sub, dt_med, q_step, *, pin_head=False, pin_tail=False):
    if (n := len(t_sub)) < 4: return col_sub.copy(), 0.0
    if len(nz_idx := np.flatnonzero(np.abs(np.diff(col_sub)) > 1e-7)) == 0: return col_sub.copy(), -1.0
    if len(nz_idx) == 1:
        i0, hs = int(nz_idx[0]), min(0.24, max(0.18 if q_step >= 0.35 else 4.0 * dt_med, 0.48 * float(t_sub[-1] - t_sub[0])))
        u = np.clip((t_sub - (0.5 * float(t_sub[i0] + t_sub[i0 + 1]) - hs)) / max(1e-6, 2.0 * hs), 0.0, 1.0)
        return float(col_sub[0]) + float(col_sub[-1] - col_sub[0]) * ((u ** 3) * (10.0 + u * (-15.0 + 6.0 * u))), max(0.18, hs)
    t_tr, y_tr = 0.5 * (t_sub[nz_idx] + t_sub[nz_idx + 1]), 0.5 * (col_sub[nz_idx] + col_sub[nz_idx + 1])
    if len(pos_sdt := (ds0 := np.diff(t_tr))[ds0 > 1e-6]) == 0: return col_sub.copy(), 0.0
    med_sdt, p25_sdt = _fast_pct(pos_sdt, 50), _fast_pct(pos_sdt, 25)
    if (1.0 - len(nz_idx) / float(n - 1) < 0.35 or p25_sdt <= 2.2 * dt_med) and q_step <= 0.30:
        b_ed = np.concatenate(([0], nz_idx + 1, [n]))
        t_mid = 0.5 * (t_sub[b_ed[:-1]] + t_sub[b_ed[1:] - 1])
        t_mid[0], t_mid[-1] = float(t_sub[0]), float(t_sub[-1])
        y_d = np.interp(t_sub, t_mid, col_sub[b_ed[:-1]].astype(np.float64, copy=True)) if len(t_mid) >= 2 else col_sub.copy()
        eff_dt = max(p25_sdt, 0.052, min(0.080, 0.55 * _fast_pct(b_ed[1:] - b_ed[:-1], 92) * dt_med))
        hw_d = min(max(3, int(round(eff_dt / max(1e-4, dt_med)))), max(1, (n - 1) // 3))
        y_d = _convolve_1d_padded(y_d, t_sub, dt_med, _get_tricube_sg_kernel(hw_d, 2))
        _apply_pin_taper(y_d, col_sub, hw_d, pin_head, pin_tail)
        return y_d, eff_dt
    f_dt, l_dt, t0_s, t1_s, c0_s, c1_s = float(t_tr[1] - t_tr[0]), float(t_tr[-1] - t_tr[-2]), float(t_sub[0]), float(t_sub[-1]), float(col_sub[0]), float(col_sub[-1])
    lead_w, tail_w, dy_st = float(t_tr[0] - t0_s), float(t1_s - t_tr[-1]), np.diff(y_tr)
    if (not pin_head and not pin_tail and len(t_tr) >= 4 and bool(np.all(dy_st > 0.0) or np.all(dy_st < 0.0)) and (float(np.max(pos_sdt)) - float(np.min(pos_sdt))) <= 1.15 * dt_med and lead_w <= 1.40 * max(f_dt, med_sdt) and tail_w <= 1.40 * max(l_dt, med_sdt)):
        t_m, y_m = float(np.mean(t_tr)), float(np.mean(y_tr))
        t_c = t_tr - t_m
        if (den := float(np.dot(t_c, t_c))) > 1e-12 and float(np.max(np.abs(y_tr - (y_m + (slp := float(np.dot(t_c, y_tr - y_m)) / den) * t_c)))) <= 0.30 * q_step:
            return y_m + slp * (t_sub - t_m), med_sdt
    def _edge_knot(pin, w, dt_e, t_lim, t_tr_e, c_lim, y_tr_e, y_tr_n, sgn):
        if not pin and w <= 1.35 * max(dt_e, med_sdt):
            ye = y_tr_e + sgn * ((y_tr_e - y_tr_n) / max(1e-6, dt_e)) * w
            return (t_lim,), (min(max(ye, min(c_lim, y_tr_e) - 0.55 * q_step), max(c_lim, y_tr_e) + 0.55 * q_step),)
        t_p = (max(t_lim + 1e-6, t_tr_e - min(0.22, 0.85 * dt_e)) if sgn < 0 else min(t_lim - 1e-6, t_tr_e + min(0.22, 0.85 * dt_e)))
        return ((t_lim, t_p) if sgn < 0 else (t_p, t_lim), (c_lim, c_lim)) if ((t_p > t_lim + 1e-5) if sgn < 0 else (t_p < t_lim - 1e-5)) else ((t_lim,), (c_lim,))
    (ht, hy), (tt, ty) = _edge_knot(pin_head, lead_w, f_dt, t0_s, float(t_tr[0]), c0_s, float(y_tr[0]), float(y_tr[1]), -1.0), _edge_knot(pin_tail, tail_w, l_dt, t1_s, float(t_tr[-1]), c1_s, float(y_tr[-1]), float(y_tr[-2]), 1.0)
    kt_a, ky_a = np.concatenate((ht, t_tr, tt)), np.concatenate((hy, y_tr, ty))
    if (m_k := len(kt_a)) >= 5:
        k_n, hf = min(m_k, max(5, min(11 if q_step < 0.35 else 6, int(round(0.45 * m_k))))), max(2.2 * med_sdt, 4.0 * dt_med)
        h_max, y_int, c0 = max(hf, 0.55 if q_step >= 0.35 else 1.50), np.empty(n, dtype=np.float64), 0
        _jhi = lambda te: min(m_k, max(int(np.searchsorted(kt_a, te, side="right")) + k_n, k_n, int(np.searchsorted(kt_a, te + h_max, side="right"))))
        while c0 < n:
            c1, t_c = min(n, c0 + 512), t_sub[c0:min(n, c0 + 512)]
            if m_k <= 32 and (c1 - c0) <= 512: kt_b, ky_b = kt_a, ky_a
            else:
                j_lo, j_hi = max(0, min(int(np.searchsorted(kt_a, float(t_c[0]), side="left")) - k_n, m_k - k_n, int(np.searchsorted(kt_a, float(t_c[0]) - h_max, side="left")))), _jhi(float(t_c[-1]))
                while (j_hi - j_lo) * (c1 - c0) > 49152 and (c1 - c0) > 16:
                    c1 = c0 + ((c1 - c0) >> 1)
                    t_c, j_hi = t_sub[c0:c1], _jhi(float(t_sub[c1 - 1]))
                kt_b, ky_b = kt_a[j_lo:j_hi], ky_a[j_lo:j_hi]
            d1 = kt_b[None, :] - t_c[:, None]
            ad = np.abs(d1)
            np.divide(ad, np.clip(np.partition(ad, k_n - 1, axis=1)[:, k_n - 1] * 1.15, hf, h_max)[:, None], out=ad)
            np.clip(ad, 0.0, 1.0, out=ad)
            np.power(ad, 3, out=ad)
            np.subtract(1.0, ad, out=ad)
            np.power(ad, 3, out=ad)
            s_m, r_m = [], []
            for p_i in range(5):
                s_m.append(np.sum(ad, axis=1))
                if p_i < 3: r_m.append(ad @ ky_b)
                if p_i < 4: np.multiply(ad, d1, out=ad)
            del d1, ad
            s0, s1, s2, s3, s4 = s_m
            m00, m01, m02 = s2 * s4 - s3 * s3, s1 * s4 - s2 * s3, s1 * s3 - s2 * s2
            val = np.abs(det := s0 * m00 - s1 * m01 + s2 * m02) > 1e-18
            y_int[c0:c1], c0 = np.where(val, (r_m[0] * m00 - r_m[1] * m01 + r_m[2] * m02) / np.where(val, det, 1.0), np.interp(t_c, kt_b, ky_b)), c1
    else: y_int = np.interp(t_sub, kt_a, ky_a)
    eff_sdt = max(med_sdt, min(0.20 if q_step >= 0.35 else 0.28, 0.72 * float(np.max(pos_sdt))))
    hw_s = min(max(2, int(round(0.95 * eff_sdt / max(1e-4, dt_med)))), max(1, (n - 1) // 3))
    y_int = _convolve_1d_padded(y_int, t_sub, dt_med, _get_tricube_sg_kernel(hw_s, 2))
    if q_step < 0.35 and med_sdt > 3.0 * dt_med: y_int = _convolve_1d_padded(y_int, t_sub, dt_med, _get_gauss_deriv_kernel(hw_s, 0.55))
    _apply_pin_taper(y_int, col_sub, hw_s, pin_head, pin_tail)
    return y_int, eff_sdt

def _reconstruct_staircase_col_with_quantum(t_vec, col, dt_med):
    if (n := len(t_vec)) < 5: return col, 0.0, 0.0
    if len(nz_idx := np.flatnonzero((ady := np.abs(np.diff(col))) > 1e-7)) == 0: return col, -1.0, 0.0
    if len(nz_idx) == 1:
        ij, q1 = int(nz_idx[0]), float(ady[int(nz_idx[0])])
        if ij >= 3 and (n - 2 - ij) >= 3 and q1 >= 1e-5:
            y1, edt1 = _reconstruct_single_active_stroke(t_vec, col, dt_med, q1)
            return y1, max(edt1, 3.0 * dt_med), q1
        return col, 0.0, 0.0
    zr, nz_v = 1.0 - float(len(nz_idx)) / float(n - 1), ady[nz_idx]
    if (q_step := _fast_pct(nz_v, 20) if zr >= 0.06 else 0.0) < 1e-5 or (q_err := _quant_err(nz_v, q_step)) > 0.14 or float(np.max(nz_v / q_step)) > (32.0 if q_err <= 0.08 else 5.5): return col, 0.0, 0.0
    t_tr = 0.5 * (t_vec[nz_idx] + t_vec[nz_idx + 1])
    if len(pos_dt := (dt_tr := np.diff(t_tr))[dt_tr > 1e-6]) == 0: return col, 0.0, 0.0
    if (p25 := _fast_pct(pos_dt, 25)) <= 1.6 * dt_med and zr < 0.25 and q_err > 0.08: return col, 0.0, 0.0
    dwell_s = max(0.34 if (q_step < 0.35 and p25 <= 2.5 * dt_med) else (0.48 if q_step < 0.35 else 0.58), 10.0 * dt_med)
    if len(splits := np.flatnonzero(dt_tr > dwell_s)) == 0 and (t_tr[0] - t_vec[0]) <= dwell_s and (t_vec[-1] - t_tr[-1]) <= dwell_s:
        return (*_reconstruct_single_active_stroke(t_vec, col, dt_med, q_step), q_step)
    y_out, margin, prev_e = col.astype(np.float64, copy=True), max(4, int(round((0.12 if q_step < 0.35 else 0.26) / max(1e-4, dt_med)))), 0
    for gs, ge in zip(np.concatenate(([0], splits + 1)), np.concatenate((splits, [len(nz_idx) - 1]))):
        i_f, i_l = int(nz_idx[gs]), int(nz_idx[ge]) + 1
        hl, ht = (gs > 0) or ((t_tr[0] - t_vec[0]) > dwell_s), (ge + 1 < len(nz_idx)) or ((t_vec[-1] - t_tr[-1]) > dwell_s)
        s_i = max(prev_e, i_f - margin) if hl else 0
        e_i = min(n, max(i_l + 1, min(i_l + margin + 1, (i_l + int(nz_idx[ge + 1])) // 2 + 1))) if (ge + 1 < len(nz_idx)) else (min(n, i_l + margin + 1) if ht else n)
        if e_i - s_i >= 4: y_out[s_i:e_i], _ = _reconstruct_single_active_stroke(t_vec[s_i:e_i], col[s_i:e_i], dt_med, q_step, pin_head=hl, pin_tail=ht)
        prev_e = e_i
    act_tr = pos_dt[pos_dt <= dwell_s]
    return y_out, (p25 if (q_step < 0.35 and p25 <= 2.4 * dt_med) else (float(np.median(act_tr)) if len(act_tr) else p25)), q_step

def _smooth_col_va(t_vec, col, dt_med, window_s, grid, need_a, fixed_meta=None):
    n = len(t_vec)
    max_hw3, max_hw2 = max(1, (n - 1) // 3), max(1, (n - 1) // 2)
    if fixed_meta is not None and fixed_meta[0] == 0.0 and int(np.count_nonzero(np.abs(np.diff(col)) <= 1e-7)) <= int(0.055 * max(1, n - 1)):
        y_rec, eff_dt, q_step = col, 0.0, 0.0
    else:
        y_rec, eff_dt, q_step = _reconstruct_staircase_col_with_quantum(t_vec, col, dt_med)
        if fixed_meta is not None and eff_dt == 0.0 and fixed_meta[0] > 0.0: eff_dt, q_step = fixed_meta[0], fixed_meta[1]
    if eff_dt < 0.0: return (z := np.zeros(n, dtype=np.float64)), (z.copy() if need_a else None), (-1.0, 0.0, None)
    if eff_dt == 0.0 or (eff_dt <= 2.4 * dt_med and q_step <= 0.30):
        y_sm = _convolve_1d_padded(y_rec, t_vec, dt_med, _get_tricube_sg_kernel(min(max(3, int(round(0.052 / dt_med))), max_hw3), 2)) if eff_dt == 0.0 else y_rec
        k1, k2 = (_get_tricube_sg_kernel(hw, 2) if ((hw := min(max(2, int(round(w_s / dt_med))), max_hw3)) >= 2 and n > 2 * hw + 1) else None for w_s in (0.032, 0.038))
    else:
        ker = (_get_tricube_sg_kernel(min(max(2, int(round(0.5 * min(0.18, max(0.095, 1.05 * eff_dt)) / dt_med))), max_hw3), 2) if q_step >= 0.35 else _get_gauss_deriv_kernel(min(max(2, int(round(0.5 * min(0.22, max(0.075, float(window_s), 1.35 * eff_dt)) / dt_med))), max_hw2), 0.45))
        y_sm, k1, k2 = _convolve_1d_padded(y_rec, t_vec, dt_med, ker), ker, ker
    vc = _apply_time_diff_grid(y_sm, grid)
    if k1 is not None: vc = _convolve_1d_padded(vc, t_vec, dt_med, k1, const_extrap=True)
    ac = (_convolve_1d_padded(a0, t_vec, dt_med, k2, const_extrap=True) if k2 is not None else a0) if (need_a and (a0 := _apply_time_diff_grid(vc, grid)) is not None) else None
    return vc, ac, (eff_dt, q_step, k2)

def _smooth_segment_derivatives_continuous(t_seg, q_seg, order=1, window_s=0.075, grid=None, *, return_both=False, meta_out=None):
    if (n := len(t_seg)) < 3: return ((z := np.zeros_like(q_seg)), z.copy()) if return_both else np.zeros_like(q_seg)
    is_1d, need_a = (q_seg.ndim == 1), bool(return_both or int(order) > 1)
    q2, grid = (q_seg[:, None] if is_1d else q_seg), (_prepare_time_diff_grid(t_seg) if grid is None else grid)
    t_vec, pos_dt = grid[0], (d0 := np.diff(grid[0]))[d0 > 1e-6]
    dt_med, v_out, a_out = max(1e-4, float(np.median(pos_dt)) if len(pos_dt) else 0.01), np.zeros_like(q2, dtype=np.float64), (np.zeros_like(q2, dtype=np.float64) if need_a else None)
    for c in range(q2.shape[1]):
        v_out[:, c], ac, m_c = _smooth_col_va(t_vec, q2[:, c], dt_med, window_s, grid, need_a)
        if need_a and ac is not None: a_out[:, c] = ac
        if meta_out is not None: meta_out.append(m_c)
    return ((v_out[:, 0], a_out[:, 0]) if is_1d else (v_out, a_out)) if return_both else ((v_out if int(order) <= 1 else a_out)[:, 0] if is_1d else (v_out if int(order) <= 1 else a_out))

def _resolve_dt_gap_win(t, window_s=0.075, max_gap_s=0.045, min_dt=1e-6):
    with np.errstate(invalid="ignore"):
        dt_all = np.diff(t)
    pos = dt_all[np.isfinite(dt_all) & (dt_all > min_dt)]
    med = float(np.median(pos)) if len(pos) else 0.01
    return dt_all, med, max(float(max_gap_s) if (max_gap_s is not None and float(max_gap_s) > 0.0) else 0.045, 2.5 * med), max(float(window_s), 3.5 * med)

def smooth_quantized_derivatives(t_arr, q_arr, v_arr=None, a_arr=None, *, order=1, window_s=0.075, grid=None, max_gap_s=0.045):
    return_pair = False
    if isinstance(v_arr, (int, float)) and a_arr is None and order == 1: order, v_arr = int(v_arr), None
    elif v_arr is not None or a_arr is not None: return_pair = True
    t, q = _as_f64_1d(t_arr), _as_f64(q_arr)
    if (n := len(t)) < 3: return (z := np.zeros_like(q), z.copy()) if return_pair else np.zeros_like(q)
    is_1d = (q.ndim == 1)
    q2 = q[:, None] if is_1d else q
    dt_all, _, eff_gap, eff_win = _resolve_dt_gap_win(t, window_s, max_gap_s)
    splits = np.flatnonzero(dt_all > eff_gap) + 1
    del dt_all
    v_out = np.zeros_like(q2) if (not return_pair or v_arr is None) else np.array(v_arr, dtype=np.float64, copy=True).reshape(q2.shape)
    a_out = (np.zeros_like(q2) if a_arr is None else np.array(a_arr, dtype=np.float64, copy=True).reshape(q2.shape)) if return_pair else None
    edges = (0, *splits.tolist(), n)
    for s0, s1 in zip(edges[:-1], edges[1:]):
        if (slen := s1 - s0) < 3:
            if not return_pair and slen == 2 and int(order) == 1: v_out[s0:s1] = (q2[s0 + 1] - q2[s0]) / max(1e-6, float(t[s0 + 1] - t[s0]))
            continue
        g_s = grid if (len(splits) == 0 and grid is not None) else _prepare_time_diff_grid(t[s0:s1])
        if return_pair: v_out[s0:s1], a_out[s0:s1] = _smooth_segment_derivatives_continuous(t[s0:s1], q2[s0:s1], window_s=eff_win, grid=g_s, return_both=True)
        else: v_out[s0:s1] = _smooth_segment_derivatives_continuous(t[s0:s1], q2[s0:s1], order=order, window_s=eff_win, grid=g_s)
    return ((v_out[:, 0], a_out[:, 0]) if is_1d else (v_out, a_out)) if return_pair else (v_out[:, 0] if is_1d else v_out)

def _rpy_rates_to_so3_omega_deg_s(rpy_deg, drpy_deg_s):
    rpy, drpy = np.asarray(rpy_deg, dtype=np.float64), np.asarray(drpy_deg_s, dtype=np.float64)
    is_1d = (rpy.ndim == 1)
    if is_1d: rpy, drpy = rpy[None, :], drpy[None, :]
    phi, th = np.radians(rpy[:, 0]), np.radians(rpy[:, 1])
    cp, sp, ct, st, (dp, dt, dy) = np.cos(phi), np.sin(phi), np.cos(th), np.sin(th), (drpy[:, 0], drpy[:, 1], drpy[:, 2])
    out = np.column_stack((dp - dy * st, dt * cp + dy * sp * ct, -dt * sp + dy * cp * ct))
    return out[0] if is_1d else out

def _regularize_rpy_rates_near_gimbal_lock(rpy_deg, drpy_deg_s, grid=None, use_smooth=False, window_s=0.075):
    rpy, drpy = np.asarray(rpy_deg, dtype=np.float64), np.asarray(drpy_deg_s, dtype=np.float64)
    if (n := len(rpy)) < 3 or grid is None: return drpy, None, False
    th = np.radians(rpy[:, 1])
    ct = np.cos(th)
    if not np.any((abs_ct := np.abs(ct)) < 0.05): return drpy, None, False
    phi, psi = np.radians(rpy[:, 0]), np.radians(rpy[:, 2])
    cp, sp, cy, sy, st, R_arr = np.cos(phi), np.sin(phi), np.cos(psi), np.sin(psi), np.sin(th), np.empty((n, 3, 3), dtype=np.float64)
    R_arr[:, 0, 0], R_arr[:, 0, 1], R_arr[:, 0, 2] = cy * ct, cy * st * sp - sy * cp, cy * st * cp + sy * sp
    R_arr[:, 1, 0], R_arr[:, 1, 1], R_arr[:, 1, 2] = sy * ct, sy * st * sp + cy * cp, sy * st * cp - cy * sp
    R_arr[:, 2, 0], R_arr[:, 2, 1], R_arr[:, 2, 2] = -st, ct * sp, ct * cp
    t_seg = grid[0] if isinstance(grid, tuple) else np.arange(n, dtype=np.float64) * 0.01
    dR = (_smooth_segment_derivatives_continuous(t_seg, R_arr.reshape((n, 9)), order=1, window_s=window_s, grid=grid) if use_smooth else _apply_time_diff_grid(R_arr.reshape((n, 9)), grid)).reshape((n, 3, 3))
    om_r = np.einsum("nji,njk->nik", R_arr, dR)
    wx, wy, wz = np.degrees(0.5 * (om_r[:, 2, 1] - om_r[:, 1, 2])), np.degrees(0.5 * (om_r[:, 0, 2] - om_r[:, 2, 0])), np.degrees(0.5 * (om_r[:, 1, 0] - om_r[:, 0, 1]))
    dpsi_r = (sp * wy + cp * wz) * (ct / (ct * ct + 0.0025))
    drpy_reg, alpha = np.column_stack((wx + st * dpsi_r, cp * wy - sp * wz, dpsi_r)), np.clip((0.05 - abs_ct) / 0.03, 0.0, 1.0)[:, None]
    return (1.0 - alpha) * drpy + alpha * drpy_reg, np.einsum("nij,nj->ni", R_arr, np.column_stack((wx, wy, wz))), True

def _iter_valid_time_segments(t, valid, eff_gap):
    with np.errstate(invalid="ignore"):
        dt_f = np.diff(t)
    for blk in np.split(np.arange(len(t)), np.flatnonzero(~np.isfinite(dt_f) | (dt_f > eff_gap)) + 1):
        for seg in np.split(blk, np.flatnonzero(~valid[blk]) + 1):
            if len(seg := seg[valid[seg]]) >= 3: yield seg

def _diff_segment_order(ts, vals, gs, order, use_sm, eff_win):
    if use_sm: return _smooth_segment_derivatives_continuous(ts, vals, order=order, window_s=eff_win, grid=gs)
    out = _apply_time_diff_grid(vals, gs)
    return _apply_time_diff_grid(out, gs) if int(order) >= 2 else out

def _fk_xyz_rpy_unwrapped(q_deg):
    T_f = fk_batch(np.radians(q_deg), return_full=True)
    return np.ascontiguousarray(T_f[:, :3, 3], dtype=np.float64), _R_batch_to_unwrapped_rpy_deg(T_f[:, :3, :3])

def _diff_rpy_so3(t_seg, rpy_s, g_seg, order, use_sm, eff_win, include_norm=False):
    drpy, om_ex, had_gl = _regularize_rpy_rates_near_gimbal_lock(rpy_s, _diff_segment_order(t_seg, rpy_s, g_seg, 1, use_sm, eff_win), grid=g_seg, use_smooth=use_sm, window_s=eff_win)
    om = om_ex if had_gl else _rpy_rates_to_so3_omega_deg_s(rpy_s, drpy)
    vec3, nsrc = (drpy, om) if order == 1 else ((_smooth_segment_derivatives_continuous(t_seg, rpy_s, order=2, window_s=eff_win, grid=g_seg), _smooth_segment_derivatives_continuous(t_seg, om, order=1, window_s=eff_win, grid=g_seg)) if (use_sm and not had_gl) else (_apply_time_diff_grid(drpy, g_seg), _apply_time_diff_grid(om, g_seg)))
    return np.column_stack((vec3, np.linalg.norm(nsrc, axis=1))) if include_norm else vec3

def quantities(times, angles, mode='Góc', *, model_verified=True, max_gap_s=None, include_path=False, smooth_quantized=None, quantized=None, window_s=0.075):
    if smooth_quantized is None and quantized is not None: smooth_quantized = bool(quantized)
    t, arr_in = np.asarray(times, dtype=float), np.asarray(angles, dtype=float)
    spatial, is_rpy = mode in ('XYZ', 'Vận tốc XYZ', 'Gia tốc XYZ'), mode in ('RPY', 'Vận tốc RPY', 'Gia tốc RPY')
    if arr_in.ndim == 2 and arr_in.shape[1] in (3, 4) and (spatial or is_rpy):
        q = np.full((len(arr_in), 4 if (arr_in.shape[1] == 4 or include_path) else 3), np.nan)
        if model_verified:
            q[:, :arr_in.shape[1]] = arr_in
            if is_rpy: q[:, :3] = _unwrap_rpy_deg_finite(q[:, :3])
            if arr_in.shape[1] == 3 and include_path and len(arr_in) > 0: q[:, 3] = _compute_segmented_arc_length(q[:, :3])
    else:
        q = arr_in.reshape((-1, 6))
        if spatial or is_rpy:
            result = np.full((len(q), 4 if include_path else 3), np.nan)
            if not model_verified: return result
            if np.any(vr := np.all(np.isfinite(q), axis=1)):
                result[vr, :3] = _unwrap_rpy_deg_finite(_fk_xyz_rpy_unwrapped(q[vr])[1]) if is_rpy else fk_tcp_batch(np.radians(q[vr]))
            if include_path and len(q) > 0: result[:, 3] = _compute_segmented_arc_length(result[:, :3])
            q = result
    if not (order := {'Góc': 0, 'Vận tốc': 1, 'Vận tốc góc': 1, 'Gia tốc': 2, 'Gia tốc góc': 2, 'XYZ': 0, 'Vận tốc XYZ': 1, 'Gia tốc XYZ': 2, 'RPY': 0, 'Vận tốc RPY': 1, 'Gia tốc RPY': 2}[mode]): return q
    with np.errstate(invalid="ignore"): dt0 = np.diff(t)
    if len(t) < 3 or bool(np.any(dt0 < 0.0)): return np.full(q.shape, np.nan)
    inv_q = None
    if bool(np.any(dt0 <= 1e-9)) and _fast_all_finite(t):
        t, q, inv_q = _coalesce_duplicate_time_samples(t, q)
        if inv_q is None or len(t) < 3: return np.full(q.shape, np.nan)
    result, all_fin = np.full(q.shape, np.nan), _fast_all_finite(q) and _fast_all_finite(t)
    valid = np.ones(len(t), dtype=bool) if all_fin else (np.isfinite(t) & np.isfinite(q).all(axis=1))
    if (n_valid := len(t) if all_fin else int(np.count_nonzero(valid))) < 3: return result[inv_q] if inv_q is not None else result
    _, _, eff_gap, eff_win = _resolve_dt_gap_win(t, window_s, max_gap_s, min_dt=1e-9)
    auto_stair = _is_quantized_staircase(q if all_fin else q[valid], t if all_fin else t[valid]) if (smooth_quantized is None and n_valid >= 7) else False
    for seg in _iter_valid_time_segments(t, valid, eff_gap):
        vals, t_seg, inv_s = q[seg], t[seg], None
        if bool(np.any(np.diff(t_seg) <= 1e-9)):
            t_seg, vals, inv_s = _coalesce_duplicate_time_samples(t_seg, vals)
            if inv_s is None or len(t_seg) < 3: continue
        g_seg, use_sm = _prepare_time_diff_grid(t_seg, min_dt=1e-9), (bool(smooth_quantized) if smooth_quantized is not None else (True if auto_stair else (False if len(seg) == n_valid else _is_quantized_staircase(vals, t_seg))))
        if is_rpy: seg_out = _diff_rpy_so3(t_seg, vals[:, :3] if vals.shape[1] == 4 else vals, g_seg, order, use_sm, eff_win, include_norm=(vals.shape[1] == 4))
        else:
            dout = _diff_segment_order(t_seg, vals[:, :3] if (spatial and vals.shape[1] == 4) else vals, g_seg, order, use_sm, eff_win)
            seg_out = np.column_stack((dout, np.linalg.norm(dout, axis=1))) if (spatial and vals.shape[1] == 4) else dout
        result[seg] = seg_out[inv_s] if inv_s is not None else seg_out
    return result[inv_q] if inv_q is not None else result

def planned_kinematics(points_or_q, dt_or_t=None, *, model_verified=True):
    arr = np.asarray(points_or_q, dtype=np.float64)
    if arr.ndim == 2 and arr.shape[1] >= 7 and dt_or_t is None:
        t_raw, q_deg = np.ascontiguousarray(arr[:, 0], dtype=np.float64), np.ascontiguousarray(arr[:, 1:7], dtype=np.float64)
    else:
        q_deg = np.ascontiguousarray(arr.reshape((-1, 6)), dtype=np.float64)
        n_p = len(q_deg)
        if dt_or_t is None: t_raw = np.arange(n_p, dtype=np.float64) * 0.02
        elif (da := np.asarray(dt_or_t, dtype=np.float64).ravel()).size == 1: t_raw = np.arange(n_p, dtype=np.float64) * max(float(da[0]) * (1e-6 if float(da[0]) > 100.0 else 1.0), 1e-6)
        elif da.size in (n_p, max(0, n_p - 1)):
            if da.size == n_p and da[0] == 0.0 and np.all(np.diff(da) > 0.0): t_raw = da
            else:
                steps, t_raw = (da[:-1] if da.size == n_p else da), np.zeros(n_p, dtype=np.float64)
                if steps.size > 0: np.cumsum(np.maximum(steps * (1e-6 if (da.size > 0 and float(np.median(da)) > 100.0) else 1.0), 1e-6), out=t_raw[1:])
        else: t_raw = np.linspace(0.0, max(1e-3, float(n_p - 1) * 0.02), n_p, dtype=np.float64)
    if (n := len(q_deg)) == 0:
        z6, z3, z1 = np.empty((0, 6)), np.empty((0, 3)), np.empty(0)
        return {"t": z1, "dt_s": z1, "q_deg": z6, "dq_deg_s": z6, "ddq_deg_s2": z6, "xyz_mm": z3, "rpy_deg": z3, "drpy_deg_s": z3, "ddrpy_deg_s2": z3, "v_tcp_mm_s": z3, "a_tcp_mm_s2": z3, "v_tcp_norm_mm_s": z1, "a_tcp_norm_mm_s2": z1, "vt_mm_s": z1, "at_mm_s2": z1, "tcp_speed_mm_s": z1, "tcp_accel_mm_s2": z1, "s_arc_mm": z1}
    t_u, q_u, inv_pk = _coalesce_duplicate_time_samples(t_raw, q_deg)
    grid = _prepare_time_diff_grid(t_u)
    t_safe = _sanitize_monotonic_time(t_raw) if inv_pk is not None else grid[0]
    dt_s = np.diff(t_safe, prepend=t_safe[0])
    if n > 1: dt_s[0] = dt_s[1]
    _ex, dq_u = (lambda a: a[inv_pk] if inv_pk is not None else a), _apply_time_diff_grid(q_u, grid)
    if model_verified:
        xyz_mm, rpy_deg = _fk_xyz_rpy_unwrapped(q_deg)
        xyz_u, rpy_u = (xyz_mm, rpy_deg) if inv_pk is None else _fk_xyz_rpy_unwrapped(q_u)
    else: xyz_mm, rpy_deg, xyz_u, rpy_u = np.zeros((n, 3)), np.zeros((n, 3)), np.zeros((len(t_u), 3)), np.zeros((len(t_u), 3))
    drpy_u = _diff_rpy_so3(grid[0], rpy_u, grid, 1, False, 0.075)
    v_u = _apply_time_diff_grid(xyz_u, grid)
    v_tcp, a_tcp = _ex(v_u), _ex(_apply_time_diff_grid(v_u, grid))
    vn, an = np.sqrt(np.einsum("ij,ij->i", v_tcp, v_tcp)), np.sqrt(np.einsum("ij,ij->i", a_tcp, a_tcp))
    return {"t": t_safe, "dt_s": dt_s, "q_deg": q_deg, "dq_deg_s": _ex(dq_u), "ddq_deg_s2": _ex(_apply_time_diff_grid(dq_u, grid)), "xyz_mm": xyz_mm, "rpy_deg": rpy_deg, "drpy_deg_s": _ex(drpy_u), "ddrpy_deg_s2": _ex(_apply_time_diff_grid(drpy_u, grid)), "v_tcp_mm_s": v_tcp, "a_tcp_mm_s2": a_tcp, "v_tcp_norm_mm_s": vn, "a_tcp_norm_mm_s2": an, "vt_mm_s": vn, "at_mm_s2": _ex(_apply_time_diff_grid(np.sqrt(np.einsum("ij,ij->i", v_u, v_u)), grid)), "tcp_speed_mm_s": vn, "tcp_accel_mm_s2": an, "s_arc_mm": _compute_segmented_arc_length(xyz_mm)}

def _coalesce_duplicate_time_samples(t_arr, y_arr=None, min_dt=1e-9):
    t = _as_f64_1d(t_arr)
    if (keep := _strict_monotonic_mask(t, min_dt=min_dt)) is None: return t, y_arr, None
    return t[keep], (y_arr[keep] if (y_arr is not None and len(y_arr) == len(t)) else y_arr), np.cumsum(keep) - 1

def _sanitize_monotonic_time(times, min_dt=1e-4):
    t, floor_dt = _as_f64_1d(times), (float(min_dt) if min_dt > 0.0 else 1e-4)
    if (n := len(t)) < 2: return t if _fast_all_finite(t) else np.zeros(n, dtype=np.float64)
    if math.isfinite(float(t[0])) and math.isfinite(float(t[-1])) and float(np.min(np.diff(t))) > 1e-9: return t
    tc = t if _fast_all_finite(t) else np.where(np.isfinite(t), t, 0.0)
    dt = np.diff(tc)
    pos, t_out = dt[dt > floor_dt], np.empty(n, dtype=np.float64)
    t_out[0] = float(tc[0])
    np.cumsum(np.where(dt > floor_dt, dt, float(np.median(pos)) if len(pos) else floor_dt), out=t_out[1:])
    t_out[1:] += t_out[0]
    return t_out

def _prepare_time_diff_grid(t_raw, min_dt=1e-4):
    r, floor_dt = _as_f64_1d(t_raw), (float(min_dt) if min_dt > 0.0 else 1e-4)
    if (n := len(r)) < 2: return (r if _fast_all_finite(r) else np.zeros(n, dtype=np.float64)), True, 1.0, None, False, False
    ts = _sanitize_monotonic_time(r, min_dt=floor_dt)
    san, dt = ts is not r, np.diff(ts)
    fix_h = san and (n >= 3) and not (math.isfinite(float(r[1] - r[0])) and float(r[1] - r[0]) > 0.0)
    fix_t = san and (n >= 3) and not (math.isfinite(float(r[-1] - r[-2])) and float(r[-1] - r[-2]) > 0.0)
    dt_min, dt_max = float(np.min(dt)), float(np.max(dt))
    if (dt_max - dt_min) <= 1e-9 * max(dt_max, 1.0): return ts, True, float(n - 1) / (float(ts[-1]) - float(ts[0])), None, fix_h, fix_t
    weights = None
    if n > 2:
        hs, hd = dt[:-1], dt[1:]
        den = hs * hd * (hs + hd)
        weights = (-hd * hd / den, (hd * hd - hs * hs) / den, hs * hs / den)
    return ts, False, (1.0 / float(dt[0]), 1.0 / float(dt[-1])), weights, fix_h, fix_t

def _apply_time_diff_grid(arr, grid, out=None, scratch=None):
    ts, is_u, edge_inv, weights, fix_h, fix_t = grid
    n, res = len(arr), (np.empty_like(arr) if out is None else out)
    if n < 2: return res.fill(0.0) or res
    if is_u:
        inv_2dt = 0.5 * edge_inv
        if n > 2:
            np.subtract(arr[2:], arr[:-2], out=res[1:-1])
            res[1:-1] *= inv_2dt
            res[0], res[-1] = (-3.0 * arr[0] + 4.0 * arr[1] - arr[2]) * inv_2dt, (arr[-3] - 4.0 * arr[-2] + 3.0 * arr[-1]) * inv_2dt
        else: res[0], res[-1] = (arr[1] - arr[0]) * edge_inv, (arr[-1] - arr[-2]) * edge_inv
    else:
        inv0, inve = edge_inv
        if n > 2:
            wp, wc, wn = weights if arr.ndim == 1 else tuple(w[:, None] for w in weights)
            ms = (n - 2,) if arr.ndim == 1 else (n - 2, arr.shape[1])
            tmp = np.empty(ms, dtype=np.float64) if (scratch is None or scratch.shape != ms) else scratch
            np.multiply(arr[:-2], wp, out=res[1:-1])
            np.multiply(arr[1:-1], wc, out=tmp)
            res[1:-1] += tmp
            np.multiply(arr[2:], wn, out=tmp)
            res[1:-1] += tmp
            t0, t1, t2, tm2, tm1, tn = float(ts[0]), float(ts[1]), float(ts[2]), float(ts[-3]), float(ts[-2]), float(ts[-1])
            d01, d02, d12, dn0, dn1, de01 = t0 - t1, t0 - t2, t1 - t2, tn - tm2, tn - tm1, tm2 - tm1
            res[0] = (arr[0] * ((2 * t0 - t1 - t2) / (d01 * d02)) + arr[1] * ((t0 - t2) / (-d01 * d12)) + arr[2] * ((t0 - t1) / (d02 * d12))) if (abs(d01) > 1e-12 and abs(d02) > 1e-12 and abs(d12) > 1e-12) else (arr[1] - arr[0]) * inv0
            res[-1] = (arr[-3] * ((tn - tm1) / (-de01 * dn0)) + arr[-2] * ((tn - tm2) / (de01 * dn1)) + arr[-1] * ((2 * tn - tm2 - tm1) / (dn0 * dn1))) if (abs(dn0) > 1e-12 and abs(dn1) > 1e-12 and abs(de01) > 1e-12) else (arr[-1] - arr[-2]) * inve
        else: res[0], res[-1] = (arr[1] - arr[0]) * inv0, (arr[-1] - arr[-2]) * inve
    if fix_h: res[0] = res[1]
    if fix_t: res[-1] = res[-2]
    if not _fast_all_finite(res): res[~np.isfinite(res)] = 0.0
    return res

def _diff_order_grid(arr, grid, order, out1=None, out2=None, scratch=None):
    v = _apply_time_diff_grid(arr, grid, out=out1, scratch=scratch)
    return v if int(order) <= 1 else _apply_time_diff_grid(v, grid, out=out2, scratch=scratch)

def _store_with_norm(dst, sl, with_norm):
    if with_norm:
        dst[:, :3], dst[:, 3] = sl, np.sqrt(np.einsum("ij,ij->i", sl, sl))
    else: dst[:] = sl

def _diff_slice_patch(t_sub, q_sub, out_v, w0, w1, off, out_a=None, w0_a=0, off_a=0, with_norm=False):
    g = _prepare_time_diff_grid(t_sub, min_dt=1e-9)
    vp = _apply_time_diff_grid(q_sub, g)
    _store_with_norm(out_v[w0:w1], vp[off:off + (w1 - w0)], with_norm)
    if out_a is not None: _store_with_norm(out_a[w0_a:w1], _apply_time_diff_grid(vp, g)[off_a:off_a + (w1 - w0_a)], with_norm)

class _IncDerivRing:
    """PY31-A02 / PY41B-03: Zero-copy gap-aware sliding incremental derivative ring (vel/acc + optional norm)."""
    __slots__ = ("_cols", "_out_cols", "_with_norm", "_buf_cap", "_head", "_n", "_seq0", "_seq1", "_syn0", "_syn1", "_v_buf", "_a_buf", "_t_buf", "_has_a", "_use_sm", "_inc_ok", "_dt_med", "_eff_gap", "_gap_seqs", "_seg_meta", "_ref_q0", "_ref_qm", "_ref_q1", "_qt", "_dt_min", "_dh_max")

    def __init__(self, cols=6, *, with_norm=False, capacity=30000):
        self._cols, self._with_norm, self._out_cols = int(cols), bool(with_norm), int(cols) + (1 if with_norm else 0)
        self._buf_cap = max(256, int(capacity) + min(max(256, int(capacity) // 4), 8192))
        self._v_buf = self._a_buf = self._t_buf = self._ref_q0 = self._ref_qm = self._ref_q1 = None
        self._dt_med, self._eff_gap, self._gap_seqs, self._seg_meta, self._qt = 0.01, 0.045, [], [], _ChunkQuantTracker(self._cols)
        self.clear()

    def clear(self):
        self._head = self._n = self._syn0 = self._syn1 = 0
        self._seq0, self._seq1, self._dt_min, self._dh_max, self._has_a, self._use_sm, self._inc_ok = None, None, [None, None], [-1, -1], False, False, False
        self._gap_seqs.clear()
        self._seg_meta.clear()
        self._qt.clear()

    def _mark_dirty(self, k, t_seq=None, h_end=-1):
        if t_seq is not None and (self._dt_min[k] is None or t_seq < self._dt_min[k]): self._dt_min[k] = t_seq
        if h_end > self._dh_max[k]: self._dh_max[k] = h_end

    def consume_dirty(self, order=1):
        k, (s0, s1) = (1 if int(order) >= 2 else 0), ((self._seq0, self._seq1) if self._seq0 is not None else (self._syn0, self._syn1))
        dt, dh = (max(0, s1 - self._dt_min[k]) if self._dt_min[k] is not None else 0), (max(0, self._dh_max[k] - s0) if self._dh_max[k] > s0 else 0)
        self._dt_min[k], self._dh_max[k] = None, -1
        return dt, dh

    def _detect_delta(self, t, q, seq0, seq1):
        if not self._inc_ok or self._n < 16 or self._t_buf is None: return None
        if seq0 is not None and seq1 is not None and self._seq0 is not None:
            ev, dn = seq0 - self._seq0, seq1 - self._seq1
            return (ev, dn) if (ev >= 0 and dn >= 0 and (self._n - ev) >= 16) else None
        prev_t, t0 = self._t_buf[self._head:self._head + self._n], float(t[0])
        if t0 == float(prev_t[0]): ev = 0
        elif t0 > float(prev_t[0]):
            ev = int(np.searchsorted(prev_t, t0, side="left"))
            if ev >= self._n - 16 or float(prev_t[ev]) != t0: return None
        else: return None
        n_keep, dn = self._n - ev, len(t) - (self._n - ev)
        if dn < 0 or n_keep < 16 or float(t[n_keep - 1]) != float(prev_t[-1]) or float(t[n_keep >> 1]) != float(prev_t[ev + (n_keep >> 1)]) or not (abs(float(q[n_keep - 1, 0]) - self._ref_q1) <= 1e-12) or (ev == 0 and (float(q[0, 0]) != self._ref_q0 or float(q[self._n >> 1, 0]) != self._ref_qm)): return None
        return (ev, dn)

    def _compute_seg_va(self, t_s, q_s, v_dst, a_dst, cur_sm, eff_win, need_a):
        if (slen := len(t_s)) < 3:
            v_dst.fill(0.0)
            if slen == 2: _store_with_norm(v_dst, np.broadcast_to((q_s[1] - q_s[0]) / max(1e-6 if cur_sm else 1e-9, float(t_s[1] - t_s[0])), (2, self._cols)), self._with_norm)
            if need_a and a_dst is not None: a_dst.fill(0.0)
            return ([], self._dt_med)
        g_s = _prepare_time_diff_grid(t_s, min_dt=1e-9)
        if cur_sm:
            meta_s, pos_dt = [], (d0 := np.diff(g_s[0]))[d0 > 1e-6]
            dtm_s = max(1e-4, float(np.median(pos_dt)) if len(pos_dt) else 0.01)
            if need_a:
                vs, as_ = _smooth_segment_derivatives_continuous(t_s, q_s, window_s=eff_win, grid=g_s, return_both=True, meta_out=meta_s)
                _store_with_norm(v_dst, vs, self._with_norm)
                _store_with_norm(a_dst, as_, self._with_norm)
            else: _store_with_norm(v_dst, _smooth_segment_derivatives_continuous(t_s, q_s, order=1, window_s=eff_win, grid=g_s, meta_out=meta_s), self._with_norm)
            return (meta_s, dtm_s)
        _store_with_norm(v_dst, vs := _apply_time_diff_grid(q_s, g_s), self._with_norm)
        if need_a and a_dst is not None: _store_with_norm(a_dst, _apply_time_diff_grid(vs, g_s), self._with_norm)
        return ([], self._dt_med)

    def _materialize_a_from_v(self, t, h, n, qs0=None):
        s0_b = (self._seq0 if self._seq0 is not None else self._syn0) if qs0 is None else qs0
        edges, v_all, a_all = (0, *(gs - s0_b for gs in self._gap_seqs if 0 < (gs - s0_b) < n), n), self._v_buf[h:h + n], self._a_buf[h:h + n]
        for si, (a0, a1) in enumerate(zip(edges[:-1], edges[1:])):
            v_s, a_s = v_all[a0:a1], a_all[a0:a1]
            if (a1 - a0) < 3:
                a_s.fill(0.0)
                continue
            t_s, g_s = t[a0:a1], _prepare_time_diff_grid(t[a0:a1], min_dt=1e-9)
            if self._use_sm and si < len(self._seg_meta) and len(cm := self._seg_meta[si][0]) == self._cols:
                dtm_s = self._seg_meta[si][1]
                for c, (ed_c, _qs_c, k2) in enumerate(cm):
                    a_s[:, c] = 0.0 if ed_c < 0.0 else (_convolve_1d_padded(ac, t_s, dtm_s, k2, const_extrap=True) if ((ac := _apply_time_diff_grid(v_s[:, c], g_s)) is not None and k2 is not None) else ac)
                if self._with_norm: a_s[:, 3] = np.sqrt(np.einsum("ij,ij->i", a_s[:, :3], a_s[:, :3]))
            else: _store_with_norm(a_s, _apply_time_diff_grid(v_s[:, :self._cols], g_s), self._with_norm)
        self._has_a, self._dt_min[1], self._dh_max[1] = True, s0_b, -1

    def _save_meta(self, h, t, q, n, seq0, seq1):
        self._t_buf[h:h + n], self._n, self._seq0, self._seq1 = t, n, seq0, seq1
        self._ref_q0, self._ref_qm, self._ref_q1 = float(q[0, 0]), float(q[n >> 1, 0]), float(q[-1, 0])

    def _full_compute(self, t, q, order, smooth_staircase, window_s, qt, seq0, seq1):
        if (n := len(t)) > self._buf_cap or self._v_buf is None:
            self._buf_cap = max(n + min(max(256, n // 4), 8192), self._buf_cap)
            self._v_buf, self._a_buf, self._t_buf = np.empty((self._buf_cap, self._out_cols)), np.empty((self._buf_cap, self._out_cols)), np.empty(self._buf_cap)
        self._head, dt0 = 0, (np.diff(t) if n >= 2 else np.empty(0, dtype=np.float64))
        qs0, qs1 = (seq0, seq1) if seq0 is not None else (0, n)
        if seq0 is None: self._syn0, self._syn1 = qs0, qs1
        self._dt_min, self._dh_max = [qs0, qs0], [-1, -1]
        _, dt_med, eff_gap, eff_win = _resolve_dt_gap_win(t, window_s, 0.045, min_dt=1e-9)
        self._dt_med, self._eff_gap, need_a = max(1e-4, dt_med), eff_gap, int(order) >= 2
        self._gap_seqs.clear()
        self._seg_meta.clear()
        if _fast_all_finite(t) and _fast_all_finite(q) and n >= 3 and bool(np.all(dt0 > 1e-9)):
            if seq0 is None and qt is self._qt: qt.clear()
            cur_sm, splits = bool(smooth_staircase and qt.check(t, q, qs0, qs1)), (np.flatnonzero(dt0 > eff_gap) + 1).tolist()
            self._gap_seqs, edges = [qs0 + sp for sp in splits], (0, *splits, n)
            for a0, a1 in zip(edges[:-1], edges[1:]): self._seg_meta.append(self._compute_seg_va(t[a0:a1], q[a0:a1], self._v_buf[a0:a1], self._a_buf[a0:a1], cur_sm, eff_win, need_a))
            self._has_a, self._use_sm, self._inc_ok = need_a, cur_sm, True
        else:
            self._use_sm, self._inc_ok, self._has_a = False, False, need_a
            _store_with_norm(self._v_buf[:n], _compute_segmented_derivative(t, q, order=1, smooth_staircase=smooth_staircase, window_s=window_s), self._with_norm)
            if need_a: _store_with_norm(self._a_buf[:n], _compute_segmented_derivative(t, q, order=2, smooth_staircase=smooth_staircase, window_s=window_s), self._with_norm)
        self._save_meta(0, t, q, n, seq0, seq1)
        return self._a_buf[:n] if need_a else self._v_buf[:n]

    _sm_halo = staticmethod(lambda ed_c, qs_c, dt_m: (is_c := (qs_c >= 0.35 or ed_c > 2.4 * dt_m), (max(64, int(math.ceil((min(0.85, max(0.28, 3.0 * ed_c)) if qs_c >= 0.35 else min(0.50, max(0.24, 3.2 * ed_c))) / dt_m)) + 16) if is_c else 56)))

    def _update_norms(self, v_view, a_view, s0, s1):
        if self._with_norm and s1 > s0:
            v_view[s0:s1, 3] = np.sqrt(np.einsum("ij,ij->i", v_view[s0:s1, :3], v_view[s0:s1, :3]))
            if self._has_a: a_view[s0:s1, 3] = np.sqrt(np.einsum("ij,ij->i", a_view[s0:s1, :3], a_view[s0:s1, :3]))

    def _patch_smooth_tail(self, t, q, v_view, a_view, s0, old_end, new_end, eff_w, seg_idx):
        cm, dt_m = self._seg_meta[seg_idx]
        if (new_end - s0) < 256 or len(cm) != self._cols:
            self._seg_meta[seg_idx] = self._compute_seg_va(t[s0:new_end], q[s0:new_end], v_view[s0:new_end], a_view[s0:new_end] if self._has_a else None, True, eff_w, self._has_a)
            return new_end - s0
        gf_box, max_d, sub_grids, sm0_done = [None], new_end - old_end, {}, set()
        _sg = lambda a_i, b_i: sub_grids.setdefault((a_i, b_i), _prepare_time_diff_grid(t[a_i:b_i], min_dt=1e-9))
        def _wc(ci, d0, d1, vc, ac, off=0):
            v_view[d0:d1, ci] = vc[off:off + (d1 - d0)]
            if self._has_a and ac is not None: a_view[d0:d1, ci] = ac[off:off + (d1 - d0)]
        def _fc(ci):
            if gf_box[0] is None: gf_box[0] = _prepare_time_diff_grid(t[s0:new_end], min_dt=1e-9)
            vc, ac, cm[ci] = _smooth_col_va(t[s0:new_end], q[s0:new_end, ci], dt_m, eff_w, gf_box[0], self._has_a)
            _wc(ci, s0, new_end, vc, ac)
        sm0_cols = [c for c in range(self._cols) if cm[c][0] == 0.0]
        if len(sm0_cols) >= 2 and (h0_s := max(s0, old_end - 56)) > s0 and int(np.count_nonzero(np.abs(np.diff(q_sub0 := q[h0_s:new_end, sm0_cols], axis=0)) <= 1e-7)) <= int(0.055 * max(1, len(q_sub0) - 1) * len(sm0_cols)):
            t_s0, ns0, w0_s, m_hw3 = t[h0_s:new_end], new_end - h0_s, max(h0_s, old_end - 24), max(1, (new_end - h0_s - 1) // 3)
            hw1, hw2 = min(max(2, int(round(0.032 / dt_m))), m_hw3), min(max(2, int(round(0.038 / dt_m))), m_hw3)
            v_s0 = _apply_time_diff_grid(_convolve_2d_cols(q_sub0, t_s0, dt_m, _get_tricube_sg_kernel(min(max(3, int(round(0.052 / dt_m))), m_hw3), 2)), _sg(h0_s, new_end))
            if hw1 >= 2 and ns0 > 2 * hw1 + 1: v_s0 = _convolve_2d_cols(v_s0, t_s0, dt_m, _get_tricube_sg_kernel(hw1, 2), const_extrap=True)
            v_view[w0_s:new_end, sm0_cols] = v_s0[w0_s - h0_s:]
            if self._has_a:
                a_s0 = _apply_time_diff_grid(v_s0, _sg(h0_s, new_end))
                if hw2 >= 2 and ns0 > 2 * hw2 + 1: a_s0 = _convolve_2d_cols(a_s0, t_s0, dt_m, _get_tricube_sg_kernel(hw2, 2), const_extrap=True)
                a_view[w0_s:new_end, sm0_cols] = a_s0[w0_s - h0_s:]
            max_d, sm0_done = max(max_d, new_end - w0_s), set(sm0_cols)
        for c in range(self._cols):
            if c in sm0_done: continue
            ed_c, qs_c, _k2 = cm[c]
            if ed_c < 0.0:
                if float(np.max(np.abs(np.diff(q[old_end - 1:new_end, c])))) > 1e-7:
                    _fc(c)
                    max_d = new_end - s0
                else:
                    v_view[old_end:new_end, c] = 0.0
                    if self._has_a: a_view[old_end:new_end, c] = 0.0
                continue
            is_coarse, halo = self._sm_halo(ed_c, qs_c, dt_m)
            h0, w0 = max(s0, old_end - halo), max(max(s0, old_end - halo), old_end - (36 if qs_c >= 0.35 else 24))
            if is_coarse and h0 > s0 and int(np.count_nonzero(np.abs(np.diff(q[h0:old_end, c])) > 1e-7)) < 8 and len(nz_s := np.flatnonzero(np.abs(np.diff(q[(sc0 := max(s0, old_end - min(old_end - s0, 600))):old_end, c])) > 1e-7)) >= 8:
                h0 = min(h0, sc0 + max(0, int(nz_s[-8]) - 16))
            max_d = max(max_d, new_end - w0)
            if float(np.max(np.abs(np.diff(q[h0:new_end, c])))) <= 1e-7:
                v_view[w0:new_end, c] = 0.0
                if self._has_a: a_view[w0:new_end, c] = 0.0
            elif h0 == s0:
                _fc(c)
                max_d = new_end - s0
            else: _wc(c, w0, new_end, *_smooth_col_va(t[h0:new_end], q[h0:new_end, c], dt_m, eff_w, _sg(h0, new_end), self._has_a, fixed_meta=(ed_c, qs_c))[:2], w0 - h0)
        self._update_norms(v_view, a_view, max(s0, new_end - max_d), new_end)
        return max_d

    def update(self, t_arr, q_arr, *, order=1, smooth_staircase=True, window_s=0.075, quant_tracker=None, seq0=None, seq1=None, short_fill=math.nan):
        t, q = _as_f64_1d(t_arr), _as_f64_2d(q_arr, self._cols)
        if (n := len(t)) < 3 or len(q) != n:
            if n == 2 and not math.isnan(short_fill) and int(order) == 1:
                v2 = _apply_time_diff_grid(q, _prepare_time_diff_grid(t, min_dt=1e-9))
                return np.hstack((v2, np.sqrt(np.einsum("ij,ij->i", v2, v2))[:, None])) if self._with_norm else v2
            return np.full((n, self._out_cols), short_fill, dtype=np.float64)
        qt = quant_tracker if quant_tracker is not None else self._qt
        if (delta := self._detect_delta(t, q, seq0, seq1)) is None: return self._full_compute(t, q, order, smooth_staircase, window_s, qt, seq0, seq1)
        ev, dn = delta
        n_keep = self._n - ev
        if ev == 0 and dn == 0:
            if int(order) >= 2 and not self._has_a: self._materialize_a_from_v(t, self._head, n)
            return (self._a_buf if int(order) >= 2 else self._v_buf)[self._head:self._head + n]
        dt_n = np.diff(t[n_keep - 1:]) if dn > 0 else np.empty(0, dtype=np.float64)
        qs0, qs1 = (seq0, seq1) if seq0 is not None else (self._syn0 + ev, self._syn1 + dn)
        rem_gaps = [g for g in self._gap_seqs if g > qs0]
        first_seg_end = (rem_gaps[0] - qs0) if rem_gaps else n
        if (dn > max(512, n >> 2) or (self._use_sm and n < 256) or (dn > 0 and (not (_fast_all_finite(t[n_keep:]) and _fast_all_finite(q[n_keep:])) or not bool(np.all(dt_n > 1e-9))))
                or (cur_sm := bool(smooth_staircase and qt.check(t, q, qs0, qs1))) != self._use_sm or not self._seg_meta or (ev > 0 and first_seg_end < 3) or n > self._buf_cap):
            return self._full_compute(t, q, order, smooth_staircase, window_s, qt, seq0, seq1)
        if seq0 is None: self._syn0, self._syn1 = qs0, qs1
        self._head += ev
        if self._head + n > self._buf_cap:
            if (h0 := self._head) > 0 and n_keep > 0:
                self._v_buf[:n_keep], self._t_buf[:n_keep] = self._v_buf[h0:h0 + n_keep], self._t_buf[h0:h0 + n_keep]
                if self._has_a: self._a_buf[:n_keep] = self._a_buf[h0:h0 + n_keep]
            self._head = 0
        while self._gap_seqs and self._gap_seqs[0] <= qs0:
            self._gap_seqs.pop(0)
            if len(self._seg_meta) > 1: self._seg_meta.pop(0)
        h, eff_w = self._head, max(float(window_s), 3.5 * self._dt_med)
        v_view, a_view = self._v_buf[h:h + n], self._a_buf[h:h + n]
        if int(order) >= 2 and not self._has_a: self._materialize_a_from_v(t[:n_keep], h, n_keep, qs0)
        out_a, t_v, t_a, h_end = (a_view if self._has_a else None), None, None, -1
        if dn > 0:
            g_locs = [n_keep + int(g) for g in np.flatnonzero(dt_n > self._eff_gap)]
            tail_s0, old_end = (self._gap_seqs[-1] - qs0) if self._gap_seqs else 0, (g_locs[0] if g_locs else n)
            if old_end > n_keep:
                if not cur_sm:
                    if (n_keep - tail_s0) < 3:
                        self._compute_seg_va(t[tail_s0:old_end], q[tail_s0:old_end], v_view[tail_s0:old_end], out_a[tail_s0:old_end] if out_a is not None else None, False, eff_w, self._has_a)
                        t_v = t_a = qs0 + tail_s0
                    else:
                        p0, w0, w0_a = max(tail_s0, n_keep - 5), max(tail_s0, n_keep - 2), max(tail_s0, n_keep - 3)
                        _diff_slice_patch(t[p0:old_end], q[p0:old_end], v_view, w0, old_end, w0 - p0, out_a=out_a, w0_a=w0_a, off_a=w0_a - p0, with_norm=self._with_norm)
                        t_v, t_a = qs0 + w0, qs0 + w0_a
                else:
                    t_v = t_a = qs0 + old_end - self._patch_smooth_tail(t, q, v_view, a_view, tail_s0, n_keep, old_end, eff_w, len(self._seg_meta) - 1)
            for sa, sb in zip(g_locs, (*g_locs[1:], n)):
                self._seg_meta.append(self._compute_seg_va(t[sa:sb], q[sa:sb], v_view[sa:sb], out_a[sa:sb] if out_a is not None else None, cur_sm, eff_w, self._has_a))
                self._gap_seqs.append(qs0 + sa)
            if g_locs and t_v is None: t_v = t_a = qs0 + g_locs[0]
        if ev > 0:
            if not cur_sm:
                _diff_slice_patch(t[:min(first_seg_end, 7)], q[:min(first_seg_end, 7)], v_view, 0, hw := min(4, first_seg_end), 0, out_a=out_a, w0_a=0, off_a=0, with_norm=self._with_norm)
                h_end = qs0 + hw
            elif first_seg_end < 256 or len(self._seg_meta[0][0]) != self._cols:
                self._seg_meta[0] = self._compute_seg_va(t[:first_seg_end], q[:first_seg_end], v_view[:first_seg_end], out_a[:first_seg_end] if out_a is not None else None, True, eff_w, self._has_a)
                h_end = qs0 + first_seg_end
            else:
                (cm0, dtm0), max_h, sg0 = self._seg_meta[0], 0, {}
                for c, (ed_c, qs_c, _k2) in enumerate(cm0):
                    if ed_c < 0.0: continue
                    is_c, halo = self._sm_halo(ed_c, qs_c, dtm0)
                    hw_c = min(48 if is_c else 28, h1 := min(first_seg_end, halo))
                    vc, ac = _smooth_col_va(t[:h1], q[:h1, c], dtm0, eff_w, sg0.setdefault(h1, _prepare_time_diff_grid(t[:h1], min_dt=1e-9)), self._has_a, fixed_meta=(ed_c, qs_c))[:2]
                    v_view[:hw_c, c] = vc[:hw_c]
                    if self._has_a and ac is not None: a_view[:hw_c, c] = ac[:hw_c]
                    if hw_c > max_h: max_h = hw_c
                self._update_norms(v_view, a_view, 0, max_h)
                h_end = qs0 + max_h if max_h > 0 else -1
        self._mark_dirty(0, t_v, h_end)
        if self._has_a: self._mark_dirty(1, t_a, h_end)
        self._save_meta(h, t, q, n, seq0, seq1)
        return a_view if int(order) >= 2 else v_view

def _safe_time_gradient(values, t_raw, t_safe=None, min_dt=1e-4):
    arr = _as_f64(values)
    if not _fast_all_finite(arr): return _compute_segmented_derivative(t_safe if t_safe is not None else t_raw, arr, order=1)
    if (n := len(arr)) < 2: return np.zeros_like(arr)
    t_u, arr_u, inv_g = _coalesce_duplicate_time_samples(t_raw, arr)
    if inv_g is not None and len(t_u) >= 2: return _apply_time_diff_grid(arr_u, _prepare_time_diff_grid(t_u, min_dt=min_dt))[inv_g]
    if t_safe is not None and t_safe is not t_raw:
        gt, r = _prepare_time_diff_grid(t_safe, min_dt=min_dt), _as_f64_1d(t_raw)
        grid = (*gt[:4], (n >= 3) and not (math.isfinite(float(r[1] - r[0])) and float(r[1] - r[0]) > 0.0), (n >= 3) and not (math.isfinite(float(r[-1] - r[-2])) and float(r[-1] - r[-2]) > 0.0))
    else: grid = _prepare_time_diff_grid(t_safe if t_safe is not None else t_raw, min_dt=min_dt)
    return _apply_time_diff_grid(arr, grid)

def _compute_segmented_derivative(t_arr, values, *, order=1, smooth_staircase=False, window_s=0.075, grid=None, max_gap_s=None):
    t, q = _as_f64_1d(t_arr), _as_f64(values)
    if int(order) <= 0: return q
    if (n := len(t)) < 3 or len(q) != n: return np.full_like(q, np.nan)
    is_1d = (q.ndim == 1)
    q2 = q[:, None] if is_1d else q
    if _fast_all_finite(q2) and _fast_all_finite(t):
        t_u, q2_u, inv_c = _coalesce_duplicate_time_samples(t, q2)
        use_u = inv_c is not None and len(t_u) >= 3
        g, qw = (_prepare_time_diff_grid(t_u) if use_u else (grid if grid is not None else _prepare_time_diff_grid(t))), (q2_u if use_u else q2)
        if smooth_staircase and _is_quantized_staircase(qw, g[0]): res = smooth_quantized_derivatives(g[0], qw, order=order, window_s=window_s, grid=g, max_gap_s=max_gap_s or 0.045)
        else:
            dt_all, _, eff_gap, _ = _resolve_dt_gap_win(g[0], window_s, max_gap_s or 0.045, min_dt=1e-9)
            if len(splits := (np.flatnonzero(dt_all > eff_gap) + 1).tolist()) > 0:
                res, edges = np.zeros_like(qw), (0, *splits, len(g[0]))
                for s0, s1 in zip(edges[:-1], edges[1:]):
                    if s1 - s0 >= 2: res[s0:s1] = _diff_order_grid(qw[s0:s1], _prepare_time_diff_grid(g[0][s0:s1], min_dt=1e-9), order)
            else: res = _diff_order_grid(qw, g, order)
        if use_u: res = res[inv_c]
        return res[:, 0] if is_1d else res
    result, vt = np.full(q2.shape, np.nan, dtype=np.float64), np.isfinite(t)
    vr = vt & np.all(np.isfinite(q2), axis=1)
    if (n_vr := int(np.count_nonzero(vr))) >= 3:
        _, _, eff_gap, eff_win = _resolve_dt_gap_win(t[vt] if np.count_nonzero(vt) > 1 else t[:0], window_s, max_gap_s, min_dt=1e-9)
        auto_s = _is_quantized_staircase(q2[vr], t[vr]) if (smooth_staircase and n_vr >= 7) else False
        for seg in _iter_valid_time_segments(t, vr, eff_gap):
            vals, ts = q2[seg], t[seg]
            result[seg] = _diff_segment_order(ts, vals, _prepare_time_diff_grid(ts), order, smooth_staircase and (auto_s or (len(seg) != n_vr and _is_quantized_staircase(vals, ts))), eff_win)
    return result[:, 0] if is_1d else result

def _compute_segmented_arc_length(p_arr, out=None):
    n, p = len(p := _as_f64(p_arr)), p
    s_arc = np.empty(n, dtype=np.float64) if (out is None or out.shape != (n,)) else out
    if n == 0: return s_arc
    if _fast_all_finite(p):
        s_arc[0] = 0.0
        if n > 1: np.cumsum(np.sqrt(np.einsum("ij,ij->i", dp := np.diff(p, axis=0), dp)), out=s_arc[1:])
        return s_arc
    s_arc.fill(np.nan)
    if len(vi := np.flatnonzero(np.all(np.isfinite(p), axis=1))) >= 1: s_arc[vi[0]] = 0.0
    if len(vi) > 1: s_arc[vi[1:]] = np.cumsum(np.sqrt(np.einsum("ij,ij->i", dp := np.diff(p[vi], axis=0), dp)))
    return s_arc

def _align_ty_len(t, y):
    if y.ndim == 0: y = y.reshape((1,))
    n = min(len(t), len(y))
    return (t[:n], y[:n]) if (len(t) != n or len(y) != n) else (t, y)

class _FastChunkMinMax:
    """PY31-A03: B=64 vectorized contiguous NumPy chunk min-max & RMS/Max tracker."""
    _B = 64
    __slots__ = ("_cols", "_cap_c", "_k0", "_nc", "_mn", "_mx", "_amin", "_amax", "_ssq", "_amx", "_fcnt", "_nan", "_seq0", "_seq1")

    def __init__(self, cols=6, max_samples=32768):
        self._cols, self._cap_c = int(cols), max(64, (int(max_samples) // self._B) + 16)
        self._k0, self._nc, self._seq0, self._seq1 = 0, 0, None, None
        c, cc = self._cols, self._cap_c
        self._mn, self._mx, self._ssq, self._amx = (np.empty((cc, c), dtype=np.float64) for _ in range(4))
        self._amin, self._amax, self._fcnt, self._nan = np.empty((cc, c), dtype=np.int8), np.empty((cc, c), dtype=np.int8), np.empty((cc, c), dtype=np.int32), np.zeros(cc, dtype=bool)

    def clear(self):
        self._k0, self._nc, self._seq0, self._seq1 = 0, 0, None, None

    def _fill_batch(self, s0, y_sl, m_ch):
        B, s1, blks = self._B, s0 + m_ch, y_sl.reshape(m_ch, self._B, self._cols)
        with np.errstate(invalid="ignore"):
            if _fast_all_finite(blks):
                self._nan[s0:s1], self._fcnt[s0:s1] = False, B
                self._amin[s0:s1], self._amax[s0:s1], self._mn[s0:s1], self._mx[s0:s1] = np.argmin(blks, axis=1), np.argmax(blks, axis=1), np.min(blks, axis=1), np.max(blks, axis=1)
                self._ssq[s0:s1], self._amx[s0:s1] = np.einsum("ijk,ijk->ik", blks, blks), np.maximum(np.abs(self._mn[s0:s1]), np.abs(self._mx[s0:s1]))
            else:
                z, b_mn, b_mx = np.where(fm := np.isfinite(blks), blks, 0.0), np.where(fm, blks, np.inf), np.where(fm, blks, -np.inf)
                self._nan[s0:s1], self._fcnt[s0:s1], self._ssq[s0:s1], self._amx[s0:s1] = ~np.all(fm, axis=(1, 2)), np.count_nonzero(fm, axis=1), np.einsum("ijk,ijk->ik", z, z), np.max(np.abs(z), axis=1)
                self._amin[s0:s1], self._amax[s0:s1], self._mn[s0:s1], self._mx[s0:s1] = np.argmin(b_mn, axis=1), np.argmax(b_mx, axis=1), np.min(b_mn, axis=1), np.max(b_mx, axis=1)

    def update(self, y2, seq0, seq1, *, dirty_tail_rows=0, dirty_head_rows=0):
        B, n = self._B, seq1 - seq0
        k_first, k_last = (seq0 + B - 1) // B, seq1 // B
        if self._seq0 is None or k_first < self._k0 or k_first > self._k0 + self._nc or k_last < self._k0 or dirty_tail_rows >= n or dirty_head_rows >= n: self._k0, self._nc = k_first, 0
        elif k_first > self._k0:
            drop, rem = k_first - self._k0, max(0, self._nc - (k_first - self._k0))
            if rem > 0:
                for arr in (self._mn, self._mx, self._amin, self._amax, self._ssq, self._amx, self._fcnt, self._nan): arr[:rem] = arr[drop:drop + rem]
            self._k0, self._nc = k_first, rem
        if (need_nc := max(0, k_last - self._k0)) > self._cap_c:
            self.__init__(self._cols, max_samples=(need_nc + 16) * B)
            self._k0, self._nc = k_first, 0
        start_k = max(self._k0, min(self._k0 + self._nc, (seq1 - dirty_tail_rows) // B)) if (dirty_tail_rows > 0 and self._nc > 0) else (self._k0 + self._nc)
        if dirty_head_rows > 0 and (m_head := min(start_k, k_last, (seq0 + dirty_head_rows + B - 1) // B) - self._k0) > 0:
            self._fill_batch(0, y2[(i_h := self._k0 * B - seq0):i_h + m_head * B], m_head)
        if (m_new := k_last - start_k) > 0: self._fill_batch(start_k - self._k0, y2[(i0 := start_k * B - seq0):i0 + m_new * B], m_new)
        self._nc, self._seq0, self._seq1 = need_nc, seq0, seq1

    def _partials(self, y2):
        B, n = self._B, len(y2)
        h_end = min(n, self._k0 * B - self._seq0) if self._nc > 0 else n
        return h_end, (max(h_end, (self._k0 + self._nc) * B - self._seq0) if self._nc > 0 else n)

    def rms_max(self, y2):
        h_end, t_start = self._partials(y2)
        ssq, fcnt, amx = (np.sum(self._ssq[:self._nc], axis=0), np.sum(self._fcnt[:self._nc], axis=0, dtype=np.int64), np.max(self._amx[:self._nc], axis=0)) if self._nc > 0 else (np.zeros(self._cols), np.zeros(self._cols, dtype=np.int64), np.zeros(self._cols))
        for sl in (y2[:h_end], y2[t_start:]):
            if len(sl) == 0: continue
            with np.errstate(invalid="ignore"):
                fm = None if _fast_all_finite(sl) else np.isfinite(sl)
                z = sl if fm is None else np.where(fm, sl, 0.0)
                ssq += np.einsum("ij,ij->j", z, z)
                fcnt += len(sl) if fm is None else np.count_nonzero(fm, axis=0)
                np.maximum(amx, np.max(np.abs(z), axis=0), out=amx)
        return np.where(fcnt > 0, np.sqrt(ssq / np.maximum(fcnt, 1)), 0.0), amx

    def decimate_cols(self, t, y2, active_cols, nb=72, *, want_envelope=False):
        n, B, nc = len(t), self._B, self._nc
        if n <= 2 * nb + 4: return _decim_passthrough_cols(t, y2, active_cols, want_envelope)
        h_end, t_start = self._partials(y2)
        if nc < nb or (nc > 0 and bool(np.any(self._nan[:nc]))) or not _fast_all_finite(t) or (h_end > 0 and not _fast_all_finite(y2[:h_end])) or (t_start < n and not _fast_all_finite(y2[t_start:])):
            return _decimate_per_col_direct(t, y2, active_cols, nb=nb, want_envelope=want_envelope)
        g, us = nc // nb, nb * (nc // nb)
        ch_base, row_off, x_lo, x_hi, t_tail_s = (self._k0 * B - self._seq0) + np.arange(us, dtype=np.intp) * B, np.arange(nb, dtype=np.intp) * g, float(t[0]), float(t[-1]), (self._k0 + us) * B - self._seq0
        t_env = t[ch_base[row_off + (g >> 1)] + (B >> 1)] if want_envelope else None
        out = {}
        for c in active_cols:
            mc, xc = self._mn[:us, c].reshape(nb, g), self._mx[:us, c].reshape(nb, g)
            bm, bx = row_off + np.argmin(mc, axis=1), row_off + np.argmax(xc, axis=1)
            out[c] = _pack_decim_col(t, y2[:, c], ch_base[bm] + self._amin[:us, c][bm], ch_base[bx] + self._amax[:us, c][bx], h_end, t_tail_s, n, x_lo, x_hi, (t_env, np.min(mc, axis=1), np.max(xc, axis=1)) if want_envelope else None)
        return out

def _decim_passthrough_cols(t, y2, active_cols, want_envelope):
    xl, xh = (float(np.min(tf)), float(np.max(tf))) if len(tf := (t if _fast_all_finite(t) else t[np.isfinite(t)])) else (math.inf, -math.inf)
    return {c: (t, (yc := y2[:, c]), (xl, xh, *((float(np.min(fin)), float(np.max(fin))) if len(fin := (yc if _fast_all_finite(yc) else yc[np.isfinite(yc)])) else (math.inf, -math.inf))), (t, np.minimum(0.0, np.nan_to_num(yc, nan=0.0)), np.maximum(0.0, np.nan_to_num(yc, nan=0.0))) if want_envelope else None) for c in active_cols}

def _pack_decim_col(t, yc_full, im, ix, h_end, t_tail_s, n, x_lo, x_hi, env):
    k_c = _pack_col_minmax_idx(im, ix, yc_full, h_end, t_tail_s, n)
    tc, yc = t[k_c], yc_full[k_c]
    return (tc, yc, (x_lo, x_hi, float(np.min(yc)), float(np.max(yc))), env)

def _pack_col_minmax_idx(im, ix, yc, h_end, t_tail_s, n):
    nb, idx = len(im), np.empty(2 * len(im) + 6, dtype=np.intp)
    idx[0], p = 0, 1
    if h_end > 2:
        a0, a1 = int(np.argmin(yc[:h_end])), int(np.argmax(yc[:h_end]))
        idx[p], idx[p + 1], p = (a0, a1, p + 2) if a0 <= a1 else (a1, a0, p + 2)
    idx[p:p + 2 * nb:2], idx[p + 1:p + 2 * nb:2], p = np.minimum(im, ix), np.maximum(im, ix), p + 2 * nb
    if t_tail_s < n - 1:
        a0, a1 = t_tail_s + int(np.argmin(yc[t_tail_s:])), t_tail_s + int(np.argmax(yc[t_tail_s:]))
        idx[p], idx[p + 1], p = (a0, a1, p + 2) if a0 <= a1 else (a1, a0, p + 2)
    idx[p] = n - 1
    return idx[:p + 1]

def _decimate_per_col_direct(t, y2, active_cols, nb=72, *, want_envelope=False):
    n = len(t)
    if not (_fast_all_finite(t) and _fast_all_finite(y2)):
        keep = _decimate_minmax_indices(t, y2, max(16, 2 * nb + 4))
        return _decim_passthrough_cols(t[keep], y2[keep], active_cols, want_envelope)
    bsz = max(2, n // nb)
    nb_e, x_lo, x_hi = max(1, n // bsz), float(t[0]), float(t[-1])
    us, boff = nb_e * bsz, np.arange(nb_e, dtype=np.intp) * bsz
    t_env = t[boff + (bsz >> 1)] if want_envelope else None
    return {c: _pack_decim_col(t, y2[:, c], boff + np.argmin(bl := y2[:us, c].reshape(nb_e, bsz), axis=1), boff + np.argmax(bl, axis=1), 0, us, n, x_lo, x_hi, (t_env, np.min(bl, axis=1), np.max(bl, axis=1)) if want_envelope else None) for c in active_cols}

def _decimate_minmax_indices(t, y2, target_pts, *, min_tail_pts=160, fixed_nb=None):
    n, target_pts, cols = len(t), max(4, int(target_pts)), y2.shape[1]
    with np.errstate(invalid="ignore"):
        all_f = _fast_all_finite(y2) and _fast_all_finite(t)
        fm = None if all_f else (np.isfinite(y2) & np.isfinite(t)[:, None])
        ymn, ymx = (y2, y2) if all_f else (np.where(fm, y2, np.inf), np.where(fm, y2, -np.inf))
        nf_u = np.unique(np.concatenate([p for p in (nf, nf[nf > 0] - 1, nf[nf < n - 1] + 1) if len(p) > 0])) if (not all_f and len(nf := np.flatnonzero(~np.all(fm, axis=1))) > 0) else np.empty(0, dtype=np.intp)
        tail_g = np.linspace(max(0, n - (ts_sp := min(max(16, int(round(0.12 * n))), max(target_pts // 4, int(round(0.10 * n)))))), n - 1, min(ts_sp, max(min_tail_pts, int(round(0.24 * target_pts)))), dtype=np.intp) if target_pts >= 256 else np.array([n - 1], dtype=np.intp)
        budget = max(4, target_pts - 2 - min(len(nf_u), target_pts // 3) - (len(tail_g) if len(tail_g) > 1 else 0))
        nb_req = max(2, min(n // 2, int(fixed_nb) if fixed_nb is not None else (budget // 2 if cols == 1 else max(budget // max(2, 2 * cols), budget // 3))))
        bsz = max(1, (n + nb_req - 1) // nb_req)
        nb = max(1, n // bsz)
        usable, boff = nb * bsz, (np.arange(nb, dtype=np.intp) * bsz)[:, None]
        parts = [np.array([0, n - 1], dtype=np.intp), (boff + np.argmin(ymn[:usable].reshape(nb, bsz, cols), axis=1)).ravel(), (boff + np.argmax(ymx[:usable].reshape(nb, bsz, cols), axis=1)).ravel(), tail_g]
        if usable < n: parts.append(np.arange(usable, n, dtype=np.intp))
        if len(nf_u) > 0: parts.append(nf_u)
        return _finalize_decimation_indices(np.unique(np.concatenate(parts)), [np.array([0, n - 1], dtype=np.intp), np.argmin(ymn, axis=0).ravel(), np.argmax(ymx, axis=0).ravel()], nf_u, tail_g, n, target_pts, max(2, target_pts // 3))

def _decimate_minmax_budget(t, y, target_pts):
    t, y = _align_ty_len(t, y)
    if (n := len(t)) <= (tp := max(4, int(target_pts))) or n <= 4: return t, y
    keep = _decimate_minmax_indices(t, (y2 := y[:, None] if y.ndim == 1 else y), tp)
    return t[keep], (y2[keep, 0] if y.ndim == 1 else y2[keep])

def plot_samples(times, values, max_points=1500, view=None):
    t, y, max_pts = *_align_ty_len(_as_f64_1d(times), _as_f64(values)), max(4, int(max_points))
    if view is not None:
        if (fi := np.flatnonzero(np.isfinite(t))).size == 0: return t[:0], y[:0]
        tf, vlo, vhi = t[fi], float(min(view[0], view[1])), float(max(view[0], view[1]))
        if float(tf[-1]) < vlo or float(tf[0]) > vhi: return t[:0], y[:0]
        i0, i1 = int(fi[max(0, int(np.searchsorted(tf, vlo, side="left")) - 1)]), int(fi[min(int(fi.size) - 1, int(np.searchsorted(tf, vhi, side="right")))]) + 1
        t, y = t[i0:i1], y[i0:i1]
    return (t, y) if len(t) <= max_pts else _decimate_minmax_budget(t, y, max_pts)

def decimate_min_max_pixels(times, values, pixel_width=800, target_pixels=None):
    t, y = _align_ty_len(_as_f64_1d(times), _as_f64(values))
    return (t, y) if len(t) <= (mx := 2 * max(1, int(target_pixels if target_pixels is not None else pixel_width))) else _decimate_minmax_budget(t, y, mx)

def decimate_minmax_envelope_batch(times, values, target_points=2000, *, max_points=None):
    t, y = _align_ty_len(_as_f64_1d(times), _as_f64(values))
    return (t, y) if (len(t) <= (tp := max(16, int(max_points if max_points is not None else target_points))) or len(t) <= 4) else _decimate_minmax_budget(t, y, tp)

_DOWNSAMPLE_CACHE, _DOWNSAMPLE_CACHE_MAX_ENTRIES, _DOWNSAMPLE_CACHE_MAX_LEN = {}, 4, 4096

def _lttb_build_blocks(t_arr, y_2d, m_mid, cols):
    blk_k, rem = divmod(len(t_arr) - 2, m_mid)
    split = rem * (blk_k + 1)
    blk_specs = [b for b in ((0, rem, 1, blk_k + 1, 1, 1 + split), (rem, m_mid, 1 + split, blk_k, 1 + split, len(t_arr) - 1)) if b[1] > b[0]]
    ct, cy, tb_list, yb_list = np.empty(m_mid, dtype=np.float64), np.empty(m_mid if cols == 1 else (m_mid, cols), dtype=np.float64), [], []
    with np.errstate(invalid="ignore", over="ignore"):
        for s0, s1, _off, stride, i0, i1 in blk_specs:
            cnt, inv = s1 - s0, 1.0 / stride
            tb_list.append(tb := t_arr[i0:i1].reshape(cnt, stride))
            yb_list.append(yb := (y_2d[i0:i1, 0].reshape(cnt, stride) if cols == 1 else y_2d[i0:i1, :].reshape(cnt, stride, cols)))
            ct[s0:s1], cy[s0:s1] = tb.sum(axis=1) * inv, yb.sum(axis=1) * inv
    return blk_specs, tb_list, yb_list, ct, cy

def _lttb_pick_fin_block(t_b, y_b, at_s, nt_s, ay_s, ny_s, cols):
    dtn = nt_s - at_s
    u = np.subtract(t_b, at_s[:, None]) * np.where(np.abs(dtn) > 1e-18, 1.0 / np.where(np.abs(dtn) > 1e-18, dtn, 1.0), 0.0)[:, None]
    if cols == 1: return np.argmax(np.abs(u * (ny_s - ay_s)[:, None] + ay_s[:, None] - y_b), axis=1)
    dy, asum = ny_s - ay_s, np.abs(u * (ny_s[:, 0:1] - ay_s[:, 0:1]) + ay_s[:, 0:1] - y_b[:, :, 0])
    tmp = np.empty_like(asum)
    for c in range(1, cols):
        np.multiply(u, dy[:, c:c + 1], out=tmp)
        tmp += ay_s[:, c:c + 1]
        tmp -= y_b[:, :, c]
        asum += np.abs(tmp, out=tmp)
    return np.argmax(asum, axis=1)

def _lttb_fin_select(t_f, y_f, n_bins_f, cols, precomp=None):
    if ((n_f := len(t_f)) - 2) < (m_mid := n_bins_f - 2): return np.linspace(0, n_f - 1, n_bins_f, dtype=np.intp)
    blk_specs, tb_list, yb_list, ct, cy = precomp if precomp is not None else _lttb_build_blocks(t_f, y_f, m_mid, cols)
    at, nt, ay, ny, sel = np.empty(m_mid), np.empty(m_mid), np.empty_like(cy), np.empty_like(cy), np.empty(n_bins_f, dtype=np.intp)
    at[0], at[1:], nt[:-1], nt[-1], sel[0], sel[-1] = t_f[0], ct[:-1], ct[1:], t_f[-1], 0, n_f - 1
    ay[0], ay[1:], ny[:-1], ny[-1] = (y_f[0, 0], cy[:-1], cy[1:], y_f[-1, 0]) if cols == 1 else (y_f[0], cy[:-1], cy[1:], y_f[-1])
    for (s0, s1, off, stride, _i0, _i1), tb, yb in zip(blk_specs, tb_list, yb_list):
        sel[1 + s0:1 + s1] = off + np.arange(s1 - s0, dtype=np.intp) * stride + _lttb_pick_fin_block(tb, yb, at[s0:s1], nt[s0:s1], ay[s0:s1], ny[s0:s1], cols)
    return sel

def lttb_downsampling(times, values, n_bins=1000, pixel_width=None):
    """Vectorized 2-block pure-NumPy LTTB (< 1 ms @ 50k pts, 100% tail coverage, B2-I11-F06)."""
    n_bins, t, y = max(3, int(pixel_width if pixel_width is not None else n_bins)), _as_f64_1d(times), _as_f64(values)
    if y.ndim not in (1, 2) or len(y) != (n := len(t)): raise ValueError(f"Kích thước times {t.shape} không khớp values {y.shape}")
    if n <= n_bins or n <= 2: return t, y
    use_cache, sig = n <= _DOWNSAMPLE_CACHE_MAX_LEN, None
    if use_cache:
        _fv = lambda v: float(v) if math.isfinite(float(v)) else None
        sig = (n, n_bins, y.shape, _fv(t[0]), _fv(t[n >> 1]), _fv(t[-1]), _fv(np.ravel(y[0])[0]) if y.size else None, _fv(np.ravel(y[-1])[-1]) if y.size else None)
        if (cached := _lru_get(_DOWNSAMPLE_CACHE, sig)) is not None and np.array_equal(cached[1], y, equal_nan=True) and np.array_equal(cached[0], t, equal_nan=True): return cached[2][0].copy(), cached[2][1].copy()
    is_1d, y_2d = (y.ndim == 1), (y[:, None] if y.ndim == 1 else y)
    cols, m_mid = y_2d.shape[1], n_bins - 2
    if cols == 0 or (n - 2) < m_mid: sel = np.linspace(0, n - 1, n_bins, dtype=np.intp)
    else:
        pre = _lttb_build_blocks(t, y_2d, m_mid, cols)
        if bool(np.isfinite(pre[3]).all() and np.isfinite(pre[4]).all() and math.isfinite(float(t[0])) and math.isfinite(float(t[-1])) and np.isfinite(y_2d[0]).all() and np.isfinite(y_2d[-1]).all()):
            sel = _lttb_fin_select(t, y_2d, n_bins, cols, pre)
        elif (n_fin := len(fin_idx := np.flatnonzero(fin_row := np.isfinite(t) & np.all(np.isfinite(y_2d), axis=1)))) == 0:
            sel = np.linspace(0, n - 1, n_bins, dtype=np.intp)
        else:
            gm = nf[np.r_[True, np.diff(nf) > 1]] if len(nf := np.flatnonzero(~fin_row)) else np.empty(0, dtype=np.intp)
            gm_cap = min(len(gm), max(1, n_bins // 6, n_bins - n_fin), max(0, n_bins - min(n_fin, 2)))
            if len(gm) > gm_cap: gm = gm[np.linspace(0, len(gm) - 1, gm_cap, dtype=np.intp)] if gm_cap > 0 else np.empty(0, dtype=np.intp)
            n_fb = n_bins - len(gm)
            sel = np.sort(np.concatenate([fin_idx if n_fin <= n_fb else (fin_idx[[0, n_fin - 1]] if n_fb == 2 else (fin_idx[:n_fb] if n_fb < 2 else fin_idx[_lttb_fin_select(t[fin_idx], y_2d[fin_idx], n_fb, cols)])), gm]))
    res = (t[sel], y[sel] if is_1d else y_2d[sel])
    if use_cache and sig is not None:
        ct_c, cy_c = res[0].copy(), res[1].copy()
        ct_c.setflags(write=False)
        cy_c.setflags(write=False)
        _lru_put(_DOWNSAMPLE_CACHE, sig, (t.copy(), y.copy(), (ct_c, cy_c)), _DOWNSAMPLE_CACHE_MAX_ENTRIES)
    return res

def decimate_peaks(times, values, max_points=1000):
    t, y = _align_ty_len(_as_f64_1d(times), _as_f64(values))
    if (n := len(t)) <= max_points: return t, y
    y2 = y[:, None] if y.ndim == 1 else y
    keep = _decimate_minmax_indices(t, y2, max(4, int(max_points)), min_tail_pts=0)
    return t[keep], (y2[keep, 0] if y.ndim == 1 else y2[keep])

_ALIGN_INC_CACHE = {}

def _interp_ts_block(t_s, ts, arr, eg, out):
    idx = np.clip(np.searchsorted(ts, t_s, side="right") - 1, 0, len(ts) - 2)
    dt_ts = ts[idx + 1] - ts[idx]
    np.subtract(arr[idx + 1], arr[idx], out=out)
    out *= np.clip((t_s - ts[idx]) / np.maximum(dt_ts, 1e-12), 0.0, 1.0)[:, None]
    out += arr[idx]
    if eg is not None:
        if np.any(gm := (dt_ts > eg) & (t_s > ts[idx] + 1e-9) & (t_s < ts[idx + 1] - 1e-9)): out[gm] = np.nan
        if float(t_s[-1]) > float(ts[-1]) + max(0.25, 4.0 * eg): out[t_s > float(ts[-1]) + eg] = np.nan

def align_series_to_time(times, values, src_times=None, cols=None, out=None):
    if values is None or times is None: return None
    t = times if (isinstance(times, np.ndarray) and times.dtype == np.float64 and times.ndim == 1) else _sanitize_monotonic_time(_as_f64_1d(times))
    if (n := len(t)) == 0: return None
    if cols is not None:
        try: arr = _as_f64_2d(values, cols)
        except (ValueError, TypeError): return None
    else: arr = a0[:, None] if (a0 := _as_f64(values)).ndim == 1 else a0
    if (m := len(arr)) == 0: return None
    if src_times is None and m == n: return arr
    if m < 2 or n < 2: return None
    m_orig, nan_spans, ts_v = m, [], (tc if (src_times is not None and len(tc := _as_f64_1d(src_times)) == m) else None)
    all_fin_in = _fast_all_finite(arr) and (ts_v is None or _fast_all_finite(ts_v))
    if not all_fin_in:
        vr = np.all(np.isfinite(arr), axis=1) & (np.isfinite(ts_v) if ts_v is not None else True)
        if np.count_nonzero(vr) < 2:
            if out is None or out.shape != (n, arr.shape[1]): return np.full((n, arr.shape[1]), np.nan, dtype=np.float64)
            out.fill(np.nan)
            return out
        inv_i, val_i = np.flatnonzero(~vr), np.flatnonzero(vr)
        if len(inv_i) > 0:
            coord_v = ts_v[val_i] if ts_v is not None else (val_i.astype(np.float64) / float(max(1, m_orig - 1)))
            for bi in inv_i:
                pv = int(np.searchsorted(val_i, bi))
                nan_spans.append((float(coord_v[pv - 1]) if pv > 0 else (float(ts_v[bi]) if ts_v is not None else 0.0), float(coord_v[pv]) if pv < len(val_i) else (float(ts_v[bi]) if ts_v is not None else 1.0), pv == 0, pv == len(val_i)))
        if ts_v is not None: src_times = ts_v[vr]
        arr, m = arr[vr], int(np.count_nonzero(vr))
    ckey = (arr.shape[1], id(out.base if out.base is not None else out), float(t[0]), float(ts_v[0]), tuple(arr[0].tolist())) if (out is not None and ts_v is not None and all_fin_in and n >= 16 and m >= 16) else None
    if ckey is not None and (ent := _lru_get(_ALIGN_INC_CACHE, ckey)) is not None:
        pn, pm, pt_m, pt_l, pts_m, pts_l, pa_m, pa_l, p_eg, p_buf = ent
        if n >= pn and m >= pm and float(t[pn >> 1]) == pt_m and float(t[pn - 1]) == pt_l and float(ts_v[pm >> 1]) == pts_m and float(ts_v[pm - 1]) == pts_l and tuple(arr[pm >> 1].tolist()) == pa_m and tuple(arr[pm - 1].tolist()) == pa_l:
            dt_tail = np.diff(ts_v[pm - 1:]) if m > pm else np.empty(0, dtype=np.float64)
            if (m == pm or (bool(np.all(dt_tail > 1e-9)) and bool(np.all(dt_tail <= (p_eg or 0.045))))) and (ir := pn if m == pm else min(pn, max(0, int(np.searchsorted(t, pts_l - 1e-9, side="left")) - 1))) >= pn - 64 and (n - ir) <= max(512, n >> 2):
                if len(p_buf) < n:
                    nbuf = np.empty((max(n + (n >> 2), 256), arr.shape[1]), dtype=np.float64)
                    nbuf[:ir], p_buf = p_buf[:ir], nbuf
                if ir < n: _interp_ts_block(t[ir:n], ts_v, arr, p_eg, p_buf[ir:n])
                _lru_put(_ALIGN_INC_CACHE, ckey, (n, m, float(t[n >> 1]), float(t[-1]), float(ts_v[m >> 1]), float(ts_v[-1]), tuple(arr[m >> 1].tolist()), tuple(arr[-1].tolist()), p_eg, p_buf), 8)
                if out is not None and out.shape == (n, arr.shape[1]):
                    np.copyto(out, p_buf[:n])
                    return out
                return p_buf[:n].copy()
    if out is None or out.shape != (n, arr.shape[1]): out = np.empty((n, arr.shape[1]), dtype=np.float64)
    def _mask_spans(coord):
        for lo_s, hi_s, at_s, at_e in nan_spans: out[(coord < hi_s - 1e-9) if at_s else ((coord > lo_s + 1e-9) if at_e else ((coord > lo_s + 1e-9) & (coord < hi_s - 1e-9)))] = np.nan
    if src_times is not None and len(ts_raw := _as_f64_1d(src_times)) == m:
        ts = _sanitize_monotonic_time(ts_raw)
        eg = max(0.045, 2.5 * float(np.median(pos))) if len(pos := (d0 := np.diff(ts))[d0 > 1e-9]) >= 2 else None
        _interp_ts_block(t, ts, arr, eg, out)
        if nan_spans: _mask_spans(t)
        elif ckey is not None and ts is ts_raw:
            (cbuf := np.empty((max(n + (n >> 2), 256), arr.shape[1]), dtype=np.float64))[:n] = out
            _lru_put(_ALIGN_INC_CACHE, ckey, (n, m, float(t[n >> 1]), float(t[-1]), float(ts_v[m >> 1]), float(ts_v[-1]), tuple(arr[m >> 1].tolist()), tuple(arr[-1].tolist()), eg, cbuf), 8)
        return out
    span = float(t[-1] - t[0])
    pos = np.clip((t - t[0]) * ((m - 1) / span), 0.0, float(m - 1)) if span > 1e-12 else np.linspace(0.0, float(m - 1), n)
    idx = np.minimum(pos.astype(np.intp), m - 2)
    np.subtract(arr[idx + 1], arr[idx], out=out)
    out *= (pos - idx)[:, None]
    out += arr[idx]
    if nan_spans: _mask_spans(((t - t[0]) / span) if span > 1e-12 else np.linspace(0.0, 1.0, n))
    return out

MIN_Y_SPAN_ANGLE_DEG, MIN_Y_SPAN_XYZ_MM, MIN_Y_SPAN_VELOCITY, MIN_Y_SPAN_ACCEL = 2.0, 4.0, 4.0, 20.0

def _configure_2d_axis_plain_no_offset(ax):
    if ax is None or hasattr(ax, "get_zlim"): return
    with suppress(Exception): ax.ticklabel_format(axis="both", style="plain", useOffset=False)
    for axis_obj in (getattr(ax, "xaxis", None), getattr(ax, "yaxis", None)):
        if axis_obj is not None:
            with suppress(Exception):
                fmt = axis_obj.get_major_formatter()
                if hasattr(fmt, "set_useOffset"): fmt.set_useOffset(False)
                if hasattr(fmt, "set_scientific"): fmt.set_scientific(False)

def _compute_visible_lines_yrange(ax):
    y_lo, y_hi = math.inf, -math.inf
    if ax is None: return y_lo, y_hi
    skip = {id(a) for a in (getattr(ax, "_hover_cursor_artists", ()) or ())} | {id(a) for a in (getattr(ax, "_pinned_cursor_artists", ()) or ())}
    for ln in getattr(ax, "lines", ()):
        if id(ln) in skip or not ln.get_visible(): continue
        yd = ln.get_ydata(orig=False)
        if yd is None or len(yd) == 0: continue
        arr = yd if (isinstance(yd, np.ndarray) and yd.dtype.kind in ("f", "i", "u")) else np.asarray(yd, dtype=np.float64)
        fin = arr if _fast_all_finite(arr) else arr[np.isfinite(arr)]
        if len(fin) > 0: y_lo, y_hi = min(y_lo, float(np.min(fin))), max(y_hi, float(np.max(fin)))
    return y_lo, y_hi

def _compute_padded_ylim_with_floor(y_lo, y_hi, min_span, pad_ratio=0.05):
    lo, hi = float(y_lo), float(y_hi)
    pad, eff = float(pad_ratio) * max(0.0, hi - lo), (float(min_span) if (min_span is not None and float(min_span) > 0.0) else 0.0)
    t0, t1, cy = lo - pad, hi + pad, 0.5 * (lo + hi)
    return (cy - 0.5 * eff, cy + 0.5 * eff) if (t1 - t0) < eff else ((cy - 1.0, cy + 1.0) if (t1 - t0) <= 1e-12 else (t0, t1))

def _autoscale_2d_y_with_floor(ax, min_span, pad_ratio=0.05):
    if ax is None: return False
    _configure_2d_axis_plain_no_offset(ax)
    ylo, yhi = _compute_visible_lines_yrange(ax)
    if ylo <= yhi and math.isfinite(ylo) and math.isfinite(yhi):
        ax.set_ylim(*_compute_padded_ylim_with_floor(ylo, yhi, min_span, pad_ratio=pad_ratio), auto=None)
        return True
    return False

def _resolve_effective_dpi(master, dpi=None):
    if dpi is not None:
        with suppress(Exception): return max(96.0, min(144.0, float(dpi)))
        return 100.0
    if master is not None:
        with suppress(Exception):
            if math.isfinite(fpix := float(master.winfo_fpixels("1i"))) and fpix > 0.0: return max(96.0, min(144.0, fpix))
    return 100.0

def _fig_font_scale(fig):
    with suppress(Exception): return max(0.58, min(1.0, float(fig.get_figwidth()) / 11.4, float(fig.get_figheight()) / 5.6))
    return 1.0

def _style_matlab_axes(ax, fs=None, *, title="", xlabel="", ylabel="", title_pad=5, grid_on=True, all_spines=False, minor_ticks=True, tick_color="#475569", tick_len=3.5):
    with suppress(Exception):
        ax.set_facecolor("#FFFFFF")
        if all_spines:
            ax.set_axisbelow(True)
            for sp in ax.spines.values(): sp.set(visible=True, color="#CBD5E1", linewidth=0.85)
        else:
            for sp_k in ("top", "right"): ax.spines[sp_k].set_visible(False)
            for sp_k in ("left", "bottom"): ax.spines[sp_k].set(visible=True, color="#CBD5E1", linewidth=0.9)
        if minor_ticks: ax.minorticks_on()
        if grid_on:
            ax.grid(True, which="major", color="#E2E8F0", linestyle="-", linewidth=0.75, alpha=0.85 if minor_ticks else 1.0)
            if minor_ticks: ax.grid(True, which="minor", color="#F1F5F9", linestyle="-", linewidth=0.5, alpha=0.75)
        else: ax.grid(False, which="both")
        ax.tick_params(axis="both", which="major", labelsize=max(9, int(round(9 * fs))) if fs is not None else 9, colors=tick_color, length=tick_len)
        if minor_ticks: ax.tick_params(axis="both", which="minor", length=0)
        if title: ax.set_title(title, fontsize=10, fontweight="bold", color="#0F172A", pad=title_pad)
        if xlabel: ax.set_xlabel(xlabel, fontsize=9, color="#334155")
        if ylabel: ax.set_ylabel(ylabel, fontsize=9, color="#334155")
        _configure_2d_axis_plain_no_offset(ax)

def _make_header_strip_legend(ax, *, ncol=3, fontsize=9, handles=None, labels=None):
    kw = dict(loc="lower right", bbox_to_anchor=(1.0, 1.01), ncol=ncol, fontsize=max(9, int(round(float(fontsize)))), borderaxespad=0.1, borderpad=0.22, handlelength=1.0, handletextpad=0.30, columnspacing=0.45, frameon=True, fancybox=True, facecolor="#FFFFFF", edgecolor="#CBD5E1", framealpha=0.92)
    return ax.legend(handles, labels, **kw) if (handles is not None and labels is not None) else ax.legend(**kw)

def _clamp_zoom_span_2d(lo, hi, anchor, scale, min_span=1e-6, max_span=1e6):
    sign, cur = (-1.0 if hi < lo else 1.0), max(abs(float(hi) - float(lo)), 0.0)
    if cur < 1e-15: cur = float(min_span)
    eff = max(float(min_span), min(float(max_span), cur * float(scale))) / cur
    n0, n1 = float(anchor) - (float(anchor) - float(lo)) * eff, float(anchor) + (float(hi) - float(anchor)) * eff
    if abs(n1 - n0) < float(min_span):
        mid, half = 0.5 * (n0 + n1), 0.5 * float(min_span) * sign
        return mid - half, mid + half
    return n0, n1

def _joints_to_tcp_xyz_safe(q_arr):
    try:
        if len(q_fk := _as_f64_2d(q_arr, 6)) < 2: return None
        out, fin = np.full((len(q_fk), 3), np.nan, dtype=np.float64), np.all(np.isfinite(q_fk), axis=1)
        if np.any(fin): out[fin] = fk_tcp_batch(np.radians(q_fk[fin]))
        return out
    except Exception: return None

class _BasePlot2D:
    """Lớp cơ sở dùng chung cho DoThiKhop và DoThiDescartes (zoom/pan/legend/sync_x/reset/blit/teardown)."""
    _LINE_VIS_FORCE_YLIM = _RESET_FORCE_YLIM = False

    @staticmethod
    def _style_ax_titles(ax, title, ylabel, xlabel=None, *, pad=5):
        ax.set_title(title, loc="left", pad=pad, fontsize=10, fontweight="bold", color="#1E293B")
        ax.set_ylabel(ylabel, fontsize=9, color="#334155")
        if xlabel is not None: ax.set_xlabel(xlabel, fontsize=9, color="#334155")

    def _init_fig_base(self, master, figsize, dpi, suptitle, suptitle_fs_base, subplots_kw):
        from matplotlib.figure import Figure
        eff_dpi = _resolve_effective_dpi(master, dpi=dpi)
        self.fig = Figure(figsize=((float(figsize[0]) * (100.0 / eff_dpi), float(figsize[1]) * (100.0 / eff_dpi)) if (master is not None and eff_dpi > 100.0) else figsize), dpi=eff_dpi)
        self.fig.patch.set_facecolor("#F8FAFC")
        fs = _fig_font_scale(self.fig)
        self.fig.subplots_adjust(**subplots_kw)
        self._suptitle_text = self.fig.suptitle(suptitle, fontsize=max(10, int(round(suptitle_fs_base))), fontweight="bold", color="#0F172A")
        self.motion_mode_info, self._mode_badge_text, self._force_reset_ylim_once, self.sync_x = None, "", False, True
        self._mode_badge_artist = self.fig.text(0.5, 0.925, "", ha="center", va="top", fontsize=9, color="#0f766e", fontweight="bold")
        self._empty_notice_artist = self.fig.text(0.5, 0.5, "", ha="center", va="center", fontsize=11, fontweight="bold", color="#64748B", visible=False)
        with suppress(Exception):
            _orig_sf = self.fig.savefig
            def _wrapped_sf(*args, **kwargs):
                saved = [(ha, bool(ha.get_visible())) for _, ax_h in self._iter_axes_items() for ha in getattr(ax_h, "_hover_cursor_artists", ()) if hasattr(ha, "set_visible")]
                saved_aa = [(ln, bool(ln.get_antialiased())) for _, ax_h in self._iter_axes_items() for ln in ax_h.lines if not ln.get_antialiased()]
                for ha, _ in saved: ha.set_visible(False)
                for ln, _ in saved_aa: ln.set_antialiased(True)
                try: return _orig_sf(*args, **kwargs)
                finally:
                    for ha, hv in saved: ha.set_visible(hv)
                    for ln, av in saved_aa: ln.set_antialiased(av)
            self.fig.savefig = _wrapped_sf
        return fs

    def _init_common_state(self):
        self.show_legend, self.t_end_limit = True, None
        self._stream_plot_frozen = self._user_view_locked = self._explicit_stream_freeze = False
        self._time_window = self._custom_time_window = self._t_cache = self.canvas = self.toolbar = self._fast_blit_canvas = None
        self.display_space = "rpy" if str(self.che_do).strip().lower() in ("rpy", "orientation", "huong") else "xyz"
        self.fast_caches, self._chrome_dirty, self._cb_cids, self._fast_blit_bg, self._fast_blit_cids = [], True, [], {}, []

    def _attach_tk_canvas(self, master, cb_pairs, init_caches_fn=None, *, draw_idle=False):
        if master is None: return
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        self.canvas = FigureCanvasTkAgg(self.fig, master=master)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=14, pady=2)
        if callable(init_caches_fn): init_caches_fn()
        for ev_n, fn in cb_pairs:
            with suppress(Exception): self._cb_cids.append(self.canvas.mpl_connect(ev_n, fn))
        if draw_idle: self.canvas.draw_idle()

    def _ensure_fast_caches_common(self, keys, get_artists_fn, *, connect_resize=False):
        if (canvas := self.canvas) is None: return False
        if self.fast_caches and len(self.fast_caches) == len(keys) and getattr(self.fast_caches[0], "canvas", None) in (None, canvas): return True
        prev_c = getattr(self, "_fast_blit_canvas", None)
        for fc in self.fast_caches:
            with suppress(Exception): fc.close()
        if prev_c is not None:
            for cid in list(getattr(self, "_fast_blit_cids", ()) or ()):
                with suppress(Exception): prev_c.mpl_disconnect(cid)
        self._fast_blit_cids, self.fast_caches, self._fast_blit_bg, self._fast_blit_canvas = [], [], {}, canvas
        if not all(hasattr(canvas, m) for m in ("copy_from_bbox", "restore_region", "blit")): return False
        try:
            from .views import FastBlitAxisCache
            self.fast_caches = [FastBlitAxisCache(self.axes[k], canvas, get_artists_fn(k)) for k in keys]
        except Exception: return False
        self._chrome_dirty = True
        if connect_resize:
            with suppress(Exception):
                if (cid := canvas.mpl_connect("resize_event", lambda *_a: self._mark_view_dirty())) is not None: self._fast_blit_cids.append(cid)
        return bool(self.fast_caches)

    def _update_empty_notice_text(self, is_empty, msg):
        if (notice := getattr(self, "_empty_notice_artist", None)) is not None:
            if is_empty: notice.set_text(msg)
            notice.set_visible(bool(is_empty))

    def _apply_visible_limits_loop(self, min_t, max_t, pad_x, min_y_fn, *, check_any_vis=False, fallback_autoscale=False, y_bounds=None):
        fyl, changed = bool(self._force_reset_ylim_once), False
        for k, ax in self._iter_axes_items():
            if not (self._is_sub_visible(k) and not self._is_axis_user_zoomed(k)): continue
            cxl = ax.get_xlim()
            lo_tol, hi_tol = (max(0.05 * max(max_t - min_t, 1.0), 0.25) if cxl[0] >= -1e-9 else 1e-6), (max(2.5 * pad_x, 0.25) if pad_x > 0.0 else 1e-6)
            if min_t < cxl[0] - 1e-9 or (min_t - cxl[0]) > lo_tol or max_t > cxl[1] + 1e-9 or cxl[1] > max_t + hi_tol:
                ax.set_xlim(min_t, max_t + pad_x)
                changed = True
            if not check_any_vis or any(self.single_line_visible[k].values()):
                min_y_span, yh = min_y_fn(k), (y_bounds.get(k) if y_bounds else None)
                ylo, yhi = yh if (yh is not None) else _compute_visible_lines_yrange(ax)
                if ylo <= yhi and math.isfinite(ylo) and math.isfinite(yhi):
                    t0, t1 = _compute_padded_ylim_with_floor(ylo, yhi, min_y_span, pad_ratio=(0.05 if fyl else 0.14))
                    cy0, cy1 = ax.get_ylim()
                    csp = cy1 - cy0
                    if fyl or csp <= 1e-9 or csp < min_y_span - 1e-6 or ylo < cy0 + 0.01 * csp or yhi > cy1 - 0.01 * csp or (t1 - t0) < 0.50 * csp:
                        _configure_2d_axis_plain_no_offset(ax)
                        ax.set_ylim(t0, t1)
                        changed = True
                elif fallback_autoscale:
                    prev_yl = ax.get_ylim()
                    _autoscale_2d_y_with_floor(ax, min_y_span)
                    changed = changed or not self._pair_matches(ax.get_ylim(), prev_yl)
            self._auto_limits[k] = (ax.get_xlim(), ax.get_ylim())
        self._force_reset_ylim_once = False
        return changed

    def _draw_idle(self):
        if self.canvas is not None: self.canvas.draw_idle()

    def _finish_set_data_draw(self, limits_changed, tb_busy, blit_fn, *, can_blit=True):
        if self.canvas is None: return
        ok = can_blit and self.fast_caches and not limits_changed and not tb_busy
        if ok and blit_fn(): return
        if not ok: self._mark_view_dirty()
        self.canvas.draw_idle()

    def get_line_visible(self, line_key): return bool(self.line_visible.get(self._resolve_line_key(line_key), False))
    def get_single_line_visible(self, sub_key, line_key): return bool(self.single_line_visible.get(sk, {}).get(self._resolve_line_key(line_key), False)) if (sk := self._normalize_sub_key(sub_key)) is not None else False
    def get_subplot_visible(self, key): return bool((self.table_visible if isinstance(self.axes, dict) else self.subplot_visible)[sk]) if (sk := self._normalize_sub_key(key)) is not None else False

    def _get_scratch(self, attr, shape):
        n_req, rest = shape[0], shape[1:]
        if (buf := getattr(self, attr, None)) is None or buf.shape[1:] != rest or buf.shape[0] < n_req:
            buf = np.empty((max(n_req + (n_req >> 2), 256), *rest), dtype=np.float64)
            setattr(self, attr, buf)
        return buf[:n_req]

    def _decode_step_enc_kwargs(self, q_stm, q_enc, kwargs):
        if any(kwargs.get(k) is not None for k in ("step_scales", "ppr", "k6_ppr")):
            self.step_scales = resolve_step_scales(kwargs.get("step_scales"), ppr=kwargs.get("ppr"), k6_ppr=kwargs.get("k6_ppr"))
        if kwargs.get("enc_scales") is not None: self.enc_scales = resolve_step_scales(kwargs.get("enc_scales"))
        cmd = kwargs.get("commanded_steps") if kwargs.get("commanded_steps") is not None else kwargs.get("stm_steps")
        if q_stm is None and cmd is not None: q_stm = steps_to_degrees_batch(cmd, step_scales=getattr(self, "step_scales", None))
        enc = kwargs.get("encoder_counts") if kwargs.get("encoder_counts") is not None else kwargs.get("enc_counts")
        if q_enc is None and enc is not None: q_enc = steps_to_degrees_batch(enc, step_scales=(getattr(self, "enc_scales", None) or _STD_ENC_COUNTS_PER_DEG))
        return q_stm, q_enc

    def _resolve_eff_t_end(self, t_end):
        if t_end is not None and math.isfinite(float(t_end)) and float(t_end) > 0.0:
            self.t_end_limit, self._stream_plot_frozen = float(t_end), True
            return float(t_end)
        return getattr(self, "t_end_limit", None)

    def _set_empty_xlim(self, eff_t_end):
        if eff_t_end is not None and math.isfinite(float(eff_t_end)) and float(eff_t_end) > 0.0:
            hi = max(float(eff_t_end), 1e-3)
            for k, ax in self._iter_axes_items():
                ax.set_xlim(0.0, hi)
                self._auto_limits[k] = (ax.get_xlim(), ax.get_ylim())

    @staticmethod
    def _blit_draw_fc_ax(canvas, fc, *, restore_bg=True):
        if restore_bg:
            if fc.bg_cache is None: raise RuntimeError("Missing fast blit bg")
            canvas.restore_region(fc.bg_cache)
        ax_f = fc.ax
        for a in (*fc.dynamic_artists, *(getattr(ax_f, "_pinned_cursor_artists", ()) or ()), *(getattr(ax_f, "_hover_cursor_artists", ()) or ())):
            if a.get_visible(): ax_f.draw_artist(a)

    def _render_fast_blit_common(self, vis_fcs, *, bg_map=None, require_non_none_sig=False, on_error=None):
        if (canvas := self.canvas) is None or not vis_fcs or not hasattr(canvas, "blit"): return False
        _mk_fsig = lambda b: (round(float(b.width), 1), round(float(b.height), 1), tuple((fc.ax.get_xlim(), fc.ax.get_ylim()) for _, fc in vis_fcs))
        any_dirty = bool(getattr(self, "_chrome_dirty", False)) or (_mk_fsig(self.fig.bbox) != getattr(self, "_fast_blit_fsig", None)) or any(fc.is_dirty or fc.bg_cache is None for _, fc in vis_fcs)
        if any_dirty:
            for key, fc in vis_fcs:
                if not getattr(fc, "_supports_blit", False): return False
                if ((sig := fc._get_view_sig()) is None and require_non_none_sig) or sig != fc.last_view_sig:
                    fc.last_view_sig, fc.is_dirty = sig, True
                    if bg_map is not None: bg_map.pop(key, None)
        try:
            if any_dirty:
                saved_vis, seen = [], set()
                try:
                    for _, fc in vis_fcs:
                        for a in (*fc.dynamic_artists, *(getattr(fc.ax, "_pinned_cursor_artists", ()) or ()), *(getattr(fc.ax, "_hover_cursor_artists", ()) or ())):
                            if id(a) not in seen and hasattr(a, "set_visible"):
                                seen.add(id(a))
                                saved_vis.append((a, bool(a.get_visible())))
                                a.set_visible(False)
                    canvas.draw()
                    self._chrome_dirty = False
                    for key, fc in vis_fcs:
                        if getattr(bbox := fc.ax.bbox, "width", 0.0) <= 0.0 or getattr(bbox, "height", 0.0) <= 0.0: raise RuntimeError("Invalid axis bbox")
                        fc.bg_cache, fc.is_dirty, fc.last_view_sig = canvas.copy_from_bbox(bbox), False, fc._get_view_sig()
                        if bg_map is not None: bg_map[key] = fc.bg_cache
                    from matplotlib.transforms import Bbox
                    self._blit_union_bbox, self._fast_blit_fsig, self._fast_blit_fig_bg = Bbox.union([fc.ax.bbox for _, fc in vis_fcs]), _mk_fsig(fb2 := self.fig.bbox), canvas.copy_from_bbox(fb2)
                finally:
                    for a, v in saved_vis:
                        with suppress(Exception): a.set_visible(v)
            has_hover = any(a.get_visible() for _, fc in vis_fcs for a in (getattr(fc.ax, "_hover_cursor_artists", ()) or ()))
            use_fig = (has_hover or bool(getattr(self, "_had_hover_blit", False))) and getattr(self, "_fast_blit_fig_bg", None) is not None
            if use_fig: canvas.restore_region(self._fast_blit_fig_bg)
            for _, fc in vis_fcs: self._blit_draw_fc_ax(canvas, fc, restore_bg=not use_fig)
            self._had_hover_blit = has_hover
            canvas.blit(self.fig.bbox if (use_fig or has_hover or (ub := getattr(self, "_blit_union_bbox", None)) is None) else ub)
            _cancel_canvas_idle_draw(canvas)
            return True
        except Exception:
            on_error() if callable(on_error) else self._mark_view_dirty()
            return False

    def _render_hover_blit(self, active_ax=None):
        if (canvas := self.canvas) is None or not self.fast_caches or not hasattr(canvas, "blit"): return False
        if bool(getattr(self, "_chrome_dirty", False)) or any(fc.is_dirty or fc.bg_cache is None for fc in self.fast_caches if fc.ax.get_visible()):
            return self._render_fast_blit_3axes() if isinstance(self.axes, dict) else self._render_fast_blit_6axes()
        if not (targets := [fc for fc in self.fast_caches if fc.ax.get_visible() and (fc.ax is active_ax or fc.ax is getattr(self, "_last_hover_ax", None))]): return True
        try:
            for fc in targets:
                self._blit_draw_fc_ax(canvas, fc, restore_bg=True)
                canvas.blit(fc.ax.bbox)
            self._last_hover_ax = active_ax
            _cancel_canvas_idle_draw(canvas)
            return True
        except Exception:
            self._mark_view_dirty()
            return False

    def _mm_decim_cached(self, mk, t_plot, arr, cols, nb_ad, dr=None, order=0):
        n, t0_f = len(t_plot), float(t_plot[0])
        if (mm := self._mm_cache.get(mk)) is None or mm._cols != arr.shape[1]: mm = self._mm_cache[mk] = _FastChunkMinMax(arr.shape[1])
        if (pm := self._mm_meta.get(mk)) is None or pm[0] != t0_f or n < pm[1]: mm.clear()
        dt_r, dh_r = dr.consume_dirty(order) if (dr is not None and order > 0) else (0, 0)
        mm.update(arr, 0, n, dirty_tail_rows=dt_r, dirty_head_rows=dh_r)
        self._mm_meta[mk] = (t0_f, n)
        return mm.decimate_cols(t_plot, arr, cols, nb=nb_ad)

    def _promote_fc_lines(self, pairs_iter):
        dirty = False
        for fc, lns in pairs_iter:
            if (add := [ln for ln in lns if ln not in fc.dynamic_artists]):
                fc.dynamic_artists[:0] = add
                dirty = True
        if dirty: self._mark_view_dirty()
        return dirty

    def _iter_axes_items(self): return self.axes.items() if isinstance(getattr(self, "axes", ()), dict) else enumerate(getattr(self, "axes", ()))
    def _is_sub_visible(self, key): return bool(self.table_visible.get(key, True)) if isinstance(getattr(self, "axes", None), dict) else bool(self.subplot_visible[key])

    def _mark_view_dirty(self, *_args):
        self._chrome_dirty, self._fast_blit_fig_bg, self._had_hover_blit = True, None, False
        if isinstance(getattr(self, "_fast_blit_bg", None), dict): self._fast_blit_bg.clear()
        for fc in getattr(self, "fast_caches", ()):
            if hasattr(fc, "mark_dirty"): fc.mark_dirty()

    _invalidate_fast_blit = _mark_view_dirty
    @staticmethod
    def _pair_matches(a, b): return abs(float(a[0]) - float(b[0])) <= 1e-9 and abs(float(a[1]) - float(b[1])) <= 1e-9

    def _is_axis_user_zoomed(self, key):
        if not (am := getattr(self, "_auto_limits", None)) or key not in am: return False
        ax, (sx, sy) = self.axes[key], am[key]
        return not (self._pair_matches(ax.get_xlim(), sx) and self._pair_matches(ax.get_ylim(), sy))

    def _on_mouse_release_2d(self, event):
        if self.toolbar is not None and getattr(self.toolbar, "mode", ""):
            self._user_view_locked = True
            if callable(getattr(self, "_propagate_combined_limits_from", None)): self._propagate_combined_limits_from(getattr(event, "inaxes", None))
            self._mark_view_dirty()

    def _on_scroll_2d(self, event):
        if (ax := getattr(event, "inaxes", None)) not in (all_axes := [a for _, a in self._iter_axes_items()]): return
        step = getattr(event, "step", 0) or (1 if getattr(event, "button", "") == "up" else -1)
        scale, key = (0.85 if step > 0 else (1.0 / 0.85)), str(getattr(event, "key", "") or "").lower()
        (x0, x1), (y0, y1) = ax.get_xlim(), ax.get_ylim()
        cx, cy = (event.xdata if getattr(event, "xdata", None) is not None else 0.5 * (x0 + x1)), (event.ydata if getattr(event, "ydata", None) is not None else 0.5 * (y0 + y1))
        zx, zy = "shift" not in key, ("control" not in key) and ("ctrl" not in key)
        nxl, nyl = (_clamp_zoom_span_2d(x0, x1, cx, scale, 1e-6, 1e6) if zx else (x0, x1)), (_clamp_zoom_span_2d(y0, y1, cy, scale, 1e-6, 1e7) if zy else (y0, y1))
        if bool(getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined"):
            self._syncing_combined_limits = True
            try:
                for a_i in all_axes:
                    if zx: a_i.set_xlim(*nxl)
                    if zy: a_i.set_ylim(*nyl)
            finally: self._syncing_combined_limits = False
        else:
            if zx:
                for a_i in (all_axes if bool(getattr(self, "sync_x", True)) else (ax,)): a_i.set_xlim(*nxl)
            if zy: ax.set_ylim(*nyl)
        self._user_view_locked = True
        self._mark_view_dirty()
        self._draw_idle()

    def set_legend_visible(self, visible=True):
        self.show_legend = vis = bool(visible)
        leg_kw = getattr(self, "_LEGEND_FALLBACK_KW", {"fontsize": 9, "loc": "upper right", "framealpha": 0.88})
        for _, ax in self._iter_axes_items():
            if (leg := ax.get_legend() or (ax.legend(**leg_kw) if vis else None)) is not None: leg.set_visible(vis)
        self._mark_view_dirty()
        self._draw_idle()
        return vis

    def _transform_vis_axes(self, pairs_fn):
        for k, ax in self._iter_axes_items():
            if self._is_sub_visible(k): pairs_fn(ax)
        self._user_view_locked = True
        self._mark_view_dirty()
        self._draw_idle()

    zoom_2d = lambda self, sx=0.85, sy=0.85: self._transform_vis_axes(lambda ax: [s(*_clamp_zoom_span_2d((lh := g())[0], lh[1], 0.5 * (lh[0] + lh[1]), float(sc), 1e-6, hi)) for sc, g, s, hi in ((sx, ax.get_xlim, ax.set_xlim, 1e6), (sy, ax.get_ylim, ax.set_ylim, 1e7)) if sc != 1.0])
    pan_2d = lambda self, dx_frac=0.0, dy_frac=0.0: self._transform_vis_axes(lambda ax: [s((lh := g())[0] + (lh[1] - lh[0]) * float(fr), lh[1] + (lh[1] - lh[0]) * float(fr)) for fr, g, s in ((dx_frac, ax.get_xlim, ax.set_xlim), (dy_frac, ax.get_ylim, ax.set_ylim)) if fr])
    flip_view = lambda self: self._transform_vis_axes(lambda ax: ax.set_ylim(*ax.get_ylim()[::-1]))

    def close(self):
        self._reset_sub_state(closing=True)
        self._last_data = self._t_cache = self._time_window = None
        for a in self._CLOSE_BUF_ATTRS:
            if hasattr(self, a): setattr(self, a, None)
        for fc in getattr(self, "fast_caches", ()):
            with suppress(Exception): fc.close()
        if self.canvas is not None:
            for cid in list(getattr(self, "_fast_blit_cids", ()) or ()):
                with suppress(Exception): self.canvas.mpl_disconnect(cid)
        self.fast_caches, self._fast_blit_cids, self._fast_blit_bg, self._fast_blit_canvas = [], [], {}, None
        _teardown_mpl_tk_widgets(self.canvas, self.toolbar, getattr(self, "_cb_cids", None))
        self.toolbar = self.canvas = None
        for _, ax in self._iter_axes_items():
            with suppress(Exception):
                ax.callbacks.callbacks.clear()
                ax.cla()
        _close_mpl_figure(getattr(self, "fig", None))
        gc.collect(0)

    def clear(self):
        self._clear_all_lines()
        reset_as = getattr(self, "_CLEAR_RESET_AUTOSCALE", False)
        for _, ax in self._iter_axes_items():
            if reset_as: ax.set(autoscalex_on=True, autoscaley_on=True)
            ax.relim()
            ax.autoscale_view()
            _configure_2d_axis_plain_no_offset(ax)
        self._last_data = self._t_cache = self._time_window = self._custom_time_window = None
        self._user_view_locked = self._stream_plot_frozen = self._explicit_stream_freeze = False
        self._auto_limits = {k: (ax.get_xlim(), ax.get_ylim()) for k, ax in self._iter_axes_items()}
        self._reset_sub_state(closing=False)
        self._mark_view_dirty()
        self._draw_idle()

    def set_subplot_visibility(self, key, visible):
        if (sk := self._normalize_sub_key(key)) is None: return
        vis, (reflow_fn, comb_cb) = bool(visible), self._subplot_vis_callbacks()
        (self.table_visible if isinstance(self.axes, dict) else self.subplot_visible)[sk] = vis
        self.axes[sk].set_visible(vis)
        reflow_fn()
        if vis and self._last_data is not None: self.set_time_window(*self._time_window) if self._time_window is not None else self._redraw_last_data()
        else:
            if callable(comb_cb): comb_cb()
            self._draw_idle()

    def set_time_window(self, t_min, t_max):
        eff_end = self._get_eff_t_end()
        t0, t1, has_end = float(t_min), float(t_max), (eff_end is not None and math.isfinite(float(eff_end)) and float(eff_end) > 0.0)
        if not (math.isfinite(t0) and math.isfinite(t1)):
            t_full = self._t_cache[1] if (self._t_cache is not None and len(self._t_cache) > 1) else None
            d_lo = float(t_full[0]) if (t_full is not None and len(t_full) > 0 and math.isfinite(float(t_full[0]))) else 0.0
            d_hi = float(t_full[-1]) if (t_full is not None and len(t_full) > 0 and math.isfinite(float(t_full[-1]))) else max(d_lo + 0.1, float(eff_end) if has_end else 1.0)
            t0, t1 = (t0 if math.isfinite(t0) else (d_lo if (math.isnan(t0) or t0 < 0.0) else d_hi)), (t1 if math.isfinite(t1) else (d_hi if (math.isnan(t1) or t1 > 0.0) else d_lo))
        lo, hi = (t0, t1) if t0 <= t1 else (t1, t0)
        self._time_window, self._custom_time_window, self._user_view_locked = (lo, hi), (lo, hi), True
        eff_hi = min(hi, float(eff_end)) if has_end else hi
        if self._last_data is not None: self._render_time_window_data(lo, eff_hi, eff_end)
        fkw, x_lo, x_hi = self._time_window_finish_kw(), *((lo, eff_hi) if (math.isfinite(lo) and math.isfinite(eff_hi) and eff_hi > lo) else ((lo, lo + 0.1) if math.isfinite(lo) else (0.0, 1.0)))
        for k, ax in self._iter_axes_items():
            ax.set_xlim(x_lo, x_hi)
            if self._is_sub_visible(k) and any(self.single_line_visible[k].values()):
                ax._autoscaley_on = True
                _autoscale_2d_y_with_floor(ax, self._axis_min_y_span(k))
                if fkw.get("update_auto_limits"): self._auto_limits[k] = (ax.get_xlim(), ax.get_ylim())
        if callable(pcb := fkw.get("post_cb")): pcb()
        if fkw.get("mark_dirty"): self._mark_view_dirty()
        self._draw_idle()

    def export_csv(self, filepath):
        if self._last_data is None or (pack := self._build_csv_export()) is None: return False
        import csv
        try:
            with open(filepath, "w", newline="", encoding="utf-8") as f:
                (w := csv.writer(f)).writerow(pack[0])
                w.writerows(pack[1])
            return True
        except (OSError, ValueError): return False

    def _autoscale_visible_axes(self, keys, min_y_fn, *, reset_y=True):
        for sk in keys:
            if self._is_sub_visible(sk) and any(self.single_line_visible[sk].values()):
                ax = self.axes[sk]
                if reset_y: ax.set_autoscaley_on(True)
                _autoscale_2d_y_with_floor(ax, min_y_fn(sk))
                self._auto_limits[sk] = (ax.get_xlim(), ax.get_ylim())

    def _style_reflow_axis_chrome(self, ax, fs, is_bot, ncol):
        _style_matlab_axes(ax, fs=fs)
        ax.set_xlabel("Thời gian (s)" if is_bot else "", fontsize=9, color="#334155")
        ax.tick_params(axis="x", which="major", labelbottom=is_bot, labelsize=9)
        ax.tick_params(axis="y", which="major", labelsize=9)
        lv = bool(ax.get_legend().get_visible()) if ax.get_legend() is not None else bool(self.show_legend)
        if (ln := _make_header_strip_legend(ax, ncol=ncol, fontsize=9)) is not None: ln.set_visible(lv)

    def _finish_vis_change(self, target_keys, need_redraw):
        self._mark_view_dirty()
        if self._LINE_VIS_FORCE_YLIM and not getattr(self, "_user_view_locked", False): self._force_reset_ylim_once = True
        if need_redraw and self._last_data is not None: return self.set_time_window(*self._time_window) if self._time_window is not None else self._redraw_last_data()
        if not getattr(self, "_user_view_locked", False): self._autoscale_visible_axes(target_keys, self._axis_min_y_span)
        self._draw_idle()

    def set_line_visibility(self, line_key, vis):
        if (key := self._resolve_line_key(line_key)) not in self.line_visible: return
        self.line_visible[key] = vis = bool(vis)
        keys = []
        for sk, _ in self._iter_axes_items():
            self.single_line_visible[sk][key] = vis
            self.lines[sk][key].set_visible(vis)
            self._sync_aux_line_vis(sk, key, vis)
            keys.append(sk)
        self._finish_vis_change(keys, vis)

    def set_single_line_visibility(self, sub_key, line_key, vis):
        if (sk := self._normalize_sub_key(sub_key)) is None or sk not in self.single_line_visible or (key := self._resolve_line_key(line_key)) not in self.single_line_visible[sk]: return
        self.single_line_visible[sk][key] = vis = bool(vis)
        self.line_visible[key] = any(self.single_line_visible[k][key] for k, _ in self._iter_axes_items())
        self.lines[sk][key].set_visible(vis)
        self._sync_aux_line_vis(sk, key, vis)
        self._finish_vis_change((sk,), vis and len(self.lines[sk][key].get_xdata()) == 0)

    @staticmethod
    def _resolve_alias(val, alias_map): return alias_map.get(str(val).lower(), val)

    def _clip_stream_inputs(self, t_raw, eff_t_end, aligned_pairs, extra_pairs, cols):
        t_raw, out_a, froze = _clip_t_and_aligned(t_raw, eff_t_end, aligned_pairs)
        out_e = list(extra_pairs)
        if eff_t_end is not None and eff_t_end > 0.0:
            out_e = [_clip_pair_t_end(st, yv, eff_t_end, cols) for st, yv in extra_pairs]
            if froze or (len(t_raw) >= 2 and float(t_raw[-1]) >= eff_t_end - 1e-6): self._stream_plot_frozen = True
        return t_raw, out_a, out_e

    def _prep_monotonic_t_cached(self, t_raw, times):
        n_orig = len(t_raw)
        if self._t_cache is not None and len(self._t_cache) >= 4 and len(prev_t := self._t_cache[3]) >= 2 and n_orig >= (np_p := len(prev_t)):
            if float(t_raw[0]) == float(prev_t[0]) and float(t_raw[np_p - 1]) == float(prev_t[-1]) and float(t_raw[np_p >> 1]) == float(prev_t[np_p >> 1]):
                if n_orig == np_p or (bool(np.all(np.diff(t_raw[np_p - 1:]) > 1e-9)) and _fast_all_finite(t_raw[np_p:])):
                    self._t_cache = (_t_sig_basic(t_raw), t_raw, times, t_raw)
                    return t_raw, t_raw, None, n_orig
        if (km := _strict_monotonic_mask(t_raw)) is not None: t_raw = t_raw[km]
        t_sig = _t_sig_basic(t_raw)
        t = self._t_cache[1] if (self._t_cache is not None and self._t_cache[0] == t_sig and (self._t_cache[2] is times or np.array_equal(self._t_cache[3], t_raw))) else _sanitize_monotonic_time(t_raw)
        self._t_cache = (t_sig, t, times, t_raw)
        return t_raw, t, km, n_orig

    def reset_time_window(self):
        self._time_window = self._custom_time_window = None
        self._user_view_locked = self._stream_plot_frozen = self._explicit_stream_freeze = False
        if self._RESET_FORCE_YLIM:
            self._force_reset_ylim_once = True
            self._mark_view_dirty()
        self._auto_limits = {k: (ax.get_xlim(), ax.get_ylim()) for k, ax in self._iter_axes_items()}
        if self._last_data is not None: self._redraw_last_data()
        eff_lim = self._get_eff_t_end()
        t_full = self._t_cache[1] if (self._last_data is not None and self._t_cache is not None and len(self._t_cache) > 1) else None
        if t_full is not None and len(t_full) >= 2: xl_pair = ((lp := _compute_time_xlim(t_full[0], t_full[-1], eff_lim))[0], lp[1] + lp[2])
        elif self._last_data is not None: xl_pair = self._set_empty_xlim(eff_lim)
        else: xl_pair = (0.0, max(float(eff_lim), 1e-3)) if (eff_lim is not None and math.isfinite(float(eff_lim)) and float(eff_lim) > 0.0) else "auto"
        if xl_pair is not None:
            for k, ax in self._iter_axes_items():
                ax.set_autoscalex_on(True) if xl_pair == "auto" else ax.set_xlim(*xl_pair)
                if self._last_data is None or self._is_sub_visible(k):
                    ax.set_autoscaley_on(True)
                    _autoscale_2d_y_with_floor(ax, self._axis_min_y_span(k))
                self._auto_limits[k] = (ax.get_xlim(), ax.get_ylim())
            self._post_reset_sync()
        if isinstance(c_api := getattr(self, "_cursor_api", None), dict) and c_api.get("pinned_records") and callable(c_api.get("rebuild_pins")): c_api["rebuild_pins"]()
        self._mark_view_dirty()
        self._draw_idle()

    set_subplot_visible, set_line_visible, set_single_line_visible, reset_view = set_subplot_visibility, set_line_visibility, set_single_line_visibility, reset_time_window
    set_motion_mode_info = lambda self, mode_info=None: _apply_figure_mode_badge(self, mode_info)
    zoom_in, zoom_out = (lambda self: self.zoom_2d(0.85, 0.85)), (lambda self: self.zoom_2d(1.0 / 0.85, 1.0 / 0.85))
    pan_left, pan_right = (lambda self: self.pan_2d(dx_frac=-0.15)), (lambda self: self.pan_2d(dx_frac=0.15))
    pan_up, pan_down = (lambda self: self.pan_2d(dy_frac=0.15)), (lambda self: self.pan_2d(dy_frac=-0.15))
    get_legend_visible = lambda self: bool(getattr(self, "show_legend", True))
    toggle_legend = lambda self: self.set_legend_visible(not self.get_legend_visible())
    _get_eff_t_end = lambda self: getattr(self, "t_end_limit", None)
    _post_reset_sync = lambda self: None

class DoThiKhop(_BasePlot2D):
    _LEGEND_FALLBACK_KW = {"fontsize": 9, "loc": "upper right", "framealpha": 0.88}
    _CLEAR_RESET_AUTOSCALE = True
    _CLOSE_BUF_ATTRS = ("_q_align_buf", "_align_buf_calc", "_align_buf_stm", "_align_buf_enc", "_dq_buf", "_ddq_buf", "_work_buf1", "_work_buf2", "_grad_scratch")
    _COMBINED_JOINT_COLORS = ("#2563EB", "#DC2626", "#059669", "#D97706", "#7C3AED", "#0891B2")
    _DEFAULT_SOURCE_COLORS = {"calc": "#2563EB", "stm": "#059669", "enc": "#EA580C"}
    _DEFAULT_SOURCE_LABELS = {"calc": "Lý thuyết", "stm": "STM32", "enc": "Encoder"}
    _LINE_KEY_MAP = {"calc": "calc", "ly_thuyet": "calc", "theory": "calc", "tinh_toan": "calc", "stm": "stm", "xung_stm32": "stm", "stm32": "stm", "pulse": "stm", "enc": "enc", "encoder": "enc"}
    _REFLOW_LAYOUTS = {1: (((slice(None), slice(None)),), {0}, {0}), 2: (((slice(None), slice(0, 3)), (slice(None), slice(3, 6))), {0, 1}, {0}), 3: (((slice(None), slice(0, 2)), (slice(None), slice(2, 4)), (slice(None), slice(4, 6))), {0, 1, 2}, {0}), 4: (((0, slice(0, 3)), (0, slice(3, 6)), (1, slice(0, 3)), (1, slice(3, 6))), {2, 3}, {0, 2}), 5: (((0, slice(0, 2)), (0, slice(2, 4)), (0, slice(4, 6)), (1, slice(0, 3)), (1, slice(3, 6))), {3, 4}, {0, 3}), 6: (((0, slice(0, 2)), (0, slice(2, 4)), (0, slice(4, 6)), (1, slice(0, 2)), (1, slice(2, 4)), (1, slice(4, 6))), {3, 4, 5}, {0, 3})}

    def __init__(self, che_do="vi_tri", master=None, figsize=(12, 8), dpi=None):
        self.che_do, self.master, self._last_data, self._last_time_axes = che_do, master, None, (None, None)
        y_lbl = _MODE_TITLES.get(che_do, "Góc khớp (độ)")
        fs_k = self._init_fig_base(master, figsize, dpi, _FIG_SUPTITLES.get(che_do, f"ĐỒ THỊ KHÔNG GIAN KHỚP · {y_lbl.upper()}"), 11, dict(left=0.095, right=0.985, top=0.84, bottom=0.135, hspace=0.52, wspace=0.28))
        self.axes, self.lines, self.raw_lines = [], {}, []
        for i in range(6):
            ax = self.fig.add_subplot(2, 3, i + 1)
            self._style_ax_titles(ax, f"K{i + 1} (θ{i + 1})", y_lbl if (i % 3 == 0) else "", "Thời gian (s)")
            _style_matlab_axes(ax, fs=fs_k)
            self.lines[i] = {k: ax.plot([], [], color=c, lw=lw, ls=ls, antialiased=(k == "calc"), solid_joinstyle="bevel", dash_capstyle="butt", dash_joinstyle="bevel", label=lb, **({"dashes": ds} if ds else {}))[0] for k, c, lw, ls, ds, lb in (("calc", "#2563EB", 1.85, "-", None, "Lý thuyết"), ("stm", "#059669", 1.15, "--", (6.0, 4.0), "STM32"), ("enc", "#EA580C", 1.10, ":", (3.0, 3.0), "Encoder"))}
            self.raw_lines.append(ax.plot([], [], color="#64748B", lw=1.2, ls="-.", alpha=0.78, antialiased=True, label="_nolegend_", visible=False)[0])
            _make_header_strip_legend(ax, ncol=3, fontsize=9)
            self.axes.append(ax)
        self._ylabel_artists, self._grid_positions = [ax.yaxis.label for ax in self.axes], [ax.get_position().frozen() for ax in self.axes]
        self.selected_joint, self.combine_axes, self._syncing_combined_limits = "all", False, False
        for ax in self.axes:
            with suppress(Exception):
                ax.callbacks.connect("xlim_changed", self._on_combined_xlim_changed)
                ax.callbacks.connect("ylim_changed", self._on_combined_ylim_changed)
        self.subplot_visible, self.line_visible = [True] * 6, {"calc": True, "stm": True, "enc": True}
        self.single_line_visible, self._auto_limits = {i: {"calc": True, "stm": True, "enc": True} for i in range(6)}, {i: (self.axes[i].get_xlim(), self.axes[i].get_ylim()) for i in range(6)}
        self._inc_deriv, self._mm_cache, self._mm_meta, self._last_calc_sig, self._calc_yb, self._raw_drawn = {}, {}, {}, None, {}, False
        self._init_common_state()
        self._attach_tk_canvas(master, (("scroll_event", self._on_scroll_2d), ("button_release_event", self._on_mouse_release_2d), ("button_press_event", self._on_dblclick_2d)), lambda: self._ensure_fast_caches_common(range(6), lambda i: [self.lines[i]["stm"], self.lines[i]["enc"]]), draw_idle=True)

    def _on_dblclick_2d(self, event):
        if not getattr(event, "dblclick", False) or getattr(event, "button", 1) != 1 or getattr(self.toolbar, "mode", "") or (ax := getattr(event, "inaxes", None)) not in self.axes: return
        if self._user_view_locked or self._custom_time_window is not None or any(self._is_axis_user_zoomed(j) for j in range(len(self.axes)) if self.subplot_visible[j]): self.reset_time_window()
        elif not self._is_combined_mode(): self.set_selected_joint("all" if self.selected_joint == (idx := self.axes.index(ax)) else idx)

    def _get_min_y_span(self): return {"gia_toc": MIN_Y_SPAN_ACCEL, "van_toc": MIN_Y_SPAN_VELOCITY}.get(str(getattr(self, "che_do", "vi_tri") or "vi_tri").strip().lower(), MIN_Y_SPAN_ANGLE_DEG)
    _primary_visible_axis_index = lambda self: next((i for i, v in enumerate(getattr(self, "subplot_visible", ()) or ()) if v), 0)
    _is_combined_mode = lambda self: bool(getattr(self, "combine_axes", False) or getattr(self, "selected_joint", None) == "combined")
    _axis_min_y_span = lambda self, _sk: self._get_min_y_span()
    _post_reset_sync = lambda self: self._sync_combined_ylim() if self._is_combined_mode() else None
    @classmethod
    def _resolve_line_key(cls, lt): return cls._resolve_alias(lt, cls._LINE_KEY_MAP)
    @staticmethod
    def _normalize_sub_key(j): return idx if 0 <= (idx := int(j)) < 6 else None

    def _restore_axes_decorations(self, combined=False):
        y_lbl, primary_idx = _MODE_TITLES.get(self.che_do, "Góc khớp (độ)"), (self._primary_visible_axis_index() if combined else -1)
        for i in range(6):
            for tag, ls in (("calc", "-"), ("stm", "--"), ("enc", ":")):
                self.lines[i][tag].set(color=(self._COMBINED_JOINT_COLORS[i] if combined else self._DEFAULT_SOURCE_COLORS[tag]), linestyle=ls, label=(f"Khớp {i + 1} ({self._DEFAULT_SOURCE_LABELS[tag]})" if combined else self._DEFAULT_SOURCE_LABELS[tag]))
        vis_c = [j for j in range(6) if self.subplot_visible[j]] if combined else []
        bg_idx, use_short = (vis_c[-1] if vis_c else -1), ((not combined) and (sum(1 for v in self.subplot_visible if v) in (3, 5, 6)))
        for i, ax in enumerate(self.axes):
            if combined and i != primary_idx:
                ax.set(zorder=(1 if i == bg_idx else 2), navigate=False, title="", xlabel="", ylabel="")
                ax.patch.set_visible(i == bg_idx)
                if i == bg_idx: ax.set_facecolor("#FFFFFF")
                ax.grid(False)
                ax.tick_params(left=False, bottom=False, labelleft=False, labelbottom=False)
                for sp in ax.spines.values(): sp.set_visible(False)
                if (lg0 := ax.get_legend()) is not None: lg0.set_visible(False)
                continue
            ax.set(zorder=(10 if combined else 1), navigate=True)
            _style_matlab_axes(ax)
            ax.patch.set_visible((not combined) or (i == bg_idx))
            self._style_ax_titles(ax, "Gộp cả 6 khớp (θ1..θ6)" if combined else (f"K{i + 1} (θ{i + 1})" if use_short else f"Khớp {i + 1} (θ{i + 1})"), y_lbl if (combined or i % 3 == 0) else "", "Thời gian (s)", pad=6)
            ax.tick_params(left=True, bottom=True, labelleft=True, labelbottom=True)
            if combined:
                ck = ax._combined_legend_keys = [(j, tg) for j in range(6) if self.subplot_visible[j] for tg in ("calc", "stm", "enc")]
                hs = [self.lines[j][tg] for j, tg in ck]
                leg = ax.legend(hs, [h.get_label() for h in hs], fontsize=9, loc="upper right", ncol=3, frameon=True, fancybox=True, facecolor="#FFFFFF", edgecolor="#CBD5E1", framealpha=0.92) if hs else ax.legend(fontsize=9, loc="upper right", ncol=3)
                if leg is not None and ck:
                    for seq in (getattr(leg, "legend_handles", None) or getattr(leg, "legendHandles", []), leg.get_texts()):
                        for art_l, (kj, ktag) in zip(seq, ck):
                            with suppress(Exception): art_l.set_alpha(1.0 if self.single_line_visible[kj].get(ktag, True) else 0.25)
            else: ax._combined_legend_keys, leg = None, _make_header_strip_legend(ax, ncol=3, fontsize=9)
            if leg is not None: leg.set_visible(bool(self.show_legend))

    def _sync_combined_ylim(self):
        ymin, ymax = math.inf, -math.inf
        for i in range(6):
            if self.subplot_visible[i]:
                for tag in ("calc", "stm", "enc"):
                    if (ln := self.lines[i][tag]).get_visible() and self.single_line_visible[i].get(tag, True) and len(yd := ln.get_ydata()):
                        ay = np.asarray(yd, dtype=np.float64)
                        if len(fin := (ay if _fast_all_finite(ay) else ay[np.isfinite(ay)])) > 0: ymin, ymax = min(ymin, float(np.min(fin))), max(ymax, float(np.max(fin)))
        if math.isfinite(ymin) and math.isfinite(ymax):
            xl, (y0, y1) = self.axes[self._primary_visible_axis_index()].get_xlim(), _compute_padded_ylim_with_floor(ymin, ymax, self._get_min_y_span(), pad_ratio=0.06)
            yl, self._syncing_combined_limits = (y0, y1 + 0.22 * max(1e-6, y1 - y0)), True
            try:
                for i, ax in enumerate(self.axes):
                    ax.set(xlim=xl, ylim=yl)
                    self._auto_limits[i] = (xl, yl)
            finally: self._syncing_combined_limits = False

    def _on_combined_lim_changed(self, src_ax, which):
        if getattr(self, "_syncing_combined_limits", False) or not self._is_combined_mode(): return
        g, s = ("get_xlim", "set_xlim") if which == "x" else ("get_ylim", "set_ylim")
        nl, self._syncing_combined_limits = getattr(src_ax, g)(), True
        try:
            for ax in self.axes:
                if ax is not src_ax and not self._pair_matches(getattr(ax, g)(), nl): getattr(ax, s)(nl)
        finally: self._syncing_combined_limits = False

    _on_combined_xlim_changed, _on_combined_ylim_changed = (lambda self, ax: self._on_combined_lim_changed(ax, "x")), (lambda self, ax: self._on_combined_lim_changed(ax, "y"))
    _propagate_combined_limits_from = lambda self, src_ax=None: (self._on_combined_lim_changed(ref := src_ax if src_ax in self.axes else self.axes[0], "x"), self._on_combined_lim_changed(ref, "y")) if self._is_combined_mode() else None
    _update_empty_notice = lambda self: self._update_empty_notice_text(not any(self.subplot_visible), "Đang ẩn tất cả đồ thị khớp — bấm nút K1..K6 hoặc [Hiện hết] phía trên để bật lại.")

    def _apply_joint_ylabels(self, y_lbl=None):
        txt = _MODE_TITLES.get(self.che_do, "Góc khớp (độ)") if y_lbl is None else y_lbl
        if self._is_combined_mode(): left_axes = {p_idx} if self.subplot_visible[p_idx := self._primary_visible_axis_index()] else set()
        else:
            vis_idx = [i for i in range(len(self.axes)) if self.subplot_visible[i]]
            left_axes = {vis_idx[p] for p in self._REFLOW_LAYOUTS[min(6, len(vis_idx))][2] if p < len(vis_idx)} if vis_idx else set()
        for i, ax in enumerate(self.axes): ax.set_ylabel(txt if (i in left_axes) else "")

    def reflow_visible_axes(self):
        self._update_empty_notice()
        if self._is_combined_mode(): return
        if (n := len(vis_idx := [i for i in range(6) if i < len(self.axes) and self.subplot_visible[i]])) > 0:
            from matplotlib.gridspec import GridSpec
            fs, gs = _fig_font_scale(self.fig), GridSpec(2, 6, figure=self.fig, left=0.095, right=0.985, top=0.84, bottom=0.135, hspace=0.52, wspace=0.55)
            specs, bot_pos, left_pos = self._REFLOW_LAYOUTS[min(6, n)]
            use_short, y_lbl = n in (3, 5, 6), _MODE_TITLES.get(self.che_do, "Góc khớp (độ)")
            for pos_i, (idx_j, (rs, cs)) in enumerate(zip(vis_idx, specs)):
                ax, slot = self.axes[idx_j], gs[rs, cs]
                with suppress(Exception): ax.set_subplotspec(slot)
                ax.set_position(slot.get_position(self.fig))
                self._style_ax_titles(ax, f"K{idx_j + 1} (θ{idx_j + 1})" if use_short else f"Khớp {idx_j + 1} (θ{idx_j + 1})", y_lbl if (pos_i in left_pos) else "")
                self._style_reflow_axis_chrome(ax, fs, pos_i in bot_pos, 3)
        self._mark_view_dirty()
        self._draw_idle()

    def set_selected_joint(self, sel="all"):
        was_comb, s_norm = self._is_combined_mode(), (str(sel).strip().lower() if sel is not None else "all")
        if s_norm in ("combined", "gop", "gộp", "gộp 6 khớp", "1 trục"):
            self.selected_joint, self.combine_axes = "combined", True
            for i, ax in enumerate(self.axes):
                ax.set_position([0.068, 0.11, 0.917, 0.75])
                self.subplot_visible[i] = True
                ax.set_visible(True)
            self._update_empty_notice()
            self._restore_axes_decorations(combined=True)
            self._sync_combined_ylim()
        else:
            if (is_all := sel is None or s_norm in ("all", "tat_ca", "tất cả", "tất cả 6 khớp", "6 khớp", "luoi", "grid")): idx, self.selected_joint = None, "all"
            else:
                s_txt = str(sel).strip().upper().replace("KHỚP", "").replace("KHOP", "").replace("K", "").strip()
                try: idx = int(sel) if isinstance(sel, int) and 0 <= sel <= 5 else (int(s_txt) - 1 if 1 <= int(s_txt) <= 6 else int(s_txt))
                except (ValueError, TypeError): idx = 0
                idx = self.selected_joint = max(0, min(5, idx))
            self.combine_axes = False
            if was_comb: self._force_reset_ylim_once = True
            self._restore_axes_decorations(combined=False)
            for i, ax in enumerate(self.axes):
                self.subplot_visible[i] = vis = is_all or (i == idx)
                ax.set_visible(vis)
            self.reflow_visible_axes()
        self._redraw_last_data() if self._last_data is not None else self._draw_idle()
        return self.selected_joint

    set_joint_filter = set_selected_joint

    def _redraw_last_data(self):
        if self._last_data is not None:
            t_s, t_e, qr, tr = *getattr(self, "_last_time_axes", (None, None)), *getattr(self, "_last_raw", (None, None))
            self.set_data(*self._last_data, t_stm=t_s, t_enc=t_e, motion_mode=self.motion_mode_info, q_raw=qr, raw_times=tr)

    def _reset_sub_state(self, *, closing=False):
        self._last_time_axes = (None, None)
        for d_c in (self._inc_deriv, self._mm_cache, self._mm_meta): d_c.clear()
        if not closing: self._last_raw, self.t_end_limit, self._last_calc_sig, self._calc_yb = (None, None), None, None, {}

    _subplot_vis_callbacks = lambda self: (((lambda: (self._update_empty_notice(), self._restore_axes_decorations(combined=True))), self._sync_combined_ylim) if self._is_combined_mode() else (self.reflow_visible_axes, None))
    _clear_all_lines = lambda self: (self._clear_tag_lines(), self._clear_raw_lines(is_comb=False))

    def set_che_do(self, new_mode):
        if self.che_do == new_mode: return
        self.che_do = new_mode
        self._mark_view_dirty()
        y_lbl = _MODE_TITLES.get(new_mode, "Góc khớp (độ)")
        sup = _FIG_SUPTITLES.get(new_mode, f"ĐỒ THỊ KHÔNG GIAN KHỚP · {y_lbl.upper()}")
        self._suptitle_text.set_text(sup) if getattr(self, "_suptitle_text", None) is not None else setattr(self, "_suptitle_text", self.fig.suptitle(sup))
        self._apply_joint_ylabels(y_lbl)
        for ax in self.axes: _configure_2d_axis_plain_no_offset(ax)
        if self._last_data is None: return self._draw_idle()
        if self._time_window is not None: return self.set_time_window(*self._time_window)
        self._redraw_last_data()
        self._autoscale_visible_axes(range(len(self.axes)), self._axis_min_y_span)
        self._post_reset_sync()
        self._draw_idle()

    _sync_aux_line_vis = lambda self, idx, key, vis: self.raw_lines[idx].set_visible(bool(vis and self.subplot_visible[idx] and getattr(self, "_last_raw", (None, None))[0] is not None and len(self.raw_lines[idx].get_xdata()) > 0)) if (key == "calc" and idx < len(self.raw_lines)) else None
    _clear_tag_lines = lambda self, tag=None: [self.lines[i][tg].set_data([], []) for i in range(6) for tg in (("calc", "stm", "enc") if tag is None else (tag,))]

    def _compute_joint_y(self, t_g, q_sl, tag, grid_g, *, work_buf1=None, work_buf2=None, grad_scratch=None, use_inc=False):
        if self.che_do not in ("van_toc", "gia_toc"): return q_sl
        order = 1 if self.che_do == "van_toc" else 2
        if use_inc and len(t_g) >= 3:
            return self._inc_deriv.setdefault(tag, _IncDerivRing(6)).update(t_g, q_sl, order=order, smooth_staircase=(tag in ("stm", "enc")), window_s=0.075, short_fill=0.0)
        if not _fast_all_finite(q_sl): return _compute_segmented_derivative(t_g, q_sl, order=order, smooth_staircase=(tag in ("stm", "enc")), window_s=0.075, grid=grid_g)
        if tag in ("stm", "enc") and _is_quantized_staircase(q_sl, t_g): return smooth_quantized_derivatives(t_g, q_sl, order=order, window_s=0.075, grid=grid_g)
        return _diff_order_grid(q_sl, grid_g if grid_g is not None else _prepare_time_diff_grid(t_g), order, out1=work_buf1, out2=work_buf2, scratch=grad_scratch)

    def _clear_raw_lines(self, is_comb=False):
        if not getattr(self, "_raw_drawn", True): return
        self._raw_drawn = False
        for i, lr in enumerate(self.raw_lines):
            nl = lr.get_label() != "_nolegend_"
            lr.set_label("_nolegend_")
            if lr.get_visible() or len(lr.get_xdata()) > 0:
                lr.set_visible(False)
                lr.set_data([], [])
            if nl and not is_comb and (lg := self.axes[i].legend(fontsize=9, loc="upper right")) is not None: lg.set_visible(bool(self.show_legend))

    def _render_raw_zvd_overlay(self, t, n, eff_limit, *, window=None, grid=None, work_buf1=None, work_buf2=None, grad_scratch=None):
        if len(getattr(self, "raw_lines", ())) != 6: return
        q_raw_v, t_raw_v, is_comb = *getattr(self, "_last_raw", (None, None)), self._is_combined_mode()
        if q_raw_v is None: return self._clear_raw_lines(is_comb)
        try:
            if (nr := len(qr := _as_f64_2d(q_raw_v, 6))) < 2: return self._clear_raw_lines(is_comb)
            dt_fb = max(1e-6, float(t[-1] - t[0]) / max(1, n - 1))
            if t_raw_v is not None: tr = tr0 if len(tr0 := _as_f64_1d(t_raw_v)) == nr else (np.linspace(float(tr0[0]), float(tr0[-1]), nr) if len(tr0) >= 2 else float(t[0]) + np.arange(nr, dtype=np.float64) * dt_fb)
            else: tr = t if nr == n else float(t[0]) + np.arange(nr, dtype=np.float64) * (float(np.median(pd)) if len(pd := (d0 := np.diff(t))[d0 > 0.0]) else dt_fb)
            if eff_limit is not None and float(eff_limit) > 0.0:
                if int(np.count_nonzero(ml := tr <= (float(eff_limit) + 1e-9))) < 2: return self._clear_raw_lines(is_comb)
                tr, qr = tr[ml], qr[ml]
            ord_r = 2 if self.che_do == "gia_toc" else (1 if self.che_do == "van_toc" else 0)
            if window is not None:
                r0, r1, gr0, gr1, rt0, rt1 = _compute_window_slice(tr, window[0], window[1], pad_grad=(2 if ord_r else 0))
                tr_s, yr_s = ((gr := _prepare_time_diff_grid(tr[gr0:gr1]))[0][rt0:rt1], _diff_order_grid(qr[gr0:gr1], gr, ord_r)[rt0:rt1]) if ord_r else (tr[r0:r1], qr[r0:r1])
            else:
                sn = (len(qr) == n)
                tr_s, yr_s = tr, (_diff_order_grid(qr, grid if (sn and grid is not None) else _prepare_time_diff_grid(tr), ord_r, out1=(work_buf1 if sn else None), out2=(work_buf2 if sn else None), scratch=(grad_scratch if sn else None)) if ord_r else qr)
            tr_p, yr_p = decimate_min_max_pixels(tr_s, yr_s, pixel_width=800) if len(tr_s) > 1500 else (tr_s, yr_s)
            for i, lr in enumerate(self.raw_lines):
                nl = lr.get_label() != "Trước lọc ZVD"
                lr.set(label="Trước lọc ZVD", visible=bool(self.subplot_visible[i] and self.single_line_visible[i]["calc"]))
                lr.set_data(tr_p, yr_p[:, i])
                if nl and not is_comb and (lg := self.axes[i].legend(fontsize=9, loc="upper right")) is not None: lg.set_visible(bool(self.show_legend))
            self._raw_drawn = True
        except (ValueError, TypeError): self._clear_raw_lines(is_comb)

    def _plot_joint_tags(self, t, n, tag_triples, *, grid, eff_t_end=None, slice_info=None, keep_mask=None, n_orig=0, work_buf1=None, work_buf2=None, grad_scratch=None):
        need_g = self.che_do in ("van_toc", "gia_toc")
        s0, s1, g0, g1, tr0, tr1 = slice_info if slice_info is not None else (0, n, 0, n, 0, n)
        t_g = grid[0] if (need_g and grid is not None) else t[s0:s1]
        t_sub, n_sub, n_vis_sub = (t_g[tr0:tr1] if (need_g and slice_info is not None) else t_g), (s1 - s0), sum(1 for v in self.subplot_visible if v)
        use_fast_nb, nb_ad = (not self._is_combined_mode()) and (n_vis_sub >= 3), (32 if n_vis_sub >= 4 else (160 if n_vis_sub == 3 else 600))
        yb_out = {} if (use_fast_nb and slice_info is None and n_sub > 2 * nb_ad + 4) else None
        for tag, q_val, src_t in tag_triples:
            qa = None
            if q_val is not None:
                with suppress(ValueError, TypeError): qa = _as_f64_2d(q_val, 6)
            if qa is not None and keep_mask is not None and src_t is None and len(qa) == n_orig: qa = qa[keep_mask]
            t_cur, t_sc, n_sc = t_g, t_sub, n_sub
            if qa is not None and (src_t is not None or len(qa) != n):
                if len(qa) < 2: qa = None
                else:
                    if src_t is not None and eff_t_end is not None and eff_t_end > 0.0: src_t, qa = _clip_pair_t_end(src_t, qa, eff_t_end, 6)
                    t_al, n_al, st_1d = t, n, (_as_f64_1d(src_t) if src_t is not None else None)
                    if qa is not None and slice_info is None and st_1d is not None and len(st_1d) == len(qa) and len(st_1d) >= 2 and math.isfinite(st_end := float(st_1d[-1])) and st_end < float(t[-1]) - 1e-9 and 2 <= (i_cut := int(np.searchsorted(t, st_end + 1e-12, side="right"))) < n:
                        t_al, n_al = t_cur, n_sc = t[:i_cut], i_cut
                        t_sc = t_al
                    same_t = (src_t is t_al) or (st_1d is not None and len(st_1d) == n_al and float(st_1d[0]) == float(t_al[0]) and float(st_1d[-1]) == float(t_al[-1]) and np.array_equal(st_1d, t_al))
                    if qa is not None and not (same_t and len(qa) == n_al):
                        qa = align_series_to_time(t_al, qa, src_times=src_t, cols=6, out=self._get_scratch(f"_align_buf_{tag}", (n_al, 6)))
            if qa is None:
                self._clear_tag_lines(tag)
                continue
            q_cur = qa[g0:g1] if slice_info is not None else qa
            y_d = self._compute_joint_y(t_cur, q_cur, tag, grid, work_buf1=work_buf1, work_buf2=work_buf2, grad_scratch=grad_scratch, use_inc=(slice_info is None))
            if need_g and slice_info is not None: y_d = y_d[tr0:tr1]
            vis_cols = [i for i in range(6) if self.subplot_visible[i] and self.single_line_visible[i][tag]]
            if use_fast_nb and n_sc > 2 * nb_ad + 4 and vis_cols:
                dec_map = self._mm_decim_cached((tag, self.che_do), t_sc, y_d, vis_cols, nb_ad, dr=(self._inc_deriv.get(tag) if need_g else None), order=(1 if self.che_do == "van_toc" else 2) if need_g else 0) if slice_info is None else _decimate_per_col_direct(t_sc, y_d, vis_cols, nb=nb_ad)
                for i in range(6):
                    self.lines[i][tag].set_visible(vis_i := bool(self.subplot_visible[i] and self.single_line_visible[i][tag]))
                    if vis_i:
                        self.lines[i][tag].set_data((di := dec_map[i])[0], di[1])
                        if yb_out is not None and math.isfinite(di[2][2]) and math.isfinite(di[2][3]):
                            yb_out[i] = (di[2][2], di[2][3]) if (pv := yb_out.get(i)) is None else (min(pv[0], di[2][2]), max(pv[1], di[2][3]))
                            if tag == "calc" and slice_info is None: self._calc_yb[i] = (di[2][2], di[2][3])
            else:
                yb_out = None
                tp, yp = decimate_min_max_pixels(t_sc, y_d, pixel_width=nb_ad) if n_sc > 2 * nb_ad + 4 else (t_sc, y_d)
                for i in range(6):
                    self.lines[i][tag].set_visible(bool(self.subplot_visible[i] and self.single_line_visible[i][tag]))
                    self.lines[i][tag].set_data(tp, yp[:, i])
        return yb_out

    def set_data(self, times, q_calc=None, q_stm=None, q_enc=None, t_stm=None, t_enc=None, *, preserve_view=False, t_end=None, motion_mode=None, q_raw=None, raw_times=None, **kwargs):
        if motion_mode is not None or "motion_mode" in kwargs: self.set_motion_mode_info(motion_mode)
        q_stm, q_enc = self._decode_step_enc_kwargs(q_stm, q_enc, kwargs)
        self._last_raw, eff_t_end = (q_raw, raw_times if raw_times is not None else kwargs.get("t_raw")), self._resolve_eff_t_end(t_end)
        if times is None: return self.clear()
        if len(t_raw := _as_f64_1d(times)) < 2:
            self._last_data, self._last_time_axes = (times, q_calc, q_stm, q_enc), (t_stm, t_enc)
            self._clear_tag_lines()
            return self._draw_idle()
        t_raw, (q_calc, q_stm, q_enc), ((t_stm, q_stm), (t_enc, q_enc)) = self._clip_stream_inputs(t_raw, eff_t_end, ((q_calc, False), (q_stm, t_stm is not None), (q_enc, t_enc is not None)), ((t_stm, q_stm), (t_enc, q_enc)), 6)
        self._last_data, self._last_time_axes = (t_raw, q_calc, q_stm, q_enc), (t_stm, t_enc)
        if len(t_raw) < 2:
            if (q_stm is not None or q_enc is not None) and self._custom_time_window is not None: return self.set_time_window(*self._custom_time_window)
            self._t_cache = None
            self._clear_tag_lines()
            self._set_empty_xlim(eff_t_end)
            return self._draw_idle()
        if self._custom_time_window is not None: return self.set_time_window(*self._custom_time_window)
        t_raw, t, km, n_orig = self._prep_monotonic_t_cached(t_raw, times)
        n, need_g = len(t_raw), self.che_do in ("van_toc", "gia_toc")
        c_sig = None if q_calc is None else (len(q_calc), *((tuple(q_calc[idx_s].tolist()) for idx_s in (0, len(q_calc) >> 1, -1)) if getattr(q_calc, "ndim", 0) == 2 and len(q_calc) else ((), (), ())), self.che_do, tuple(self.single_line_visible[i]["calc"] for i in range(6)))
        if (calc_ch := (c_sig != (prev_c_sig := self._last_calc_sig))):
            self._last_calc_sig = c_sig
            if (prev_c_sig is not None or not self._chrome_dirty) and (q_calc is None or self._promote_fc_lines((fc, (self.lines[i]["calc"],)) for i, fc in enumerate(self.fast_caches))): self._mark_view_dirty()
        if calc_ch or self._chrome_dirty: self._calc_yb = {}
        yb_cur = self._plot_joint_tags(t, n, (("calc", q_calc, None), ("stm", q_stm, t_stm), ("enc", q_enc, t_enc)) if (calc_ch or self._chrome_dirty) else (("stm", q_stm, t_stm), ("enc", q_enc, t_enc)), grid=None, eff_t_end=eff_t_end, keep_mask=km, n_orig=n_orig)
        if not calc_ch and q_calc is not None:
            yb_cur = {i: ((min(yb_cur[i][0], self._calc_yb[i][0]), max(yb_cur[i][1], self._calc_yb[i][1])) if i in yb_cur else self._calc_yb[i]) for i in self._calc_yb} if (yb_cur is not None and self._calc_yb) else None
        if getattr(self, "_last_raw", (None, None))[0] is not None:
            self._render_raw_zvd_overlay(t, n, eff_t_end, grid=(_prepare_time_diff_grid(t) if need_g else None))
            yb_cur = None
        else: self._clear_raw_lines(self._is_combined_mode())
        tb_busy, limits_changed = bool(self.toolbar is not None and getattr(self.toolbar, "mode", "")), False
        if not (preserve_view or tb_busy or self._user_view_locked):
            limits_changed = self._apply_visible_limits_loop(*_compute_time_xlim(t[0], t[-1], eff_t_end), self._axis_min_y_span, y_bounds=yb_cur)
            if self._is_combined_mode():
                self._sync_combined_ylim()
                limits_changed = True
        self._finish_set_data_draw(limits_changed, tb_busy, self._render_fast_blit_6axes, can_blit=not self._is_combined_mode())

    def _render_fast_blit_6axes(self): return self._render_fast_blit_common([(i, self.fast_caches[i]) for i in range(min(6, len(self.fast_caches))) if self.subplot_visible[i]])

    def _compute_aligned_diff(self, q_ref, q_other, src_t=None):
        if q_ref is None or q_other is None: return None
        ca, oa = _as_f64_2d(q_ref, 6), _as_f64_2d(q_other, 6)
        ca, oa = (ca if _fast_all_finite(ca) else np.where(np.isfinite(ca), ca, 0.0)), (oa if _fast_all_finite(oa) else np.where(np.isfinite(oa), oa, 0.0))
        if src_t is None and len(ca) == len(oa): return ca - oa
        t_raw = self._last_data[0] if self._last_data is not None else None
        if t_raw is not None and len(tv := _sanitize_monotonic_time(_as_f64_1d(t_raw))) >= 2 and len(ca) >= 2 and len(oa) >= 2:
            if (cal := ca if len(ca) == len(tv) else align_series_to_time(tv, ca, cols=6)) is not None and (oal := align_series_to_time(tv, oa, src_times=src_t, cols=6)) is not None: return cal - oal
        if len(ca) >= 2 and len(oa) >= 2 and (oal := align_series_to_time(np.linspace(0.0, 1.0, len(ca)), oa, src_times=src_t, cols=6)) is not None: return ca - oal
        return (ca[:m_min] - oa[:m_min]) if (m_min := min(len(ca), len(oa))) >= 1 else None

    def _build_csv_export(self):
        if len(t_raw := _as_f64_1d(self._last_data[0])) == 0: return None
        _, q_c, q_s, q_e = self._last_data
        t_s, t_e = getattr(self, "_last_time_axes", (None, None))
        t_safe, headers = _sanitize_monotonic_time(t_raw), ["time_s"]
        cols = [t_safe.reshape((-1, 1))]
        for pfx, arr, st in (("calc", q_c, None), ("stm", q_s, t_s), ("enc", q_e, t_e)):
            if arr is None: continue
            qv = _as_f64_2d(arr, 6)
            if not (st is None and len(qv) == len(t_raw)) and (len(qv) < 2 or len(t_safe) < 2 or (qv := align_series_to_time(t_safe, qv, src_times=st, cols=6)) is None): continue
            cols.append(qv)
            headers.extend(f"q{j + 1}_{pfx}" for j in range(6))
        return headers, np.hstack(cols)

    def _render_time_window_data(self, lo, eff_hi, eff_lim):
        times, q_c, q_s, q_e = self._last_data
        t_s, t_e = getattr(self, "_last_time_axes", (None, None))
        t_raw, (q_c, q_s, q_e), _ = _clip_t_and_aligned(_as_f64_1d(times), eff_lim, ((q_c, False), (q_s, t_s is not None), (q_e, t_e is not None)))
        if len(t_raw) < 2: return self._clear_tag_lines()
        t_raw, t, km, n_orig = self._prep_monotonic_t_cached(t_raw, times)
        n, need_g = len(t_raw), self.che_do in ("van_toc", "gia_toc")
        if n < 2 or (sl := _compute_window_slice(t, lo, eff_hi, eff_limit=eff_lim, pad_grad=(2 if need_g else 0))) is None: return self._clear_tag_lines()
        g_sub, mp = (_prepare_time_diff_grid(t[sl[2]:sl[3]]) if need_g else None), sl[3] - sl[2]
        self._plot_joint_tags(t, n, (("calc", q_c, None), ("stm", q_s, t_s), ("enc", q_e, t_e)), grid=g_sub, slice_info=sl, keep_mask=km, n_orig=n_orig, work_buf1=(self._get_scratch("_win_v_buf", (mp, 6)) if need_g else None), work_buf2=(self._get_scratch("_win_a_buf", (mp, 6)) if self.che_do == "gia_toc" else None))
        self._render_raw_zvd_overlay(t, n, eff_lim, window=(lo, eff_hi))

    _time_window_finish_kw = lambda self: {"post_cb": (self._sync_combined_ylim if self._is_combined_mode() else None)}

    def compute_tracking_rms_deg(self, window=200):
        if self._last_data is None: return (0.0, 0.0)
        _, q_c, q_s, q_e = self._last_data
        t_s, t_e = getattr(self, "_last_time_axes", (None, None))
        if q_e is not None and q_s is not None:
            if (diff := self._compute_aligned_diff(q_s, q_e, src_t=t_e) if t_s is None else None) is None: return compute_tracking_rms_deg(q_s, q_e, window=window)
        elif q_e is not None and q_c is not None: diff = self._compute_aligned_diff(q_c, q_e, src_t=t_e)
        elif q_s is not None and q_c is not None: diff = self._compute_aligned_diff(q_c, q_s, src_t=t_s)
        else: return (0.0, 0.0)
        if diff is None or diff.size == 0: return (0.0, 0.0)
        sub = diff[-max(1, int(window)):] if window is not None else diff
        return (float(math.sqrt(float(np.dot(vals, vals)) / float(vals.size))), float(np.max(np.abs(vals)))) if (vals := sub[np.isfinite(sub)]).size else (0.0, 0.0)

class DoThiDescartes(_BasePlot2D):
    _LEGEND_FALLBACK_KW = {"fontsize": 9, "loc": "upper right", "ncol": 4, "framealpha": 0.88}
    _LINE_VIS_FORCE_YLIM = _RESET_FORCE_YLIM = True
    _CLOSE_BUF_ATTRS = ("_p_align_buf", "_s_buf", "_v_buf", "_a_buf", "_at_buf", "_grad_scratch_3d", "_grad_scratch_1d", "_aux_align_buf")
    _TABLE_KEY_MAP = {"vi_tri": "vi_tri", "pos": "vi_tri", "position": "vi_tri", "xyz": "vi_tri", "van_toc": "van_toc", "vel": "van_toc", "velocity": "van_toc", "v": "van_toc", "gia_toc": "gia_toc", "acc": "gia_toc", "accel": "gia_toc", "acceleration": "gia_toc", "a": "gia_toc"}
    _COMP_KEY_MAP = {"tangential": "tangential", "tiep_tuyen": "tangential", "t": "tangential", "s": "tangential", "vt": "tangential", "at": "tangential", "vx": "x", "ax": "x", "vy": "y", "ay": "y", "vz": "z", "az": "z"}
    _SPACE_META = {
        "xyz": ("ĐỒ THỊ TỌA ĐỘ DESCARTES (TCP)  [— Lý thuyết | -- STM32 | ·· Encoder]", {"vi_tri": ("Vị trí đầu công tác TCP (mm)", "Vị trí (mm)", {"x": "X", "y": "Y", "z": "Z", "tangential": "Độ dài cung s"}), "van_toc": ("Vận tốc đầu công tác TCP (mm/s)", "Vận tốc (mm/s)", {"x": "vx", "y": "vy", "z": "vz", "tangential": "Vận tốc dài |V_tcp| (vt)"}), "gia_toc": ("Gia tốc đầu công tác TCP (mm/s²)", "Gia tốc (mm/s²)", {"x": "ax", "y": "ay", "z": "az", "tangential": "Gia tốc dài |A_tcp| (at)"})}),
        "rpy": ("ĐỒ THỊ HƯỚNG TCP (ROLL / PITCH / YAW)  [— Lý thuyết | -- STM32 | ·· Encoder]", {"vi_tri": ("Góc định hướng TCP (độ)", "Góc (°)", {"x": "Roll", "y": "Pitch", "z": "Yaw", "tangential": "Tổng góc biến thiên"}), "van_toc": ("Tốc độ góc định hướng TCP (độ/s)", "Tốc độ (°/s)", {"x": "dRoll/dt", "y": "dPitch/dt", "z": "dYaw/dt", "tangential": "|ω_rpy|"}), "gia_toc": ("Gia tốc góc định hướng TCP (độ/s²)", "Gia tốc (°/s²)", {"x": "ddRoll/dt²", "y": "ddPitch/dt²", "z": "ddYaw/dt²", "tangential": "|α_rpy|"})}),
    }
    _UNSET_CALC = object()

    def __init__(self, master=None, figsize=(12, 9), che_do=None, dpi=None, **_kwargs):
        self.che_do, self.master, self._last_data = che_do or _kwargs.get("mode", "vi_tri"), master, None
        sup0, meta0 = self._SPACE_META["xyz"]
        self._init_fig_base(master, figsize, dpi, sup0, 11, dict(left=0.095, right=0.985, top=0.84, bottom=0.135, hspace=0.56))
        self.tables, self.axes, self.lines, self.stm_lines, self.enc_lines = ["vi_tri", "van_toc", "gia_toc"], {}, {}, {}, {}
        self.source_lines = {"calc": self.lines, "stm": self.stm_lines, "enc": self.enc_lines}
        cols_c, lws_c = {"x": "#DC2626", "y": "#059669", "z": "#2563EB", "tangential": "#7C3AED"}, {"x": 1.65, "y": 1.65, "z": 1.85, "tangential": 1.65}
        for idx, tbl in enumerate(self.tables):
            tt, yl, cl = meta0[tbl]
            ax = self.fig.add_subplot(3, 1, idx + 1)
            self._style_ax_titles(ax, tt, yl, "Thời gian (s)", pad=6)
            _style_matlab_axes(ax)
            self.axes[tbl], self.lines[tbl], self.stm_lines[tbl], self.enc_lines[tbl] = ax, {}, {}, {}
            for comp in ("x", "y", "z", "tangential"):
                self.lines[tbl][comp] = ax.plot([], [], color=cols_c[comp], lw=lws_c[comp], antialiased=False, solid_joinstyle="bevel", label=cl[comp])[0]
                for dst, lw_a, ls_a, ds_a in ((self.stm_lines[tbl], 1.35, "--", (6.0, 4.0)), (self.enc_lines[tbl], 1.25, ":", (3.0, 3.0))):
                    dst[comp] = ax.plot([], [], color=cols_c[comp], lw=lw_a, ls=ls_a, dashes=ds_a, antialiased=False, solid_joinstyle="bevel", dash_capstyle="butt", dash_joinstyle="bevel", label="_nolegend_", visible=False)[0]
            _make_header_strip_legend(ax, ncol=4, fontsize=9)
        self._default_table_positions = {tbl: self.axes[tbl].get_position().frozen() for tbl in self.tables}
        self.table_visible, self.line_visible = {tbl: True for tbl in self.tables}, {c: True for c in ("x", "y", "z", "tangential")}
        self.single_line_visible = {tbl: {c: True for c in ("x", "y", "z", "tangential")} for tbl in self.tables}
        self._last_extra_sources, self._last_multi_data = {}, {}
        self._qt_map, self._qt_meta, self._inc_deriv, self._mm_cache, self._mm_meta, self._arc_cache, self._rpy_om_cache = {}, {}, {}, {}, {}, {}, {}
        self._last_calc_sig, self._calc_yb, self._last_calc_t_pl = None, {}, None
        self._auto_limits = {tbl: (self.axes[tbl].get_xlim(), self.axes[tbl].get_ylim()) for tbl in self.tables}
        self._init_common_state()
        self._attach_tk_canvas(master, (("scroll_event", self._on_scroll_2d), ("button_release_event", self._on_mouse_release_2d)), self._ensure_fast_caches)
        self.set_display_space(self.display_space)

    _get_table_dynamic_artists = lambda self, tbl: [ln for sm in (self.stm_lines, self.enc_lines) if sm and tbl in sm for ln in sm[tbl].values()]
    _ensure_fast_caches = lambda self: self._ensure_fast_caches_common(self.tables, self._get_table_dynamic_artists, connect_resize=True)
    _render_fast_blit_3axes = lambda self: (self.canvas is not None and self._ensure_fast_caches() and self._render_fast_blit_common([(tbl, self.fast_caches[i]) for i, tbl in enumerate(self.tables) if i < len(self.fast_caches) and self.table_visible.get(tbl, True)], bg_map=self._fast_blit_bg, require_non_none_sig=True, on_error=self._invalidate_fast_blit))
    _get_eff_t_end = lambda self: (self._last_extra_sources or {}).get("t_end") or getattr(self, "t_end_limit", None)
    _redraw_last_data = lambda self: self.set_data(*self._last_data, t_xyz=getattr(self, "_last_t_xyz", None), **dict(self._last_extra_sources or {})) if self._last_data is not None else None
    _get_min_y_span = lambda self, tbl="vi_tri": MIN_Y_SPAN_ACCEL if (tk_s := str(tbl or "vi_tri").strip().lower()) == "gia_toc" else (MIN_Y_SPAN_VELOCITY if tk_s == "van_toc" else (MIN_Y_SPAN_ANGLE_DEG if str(self.display_space).strip().lower() == "rpy" else MIN_Y_SPAN_XYZ_MM))
    _axis_min_y_span = lambda self, tbl: self._get_min_y_span(tbl)
    @classmethod
    def _resolve_table_key(cls, tn): return cls._resolve_alias(tn, cls._TABLE_KEY_MAP)
    @classmethod
    def _resolve_comp_key(cls, cn): return cls._resolve_alias(cn, cls._COMP_KEY_MAP)
    _resolve_line_key = _resolve_comp_key
    _normalize_sub_key = lambda self, tn: tbl if (tbl := self._resolve_table_key(tn)) in self.axes else None

    def set_display_space(self, space="xyz"):
        self.display_space, self._t_cache, self._last_calc_sig, fs = (sp := "rpy" if str(space or "xyz").strip().lower() in ("rpy", "orientation", "huong") else "xyz"), None, None, _fig_font_scale(self.fig)
        for d_c in (self._qt_map, self._qt_meta, self._inc_deriv, self._mm_cache, self._mm_meta, self._arc_cache, self._calc_yb, self._rpy_om_cache): d_c.clear()
        sup_txt, meta = self._SPACE_META[sp]
        self._suptitle_text = self.fig.suptitle(sup_txt, fontsize=11, fontweight="bold", color="#0F172A")
        for tbl in self.tables:
            ax, (tt, yl, cl) = self.axes[tbl], meta[tbl]
            self._style_ax_titles(ax, tt, yl)
            _style_matlab_axes(ax, fs=fs)
            for comp, ltxt in cl.items(): self.lines[tbl][comp].set_label(ltxt)
            if (lg := _make_header_strip_legend(ax, ncol=4, fontsize=9)) is not None: lg.set_visible(bool(self.show_legend))
        self._user_view_locked, self._force_reset_ylim_once = False, True
        self._invalidate_fast_blit()
        self._auto_limits = {tbl: (self.axes[tbl].get_xlim(), self.axes[tbl].get_ylim()) for tbl in self.tables}
        self._redraw_last_data()
        self._autoscale_visible_axes(self.tables, self._get_min_y_span, reset_y=False)
        self._invalidate_fast_blit()
        self._draw_idle()

    def _reset_sub_state(self, *, closing=False):
        self._last_t_xyz, self._last_extra_sources, self._last_multi_data, self._last_calc_sig, self._last_calc_t_pl = None, {}, {}, None, None
        for d_c in (self._qt_map, self._qt_meta, self._inc_deriv, self._mm_cache, self._mm_meta, self._arc_cache, self._calc_yb, self._rpy_om_cache): d_c.clear()
        if not closing: self._force_reset_ylim_once = True

    _subplot_vis_callbacks = lambda self: (self.reflow_visible_axes, None)
    _clear_all_lines = lambda self: [self._clear_lines_map(lm) for lm in (self.lines, self.stm_lines, self.enc_lines)]
    _time_window_finish_kw = lambda self: {"update_auto_limits": True, "mark_dirty": True}

    def reflow_visible_axes(self):
        vis_ax = [self.axes[tbl] for tbl in self.tables if tbl in self.axes and self.axes[tbl].get_visible()]
        n, fs = len(vis_ax), _fig_font_scale(self.fig)
        self._update_empty_notice_text(n == 0, "Đang ẩn tất cả bảng TCP — tích chọn Vị trí / Vận tốc / Gia tốc phía trên để bật lại.")
        if n > 0:
            gap = 0.0 if n == 1 else (0.125 if n == 2 else 0.115)
            h = ((0.84 - 0.135) - (n - 1) * gap) / float(n)
            for idx_a, ax_a in enumerate(vis_ax):
                ax_a.set_position([0.088, 0.84 - (idx_a + 1) * h - idx_a * gap, 0.895, h])
                ax_a.yaxis.label.set_fontsize(9)
                ax_a._left_title.set_fontsize(10)
                self._style_reflow_axis_chrome(ax_a, fs, idx_a == n - 1, 4)
        self._invalidate_fast_blit()
        self._draw_idle()

    def _sync_aux_line_vis(self, tbl, key, vis):
        for aux_m in (self.stm_lines, self.enc_lines):
            if aux_m and tbl in aux_m and key in aux_m[tbl]: aux_m[tbl][key].set_visible(bool(vis and len(aux_m[tbl][key].get_xdata()) > 0 and self.table_visible.get(tbl, True)))

    def _clear_lines_map(self, lines_dict):
        for tbl in (self.tables if lines_dict else ()):
            for ln in (lines_dict.get(tbl) or {}).values():
                ln.set_data([], [])
                if lines_dict is not self.lines: ln.set_visible(False)

    def _arc_len_inc(self, sp, tag, p, p_fin=True):
        if tag is None or (n := len(p)) < 2 or not p_fin: return _compute_segmented_arc_length(p)
        ak, ent = (sp, tag), self._arc_cache.get((sp, tag))
        if ent is not None and n >= (pn := ent[0]) >= 2 and tuple(p[0].tolist()) == ent[1] and float(p[pn >> 1, 0]) == ent[2] and tuple(p[pn - 1].tolist()) == ent[3]:
            sbuf = ent[4]
            if n == pn: return sbuf[:n]
            if len(sbuf) < n:
                (nb := np.empty(max(n + (n >> 2), 256), dtype=np.float64))[:pn], sbuf = sbuf[:pn], nb
            dp = np.diff(p[pn - 1:], axis=0)
            np.cumsum(np.sqrt(np.einsum("ij,ij->i", dp, dp)), out=sbuf[pn:n])
            sbuf[pn:n] += sbuf[pn - 1]
        else:
            sbuf = np.empty(max(n + (n >> 2), 256), dtype=np.float64)
            _compute_segmented_arc_length(p, out=sbuf[:n])
        self._arc_cache[ak] = (n, tuple(p[0].tolist()), float(p[n >> 1, 0]), tuple(p[-1].tolist()), sbuf)
        return sbuf[:n]

    def _set_cartesian_lines_data(self, target_lines, t_plot, p_plot, s_plot, v_plot, vt_plot, a_plot, at_plot, *, update_axes_vis=False, yb_out=None, tag=None, v4=None, a4=None):
        n_vis_t, sp, comps = sum(1 for k in self.tables if self.table_visible.get(k, True)), self.display_space, ("x", "y", "z", "tangential")
        nb_ad = 48 if n_vis_t >= 3 else (110 if n_vis_t == 2 else 240)
        use_mm = tag is not None and len(t_plot) > 2 * nb_ad + 4
        if not use_mm and len(t_plot) > 1200:
            k = _decimate_minmax_indices(t_plot, np.column_stack((p_plot, s_plot, v_plot, vt_plot, a_plot, at_plot)), 1200, min_tail_pts=120, fixed_nb=240)
            t_plot, p_plot, s_plot, v_plot, vt_plot, a_plot, at_plot = t_plot[k], p_plot[k], s_plot[k], v_plot[k], vt_plot[k], a_plot[k], at_plot[k]
        dr = self._inc_deriv.get((sp, tag)) if use_mm else None
        for tbl_k, arr3, arr1, arr4, ord_k in (("vi_tri", p_plot, s_plot, None, 0), ("van_toc", v_plot, vt_plot, v4, 1), ("gia_toc", a_plot, at_plot, a4, 2)):
            t_vis, vm, lm = bool(self.table_visible.get(tbl_k, True)), self.single_line_visible[tbl_k], target_lines[tbl_k]
            if update_axes_vis: self.axes[tbl_k].set_visible(t_vis)
            lo_t, hi_t = yb_out.get(tbl_k, (math.inf, -math.inf)) if (yb_out is not None and t_vis) else (math.inf, -math.inf)
            if use_mm:
                vis_idx = [ci for ci, ck in enumerate(comps) if t_vis and vm.get(ck, True)]
                if arr4 is not None and vis_idx: dmap = self._mm_decim_cached((sp, tag, tbl_k), t_plot, arr4, vis_idx, nb_ad, dr=dr, order=ord_k)
                else:
                    c3 = [ci for ci in vis_idx if ci < 3]
                    dmap = self._mm_decim_cached((sp, tag, f"{tbl_k}_3"), t_plot, arr3, c3, nb_ad) if c3 else {}
                    if 3 in vis_idx:
                        if tbl_k == "vi_tri" and _fast_all_finite(arr1):
                            idx_s = np.linspace(0, len(t_plot) - 1, 2 * nb_ad + 1, dtype=np.intp)
                            dmap[3] = (t_plot[idx_s], ys_d := arr1[idx_s], (float(t_plot[0]), float(t_plot[-1]), float(ys_d[0]), float(ys_d[-1])), None)
                        else: dmap[3] = self._mm_decim_cached((sp, tag, f"{tbl_k}_1"), t_plot, arr1[:, None], (0,), nb_ad)[0]
                for ci, ck in enumerate(comps):
                    lm[ck].set_visible(vis_c := ci in dmap)
                    if vis_c:
                        lm[ck].set_data((di := dmap[ci])[0], di[1])
                        if yb_out is not None and math.isfinite(di[2][2]) and math.isfinite(di[2][3]): lo_t, hi_t = min(lo_t, di[2][2]), max(hi_t, di[2][3])
            else:
                for ci, ck in enumerate(comps):
                    lm[ck].set_visible(vis_c := bool(t_vis and vm.get(ck, True)))
                    lm[ck].set_data(t_plot, col_c := (arr1 if ci == 3 else arr3[:, ci]))
                    if yb_out is not None and vis_c and len(fin := (col_c if _fast_all_finite(col_c) else col_c[np.isfinite(col_c)])): lo_t, hi_t = min(lo_t, float(np.min(fin))), max(hi_t, float(np.max(fin)))
            if yb_out is not None and t_vis and lo_t <= hi_t: yb_out[tbl_k] = (lo_t, hi_t)
        return t_plot

    @staticmethod
    def _resolve_rpy_source(rpy_val, q_val=None):
        if rpy_val is not None: return _unwrap_rpy_deg_finite(_as_f64_2d(rpy_val, 3))
        return _unwrap_rpy_deg_finite(extract_tcp_rpy_deg_from_joints(q_val, unwrap=True)) if q_val is not None else None

    def _get_qt_for_tag(self, t_w, sp, tag):
        qt_k, t0_f, n = (sp, tag), float(t_w[0]), len(t_w)
        qt, pm = self._qt_map.setdefault(qt_k, _ChunkQuantTracker(3)), self._qt_meta.get(qt_k)
        if pm is None or pm[0] != t0_f or n < pm[1]: qt.clear()
        self._qt_meta[qt_k] = (t0_f, n)
        return qt, qt_k

    def _rpy_inc_so3(self, qt_k, dr, t_w, p_w, v4, a4, n):
        s0, s1, h = dr._syn0, dr._syn1, dr._head
        dt_v, dh_v = (max(0, s1 - dr._dt_min[0]) if dr._dt_min[0] is not None else 0), (max(0, dr._dh_max[0] - s0) if dr._dh_max[0] > s0 else 0)
        st = self._rpy_om_cache.get(qt_k)
        def _dn(ta, oa):
            gs = _prepare_time_diff_grid(ta, min_dt=1e-9)
            al = smooth_quantized_derivatives(ta, oa, order=1, window_s=0.075, grid=gs) if dr._use_sm else _apply_time_diff_grid(oa, gs)
            return np.sqrt(np.einsum("ij,ij->i", al, al))
        if st is None or s0 < st[2] or dt_v >= n or st[3] <= s0 or len(st[0]) < dr._buf_cap or (dt_v > 0 and bool(dr._gap_seqs) and (n - dt_v) < (dr._gap_seqs[-1] - s0)):
            om_buf = np.empty((dr._buf_cap, 3), dtype=np.float64)
            om_v = om_buf[h:h + n]
            om_v[:] = _rpy_rates_to_so3_omega_deg_s(p_w, v4[:, :3])
            v4[:, 3] = np.sqrt(np.einsum("ij,ij->i", om_v, om_v))
            edges = (0, *(g - s0 for g in dr._gap_seqs if 0 < (g - s0) < n), n)
            for a0, a1 in zip(edges[:-1], edges[1:]):
                a4[a0:a1, 3] = 0.0 if (a1 - a0) < 3 else _dn(t_w[a0:a1], om_v[a0:a1])
            self._rpy_om_cache[qt_k] = [om_buf, h, s0, s1]
            return
        om_buf, prev_h, prev_s0, prev_s1 = st
        ev, n_keep = s0 - prev_s0, prev_s1 - s0
        if h != prev_h + ev and n_keep > 0: om_buf[:n_keep] = om_buf[prev_h + ev:prev_h + ev + n_keep]
        om_v, pad_h = om_buf[h:h + n], (64 if dr._use_sm else 4)
        if dt_v > 0:
            k0, tail_s0 = max(0, n - dt_v), ((dr._gap_seqs[-1] - s0) if dr._gap_seqs else 0)
            om_v[k0:] = _rpy_rates_to_so3_omega_deg_s(p_w[k0:], v4[k0:, :3])
            v4[k0:, 3] = np.sqrt(np.einsum("ij,ij->i", om_v[k0:], om_v[k0:]))
            if (n - tail_s0) < 3: a4[tail_s0:n, 3] = 0.0
            else:
                p0, w0 = max(tail_s0, k0 - pad_h), max(tail_s0, k0 - (24 if dr._use_sm else 2))
                a4[w0:n, 3] = _dn(t_w[p0:n], om_v[p0:n])[w0 - p0:]
                dr._mark_dirty(1, s0 + w0, -1)
        if dh_v > 0:
            om_v[:dh_v] = _rpy_rates_to_so3_omega_deg_s(p_w[:dh_v], v4[:dh_v, :3])
            v4[:dh_v, 3] = np.sqrt(np.einsum("ij,ij->i", om_v[:dh_v], om_v[:dh_v]))
            if (f_end := (dr._gap_seqs[0] - s0) if dr._gap_seqs else n) >= 3:
                hw = min(f_end, dh_v + 2)
                a4[:hw, 3] = _dn(t_w[:min(f_end, dh_v + pad_h)], om_v[:min(f_end, dh_v + pad_h)])[:hw]
                dr._mark_dirty(1, None, s0 + hw)
        st[1], st[2], st[3] = h, s0, s1

    def _compute_space_kinematics(self, t_w, p_w, g_w, *, space=None, v_buf=None, a_buf=None, at_buf=None, grad_scratch_3d=None, tag=None, p_fin=None):
        sp, p_fin, use_sm, n = space or self.display_space, (_fast_all_finite(p_w) if p_fin is None else p_fin), False, len(t_w)
        if p_fin and tag is not None and n >= 3 and (sp == "xyz" or (sp == "rpy" and ((float(np.min(p_w[:, 1])) > -87.0 and float(np.max(p_w[:, 1])) < 87.0) or bool(np.all(np.abs(np.cos(np.radians(p_w[:, 1]))) >= 0.05))))):
            qt, qt_k = self._get_qt_for_tag(t_w, sp, tag)
            dr = self._inc_deriv.setdefault(qt_k, _IncDerivRing(3, with_norm=True))
            a4 = dr.update(t_w, p_w, order=2, smooth_staircase=True, window_s=0.075, quant_tracker=qt, short_fill=0.0)
            v4 = dr._v_buf[dr._head:dr._head + n]
            if sp == "rpy": self._rpy_inc_so3(qt_k, dr, t_w, p_w, v4, a4, n)
            return v4[:, :3], v4[:, 3], a4[:, :3], a4[:, 3], v4, a4
        if g_w is None: g_w = _prepare_time_diff_grid(t_w)
        if not p_fin: v, a = _compute_segmented_derivative(t_w, p_w, order=1, smooth_staircase=True, window_s=0.075, grid=g_w), _compute_segmented_derivative(t_w, p_w, order=2, smooth_staircase=True, window_s=0.075, grid=g_w)
        elif (use_sm := (self._get_qt_for_tag(t_w, sp, tag)[0].check(t_w, p_w, 0, n) if (tag is not None and n >= 7) else _is_quantized_staircase(p_w, t_w))): v, a = _smooth_segment_derivatives_continuous(t_w, p_w, window_s=0.075, grid=g_w, return_both=True)
        else: v, a = (v0 := _apply_time_diff_grid(p_w, g_w, out=v_buf, scratch=grad_scratch_3d)), _apply_time_diff_grid(v0, g_w, out=a_buf, scratch=grad_scratch_3d)
        if v_buf is not None and v is not v_buf: v_buf[:], v = v, v_buf
        if a_buf is not None and a is not a_buf: a_buf[:], a = a, a_buf
        if sp == "rpy":
            v_r, om_ex, had_gl = _regularize_rpy_rates_near_gimbal_lock(p_w, v, grid=g_w, use_smooth=use_sm, window_s=0.075)
            if had_gl:
                if v_buf is not None: v_buf[:] = v_r
                else: v = v_r
                a = _apply_time_diff_grid(v, g_w, out=a_buf, scratch=grad_scratch_3d)
            om = om_ex if had_gl else _rpy_rates_to_so3_omega_deg_s(p_w, v)
            al = _compute_segmented_derivative(t_w, om, order=1, smooth_staircase=False, window_s=0.075, grid=g_w) if not _fast_all_finite(om) else (smooth_quantized_derivatives(t_w, om, order=1, window_s=0.075, grid=g_w) if (use_sm and not had_gl) else _apply_time_diff_grid(om, g_w))
            vt, at = np.sqrt(np.einsum("ij,ij->i", om, om)), np.sqrt(np.einsum("ij,ij->i", al, al))
        else: vt, at = np.sqrt(np.einsum("ij,ij->i", v, v)), np.sqrt(np.einsum("ij,ij->i", a, a))
        if at_buf is not None: at_buf[:], at = at, at_buf
        return v, vt, a, at, None, None

    def _prep_cart_t_p(self, t_raw, pts, t_xyz, sp):
        p, n = _as_f64_2d(pts, 3), len(t_raw)
        fin_t = n >= 2 and _fast_all_finite(t_raw)
        if fin_t and float(np.min(np.diff(t_raw))) > 1e-9: mono_ok = True
        else:
            mono_ok = False
            if (kd := _strict_monotonic_mask(t_raw)) is not None:
                if t_xyz is None and len(p) == n: p = p[kd]
                t_raw, n, mono_ok = t_raw[kd], int(np.count_nonzero(kd)), True
        return t_raw, (_unwrap_rpy_deg_finite(p) if sp == "rpy" else p), n, mono_ok

    def _plot_aux_cartesian_source(self, target_lines, base_times, pts_src, src_times=None, eff_t_end=None, window_bounds=None, *, tag=None, yb_out=None):
        if not target_lines: return
        try:
            if pts_src is None or base_times is None or len(t_raw := _as_f64_1d(base_times if src_times is None else src_times)) < 2 or len(p_raw := _as_f64_2d(pts_src, 3)) < 2: raise ValueError
            t_raw, (p_raw,), _ = _clip_t_and_aligned(t_raw, eff_t_end, ((p_raw, False),))
            if p_raw is None or len(t_raw) < 2: raise ValueError
            t_raw, p_raw, n_s, mono_ok = self._prep_cart_t_p(t_raw, p_raw, None, sp := self.display_space)
            if n_s < 2 or len(p_raw) < 2: raise ValueError
            gs, ts = (None, t_raw) if (mono_ok and sp in ("xyz", "rpy") and window_bounds is None and tag is not None) else ((g0 := _prepare_time_diff_grid(t_raw)), g0[0])
            if ts is None or (ps := (align_series_to_time(ts, p_raw, cols=3) if len(p_raw) != n_s else p_raw)) is None: raise ValueError
        except (ValueError, TypeError): return self._clear_lines_map(target_lines)
        p_fin = _fast_all_finite(ps)
        ss = self._arc_len_inc(sp, tag if window_bounds is None else None, ps, p_fin=p_fin)
        if window_bounds is not None:
            s0, s1, g0, g1, tr0, tr1 = _compute_window_slice(ts, window_bounds[0], window_bounds[1], pad_grad=2)
            gw, pw, s_sub, aux_tag = _prepare_time_diff_grid(ts[g0:g1]), ps[g0:g1], ss[s0:s1], None
            tw = gw[0]
        else: pw, gw, tw, tr0, tr1, s_sub, aux_tag = ps, gs, ts, 0, n_s, ss, tag
        vw, vtw, aw, atw, v4w, a4w = self._compute_space_kinematics(tw, pw, gw, space=sp, tag=aux_tag, p_fin=(p_fin if window_bounds is None else None))
        self._set_cartesian_lines_data(target_lines, tw[tr0:tr1], pw[tr0:tr1], s_sub, vw[tr0:tr1], vtw[tr0:tr1], aw[tr0:tr1], atw[tr0:tr1], yb_out=yb_out, tag=aux_tag, v4=v4w, a4=a4w)

    @staticmethod
    def _cart_sig(sp_cur, t_raw, p):
        pm, nt = p[len(p) >> 1], len(t_raw)
        return (sp_cur, nt, len(p), float(t_raw[0]), float(t_raw[nt >> 2]), float(t_raw[nt >> 1]), float(t_raw[(3 * nt) >> 2]), float(t_raw[-1]), float(p[0, 0]), float(p[0, 1]), float(p[0, 2]), float(pm[0]), float(pm[1]), float(pm[2]), float(p[-1, 0]), float(p[-1, 1]), float(p[-1, 2]))

    def _prepare_cart_primary(self, t_raw, xyz_pts, t_xyz, sp, *, tag=None):
        use_own_t = t_xyz is not None and len(tx_a := _as_f64_1d(t_xyz)) == len(xyz_pts) and len(tx_a) >= 2
        t_in = tx_a if use_own_t else t_raw
        t_in, p, n, mono_ok = self._prep_cart_t_p(t_in, xyz_pts, None if use_own_t else t_xyz, sp)
        if n < 2 or len(p) < 2: return None
        tsig = self._cart_sig(sp, t_in, p)
        if self._t_cache is not None and len(self._t_cache) >= 4 and self._t_cache[0] == tsig:
            return t_in, self._t_cache[1], None, self._t_cache[2], self._t_cache[3], n
        grid, t = (None, t_in) if (mono_ok and sp in ("xyz", "rpy") and tag is not None) else ((g0 := _prepare_time_diff_grid(t_in)), g0[0])
        if (not use_own_t) and (t_xyz is not None or len(p) != n) and (p := align_series_to_time(t, p, src_times=t_xyz, cols=3, out=self._get_scratch("_p_align_buf", (n, 3)))) is None: return None
        s_arc = self._arc_len_inc(sp, tag, p, p_fin=_fast_all_finite(p)) if tag is not None else _compute_segmented_arc_length(p, out=self._get_scratch("_s_buf", (n,)))
        self._t_cache = (tsig, t, s_arc, p)
        return t_in, t, grid, s_arc, p, n

    def set_data(self, times, xyz_points=None, t_xyz=None, *, preserve_view=False, t_end=None, markers=None, stm_times=None, stm_xyz=None, enc_times=None, enc_xyz=None, calc_times=None, calc_xyz=_UNSET_CALC, xyz_calc=_UNSET_CALC, xyz_stm=None, xyz_enc=None, rpy_calc=_UNSET_CALC, rpy_stm=None, rpy_enc=None, q_calc=None, q_stm=None, q_enc=None, joint_angles=None, t_stm=None, t_enc=None, t_calc=None, **kwargs):
        _mm = kwargs.get("motion_mode") if kwargs.get("motion_mode") is not None else (xyz_points.get("motion_mode") if isinstance(xyz_points, dict) else None)
        if _mm is not None or "motion_mode" in kwargs or (isinstance(xyz_points, dict) and "motion_mode" in xyz_points): self.set_motion_mode_info(_mm)
        q_stm, q_enc = self._decode_step_enc_kwargs(q_stm, q_enc, kwargs)
        eff_t_end, exp_none = self._resolve_eff_t_end(t_end), (calc_xyz is None or xyz_calc is None) and calc_xyz in (self._UNSET_CALC, None) and xyz_calc in (self._UNSET_CALC, None)
        calc_xyz, xyz_calc, rpy_calc = (None if v is self._UNSET_CALC else v for v in (calc_xyz, xyz_calc, rpy_calc))
        q_calc = joint_angles if q_calc is None else q_calc
        multi_mode, dict_had_calc = bool(isinstance(xyz_points, dict) or exp_none or any(x is not None for x in (calc_xyz, xyz_calc, stm_xyz, xyz_stm, enc_xyz, xyz_enc, rpy_calc, rpy_stm, rpy_enc, q_calc, q_stm, q_enc))), False
        if isinstance(xyz_points, dict):
            dp, dict_had_calc = xyz_points, ("calc" in xyz_points or "cmd" in xyz_points)
            if calc_xyz is None and xyz_calc is None: calc_xyz = dp.get("calc") if dp.get("calc") is not None else dp.get("cmd")
            stm_xyz, enc_xyz = (dp.get("stm") if (stm_xyz is None and xyz_stm is None) else stm_xyz), (dp.get("enc") if (enc_xyz is None and xyz_enc is None) else enc_xyz)
            rpy_calc, rpy_stm, rpy_enc = (dp.get(k) if v is None else v for k, v in (("rpy_calc", rpy_calc), ("rpy_stm", rpy_stm), ("rpy_enc", rpy_enc)))
            q_calc, q_stm, q_enc, xyz_points = ((dp.get("q_calc") if dp.get("q_calc") is not None else dp.get("joint_angles")) if q_calc is None else q_calc), (dp.get("q_stm") if q_stm is None else q_stm), (dp.get("q_enc") if q_enc is None else q_enc), None
        ec, es, ee, sp = (calc_xyz if calc_xyz is not None else xyz_calc), (stm_xyz if stm_xyz is not None else xyz_stm), (enc_xyz if enc_xyz is not None else xyz_enc), self.display_space
        if sp != "rpy":
            ec = _joints_to_tcp_xyz_safe(q_calc) if (ec is None and xyz_points is None and q_calc is not None and not exp_none) else ec
            es, ee = (_joints_to_tcp_xyz_safe(q_stm) if (es is None and q_stm is not None) else es), (_joints_to_tcp_xyz_safe(q_enc) if (ee is None and q_enc is not None) else ee)
        sc_xyz, ss_xyz, se_xyz = (ec if ec is not None else xyz_points), es, ee
        if sp == "rpy": xyz_points, ec, es, ee = (rc := self._resolve_rpy_source(rpy_calc, q_calc)), rc, self._resolve_rpy_source(rpy_stm, q_stm), self._resolve_rpy_source(rpy_enc, q_enc)
        ect, est, eet = (calc_times if calc_times is not None else t_calc), (stm_times if stm_times is not None else t_stm), (enc_times if enc_times is not None else t_enc)
        if multi_mode and sp != "rpy":
            if ec is not None: xyz_points, t_xyz = ec, (ect if t_xyz is None and ect is not None else t_xyz)
            elif xyz_points is not None and not dict_had_calc and not exp_none: ec = xyz_points
            else: xyz_points = ec = None
        elif sp == "rpy" and ec is not None and t_xyz is None and ect is not None: t_xyz = ect
        if times is None or (xyz_points is None and es is None and ee is None and not (sp == "rpy" and any(x is not None for x in (sc_xyz, ss_xyz, se_xyz, rpy_calc, rpy_stm, rpy_enc, q_calc, q_stm, q_enc)))): return self.clear()
        t_raw, (xyz_points, sc_xyz, es, ss_xyz, ee, se_xyz), ((t_xyz, xyz_points), (est, es), (eet, ee)) = self._clip_stream_inputs(_as_f64_1d(times), eff_t_end, ((xyz_points, t_xyz is not None), (sc_xyz, t_xyz is not None), (es, est is not None), (ss_xyz, est is not None), (ee, eet is not None), (se_xyz, eet is not None)), ((t_xyz, xyz_points), (est, es), (eet, ee)), 3)
        self._last_data, self._last_t_xyz = (t_raw, sc_xyz if sp == "rpy" else xyz_points), t_xyz
        self._last_extra_sources = {"stm_xyz": ss_xyz, "stm_times": est, "enc_xyz": se_xyz, "enc_times": eet, "calc_xyz": sc_xyz, "calc_times": ect, "rpy_calc": rpy_calc, "rpy_stm": rpy_stm, "rpy_enc": rpy_enc, "q_calc": q_calc, "q_stm": q_stm, "q_enc": q_enc, "t_end": eff_t_end, "multi_mode": multi_mode}
        self._last_multi_data = dict(self._last_extra_sources)
        if self._custom_time_window is not None: return self.set_time_window(*self._custom_time_window)
        tb_busy = bool(self.toolbar is not None and getattr(self.toolbar, "mode", ""))
        view_locked = bool(preserve_view or tb_busy or self._user_view_locked)
        if xyz_points is None or len(t_raw) < 2 or len(_as_f64_2d(xyz_points, 3)) < 2:
            if xyz_points is not None or (len(t_raw) < 2 and es is None and ee is None): self._t_cache = None
            self._clear_lines_map(self.lines)
            for lm_a, pa_a, ta_a in ((self.stm_lines, es, est), (self.enc_lines, ee, eet)): self._plot_aux_cartesian_source(lm_a, t_raw, pa_a, src_times=ta_a, eff_t_end=eff_t_end)
            if xyz_points is None and not view_locked and len(t_raw) >= 2:
                self._apply_visible_limits_loop(*_compute_time_xlim(t_raw[0], t_raw[-1], eff_t_end), self._get_min_y_span, check_any_vis=True, fallback_autoscale=True)
            elif not view_locked or xyz_points is not None: self._set_empty_xlim(eff_t_end)
            self._invalidate_fast_blit()
            return self._draw_idle()
        if (prep := self._prepare_cart_primary(t_raw, xyz_points, t_xyz, sp, tag="calc")) is None: return
        _t_c_in, t, grid, s_arc, p, n = prep
        csig, prev_csig = (self._t_cache[0] if self._t_cache is not None else None, tuple(self.table_visible[k] for k in self.tables), tuple(tuple(self.single_line_visible[k].values()) for k in self.tables)), self._last_calc_sig
        if not self._chrome_dirty and csig == prev_csig and self._last_calc_t_pl is not None:
            yb, t_pl = dict(self._calc_yb), self._last_calc_t_pl
        else:
            if prev_csig is not None and csig != prev_csig and self.fast_caches:
                self._promote_fc_lines((fc, self.lines[tbl_fc].values()) for tbl_fc, fc in zip(self.tables, self.fast_caches))
            yb = {}
            v, vt, a, at, v4, a4 = self._compute_space_kinematics(t, p, grid, space=sp, v_buf=self._get_scratch("_v_buf", (n, 3)), a_buf=self._get_scratch("_a_buf", (n, 3)), at_buf=self._get_scratch("_at_buf", (n,)), grad_scratch_3d=(self._get_scratch("_grad_scratch_3d", (n - 2, 3)) if (grid is not None and not grid[1] and n > 2) else None), tag="calc")
            t_pl = self._set_cartesian_lines_data(self.lines, t, p, s_arc, v, vt, a, at, yb_out=yb, tag="calc", v4=v4, a4=a4)
            self._last_calc_sig, self._calc_yb, self._last_calc_t_pl = csig, dict(yb), t_pl
        for tg_a, lm_a, pa_a, ta_a in (("stm", self.stm_lines, es, est), ("enc", self.enc_lines, ee, eet)): self._plot_aux_cartesian_source(lm_a, t_raw, pa_a, src_times=ta_a, eff_t_end=eff_t_end, tag=tg_a, yb_out=yb)
        t_lo_x, t_hi_x = (min(float(t_pl[0]), float(t_raw[0])), max(float(t_pl[-1]), float(t_raw[-1]))) if len(t_raw) >= 2 else (float(t_pl[0]), float(t_pl[-1]))
        limits_changed = self._apply_visible_limits_loop(*_compute_time_xlim(t_lo_x, t_hi_x, eff_t_end), self._get_min_y_span, check_any_vis=True, fallback_autoscale=True, y_bounds=(yb or None)) if not view_locked else False
        if self.canvas is not None:
            self._ensure_fast_caches()
            self._finish_set_data_draw(limits_changed, tb_busy, self._render_fast_blit_3axes)

    def _build_csv_export(self):
        t, pts = self._last_data
        ex, sp = self._last_extra_sources or {}, self.display_space
        if (is_rpy := (sp == "rpy")): pts = self._resolve_rpy_source(ex.get("rpy_calc"), ex.get("q_calc"))
        if pts is None or len(t_raw := _as_f64_1d(t)) == 0 or len(p := _as_f64_2d(pts, 3)) == 0: return None
        p, ts, t_xyz = (_unwrap_rpy_deg_finite(p) if is_rpy else p), _sanitize_monotonic_time(t_raw), getattr(self, "_last_t_xyz", None)
        if (t_xyz is not None or len(t_raw) != len(p)) and (len(ts) < 2 or len(p) < 2 or (p := align_series_to_time(ts, p, src_times=t_xyz, cols=3)) is None): return None
        s_arc = _compute_segmented_arc_length(p).reshape((-1, 1)) if len(p) > 1 else np.zeros((1, 1))
        v, vt, a, at = (self._compute_space_kinematics((ge := _prepare_time_diff_grid(ts))[0], p, ge, space=sp)[:4] if len(p) >= 3 else (np.zeros_like(p), np.zeros(len(p)), np.zeros_like(p), np.zeros(len(p))))
        hdr = ["time_s", *(["roll_deg", "pitch_deg", "yaw_deg", "theta_arc_deg", "droll_deg_s", "dpitch_deg_s", "dyaw_deg_s", "omega_rpy_deg_s", "ddroll_deg_s2", "ddpitch_deg_s2", "ddyaw_deg_s2", "alpha_rpy_deg_s2"] if is_rpy else ["x_mm", "y_mm", "z_mm", "s_mm", "vx_mm_s", "vy_mm_s", "vz_mm_s", "vt_mm_s", "ax_mm_s2", "ay_mm_s2", "az_mm_s2", "at_mm_s2"])]
        return hdr, np.hstack([ts.reshape((-1, 1)), p, s_arc, v, vt.reshape((-1, 1)), a, at.reshape((-1, 1))])

    def _render_time_window_data(self, lo, eff_hi, eff_end):
        ex, (times, xyz_pts), sp, t_xyz = (self._last_extra_sources or {}), self._last_data, self.display_space, getattr(self, "_last_t_xyz", None)
        if sp == "rpy": xyz_pts = self._resolve_rpy_source(ex.get("rpy_calc"), ex.get("q_calc"))
        t_raw, (xyz_pts,), _ = _clip_t_and_aligned(_as_f64_1d(times), eff_end, ((xyz_pts, t_xyz is not None),))
        if xyz_pts is None or (prep := self._prepare_cart_primary(t_raw, xyz_pts, t_xyz, sp)) is None or (sl := _compute_window_slice(prep[1], lo, eff_hi, eff_limit=eff_end, pad_grad=2)) is None:
            self._clear_lines_map(self.lines)
        else:
            _, t, _, s_arc, p, _ = prep
            s0, s1, g0, g1, tr0, tr1 = sl
            p_pad, gs = p[g0:g1], _prepare_time_diff_grid(t[g0:g1])
            vp, vtp, ap, atp, _, _ = self._compute_space_kinematics(gs[0], p_pad, gs, space=sp, v_buf=self._get_scratch("_win_v_buf", (len(p_pad), 3)), a_buf=self._get_scratch("_win_a_buf", (len(p_pad), 3)))
            self._set_cartesian_lines_data(self.lines, gs[0][tr0:tr1], p_pad[tr0:tr1], s_arc[s0:s1], vp[tr0:tr1], vtp[tr0:tr1], ap[tr0:tr1], atp[tr0:tr1], update_axes_vis=True)
        for lmap, rk, qk, xk, tk_k in ((self.stm_lines, "rpy_stm", "q_stm", "stm_xyz", "stm_times"), (self.enc_lines, "rpy_enc", "q_enc", "enc_xyz", "enc_times")):
            self._plot_aux_cartesian_source(lmap, t_raw, (self._resolve_rpy_source(ex.get(rk), ex.get(qk)) if sp == "rpy" else ex.get(xk)), src_times=ex.get(tk_k), eff_t_end=eff_end, window_bounds=(lo, eff_hi))

_RMS_SCRATCH_CAP, _RMS_SCRATCH_CMD, _RMS_SCRATCH_ACT, _RMS_SCRATCH_ERR, _RMS_SCRATCH_FIN = 512, None, None, None, None

def _ensure_rms_scratch(rows):
    global _RMS_SCRATCH_CAP, _RMS_SCRATCH_CMD, _RMS_SCRATCH_ACT, _RMS_SCRATCH_ERR, _RMS_SCRATCH_FIN
    if (need := max(int(rows), _RMS_SCRATCH_CAP)) > (len(_RMS_SCRATCH_ERR) if _RMS_SCRATCH_ERR is not None else -1):
        _RMS_SCRATCH_CAP = max(need, 512)
        _RMS_SCRATCH_CMD, _RMS_SCRATCH_ACT, _RMS_SCRATCH_ERR = (np.empty((_RMS_SCRATCH_CAP, 6), dtype=np.float64) for _ in range(3))
        _RMS_SCRATCH_FIN = np.empty((_RMS_SCRATCH_CAP, 6), dtype=bool)
    return _RMS_SCRATCH_CMD, _RMS_SCRATCH_ACT, _RMS_SCRATCH_ERR, _RMS_SCRATCH_FIN

def _rms_and_peak_from_err_buf(err_view, fin_buf=None):
    if err_view.size == 0: return (0.0, 0.0)
    if _fast_all_finite(err_view): cnt = err_view.size
    else:
        fin_v = fin_buf if (fin_buf is not None and fin_buf.shape == err_view.shape) else _ensure_rms_scratch(len(err_view))[3][:len(err_view)]
        np.isfinite(err_view, out=fin_v)
        if (cnt := int(np.count_nonzero(fin_v))) == 0: return (0.0, 0.0)
        np.logical_not(fin_v, out=fin_v)
        np.copyto(err_view, 0.0, where=fin_v)
    rms_deg = math.sqrt(float(np.einsum("ij,ij->", err_view, err_view)) / float(cnt))
    np.abs(err_view, out=err_view)
    return (rms_deg, float(err_view.max()))

def _eval_hist_segs_rms(segs, w, has_pln):
    cs, acs, es, fs = _ensure_rms_scratch(w)
    rv, av, ev, fv = cs[:w], acs[:w], es[:w], fs[:w]
    for d0, d1, sl in segs:
        av[d0:d1, :] = sl[:, 1:7]
        np.copyto(rv[d0:d1], sl[:, 7:13])
        if has_pln:
            np.isfinite(pln_s := sl[:, 13:19], out=fv[d0:d1])
            if int(np.count_nonzero(fv[d0:d1])) > 0: np.copyto(rv[d0:d1], pln_s, where=fv[d0:d1])
    np.subtract(av, rv, out=ev)
    if not _fast_all_finite(ev) and has_pln:
        np.isfinite(ev, out=fv)
        if int(np.count_nonzero(fv)) == 0:
            for d0, d1, sl in segs: np.subtract(sl[:, 7:13], sl[:, 13:19], out=ev[d0:d1])
    return _rms_and_peak_from_err_buf(ev, fv)

def compute_tracking_rms_deg(q_cmd_or_hist=None, q_act_deg=None, window: int = 200) -> tuple[float, float]:
    """Compute (rms_deg, peak_abs_deg) over the latest `window` 6-DOF samples with 0 extra allocations."""
    if q_cmd_or_hist is None: return (0.0, 0.0)
    if q_act_deg is None and hasattr(q_cmd_or_hist, "compute_tracking_rms_deg"): return q_cmd_or_hist.compute_tracking_rms_deg(window=window)
    w_req = 200 if window is None else max(1, int(window))
    if q_act_deg is not None:
        ca, aa = (a.reshape((1, 6)) if (a.ndim == 1 and a.size == 6) else a for a in (_as_f64(q_cmd_or_hist), _as_f64(q_act_deg)))
        if ca.ndim != 2 or aa.ndim != 2 or ca.shape[1] < 6 or aa.shape[1] < 6 or (n := min(len(ca), len(aa))) <= 0: return (0.0, 0.0)
        w = min(n, w_req)
        _, _, es, fs = _ensure_rms_scratch(w)
        np.subtract(aa[n - w:n, :6], ca[n - w:n, :6], out=es[:w])
        return _rms_and_peak_from_err_buf(es[:w], fs[:w])
    rarr, rcnt, rhead = (getattr(q_cmd_or_hist, a, None) for a in ("_arr", "_count", "_head"))
    if rarr is not None and rcnt is not None and rhead is not None:
        if (cnt := int(rcnt)) <= 0 or rarr.ndim != 2 or rarr.shape[1] < 13: return (0.0, 0.0)
        w, head, cap = min(cnt, w_req), int(rhead), len(rarr)
        segs = ((0, w, rarr[head - w:head]),) if head >= w else (((0, w - head, rarr[cap - (w - head):cap]), (w - head, w, rarr[:head])) if head > 0 else ((0, w, rarr[cap - w:cap]),))
        return _eval_hist_segs_rms(segs, w, rarr.shape[1] >= 19)
    if isinstance(q_cmd_or_hist, np.ndarray) and q_cmd_or_hist.ndim == 2 and q_cmd_or_hist.shape[1] >= 13 and len(q_cmd_or_hist) > 0:
        return _eval_hist_segs_rms(((0, w := min(len(q_cmd_or_hist), w_req), q_cmd_or_hist[-w:]),), w, q_cmd_or_hist.shape[1] >= 19)
    return (0.0, 0.0)

def _ring_alloc_slot(obj, first_attr: str, specs, cap: int, buf_cap: int, head_a: str, cnt_a: str, extra_arr=None) -> int:
    if getattr(obj, first_attr) is None:
        for attr, _, cols in specs: setattr(obj, attr, np.empty((buf_cap, cols) if cols else buf_cap, dtype=np.float64))
    h, c = getattr(obj, head_a), getattr(obj, cnt_a)
    if c >= cap: h, c = h + 1, c - 1
    setattr(obj, head_a, h)
    setattr(obj, cnt_a, c)
    if h + c >= buf_cap and h > 0:
        if c > 0:
            for attr, _, _ in specs:
                arr = getattr(obj, attr)
                arr[:c] = arr[h:h + c]
            if extra_arr is not None: extra_arr[:c] = extra_arr[h:h + c]
        setattr(obj, head_a, 0)
    return getattr(obj, head_a) + getattr(obj, cnt_a)

def _ring_slice_specs(obj, specs, head: int, cnt: int, copy: bool) -> dict:
    return {k: (np.empty((0, c) if c else 0, dtype=np.float64) if ((arr := getattr(obj, a)) is None or cnt <= 0) else (np.ascontiguousarray(arr[head:head + cnt].copy()) if copy else arr[head:head + cnt])) for a, k, c in specs}

def _ring_mm_tracker(mm_map: dict, key: str, arr, seq0: int, seq1: int, cap: int, dirty_tail_rows: int = 0, dirty_head_rows: int = 0):
    if arr is None or len(arr) == 0: return None
    cols = arr.shape[1] if arr.ndim == 2 else 1
    if (mm := mm_map.get(key)) is None or mm._cols != cols: mm = mm_map[key] = _FastChunkMinMax(cols, max_samples=cap + 256)
    if len(arr) == (seq1 - seq0): mm.update(arr, seq0, seq1, dirty_tail_rows=dirty_tail_rows, dirty_head_rows=dirty_head_rows)
    return mm

class LqrVibTelemetryRing:
    """Zero-allocation sliding float64 ring buffer for live Deep-LQR & Vibration FFT telemetry."""
    _LQR_ARR = (("_t", "t_s", 0), ("_tau", "tau_nm", 6), ("_d_hat", "d_hat_nm", 6), ("_enc_err", "enc_err_deg", 6), ("_w_trim", "w_trim_deg_s", 6), ("_vib_rms", "vib_rms_deg", 6), ("_wcet", "wcet_us", 0))
    _SE_ARR = (("_t_step_enc", "t_step_enc", 0), ("_q_step", "q_step_deg", 6), ("_q_enc", "q_enc_deg", 6))
    __slots__ = ("_cap", "_buf_cap", "_se_cap", "_se_buf_cap", "_buf_head", "_count", "_se_buf_head", "_se_count", "_lqr_write_n", "_se_write_n", "_lqr_total_written", "_se_total_written", "_t", "_tau", "_d_hat", "_enc_err", "_w_trim", "_vib_rms", "_wcet", "_t_step_enc", "_q_step", "_q_enc", "_mm_map")

    def __init__(self, capacity: int = 8192, step_enc_capacity: int = 2048):
        self._cap, self._se_cap = max(16, int(capacity)), max(256, min(2048, int(step_enc_capacity)))
        self._buf_cap, self._se_buf_cap = self._cap + min(max(256, self._cap // 4), 4096), self._se_cap + min(max(256, self._se_cap // 4), 1024)
        self._buf_head = self._count = self._se_buf_head = self._se_count = self._lqr_write_n = self._se_write_n = self._lqr_total_written = self._se_total_written = 0
        self._t = self._tau = self._d_hat = self._enc_err = self._w_trim = self._vib_rms = self._wcet = self._t_step_enc = self._q_step = self._q_enc = None
        self._mm_map = {}

    capacity, lqr_count, step_enc_count = property(lambda self: self._cap), property(lambda self: self._count), property(lambda self: self._se_count)
    _head, _se_head = property(lambda self: self._lqr_write_n % self._cap), property(lambda self: self._se_write_n % self._se_cap)
    def __len__(self) -> int: return self._count if self._count > 0 else self._se_count

    def clear(self) -> None:
        self._buf_head = self._count = self._se_buf_head = self._se_count = self._lqr_write_n = self._se_write_n = 0
        self._lqr_total_written, self._se_total_written = self._lqr_total_written + 1, self._se_total_written + 1
        self._mm_map.clear()

    @staticmethod
    def _write_6(buf, idx: int, val) -> None:
        if val is None or isinstance(val, (int, float)): buf[idx, :] = 0.0 if val is None else float(val)
        elif (nv := len(val)) >= 6: buf[idx, :] = val[:6]
        else:
            buf[idx, :] = 0.0
            if nv > 0: buf[idx, :nv] = val

    def push_lqr_diag(self, t_s: float, tau_nm, d_hat_nm, enc_err_deg, w_trim_deg_s, vib_rms_deg, wcet_us: float = 0.0) -> None:
        i = _ring_alloc_slot(self, "_t", self._LQR_ARR, self._cap, self._buf_cap, "_buf_head", "_count")
        self._t[i], self._wcet[i] = float(t_s), float(wcet_us or 0.0)
        for buf, v in ((self._tau, tau_nm), (self._d_hat, d_hat_nm), (self._enc_err, enc_err_deg), (self._w_trim, w_trim_deg_s), (self._vib_rms, vib_rms_deg)): self._write_6(buf, i, v)
        self._count, self._lqr_write_n, self._lqr_total_written = self._count + 1, self._lqr_write_n + 1, self._lqr_total_written + 1

    def push_step_enc(self, t_s: float, q_step_deg, q_enc_deg) -> None:
        i = _ring_alloc_slot(self, "_q_step", self._SE_ARR, self._se_cap, self._se_buf_cap, "_se_buf_head", "_se_count")
        self._t_step_enc[i] = float(t_s)
        for buf, v in ((self._q_step, q_step_deg), (self._q_enc, q_enc_deg)): self._write_6(buf, i, v)
        self._se_count, self._se_write_n, self._se_total_written = self._se_count + 1, self._se_write_n + 1, self._se_total_written + 1

    snapshot = lambda self, *, copy=True: {**_ring_slice_specs(self, self._LQR_ARR, self._buf_head, self._count, copy), **_ring_slice_specs(self, self._SE_ARR, self._se_buf_head, self._se_count, copy)}
    get_minmax_tracker = lambda self, key, arr: _ring_mm_tracker(self._mm_map, key, arr, self._lqr_total_written - self._count, self._lqr_total_written, self._cap) if (self._count > 0 and arr is not None and len(arr) == self._count) else None

    def compute_live_fft(self, fn1_hz: float = 12.252, fn2_hz: float = 14.539, fn3_hz: float = 16.60) -> dict:
        if (sc := self._se_count) < 16 or self._q_step is None or self._q_enc is None: return {}
        sh, (fn1, fn2, fn3) = self._se_buf_head, (float(fn1_hz), float(fn2_hz), float(fn3_hz))
        from . import vibration_shaper as _vs
        res = _vs.compute_vibration_fft_rms(self._t_step_enc[sh:sh + sc], self._q_step[sh:sh + sc], self._q_enc[sh:sh + sc], fn1_hz=fn1, fn2_hz=fn2, fn3_hz=fn3)
        return ({**res, "fn1_hz": fn1, "fn2_hz": fn2, "fn3_hz": fn3} if (isinstance(res, dict) and res) else {})

class LiveChartRing:
    """B2-PY-02: Zero-copy contiguous NumPy sliding ring thay thế list-of-tuples _live_chart_history (<0.05ms @ 30k)."""
    _ARR_SPECS = (("_t", "t", 0), ("_q_step", "q_step", 6), ("_q_enc", "q_enc", 6), ("_xyz_step", "xyz_step", 3), ("_rpy_step", "rpy_step", 3), ("_xyz_enc", "xyz_enc", 3), ("_rpy_enc", "rpy_enc", 3), ("_rpy_step_unw", "rpy_step_unwrapped", 3), ("_rpy_enc_unw", "rpy_enc_unwrapped", 3))
    __slots__ = ("_cap", "_buf_cap", "_head", "_count", "_rev", "_write_seq", "_t", "_q_step", "_q_enc", "_xyz_step", "_rpy_step", "_xyz_enc", "_rpy_enc", "_rpy_step_unw", "_rpy_enc_unw", "_prev_rs", "_prev_rs_u", "_has_rs", "_prev_re", "_prev_re_u", "_has_re", "_qty_cache", "_qty_cache_rev", "_qt_map", "_drv_map", "_mm_map", "_err_buf", "_err_seq0", "_err_seq1")

    def __init__(self, capacity: int = 30000):
        cap = max(16, int(capacity))
        self._cap, self._buf_cap, self._head, self._count, self._rev, self._write_seq = cap, cap + min(max(256, cap // 4), 8192), 0, 0, 0, 0
        self._t = self._q_step = self._q_enc = self._xyz_step = self._rpy_step = self._xyz_enc = self._rpy_enc = self._rpy_step_unw = self._rpy_enc_unw = self._err_buf = None
        self._prev_rs, self._prev_rs_u, self._has_rs, self._prev_re, self._prev_re_u, self._has_re = [0.0] * 3, [0.0] * 3, [False] * 3, [0.0] * 3, [0.0] * 3, [False] * 3
        self._qty_cache, self._qty_cache_rev, self._qt_map, self._drv_map, self._mm_map, self._err_seq0, self._err_seq1 = {}, -1, {}, {}, {}, 0, 0

    seq_range, capacity = property(lambda self: (self._write_seq - self._count, self._write_seq)), property(lambda self: self._cap)
    def __len__(self) -> int: return self._count
    def __bool__(self) -> bool: return self._count > 0
    def get_quant_tracker(self, name: str, cols: int = 6): return self._qt_map.setdefault(name, _ChunkQuantTracker(cols))

    def get_deriv_qty(self, src_name: str, order: int = 1, *, smooth_staircase: bool = True, with_norm: bool = False):
        if self._t is None or self._count <= 0: return None
        s, e = self._head, self._head + self._count
        q_v = getattr(self, f"_{src_name}")[s:e]
        cols, (seq0, seq1) = q_v.shape[1], self.seq_range
        return self._drv_map.setdefault((src_name, bool(with_norm)), _IncDerivRing(cols, with_norm=with_norm, capacity=self._cap)).update(self._t[s:e], q_v, order=order, smooth_staircase=smooth_staircase, quant_tracker=(self.get_quant_tracker(src_name, cols) if smooth_staircase else None), seq0=seq0, seq1=seq1, short_fill=(0.0 if with_norm else np.nan))

    def get_deriv_and_minmax(self, src_name: str, order: int, mm_key: str, *, smooth_staircase: bool = True, with_norm: bool = False):
        if (arr := self.get_deriv_qty(src_name, order, smooth_staircase=smooth_staircase, with_norm=with_norm)) is None: return None, None
        dr = self._drv_map.get((src_name, bool(with_norm)))
        dt_r, dh_r = dr.consume_dirty(order) if dr is not None else (len(arr), 0)
        return arr, self.get_minmax_tracker(mm_key, arr, dirty_tail_rows=dt_r, dirty_head_rows=dh_r)

    def get_err_arrays(self):
        if self._t is None or self._count <= 0: return None, None, None
        s, e, n, (seq0, seq1) = self._head, self._head + self._count, self._count, self.seq_range
        qs, qe = self._q_step[s:e], self._q_enc[s:e]
        if self._err_buf is None or len(self._err_buf) < self._buf_cap: self._err_buf, self._err_seq0, self._err_seq1 = np.empty((self._buf_cap, 6), dtype=np.float64), -1, -1
        eb = self._err_buf
        with np.errstate(invalid="ignore"):
            if self._err_seq0 == seq0 and seq0 >= 0 and seq1 >= self._err_seq1 and 0 <= (nk := self._err_seq1 - seq0) <= n and s + n <= len(eb):
                if n > nk: np.subtract(qs[nk:], qe[nk:], out=eb[s + nk:s + n])
            else: np.subtract(qs, qe, out=eb[s:e])
        self._err_seq0, self._err_seq1 = seq0, seq1
        return self._t[s:e], eb[s:e], self.get_minmax_tracker("err", eb[s:e])

    def get_minmax_tracker(self, key: str, arr, *, dirty_tail_rows: int = 0, dirty_head_rows: int = 0):
        return _ring_mm_tracker(self._mm_map, key, arr, self._write_seq - self._count, self._write_seq, self._cap, dirty_tail_rows, dirty_head_rows)

    def get_cached_qty(self, key, compute_fn):
        if self._qty_cache_rev != self._rev:
            self._qty_cache.clear()
            self._qty_cache_rev = self._rev
        if key not in self._qty_cache:
            if len(self._qty_cache) >= 8: self._qty_cache.clear()
            self._qty_cache[key] = compute_fn()
        return self._qty_cache[key]

    def clear(self) -> None:
        self._head = self._count = 0
        self._has_rs[:], self._has_re[:] = (False, False, False), (False, False, False)
        self._rev, self._write_seq, self._err_seq0, self._err_seq1 = self._rev + 1, self._write_seq + 1, -1, -1
        for m in (self._qt_map, self._drv_map, self._mm_map): m.clear()

    @staticmethod
    def _write_rpy_unw(raw_dst, unw_dst, idx: int, vals, prev_r, prev_u, has_p) -> None:
        if vals is None:
            raw_dst[idx, :] = unw_dst[idx, :] = np.nan
            has_p[:] = (False, False, False)
            return
        for c in range(3):
            raw_dst[idx, c] = v = float(vals[c])
            if math.isfinite(v):
                u = (prev_u[c] + (180.0 if ((ddm := ((dd := v - prev_r[c]) + 180.0) % 360.0 - 180.0) == -180.0 and dd > 0.0) else ddm)) if has_p[c] else v
                has_p[c], prev_r[c], prev_u[c], unw_dst[idx, c] = True, v, u, u
            else: unw_dst[idx, c], has_p[c] = np.nan, False

    def push(self, t_rel, q_step, q_enc=None, xyz_step=None, rpy_step=None, xyz_enc=None, rpy_enc=None) -> None:
        idx = _ring_alloc_slot(self, "_t", self._ARR_SPECS, self._cap, self._buf_cap, "_head", "_count", self._err_buf if (self._err_buf is not None and self._err_seq0 >= 0) else None)
        self._t[idx] = float(t_rel)
        for dst, v, w in ((self._q_step, q_step, 6), (self._q_enc, q_step if q_enc is None else q_enc, 6), (self._xyz_step, xyz_step, 3), (self._xyz_enc, xyz_enc, 3)):
            if v is None: dst[idx, :] = np.nan
            else:
                for j in range(w): dst[idx, j] = float(v[j])
        self._write_rpy_unw(self._rpy_step, self._rpy_step_unw, idx, rpy_step, self._prev_rs, self._prev_rs_u, self._has_rs)
        self._write_rpy_unw(self._rpy_enc, self._rpy_enc_unw, idx, rpy_enc, self._prev_re, self._prev_re_u, self._has_re)
        self._count, self._rev, self._write_seq = self._count + 1, self._rev + 1, self._write_seq + 1

    def append(self, sample) -> None:
        if len(sample) < 7: raise ValueError(f"LiveChartRing.append yêu cầu bộ 7 phần tử, nhận {len(sample)}")
        self.push(*sample[:7])

    extend = lambda self, samples: [self.append(item) for item in samples] and None
    _row_tuple = lambda self, ai: (float(self._t[ai]), tuple(self._q_step[ai].tolist()), tuple(self._q_enc[ai].tolist()), tuple(self._xyz_step[ai].tolist()), tuple(self._rpy_step[ai].tolist()), tuple(self._xyz_enc[ai].tolist()), tuple(self._rpy_enc[ai].tolist()))

    def __getitem__(self, idx):
        if isinstance(idx, slice): return [self._row_tuple(self._head + i) for i in range(*idx.indices(self._count))]
        if not (0 <= (i := int(idx) + (self._count if int(idx) < 0 else 0)) < self._count): raise IndexError("LiveChartRing index out of range")
        return self._row_tuple(self._head + i)

    def __delitem__(self, idx) -> None:
        if not (isinstance(idx, slice) and idx.step in (None, 1) and idx.start in (None, 0)): raise NotImplementedError("LiveChartRing chỉ hỗ trợ xóa tiền tố del ring[:k]")
        if (stop := self._count if idx.stop is None else max(0, min(self._count, int(idx.stop) + (self._count if int(idx.stop) < 0 else 0)))) > 0:
            self._head, self._count = self._head + stop, self._count - stop
            self.clear() if self._count == 0 else setattr(self, "_rev", self._rev + 1)

    __iter__ = lambda self: (self._row_tuple(self._head + k) for k in range(self._count))
    to_arrays = snapshot_arrays = lambda self, *, copy=False: _ring_slice_specs(self, self._ARR_SPECS, self._head, self._count, copy)

def __getattr__(name):
    if name == "_SPEED_HEATMAP_LUT_256": return globals().setdefault(name, _get_speed_heatmap_lut())
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
