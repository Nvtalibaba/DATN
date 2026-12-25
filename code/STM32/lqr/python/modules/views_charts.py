# v514
"""Interactive 2D/multi-mode charts, MATLAB data cursor, and telemetry graph windows (split from views.py)."""
from contextlib import suppress
import math
import time
from .views import (FastBlitAxisCache, Figure, _LazyNumpy, _LazyTk, _LazyTtk, _attach_poll_close, _bind_guarded_hotkeys, _deactivate_toolbar_mode, _embed_mpl_canvas_toolbar, _ensure_mpl_vn_fonts, _ensure_views_ui_theme, _export_figure_png, _export_table_csv, _is_shift_event, _make_toplevel_shell, _pack_seg, _pack_w, _set_win_attrs, _tk_alive, attach_unified_view_controls,)
tk, ttk, np = _LazyTk(globals()), _LazyTtk(globals()), _LazyNumpy(globals())
_RATE_UNIT_MAP = {"°": "°/s", "độ": "°/s", "°/s": "°/s²", "°/s²": "°/s³", "mm": "mm/s", "mm/s": "mm/s²", "mm/s²": "mm/s³"}
_STD_3LINES = (("plan", "Tính toán", "Tính toán", "#0284C7", 1.85, "-"), ("step", "STEP", "_nolegend_", "#059669", 1.65, "--"), ("enc", "Encoder", "Encoder", "#EA580C", 1.65, ":"))
_STD_2LINES = (_STD_3LINES[0], _STD_3LINES[2])
_SERIES_GROUP_MAP = {"Mô-men & Trim LQR (N·m)": ("lqr", (("plan", "τ LQR", "#1d4ed8"), ("step", "d̂ DOB", "#1d4ed8"), ("enc", "w_trim", "#1d4ed8"), ("legend", "Chú thích", "#1d4ed8"))), "Sai số Encoder & DOB (°)": ("enc_dob", (("plan", None, "#1d4ed8"), ("step", "Sai số Enc", "#1d4ed8"), ("enc", "Rung RMS", "#1d4ed8"), ("legend", "Chú thích", "#1d4ed8"))), "Phổ Dao động FFT (Hz)": ("fft", (("plan", "Biên độ FFT", "#1d4ed8"), ("step", None, "#1d4ed8"), ("enc", None, "#1d4ed8"), ("legend", "Chú thích", "#1d4ed8"))), "Sai số bám (°)": ("tracking_err", (("plan", None, "#1d4ed8"), ("step", "Sai số Tính toán−ENC", "#1d4ed8"), ("enc", None, "#1d4ed8"), ("legend", "Chú thích", "#1d4ed8"))),}
_DEFAULT_SERIES_GROUP = ("kinematics", (("plan", "Tính toán", "#1d4ed8"), ("step", None, "#1d4ed8"), ("enc", "Encoder", "#1d4ed8"), ("legend", "Chú thích", "#1d4ed8")))
_CTX_MODE_ITEMS = {"Sai số bám (°)": ((("err", "Sai số Tính toán − ENC"),), "Hiện đường sai số"), "Mô-men & Trim LQR (N·m)": ((("plan", "τ LQR (N·m)"), ("step", "d̂ DOB (N·m)"), ("enc", "w_trim (°/s)")), "Hiện cả 3 đường LQR"), "Sai số Encoder & DOB (°)": ((("step", "Sai số Enc (°)"), ("enc", "Rung RMS (°)")), "Hiện cả 2 đường"), "Phổ Dao động FFT (Hz)": ((("plan", "Biên độ FFT (°)"),), "Hiện đường FFT"),}
_CART_COMPS = {True: {"vi_tri": {"x": "Roll", "y": "Pitch", "z": "Yaw", "tangential": "Tổng góc"}, "van_toc": {"x": "dRoll/dt", "y": "dPitch/dt", "z": "dYaw/dt", "tangential": "|ω_rpy|"}, "gia_toc": {"x": "ddRoll", "y": "ddPitch", "z": "ddYaw", "tangential": "|α_rpy|"}}, False: {"vi_tri": {"x": "X", "y": "Y", "z": "Z", "tangential": "Cung s"}, "van_toc": {"x": "vx", "y": "vy", "z": "vz", "tangential": "|V_tcp|"}, "gia_toc": {"x": "ax", "y": "ay", "z": "az", "tangential": "|A_tcp|"}},}
_CART_SUB_TITLES = {False: {"vi_tri": "Vị trí TCP", "van_toc": "Vận tốc TCP", "gia_toc": "Gia tốc TCP"}, True: {"vi_tri": "Góc hướng RPY", "van_toc": "Vận tốc góc RPY", "gia_toc": "Gia tốc góc RPY"}}
_CHART_MODE_SPECS = {
    "Góc 6 khớp (°)": ("joint", "pos", "°"), "Vận tốc góc (°/s)": ("joint", "vel", "°/s"),
    "Gia tốc góc (°/s²)": ("joint", "acc", "°/s²"), "Sai số bám (°)": ("err", None, "°"),
    "Vị trí TCP (mm)": ("tcp", ("xyz", ("X (mm)", "Y (mm)", "Z (mm)")), "mm"),
    "Góc R-P-Y (°)": ("tcp", ("rpy", ("Roll (°)", "Pitch (°)", "Yaw (°)")), "°"),
    "Vận tốc TCP (mm/s)": ("tcp", ("vel", ("Vx (mm/s)", "Vy (mm/s)", "Vz (mm/s)", "|V| (mm/s)")), "mm/s"),
    "Gia tốc TCP (mm/s²)": ("tcp", ("acc", ("Ax (mm/s²)", "Ay (mm/s²)", "Az (mm/s²)", "|A| (mm/s²)")), "mm/s²"),
    "Mô-men & Trim LQR (N·m)": ("lqr", None, "N·m"), "Sai số Encoder & DOB (°)": ("enc_dob", None, "°"),
    "Phổ Dao động FFT (Hz)": ("fft", None, "°"), "Quỹ đạo 3D": ("3d", None, "mm"),
}
def _capture_leg_bboxes(axes_iter, get_legend=None):
    lb = {}
    for ax in axes_iter:
        leg = get_legend(ax) if callable(get_legend) else ax.get_legend()
        lb[ax] = None
        if leg is not None and leg.get_visible():
            with suppress(Exception): lb[ax] = leg.get_window_extent()
    return lb
def _resolve_plan_tcp(pts, st_c, d6_now: float, pd_mod, np_mod, fk_fn=None):
    pc = st_c.get("plan_cache") if isinstance(st_c.get("plan_cache"), dict) else {}
    t_p, xyz_p, rpy_p = pc.get("t"), pc.get("xyz"), pc.get("rpy")
    if (t_p is None or xyz_p is None) and pts is not None and len(pts) >= 2 and (arr_p := np_mod.asarray(pts, dtype=np_mod.float64)).ndim == 2 and arr_p.shape[1] >= 7:
        from modules import thong_so_robot as _tsr
        t_p, (xyz_p, rpy_p) = arr_p[:, 0], _compute_planned_tcp_fast(pts, arr_p[:, 1:7], d6_now, _tsr, pd_mod, np_mod, fk_fn=fk_fn)
    return t_p, xyz_p, rpy_p
def _fmt_fft_title(j_idx: int, pks, rmss, show: bool, fallback: str, prefix: str = "K", suffix: str = "") -> str:
    if not show: return fallback
    pk = float(pks[j_idx]) if (pks is not None and len(pks) > j_idx) else 0.0
    rm = float(rmss[j_idx]) if (rmss is not None and len(rmss) > j_idx) else 0.0
    return f"{prefix}{j_idx + 1} · Peak {pk:.2f} Hz | RMS {rm:.3f}°{suffix}"
def _fft_vline_specs(fn1: float, fn2: float, *, lw_main: float = 1.0, lw_j3: float = 0.9, al_j3: float = 0.70):
    return ((fn1, "#B45309", lw_main, "--", 0.85), (fn2, "#DC2626", lw_main, ":", 0.85), (16.60, "#0F766E", lw_j3, "-.", al_j3))
def _popup_tk_menu(win, menu, event) -> None:
    ge = getattr(event, "guiEvent", None)
    rx, ry = (int(ge.x_root), int(ge.y_root)) if (ge is not None and hasattr(ge, "x_root") and hasattr(ge, "y_root")) else (win.winfo_pointerx(), win.winfo_pointery())
    try: menu.tk_popup(rx, ry)
    finally:
        with suppress(Exception): menu.grab_release()
def _reset_empty_2d_ax(ax) -> None:
    ax.set(autoscalex_on=True, autoscaley_on=True, xlim=(0.0, 1.0), ylim=(0.0, 1.0))
def _rms_max_stats(arr, np_mod) -> tuple[float, float]:
    if arr is None or len(arr) == 0: return 0.0, 0.0
    fin = arr[np_mod.isfinite(arr)]
    return (float(np_mod.sqrt(np_mod.mean(fin ** 2))), float(np_mod.max(np_mod.abs(fin)))) if len(fin) else (0.0, 0.0)
def _fs_int(base: int, fs: float = 1.0) -> int: return max(9, int(round(base * fs)))
def _extract_col_1d(arr, j_idx, np_mod):
    if arr is None: return None
    a = np_mod.asarray(arr, dtype=np_mod.float64)
    if j_idx is None: return a
    return a[:, j_idx] if (a.ndim == 2 and a.shape[1] > j_idx) else (a if a.ndim == 1 else None)
def _set_decimated_line_xy(line_obj, x_arr, y_arr, visible: bool, pd_mod, max_points: int = 800) -> None:
    if line_obj is None: return
    line_obj.set_visible(bool(visible))
    if not visible or x_arr is None or y_arr is None or len(x_arr) == 0 or len(y_arr) == 0: return line_obj.set_data([], [])
    n_m = min(len(x_arr), len(y_arr))
    xa, ya = x_arr[:n_m], y_arr[:n_m]
    line_obj.set_data(*(pd_mod.plot_samples(xa, ya, max_points=max_points) if n_m > 2 else (xa, ya)))
def _accum_bounds(bmap, key, b4) -> None:
    if bmap is None or b4 is None: return
    xl, xh, yl, yh = b4
    if not (math.isfinite(xl) and math.isfinite(xh) and math.isfinite(yl) and math.isfinite(yh) and xl <= xh and yl <= yh): return
    bmap[key] = (xl, xh, yl, yh) if (prev := bmap.get(key)) is None else (min(prev[0], xl), max(prev[1], xh), min(prev[2], yl), max(prev[3], yh))
def _set_batch_decimated_lines(lines_seq, active_idx, t_arr, y_mat, vis_fn, pd_mod, max_points: int = 800, *, nb=None, mm_tracker=None, want_envelope=False, bounds_out=None, axes_seq=None):
    vis_cols = [cid for cid in active_idx if vis_fn(cid)]
    if not (vis_cols and t_arr is not None and y_mat is not None and len(t_arr) > 0 and len(y_mat) > 0):
        for pos_i, cid in enumerate(active_idx):
            lines_seq[pos_i].set_visible(bool(vis_fn(cid)))
            lines_seq[pos_i].set_data([], [])
        return None, None
    n_m = min(len(t_arr), len(y_mat))
    ta, ya = t_arr[:n_m], y_mat[:n_m]
    if nb is not None and ya.ndim == 2:
        use_mm = mm_tracker is not None and len(ta) == (mm_tracker._seq1 - mm_tracker._seq0 if mm_tracker._seq0 is not None else -1)
        dec = (mm_tracker.decimate_cols if use_mm else pd_mod._decimate_per_col_direct)(ta, ya, [c for c in vis_cols if c < ya.shape[1]], nb=nb, want_envelope=want_envelope)
        envs = {} if want_envelope else None
        for pos_i, cid in enumerate(active_idx):
            lines_seq[pos_i].set_visible(vis := bool(vis_fn(cid)))
            if vis and (item := dec.get(cid)) is not None:
                lines_seq[pos_i].set_data(item[0], item[1])
                if axes_seq is not None: _accum_bounds(bounds_out, axes_seq[pos_i], item[2])
                if want_envelope: envs[cid] = item[3]
            else: lines_seq[pos_i].set_data([], [])
        return dec, envs
    td, yd = pd_mod.decimate_minmax_envelope_batch(ta, ya, target_points=max_points) if n_m > 2 else (ta, ya)
    for pos_i, cid in enumerate(active_idx):
        lines_seq[pos_i].set_visible(vis := bool(vis_fn(cid)))
        if vis and td is not None and yd is not None and yd.ndim == 2 and cid < yd.shape[1]:
            lines_seq[pos_i].set_data(td, yc := yd[:, cid])
            if axes_seq is not None and len(td) > 0 and len(tf := td[np.isfinite(td)]) and len(yf := yc[np.isfinite(yc)]): _accum_bounds(bounds_out, axes_seq[pos_i], (float(tf[0]), float(tf[-1]), float(np.min(yf)), float(np.max(yf))))
        else: lines_seq[pos_i].set_data([], [])
    return td, yd
def _update_err_fill_poly(poly, xd, yd, np_mod, *, y_hi=None) -> None:
    if poly is None or xd is None or yd is None or len(xd) < 2 or len(yd) < 2:
        if poly is not None: poly.set_visible(False)
        return
    if y_hi is not None:
        if (m := min(len(xd), len(yd), len(y_hi))) < 2: return poly.set_visible(False)
        xb, lo, hi = np_mod.asarray(xd[:m], dtype=np_mod.float64), np_mod.minimum(0.0, np_mod.nan_to_num(yd[:m], nan=0.0, posinf=0.0, neginf=0.0)), np_mod.maximum(0.0, np_mod.nan_to_num(y_hi[:m], nan=0.0, posinf=0.0, neginf=0.0))
        verts = np_mod.empty((2 * m, 2), dtype=np_mod.float64)
        verts[:m, 0], verts[:m, 1], verts[m:, 0], verts[m:, 1] = xb, hi, xb[::-1], lo[::-1]
    else:
        n_m = min(len(xd), len(yd))
        xa, ya = np_mod.asarray(xd[:n_m], dtype=np_mod.float64), np_mod.asarray(yd[:n_m], dtype=np_mod.float64)
        if np_mod.count_nonzero(fin := np_mod.isfinite(xa)) < 2: return poly.set_visible(False)
        xf, yf = xa[fin], np_mod.nan_to_num(ya[fin], nan=0.0, posinf=0.0, neginf=0.0)
        verts = np_mod.empty((len(xf) + 2, 2), dtype=np_mod.float64)
        verts[0, 0], verts[0, 1], verts[1:-1, 0], verts[1:-1, 1], verts[-1, 0], verts[-1, 1] = xf[0], 0.0, xf, yf, xf[-1], 0.0
    poly.set_xy(verts)
    poly.set_visible(True)
def _compute_tcp_vel_acc(t_arr, xyz_arr, pd_mod, np_mod, *, order=None):
    if t_arr is None or xyz_arr is None or len(t_arr) < 2 or len(xyz_arr) < 2: return None, None
    n_m = min(len(t_arr), len(xyz_arr))
    ta, xa = t_arr[:n_m], xyz_arr[:n_m]
    v_xyz = np_mod.asarray(pd_mod._safe_time_gradient(xa, ta), dtype=np_mod.float64)
    if order == 1: return np_mod.hstack((v_xyz, np_mod.linalg.norm(v_xyz, axis=1, keepdims=True))), None
    a_xyz = np_mod.asarray(pd_mod._safe_time_gradient(v_xyz, ta), dtype=np_mod.float64)
    a_mat = np_mod.hstack((a_xyz, np_mod.linalg.norm(a_xyz, axis=1, keepdims=True)))
    return (None, a_mat) if order == 2 else (np_mod.hstack((v_xyz, np_mod.linalg.norm(v_xyz, axis=1, keepdims=True))), a_mat)
def _extract_fft_axis_amp(freqs, amp_m, j_idx: int, np_mod):
    """M21B-10: Unambiguously extract 1D amplitude spectrum for joint j_idx using len(freqs)."""
    f_arr, a_mat = np_mod.asarray(freqs, dtype=np_mod.float64).ravel(), np_mod.asarray(amp_m, dtype=np_mod.float64)
    nf = len(f_arr)
    if a_mat.ndim == 1: return f_arr[:(n_f := min(nf, len(a_mat)))], a_mat[:n_f]
    if a_mat.shape == (6, nf) or (a_mat.shape[1] == nf and a_mat.shape[0] > j_idx and a_mat.shape != (nf, 6)): vec = a_mat[j_idx]
    elif a_mat.shape == (nf, 6) or (a_mat.shape[0] == nf and a_mat.shape[1] > j_idx): vec = a_mat[:, j_idx]
    else: vec = a_mat[min(j_idx, a_mat.shape[0] - 1)] if a_mat.shape[0] == 6 else a_mat[:, min(j_idx, a_mat.shape[1] - 1)]
    n_f = min(nf, len(vec))
    return f_arr[:n_f], vec[:n_f]
def _compute_planned_tcp_fast(pts, q_plan, d6_now: float, tsr_mod, pd_mod, np_mod, fk_fn=None):
    """M21B-03 S2: Vectorized TCP XYZ/RPY calculation supporting d6_override_mm."""
    xyz_c = rpy_c = None
    if abs(float(tsr_mod.D_MM[5]) - d6_now) <= 1e-9:
        with suppress(Exception):
            if isinstance(pk := pd_mod.planned_kinematics(np_mod.asarray(pts, dtype=np_mod.float64)), dict):
                xyz_c, rpy_c = (tmp[:, :3] if ((rv := pk.get(k1) if pk.get(k1) is not None else pk.get(k2)) is not None and (tmp := np_mod.asarray(rv, dtype=np_mod.float64)).ndim == 2 and tmp.shape[1] >= 3) else None for k1, k2 in (("xyz_mm", "xyz"), ("rpy_deg", "rpy")))
    if (xyz_c is None or rpy_c is None) and ((fk_fn is None) or (getattr(fk_fn, "__name__", "") == "_compute_fk_xyz_rpy_deg")):
        with suppress(Exception):
            from . import dh_thuan as _dh
            q_rad = np_mod.radians(q_plan)
            try: R_b, p_b = _dh.fk_tcp_batch(q_rad, return_rot=True, d6_override_mm=d6_now)
            except TypeError:
                if abs(float(tsr_mod.ALPHA_DO[5])) <= 1e-9 and abs(float(tsr_mod.A_MM[5])) <= 1e-9:
                    R_b, p_b = _dh.fk_tcp_batch(q_rad, return_rot=True)
                    p_b = p_b + (d6_now - float(tsr_mod.D_MM[5])) * R_b[:, :, 2]
                else: raise
            xyz_c = np_mod.asarray(p_b, dtype=np_mod.float64) if xyz_c is None else xyz_c
            rpy_c = pd_mod._R_batch_to_unwrapped_rpy_deg(R_b) if rpy_c is None else rpy_c
    if (xyz_c is None or rpy_c is None) and callable(fk_fn):
        res_fk = [fk_fn(row_q, d6_override_mm=d6_now) for row_q in q_plan]
        xyz_c = np_mod.asarray([r[0] for r in res_fk], dtype=np_mod.float64) if xyz_c is None else xyz_c
        rpy_c = np_mod.asarray([r[1] for r in res_fk], dtype=np_mod.float64) if rpy_c is None else rpy_c
    return xyz_c, pd_mod._unwrap_rpy_deg_finite(rpy_c)
def _cached_live_qty(hist, st: dict, key, compute_fn):
    if hist is not None and hasattr(hist, "get_cached_qty"): return hist.get_cached_qty(key, compute_fn)
    sig, cache = (id(hist), getattr(hist, "_rev", None), len(hist) if hist is not None else 0, key), st.setdefault("_live_qty_cache", {})
    if sig not in cache:
        if len(cache) >= 8: cache.clear()
        cache[sig] = compute_fn()
    return cache[sig]
def _make_chart_shell(parent, w_base: int, h_base: int, min_w: int, min_h: int, pad_w: float, pad_h: float, *, bg: str = "#f8fafc", pos_xy=None):
    from matplotlib.figure import Figure
    win = tk.Toplevel(parent)
    fp = float(win.winfo_fpixels("1i"))
    dpi_scale, eff_dpi = max(1.0, min(1.5, fp / 96.0)), max(96.0, min(144.0, fp))
    sw, sh = int(win.winfo_screenwidth()), int(win.winfo_screenheight())
    ww, wh = min(int(round(w_base * dpi_scale)), max(min_w, sw - 40)), min(int(round(h_base * dpi_scale)), max(min_h, sh - 70))
    px, py = pos_xy if pos_xy is not None else (max(10, min(70, sw - ww - 10)), max(10, min(45, sh - wh - 10)))
    win.geometry(f"{ww}x{wh}+{px}+{py}")
    win.configure(bg=bg)
    ui, _ = _ensure_views_ui_theme(win)
    return win, Figure(figsize=(max(5.5, (ww - pad_w) / eff_dpi), max(4.0, (wh - pad_h) / eff_dpi)), dpi=eff_dpi, facecolor="#f8fafc"), dpi_scale, eff_dpi, ui
def _bbox_sig(bbox) -> tuple[float, float]: return (round(float(bbox.width), 1), round(float(bbox.height), 1))
def _hide_cursor_dicts(dicts_iter) -> bool:
    changed = False
    for c_d in dicts_iter:
        for art in (c_d.values() if isinstance(c_d, dict) else c_d):
            if art.get_visible():
                art.set_visible(False)
                changed = True
    return changed
def _connect_mpl(canvas, pairs, target_list=None):
    with suppress(Exception):
        new_cids = tuple(canvas.mpl_connect(en, cb) for en, cb in pairs)
        if isinstance(target_list, list): target_list.extend(new_cids)
        return new_cids
    return ()
def _set_3d_line_mat(line_obj, mat_xyz, visible: bool, max_pts: int = 800) -> None:
    if line_obj is None: return
    line_obj.set_visible(bool(visible))
    if not visible or mat_xyz is None or len(mat_xyz) == 0: return line_obj.set_data_3d([], [], [])
    m_sub = mat_xyz[::(len(mat_xyz) + max_pts - 1) // max_pts] if (max_pts and len(mat_xyz) > max_pts) else mat_xyz
    line_obj.set_data_3d(m_sub[:, 0], m_sub[:, 1], m_sub[:, 2])
def _unit_for_mode(mode_k: str) -> str:
    if (spec := _CHART_MODE_SPECS.get(mode_k)) is not None: return spec[2]
    return next((u for tok, u in (("(N·m)", "N·m"), ("(Hz)", "°"), ("(°/s²)", "°/s²"), ("(°/s)", "°/s"), ("(mm/s²)", "mm/s²"), ("(mm/s)", "mm/s"), ("(mm)", "mm"), ("(°)", "°")) if tok in mode_k), "")
def _unit_for_series(mode_k: str, series_key: str | None) -> str:
    return "°/s" if (mode_k == "Mô-men & Trim LQR (N·m)" and series_key in ("enc", "trim")) else _unit_for_mode(mode_k)
def _remove_artists(arts) -> None:
    for art in list(arts or ()):
        with suppress(Exception): art.remove()
    if isinstance(arts, list): arts.clear()
def _mark_dothi_dirty(dothi) -> None:
    dothi._chrome_dirty = True
    for fc in getattr(dothi, "fast_caches", ()):
        if hasattr(fc, "mark_dirty"): fc.mark_dirty()
    if isinstance(ca := getattr(dothi, "_cursor_api", None), dict) and (ux_o := ca.get("_ux")) is not None: ux_o.invalidate_blit()
    if getattr(dothi, "canvas", None) is not None: dothi.canvas.draw_idle()
def _rate_unit_2d(unit: str, x_unit: str = "s") -> str:
    u, xu = str(unit or "").strip(), str(x_unit or "s").strip()
    return _RATE_UNIT_MAP.get(u, f"{u}/s" if u else "/s") if xu == "s" else (f"{u}/{xu}" if (u and xu) else (f"{u}/x" if u else f"/{xu}"))
def _apply_grid_visible(axes_iter, grid_on: bool) -> None:
    on = bool(grid_on)
    for ax in axes_iter:
        if ax is None or hasattr(ax, "get_zlim"): continue
        if on:
            ax.grid(True, which="major", color="#E2E8F0", lw=0.75, alpha=0.9)
            ax.grid(True, which="minor", color="#F1F5F9", lw=0.5, alpha=0.7)
        else: ax.grid(False, which="both")
def _update_legend_items(leg, keys_iter, *, pick_map=None, key_fn=None, vis_fn=None, visible=None) -> None:
    if leg is None: return
    if visible is not None: leg.set_visible(bool(visible))
    handles = getattr(leg, "legend_handles", None) or getattr(leg, "legendHandles", None) or leg.get_lines()
    for idx_k, item in enumerate(keys_iter):
        for seq in (handles, leg.get_texts()):
            if idx_k < len(seq):
                if pick_map is not None:
                    with suppress(Exception): seq[idx_k].set_picker(5)
                    pick_map[seq[idx_k]] = key_fn(item) if callable(key_fn) else item
                if vis_fn is not None:
                    with suppress(Exception): seq[idx_k].set_alpha(1.0 if bool(vis_fn(item)) else 0.25)
def _place_and_draw_2d_pin(ax, x_v: float, y_v: float, col: str, lines_txt, seq_i: int, *, fs: float = 1.0, placed_boxes=None, pad: float = 0.28, arrow_alpha: float = 0.85, zorder: int = 8):
    mk = ax.plot([x_v], [y_v], marker="o", ms=6.5, mfc=col, mec="#FFFFFF", mew=1.5, ls="none", scalex=False, scaley=False, animated=False, zorder=zorder)[0]
    bbox, (x0, x1), (y0, y1) = ax.bbox, ax.get_xlim(), ax.get_ylim()
    rx, ry = ((x_v - x0) / (x1 - x0) if abs(x1 - x0) > 1e-12 else 0.5), ((y_v - y0) / (y1 - y0) if abs(y1 - y0) > 1e-12 else 0.5)
    if placed_boxes is not None:
        bw, bh = max(1.0, float(bbox.width)), max(1.0, float(bbox.height))
        px, py = float(bbox.x0) + rx * bw, float(bbox.y0) + ry * bh
        sc_p = fs * (float(ax.figure.get_dpi() or 100.0) / 100.0 if ax.figure is not None else 1.0)
        pw, ph = (220.0 if len(lines_txt) >= 3 else 165.0) * sc_p, (50.0 if len(lines_txt) >= 3 else 38.0) * sc_p
        fw, fh, dfx, dfy = min(0.92, pw / bw), min(0.90, ph / bh), 12.0 / bw, 12.0 / bh
        cands = [(rx + dfx, ry + dfy), (rx + dfx, ry - fh - dfy), (rx - fw - dfx, ry - fh - dfy), (rx - fw - dfx, ry + dfy), (0.03, 0.04), (0.97 - fw, 0.04), (0.03, 0.96 - fh), (0.97 - fw, 0.96 - fh)]
        if seq_i % 2 == 0: cands = [cands[1], cands[2], cands[0], cands[3]] + cands[4:]
        same_ax, best_ch = [p["rect"] for p in placed_boxes if p["ax"] is ax], None
        for rfx, rfy in cands:
            fxc, fyc = max(0.02, min(max(0.02, 0.98 - fw), rfx)), max(0.03, min(max(0.03, 0.97 - fh), rfy))
            x0b, y0b = float(bbox.x0) + fxc * bw, float(bbox.y0) + fyc * bh
            rect = (x0b, y0b, x0b + pw, y0b + ph)
            sc_c = (sum(max(0.0, min(rect[2], b[2]) - max(rect[0], b[0])) * max(0.0, min(rect[3], b[3]) - max(rect[1], b[1])) for b in same_ax), math.hypot(x0b + 0.5 * pw - px, y0b + 0.5 * ph - py))
            if best_ch is None or sc_c < best_ch[0]: best_ch = (sc_c, fxc, fyc, rect)
            if sc_c[0] == 0.0 and sc_c[1] < 220.0: break
        _, tx_f, ty_f, chosen_r = best_ch
        placed_boxes.append({"ax": ax, "px": px, "py": py, "rect": chosen_r})
        ha, va = "left", "bottom"
    else:
        fx, go_down = rx > 0.50, ((ry > 0.58) if (seq_i % 2 == 1) else (ry > 0.36))
        tx_f, ty_f = max(0.04, min(0.96, rx + (-0.05 if fx else 0.05))), max(0.06, min(0.94, ry + (-0.10 if go_down else 0.10) - ((0.06 if go_down else -0.06) if seq_i % 2 == 0 else 0.0)))
        ha, va = ("right" if fx else "left"), ("top" if go_down else "bottom")
    return mk, ax.annotate("\n".join(lines_txt), xy=(x_v, y_v), xycoords="data", xytext=(tx_f, ty_f), textcoords="axes fraction", ha=ha, va=va, fontsize=_fs_int(9, fs), color="#0F172A", family="Segoe UI", bbox=dict(boxstyle=f"round,pad={pad}", fc="#FFFBEB", ec=col, lw=1.08, alpha=0.95), arrowprops=dict(arrowstyle="-", color=col, lw=0.82, alpha=arrow_alpha), animated=False, zorder=zorder + 1)
def _pan2d_delta(ps: dict, ex_v: float, ey_v: float, bbox=None):
    b, (x0, x1), (y0, y1) = (bbox if bbox is not None else ps["bbox"]), ps["xlim0"], ps["ylim0"]
    return x0, x1, y0, y1, -(ex_v - ps["x0"]) * (x1 - x0) / max(1.0, float(b.width)), -(ey_v - ps["y0"]) * (y1 - y0) / max(1.0, float(b.height))
def _format_2d_pin_lines(seq_i: int, label: str, t_v: float, y_v: float, x_sym: str, x_unit: str, y_unit: str, prev_r=None, *, y_prec: int = 3, signed_y: bool = False, rate_slash: bool = False, dothi_style: bool = False):
    yv_s = f"{y_v:+.{y_prec}f}" if signed_y else f"{y_v:.{y_prec}f}"
    lines = [f"#{seq_i} {label}", f"{x_sym} = {t_v:.4f} {x_unit}  |  y = {yv_s} {y_unit}" if dothi_style else f"{x_sym}={t_v:.3f}{x_unit}  y={yv_s}{y_unit}"]
    if prev_r is not None:
        dt_p, dy_p = t_v - float(prev_r.get("t", prev_r.get("x", 0.0))), y_v - float(prev_r["y"])
        ru = f"{y_unit}/{x_unit}" if rate_slash else _rate_unit_2d(y_unit, x_unit)
        if dothi_style: lines.append(f"Δ{x_sym}={dt_p:+.3f}{x_unit}  Δy={dy_p:+.{y_prec}f}{y_unit}" + (f" ({dy_p / dt_p:+.2f} {ru})" if abs(dt_p) > 1e-9 else ""))
        else: lines.append(f"d{x_sym}={dt_p:+.3f}{x_unit} dy={dy_p:+.{y_prec}f}{y_unit}" + (f" | {dy_p / dt_p:+.2f}{ru}" if abs(dt_p) > 1e-9 else ""))
    return lines
def _init_3d_tcp_ax(fig, title: str, *, fs: float = 1.0, title_fs: int = 11, lbl_fs: int = 9, lbl_weight: str = "bold"):
    ax = fig.add_subplot(111, projection="3d")
    ax.set_facecolor("#FFFFFF")
    lines = {sk: ax.plot([], [], [], color=col, lw=lw, ls=ls, antialiased=True, label=lbl)[0] for sk, _sh, lbl, col, lw, ls in _STD_2LINES}
    for setter, lbl_ax in ((ax.set_xlabel, "X (mm)"), (ax.set_ylabel, "Y (mm)"), (ax.set_zlabel, "Z (mm)")): setter(lbl_ax, fontsize=_fs_int(lbl_fs, fs), fontweight=lbl_weight, color="#334155", labelpad=8)
    with suppress(Exception):
        from matplotlib.ticker import MaxNLocator
        ax.zaxis.set_major_locator(MaxNLocator(4))
    ax.tick_params(labelsize=_fs_int(9, fs), colors="#475569")
    ax.set_title(title, fontsize=_fs_int(title_fs, fs), fontweight="bold", color="#0F172A")
    return ax, lines, {"dot_3d": ax.plot([], [], [], marker="o", ms=7.0, mec="#FFFFFF", mew=1.4, mfc="#0284C7", ls="none", visible=False, zorder=12)[0]}
def _update_3d_hover_dot(cursor_dict, hit: dict, state_dict: dict, key_name: str, canvas, x_key: str = "t") -> None:
    xv, yv, zv = hit[x_key], hit["y"], hit["z"]
    h3_key = (hit.get("series_key"), xv, yv, zv)
    if cursor_dict is not None and "dot_3d" in cursor_dict and state_dict.get(key_name) != h3_key:
        state_dict[key_name] = h3_key
        d3 = cursor_dict["dot_3d"]
        d3.set_data_3d([xv], [yv], [zv])
        d3.set_markerfacecolor(hit.get("color", "#0284C7"))
        d3.set_visible(True)
        if not ((fc3 := state_dict.get("fc_3d")) is not None and fc3.render_frame()): canvas.draw_idle()
def _resolve_chart_points(app): return next((v for attr in ("_active_motion_points", "points", "checked_points") if (v := getattr(app, attr, None)) is not None and len(v) > 0), None)
def _vib_mon_sig(app) -> tuple:
    vm, n = getattr(app, "_vib_monitor", None), 0
    if vm is not None:
        with suppress(TypeError): n = len(vm)
    tb = getattr(vm, "_t", None) if n > 0 else None
    return (n, float(tb[-1]) if (tb is not None and len(tb) > 0) else -1.0)
def _live_hist_sig(hist) -> tuple:
    if (n := len(hist) if hist is not None else 0) <= 0: return (0, -1.0, 0)
    if hasattr(hist, "to_arrays"):
        t_a = hist.to_arrays()["t"]
        return (n, float(t_a[-1]) if len(t_a) > 0 else -1.0, int(getattr(hist, "_rev", 0)))
    return (n, float(hist[-1][0]), 0)
def _live_hist_arrays(hist, pd_mod, np_mod, *, need_tcp: bool = False):
    if hist is None or len(hist) < 1: return (None,) * 7
    if hasattr(hist, "to_arrays"):
        a = hist.to_arrays()
        if len(a["t"]) < 1: return (None,) * 7
        if not need_tcp: return a["t"], a["q_step"], a["q_enc"], None, None, None, None
        return (a["t"], None, None, a["xyz_step"], a["rpy_step_unwrapped"] if a.get("rpy_step_unwrapped") is not None else pd_mod._unwrap_rpy_deg_finite(a["rpy_step"]), a["xyz_enc"], a["rpy_enc_unwrapped"] if a.get("rpy_enc_unwrapped") is not None else pd_mod._unwrap_rpy_deg_finite(a["rpy_enc"]))
    if not (rows := list(hist)): return (None,) * 7
    t_l = np_mod.asarray([h[0] for h in rows], dtype=np_mod.float64)
    if not need_tcp: return t_l, np_mod.asarray([h[1] for h in rows], dtype=np_mod.float64), np_mod.asarray([h[2] for h in rows], dtype=np_mod.float64), None, None, None, None
    return (t_l, None, None, np_mod.asarray([h[3] for h in rows], dtype=np_mod.float64), pd_mod._unwrap_rpy_deg_finite(np_mod.asarray([h[4] for h in rows], dtype=np_mod.float64)), np_mod.asarray([h[5] for h in rows], dtype=np_mod.float64), pd_mod._unwrap_rpy_deg_finite(np_mod.asarray([h[6] for h in rows], dtype=np_mod.float64)))
def _draw_pin_records(records, out_artists, *, is_3d: bool, resolve_fn, x_sym: str = "t", x_unit: str = "s", unit_fn=None, fs: float = 1.0, pad: float = 0.28, arrow_alpha: float = 0.85, y_prec: int = 3, signed_y: bool = False, rate_slash: bool = False, placed_boxes=None, zorder: int = 8, dothi_style: bool = False, on_drawn=None, clear_first: bool = True, seq_fn=None):
    if clear_first: _remove_artists(out_artists)
    prev_by_ch, cnt_by_ch = {}, {}
    for idx_i, rec in enumerate(records or (), 1):
        if (target := resolve_fn(rec)) is None: continue
        ax_p, ch_k = target
        seq_i = seq_fn(idx_i, ch_k) if callable(seq_fn) else (cnt_by_ch.setdefault(ch_k, 0) + 1)
        cnt_by_ch[ch_k] = cnt_by_ch.get(ch_k, 0) + 1
        prev_r = prev_by_ch.get(ch_k)
        if is_3d: arts = _draw_3d_pin_record(ax_p, rec, seq_i, prev_r)
        else:
            tp, yp = float(rec.get("t", rec.get("x", 0.0))), float(rec["y"])
            yu = unit_fn(rec) if callable(unit_fn) else rec.get("unit", "°")
            xs_r, xu_r = rec.get("x_name", x_sym), rec.get("x_unit", x_unit)
            arts = _place_and_draw_2d_pin(ax_p, tp, yp, rec.get("color", "#0284C7"), _format_2d_pin_lines(seq_i, rec.get("label", ""), tp, yp, xs_r, xu_r, yu, prev_r, y_prec=y_prec, signed_y=signed_y, rate_slash=rate_slash, dothi_style=dothi_style), seq_i, fs=fs, placed_boxes=placed_boxes, pad=pad, arrow_alpha=arrow_alpha, zorder=zorder)
        out_artists.extend(arts)
        if callable(on_drawn): on_drawn(ax_p, arts)
        prev_by_ch[ch_k] = rec
def _extract_enc_dob_series(snap, np_mod, *, j_idx=None, hist=None, t_live=None, q_step=None, q_enc=None):
    is_d = isinstance(snap, dict)
    t_ee, ee_v, vr_v = (snap.get("t_s") if is_d else None), (_extract_col_1d(snap.get("enc_err_deg"), j_idx, np_mod) if is_d else None), (_extract_col_1d(snap.get("vib_rms_deg"), j_idx, np_mod) if is_d else None)
    with np_mod.errstate(invalid="ignore"):
        if (t_ee is None or len(t_ee) < 2 or ee_v is None or len(ee_v) < 2) and is_d:
            t_se, qs_r, qe_r = snap.get("t_step_enc"), _extract_col_1d(snap.get("q_step_deg"), j_idx, np_mod), _extract_col_1d(snap.get("q_enc_deg"), j_idx, np_mod)
            if t_se is not None and len(t_se) >= 2 and qs_r is not None and qe_r is not None:
                n_se = min(len(t_se), len(qs_r), len(qe_r))
                t_ee, ee_v, vr_v = np_mod.asarray(t_se[:n_se], dtype=np_mod.float64), qs_r[:n_se] - qe_r[:n_se], None
        if t_ee is None or len(t_ee) < 2 or ee_v is None or len(ee_v) < 2:
            if j_idx is not None and hist is not None and len(hist) >= 2:
                a = hist.to_arrays() if hasattr(hist, "to_arrays") else None
                t_ee, ee_v, vr_v = (a["t"], a["q_step"][:, j_idx] - a["q_enc"][:, j_idx], None) if a is not None else (np_mod.asarray([h[0] for h in hist], dtype=np_mod.float64), np_mod.asarray([h[1][j_idx] - h[2][j_idx] for h in hist], dtype=np_mod.float64), None)
            elif j_idx is None and t_live is not None and len(t_live) >= 2 and q_step is not None and q_enc is not None:
                n_se = min(len(t_live), len(q_step), len(q_enc))
                t_ee, ee_v, vr_v = t_live[:n_se], q_step[:n_se] - q_enc[:n_se], None
    return t_ee, ee_v, vr_v
def _set_var_safe(var, val) -> None:
    with suppress(Exception):
        if var is not None: var.set(val)
def _pan2d_make(ax, ex: float, ey: float, *, xlims_all=None, extra=None) -> dict: return {"ax": ax, "x0": float(ex), "y0": float(ey), "xlim0": ax.get_xlim(), "ylim0": ax.get_ylim(), "xlims_all": xlims_all or {}, "bbox": ax.bbox, "active": False, "last_draw_ts": 0.0, "pending": False, "last_ex": float(ex), "last_ey": float(ey), **(extra or {})}
def _pan2d_step(ps, ex, ey, apply_fn, *, on_activate=None) -> bool:
    if not ps or ex is None or ey is None: return False
    ex_f, ey_f = float(ex), float(ey)
    if not ps["active"]:
        if math.hypot(ex_f - ps["x0"], ey_f - ps["y0"]) < 4.0: return True
        ps["active"] = True
        if callable(on_activate): on_activate()
    ps["last_ex"], ps["last_ey"] = ex_f, ey_f
    if ((now_p := time.perf_counter()) - float(ps.get("last_draw_ts", 0.0))) < 0.016:
        ps["pending"] = True
        return True
    ps["last_draw_ts"], ps["pending"] = now_p, False
    apply_fn(ps, ex_f, ey_f)
    return True
def _pan2d_flush(ps, apply_fn) -> None:
    if ps and ps.get("active") and ps.get("pending"):
        ps["pending"] = False
        apply_fn(ps, ps["last_ex"], ps["last_ey"])
def _bind_plot_tooltip(widget, text_or_fn):
    from . import hmi_lqr_vib_panels as _ui
    tip = _ui.attach_tooltip(widget, (text_or_fn() if callable(text_or_fn) else str(text_or_fn or "")).strip())
    if callable(text_or_fn):
        with suppress(Exception): widget.bind("<Enter>", lambda _e, _t=tip, _f=text_or_fn: setattr(_t, "text", str(_f() or "").strip()), add="+")
    return tip
def _extract_times(payload):
    if isinstance(payload, dict): return next((payload[k] for k in ("times", "t_plan", "t_calc", "calc_times", "t_stm", "stm_times", "t_enc", "enc_times") if payload.get(k) is not None), None)
    return payload[0] if (isinstance(payload, (tuple, list)) and len(payload) > 0) else None
def _dothi_sub_items(dothi, is_cartesian=False): return list(dothi.axes.items()) if (is_cartesian or isinstance(dothi.axes, dict)) else [(i, dothi.axes[i]) for i in range(len(dothi.axes))]
def _dothi_is_comb(dothi, is_cartesian=False, custom_meta=None): return (custom_meta is None) and (not is_cartesian) and bool(getattr(dothi, "combine_axes", False) or getattr(dothi, "selected_joint", None) == "combined")
def _bind_chart_hotkeys(win, key_groups, extra=()):
    _bind_guarded_hotkeys(win, tuple((k_ev, fn_ev) for ks, fn_ev in key_groups for k_ev in ks) + tuple(extra))
def _attach_matlab_data_cursor(win, dothi, *, is_cartesian=False, status_var=None, enabled_var=None, pan_state=None, custom_axes_meta=None):
    import numpy as np
    if (canvas := getattr(dothi, "canvas", None)) is None: return None
    sub_items = _dothi_sub_items(dothi, is_cartesian)
    ax_to_key, hover_pool, hover_dicts = {ax: key for key, ax in sub_items}, {}, {}
    hint_default = "Di chuột lên đường vẽ để bắt điểm  |  Shift+Click hoặc Chuột phải: Ghim điểm  |  Cuộn: Zoom  |  Kéo trái: Pan  |  Double-click / R: Reset"
    _set_var_safe(status_var, hint_default)
    for _, ax in sub_items:
        c_d = _make_hover_cursor_2d(ax, "#2563EB", mew=1.4, offset=(12, 12), parse_math=False)
        with suppress(Exception): ax.ignore_existing_data_limits = True
        ax._hover_cursor_artists, ax._pinned_cursor_artists = (tup := (c_d["vline"], c_d["hline"], c_d["dot"], c_d["tip"])), []
        hover_pool[ax], hover_dicts[ax] = tup, c_d
    pinned_records, pinned_artists, placed_pin_boxes = [], [], []
    _last_hover = {"t": 0.0, "active_ax": None, "snap": None}
    ux_st = {"pan_state": None, "last_hover_ts": 0.0, "hover_ax": None, "last_hover_hit": None, "last_hover_dict": _last_hover, "last_hover_key": None, "leg_bboxes": None}
    win._pinned_records, win._pinned_artists = pinned_records, pinned_artists
    _cm = lambda sk: (m_v if isinstance(m_v := (custom_axes_meta(sk) if callable(custom_axes_meta) else custom_axes_meta.get(sk)), dict) else {}) if custom_axes_meta is not None else {}
    _comb = lambda: _dothi_is_comb(dothi, is_cartesian, custom_axes_meta)
    _ms = lambda: (str(getattr(dothi, "che_do", "vi_tri") or "vi_tri").strip().lower(), str(getattr(dothi, "display_space", "xyz") or "xyz").strip().lower())
    _y_unit = lambda sk: (str(_cm(sk).get("y_unit", "")) if custom_axes_meta is not None else (({"vi_tri": "°", "van_toc": "°/s", "gia_toc": "°/s²"} if _ms()[1] == "rpy" else {"vi_tri": "mm", "van_toc": "mm/s", "gia_toc": "mm/s²"}).get(sk, "°" if _ms()[1] == "rpy" else "mm") if is_cartesian else {"vi_tri": "°", "van_toc": "°/s", "gia_toc": "°/s²"}.get(_ms()[0], "°")))
    _prev_pin = lambda sk, recs: next((r for r in reversed(recs) if r.get("sub_key") == sk and (r.get("mode", _ms()[0]), r.get("space", _ms()[1])) == _ms()), None)
    _pin_vis = lambda rec: (False if ((ln_r := rec.get("line")) is not None and not ln_r.get_visible()) else (bool(dothi.get_single_line_visible(rec["sub_key"], sk_r)) if ((sk_r := rec.get("series_key")) is not None and hasattr(dothi, "get_single_line_visible")) else True))
    def _find_nearest_point(ax, event, max_px=28.0):
        sk, ex, ey = ax_to_key.get(ax), getattr(event, "x", None), getattr(event, "y", None)
        if sk is None or not ax.get_visible() or ex is None or ey is None: return None
        if custom_axes_meta is not None:
            skip = {id(a) for a in (*hover_pool.get(ax, ()), *(getattr(ax, "_pinned_cursor_artists", ()) or ()))}
            rows = [(sk, lbl, ln, None) for ln in ax.get_lines() if id(ln) not in skip and ln.get_visible() and (lbl := str(ln.get_label() or "")) and not lbl.startswith("_")]
        elif is_cartesian:
            cn = _CART_COMPS[_ms()[1] == "rpy"].get(sk, {})
            rows = [(sk, f"{cn.get(c, c)} ({sl})", ln, c) for sl, sm in (("Tính toán", dothi.lines), ("Encoder", getattr(dothi, "enc_lines", {}))) if isinstance(sm, dict) for c in ("x", "y", "z", "tangential") if (ln := (sm.get(sk) or {}).get(c)) is not None and ln.get_visible()]
        else: rows = [(j, f"Khớp {j + 1} · {sn}", ln, tg) for j in ([k for k in range(6) if dothi.subplot_visible[k]] if _comb() else [sk]) for tg, sn in (("calc", "Tính toán"), ("enc", "Encoder")) if (ln := (dothi.lines.get(j) or {}).get(tg)) is not None and ln.get_visible() and dothi.single_line_visible[j].get(tg, True)]
        cands = [(i, lbl, (ln.get_color() if isinstance(ln.get_color(), (str, tuple, list)) else "#0284c7") or "#0284c7", ln) for i, (_, lbl, ln, _) in enumerate(rows)]
        if (hit := _snap_nearest_curve_point(ax, float(ex), float(ey), cands, np, max_dist=float(max_px) + 1e-4)) is None: return None
        rsk, _lbl, ln, ser_k = rows[hit["series_key"]]
        cm = _cm(rsk)
        return {"sub_key": rsk, "ax": ax, "label": hit["label"], "series_key": ser_k, "line": ln, "color": hit["color"], "x": hit["t"], "t": hit["t"], "y": hit["y"], "px": hit["px"], "py": hit["py"], "unit": _y_unit(rsk), "x_name": str(cm.get("x_name", "t")), "x_unit": str(cm.get("x_unit", "s"))}
    def _resolve_pin_ax(rec):
        cur_m, cur_sp = _ms()
        if rec.get("mode", cur_m) != cur_m or rec.get("space", cur_sp) != cur_sp: return None
        vis_r = True
        with suppress(Exception): vis_r = _pin_vis(rec)
        if not vis_r: return None
        sk = rec["sub_key"]
        ax = (dothi.axes.get(sk) if isinstance(dothi.axes, dict) else (dothi.axes[sk] if 0 <= sk < len(dothi.axes) else None)) if (custom_axes_meta is not None or is_cartesian or not _comb()) else dothi.axes[dothi._primary_visible_axis_index()]
        return (ax, sk) if (ax is not None and ax.get_visible()) else None
    def _clear_pin_art():
        _remove_artists(pinned_artists)
        placed_pin_boxes.clear()
        for _, ax_p in sub_items: ax_p._pinned_cursor_artists = []
    def _rebuild_pinned_tips():
        _clear_pin_art()
        _draw_pin_records(pinned_records, pinned_artists, is_3d=False, resolve_fn=_resolve_pin_ax, placed_boxes=placed_pin_boxes, pad=0.30, zorder=18, dothi_style=True, clear_first=False, seq_fn=lambda i, _k: i, on_drawn=lambda ax_p, arts: ax_p._pinned_cursor_artists.extend(arts))
        _mark_dothi_dirty(dothi)
    def _pin_point(snap):
        if snap is None: return None
        cur_m, cur_sp = _ms()
        rec = {**{k: snap.get(k) for k in ("sub_key", "label", "series_key", "line", "color", "x", "y", "unit")}, "t": snap.get("x"), "x_name": snap.get("x_name", "t"), "x_unit": snap.get("x_unit", "s"), "mode": cur_m, "space": cur_sp}
        prev_r = _prev_pin(rec["sub_key"], pinned_records)
        pinned_records.append(rec)
        if (tgt := _resolve_pin_ax(rec)) is not None:
            lns_p = _format_2d_pin_lines(len(pinned_records), rec["label"], rec["x"], rec["y"], rec["x_name"], rec["x_unit"], rec["unit"], prev_r, dothi_style=True)
            arts = _place_and_draw_2d_pin(tgt[0], rec["x"], rec["y"], rec["color"], lns_p, len(pinned_records), placed_boxes=placed_pin_boxes, pad=0.30, zorder=18)
            pinned_artists.extend(arts)
            tgt[0]._pinned_cursor_artists.extend(arts)
            if status_var is not None: _set_var_safe(status_var, f"[GHIM #{len(pinned_records)}] {rec['label']}  |  " + "  |  ".join(lns_p[1:]))
        _mark_dothi_dirty(dothi)
        return rec
    clear_pinned_cursors = lambda: (pinned_records.clear(), _clear_pin_art(), _set_var_safe(status_var, hint_default), _mark_dothi_dirty(dothi))
    def _fmt_dothi_hover(_ax, _cid, s):
        lns_h = _format_2d_pin_lines(0, s["label"], s["x"], s["y"], s.get("x_name", "t"), s.get("x_unit", "s"), s["unit"], _prev_pin(s["sub_key"], pinned_records) if status_var is not None else None, dothi_style=True)
        return f"{s['label']}\n{s.get('x_name', 't')} = {s['x']:.4f} {s.get('x_unit', 's')}\ny = {s['y']:.3f} {s['unit']}", f"{s['label']}  |  " + "  |  ".join(lns_h[1:]) + "   [Shift+Click: Ghim]"
    def _is_en():
        with suppress(Exception): return True if enabled_var is None else bool(enabled_var.get())
        return True
    def _on_draw_overlay(_e):
        ux_st["leg_bboxes"] = _capture_leg_bboxes(vis_ax := [ax_h for ax_h in hover_pool if ax_h.get_visible()])
        for ax_h in vis_ax:
            for ha in hover_pool[ax_h]:
                if getattr(ha, "get_visible", lambda: False)():
                    with suppress(Exception): ax_h.draw_artist(ha)
    _dothi_blit = lambda active_ax=None: False if ((not is_cartesian) and _comb()) else (bool(hb(active_ax)) if callable(hb := getattr(dothi, "_render_hover_blit", None)) else bool(getattr(dothi, "_render_fast_blit_3axes" if is_cartesian else "_render_fast_blit_6axes", lambda: False)()))
    ux = _InteractiveChartUX(getattr(dothi, "fig", None), canvas, None, lambda: ux_st, dpi_scale=(float(dothi.fig.get_dpi() or 100.0) / 100.0 if getattr(dothi, "fig", None) is not None else 1.0), hint_default=hint_default, status_var=status_var, np_mod=np, is_dothi=True, dothi_blit_cb=_dothi_blit, get_toolbar=lambda: getattr(dothi, "toolbar", None), ext_pan_state=pan_state, resolve_ax=lambda a: (dothi.axes[dothi._primary_visible_axis_index()] if _comb() else a), get_ax_chid=lambda a: ax_to_key.get(a), get_cursor_dict=lambda a: hover_dicts.get(a), get_all_cursors=lambda: hover_pool.values(), get_legend=lambda a: a.get_legend() if a is not None else None, is_cursor_enabled=_is_en, snap_ev_cb=_find_nearest_point, on_pin=_pin_point, format_hover=_fmt_dothi_hover)
    _hide_hover, _on_leave = (lambda redraw=False: ux.hide_hover(blit_now=redraw)), (lambda _e: ux.hide_hover(blit_now=True))
    _connect_mpl(canvas, (("motion_notify_event", ux.on_motion), ("axes_leave_event", _on_leave), ("figure_leave_event", _on_leave), ("draw_event", _on_draw_overlay), ("resize_event", ux.invalidate_blit)), getattr(dothi, "_cb_cids", None))
    cursor_api = {"find_nearest": _find_nearest_point, "pin_point": _pin_point, "clear_pins": clear_pinned_cursors, "rebuild_pins": _rebuild_pinned_tips, "hide_hover": _hide_hover, "on_hover_motion": ux.on_motion, "on_leave": _on_leave, "hover_pool": hover_pool, "pinned_records": pinned_records, "pinned_artists": pinned_artists, "last_hover": _last_hover, "_ux": ux}
    win.clear_pinned_cursors, win._cursor_api, dothi._cursor_api = clear_pinned_cursors, cursor_api, cursor_api
    return cursor_api
def _attach_2d_subplot_ux(win, dothi, *, is_cartesian=False, status_var=None, cursor_enabled_var=None):
    if (canvas := getattr(dothi, "canvas", None)) is None: return None
    sub_items, line_order = _dothi_sub_items(dothi, is_cartesian), (("x", "y", "z", "tangential") if is_cartesian else ("calc", "enc"))
    ax_to_key, legend_pick_map, ui = {ax: key for key, ax in sub_items}, {}, _ensure_views_ui_theme(win)[0]
    ctx_menu = win._ctx_menu = tk.Menu(win, tearoff=0, font=ui.FONT_UI)
    ctx_line_vars, ctx_leg_var = {lk: tk.BooleanVar(master=win, value=True) for lk in line_order}, tk.BooleanVar(master=win, value=True)
    _is_comb = lambda: _dothi_is_comb(dothi, is_cartesian)
    cursor_api = _attach_matlab_data_cursor(win, dothi, is_cartesian=is_cartesian, status_var=status_var, enabled_var=cursor_enabled_var)
    ux = cursor_api["_ux"]
    def _sync_legend_pickers():
        legend_pick_map.clear()
        comb = _is_comb()
        for sk, ax in sub_items:
            if (leg := ax.get_legend()) is not None: _update_legend_items(leg, list(getattr(ax, "_combined_legend_keys", None)) if (comb and getattr(ax, "_combined_legend_keys", None)) else [(sk, lk) for lk in line_order], pick_map=legend_pick_map, vis_fn=lambda kv: dothi.get_single_line_visible(kv[0], kv[1]))
    def _on_legend_pick(event):
        if (target := legend_pick_map.get(getattr(event, "artist", None))) is not None:
            dothi.set_single_line_visibility(target[0], target[1], not bool(dothi.get_single_line_visible(target[0], target[1])))
            _sync_legend_pickers()
            if cursor_api["pinned_records"]: cursor_api["rebuild_pins"]()
            _mark_dothi_dirty(dothi)
    def _build_context_menu(sk, ax, event=None):
        ctx_menu.delete(0, "end")
        is_rpy = is_cartesian and str(getattr(dothi, "display_space", "xyz")).strip().lower() == "rpy"
        lbl_map = _CART_COMPS[is_rpy].get(sk, {}) if is_cartesian else {"calc": "Tính toán", "enc": "Encoder"}
        ctx_menu.add_command(label=_CART_SUB_TITLES[is_rpy].get(sk, str(sk)) if is_cartesian else f"Khớp {sk + 1} (θ{sk + 1})", state="disabled")
        ctx_menu.add_separator()
        for lk in line_order:
            ctx_line_vars[lk].set(on_lk := bool(dothi.get_single_line_visible(sk, lk)))
            ctx_menu.add_command(label=f"{'● ' if on_lk else '○ '}{lbl_map.get(lk, lk)}", command=lambda s=sk, k=lk, nv=(not on_lk): (ctx_line_vars[k].set(nv), dothi.set_single_line_visibility(s, k, nv), _sync_legend_pickers(), _mark_dothi_dirty(dothi)))
        ctx_menu.add_separator()
        ctx_menu.add_command(label="Ghim điểm tại đây (Shift+Click)", command=lambda: (snap := (cursor_api["find_nearest"](ax, event, max_px=28.0) if event is not None else cursor_api["last_hover"].get("snap"))) is not None and cursor_api["pin_point"](snap))
        ctx_menu.add_command(label="Xóa toàn bộ ghim", command=cursor_api["clear_pins"])
        ctx_menu.add_separator()
        leg_ax_m = dothi.axes[dothi._primary_visible_axis_index()] if _is_comb() else ax
        ctx_leg_var.set(leg_on := (bool(lg.get_visible()) if (lg := leg_ax_m.get_legend()) is not None else bool(getattr(dothi, "show_legend", True))))
        ctx_menu.add_command(label=f"{'● ' if leg_on else '○ '}Ẩn/Hiện chú thích (Legend) đồ thị này", command=lambda wn=(not leg_on): (ctx_leg_var.set(wn), (lg2 := leg_ax_m.get_legend() or (_make_top_legend(leg_ax_m, ncol=(4 if is_cartesian else 2)) if wn else None)) and lg2.set_visible(wn), _sync_legend_pickers(), _mark_dothi_dirty(dothi)))
        ctx_menu.add_command(label="Reset Zoom (R)", command=lambda: (dothi.reset_time_window(), _sync_legend_pickers(), _mark_dothi_dirty(dothi)))
        return ctx_menu
    def _show_context_menu(ax, event):
        if (sk := ax_to_key.get(ax)) is None: return None
        _popup_tk_menu(win, menu := _build_context_menu(sk, ax, event=event), event)
        return menu
    def _apply_pan(ps, ex_v, ey_v):
        ax, (x0, x1, y0, y1, dx_d, dy_d) = ps["ax"], _pan2d_delta(ps, ex_v, ey_v)
        if _is_comb():
            dothi._syncing_combined_limits = True
            try:
                for a_i in dothi.axes: a_i.set(xlim=(x0 + dx_d, x1 + dx_d), ylim=(y0 + dy_d, y1 + dy_d))
            finally: dothi._syncing_combined_limits = False
        else:
            for _, a_i in (sub_items if getattr(dothi, "sync_x", True) else ((None, ax),)):
                ox0, ox1 = ps["xlims_all"].get(a_i, (x0, x1))
                a_i.set_xlim(ox0 + dx_d, ox1 + dx_d)
            ax.set_ylim(y0 + dy_d, y1 + dy_d)
        dothi._user_view_locked = True
        _mark_dothi_dirty(dothi)
    ux.on_ctx_menu, ux.apply_pan_cb, ux.get_all_2d_axes, ux.get_sync_x = _show_context_menu, _apply_pan, (lambda: [a for _, a in sub_items]), (lambda: True)
    ux.on_reset_ax = (lambda _a, _c: (dothi.reset_time_window(), _mark_dothi_dirty(dothi))) if is_cartesian else None
    _sync_legend_pickers()
    _clear_m, _rebuild_m = ("set_che_do", "set_display_space", "clear"), ("set_selected_joint", "reflow_visible_axes", "set_line_visibility", "set_single_line_visibility", "set_subplot_visibility")
    for wn in (*_rebuild_m, "set_legend_visible", *_clear_m):
        if callable(orig_fn := getattr(dothi, wn, None)):
            def _wrap_dothi(fn=orig_fn, name=wn):
                def _w(*a, **kw):
                    res = fn(*a, **kw)
                    _sync_legend_pickers()
                    if name in _clear_m: (cursor_api["clear_pins"](), cursor_api["hide_hover"](redraw=False))
                    elif name in _rebuild_m and cursor_api["pinned_records"]: cursor_api["rebuild_pins"]()
                    return res
                return _w
            setattr(dothi, wn, _wrap_dothi())
    _connect_mpl(canvas, (("pick_event", _on_legend_pick), ("button_press_event", ux.on_button_press), ("button_release_event", ux.on_button_release)), getattr(dothi, "_cb_cids", None))
    handlers = {"pick": _on_legend_pick, "press": ux.on_button_press, "motion": ux.on_motion, "release": ux.on_button_release, "build_context_menu": _build_context_menu, "show_context_menu": lambda ev, ax: _show_context_menu(ax, ev), "sync_legend_pickers": _sync_legend_pickers, "legend_pick_map": legend_pick_map}
    dothi._sync_legend_pickers, win._sync_legend_pickers, win._ux_handlers = _sync_legend_pickers, _sync_legend_pickers, handlers
    return handlers
def _init_graph_toplevel(root, title, w, h, ox, oy):
    win, ui = _make_toplevel_shell(root, title, w, h, ox, oy)
    top_ctrl = _pack_w(ttk.Frame(win, padding=(10, 4, 10, 2)), fill="x")
    row1, row2 = _pack_w(ttk.Frame(top_ctrl), fill="x", pady=(0, 3)), _pack_w(ttk.Frame(top_ctrl), fill="x")
    status_var = tk.StringVar(master=win, value="")
    status_bar = _pack_w(tk.Label(win, textvariable=status_var, width=1, anchor="w", bg="#f1f5f9", fg="#0f172a", font=ui.FONT_UI, padx=10, pady=3), side="bottom", fill="x")
    win.top_ctrl, win.top_ctrl_row1, win.top_ctrl_row2, win.status_bar, win.status_var = top_ctrl, row1, row2, status_bar, status_var
    return win, row1, row2, status_var, ui
def _add_cursor_bar_controls(row_frame, win):
    ui, _ = _ensure_views_ui_theme(win)
    cursor_en_var = tk.BooleanVar(master=win, value=True)
    _pack_w(ui.make_toggle_btn(row_frame, "Bắt điểm", cursor_en_var, compact=True), side="left", padx=(6, 2))
    _pack_w(ui.make_btn(row_frame, "Xóa ghim", lambda: getattr(win, "clear_pinned_cursors", lambda: None)(), role="neutral", compact=True), side="left", padx=2)
    return cursor_en_var
def _attach_mode_badge(parent, dothi, win):
    ui, _ = _ensure_views_ui_theme(win)
    badge_var, badge_tip = tk.StringVar(master=win, value=""), [""]
    _bind_plot_tooltip(_pack_w(ttk.Label(parent, textvariable=badge_var, foreground="#15803d", font=ui.FONT_UI_BOLD), side="left", padx=(6, 2)), lambda: badge_tip[0])
    def _set_info(info=None):
        from .plot_data import format_motion_mode_tooltip
        txt = dothi.set_motion_mode_info(info) or ""
        badge_tip[0] = format_motion_mode_tooltip(info) or txt
        badge_var.set(txt if len(txt) <= 38 else (txt[:35].rstrip() + "…"))
        return txt
    return _set_info
def _sig_val_item(item, np_mod, *, nan_safe: bool = False):
    if item is None or isinstance(item, (bool, str)): return item
    if isinstance(item, dict): return tuple(sorted((str(k), str(v)) for k, v in item.items()))
    if isinstance(item, (int, float)): return round(float(item), 6) if (not nan_safe or math.isfinite(float(item))) else "nan"
    if not hasattr(item, "__len__") or len(item) == 0: return None
    arr = np_mod.asarray(item, dtype=np_mod.float64)
    r = np_mod.ravel(arr)
    if nan_safe:
        vs_raw = float(np_mod.nansum(r))
        return (arr.shape, int(np_mod.count_nonzero(np_mod.isfinite(r))), *(round(float(x), 4) if math.isfinite(float(x)) else "nan" for x in (r[0], r[len(r) >> 1], r[-1])), round(vs_raw, 3) if math.isfinite(vs_raw) else "nan")
    return (arr.shape, round(float(r[0]), 4), round(float(r[len(r) >> 1]), 4), round(float(r[-1]), 4), round(float(np_mod.sum(r)), 3))
def _make_graph_sig_fn(keys, np_mod, *, nan_safe: bool = False, tuple_end: int = 7):
    return lambda res, tl, tla: tuple([tl, round(float(tla), 6) if (not nan_safe or math.isfinite(float(tla))) else "nan"] + (([(k, _sig_val_item(res.get(k), np_mod, nan_safe=True)) for k in keys if k in res] if nan_safe else [_sig_val_item(res.get(k), np_mod) for k in keys]) if isinstance(res, dict) else [_sig_val_item(it, np_mod, nan_safe=nan_safe) for it in res[1:tuple_end]]))
def _bind_graph_common_ux(win, dothi, *, is_cartesian, nav_pad, status_var, cursor_en_var, get_data_cb, extract_t_fn, sig_fn, transfer_fn, set_badge_fn, lttb_fn, np_mod):
    nav_ctrl = _pack_w(ttk.Frame(win, padding=nav_pad), fill="x", before=dothi.canvas.get_tk_widget() if dothi.canvas is not None else None)
    attach_unified_view_controls(win, dothi.fig, dothi.axes, dothi.canvas, is_3d=False, reset_cb=dothi.reset_time_window, parent_frame=nav_ctrl, legend_cb=lambda vis: (dothi.set_legend_visible(vis), getattr(dothi, "_sync_legend_pickers", lambda: None)()))
    _attach_2d_subplot_ux(win, dothi, is_cartesian=is_cartesian, status_var=status_var, cursor_enabled_var=cursor_en_var)
    st, axes_seq = {"poll_id": None, "closing": False, "last_sig": None, "grid_on": True}, (list(dothi.axes.values()) if isinstance(dothi.axes, dict) else list(dothi.axes))
    _bind_chart_hotkeys(win, ((("<g>", "<G>"), lambda: (st.__setitem__("grid_on", not st["grid_on"]), _apply_grid_visible(axes_seq, st["grid_on"]), _mark_dothi_dirty(dothi))), (("<c>", "<C>"), lambda: getattr(win, "clear_pinned_cursors", lambda: None)())))
    def _tick():
        with suppress(Exception):
            if get_data_cb is not None and (res := get_data_cb()) is not None:
                t_len, t_last = (len(t) if hasattr(t := extract_t_fn(res), "__len__") else 0), 0.0
                with suppress(TypeError, ValueError, IndexError): t_last = float(t[-1]) if isinstance(t[-1], (int, float)) else (float(np_mod.ravel(t[-1])[-1]) if t_len > 0 else 0.0)
                if (sig := sig_fn(res, t_len, t_last)) != st["last_sig"]:
                    st["last_sig"] = sig
                    transfer_fn(dothi, res)
                    if isinstance(res, dict) and res.get("motion_mode") is not None: set_badge_fn(res.get("motion_mode"))
                    if hasattr(dothi, "_sync_legend_pickers"): dothi._sync_legend_pickers()
                    if dothi.canvas is not None: dothi.canvas.draw_idle()
    _attach_poll_close(win, st, "poll_id", 200 if get_data_cb is not None else 60000, _tick if get_data_cb is not None else (lambda: None), dothi.close, run_first=get_data_cb is not None)
    for attr_dst, attr_src in (("axes", "axes"), ("lines", "lines"), ("export_csv", "export_csv"), ("set_time_window", "set_time_window"), ("reset_time_window", "reset_time_window"), ("reset_view", "reset_time_window"), ("set_line_visibility", "set_line_visibility"), ("set_line_visible", "set_line_visibility"), ("get_line_visible", "get_line_visible"), ("set_subplot_visibility", "set_subplot_visibility"), ("set_subplot_visible", "set_subplot_visibility"), ("get_subplot_visible", "get_subplot_visible"), ("set_single_line_visibility", "set_single_line_visibility"), ("set_single_line_visible", "set_single_line_visibility"), ("get_single_line_visible", "get_single_line_visible")):
        setattr(win, attr_dst, getattr(dothi, attr_src))
    win.dothi, win.set_motion_mode_info, win.downsample_signal = dothi, set_badge_fn, (lambda t, y, max_pts=1000: lttb_fn(t, y, n_bins=max_pts))
def _pack_lf(parent, text, **kw): return _pack_w(ttk.LabelFrame(parent, text=text, padding=kw.pop("padding", (4, 1))), side="left", padx=kw.pop("padx", 3))
def show_joint_graph(root, che_do="vi_tri", get_data_cb=None, initial_joint=None, on_child_created=None):
    import numpy as np
    from .plot_data import DoThiKhop, lttb_downsampling
    mode_key = {"Góc": "vi_tri", "vi_tri": "vi_tri", "Vị trí": "vi_tri", "Vận tốc góc": "van_toc", "van_toc": "van_toc", "Vận tốc": "van_toc", "Gia tốc góc": "gia_toc", "gia_toc": "gia_toc", "Gia tốc": "gia_toc"}.get(che_do, "vi_tri")
    title_map = {"vi_tri": "ĐỒ THỊ VỊ TRÍ GÓC KHỚP (ĐỘ)", "van_toc": "ĐỒ THỊ VẬN TỐC GÓC KHỚP (ĐỘ/S)", "gia_toc": "ĐỒ THỊ GIA TỐC GÓC KHỚP (ĐỘ/S²)"}
    win, row1, row2, status_var, ui = _init_graph_toplevel(root, title_map.get(mode_key, "ĐỒ THỊ KHÔNG GIAN KHỚP"), 1180, 780, 32, 28)
    dothi, mode_var = DoThiKhop(che_do=mode_key, master=win), tk.StringVar(master=win, value=mode_key)
    mode_ctrl, line_ctrl = _pack_lf(row1, "Đại lượng"), _pack_lf(row1, "Tín hiệu")
    _pack_seg(mode_ctrl, (("vi_tri", "Vị trí (°)"), ("van_toc", "Vận tốc (°/s)"), ("gia_toc", "Gia tốc (°/s²)")), mode_var, command=lambda *_a: (dothi.set_che_do(mode_var.get()), win.title(title_map.get(mode_var.get(), "ĐỒ THỊ KHÔNG GIAN KHỚP"))), compact=True)
    dothi.set_line_visibility("stm", False)
    for tag_l, txt_l in (("calc", "Tính toán"), ("enc", "Encoder")):
        v_l = tk.BooleanVar(master=win, value=True)
        ui.make_toggle_btn(line_ctrl, txt_l, v_l, command=lambda tg=tag_l, vv=v_l: dothi.set_line_visibility(tg, vv.get()), compact=True).pack(side="left", padx=2)
    cursor_en_var, joint_ctrl = _add_cursor_bar_controls(row1, win), _pack_lf(row2, "Khớp hiển thị (tự phóng to khi tắt bớt)")
    joint_vars, pill_btns, sel_joint_var = [tk.BooleanVar(master=win, value=True) for _ in range(6)], [], tk.StringVar(master=win, value="all")
    def _refresh_joint_pills():
        for j_i in range(6):
            joint_vars[j_i].set(vis_j := bool(dothi.get_subplot_visible(j_i)))
            if j_i < len(pill_btns): pill_btns[j_i].configure(text=f"{'●' if vis_j else '○'} K{j_i + 1}", style=("UI.ToggleOnCompact.TButton" if vis_j else "UI.ToggleOffCompact.TButton"))
    _apply_joint_select = lambda val: (sel_joint_var.set(str(val)), dothi.set_selected_joint(val), _refresh_joint_pills())
    def _toggle_joint_pill(idx):
        if _dothi_is_comb(dothi): dothi.set_subplot_visibility(idx, not dothi.get_subplot_visible(idx))
        elif not ((cur_v := dothi.get_subplot_visible(idx)) and sum(1 for j_k in range(6) if dothi.get_subplot_visible(j_k)) <= 1):
            dothi.selected_joint = "all"
            dothi.set_subplot_visibility(idx, not cur_v)
        _refresh_joint_pills()
    for lbl_j, val_j in (("Hiện hết", "all"), ("Gộp 6 khớp", "combined")): ui.make_btn(joint_ctrl, lbl_j, lambda v=val_j: _apply_joint_select(v), role="neutral", compact=True).pack(side="left", padx=2)
    for j in range(6):
        pill_btns.append(pb := ui.make_btn(joint_ctrl, f"● K{j + 1}", lambda idx=j: _toggle_joint_pill(idx), role="neutral", compact=True))
        pb.pack(side="left", padx=2)
    win.joint_pill_buttons = pill_btns
    _refresh_joint_pills()
    _apply_joint_select(initial_joint) if initial_joint is not None else dothi.reflow_visible_axes()
    def _open_detached_single_joint():
        cur_s = getattr(dothi, "selected_joint", "all")
        sub_w = show_joint_graph(root, che_do=mode_var.get(), get_data_cb=get_data_cb, initial_joint=(cur_s if isinstance(cur_s, int) and 0 <= cur_s <= 5 else 0), on_child_created=on_child_created)
        if callable(on_child_created):
            with suppress(Exception): on_child_created(sub_w)
        if getattr(dothi, "_last_data", None) is not None:
            t_s, t_e, qr, tr, mm = *getattr(dothi, "_last_time_axes", (None, None)), *getattr(dothi, "_last_raw", (None, None)), getattr(dothi, "motion_mode_info", None)
            sub_w.dothi.set_data(*dothi._last_data, t_stm=t_s, t_enc=t_e, t_end=getattr(dothi, "t_end_limit", None), motion_mode=mm, q_raw=qr, raw_times=tr)
            if mm is not None: sub_w.set_motion_mode_info(mm)
        return sub_w
    for lbl_r2, cb_r2, px_r2 in (("+ Mở riêng", _open_detached_single_joint, 3), ("Reset View", dothi.reset_time_window, 2)): ui.make_btn(row2, lbl_r2, cb_r2, role="neutral", compact=True).pack(side="left", padx=px_r2)
    _J_KEYS = ("times", "t_plan", "t_calc", "calc_times", "q_calc", "q_stm", "q_enc", "q_raw", "t_stm", "t_enc", "t_end", "motion_mode")
    _bind_graph_common_ux(win, dothi, is_cartesian=False, nav_pad=(10, 2, 10, 2), status_var=status_var, cursor_en_var=cursor_en_var, get_data_cb=get_data_cb, extract_t_fn=_extract_times, sig_fn=_make_graph_sig_fn(_J_KEYS, np, nan_safe=False, tuple_end=7), transfer_fn=transfer_decimated_telemetry_to_joint, set_badge_fn=_attach_mode_badge(row1, dothi, win), lttb_fn=lttb_downsampling, np_mod=np)
    _orig_set_sel = dothi.set_selected_joint
    dothi.set_selected_joint = lambda *a, **kw: (_orig_set_sel(*a, **kw), _refresh_joint_pills())[0]
    return _set_win_attrs(win, set_selected_joint=dothi.set_selected_joint, set_joint_filter=dothi.set_selected_joint, open_single_joint_window=(lambda idx=0: (dothi.set_selected_joint(idx), _open_detached_single_joint())[1]))
def show_cartesian_graph(root, mode="vi_tri", get_data_cb=None, single_table=False, initial_comp=None):
    import numpy as np
    from .plot_data import DoThiDescartes, lttb_downsampling
    win, row1, row2, status_var, ui = _init_graph_toplevel(root, "ĐỒ THỊ KHÔNG GIAN DESCARTES (TCP)", 1180, 800, 40, 32)
    dothi, line_ctrl = DoThiDescartes(master=win), _pack_lf(row1, "Đường tín hiệu")
    vars_comp = {k: tk.BooleanVar(master=win, value=True) for k in ("x", "y", "z", "tangential")}
    lbl_xyz, lbl_rpy = {"x": "X / vx / ax", "y": "Y / vy / ay", "z": "Z / vz / az", "tangential": "|V| / |A| / s"}, {"x": "Roll / dR / ddR", "y": "Pitch / dP / ddP", "z": "Yaw / dY / ddY", "tangential": "|ω| / |α|"}
    comp_checks = {k: _pack_w(ui.make_toggle_btn(line_ctrl, lbl_xyz[k], vars_comp[k], command=lambda key=k, v=vars_comp[k]: dothi.set_line_visibility(key, v.get()), compact=True), side="left", padx=2) for k in ("x", "y", "z", "tangential")}
    win.comp_checks, cursor_en_var, table_ctrl = comp_checks, _add_cursor_bar_controls(row1, win), _pack_lf(row2, "Ẩn/Hiện bảng thành phần", padding=2, padx=4)
    tbl_vars = {k: tk.BooleanVar(master=win, value=True) for k in ("vi_tri", "van_toc", "gia_toc")}
    for tk_i, tl_i in (("vi_tri", "Vị trí"), ("van_toc", "Vận tốc"), ("gia_toc", "Gia tốc")): ui.make_toggle_btn(table_ctrl, tl_i, tbl_vars[tk_i], command=lambda k=tk_i, v=tbl_vars[tk_i]: dothi.set_subplot_visibility(k, v.get()), compact=True).pack(side="left", padx=2)
    mode_norm = {"van_toc": "van_toc", "vận tốc": "van_toc", "v_tcp": "van_toc", "gia_toc": "gia_toc", "gia tốc": "gia_toc", "a_tcp": "gia_toc", "vi_tri": "vi_tri", "vị trí": "vi_tri", "xyz": "vi_tri", "tcp": "vi_tri", "rpy": "rpy", "roll_pitch_yaw": "rpy", "huong": "rpy", "goc_rpy": "rpy", "góc r-p-y": "rpy", "góc rpy": "rpy"}.get(str(mode or "vi_tri").strip().lower(), "vi_tri")
    win.active_mode, space_var = mode_norm, tk.StringVar(master=win, value="rpy" if mode_norm == "rpy" else "xyz")
    def _on_space_change(*_a):
        dothi.set_display_space(sp := space_var.get())
        for ck_k, ck_w in comp_checks.items():
            with suppress(Exception):
                txt_k = (lbl_rpy if sp == "rpy" else lbl_xyz)[ck_k]
                ck_w.set_base_text(txt_k) if hasattr(ck_w, "set_base_text") else ck_w.configure(text=txt_k)
        win.title("ĐỒ THỊ HƯỚNG ĐẦU CÔNG TÁC TCP (ROLL / PITCH / YAW)" if sp == "rpy" else "ĐỒ THỊ KHÔNG GIAN DESCARTES (TCP)")
    _pack_seg(_pack_lf(row2, "Hệ tọa độ", padding=2, padx=4), (("xyz", "XYZ (mm)"), ("rpy", "RPY (độ)")), space_var, command=_on_space_change, compact=True)
    if mode_norm == "rpy": _on_space_change()
    if single_table or mode_norm in ("van_toc", "gia_toc"):
        target_tbl = mode_norm if mode_norm in ("vi_tri", "van_toc", "gia_toc") else "vi_tri"
        for tk_i in ("vi_tri", "van_toc", "gia_toc"): (tbl_vars[tk_i].set(tk_i == target_tbl), dothi.set_subplot_visibility(tk_i, tk_i == target_tbl))
    if initial_comp is not None and (cn := dothi._resolve_comp_key(initial_comp)) in vars_comp:
        for ck in ("x", "y", "z", "tangential"): (vars_comp[ck].set(ck == cn), dothi.set_line_visibility(ck, ck == cn))
    if hasattr(dothi, "reflow_visible_axes"): dothi.reflow_visible_axes()
    ui.make_btn(row2, "Reset View", dothi.reset_time_window, role="neutral", compact=True).pack(side="left", padx=4)
    _C_KEYS = ("t_plan", "t_calc", "calc_times", "times", "xyz_plan", "xyz_calc", "calc_xyz", "xyz_points", "t_stm", "stm_times", "xyz_stm", "stm_xyz", "t_enc", "enc_times", "xyz_enc", "enc_xyz", "rpy_plan", "rpy_calc", "rpy_stm", "rpy_enc", "q_plan", "q_calc", "q_stm", "q_enc", "t_end", "preserve_view", "motion_mode")
    _bind_graph_common_ux(win, dothi, is_cartesian=True, nav_pad=(14, 4, 14, 4), status_var=status_var, cursor_en_var=cursor_en_var, get_data_cb=get_data_cb, extract_t_fn=_extract_times, sig_fn=_make_graph_sig_fn(_C_KEYS, np, nan_safe=True, tuple_end=8), transfer_fn=transfer_decimated_telemetry_to_cartesian, set_badge_fn=_attach_mode_badge(row2, dothi, win), lttb_fn=lttb_downsampling, np_mod=np)
    return win
_COMMON_TELEMETRY_KEYS = ("t_end", "motion_mode", "step_scales", "enc_scales", "commanded_steps", "stm_steps", "encoder_counts", "enc_counts", "ppr", "k6_ppr")
_CART_EXTRA_KEYS = ("t_xyz", "xyz_calc", "calc_xyz", "stm_xyz", "xyz_stm", "enc_xyz", "xyz_enc", "rpy_calc", "rpy_stm", "rpy_enc", "stm_times", "t_stm", "enc_times", "t_enc", "calc_times", "t_calc", "q_calc", "q_stm", "q_enc", "joint_angles")
def _transfer_telemetry(dothi, data, *, is_cart: bool, preserve_view: bool = False):
    if dothi is None or data is None: return
    kw = {"preserve_view": True} if preserve_view else {}
    if isinstance(data, (tuple, list)):
        if (n := len(data)) < 2: return
        if not is_cart:
            for idx_k, key_k in ((4, "t_stm"), (5, "t_enc"), (6, "t_end")):
                if n > idx_k and (key_k != "t_end" or data[idx_k] is not None): kw[key_k] = data[idx_k]
            return dothi.set_data(*data[:min(n, 4)], **kw)
        if n == 2: return dothi.set_data(data[0], data[1], **kw)
        if n == 3: return dothi.set_data(data[0], data[1], t_xyz=data[2], **kw)
        if n == 5 and data[4] is not None and not hasattr(data[4], "__len__"): kw["t_end"] = data[4]
        elif n >= 6:
            kw["stm_times"], kw["enc_times"] = data[4], data[5]
            if n >= 7 and data[6] is not None: kw["t_end"] = data[6]
        return dothi.set_data(data[0], data[1], xyz_calc=data[1], stm_xyz=data[2], enc_xyz=data[3], **kw)
    if not isinstance(data, dict): return
    if data.get("preserve_view"): kw["preserve_view"] = True
    if not is_cart:
        kw.update({k: data[k] for k in (*_COMMON_TELEMETRY_KEYS, "q_raw") if data.get(k) is not None})
        for dst_k, k1, k2 in (("raw_times", "t_raw", "raw_times"), ("t_stm", "t_stm", "stm_times"), ("t_enc", "t_enc", "enc_times")):
            if (v := data.get(k1) if data.get(k1) is not None else data.get(k2)) is not None: kw[dst_k] = v
        return dothi.set_data(_extract_times(data), data.get("q_calc"), data.get("q_stm"), data.get("q_enc"), **kw)
    for k in (*_COMMON_TELEMETRY_KEYS, *_CART_EXTRA_KEYS):
        if k in data and (data.get(k) is not None or k in ("xyz_calc", "calc_xyz")): kw[k] = data.get(k)
    for dst, src, block in (("xyz_calc", "xyz_plan", ("xyz_calc", "calc_xyz")), ("t_calc", "t_plan", ("calc_times", "t_calc")), ("rpy_calc", "rpy_plan", ("rpy_calc",)), ("q_calc", "q_plan", ("q_calc",))):
        if not any(b in kw for b in block) and (data.get(src) is not None or (src == "xyz_plan" and src in data)): kw[dst] = data.get(src)
    eff_qc = kw.get("q_calc") if kw.get("q_calc") is not None else kw.get("joint_angles")
    rpy_pairs = (("rpy_calc", eff_qc), ("rpy_stm", kw.get("q_stm")), ("rpy_enc", kw.get("q_enc")))
    if any(kw.get(rk) is None and qv is not None for rk, qv in rpy_pairs):
        from .plot_data import extract_tcp_rpy_deg_from_joints
        for rk, qv in rpy_pairs:
            if kw.get(rk) is None and qv is not None: kw[rk] = extract_tcp_rpy_deg_from_joints(qv, unwrap=True)
    pts = next((data.get(pk) for pk in ("xyz_points", "xyz_calc", "calc_xyz", "xyz_plan") if data.get(pk) is not None), None)
    if pts is None and kw.get("xyz_calc") is None and kw.get("calc_xyz") is None and eff_qc is not None:
        from .plot_data import _joints_to_tcp_xyz_safe
        if (calc_xyz_fk := _joints_to_tcp_xyz_safe(eff_qc)) is not None: pts = kw["xyz_calc"] = calc_xyz_fk
    dothi.set_data(_extract_times(data), pts, **kw)
def transfer_decimated_telemetry_to_joint(dothi, telemetry_data, *, preserve_view=False):
    _transfer_telemetry(dothi, telemetry_data, is_cart=False, preserve_view=preserve_view)
def transfer_decimated_telemetry_to_cartesian(dothi, telemetry_data, *, preserve_view=False):
    _transfer_telemetry(dothi, telemetry_data, is_cart=True, preserve_view=preserve_view)
def _has_visible_finite_2d_data(lines_iter) -> bool:
    for ln in lines_iter:
        if ln is None: continue
        with suppress(Exception):
            if ln.get_visible() and (xd := ln.get_xdata()) is not None and (yd := ln.get_ydata()) is not None and (n_m := min(len(xd), len(yd))) > 0:
                if np.any(np.isfinite(np.asarray(xd[:n_m], dtype=np.float64)) & np.isfinite(np.asarray(yd[:n_m], dtype=np.float64))): return True
    return False
def _make_hover_cursor_2d(ax_o, accent_col: str = "#0284C7", *, fs: float = 1.0, family: str = "Segoe UI", ms=None, mew: float = 1.3, pad: float = 0.32, lw: float = 1.1, offset=(10, 10), parse_math=None):
    ann_kw = dict(xy=(0.0, 0.0), xytext=offset, textcoords="offset points", fontsize=_fs_int(9, fs), color="#FFFFFF", family=family, bbox=dict(boxstyle=f"round,pad={pad}", fc="#0F172A", ec=accent_col, lw=lw, alpha=0.94), visible=False, animated=True, zorder=11, **({"parse_math": parse_math} if parse_math is not None else {}))
    return {"vline": ax_o.plot([float("nan"), float("nan")], [0.0, 1.0], transform=ax_o.get_xaxis_transform(), color="#64748B", ls=":", lw=0.9, visible=False, animated=True, scalex=False, scaley=False, zorder=9)[0], "hline": ax_o.plot([0.0, 1.0], [float("nan"), float("nan")], transform=ax_o.get_yaxis_transform(), color="#64748B", ls=":", lw=0.9, visible=False, animated=True, scalex=False, scaley=False, zorder=9)[0], "dot": ax_o.plot([], [], marker="o", ms=(6.0 * fs + 0.5 if ms is None else ms), mec="#FFFFFF", mew=mew, mfc=accent_col, ls="none", visible=False, animated=True, scalex=False, scaley=False, zorder=10)[0], "tip": ax_o.annotate("", **ann_kw)}
def _make_top_legend(ax_o, ncol: int = 1, *, fs: float = 1.0, compact: bool = False, is_3d: bool = False, y_anchor: float = 1.01, handlelength=None):
    base = dict(fontsize=_fs_int(9, fs), frameon=True, fancybox=True, facecolor="#FFFFFF", edgecolor="#CBD5E1", framealpha=0.92)
    if is_3d: return ax_o.legend(loc="upper right", **base)
    if handlelength is not None: return ax_o.legend(loc="lower right", bbox_to_anchor=(1.0, y_anchor), ncol=max(1, ncol), borderaxespad=0.1, handlelength=handlelength, **base)
    return ax_o.legend(loc="lower right", bbox_to_anchor=(1.0, y_anchor), ncol=max(1, ncol), borderaxespad=0.08, handlelength=(1.05 if compact else 1.35), handletextpad=(0.30 if compact else 0.40), columnspacing=(0.50 if compact else 0.70), borderpad=(0.20 if compact else 0.24), **base)
def _wrap_savefig_hide_artists(fig, get_artists_fn, flag_state=None):
    orig_sf = fig.savefig
    def _wrapped(*args, **kwargs):
        saved_v = [(art, bool(art.get_visible())) for art in get_artists_fn()]
        if isinstance(flag_state, dict): flag_state["_in_savefig"] = True
        for art, _ in saved_v: art.set_visible(False)
        try: return orig_sf(*args, **kwargs)
        finally:
            if isinstance(flag_state, dict): flag_state["_in_savefig"] = False
            for art, was_v in saved_v: art.set_visible(was_v)
    fig.savefig = _wrapped
def _is_event_in_legend(leg, ev, cached_bbox=None) -> bool:
    if leg is None or not leg.get_visible(): return False
    if getattr(ev, "x", None) is not None and getattr(ev, "y", None) is not None:
        if cached_bbox is not None: return bool(cached_bbox.contains(ev.x, ev.y))
        with suppress(Exception):
            if (bbox_l := leg.get_window_extent()) is not None and bbox_l.contains(ev.x, ev.y): return True
    with suppress(Exception): return bool(leg.contains(ev)[0])
    return False
def _snap_nearest_curve_point(ax_obj, ev_x: float, ev_y: float, cand_lines, np_mod, *, is_3d: bool = False, extra_meta=None, include_x: bool = False, max_dist: float = 28.0001):
    best, best_d = None, max_dist
    if is_3d:
        try: from mpl_toolkits.mplot3d import proj3d
        except Exception: return None
        for entry in cand_lines:
            sk, lbl_s, col_s, ln = entry[:4]
            if ln is None or not ln.get_visible(): continue
            xs, ys, zs = (np_mod.asarray(a, dtype=np_mod.float64) for a in ln.get_data_3d())
            if len(xs) == 0 or not np_mod.any(fin := np_mod.isfinite(xs) & np_mod.isfinite(ys) & np_mod.isfinite(zs)): continue
            xv, yv, zv = xs[fin], ys[fin], zs[fin]
            pts_px = ax_obj.transData.transform(np_mod.column_stack(proj3d.proj_transform(xv, yv, zv, ax_obj.get_proj())[:2]))
            km = int(np_mod.argmin(d2 := (pts_px[:, 0] - ev_x) ** 2 + (pts_px[:, 1] - ev_y) ** 2))
            if (dm := math.sqrt(float(d2[km]))) < best_d:
                best_d, best = dm, {"is_3d": True, "series_key": sk, "label": lbl_s, "color": col_s, "t": float(xv[km]), "y": float(yv[km]), "z": float(zv[km]), "px": float(pts_px[km, 0]), "py": float(pts_px[km, 1]), **({"x": float(xv[km])} if include_x else {}), **(extra_meta or {})}
        return best
    (x0, x1), (y0, y1), bbox = ax_obj.get_xlim(), ax_obj.get_ylim(), ax_obj.bbox
    if abs(dx_span := x1 - x0) < 1e-12 or abs(dy_span := y1 - y0) < 1e-12 or float(bbox.width) < 2.0 or float(bbox.height) < 2.0: return None
    x_lo, x_hi = (x0, x1) if x0 <= x1 else (x1, x0)
    for entry in cand_lines:
        sk, lbl_s, col_s, ln = entry[:4]
        if ln is None or not ln.get_visible() or (xd := ln.get_xdata()) is None or (yd := ln.get_ydata()) is None or (n_m := min(len(xd), len(yd))) == 0: continue
        xa, ya = np_mod.asarray(xd[:n_m], dtype=np_mod.float64), np_mod.asarray(yd[:n_m], dtype=np_mod.float64)
        if not np_mod.any(fin := np_mod.isfinite(xa) & np_mod.isfinite(ya) & (xa >= x_lo) & (xa <= x_hi)): continue
        xv, yv = xa[fin], ya[fin]
        px, py = bbox.x0 + (xv - x0) / dx_span * bbox.width, bbox.y0 + (yv - y0) / dy_span * bbox.height
        km = int(np_mod.argmin(d2 := (px - ev_x) ** 2 + (py - ev_y) ** 2))
        if (dm := math.sqrt(float(d2[km]))) < best_d: best_d, best = dm, {"is_3d": False, "series_key": sk, "label": lbl_s, "color": col_s, "t": float(xv[km]), "y": float(yv[km]), "px": float(px[km]), "py": float(py[km]), **({"unit": entry[4]} if len(entry) >= 5 else {}), **(extra_meta or {})}
    return best
def _autoscale_2d_ax_excluding(ax_o, hide_artists, mx: float = 0.08, my: float = 0.15, *, only_if_oob: bool = False, oob_mx: float = 0.20, oob_my: float = 0.30, np_mod=None) -> bool:
    from .plot_data import _configure_2d_axis_plain_no_offset
    temp_hide = [(a, bool(a.get_visible())) for a in hide_artists if a is not None and hasattr(a, "set_visible")]
    for a, _ in temp_hide: a.set_visible(False)
    try:
        ax_o.set(autoscalex_on=True, autoscaley_on=True)
        ax_o.relim(visible_only=True)
        dl, isf, (x0, x1), (y0, y1) = ax_o.dataLim, (np_mod.isfinite if np_mod is not None else math.isfinite), ax_o.get_xlim(), ax_o.get_ylim()
        do_scale = (not only_if_oob) or (not (dl.width == 0 and dl.height == 0 and not isf(dl.x0)) and ((isf(dl.x0) and isf(dl.x1) and (dl.x0 < x0 or dl.x1 > x1)) or (isf(dl.y0) and isf(dl.y1) and (dl.y0 < y0 or dl.y1 > y1))))
        if do_scale:
            ax_o.margins(x=(oob_mx if only_if_oob else mx), y=(oob_my if only_if_oob else my))
            ax_o.autoscale_view()
            y0_a, y1_a = ax_o.get_ylim()
            if math.isfinite(y0_a) and math.isfinite(y1_a) and abs(y1_a - y0_a) < 1e-5:
                ym, half = 0.5 * (y0_a + y1_a), (0.5 if abs(0.5 * (y0_a + y1_a)) >= 1.0 else 0.05)
                ax_o.set_ylim(ym - half, ym + half)
            if not hasattr(ax_o, "get_zlim"): _configure_2d_axis_plain_no_offset(ax_o)
        return do_scale
    finally:
        for a, was_v in temp_hide: a.set_visible(was_v)
def _autoscale_3d_axes_from_mats(ax_3d, mats, np_mod, *, only_if_oob: bool = False) -> bool:
    if not mats or not np_mod.any(fin_r := np_mod.all(np_mod.isfinite(cat := np_mod.vstack(mats)), axis=1)): return False
    mn, mx = np_mod.nanmin(cat[fin_r], axis=0), np_mod.nanmax(cat[fin_r], axis=0)
    if only_if_oob:
        (x0, x1), (y0, y1), (z0, z1) = ax_3d.get_xlim(), ax_3d.get_ylim(), ax_3d.get_zlim()
        if mn[0] >= x0 and mx[0] <= x1 and mn[1] >= y0 and mx[1] <= y1 and mn[2] >= z0 and mx[2] <= z1: return False
    pad = np_mod.maximum((mx - mn) * (0.15 if only_if_oob else 0.05), 2.0 if only_if_oob else 1.0)
    ax_3d.set(xlim=(float(mn[0] - pad[0]), float(mx[0] + pad[0])), ylim=(float(mn[1] - pad[1]), float(mx[1] + pad[1])), zlim=(float(mn[2] - pad[2]), float(mx[2] + pad[2])))
    return True
def _sync_2d_xlims(axes_2d, src_axes) -> None:
    if len(axes_2d) > 1 and src_axes:
        x_lo, x_hi = min(float(a.get_xlim()[0]) for a in src_axes), max(float(a.get_xlim()[1]) for a in src_axes)
        for a_s in axes_2d: a_s.set_xlim(x_lo, x_hi)
def _apply_2d_hover_tip(c_cur, ax_o, xb, yb, pxb, pyb, col_h, tip_text, dpi_scale):
    c_cur["vline"].set_xdata([xb, xb])
    c_cur["hline"].set_ydata([yb, yb])
    c_cur["dot"].set_data([xb], [yb])
    c_cur["dot"].set_markerfacecolor(col_h)
    tip, bbox = c_cur["tip"], ax_o.bbox
    tip.xy = (xb, yb)
    flip_x, flip_y = (pxb + 175.0 * dpi_scale + 14.0) > bbox.x1, (pyb + 58.0 * dpi_scale + 14.0) > bbox.y1
    tip.set(position=(-12 if flip_x else 12, -12 if flip_y else 12), ha="right" if flip_x else "left", va="top" if flip_y else "bottom", text=tip_text)
    with suppress(Exception): tip.get_bbox_patch().set_edgecolor(col_h)
    for art in c_cur.values(): art.set_visible(True)
def _apply_scroll_zoom_ax(ax_o, ev, *, is_3d: bool = False):
    from .plot_data import _clamp_zoom_span_2d
    step = float(raw_s) if (raw_s := getattr(ev, "step", None)) is not None else 0.0
    scale = 0.85 if ((getattr(ev, "button", None) == "up") or (step > 0.0)) else (1.0 / 0.85)
    if is_3d:
        for getter, setter in ((ax_o.get_xlim, ax_o.set_xlim), (ax_o.get_ylim, ax_o.set_ylim), (ax_o.get_zlim, ax_o.set_zlim)):
            a0, a1 = getter()
            setter(*_clamp_zoom_span_2d(a0, a1, 0.5 * (a0 + a1), scale, min_span=1.0, max_span=6000.0))
        return None
    if ev.xdata is None or ev.ydata is None: return False
    new_xl = _clamp_zoom_span_2d(*ax_o.get_xlim(), float(ev.xdata), scale, min_span=1e-6, max_span=1e6)
    ax_o.set(xlim=new_xl, ylim=_clamp_zoom_span_2d(*ax_o.get_ylim(), float(ev.ydata), scale, min_span=1e-6, max_span=1e7))
    return new_xl
def _draw_3d_pin_record(ax_3d, rec, pin_seq: int, prev_rec):
    xp, yp, zp, col_p = float(rec.get("x", rec.get("t", 0.0))), float(rec.get("y", 0.0)), float(rec.get("z", 0.0)), rec.get("color", "#0284C7")
    dot_p = ax_3d.plot([xp], [yp], [zp], marker="o", ms=6.5, mec="#FFFFFF", mew=1.5, mfc=col_p, ls="none", animated=False, zorder=8)[0]
    lines_p = [f"#{pin_seq} {rec.get('label', '')}", f"({xp:.2f}, {yp:.2f}, {zp:.2f}) mm"]
    if prev_rec is not None: lines_p.append(f"dL={math.sqrt((xp - float(prev_rec.get('x', prev_rec.get('t', 0.0)))) ** 2 + (yp - float(prev_rec.get('y', 0.0))) ** 2 + (zp - float(prev_rec.get('z', 0.0))) ** 2):.2f} mm")
    return dot_p, ax_3d.text(xp, yp, zp, "\n".join(lines_p), fontsize=9, color="#0F172A", family="Segoe UI", bbox=dict(boxstyle="round,pad=0.30", fc="#FFFBEB", ec=col_p, lw=1.15, alpha=0.95), animated=False, zorder=9)
def _ring_wraparound_sig(ring):
    return (0, 0, 0, 0, 0, 0) if ring is None else tuple(int(getattr(ring, k, 0)) for k in ("lqr_count", "step_enc_count", "_head", "_se_head", "_lqr_total_written", "_se_total_written"))
def _get_lqr_snapshot_safe(app):
    for fn in (lambda: app._get_lqr_plot_snapshot() if hasattr(app, "_get_lqr_plot_snapshot") else None, lambda: getattr(app, "_lqr_vib_ring", None).snapshot() if getattr(app, "_lqr_vib_ring", None) is not None else None):
        with suppress(Exception):
            if isinstance(out := fn(), dict) and out: return out
    return {}
def _get_fft_snapshot_safe(app, fn1_ref: float = 12.252, fn2_ref: float = 14.539):
    with suppress(Exception):
        if hasattr(app, "_get_live_or_sim_fft") and isinstance(out := app._get_live_or_sim_fft(), dict) and out: return out
    if (ring := getattr(app, "_lqr_vib_ring", None)) is not None and getattr(ring, "step_enc_count", 0) >= 16:
        with suppress(Exception): return ring.compute_live_fft(fn1_hz=fn1_ref, fn2_hz=fn2_ref, fn3_hz=16.60)
    return {}
def _get_vib_fn1_fn2_safe(app) -> tuple[float, float]:
    fn1, fn2 = 12.252, 14.539
    with suppress(Exception):
        if isinstance(vp := (app.get_vib_config_params() if hasattr(app, "get_vib_config_params") else {}), dict): fn1, fn2 = float(vp.get("fn1_hz", 12.252)), float(vp.get("fn2_hz", 14.539))
    return fn1, fn2
def _wrap_toolbar_home(toolbar, before_fn, after_fn) -> None:
    orig_home = toolbar.home
    def _home(*a, **kw):
        _deactivate_toolbar_mode(toolbar)
        before_fn()
        with suppress(Exception):
            if callable(orig_home): orig_home(*a, **kw)
        _deactivate_toolbar_mode(toolbar)
        after_fn()
    toolbar.home = _home
class _InteractiveChartUX:
    """Unified canvas interaction engine shared by 12-Mode Charts, Single-Chart, and DoThi 2D windows."""
    def __init__(self, fig, canvas, toolbar, get_state, *, dpi_scale: float, hint_default: str, status_var, np_mod, is_single: bool = False, is_dothi: bool = False, **cbs):
        self.fig, self.canvas, self.toolbar, self.get_state, self.orig_draw = fig, canvas, toolbar, get_state, canvas.draw
        self.dpi_scale, self.hint_default, self.status_var, self.np, self.is_single, self.is_dothi = dpi_scale, hint_default, status_var, np_mod, is_single, is_dothi
        for k, dflt in (("get_ax_chid", None), ("get_all_2d_axes", lambda: ()), ("get_curve_lines", None), ("get_cursor_dict", None), ("get_all_cursors", None), ("get_legend", None), ("get_sync_x", lambda: False), ("is_cursor_enabled", lambda: True), ("on_pick", None), ("on_pin", None), ("on_reset_ax", None), ("on_ctx_menu", None), ("on_zoom_ax", None), ("format_hover", None), ("get_mode", lambda: ""), ("get_toolbar", None), ("ext_pan_state", None), ("resolve_ax", None), ("snap_ev_cb", None), ("apply_pan_cb", None), ("dothi_blit_cb", None)):
            setattr(self, k, cbs.get(k, dflt))
    _tb_mode = lambda self: getattr(self.get_toolbar() if callable(self.get_toolbar) else self.toolbar, "mode", "")
    def cancel_idle_draw(self) -> None:
        from .plot_data import _cancel_canvas_idle_draw
        _cancel_canvas_idle_draw(self.canvas)
    def _leg_bbox_for(self, st: dict, ax):
        if self.is_single: return st.get("leg_bbox")
        if not isinstance(lb := st.get("leg_bboxes"), dict): lb = st["leg_bboxes"] = {}
        if ax not in lb:
            leg, bb = (self.get_legend(ax) if callable(self.get_legend) else None), None
            if leg is not None and leg.get_visible():
                with suppress(Exception): bb = leg.get_window_extent()
            lb[ax] = bb
        return lb[ax]
    def invalidate_blit(self, *_args) -> None:
        if not isinstance(st := self.get_state(), dict): return
        st.update({"blit_ready": False, "blit_pending": False, "_had_hover_blit": False, "blit_bg": None, "blit_ax_bgs": None, "blit_union_bbox": None, "blit_bbox": None, "blit_limits": None, "leg_bbox": None, "leg_bboxes": None, "last_hover_key": None})
        if (fc3 := st.get("fc_3d")) is not None and hasattr(fc3, "mark_dirty"): fc3.mark_dirty()
    def _blit_region(self, bg, bbox, *, pairs=(), cursor_ax=None, show_cursor: bool = True, ax_bgs=None) -> bool:
        try:
            if ax_bgs is not None:
                for _, b_i in ax_bgs: self.canvas.restore_region(b_i)
            else: self.canvas.restore_region(bg)
            for ax_i, lns in pairs:
                for a in lns:
                    if a is not None and a.get_visible(): ax_i.draw_artist(a)
            if show_cursor and cursor_ax is not None and (c_d := self.get_cursor_dict(cursor_ax)):
                for a in c_d.values():
                    if a is not None and a.get_visible(): cursor_ax.draw_artist(a)
            self.canvas.blit(bbox)
            if not self.is_single: self.cancel_idle_draw()
            return True
        except Exception:
            self.invalidate_blit()
            return False
    def _blit_state_live(self, st: dict, pairs, cursor_ax, show_c: bool, use_fig_bbox: bool) -> bool:
        ax_bgs, ub = st.get("blit_ax_bgs"), st.get("blit_union_bbox")
        return self._blit_region(st["blit_bg"], self.fig.bbox, pairs=pairs, cursor_ax=cursor_ax, show_cursor=show_c) if (use_fig_bbox or ax_bgs is None or ub is None) else self._blit_region(st["blit_bg"], ub, pairs=pairs, show_cursor=False, ax_bgs=ax_bgs)
    def hide_hover(self, *, blit_now: bool = False) -> bool:
        if not isinstance(st := self.get_state(), dict): return False
        changed = _hide_cursor_dicts(self.get_all_cursors())
        st["hover_ax"] = st["last_hover_hit"] = st["last_3d_hover_key"] = st["last_hover_key"] = None
        if isinstance(lh := st.get("last_hover_dict"), dict): lh["active_ax"] = lh["snap"] = None
        if changed:
            _set_var_safe(self.status_var, self.hint_default)
            if blit_now and self.canvas is not None:
                if self.is_dothi:
                    if not (callable(self.dothi_blit_cb) and self.dothi_blit_cb(None)): self.canvas.draw_idle()
                elif not (((axes_now := self.get_all_2d_axes()) and self.blit_single_cursor(axes_now[0], False)) if self.is_single else (st.get("blit_ready") and self.blit_live_artists(include_cursor=False))): self.canvas.draw_idle()
        return changed
    def blit_live_artists(self, *, include_cursor: bool = True) -> bool:
        if not isinstance(st := self.get_state(), dict) or not st.get("blit_ready") or st.get("blit_bg") is None or not (axes_now := st.get("axes") or ()): return False
        if _bbox_sig(self.fig.bbox) != st.get("blit_bbox") or tuple((ax.get_xlim(), ax.get_ylim()) for ax in axes_now) != st.get("blit_limits"): return False
        cursor_ax = st.get("hover_ax") if include_cursor else None
        c_d = self.get_cursor_dict(cursor_ax) if cursor_ax is not None else None
        show_c, had_h = bool(c_d and any(a.get_visible() for a in c_d.values())), bool(st.get("_had_hover_blit", False))
        st["_had_hover_blit"] = show_c
        return self._blit_state_live(st, st.get("blit_live_pairs") or (), cursor_ax, show_c, show_c or had_h)
    def full_draw_and_cache_bg(self) -> None:
        self.cancel_idle_draw()
        if not isinstance(st := self.get_state(), dict): return self.orig_draw()
        h_ax, pairs, axes_now = st.get("hover_ax"), st.get("blit_live_pairs") or (), st.get("axes") or ()
        c_act = self.get_cursor_dict(h_ax) if h_ax is not None else None
        saved_v = {k: bool(a.get_visible()) for k, a in c_act.items()} if c_act else {}
        _hide_cursor_dicts(self.get_all_cursors())
        if self.get_mode() == "Quỹ đạo 3D" or not axes_now:
            st["blit_ready"], st["blit_bg"], st["leg_bboxes"] = False, None, None
            return self.orig_draw()
        live_lines = [ln for _, lns in pairs for ln in lns if ln is not None]
        for ln in live_lines: ln.set_animated(True)
        try:
            self.orig_draw()
            from matplotlib.transforms import Bbox
            st.update({"blit_bg": self.canvas.copy_from_bbox(self.fig.bbox), "blit_ax_bgs": tuple((ax, self.canvas.copy_from_bbox(ax.bbox)) for ax in axes_now), "blit_union_bbox": Bbox.union([ax.bbox for ax in axes_now]), "blit_bbox": _bbox_sig(self.fig.bbox), "blit_limits": tuple((ax.get_xlim(), ax.get_ylim()) for ax in axes_now), "leg_bboxes": _capture_leg_bboxes(axes_now, self.get_legend), "blit_ready": True})
        except Exception: st.update({"blit_ready": False, "blit_bg": None, "blit_ax_bgs": None, "blit_union_bbox": None, "leg_bboxes": None})
        finally:
            for ln in live_lines: ln.set_animated(False)
        if st.get("blit_ready"):
            st["_had_hover_blit"] = show_c = bool(h_ax is not None and c_act and any(saved_v.values()))
            if show_c:
                for k, a in c_act.items():
                    if saved_v.get(k, False): a.set_visible(True)
            if not self._blit_state_live(st, pairs, h_ax, show_c, show_c): self.orig_draw()
    def smart_canvas_draw(self) -> None:
        self.cancel_idle_draw()
        if isinstance(st := self.get_state(), dict):
            was_p, st["blit_pending"] = bool(st.get("blit_pending")), False
            if was_p and self.blit_live_artists(): return
        self.full_draw_and_cache_bg()
    def capture_single_bg(self, ax):
        st, bbox = self.get_state(), ax.bbox
        if float(bbox.width) <= 1.0 or float(bbox.height) <= 1.0: return None
        st.update({"blit_bg": (bg := self.canvas.copy_from_bbox(bbox)), "blit_bbox": _bbox_sig(bbox), "blit_limits": (ax.get_xlim(), ax.get_ylim()), "leg_bbox": None})
        if (leg := self.get_legend(ax)) is not None and leg.get_visible():
            with suppress(Exception): st["leg_bbox"] = leg.get_window_extent()
        return bg
    def ensure_single_bg(self, ax):
        st, c_d = self.get_state(), self.get_cursor_dict(ax)
        if hasattr(ax, "get_zlim") or c_d is None or not (hasattr(self.canvas, "copy_from_bbox") and hasattr(self.canvas, "restore_region")): return None
        if st.get("blit_bg") is not None and st.get("blit_bbox") == _bbox_sig(ax.bbox) and st.get("blit_limits") == (ax.get_xlim(), ax.get_ylim()): return st["blit_bg"]
        saved_v, st["_capturing_bg"] = [(a, bool(a.get_visible())) for a in c_d.values()], True
        try:
            for a in c_d.values(): a.set_visible(False)
            self.canvas.draw()
            return self.capture_single_bg(ax)
        except Exception:
            self.invalidate_blit()
            return None
        finally:
            st["_capturing_bg"] = False
            for a, was_v in saved_v: a.set_visible(was_v)
    blit_single_cursor = lambda self, ax, show_cursor: (bg := self.ensure_single_bg(ax)) is not None and self._blit_region(bg, ax.bbox, cursor_ax=ax, show_cursor=show_cursor)
    def on_single_draw(self, ev=None) -> None:
        if (axes_now := self.get_all_2d_axes()) and not (st := self.get_state()).get("_capturing_bg") and not st.get("_in_savefig") and hasattr(self.canvas, "copy_from_bbox") and (ev is None or getattr(ev, "canvas", self.canvas) is self.canvas):
            try: self.capture_single_bg(axes_now[0])
            except Exception: self.invalidate_blit()
    def snap_point(self, ax, ev_x: float, ev_y: float):
        if (ch_id := self.get_ax_chid(ax)) is None or not (cands := self.get_curve_lines(ax)): return None
        return _snap_nearest_curve_point(ax, ev_x, ev_y, cands, self.np, is_3d=(is_3d := hasattr(ax, "get_zlim")), include_x=(self.is_single and is_3d), extra_meta=None if self.is_single else {"mode": self.get_mode(), "ch_id": int(ch_id)})
    def _sync_other_2d(self, ax, xlim_fn) -> None:
        if self.get_sync_x():
            for o_ax in self.get_all_2d_axes():
                if o_ax is not ax:
                    o_ax.set_xlim(*xlim_fn(o_ax))
                    if (o_cid := self.get_ax_chid(o_ax)) is not None: self.on_zoom_ax(o_ax, o_cid)
    def apply_pan(self, ps: dict, ex_v: float, ey_v: float) -> None:
        if callable(self.apply_pan_cb): return self.apply_pan_cb(ps, ex_v, ey_v)
        if not isinstance(self.get_state(), dict): return
        x0, x1, y0, y1, dx_d, dy_d = _pan2d_delta(ps, ex_v, ey_v, (ax := ps["ax"]).bbox)
        ax.set(xlim=(x0 + dx_d, x1 + dx_d), ylim=(y0 + dy_d, y1 + dy_d))
        self.on_zoom_ax(ax, ps["ch_id"])
        self._sync_other_2d(ax, lambda o: (ps["xlims_all"].get(o, (x0, x1))[0] + dx_d, ps["xlims_all"].get(o, (x0, x1))[1] + dx_d))
        self.invalidate_blit()
        self.canvas.draw_idle()
    def on_scroll(self, ev) -> None:
        if (ax := getattr(ev, "inaxes", None)) is None or (ch_id := self.get_ax_chid(ax)) is None: return
        if not self.is_single: self.hide_hover(blit_now=False)
        if (new_xl := _apply_scroll_zoom_ax(ax, ev, is_3d=(is_3d := hasattr(ax, "get_zlim")))) is False: return
        self.on_zoom_ax(ax, ch_id)
        if not is_3d: self._sync_other_2d(ax, lambda _o: new_xl)
        self.invalidate_blit()
        self.canvas.draw_idle()
    def on_button_press(self, ev):
        if not isinstance(st := self.get_state(), dict): return None
        ax, is_shift = getattr(ev, "inaxes", None), _is_shift_event(ev)
        ch_id = self.get_ax_chid(ax) if ax is not None else None
        if getattr(ev, "button", None) == 3:
            st["pan_state"] = None
            return self.on_ctx_menu(ax, ev) if (ch_id is not None and callable(self.on_ctx_menu)) else None
        if self._tb_mode(): return st.__setitem__("tb_press_ax", ax if ch_id is not None else None)
        if ch_id is None or (self.is_dothi and hasattr(ax, "get_xlim3d")): return None
        eff_ax = self.resolve_ax(ax) if callable(self.resolve_ax) else ax
        if _is_event_in_legend(self.get_legend(eff_ax), ev, cached_bbox=self._leg_bbox_for(st, eff_ax)): return None
        if getattr(ev, "dblclick", False) and ev.button == 1 and not is_shift:
            st["pan_state"] = None
            if callable(self.on_reset_ax): self.on_reset_ax(ax, ch_id)
        elif ev.button == 1 and is_shift:
            st["pan_state"] = None
            if self.is_cursor_enabled() and ev.x is not None and ev.y is not None and (hit := (self.snap_ev_cb(eff_ax, ev, max_px=28.0) if callable(self.snap_ev_cb) else self.snap_point(eff_ax, float(ev.x), float(ev.y)))) is not None and callable(self.on_pin): self.on_pin(hit)
        elif (not hasattr(ax, "get_zlim")) and ev.button == 1 and ev.x is not None and ev.y is not None:
            st["pan_state"] = _pan2d_make(ax, ev.x, ev.y, xlims_all=({a_s: a_s.get_xlim() for a_s in self.get_all_2d_axes()} if self.get_sync_x() else None), extra=(None if self.is_dothi else {"ch_id": int(ch_id), "mode": self.get_mode()}))
        return None
    def on_motion(self, ev) -> None:
        if not isinstance(st := self.get_state(), dict) or _pan2d_step(st.get("pan_state"), getattr(ev, "x", None), getattr(ev, "y", None), self.apply_pan, on_activate=None if self.is_single else (lambda: self.hide_hover(blit_now=False))): return
        if not self.is_cursor_enabled(): return self.hide_hover(blit_now=True) if self.is_dothi else None
        if (self.ext_pan_state is not None and self.ext_pan_state.get("active")) or self._tb_mode(): return self.hide_hover(blit_now=False) if self.is_dothi else None
        ax, now_m = getattr(ev, "inaxes", None), time.perf_counter()
        is_3d = ax is not None and hasattr(ax, "get_zlim")
        ts_key = "last_3d_hover_ts" if (is_3d and not self.is_single) else "last_hover_ts"
        if (now_m - float(st.get(ts_key, 0.0))) < (0.040 if is_3d else 0.016): return
        st[ts_key] = now_m
        if isinstance(lh := st.get("last_hover_dict"), dict): lh["t"] = now_m
        if ax is None or (ch_id := self.get_ax_chid(ax)) is None: return self.hide_hover(blit_now=True)
        eff_ax = self.resolve_ax(ax) if callable(self.resolve_ax) else ax
        if getattr(ev, "x", None) is None or getattr(ev, "y", None) is None or _is_event_in_legend(self.get_legend(eff_ax), ev, cached_bbox=self._leg_bbox_for(st, eff_ax)): return self.hide_hover(blit_now=True)
        if (hit := (self.snap_ev_cb(eff_ax, ev, max_px=28.0) if callable(self.snap_ev_cb) else self.snap_point(eff_ax, float(ev.x), float(ev.y)))) is None: return self.hide_hover(blit_now=True)
        if hit.get("is_3d"):
            st["hover_ax"], st["last_hover_hit"] = eff_ax, hit
            _set_var_safe(self.status_var, self.format_hover(eff_ax, ch_id, hit)[1])
            return _update_3d_hover_dot(self.get_cursor_dict(eff_ax), hit, st, "last_hover_key" if self.is_single else "last_3d_hover_key", self.canvas, x_key="x" if self.is_single else "t")
        if (c_cur := self.get_cursor_dict(eff_ax)) is None: return
        if st.get("last_hover_key") == (h_key := (id(eff_ax), hit.get("series_key"), hit["t"], hit["y"])) and c_cur["dot"].get_visible(): return
        if not self.is_single: _hide_cursor_dicts(c_o for c_o in self.get_all_cursors() if (c_o is not c_cur and (not isinstance(c_o, tuple) or c_cur["dot"] not in c_o)))
        st["last_hover_key"], st["hover_ax"], st["last_hover_hit"] = h_key, eff_ax, hit
        tip_txt, bar_txt = self.format_hover(eff_ax, ch_id, hit)
        _apply_2d_hover_tip(c_cur, eff_ax, hit["t"], hit["y"], hit["px"], hit["py"], hit["color"], tip_txt, (float(eff_ax.figure.get_dpi() or 100.0) / 100.0) if (self.is_dothi and eff_ax.figure is not None) else self.dpi_scale)
        if isinstance(lh, dict): lh["active_ax"], lh["snap"] = eff_ax, hit
        _set_var_safe(self.status_var, bar_txt)
        if self.is_dothi:
            if not (callable(self.dothi_blit_cb) and self.dothi_blit_cb(eff_ax)): self.canvas.draw_idle()
        elif self.is_single:
            if not self.blit_single_cursor(eff_ax, True): self.canvas.draw_idle()
        elif not self.blit_live_artists(include_cursor=True): self.full_draw_and_cache_bg()
    def on_button_release(self, ev) -> None:
        if not isinstance(st := self.get_state(), dict): return
        _pan2d_flush(st.get("pan_state"), self.apply_pan)
        st["pan_state"], tb_ax = None, st.pop("tb_press_ax", None)
        if self.is_dothi: return
        if self._tb_mode():
            if (ax_tb := getattr(ev, "inaxes", None) or tb_ax) is not None and (cid_tb := self.get_ax_chid(ax_tb)) is not None:
                self.on_zoom_ax(ax_tb, cid_tb)
                if (not hasattr(ax_tb, "get_zlim")) and self.get_sync_x():
                    for o_ax in self.get_all_2d_axes():
                        if o_ax is not ax_tb and (o_cid := self.get_ax_chid(o_ax)) is not None: self.on_zoom_ax(o_ax, o_cid)
                self.invalidate_blit()
        elif (ax_ev := getattr(ev, "inaxes", None)) is not None and hasattr(ax_ev, "get_zlim"): self.invalidate_blit()
    def connect_all(self):
        ev_map = [("pick_event", self.on_pick), ("scroll_event", self.on_scroll), ("button_press_event", self.on_button_press), ("motion_notify_event", self.on_motion), ("button_release_event", self.on_button_release), ("axes_leave_event", lambda _e: self.hide_hover(blit_now=True)), ("figure_leave_event", lambda _e: self.hide_hover(blit_now=True))]
        if self.is_single: ev_map.extend((("resize_event", self.invalidate_blit), ("draw_event", self.on_single_draw)))
        return _connect_mpl(self.canvas, ev_map)
_SINGLE_MODE_SPECS = {
    "Mô-men & Trim LQR (N·m)": ("MÔ-MEN & TRIM LQR KHỚP K{k} (N·m / °/s)", "Mô-men & Trim LQR Khớp K{k}", 10, "Thời gian (s)", "N·m / °/s", "Chưa có dữ liệu 0xB1 hoặc mô phỏng LQR", "#0284C7", True,
                                (("tau", "τ LQR", "τ LQR (N·m)", "#0284C7", 1.85, "-", " N·m"), ("dhat", "d̂ DOB", "d̂ DOB (N·m)", "#B45309", 1.50, "--", " N·m"), ("trim", "w_trim", "w_trim (°/s)", "#15803D", 1.35, ":", " °/s"))),
    "Sai số Encoder & DOB (°)": ("SAI SỐ ENCODER & DOB KHỚP K{k} (°)", "Sai số Encoder & DOB Khớp K{k} (°)", 10, "Thời gian (s)", "Độ (°)", "Chưa có mẫu Encoder / 0xB1", "#DC2626", True,
                                 (("enc_err", "Sai số Enc", "Sai số Enc (°)", "#DC2626", 1.70, "-", "°"), ("vib_rms", "Rung RMS", "Rung RMS (°)", "#0F766E", 1.40, "--", "°"))),
    "Phổ Dao động FFT (Hz)": ("PHỔ DAO ĐỘNG FFT KHỚP K{k} (Hz)", "Phổ FFT K{k} (fn1={f1:.2f} Hz · fn2={f2:.2f} Hz · J3=16.60 Hz)", 10, "Tần số (Hz)", "Biên độ (°)", "Cần >= 16 mẫu Tính toán-vs-Encoder hoặc mô phỏng LQR", "#0369A1", False,
                              (("fft", "Biên độ FFT", "Biên độ FFT (°)", "#0369A1", 1.70, "-", "°"),)),
    "_err": ("SAI SỐ BÁM KHỚP K{k} (TÍNH TOÁN − ENC)", "Sai số bám khớp K{k} (°)", 10, "Thời gian (s)", "Sai số (°)", "Chưa có dữ liệu", "#DC2626", True, (("err", "Tính toán − ENC", "Tính toán − ENC", "#DC2626", 1.65, "-", "°"),)),
}
_GRID_STATIC_SPECS = {
    "err": ((("err", "Tính toán − ENC", "Δq", "#DC2626", 1.65, "-"),), "Sai số K{k}", "#1E293B", "Sai số (°)", "Sai số bám khớp: Tính toán − ENC (°)", 11, "Chưa có dữ liệu Live Tính toán/ENC", 0.8),
    "lqr": ((("plan", "τ LQR", "τ LQR (N·m)", "#0284C7", 1.8, "-"), ("step", "d̂ DOB", "d̂ DOB (N·m)", "#B45309", 1.4, "--"), ("enc", "w_trim", "w_trim (°/s)", "#15803D", 1.25, ":")),
            "Khớp K{k}", "#0F172A", "N·m / °/s", "Mô-men điều khiển LQR · Nhiễu DOB d̂ · Bù tốc w_trim", 11, "Chưa có dữ liệu 0xB1 hoặc mô phỏng LQR", 0.7),
    "enc_dob": ((("step", "Sai số Enc (°)", "Sai số Enc (°)", "#DC2626", 1.65, "-"), ("enc", "Rung RMS (°)", "Rung RMS (°)", "#0F766E", 1.35, "--")),
                "Khớp K{k}", "#0F172A", "Độ (°)", "Sai số Encoder (q_ref − q_hat) & Rung RMS theo 6 khớp (°)", 11, "Chưa có mẫu Encoder / 0xB1", 0.7),
}
def _render_fft_axis(ln, freqs, amp_m, j_idx: int, show: bool, np_mod, *, pd_mod=None, fill_poly=None, bounds_out=None, ax_obj=None, dec_max: int = 0) -> None:
    if show:
        f_v, a_v = _extract_fft_axis_amp(freqs, amp_m, j_idx, np_mod)
        if dec_max > 0 and pd_mod is not None and len(f_v) > dec_max + 80: f_v, a_v = pd_mod._decimate_minmax_budget(f_v, a_v, dec_max)
        ln.set_visible(True)
        ln.set_data(f_v, a_v)
        if fill_poly is not None: _update_err_fill_poly(fill_poly, f_v, a_v, np_mod)
        if bounds_out is not None and ax_obj is not None and len(f_v) > 0 and len(af := (a_v if (pd_mod is not None and pd_mod._fast_all_finite(a_v)) else a_v[np_mod.isfinite(a_v)])): _accum_bounds(bounds_out, ax_obj, (float(f_v[0]), float(f_v[-1]), float(np_mod.min(af)), float(np_mod.max(af))))
    else:
        ln.set_data([], [])
        ln.set_visible(False)
        if fill_poly is not None: _update_err_fill_poly(fill_poly, None, None, np_mod)
def _app_open_single_chart_window(self, mode: str, ch_id: int = 0):
    """Mở riêng cửa sổ phóng to cho đúng đồ thị con thuộc đủ các chế độ biểu đồ."""
    if mode in (j_map := {"Góc 6 khớp (°)": "vi_tri", "Vận tốc góc (°/s)": "van_toc", "Gia tốc góc (°/s²)": "gia_toc"}): return self._open_views_joint_window(che_do=j_map[mode], initial_joint=int(ch_id))
    if mode in (c_map := {"Vị trí TCP (mm)": "vi_tri", "Vận tốc TCP (mm/s)": "van_toc", "Gia tốc TCP (mm/s²)": "gia_toc", "Góc R-P-Y (°)": "rpy"}): return self._open_views_cartesian_window(mode=c_map[mode], single_table=True, initial_comp=(("x", "y", "z", "tangential")[int(ch_id)] if 0 <= int(ch_id) < 4 else None))
    import numpy as np
    from modules import plot_data as _pd
    _ensure_mpl_vn_fonts()
    sub, fig, dpi_scale, _eff_dpi, ui = _make_chart_shell(self.root, 900, 620, 680, 480, 24.0, 124.0, bg="#f1f5f9")
    sub_state = {"closing": False, "after_id": None, "user_zoomed": False, "pan_state": None, "last_pre_sig": None, "last_sig": None, "last_hover_ts": 0.0, "vis": {k: True for k in ("plan", "step", "enc", "err", "tau", "dhat", "trim", "enc_err", "vib_rms", "fft")}, "cids": (), "blit_bg": None, "blit_bbox": None, "blit_limits": None, "_capturing_bg": False, "_in_savefig": False, "grid_on": True, "paused": False, "err_fill": None, "pinned": [], "pinned_artists": [], "fft_vlines": [], "fft_fn_key": None}
    top_bar = _pack_w(ttk.Frame(sub, padding=(8, 4)), side="top", fill="x")
    btn_sub_reset, btn_sub_clear_pins = _pack_w(ui.make_btn(top_bar, "Reset Zoom", role="neutral", compact=True), side="left", padx=(0, 4)), _pack_w(ui.make_btn(top_bar, "Xóa ghim", role="neutral", compact=True), side="left", padx=(0, 6))
    sub_hint = "Chuột: Lăn=Zoom | Kéo trái=Pan/Xoay 3D | Shift+Click=Ghim | Nhấp đúp/R=Reset | G=Lưới | P=Tạm dừng | L=Chú thích"
    ttk.Label(top_bar, text=sub_hint, font=ui.FONT_UI, foreground="#475569").pack(side="left", padx=4)
    sub_cursor = None
    _wrap_savefig_hide_artists(fig, lambda: sub_cursor.values() if sub_cursor is not None else (), flag_state=sub_state)
    canvas, toolbar = _embed_mpl_canvas_toolbar(sub, fig)
    sub_bottom_var = tk.StringVar(master=sub, value=sub_hint)
    tk.Label(sub, textvariable=sub_bottom_var, width=1, anchor="w", font=ui.FONT_UI, bg="#f1f5f9", fg="#334155", padx=8, pady=3).pack(side="bottom", fill="x")
    is_3d, is_lqr, is_enc_dob, is_fft = (mode == "Quỹ đạo 3D", mode == "Mô-men & Trim LQR (N·m)", mode == "Sai số Encoder & DOB (°)", mode == "Phổ Dao động FFT (Hz)")
    j_idx, pick_map, (x_sym, x_unit) = max(0, min(5, int(ch_id))), {}, (("f", "Hz") if is_fft else ("t", "s"))
    fn1_ref, fn2_ref = _get_vib_fn1_fn2_safe(self) if is_fft else (12.252, 14.539)
    series_meta, fill_poly = (), None
    if is_3d:
        sub.title("QUỸ ĐẠO 3D TCP (PHÓNG TO RIÊNG)")
        ax, sub_lines, sub_cursor = _init_3d_tcp_ax(fig, "Quỹ đạo đầu bút TCP 3D")
        empty_txt, leg, s_keys = fig.text(0.5, 0.5, "Chưa có dữ liệu", ha="center", va="center", fontsize=11, color="#64748B", fontweight="bold"), _make_top_legend(ax, is_3d=True), ("plan", "enc")
    else:
        ax = fig.add_subplot(111)
        _pd._style_matlab_axes(ax)
        w_t, a_t, t_fs, xl, yl, emp_msg, acc_c, has_hz, l_defs = _SINGLE_MODE_SPECS.get(mode, _SINGLE_MODE_SPECS["_err"])
        if has_hz: ax.axhline(0.0, color="#64748B", lw=0.8, ls=":")
        sub.title(w_t.format(k=j_idx + 1))
        sub_lines = {sk_d: ax.plot([], [], color=col_d, lw=lw_d, ls=ls_d, antialiased=True, label=lbl_d)[0] for sk_d, _sh, lbl_d, col_d, lw_d, ls_d, _u in l_defs}
        s_keys, series_meta = tuple(sub_lines.keys()), tuple((sk_d, sh_d, col_d, sub_lines[sk_d], unit_d) for sk_d, sh_d, _l, col_d, _lw, _ls, unit_d in l_defs)
        if is_fft or not (is_lqr or is_enc_dob):
            fill_poly = sub_state["err_fill"] = ax.fill([0.0, 0.0], [0.0, 0.0], color=("#0369A1" if is_fft else "#DC2626"), alpha=0.12, lw=0)[0]
            fill_poly.set_visible(False)
        empty_txt = ax.text(0.5, 0.5, emp_msg, ha="center", va="center", transform=ax.transAxes, fontsize=10, color="#64748B")
        ax.set_title(a_t.format(k=j_idx + 1, f1=fn1_ref, f2=fn2_ref), loc="left", pad=6, fontsize=int(t_fs), fontweight="bold", color="#1E293B")
        ax.set(xlabel=xl, ylabel=yl)
        for lbl_a in (ax.xaxis.label, ax.yaxis.label): lbl_a.set(fontsize=9, fontweight="bold", color="#334155")
        leg = _make_top_legend(ax, ncol=len(s_keys), handlelength=1.5)
        fig.subplots_adjust(left=0.10, right=0.97, top=0.88, bottom=0.12)
        sub_cursor = _make_hover_cursor_2d(ax, acc_c, family="Segoe UI", ms=6.5, mew=1.5, pad=0.38, lw=1.2, offset=(12, 12), parse_math=False)
    _update_legend_items(leg, s_keys, pick_map=pick_map)
    def _sync_sub_fft_vlines(f1: float, f2: float):
        if sub_state["fft_fn_key"] != (fk := (round(f1, 3), round(f2, 3))):
            _remove_artists(sub_state["fft_vlines"])
            sub_state["fft_vlines"], sub_state["fft_fn_key"] = [ax.axvline(xv, color=c, lw=lw, ls=ls, alpha=al, label="_nolegend_") for xv, c, lw, ls, al in _fft_vline_specs(f1, f2, lw_main=1.1, lw_j3=1.0, al_j3=0.75)], fk
    if is_fft: _sync_sub_fft_vlines(fn1_ref, fn2_ref)
    _sub_redraw_pins = lambda: _draw_pin_records(sub_state.get("pinned"), sub_state["pinned_artists"], is_3d=is_3d, resolve_fn=lambda r: None if ((sk_p := r.get("series_key")) is not None and not sub_state["vis"].get(sk_p, True)) else (ax, 0), x_sym=x_sym, x_unit=x_unit, pad=0.30, y_prec=4, signed_y=True, rate_slash=True)
    def _refresh_sub(force_sub: bool = False):
        if sub_state["closing"] or not _tk_alive(sub) or (not force_sub and sub_state.get("paused")): return
        pts_now, hist_now = _resolve_chart_points(self), self._live_chart_history
        f1_cur, f2_cur = _get_vib_fn1_fn2_safe(self) if is_fft else (fn1_ref, fn2_ref)
        pre_sig = (id(pts_now), len(pts_now) if pts_now is not None else 0, _live_hist_sig(hist_now), _ring_wraparound_sig(getattr(self, "_lqr_vib_ring", None)), (id(getattr(self, "_last_vib_diag", None)), id(getattr(self, "_last_lqr_comparison", None))), _vib_mon_sig(self), (round(f1_cur, 3), round(f2_cur, 3)) if is_fft else None, tuple((k, sub_state["vis"][k]) for k in s_keys), len(sub_state.get("pinned") or ()), sub_state["user_zoomed"])
        if not force_sub and sub_state.get("last_pre_sig") == pre_sig: return
        sub_state["last_pre_sig"] = pre_sig
        snap_now, fft_now = (_get_lqr_snapshot_safe(self) if (is_lqr or is_enc_dob) else None), (_get_fft_snapshot_safe(self, f1_cur, f2_cur) if is_fft else None)
        extra_sig = None
        if isinstance(snap_now, dict):
            t_sn, t_se = snap_now.get("t_s"), snap_now.get("t_step_enc")
            extra_sig = (len(t_sn) if t_sn is not None else 0, float(t_sn[-1]) if (t_sn is not None and len(t_sn) > 0) else -1.0, len(t_se) if t_se is not None else 0, float(t_se[-1]) if (t_se is not None and len(t_se) > 0) else -1.0)
        elif isinstance(fft_now, dict):
            fr_s, pk_amps = fft_now.get("freqs_hz"), fft_now.get("peak_amp_deg")
            extra_sig = (int(fft_now.get("n_samples", 0) or 0), len(fr_s) if fr_s is not None else 0, round(float(fft_now.get("dominant_freq_hz", 0.0) or 0.0), 4), round(float(fft_now.get("dominant_rms_deg", 0.0) or 0.0), 6), tuple(round(float(v), 6) for v in pk_amps) if pk_amps is not None else ())
        if not force_sub and sub_state["last_sig"] == (pre_sig, extra_sig): return
        sub_state["last_sig"], mx_sub = (pre_sig, extra_sig), 0.08
        if is_3d:
            _, _, xc, _ = self._compute_planned_xyz_rpy_cached(pts_now)
            _, _, _, _, _, xe, _ = _live_hist_arrays(hist_now, _pd, np, need_tcp=True)
            empty_txt.set_visible(not ((xc is not None and len(xc) >= 2) or (xe is not None and len(xe) >= 1)))
            for sk, mat in (("plan", xc), ("enc", xe)): _set_3d_line_mat(sub_lines[sk], mat, sub_state["vis"][sk], max_pts=1200)
            if not sub_state["user_zoomed"]: _autoscale_3d_axes_from_mats(ax, [m for sk, m in (("plan", xc), ("enc", xe)) if sub_state["vis"][sk] and m is not None and len(m) >= 1], np)
        elif is_lqr or is_enc_dob:
            if is_lqr:
                t_a, cols = (snap_now.get("t_s") if isinstance(snap_now, dict) else None), tuple(_extract_col_1d(snap_now.get(k), j_idx, np) if isinstance(snap_now, dict) else None for k in ("tau_nm", "d_hat_nm", "w_trim_deg_s"))
                pairs_s = (("tau", cols[0]), ("dhat", cols[1]), ("trim", cols[2]))
            else:
                t_a, ee_c, vr_c = _extract_enc_dob_series(snap_now, np, j_idx=j_idx, hist=hist_now)
                cols, pairs_s = (ee_c, vr_c), (("enc_err", ee_c), ("vib_rms", vr_c))
            empty_txt.set_visible(not (has_d := t_a is not None and len(t_a) >= 2 and cols[0] is not None and len(cols[0]) >= 2))
            ta = np.asarray(t_a, dtype=np.float64).ravel() if has_d else None
            for sk, arr_s in pairs_s: _set_decimated_line_xy(sub_lines[sk], ta, arr_s if (has_d and arr_s is not None and len(arr_s) >= 2) else None, sub_state["vis"].get(sk, True), _pd)
            ax._left_title.set_text((f"LQR Khớp K{j_idx + 1} · |τ|_max={_rms_max_stats(cols[0], np)[1]:.2f} N·m | |d̂|_max={_rms_max_stats(cols[1], np)[1]:.2f} N·m" if has_d else f"Mô-men & Trim LQR Khớp K{j_idx + 1}") if is_lqr else (f"Sai số Encoder & DOB K{j_idx + 1} · RMS={(st_e := _rms_max_stats(cols[0], np))[0]:.3f}° Max={st_e[1]:.3f}°" if has_d else f"Sai số Encoder & DOB Khớp K{j_idx + 1} (°)"))
        elif is_fft:
            mx_sub = 0.05
            _sync_sub_fft_vlines(f1_cur, f2_cur)
            freqs, amp_m, pks, rmss = (fft_now.get(k) if isinstance(fft_now, dict) else None for k in ("freqs_hz", "amp_deg", "peak_freq_hz", "vib_rms_deg"))
            empty_txt.set_visible(not (has_fft := freqs is not None and amp_m is not None and len(freqs) >= 2))
            _render_fft_axis(sub_lines["fft"], freqs, amp_m, j_idx, show_f := (has_fft and bool(sub_state["vis"].get("fft", True))), np, fill_poly=fill_poly)
            ax._left_title.set_text(_fmt_fft_title(j_idx, pks, rmss, show_f, f"Phổ FFT K{j_idx + 1} (fn1={f1_cur:.2f} Hz · fn2={f2_cur:.2f} Hz · J3=16.60 Hz)", prefix="Phổ FFT K", suffix=f" (fn1={f1_cur:.2f}, fn2={f2_cur:.2f}, J3=16.60 Hz)"))
        else:
            t_l, qs_l, qe_l, *_ = _live_hist_arrays(hist_now, _pd, np, need_tcp=False)
            empty_txt.set_visible(not (has_live := t_l is not None and len(t_l) >= 1))
            err = None
            if has_live and qe_l is not None:
                tp_s, qp_s, _, _ = self._compute_planned_xyz_rpy_cached(pts_now) if pts_now else (None, None, None, None)
                with np.errstate(invalid="ignore"): err = (np.interp(t_l, tp_s, qp_s[:, j_idx]) - qe_l[:, j_idx]) if (tp_s is not None and qp_s is not None and len(tp_s) >= 2) else ((qs_l[:, j_idx] - qe_l[:, j_idx]) if qs_l is not None else None)
            _set_decimated_line_xy(sub_lines["err"], t_l, err, show_e := (has_live and bool(sub_state["vis"]["err"])), _pd)
            _update_err_fill_poly(fill_poly, *((sub_lines["err"].get_xdata(), sub_lines["err"].get_ydata(), np) if show_e else (None, None, np)))
            ax._left_title.set_text(f"Sai số K{j_idx + 1} · RMS={(st_e := _rms_max_stats(err, np))[0]:.3f}° Max={st_e[1]:.3f}°" if show_e else f"Sai số bám khớp K{j_idx + 1} (°)")
        if not is_3d and not sub_state["user_zoomed"]: _autoscale_2d_ax_excluding(ax, list(sub_cursor.values() if sub_cursor is not None else ()) + list(sub_state.get("pinned_artists") or ()), mx=mx_sub, my=0.15) if _has_visible_finite_2d_data(sub_lines.values()) else _reset_empty_2d_ax(ax)
        _sub_redraw_pins()
        _update_legend_items(leg, s_keys, vis_fn=lambda sk: sub_state["vis"].get(sk, True))
        ux.invalidate_blit()
        canvas.draw_idle()
    def _reset_sub_zoom(*_args):
        _deactivate_toolbar_mode(toolbar)
        sub_state["user_zoomed"] = False
        ux.invalidate_blit()
        if is_3d and hasattr(ax, "view_init"): ax.view_init(elev=30, azim=-60)
        _refresh_sub(force_sub=True)
    _sub_sync_pins = lambda: (_sub_redraw_pins(), ux.invalidate_blit(), canvas.draw_idle())
    _sub_clear_pins = lambda: (sub_state["pinned"].clear(), _sub_sync_pins())
    _sub_pin_hit = lambda hit_d: (sub_state["pinned"].append(dict(hit_d)), _sub_sync_pins()) if isinstance(hit_d, dict) else None
    cands_3d = tuple((sk, sh, col, sub_lines[sk]) for sk, sh, _l, col, _lw, _ls in _STD_2LINES) if is_3d else series_meta
    ux = _InteractiveChartUX(fig, canvas, toolbar, lambda: sub_state, dpi_scale=dpi_scale, hint_default=sub_hint, status_var=sub_bottom_var, np_mod=np, is_single=True, get_ax_chid=lambda a: j_idx if a is ax else None, get_all_2d_axes=lambda: () if is_3d else (ax,), get_curve_lines=lambda a: cands_3d if a is ax else (), get_cursor_dict=lambda a: sub_cursor if a is ax else None, get_all_cursors=lambda: (sub_cursor,) if sub_cursor is not None else (), get_legend=lambda a: leg if a is ax else None, on_pick=lambda ev: ((sk := pick_map.get(ev.artist)) is not None) and (sub_state["vis"].__setitem__(sk, not bool(sub_state["vis"].get(sk, True))), _refresh_sub(force_sub=True)), on_pin=_sub_pin_hit, on_reset_ax=lambda _a, _c: _reset_sub_zoom(), on_zoom_ax=lambda _a, _c: sub_state.__setitem__("user_zoomed", True), format_hover=lambda _ax, _cid, hit_h: (("", f"[3D · {hit_h['label']}] X = {hit_h['x']:.2f} mm | Y = {hit_h['y']:.2f} mm | Z = {hit_h['z']:.2f} mm   (Shift+Click để ghim | Ghim: {len(sub_state.get('pinned') or ())})") if hit_h.get("is_3d") else (f"K{j_idx + 1} · {hit_h.get('label', mode)}\n{x_sym} = {hit_h['t']:.3f} {x_unit}\ny = {hit_h['y']:+.4f}{hit_h.get('unit', '°')}", f"[K{j_idx + 1} · {hit_h.get('label', mode)}] {x_sym} = {hit_h['t']:.3f} {x_unit} | y = {hit_h['y']:+.4f}{hit_h.get('unit', '°')}   (Shift+Click để ghim | Ghim: {len(sub_state.get('pinned') or ())})")), get_mode=lambda: mode)
    btn_sub_reset.configure(command=_reset_sub_zoom)
    btn_sub_clear_pins.configure(command=_sub_clear_pins)
    _wrap_toolbar_home(toolbar, lambda: sub_state.__setitem__("user_zoomed", False), _reset_sub_zoom)
    sub_state["cids"] = ux.connect_all()
    def _toggle_sub(what: str):
        if what == "grid":
            sub_state["grid_on"] = not sub_state["grid_on"]
            _apply_grid_visible((ax,), sub_state["grid_on"])
        elif what == "legend" and leg is not None: leg.set_visible(not leg.get_visible())
        elif what == "pause":
            sub_state["paused"] = not sub_state["paused"]
            sub_bottom_var.set(f"[TẠM DỪNG] {sub_hint}" if sub_state["paused"] else sub_hint)
            return _refresh_sub(force_sub=True) if not sub_state["paused"] else None
        ux.invalidate_blit()
        canvas.draw_idle()
    _export_sub_png = lambda path=None, dpi=300: _export_figure_png(sub, fig, path, dpi=dpi, default_name=f"bieu_do_con_K{j_idx + 1}_300dpi.png", status_cb=sub_bottom_var.set)
    _bind_chart_hotkeys(sub, ((("<r>", "<R>", "<Home>"), _reset_sub_zoom), (("<g>", "<G>"), lambda: _toggle_sub("grid")), (("<p>", "<P>"), lambda: _toggle_sub("pause")), (("<l>", "<L>"), lambda: _toggle_sub("legend")), (("<c>", "<C>"), _sub_clear_pins), (("<Control-s>", "<Control-S>"), _export_sub_png)))
    _refresh_sub(force_sub=True)
    if not is_3d and sub_cursor is not None: ux.ensure_single_bg(ax)
    _attach_poll_close(sub, sub_state, "after_id", 300, lambda: _refresh_sub(force_sub=False), lambda: (ux.invalidate_blit(), _pd._teardown_mpl_tk_widgets(canvas, toolbar, list(sub_state.get("cids") or ())), _pd._close_mpl_figure(fig)), run_first=False)
    self._register_child_chart_window(_set_win_attrs(sub, fig=fig, axes=fig.axes, mode=mode, ch_id=j_idx, sub_lines=sub_lines, refresh_sub=_refresh_sub, reset_zoom=_reset_sub_zoom, clear_pins=_sub_clear_pins, pin_point=_sub_pin_hit, sub_state=sub_state, export_png=_export_sub_png))
    return sub
def _sync_series_bar_for_mode(st_obj: dict, mode_k: str) -> None:
    if not isinstance(st_obj, dict): return
    grp_s, specs = _SERIES_GROUP_MAP.get(mode_k, _DEFAULT_SERIES_GROUP)
    ser_dict = (st_obj.__setitem__("series_state", by_grp.setdefault(grp_s, {"plan": True, "step": True, "enc": True, "legend": True})) or st_obj["series_state"]) if isinstance(by_grp := st_obj.get("series_state_by_group"), dict) else (st_obj.get("series_state") or {"plan": True, "step": True, "enc": True, "legend": True})
    btns, style_fn, col_map = st_obj.get("series_btns") or {}, st_obj.get("style_toggle"), st_obj.get("series_colors")
    for k_s, _txt_s, col_s in specs:
        if isinstance(col_map, dict): col_map[k_s] = col_s
        if (btn := btns.get(k_s)) is not None:
            with suppress(Exception): btn.pack_forget()
    for k_s, txt_s, col_s in specs:
        if (btn := btns.get(k_s)) is not None and txt_s is not None:
            with suppress(Exception):
                btn.configure(text=txt_s)
                if callable(style_fn): style_fn(btn, bool(ser_dict.get(k_s, True)), col_s)
                btn.pack(side="left", padx=(0, 3))
    st_obj["last_bar_mode"] = mode_k
def _get_sub_vis_default(sub_vis: dict, mode_k: str, ch_id: int, ser: dict | None = None) -> dict:
    key = (mode_k, int(ch_id))
    if (entry := sub_vis.get(key)) is None: entry = sub_vis[key] = ({"plan": bool(ser["plan"]), "step": bool(ser["step"]), "enc": bool(ser["enc"]), "err": bool(ser["step"] or ser["enc"]), "legend": bool(ser["legend"])} if isinstance(ser, dict) else {"plan": True, "step": True, "enc": True, "err": True, "legend": True})
    elif "err" not in entry: entry["err"] = bool(entry.get("step", True) or entry.get("enc", True))
    return entry
def _app_open_charts_window(self, initial_mode: str = "Góc 6 khớp (°)"):
    """Mở cửa sổ Toplevel biểu đồ đa chế độ gọn, giữ singleton self._charts_win (B1-I08-F05)."""
    if (existing := self._charts_win) is not None:
        if _tk_alive(existing):
            if initial_mode in self.CHART_MODES and isinstance(self._charts_state, dict):
                self._charts_state["mode_var"].set(initial_mode)
                self._sync_chart_channel_bar()
                self._render_charts_window(force=True)
            existing.deiconify()
            existing.lift()
            return existing
        self._close_charts_window()
    import numpy as np
    from modules import plot_data as _pd
    _ensure_mpl_vn_fonts()
    win, fig, dpi_scale, eff_dpi, ui = _make_chart_shell(self.root, 1180, 680, 860, 560, 24.0, 155.0, bg="#f8fafc", pos_xy=(30, 20))
    win.title("BIỂU ĐỒ ĐỘNG HỌC & TELEMETRY ROBOT 6-DOF")
    bar = _pack_w(tk.Frame(win, bg="#f1f5f9"), fill="x", padx=8, pady=(6, 4))
    mode_var = tk.StringVar(master=win, value=initial_mode if initial_mode in self.CHART_MODES else self.CHART_MODES[0])
    status_var, chan_lbl_var = tk.StringVar(master=win, value="Sẵn sàng"), tk.StringVar(master=win, value="Khớp:")
    hint_default = "Chuột: Lăn=Zoom | Kéo trái=Pan | Shift+Click=Ghim | Phím: R=Reset G=Lưới P=Dừng L=Chú thích 1-9/←→=Chế độ"
    bottom_coord_var, sync_x_var = tk.StringVar(master=win, value=hint_default), tk.BooleanVar(master=win, value=True)
    cursor_var, cursor_enabled = tk.BooleanVar(master=win, value=True), {"on": True}
    row0 = _pack_w(tk.Frame(bar, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1, padx=8, pady=4), fill="x", pady=(0, 4))
    tk.Label(row0, text="Biểu đồ:", font=ui.FONT_UI_BOLD, bg="#ffffff", fg="#334155").pack(side="left", padx=(0, 6))
    cmb_mode = _pack_w(ttk.Combobox(row0, textvariable=mode_var, values=self.CHART_MODES, width=20, state="readonly"), side="left", fill="y", padx=(0, 4))
    def _reset_all_charts_zoom_safe() -> None:
        if not isinstance(st_now := self._charts_state, dict): return
        _deactivate_toolbar_mode(st_now.get("toolbar"))
        st_now["user_zoomed"].clear()
        st_now["last_pin_sig"], st_now["force_rescale_once"] = None, True
        if callable(st_now.get("invalidate_blit")): st_now["invalidate_blit"]()
        c_map_z, pin_all_z, curve_map_z, axes_2d_z, rescaled_2d = st_now.get("cursor_artists") or {}, st_now.get("pinned_artists") or (), st_now.get("ax_curve_lines") or {}, [], []
        for ax_i in st_now.get("axes") or ():
            if hasattr(ax_i, "view_init"): ax_i.view_init(elev=30, azim=-60)
            else:
                axes_2d_z.append(ax_i)
                if not _has_visible_finite_2d_data(ln for _, _, _, ln in (curve_map_z.get(ax_i) or ())): _reset_empty_2d_ax(ax_i)
                elif _autoscale_2d_ax_excluding(ax_i, list(c_d.values() if isinstance(c_d := c_map_z.get(ax_i), dict) else ()) + [p for p in pin_all_z if getattr(p, "axes", None) is ax_i], mx=0.10, my=0.22): rescaled_2d.append(ax_i)
        if bool(sync_x_var.get()): _sync_2d_xlims(axes_2d_z, rescaled_2d)
        self._render_charts_window(force=True)
    _style_toggle_btn = lambda btn_w, active, _on_bg="": btn_w.configure(text=(f"{'● ' if bool(active) else '○ '}{raw}" if (raw := str(btn_w.cget("text") or "").lstrip("●○ ").strip()) else ""), style=("UI.ToggleOnCompact.TButton" if bool(active) else "UI.ToggleOffCompact.TButton"))
    _toggle_cursor_mode = lambda: (cursor_enabled.__setitem__("on", bool(cursor_var.get())), (not cursor_enabled["on"]) and isinstance(st_c := self._charts_state, dict) and callable(st_c.get("hide_hover_cursor")) and st_c["hide_hover_cursor"](blit_now=True))
    _open_detached_child_panel = lambda: self._open_single_chart_window(cur_m := mode_var.get(), next((i for i, on in enumerate(flags_c) if on), 0) if (flags_c := chan_state.get(self._chart_channel_spec(cur_m)[0])) else 0)
    def _collect_charts_csv():
        st_c, cur_m = self._charts_state or {}, mode_var.get()
        mk, ma, _ = _CHART_MODE_SPECS.get(cur_m, ("joint", "pos", ""))
        pts_c, hist_c, rows = _resolve_chart_points(self), self._live_chart_history, []
        emit = lambda tag, ta, m, nc=6: rows.extend((tag, float(ta[i]), *(float(m[i, j]) for j in range(nc))) for i in range(min(len(ta), len(m)))) if (ta is not None and m is not None and len(ta) > 0 and m.ndim == 2 and m.shape[1] >= nc) else None
        if mk == "fft":
            fr, am = ((f_res.get("freqs_hz"), f_res.get("amp_deg")) if isinstance(f_res := _get_fft_snapshot_safe(self, *_get_vib_fn1_fn2_safe(self)), dict) else (None, None))
            if fr is not None and am is not None:
                f_v, cols_f = np.asarray(fr, dtype=np.float64).ravel(), [_extract_fft_axis_amp(fr, am, j, np)[1] for j in range(6)]
                rows = [(float(f_v[i]), *(float(cols_f[j][i]) for j in range(6))) for i in range(min(len(f_v), *(len(c) for c in cols_f)))]
            return ("freq_hz", *(f"k{j + 1}_amp_deg" for j in range(6))), rows
        if mk in ("lqr", "enc_dob"):
            sn = _get_lqr_snapshot_safe(self) or {}
            for k_s in (("tau_nm", "d_hat_nm", "w_trim_deg_s") if mk == "lqr" else ("enc_err_deg", "vib_rms_deg")):
                if sn.get(k_s) is not None: emit(k_s, sn.get("t_s"), np.asarray(sn[k_s], dtype=np.float64))
            if not rows and mk == "enc_dob":
                t_l, qs, qe, *_ = _live_hist_arrays(hist_c, _pd, np, need_tcp=False)
                with np.errstate(invalid="ignore"): emit("enc_err_deg", t_l, qs - qe if (qs is not None and qe is not None) else None)
            return ("series", "t_s", *(f"k{j + 1}" for j in range(6))), rows
        if mk in ("tcp", "3d"):
            t_p, xyz_p, rpy_p = _resolve_plan_tcp(pts_c, st_c, float(self._active_d6_mm()), _pd, np)
            t_l, _, _, xs, rs, xe, re_ = _live_hist_arrays(hist_c, _pd, np, need_tcp=True)
            if (sub_tcp := ma[0] if (mk == "tcp" and isinstance(ma, tuple)) else "xyz") in ("vel", "acc"):
                ord_c, vi = (1, 0) if sub_tcp == "vel" else (2, 1)
                for tag, t_a, xyz_a in (("plan", t_p, xyz_p), ("enc", t_l, xe)): emit(tag, t_a, _compute_tcp_vel_acc(t_a, xyz_a, _pd, np, order=ord_c)[vi], 4)
                return (("series", "t_s", "vx_mm_s", "vy_mm_s", "vz_mm_s", "v_norm_mm_s") if sub_tcp == "vel" else ("series", "t_s", "ax_mm_s2", "ay_mm_s2", "az_mm_s2", "a_norm_mm_s2")), rows
            for tag, t_a, xyz_a, rpy_a in (("plan", t_p, xyz_p, rpy_p), ("enc", t_l, xe, re_)):
                if t_a is not None and xyz_a is not None and (n_r := min(len(t_a), len(xyz_a))) > 0:
                    has_r = rpy_a is not None and len(rpy_a) >= n_r
                    rows.extend((tag, float(t_a[i]), float(xyz_a[i, 0]), float(xyz_a[i, 1]), float(xyz_a[i, 2]), *(float(rpy_a[i, c]) if has_r else "" for c in range(3))) for i in range(n_r))
            return ("series", "t_s", "x_mm", "y_mm", "z_mm", "roll_deg", "pitch_deg", "yaw_deg"), rows
        t_l, qs, qe, *_ = _live_hist_arrays(hist_c, _pd, np, need_tcp=False)
        arr_p = np.asarray(pts_c, dtype=np.float64) if (pts_c is not None and len(pts_c) >= 1) else None
        t_p, q_p = (arr_p[:, 0], arr_p[:, 1:7]) if (arr_p is not None and arr_p.ndim == 2 and arr_p.shape[1] >= 7) else (None, None)
        if mk == "err":
            with np.errstate(invalid="ignore"):
                q_ref_e = np.column_stack([np.interp(t_l, t_p, q_p[:, j]) for j in range(6)]) if (t_l is not None and len(t_l) >= 1 and t_p is not None and q_p is not None and len(t_p) >= 2) else qs
                emit("calc_minus_enc", t_l, q_ref_e - qe if (q_ref_e is not None and qe is not None) else None)
            return ("series", "t_s", *(f"k{j + 1}_err_deg" for j in range(6))), rows
        q_mode = None if ma == "pos" else ("Vận tốc góc" if ma == "vel" else "Gia tốc góc")
        for tag, t_a, q_a in (("plan", t_p, q_p), ("enc", t_l, qe)):
            if t_a is not None and q_a is not None and len(t_a) >= (1 if q_mode is None else 2): emit(tag, t_a, q_a if q_mode is None else np.asarray(_pd.quantities(t_a, q_a, mode=q_mode), dtype=np.float64))
        return ("series", "t_s", *(f"k{j + 1}" for j in range(6))), rows
    def _export_charts_png(path=None, dpi=300):
        if isinstance(st_e := self._charts_state, dict) and callable(fn_t := st_e.get("_refresh_titles_fn")):
            with suppress(Exception): fn_t()
        return _export_figure_png(win, fig, path, dpi=dpi, default_name="bieu_do_robot_300dpi.png", status_cb=status_var.set)
    _export_charts_csv = lambda path=None: _export_table_csv(win, *_collect_charts_csv(), path, default_name="bieu_do_robot.csv", status_cb=status_var.set)
    _vsep_c = lambda p, px=6: tk.Frame(p, bg="#cbd5e1", width=1, bd=0).pack(side="left", fill="y", padx=px, pady=2)
    _vsep_c(row0)
    ui.make_btn(row0, "Làm mới", lambda: self._render_charts_window(force=True), role="neutral", compact=True).pack(side="left", fill="y", padx=(0, 3))
    btn_reset_all_zoom = _pack_w(ui.make_btn(row0, "Reset", _reset_all_charts_zoom_safe, role="neutral", compact=True), side="left", fill="y", padx=(0, 3))
    btn_cursor_toggle = _pack_w(ui.make_toggle_btn(row0, "Bắt điểm", cursor_var, command=_toggle_cursor_mode, compact=True), side="left", fill="y", padx=(0, 3))
    row0_btns = {}
    for bk, bt, bc, sep_before in (("clear_pins", "Xóa ghim", lambda: self._clear_chart_pins(), False), ("clear_live", "Xóa Live", self._clear_live_chart_history, False), ("joint_win", "Khớp riêng", self._open_views_joint_window, True), ("tcp_win", "TCP riêng", self._open_views_cartesian_window, False), ("new_panel", "+ Tách", _open_detached_child_panel, False)):
        if sep_before: _vsep_c(row0)
        row0_btns[bk] = _pack_w(ui.make_btn(row0, bt, bc, role="neutral", compact=True), side="left", fill="y", padx=(0, 3))
    btn_clear_pins, btn_new_panel = row0_btns["clear_pins"], row0_btns["new_panel"]
    if dpi_scale < 1.35:
        _vsep_c(row0)
        ui.make_toggle_btn(row0, "Đồng bộ X", sync_x_var, compact=True).pack(side="left", fill="y", padx=0)
    row1 = _pack_w(tk.Frame(bar, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1, padx=8, pady=4), fill="x")
    series_row = _pack_w(tk.Frame(row1, bg="#ffffff"), side="left", fill="y")
    series_state_by_group = {g: {"plan": True, "step": (g != "kinematics"), "enc": True, "legend": True} for g in ("kinematics", "tracking_err", "lqr", "enc_dob", "fft")}
    series_state, series_btns = series_state_by_group[_SERIES_GROUP_MAP.get(mode_var.get(), _DEFAULT_SERIES_GROUP)[0]], {}
    def _toggle_series(key_s: str, default_bg: str = "#334155") -> None:
        st_cur = self._charts_state
        cur_mode = st_cur["mode_var"].get() if isinstance(st_cur, dict) else mode_var.get()
        grp_s, specs_m = _SERIES_GROUP_MAP.get(cur_mode, _DEFAULT_SERIES_GROUP)
        ser_cur = series_state_by_group.setdefault(grp_s, {"plan": True, "step": True, "enc": True, "legend": True})
        ser_cur[key_s] = new_val = not bool(ser_cur.get(key_s, True))
        _style_toggle_btn(series_btns[key_s], new_val, next((c for k, _t, c in specs_m if k == key_s), default_bg))
        if isinstance(st_cur, dict):
            st_cur["series_state"] = ser_cur
            grp_m, _lbl_m, labels_m = self._chart_channel_spec(cur_mode)
            for cid in (range(len(labels_m)) if grp_m != "none" else (0,)):
                (entry := _get_sub_vis_default(st_cur["sub_vis"], cur_mode, cid, ser_cur))[key_s] = new_val
                if key_s in ("step", "enc") and cur_mode == "Sai số bám (°)": entry["err"] = new_val
            st_cur.update({"blit_ready": False, "blit_pending": False, "blit_bg": None, "leg_bboxes": None, "last_hover_key": None})
        self._render_charts_window(force=True)
    for k_s, txt_s, col_s in _DEFAULT_SERIES_GROUP[1]:
        series_btns[k_s] = b_s = ui.make_btn(series_row, txt_s or "STEP", lambda kk=k_s, cc=col_s: _toggle_series(kk, cc), role="neutral", compact=True)
        _style_toggle_btn(b_s, bool(series_state.get(k_s, True)), col_s)
        if txt_s is not None: b_s.pack(side="left", fill="y", padx=(0, 4))
    sep_mid = _pack_w(tk.Frame(row1, bg="#cbd5e1", width=1, bd=0), side="left", fill="y", padx=7, pady=2)
    chan_lbl = _pack_w(tk.Label(row1, textvariable=chan_lbl_var, font=ui.FONT_UI_BOLD, bg="#ffffff", fg="#334155"), side="left", padx=(0, 5))
    chan_row = _pack_w(tk.Frame(row1, bg="#ffffff"), side="left", fill="y")
    chan_state, chan_colors = {"joint": [True] * 6, "tcp3": [True] * 3, "tcp4v": [True] * 4, "tcp4a": [True] * 4, "rpy": [True] * 3}, ("#334155",) * 6
    chan_btns = [_pack_w(ui.make_btn(chan_row, f"● K{i + 1}", role="neutral", compact=True, width=5), side="left", fill="y", padx=(0, 3)) for i in range(6)]
    sep_chan = _pack_w(tk.Frame(chan_row, bg="#cbd5e1", width=1, bd=0), side="left", fill="y", padx=6, pady=2)
    btn_show_all = _pack_w(ui.make_btn(chan_row, "Hiện hết", lambda: (_deactivate_toolbar_mode(toolbar), self._set_all_chart_channels(True)), role="neutral", compact=True), side="left", fill="y", padx=(0, 3))
    btn_hide_all = _pack_w(ui.make_btn(chan_row, "Ẩn hết", lambda: (_deactivate_toolbar_mode(toolbar), self._set_all_chart_channels(False)), role="neutral", compact=True), side="left", fill="y", padx=(0, 0))
    btn_export_csv = _pack_w(ui.make_btn(row1, "CSV", _export_charts_csv, role="neutral", compact=True, width=5), side="right", fill="y", padx=(3, 0))
    btn_export_png = _pack_w(ui.make_btn(row1, "PNG", _export_charts_png, role="neutral", compact=True, width=5), side="right", fill="y", padx=(6, 0))
    if dpi_scale >= 1.35: ui.make_toggle_btn(row1, "Sync X", sync_x_var, compact=True).pack(side="right", fill="y", padx=(6, 2))
    bottom_bar = _pack_w(tk.Frame(win, bg="#f1f5f9", highlightbackground="#e2e8f0", highlightthickness=1, height=max(24, int(round(22 * dpi_scale)))), side="bottom", fill="x")
    bottom_bar.pack_propagate(False)
    tk.Label(bottom_bar, textvariable=status_var, anchor="e", font=ui.FONT_UI_BOLD, bg="#f1f5f9", fg="#334155", padx=8).pack(side="right")
    lbl_bottom_coord = _pack_w(tk.Label(bottom_bar, textvariable=bottom_coord_var, width=1, anchor="w", font=ui.FONT_UI, bg="#f1f5f9", fg="#334155", padx=8), side="left", fill="both", expand=True)
    plot_host = _pack_w(tk.Frame(win, bg="#f8fafc"), fill="both", expand=True, padx=6, pady=2)
    _wrap_savefig_hide_artists(fig, lambda: (a for c_d in ((self._charts_state.get("cursor_artists") or {}).values() if isinstance(self._charts_state, dict) else ()) for a in c_d.values()))
    canvas, toolbar = _embed_mpl_canvas_toolbar(plot_host, fig)
    ctx_menu, ctx_vars = tk.Menu(win, tearoff=0, font=ui.FONT_UI), {k: tk.BooleanVar(master=win, value=True) for k in ("plan", "step", "enc", "err", "legend")}
    def _refresh_after(fn) -> None:
        if isinstance(st_now := self._charts_state, dict):
            fn(st_now)
            ux.invalidate_blit()
            self._render_charts_window(force=True)
    def _reset_subplot_zoom(mode_k: str, ch_id: int, ax_obj=None) -> None:
        _deactivate_toolbar_mode(toolbar)
        def _do(st_now):
            if (is_3d_ax := ax_obj is not None and hasattr(ax_obj, "view_init")): ax_obj.view_init(elev=30, azim=-60)
            for _a, cid_s in ((st_now.get("ax_to_chid") or {}).items() if ((not is_3d_ax) and bool(sync_x_var.get())) else ((ax_obj, ch_id),)):
                if is_3d_ax or not hasattr(_a, "get_zlim"): st_now["user_zoomed"].discard((mode_k, int(cid_s)))
            st_now["last_pin_sig"] = None
        _refresh_after(_do)
    _set_subplot_vis = lambda m, c, k, v: _refresh_after(lambda s: _get_sub_vis_default(s["sub_vis"], m, c).__setitem__(k, bool(v)))
    _show_all_3_lines_subplot = lambda m, c: _refresh_after(lambda s: _get_sub_vis_default(s["sub_vis"], m, c).update({"plan": True, "step": (_CHART_MODE_SPECS.get(m, ("joint",))[0] in ("lqr", "enc_dob")), "enc": True, "err": True}))
    _clear_subplot_pins = lambda m, c: _refresh_after(lambda s: s.__setitem__("pinned_records", [r for r in s["pinned_records"] if not (r["mode"] == m and int(r["ch_id"]) == int(c))]))
    _pin_point_record = lambda hit: isinstance(hit, dict) and _refresh_after(lambda s: s["pinned_records"].append({"mode": hit["mode"], "ch_id": int(hit["ch_id"]), "series_key": hit["series_key"], "label": hit["label"], "color": hit["color"], "t": float(hit["t"]), "y": float(hit["y"]), "is_3d": (is3 := bool(hit.get("is_3d", False))), **({"x": float(hit.get("x", hit["t"])), "z": float(hit.get("z", 0.0))} if is3 else {})}))
    def _popup_context_menu(ax_obj, event) -> None:
        if not isinstance(st_now := self._charts_state, dict) or (ch_id := st_now.get("ax_to_chid", {}).get(ax_obj)) is None: return
        entry = _get_sub_vis_default(st_now["sub_vis"], cur_mode := st_now["mode_var"].get(), ch_id)
        for kv in ctx_vars: ctx_vars[kv].set(bool(entry.get(kv, True)))
        hit_ctx = ux.snap_point(ax_obj, float(event.x), float(event.y)) if (event.x is not None and event.y is not None) else None
        ctx_menu.delete(0, "end")
        mode_items, show_all_lbl = _CTX_MODE_ITEMS.get(cur_mode, ((("plan", "Tính toán"), ("enc", "Encoder")), "Hiện cả 2 đường"))
        for sk_m, lbl_m in mode_items + (("legend", "Chú thích đồ thị này"),): ctx_menu.add_command(label=f"{'● ' if (on_m := bool(ctx_vars[sk_m].get())) else '○ '}{lbl_m}", command=lambda m=cur_mode, c=int(ch_id), k=sk_m, nv=(not on_m): (ctx_vars[k].set(nv), _set_subplot_vis(m, c, k, nv)))
        ctx_menu.add_separator()
        if hit_ctx is not None: ctx_menu.add_command(label="Ghim điểm tại đây", command=lambda h=hit_ctx: _pin_point_record(h))
        for lbl_c, cmd_c in (("Xóa ghim đồ thị này", lambda m=cur_mode, c=int(ch_id): _clear_subplot_pins(m, c)), (show_all_lbl, lambda m=cur_mode, c=int(ch_id): _show_all_3_lines_subplot(m, c)), ("Reset zoom đồ thị này", lambda m=cur_mode, c=int(ch_id), a=ax_obj: _reset_subplot_zoom(m, c, a)), ("Mở riêng đồ thị này", lambda m=cur_mode, c=int(ch_id): self._open_single_chart_window(m, c))): ctx_menu.add_command(label=lbl_c, command=cmd_c)
        _popup_tk_menu(win, ctx_menu, event)
    def _on_mpl_pick(event) -> None:
        if isinstance(st_now := self._charts_state, dict) and (info := st_now.get("legend_pick_map", {}).get(event.artist)) is not None: _set_subplot_vis(info[0], info[1], info[2], not bool(_get_sub_vis_default(st_now["sub_vis"], info[0], info[1]).get(info[2], True)))
    def _fmt_main_hover(_ax, _cid, hit):
        st_now, cur_mode = self._charts_state, self._charts_state["mode_var"].get()
        unit_s, (grp_c, _lbl_c, labels_c) = _unit_for_series(cur_mode, hit.get("series_key")), self._chart_channel_spec(cur_mode)
        ch_name, n_pins = (labels_c[hit["ch_id"]] if (grp_c != "none" and hit["ch_id"] < len(labels_c)) else "3D"), len(st_now.get("pinned_records") or ())
        if hit.get("is_3d"): return "", f"[3D · {hit['label']}] X = {hit['t']:.2f} mm | Y = {hit['y']:.2f} mm | Z = {hit['z']:.2f} mm   (Shift+Click để ghim | Ghim: {n_pins})"
        xs, xu = ("f", "Hz") if (("(Hz)" in cur_mode) or ("FFT" in cur_mode)) else ("t", "s")
        return f"{ch_name} · {hit['label']}\n{xs} = {hit['t']:.3f} {xu}\ny = {hit['y']:.3f} {unit_s}".strip(), f"[{ch_name} · {hit['label']}] {xs} = {hit['t']:.3f} {xu} | y = {hit['y']:.3f} {unit_s}   (Shift+Click để ghim | Ghim: {n_pins})"
    ux = _InteractiveChartUX(fig, canvas, toolbar, lambda: self._charts_state, dpi_scale=dpi_scale, hint_default=hint_default, status_var=bottom_coord_var, np_mod=np, is_single=False, get_ax_chid=lambda a: (self._charts_state.get("ax_to_chid") or {}).get(a) if isinstance(self._charts_state, dict) else None, get_all_2d_axes=lambda: [a for a in ((self._charts_state.get("ax_to_chid") or {}) if isinstance(self._charts_state, dict) else ()) if not hasattr(a, "get_zlim")], get_curve_lines=lambda a: (self._charts_state.get("ax_curve_lines") or {}).get(a) or () if isinstance(self._charts_state, dict) else (), get_cursor_dict=lambda a: (self._charts_state.get("cursor_artists") or {}).get(a) if isinstance(self._charts_state, dict) else None, get_all_cursors=lambda: ((self._charts_state.get("cursor_artists") or {}).values() if isinstance(self._charts_state, dict) else ()), get_legend=lambda a: a.get_legend() if a is not None else None, get_sync_x=lambda: bool(sync_x_var.get()), is_cursor_enabled=lambda: bool(cursor_enabled["on"]), on_pick=_on_mpl_pick, on_pin=_pin_point_record, on_reset_ax=lambda a, cid: _reset_subplot_zoom(self._charts_state["mode_var"].get(), cid, a), on_ctx_menu=_popup_context_menu, on_zoom_ax=lambda _a, cid: self._charts_state["user_zoomed"].add((self._charts_state["mode_var"].get(), int(cid))), format_hover=_fmt_main_hover, get_mode=lambda: mode_var.get())
    def _before_main_home() -> None:
        if isinstance(st_now := self._charts_state, dict):
            st_now["user_zoomed"].clear()
            st_now["last_pin_sig"] = None
            ux.invalidate_blit()
            for ax_i in st_now.get("axes") or ():
                if hasattr(ax_i, "view_init"): ax_i.view_init(elev=30, azim=-60)
    _wrap_toolbar_home(toolbar, _before_main_home, lambda: (isinstance(self._charts_state, dict) and self._charts_state.__setitem__("last_pin_sig", None), self._render_charts_window(force=True)))
    canvas.draw = ux.smart_canvas_draw
    canvas.get_tk_widget().bind("<Configure>", lambda _e=None: ux.invalidate_blit(), add="+")
    mpl_cids = ux.connect_all()
    def _on_mode_change(_e=None):
        _deactivate_toolbar_mode(toolbar)
        ux.hide_hover(blit_now=False)
        bottom_coord_var.set(hint_default)
        _sync_series_bar_for_mode(self._charts_state, mode_var.get())
        self._sync_chart_channel_bar()
        self._render_charts_window(force=True)
    _select_mode_index = lambda idx: (mode_var.set(self.CHART_MODES[idx]), _on_mode_change()) if 0 <= idx < len(self.CHART_MODES) else None
    _switch_mode_delta = lambda delta: (mode_var.set(self.CHART_MODES[((list(self.CHART_MODES).index(mode_var.get()) if mode_var.get() in self.CHART_MODES else 0) + int(delta)) % len(self.CHART_MODES)]), _on_mode_change()) if self.CHART_MODES else None
    _toggle_grid = lambda: isinstance(s := self._charts_state, dict) and (s.__setitem__("grid_on", not bool(s.get("grid_on", True))), _apply_grid_visible(s.get("axes") or (), s["grid_on"]), ux.invalidate_blit(), canvas.draw_idle())
    def _toggle_pause() -> None:
        if not isinstance(st_now := self._charts_state, dict): return
        st_now["paused"] = not bool(st_now.get("paused", False))
        if not st_now["paused"]: return self._render_charts_window(force=True)
        if callable(fn_t := st_now.get("_refresh_titles_fn")):
            with suppress(Exception): fn_t()
            ux.invalidate_blit()
            canvas.draw_idle()
        if "[TẠM DỪNG]" not in (cur_st := status_var.get()): status_var.set(f"[TẠM DỪNG] {cur_st}")
    self._charts_win = win
    _set_win_attrs(win, btn_new_panel=btn_new_panel, btn_export_png=btn_export_png, btn_export_csv=btn_export_csv, export_png=_export_charts_png, export_csv=_export_charts_csv)
    self._charts_state = {"win": win, "fig": fig, "eff_dpi": eff_dpi, "canvas": canvas, "toolbar": toolbar, "ux": ux, "np": np, "pd": _pd, "btn_reset_all_zoom": btn_reset_all_zoom, "btn_cursor_toggle": btn_cursor_toggle, "btn_clear_pins": btn_clear_pins, "btn_new_panel": btn_new_panel, "btn_export_png": btn_export_png, "btn_export_csv": btn_export_csv, "export_png": _export_charts_png, "export_csv": _export_charts_csv, "cursor_enabled": cursor_enabled, "bottom_coord_var": bottom_coord_var, "lbl_bottom_coord": lbl_bottom_coord, "hint_default": hint_default, "ctx_menu": ctx_menu, "ctx_vars": ctx_vars, "mpl_cids": mpl_cids, "sub_vis": {}, "user_zoomed": set(), "pan_state": None, "ax_to_chid": {}, "ax_curve_lines": {}, "cursor_artists": {}, "hover_ax": None, "last_hover_hit": None, "last_hover_ts": 0.0, "last_3d_hover_ts": 0.0, "last_3d_hover_key": None, "last_hover_key": None, "sync_x_var": sync_x_var, "pinned_records": [], "pinned_artists": [], "err_fills": [], "legend_pick_map": {}, "blit_live": ux.blit_live_artists, "hide_hover_cursor": ux.hide_hover, "pin_point_record": _pin_point_record, "unit_for_mode": _unit_for_mode, "unit_for_series": _unit_for_series, "rate_unit": _rate_unit_2d, "invalidate_blit": ux.invalidate_blit, "reset_subplot_zoom": _reset_subplot_zoom, "set_subplot_vis": _set_subplot_vis, "reset_all_zoom": _reset_all_charts_zoom_safe, "toggle_grid": _toggle_grid, "toggle_pause": _toggle_pause, "select_mode_index": _select_mode_index, "switch_mode_delta": _switch_mode_delta, "grid_on": True, "paused": False, "blit_ready": False, "blit_pending": False, "blit_bg": None, "blit_bbox": None, "blit_limits": None, "blit_live_pairs": (), "last_vis_key": None, "mode_var": mode_var, "status_var": status_var, "chan_lbl_var": chan_lbl_var, "chan_lbl": chan_lbl, "chan_row": chan_row, "sep_mid": sep_mid, "cmb_mode": cmb_mode, "series_state": series_state, "series_state_by_group": series_state_by_group, "last_bar_mode": None, "series_btns": series_btns, "series_colors": {"plan": "#334155", "step": "#334155", "enc": "#334155", "legend": "#334155"}, "chan_state": chan_state, "chan_btns": chan_btns, "chan_colors": chan_colors, "sep_chan": sep_chan, "btn_show_all": btn_show_all, "btn_hide_all": btn_hide_all, "style_toggle": _style_toggle_btn, "last_sig": None, "after_id": None, "last_draw_ms": 25.0, "fc_3d": None}
    win.bind("<Destroy>", lambda ev: (fc3.close() if (ev.widget is win and isinstance(s := self._charts_state, dict) and (fc3 := s.pop("fc_3d", None)) is not None) else None), add="+")
    _bind_chart_hotkeys(win, ((("<r>", "<R>", "<Home>"), _reset_all_charts_zoom_safe), (("<g>", "<G>"), _toggle_grid), (("<p>", "<P>"), _toggle_pause), (("<l>", "<L>"), lambda: _toggle_series("legend", "#334155")), (("<c>", "<C>"), lambda: self._clear_chart_pins()), (("<Left>", "<bracketleft>"), lambda: _switch_mode_delta(-1)), (("<Right>", "<bracketright>"), lambda: _switch_mode_delta(1)), (("<Control-s>", "<Control-S>"), _export_charts_png), (("<Control-e>", "<Control-E>"), _export_charts_csv)), [(f"<Key-{k_i}>", lambda i=k_i - 1: _select_mode_index(i)) for k_i in range(1, 10)])
    cmb_mode.bind("<<ComboboxSelected>>", _on_mode_change)
    win.protocol("WM_DELETE_WINDOW", self._close_charts_window)
    _sync_series_bar_for_mode(self._charts_state, mode_var.get())
    self._sync_chart_channel_bar()
    self._render_charts_window(force=True)
    self._schedule_charts_refresh()
    self._log(f"Đã mở cửa sổ BIỂU ĐỒ động học & telemetry ({len(self.CHART_MODES)} chế độ, bật/tắt độc lập kênh/đường/chú thích)", "ĐỒ THỊ")
    return win
def _app_render_charts_window(self, *, force: bool = False, fk_fn=None) -> None:
    st, win = self._charts_state, self._charts_win
    if not isinstance(st, dict) or not _tk_alive(win):
        if win is not None: self._close_charts_window()
        return
    if not force and st.get("paused"): return
    mode = st["mode_var"].get()
    if mode != st.get("last_bar_mode"): _sync_series_bar_for_mode(st, mode)
    ser, sub_vis, user_zoomed = st["series_state"], st["sub_vis"], st["user_zoomed"]
    grp, _lbl, _chan_labels = self._chart_channel_spec(mode)
    active_idx = tuple(i for i, on in enumerate(st["chan_state"][grp]) if on) if grp in st["chan_state"] else (0,)
    _get_ch_vis = lambda cid: _get_sub_vis_default(sub_vis, mode, cid, ser)
    per_ch_vis = tuple((int(c), bool(_get_ch_vis(c)["plan"]), bool(_get_ch_vis(c)["step"]), bool(_get_ch_vis(c)["enc"]), bool(_get_ch_vis(c)["err"]), bool(_get_ch_vis(c)["legend"])) for c in active_idx)
    want_plan, want_step, want_enc = (any(v[1] for v in per_ch_vis) if per_ch_vis else bool(ser["plan"])), (any(v[2] for v in per_ch_vis) if per_ch_vis else bool(ser["step"])), (any(v[3] for v in per_ch_vis) if per_ch_vis else bool(ser["enc"]))
    np, _pd, fig, canvas = st["np"], st["pd"], st["fig"], st["canvas"]
    fs = st["fs"] = max(0.58, min(1.0, float(fig.get_figwidth()) / 11.2, float(fig.get_figheight()) / 5.4))
    fn1_m, fn2_m = _get_vib_fn1_fn2_safe(self) if mode == "Phổ Dao động FFT (Hz)" else (12.252, 14.539)
    fft_fn_key = (round(fn1_m, 3), round(fn2_m, 3)) if mode == "Phổ Dao động FFT (Hz)" else None
    pts, hist = _resolve_chart_points(self), self._live_chart_history
    from modules import thong_so_robot as _tsr
    tcp_d1_d6, ring_sig, vib_sig, n_pts = (float(_tsr.D_MM[0]), float(self._active_d6_mm())), _ring_wraparound_sig(getattr(self, "_lqr_vib_ring", None)), _vib_mon_sig(self), (len(pts) if pts is not None else 0)
    sig = (mode, active_idx, per_ch_vis, round(fs, 3), fft_fn_key, id(pts), n_pts, _live_hist_sig(hist), tcp_d1_d6, ring_sig, vib_sig, (id(getattr(self, "_last_lqr_comparison", None)), id(getattr(self, "_last_vib_diag", None))), len(st.get("pinned_records") or ()))
    if not force and st.get("last_sig") == sig: return
    st["last_sig"] = sig
    t_draw_start, d6_now = time.perf_counter(), tcp_d1_d6[1]
    nb_draw = 48 if len(active_idx) >= 4 else (160 if len(active_idx) == 3 else 400)
    max_pts_draw = 800 if len(active_idx) <= 2 else (2 * nb_draw + 4)
    mode_kind, mode_arg, _mode_unit = _CHART_MODE_SPECS.get(mode, ("joint", "pos", ""))
    need_tcp = mode_kind in ("tcp", "3d")
    plan_base_key, plan_cache = (id(pts), n_pts), st.get("plan_cache")
    if not isinstance(plan_cache, dict) or plan_cache.get("base_key") != plan_base_key:
        plan_cache = st["plan_cache"] = {"base_key": plan_base_key, "t": None, "q": None, "tcp_d1_d6": None, "xyz": None, "rpy": None, "qty": {}}
        if n_pts >= 2:
            arr_p = np.asarray(pts, dtype=np.float64)
            plan_cache["t"], plan_cache["q"] = arr_p[:, 0], arr_p[:, 1:7]
    t_plan, q_plan, xyz_plan, rpy_plan = plan_cache["t"], plan_cache["q"], None, None
    if t_plan is not None and need_tcp and want_plan:
        if plan_cache.get("tcp_d1_d6") != tcp_d1_d6 or plan_cache["xyz"] is None or plan_cache["rpy"] is None:
            xyz_c, rpy_c = _compute_planned_tcp_fast(pts, q_plan, d6_now, _tsr, _pd, np, fk_fn=fk_fn)
            plan_cache["tcp_d1_d6"], plan_cache["xyz"], plan_cache["rpy"] = tcp_d1_d6, xyz_c, rpy_c
            plan_cache["qty"].pop("tcp_v", None)
            plan_cache["qty"].pop("tcp_a", None)
        xyz_plan, rpy_plan = plan_cache["xyz"], plan_cache["rpy"]
    t_live = q_step = q_enc = xyz_step = rpy_step = xyz_enc = rpy_enc = None
    is_live_ring = hasattr(hist, "get_deriv_qty")
    if mode_kind not in ("lqr", "fft") and (want_enc or mode_kind == "err" or (want_step and mode_kind == "enc_dob")) and hist is not None and len(hist) >= 1 and not (is_live_ring and mode_kind == "err" and (t_plan is None or q_plan is None or len(t_plan) < 2)): t_live, q_step, q_enc, xyz_step, rpy_step, xyz_enc, rpy_enc = _live_hist_arrays(hist, _pd, np, need_tcp=need_tcp)
    _joint_qty = lambda ta, qa, kc: None if (ta is None or qa is None or len(ta) < 1) else (qa if kc == "pos" else (None if len(ta) < 2 else np.asarray(_pd.quantities(ta, qa, mode=("Vận tốc góc" if kc == "vel" else "Gia tốc góc")), dtype=np.float64)))
    ax_bounds = {}
    def _rescale_axes(ax_list, ch_ids, *, force_rescale: bool) -> bool:
        changed, eff_force = False, bool(force_rescale or st.pop("force_rescale_once", False))
        c_map_r, pin_arts_all, curve_map, err_fills_all, rescaled_2d = st.get("cursor_artists") or {}, st.get("pinned_artists") or (), st.get("ax_curve_lines") or {}, st.get("err_fills") or (), []
        for ax_i, cid in zip(ax_list, ch_ids):
            if (mode, int(cid)) in user_zoomed: continue
            if not eff_force and (b4 := ax_bounds.get(ax_i)) is not None:
                (x0, x1), (y0, y1) = ax_i.get_xlim(), ax_i.get_ylim()
                if b4[0] >= x0 and b4[1] <= x1 and b4[2] >= y0 and b4[3] <= y1: continue
            if not _has_visible_finite_2d_data(ln for _, _, _, ln in (curve_map.get(ax_i) or ())): continue
            c_d = c_map_r.get(ax_i)
            excl = list(c_d.values() if isinstance(c_d, dict) else ()) + [p for p in (*pin_arts_all, *err_fills_all) if getattr(p, "axes", None) is ax_i]
            if _autoscale_2d_ax_excluding(ax_i, excl, mx=0.10, my=0.22, only_if_oob=(not eff_force), oob_mx=0.20, oob_my=0.30, np_mod=np):
                changed = True
                rescaled_2d.append(ax_i)
        if rescaled_2d and (sx_var := st.get("sync_x_var")) is not None and bool(sx_var.get()) and len(ax_list) > 1:
            nz_2d = [ax_j for ax_j, cid_j in zip(ax_list, ch_ids) if (not hasattr(ax_j, "get_zlim")) and ((mode, int(cid_j)) not in user_zoomed)]
            _sync_2d_xlims(nz_2d, [a for a in nz_2d if (a in ax_bounds or _has_visible_finite_2d_data(ln for _, _, _, ln in (curve_map.get(a) or ())))] or rescaled_2d)
        return changed
    def _attach_pickable_legend(ax_obj, ch_id: int, series_keys, *, is_3d_ax: bool = False, compact: bool = False):
        leg = _make_top_legend(ax_obj, ncol=len(series_keys), fs=fs, compact=compact, is_3d=is_3d_ax)
        _update_legend_items(leg, series_keys, pick_map=st["legend_pick_map"], key_fn=lambda sk: (mode, int(ch_id), sk))
        return leg
    _J_ADJ = dict(left=0.095, right=0.98, top=0.85, bottom=0.14, wspace=0.24, hspace=0.52)
    def _build_2d_panel_grid(*, is_joint_grid: bool = True, line_specs_fn, title_fn, title_fs: int = 9, title_col: str = "#0F172A", ylabel_fn, xlabel: str = "Thời gian (s)", lbl_fs: int = 9, suptitle: str = "", suptitle_fs: int = 11, adjust_kw=None, compact_fn=None, empty_msg=None, hzero_lw=None, vlines=()):
        from matplotlib.gridspec import GridSpec
        n_items = len(active_idx)
        if not is_joint_grid: gs, nc, bottom_start, axes_list = (gs0 := GridSpec(n_items, 1, figure=fig)), 1, n_items - 1, [fig.add_subplot(gs0[i, 0]) for i in range(n_items)]
        elif n_items == 5:
            gs, nc, bottom_start = GridSpec(2, 6, figure=fig), 3, 3
            axes_list = [fig.add_subplot(gs[r, c]) for r, c in ((0, slice(0, 2)), (0, slice(2, 4)), (0, slice(4, 6)), (1, slice(0, 3)), (1, slice(3, 6)))]
        else:
            nr, nc, bottom_start = {1: (1, 1, 0), 2: (1, 2, 0), 3: (1, 3, 0), 4: (2, 2, 2)}.get(n_items, (2, 3, 3))
            gs = GridSpec(nr, nc, figure=fig)
            axes_list = [fig.add_subplot(gs[r, c]) for r in range(nr) for c in range(nc)][:n_items]
        grid_on, lines_out, empty_txts, legs, leg_meta = bool(st.get("grid_on", True)), {}, [], [], []
        for pos_i, cid in enumerate(active_idx):
            ax = axes_list[pos_i]
            _pd._style_matlab_axes(ax, fs=fs, grid_on=grid_on)
            if is_joint_grid and n_items >= 4: ax.locator_params(axis="both", nbins=4)
            st["cursor_artists"][ax], st["ax_to_chid"][ax] = _make_hover_cursor_2d(ax, "#0284C7", fs=fs), int(cid)
            curve_meta, s_keys = [], []
            specs_c = line_specs_fn(cid)
            has_step_spec = any(sp_i[0] == "step" for sp_i in specs_c)
            for sk_i, short_i, lbl_i, col_i, lw_i, ls_i in specs_c:
                ds_i = (5.0, 3.0) if ls_i == "--" else ((2.4, 2.2) if ls_i == ":" else None)
                ln_i = ax.plot([], [], color=col_i, lw=lw_i, ls=ls_i, antialiased=True, solid_joinstyle="bevel", dash_joinstyle="bevel", dash_capstyle="butt", label=lbl_i, **({"dashes": ds_i} if ds_i else {}))[0]
                lines_out.setdefault(sk_i, []).append(ln_i)
                curve_meta.append((sk_i, short_i, col_i, ln_i))
                if sk_i == "enc" and not has_step_spec: curve_meta.append(("step", short_i, col_i, ln_i))
                s_keys.append(sk_i)
            st["ax_curve_lines"][ax] = tuple(curve_meta)
            if hzero_lw is not None: ax.axhline(0.0, color="#64748B", lw=hzero_lw, ls=":")
            for xv, col_v, lw_v, ls_v, al_v in vlines: ax.axvline(xv, color=col_v, lw=lw_v, ls=ls_v, alpha=al_v)
            if empty_msg is not None: empty_txts.append(ax.text(0.5, 0.5, empty_msg, ha="center", va="center", transform=ax.transAxes, fontsize=_fs_int(9, fs), color="#64748B"))
            ax.set_title(title_fn(cid, nc), loc="left", pad=4, fontsize=_fs_int(title_fs, fs), fontweight="bold", color=title_col)
            legs.append(leg_i := _attach_pickable_legend(ax, cid, sk_tup := tuple(s_keys), compact=(compact_fn(nc) if callable(compact_fn) else True)))
            leg_meta.append((leg_i, int(cid), sk_tup))
            if (not is_joint_grid) or pos_i == 0 or (bottom_start > 0 and pos_i == bottom_start): ax.set_ylabel(ylabel_fn(cid), fontsize=_fs_int(lbl_fs, fs), fontweight="bold", color="#334155", labelpad=(3 if is_joint_grid else None))
            if (is_joint_grid and pos_i >= bottom_start) or (not is_joint_grid and pos_i == n_items - 1): ax.set_xlabel(xlabel, fontsize=_fs_int(lbl_fs, fs), fontweight="bold", color="#334155")
            else: ax.tick_params(labelbottom=False)
        if empty_msg is not None: lines_out["empty"] = empty_txts
        fig.suptitle(suptitle, fontsize=_fs_int(suptitle_fs, fs), fontweight="bold", color="#0F172A")
        fig.subplots_adjust(**(adjust_kw or _J_ADJ))
        st["axes"], st["lines"], st["legends"], st["legend_meta"] = axes_list, lines_out, legs, leg_meta
    built_key = (mode, active_idx, round(fs, 3), fft_fn_key)
    can_reuse_joint = (mode_kind == "joint" and len(active_idx) > 0 and st.get("built_mode_kind") == "joint" and st.get("built_joint_sig") == (active_idx, round(fs, 3)) and len(st.get("axes") or ()) == len(active_idx))
    need_rebuild = (st.get("built_key") != built_key) and not can_reuse_joint
    mode_reused = (st.get("built_key") != built_key) and can_reuse_joint
    vis_key, vis_changed = per_ch_vis, (need_rebuild or mode_reused or (st.get("last_vis_key") != per_ch_vis))
    plan_applied_key = (plan_base_key, tcp_d1_d6 if need_tcp else (0.0, 0.0), built_key, tuple((v[0], v[1]) for v in per_ch_vis))
    plan_changed = need_rebuild or mode_reused or (st.get("plan_applied_key") != plan_applied_key)
    force_rescale_now = need_rebuild or mode_reused or plan_changed or vis_changed
    limits_changed, blit_pairs = force_rescale_now, ()
    if mode_reused:
        st["built_key"], st["blit_ready"], st["blit_bg"], st["last_pin_sig"], st["leg_bboxes"] = built_key, False, None, None, None
        fig.suptitle(mode, fontsize=_fs_int(11, fs), fontweight="bold", color="#0F172A")
        st["legend_pick_map"].clear()
        n_it = len(active_idx)
        bot_st = {1: 0, 2: 0, 3: 0, 4: 2, 5: 3}.get(n_it, 3)
        y_unit = _unit_for_mode(mode)
        for pos_i, ax_r in enumerate(st["axes"]):
            if pos_i == 0 or (bot_st > 0 and pos_i == bot_st): ax_r.set_ylabel(y_unit, fontsize=_fs_int(9, fs), fontweight="bold", color="#334155", labelpad=3)
        for leg_obj, ch_i_m, s_keys_m in st.get("legend_meta", ()): _update_legend_items(leg_obj, s_keys_m, pick_map=st["legend_pick_map"], key_fn=lambda sk, c=ch_i_m: (mode, int(c), sk))
    elif need_rebuild:
        if (fc_old := st.pop("fc_3d", None)) is not None:
            with suppress(Exception): fc_old.close()
        fig.clear()
        _deactivate_toolbar_mode(tb_r := st.get("toolbar"))
        if tb_r is not None:
            with suppress(Exception): tb_r.update()
        st.update({"built_key": built_key, "built_mode_kind": mode_kind, "built_joint_sig": ((active_idx, round(fs, 3)) if mode_kind == "joint" else None), "axes": [], "lines": {}, "legends": [], "legend_meta": [], "ax_to_chid": {}, "ax_curve_lines": {}, "cursor_artists": {}, "hover_ax": None, "last_hover_key": None, "leg_bboxes": None, "pinned_artists": [], "last_pin_sig": None, "last_has_data": None, "err_fills": [], "legend_pick_map": {}, "plan_applied_key": None, "blit_ready": False, "blit_bg": None, "blit_live_pairs": (), "fc_3d": None})
    if grp != "none" and len(active_idx) == 0:
        if need_rebuild: fig.text(0.5, 0.5, "Đang ẩn hết — bấm 'Hiện hết' hoặc chọn khớp/trục ở thanh trên để xem", ha="center", va="center", fontsize=11, color="#64748B", fontweight="bold")
        st["plan_applied_key"], st["last_vis_key"] = plan_applied_key, vis_key
        st["status_var"].set(f"QĐ: {n_pts} | Live: {len(hist)}")
        canvas.draw_idle()
        st["last_draw_ms"] = (time.perf_counter() - t_draw_start) * 1000.0
        return
    def _build_static_grid(spec_key: str):
        sp_lns, t_fmt, t_col, yl, sup, sup_fs, emp_m, hz_lw = _GRID_STATIC_SPECS[spec_key]
        _build_2d_panel_grid(is_joint_grid=True, line_specs_fn=lambda _c: sp_lns, title_fn=lambda j, _nc: t_fmt.format(k=j + 1), title_fs=9, title_col=t_col, ylabel_fn=lambda _c: yl, xlabel="Thời gian (s)", lbl_fs=9, suptitle=sup, suptitle_fs=sup_fs, adjust_kw=_J_ADJ, compact_fn=lambda _nc: True, empty_msg=emp_m, hzero_lw=hz_lw)
    def _render_live_panel(has_dat: bool, t_arr, line_mats, *, mm_ring=None, nb_ov=None):
        empty_ch, st["last_has_data"], axes_f, lns = (st.get("last_has_data") != bool(has_dat)), bool(has_dat), st["axes"], st["lines"]
        for pos_i in range(len(active_idx)): lns["empty"][pos_i].set_visible(not has_dat)
        nb_use, t_1d = (nb_ov if nb_ov is not None else nb_draw), (np.asarray(t_arr, dtype=np.float64).ravel() if (has_dat and t_arr is not None) else None)
        n_t = len(t_1d) if t_1d is not None else 0
        use_mm = has_dat and mm_ring is not None and hasattr(mm_ring, "get_minmax_tracker") and n_t == getattr(mm_ring, "lqr_count", -1)
        if not use_mm and has_dat and n_t > 2 * nb_use + 4 and len(line_mats) >= 2:
            mats_f = [(lk, np.asarray(m, dtype=np.float64) if (m is not None and len(m) == n_t) else None) for lk, m in line_mats]
            valid_mats = [m for _lk, m in mats_f if m is not None and m.ndim == 2]
            if len(valid_mats) == sum(1 for _lk, m in line_mats if m is not None) and valid_mats and _pd._fast_all_finite(t_1d) and all(_pd._fast_all_finite(vm) for vm in valid_mats):
                bsz, m0 = max(2, n_t // nb_use), valid_mats[0]
                nb_e, xl, xh = max(1, n_t // bsz), float(t_1d[0]), float(t_1d[-1])
                boff = np.arange(nb_e, dtype=np.intp) * bsz
                col_keeps = {cid: (kc := _pd._pack_col_minmax_idx(boff + np.argmin(sc := m0[:nb_e * bsz, cid].reshape(nb_e, bsz), axis=1), boff + np.argmax(sc, axis=1), m0[:, cid], 0, nb_e * bsz, n_t), t_1d[kc]) for cid in active_idx if cid < m0.shape[1]}
                for lk, mat in mats_f:
                    for pos_i, cid in enumerate(active_idx):
                        lns[lk][pos_i].set_visible(vis := bool(_get_ch_vis(cid)[lk]))
                        if vis and mat is not None and mat.ndim == 2 and cid < mat.shape[1] and (ck := col_keeps.get(cid)) is not None:
                            lns[lk][pos_i].set_data(ck[1], yc := mat[ck[0], cid])
                            _accum_bounds(ax_bounds, axes_f[pos_i], (xl, xh, float(np.min(yc)), float(np.max(yc))))
                        else: lns[lk][pos_i].set_data([], [])
                return _rescale_axes(axes_f, active_idx, force_rescale=(force_rescale_now or empty_ch)) or empty_ch, tuple((axes_f[i], tuple(lns[lk][i] for lk, _m in line_mats)) for i in range(len(axes_f)))
        for lk, mat in line_mats:
            mm_k = mm_ring.get_minmax_tracker(f"{mode_kind}_{lk}", mat) if (use_mm and mat is not None and len(mat) == n_t) else None
            _set_batch_decimated_lines(lns[lk], active_idx, t_1d if (has_dat and mat is not None) else None, mat if has_dat else None, lambda cid, k=lk: _get_ch_vis(cid)[k], _pd, max_pts_draw, nb=nb_use, mm_tracker=mm_k, bounds_out=ax_bounds, axes_seq=axes_f)
        return _rescale_axes(axes_f, active_idx, force_rescale=(force_rescale_now or empty_ch)) or empty_ch, tuple((axes_f[i], tuple(lns[lk][i] for lk, _m in line_mats)) for i in range(len(axes_f)))
    def _render_3line_live(axes_t, lines_t, p_dat, s_dat, e_dat, mm_s, mm_e):
        if plan_changed: _set_batch_decimated_lines(lines_t["plan"], active_idx, t_plan, p_dat, lambda cid: _get_ch_vis(cid)["plan"], _pd, max_pts_draw, nb=nb_draw, bounds_out=ax_bounds, axes_seq=axes_t)
        if "step" in lines_t: _set_batch_decimated_lines(lines_t["step"], active_idx, t_live, s_dat, lambda cid: _get_ch_vis(cid)["step"], _pd, max_pts_draw, nb=nb_draw, mm_tracker=mm_s, bounds_out=ax_bounds, axes_seq=axes_t)
        _set_batch_decimated_lines(lines_t["enc"], active_idx, t_live, e_dat, lambda cid: _get_ch_vis(cid)["enc"], _pd, max_pts_draw, nb=nb_draw, mm_tracker=mm_e, bounds_out=ax_bounds, axes_seq=axes_t)
        return _rescale_axes(axes_t, active_idx, force_rescale=force_rescale_now), tuple((axes_t[i], ((lines_t["step"][i], lines_t["enc"][i]) if "step" in lines_t else (lines_t["enc"][i],))) for i in range(len(axes_t)))
    _plan_qty = lambda key, fn: plan_cache["qty"][key] if key in plan_cache["qty"] else plan_cache["qty"].setdefault(key, fn())
    _set_live_titles_hook = lambda fn, do_now: (st.__setitem__("_refresh_titles_fn", fn), fn() if (do_now or force or need_rebuild or vis_changed or st.get("paused")) else None)
    status_extra, st["_refresh_titles_fn"] = "", None
    if mode_kind in ("joint", "tcp"):
        s_dat = mm_s = None
        if mode_kind == "joint":
            kc, ord_j = mode_arg, (0 if mode_arg == "pos" else (1 if mode_arg == "vel" else 2))
            if need_rebuild: _build_2d_panel_grid(is_joint_grid=True, line_specs_fn=lambda _c: _STD_2LINES, title_fn=lambda j, nc: f"K{j + 1}" if nc >= 3 else f"Khớp K{j + 1}", title_fs=10, title_col="#0F172A", ylabel_fn=lambda _c: _unit_for_mode(mode), xlabel="Thời gian (s)", lbl_fs=9, suptitle=mode, suptitle_fs=11, adjust_kw={**_J_ADJ, "hspace": 0.46}, compact_fn=lambda nc: nc >= 3)
            p_dat = _plan_qty(f"j_{kc}", lambda: _joint_qty(t_plan, q_plan, kc)) if (plan_changed and want_plan and t_plan is not None and q_plan is not None) else None
            if is_live_ring and ord_j > 0:
                e_dat, mm_e = hist.get_deriv_and_minmax("q_enc", ord_j, f"j_enc_{kc}", smooth_staircase=True) if (want_enc and t_live is not None) else (None, None)
            else:
                e_dat = _cached_live_qty(hist, st, ("j_enc", kc), lambda: _joint_qty(t_live, q_enc, kc)) if (want_enc and t_live is not None) else None
                mm_e = hist.get_minmax_tracker(f"j_enc_{kc}", e_dat) if (is_live_ring and e_dat is not None) else None
        else:
            sub_k, comp_names = mode_arg
            is_pos_rpy, is_xyz, is_vel = sub_k in ("xyz", "rpy"), sub_k == "xyz", sub_k == "vel"
            if need_rebuild: _build_2d_panel_grid(is_joint_grid=False, line_specs_fn=lambda ci: (("plan", "Tính toán", "Tính toán", "#0F766E" if (not is_pos_rpy and ci == 3) else "#0284C7", 1.85, "-"), _STD_3LINES[2]), title_fn=lambda c, _nc: comp_names[c], title_fs=10, title_col="#1E293B", ylabel_fn=lambda c: comp_names[c], xlabel="Thời gian (s)", lbl_fs=9, suptitle=mode, suptitle_fs=11, adjust_kw=dict(left=(0.095 if is_pos_rpy else 0.10), right=0.98, top=0.85, bottom=0.14, hspace=(0.46 if is_pos_rpy else 0.52)))
            if is_pos_rpy:
                p_dat, e_dat = ((xyz_plan if is_xyz else rpy_plan) if want_plan else None), ((xyz_enc if is_xyz else rpy_enc) if want_enc else None)
                mm_e = hist.get_minmax_tracker(f"{'xyz' if is_xyz else 'rpy'}_e", e_dat) if (is_live_ring and e_dat is not None) else None
            else:
                ord_t, tk_q = (1 if is_vel else 2), ("tcp_v" if is_vel else "tcp_a")
                p_dat = _plan_qty(tk_q, lambda: _compute_tcp_vel_acc(t_plan, xyz_plan, _pd, np, order=ord_t)[0 if is_vel else 1]) if (plan_changed and want_plan and t_plan is not None and xyz_plan is not None) else None
                if is_live_ring:
                    e_dat, mm_e = hist.get_deriv_and_minmax("xyz_enc", ord_t, f"{tk_q}_e", smooth_staircase=False, with_norm=True) if (want_enc and t_live is not None and xyz_enc is not None) else (None, None)
                else:
                    e_dat = _cached_live_qty(hist, st, (tk_q, "e"), lambda: _compute_tcp_vel_acc(t_live, xyz_enc, _pd, np, order=ord_t)[0 if is_vel else 1]) if (want_enc and t_live is not None and xyz_enc is not None) else None
                    mm_e = None
        limits_changed, blit_pairs = _render_3line_live(st["axes"], st["lines"], p_dat, s_dat, e_dat, mm_s, mm_e)
    elif mode_kind == "err":
        if need_rebuild:
            _build_static_grid("err")
            st["err_fills"] = [ax_e.fill([0.0, 0.0], [0.0, 0.0], color="#DC2626", alpha=0.12, lw=0)[0] for ax_e in st["axes"]]
            for fp in st["err_fills"]: fp.set_visible(False)
        axes_flat, l_err, empty_txts, err_fills, mm_err = st["axes"], st["lines"]["err"], st["lines"]["empty"], st["err_fills"], None
        if t_plan is not None and q_plan is not None and len(t_plan) >= 2 and t_live is not None and q_enc is not None and len(t_live) >= 1:
            with np.errstate(invalid="ignore"): err_arr = np.column_stack([np.interp(t_live, t_plan, q_plan[:, j]) for j in range(6)]) - q_enc
        elif is_live_ring and hist is not None and len(hist) >= 1: t_live, err_arr, mm_err = hist.get_err_arrays()
        else:
            with np.errstate(invalid="ignore"): err_arr = (q_step - q_enc) if (q_step is not None and q_enc is not None) else None
        has_err = err_arr is not None and t_live is not None and len(t_live) >= 1
        empty_ch, st["last_has_data"] = (st.get("last_has_data") != bool(has_err)), bool(has_err)
        _, envs_e = _set_batch_decimated_lines(l_err, active_idx, t_live if has_err else None, err_arr if has_err else None, lambda cid: has_err and bool(_get_ch_vis(cid)["err"]), _pd, max_pts_draw, nb=nb_draw, mm_tracker=mm_err, want_envelope=True, bounds_out=ax_bounds, axes_seq=axes_flat)
        rms_v, max_v = (mm_err.rms_max(err_arr) if (has_err and mm_err is not None) else (None, None))
        if has_err:
            if rms_v is None:
                stats = [_rms_max_stats(err_arr[:, j], np) for j in range(min(6, err_arr.shape[1]))]
                rms_v, max_v = [s[0] for s in stats], [s[1] for s in stats]
            if (act_r := [float(rms_v[j]) for j in active_idx if j < len(rms_v)]): status_extra = f" | RMS {max(act_r):.2f}° Max {max(float(max_v[j]) for j in active_idx if j < len(max_v)):.2f}°"
        for pos_i, j_idx in enumerate(active_idx):
            empty_txts[pos_i].set_visible(not has_err)
            ev = envs_e.get(j_idx) if (has_err and bool(_get_ch_vis(j_idx)["err"]) and envs_e is not None) else None
            _update_err_fill_poly(err_fills[pos_i], *((ev[0], ev[1], np) if ev is not None else (None, None, np)), y_hi=(ev[2] if ev is not None else None))
        _set_live_titles_hook(lambda: [axes_flat[p_i]._left_title.set_text(f"K{j_i + 1} · RMS {float(rms_v[j_i]):.2f}° Max {float(max_v[j_i]):.2f}°" if (has_err and bool(_get_ch_vis(j_i)["err"]) and rms_v is not None and j_i < len(rms_v)) else f"Sai số K{j_i + 1}") for p_i, j_i in enumerate(active_idx)], empty_ch)
        limits_changed, blit_pairs = _rescale_axes(axes_flat, active_idx, force_rescale=(force_rescale_now or empty_ch)) or empty_ch, tuple((axes_flat[i], (l_err[i], err_fills[i])) for i in range(len(axes_flat)))
    elif mode_kind in ("lqr", "enc_dob"):
        if need_rebuild: _build_static_grid(mode_kind)
        lqr_r = getattr(self, "_lqr_vib_ring", None)
        use_ring_v = (lqr_r is not None and getattr(lqr_r, "lqr_count", 0) >= 2 and hasattr(lqr_r, "snapshot"))
        snap_l = (lqr_r.snapshot(copy=False) if use_ring_v else self._get_lqr_plot_snapshot())
        if mode_kind == "lqr":
            t_lqr, tau_m, dhat_m, trim_m = (snap_l.get(k) for k in ("t_s", "tau_nm", "d_hat_nm", "w_trim_deg_s"))
            limits_changed, blit_pairs = _render_live_panel(t_lqr is not None and len(t_lqr) >= 2 and tau_m is not None, t_lqr, (("plan", tau_m), ("step", dhat_m), ("enc", trim_m)), mm_ring=(lqr_r if use_ring_v else None), nb_ov=(44 if len(active_idx) >= 4 else None))
        else:
            t_ee, ee_m, vr_m = _extract_enc_dob_series(snap_l, np, t_live=t_live, q_step=q_step, q_enc=q_enc)
            limits_changed, blit_pairs = _render_live_panel(t_ee is not None and len(t_ee) >= 2 and ee_m is not None, t_ee, (("step", ee_m), ("enc", vr_m)), mm_ring=(lqr_r if use_ring_v else None))
    elif mode_kind == "fft":
        if need_rebuild:
            _build_2d_panel_grid(is_joint_grid=True, line_specs_fn=lambda _c: (("plan", "FFT (°)", "Biên độ FFT (°)", "#0369A1", 1.6, "-"),), title_fn=lambda j, _nc: f"Phổ K{j + 1}", title_fs=9, title_col="#0F172A", ylabel_fn=lambda _c: "Biên độ (°)", xlabel="Tần số (Hz)", lbl_fs=9, suptitle=f"Phổ Dao động FFT (Tính toán − Encoder) · Đánh dấu fn1={fn1_m:.2f} Hz, fn2={fn2_m:.2f} Hz, J3=16.60 Hz", suptitle_fs=11, adjust_kw=_J_ADJ, compact_fn=lambda _nc: True, empty_msg="Cần >= 16 mẫu Tính toán-vs-Encoder hoặc mô phỏng LQR", vlines=_fft_vline_specs(fn1_m, fn2_m))
        fft_res = _get_fft_snapshot_safe(self, fn1_m, fn2_m)
        freqs, amp_m, pks, rmss = (fft_res.get(k) if isinstance(fft_res, dict) else None for k in ("freqs_hz", "amp_deg", "peak_freq_hz", "vib_rms_deg"))
        has_fft = freqs is not None and amp_m is not None and len(freqs) >= 2
        empty_changed, st["last_has_data"], axes_flat, lines, dom_pk, dom_rm = (st.get("last_has_data") != bool(has_fft)), bool(has_fft), st["axes"], st["lines"], 0.0, 0.0
        for pos_i, j_idx in enumerate(active_idx):
            lines["empty"][pos_i].set_visible(not has_fft)
            show_f = has_fft and bool(_get_ch_vis(j_idx)["plan"])
            _render_fft_axis(lines["plan"][pos_i], freqs, amp_m, j_idx, show_f, np, pd_mod=_pd, bounds_out=ax_bounds, ax_obj=axes_flat[pos_i], dec_max=(240 if len(active_idx) >= 4 else 0))
            if show_f:
                pk_j, rm_j = (float(pks[j_idx]) if pks is not None and len(pks) > j_idx else 0.0), (float(rmss[j_idx]) if rmss is not None and len(rmss) > j_idx else 0.0)
                if rm_j >= dom_rm: dom_pk, dom_rm = pk_j, rm_j
        if has_fft: status_extra = f" | FFT Peak {dom_pk:.2f} Hz RMS {dom_rm:.3f}°"
        _set_live_titles_hook(lambda: [axes_flat[p_i]._left_title.set_text(_fmt_fft_title(j_i, pks, rmss, has_fft and _get_ch_vis(j_i)["plan"], f"Phổ K{j_i + 1}")) for p_i, j_i in enumerate(active_idx)], empty_changed)
        limits_changed, blit_pairs = _rescale_axes(axes_flat, active_idx, force_rescale=(force_rescale_now or empty_changed)) or empty_changed, tuple((axes_flat[i], (lines["plan"][i],)) for i in range(len(axes_flat)))
    elif mode_kind == "3d":
        if need_rebuild:
            ax, l3, c3d = _init_3d_tcp_ax(fig, "Quỹ đạo đầu bút TCP trong không gian 3D", fs=fs, title_fs=11, lbl_fs=9, lbl_weight="bold")
            st["ax_to_chid"][ax], st["cursor_artists"][ax] = 0, c3d
            st["ax_curve_lines"][ax] = tuple((sk, sh, col, l3[sk]) for sk, sh, _l, col, _lw, _ls in _STD_2LINES)
            leg3d = _attach_pickable_legend(ax, 0, ("plan", "enc"), is_3d_ax=True)
            st["axes"], st["lines"], st["legends"], st["legend_meta"] = [ax], l3, [leg3d], [(leg3d, 0, ("plan", "enc"))]
            st["fc_3d"] = FastBlitAxisCache(ax, canvas, [l3["plan"], l3["enc"], c3d["dot_3d"]])
        ax, lines, cv3d, mats_3d = st["axes"][0], st["lines"], _get_ch_vis(0), []
        for sk_3, mat_3, do_set in (("plan", xyz_plan, plan_changed), ("enc", xyz_enc, True)):
            if do_set: _set_3d_line_mat(lines[sk_3], mat_3, cv3d[sk_3], max_pts=800)
            if cv3d[sk_3] and mat_3 is not None and len(mat_3) > 0: mats_3d.append(mat_3[::max(1, len(mat_3) // 800)] if len(mat_3) > 800 else mat_3)
        limits_changed = _autoscale_3d_axes_from_mats(ax, mats_3d, np, only_if_oob=(not force_rescale_now)) if (mode, 0) not in user_zoomed else False
    pin_records = st.get("pinned_records") or ()
    pin_items_key = tuple((r.get("mode"), int(r.get("ch_id", 0)), float(r.get("t", 0.0)), float(r.get("y", 0.0)), float(r.get("x", 0.0)) if "x" in r else None, float(r.get("z", 0.0)) if "z" in r else None, r.get("label"), r.get("color")) for r in pin_records)
    ax_lims_key = tuple((ax_o.get_xlim(), ax_o.get_ylim()) for ax_o in (st.get("axes") or ())) if (pin_records and mode_kind != "3d") else ()
    pin_sig = (mode, active_idx, per_ch_vis, round(fs, 3), ax_lims_key, pin_items_key)
    if (pin_changed := need_rebuild or (pin_sig != st.get("last_pin_sig")) or (bool(limits_changed) and (bool(pin_records) or bool(st.get("pinned_artists"))))):
        chid_to_ax = {int(cid): ax_o for ax_o, cid in st.get("ax_to_chid", {}).items()}
        is_3d_m = (mode_kind == "3d")
        def _res_pin(rec):
            if rec.get("mode") != ("Quỹ đạo 3D" if is_3d_m else mode): return None
            ch_k, sk_p = (0 if is_3d_m else int(rec["ch_id"])), rec.get("series_key")
            ax_p, cv_p = (st["axes"][0] if (is_3d_m and st.get("axes")) else chid_to_ax.get(ch_k)), _get_ch_vis(ch_k)
            return None if (ax_p is None or (sk_p is not None and sk_p in cv_p and not cv_p[sk_p])) else (ax_p, ch_k)
        _draw_pin_records(pin_records, st["pinned_artists"], is_3d=is_3d_m, resolve_fn=_res_pin, x_sym=("f" if mode_kind == "fft" else "t"), x_unit=("Hz" if mode_kind == "fft" else "s"), unit_fn=lambda r: _unit_for_series(mode, r.get("series_key")), fs=fs, pad=0.26, arrow_alpha=0.7)
        st["last_pin_sig"] = pin_sig
    if vis_changed:
        st["leg_bboxes"] = None
        for leg_obj, ch_i_m, s_keys_m in st.get("legend_meta", ()):
            cv_m = _get_ch_vis(ch_i_m)
            _update_legend_items(leg_obj, s_keys_m, vis_fn=lambda sk, c=cv_m: c.get(sk, True), visible=bool(cv_m["legend"]))
    st["plan_applied_key"], st["last_vis_key"], st["blit_live_pairs"] = plan_applied_key, vis_key, blit_pairs
    st["status_var"].set(f"QĐ: {n_pts} | Live: {len(hist)}{status_extra} | Ghim: {len(pin_records)}")
    if mode_kind == "3d" and (fc_3d := st.get("fc_3d")) is not None:
        if need_rebuild or plan_changed or vis_changed or limits_changed or pin_changed: fc_3d.mark_dirty()
        if not need_rebuild and fc_3d.render_frame(): st["blit_pending"] = False
        else: canvas.draw_idle()
    else:
        can_fast_blit = (mode_kind != "3d" and not need_rebuild and not plan_changed and not vis_changed and not limits_changed and not pin_changed and bool(blit_pairs) and bool(st.get("blit_ready")))
        if can_fast_blit and st["blit_live"](): st["blit_pending"] = False
        else:
            st["blit_ready"] = st["blit_pending"] = False
            canvas.draw_idle()
    st["last_draw_ms"] = (time.perf_counter() - t_draw_start) * 1000.0
