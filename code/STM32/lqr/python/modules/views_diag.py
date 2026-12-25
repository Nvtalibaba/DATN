# v515
"""Diagnostic ISA-101 windows: LQR comparison/live, FFT, benchmark, and PA7 dry-run (split from views.py)."""
from contextlib import nullcontext, suppress
import math
import threading
import time
from .views import (Figure, FigureCanvasTkAgg, _LazyNumpy, _LazyTk, _LazyTtk, _attach_poll_close, _bind_guarded_hotkeys, _cancel_after_keys, _deactivate_toolbar_mode, _embed_mpl_canvas_toolbar, _ensure_mpl_vn_fonts, _ensure_views_ui_theme, _is_shift_event, _make_toplevel_shell, _pack_seg, _pack_w, _set_win_attrs, _tk_alive, attach_unified_view_controls, decimate_minmax_envelope_batch,)
tk, ttk, np = _LazyTk(globals()), _LazyTtk(globals()), _LazyNumpy(globals())
_DIAG_AXIS_COLORS = ("#0284c7", "#dc2626", "#15803d", "#b45309", "#0f766e", "#334155")
_LEG_KW = dict(frameon=True, facecolor="#ffffff", edgecolor="#cbd5e1", framealpha=0.92)
_CFG_ORDER_5 = (("PD", "PD", "#dc2626"), ("LQR_Linear", "LQR", "#b45309"), ("DeepLQR_Enc", "Deep V6", "#0369a1"), ("DeepLQR_Enc_PA7", "v504 PA7", "#0f766e"), ("V505_Full_Hybrid", "v505 Full", "#15803d"),)
_CFG_ORDER_4 = (("PD", "PD Cố định", "#dc2626"), ("LQR_Linear", "LQR Tuyến tính", "#b45309"), ("DeepLQR_Enc", "Deep-LQR-Enc", "#0369a1"), ("DeepLQR_Enc_PA7", "Deep-LQR + PA7", "#15803d"),)
_VIB_FLAGS_V505_DEFAULT = 0x77
_DRY_RUN_BASE_CACHE_LOCK = threading.Lock()
class _DryRunCancelled(Exception):
    """Internal signal raised when an active Dry-Run worker is cancelled via STOP KHẨN or close."""
def _sig_f(val, ndigits: int = 6):
    """M21B-08: Normalize NaN/Inf to None so tuple sig comparisons never storm-redraw."""
    v = _safe_num(val, float("nan"))
    return round(v, ndigits) if math.isfinite(v) else None
def _style_matlab_light_ax(ax, title="", xlabel="", ylabel="", *, title_pad: int = 5):
    from .plot_data import _style_matlab_axes
    _style_matlab_axes(ax, title=title, xlabel=xlabel, ylabel=ylabel, title_pad=title_pad, all_spines=True, minor_ticks=False, tick_color="#334155", tick_len=3.2)
class _DiagCursorAdapter:
    __slots__ = ("axes", "canvas", "lines", "_cb_cids", "_chrome_dirty", "fast_caches", "che_do", "display_space", "toolbar", "_cursor_api")
    def __init__(self, axes, canvas, cids):
        self.axes, self.canvas, self.lines, self._cb_cids = axes, canvas, {}, cids
        self._chrome_dirty, self.fast_caches, self.che_do, self.display_space, self.toolbar, self._cursor_api = False, (), "diag", "diag", None, None
def _set_legs_vis(axes_list, vis: bool):
    for ax in axes_list:
        if ax is not None and (leg := ax.get_legend()) is not None: leg.set_visible(vis)
def _bind_diag_leg_reset_hotkeys(win, axes_list, canvas, state_box, reset_fn):
    def _tl():
        state_box["leg_vis"] = vis = not bool(state_box.get("leg_vis", True))
        _set_legs_vis(axes_list, vis)
        if canvas is not None: canvas.draw_idle()
    _bind_guarded_hotkeys(win, (("<l>", _tl), ("<L>", _tl), ("<r>", reset_fn), ("<R>", reset_fn), ("<Home>", reset_fn)))
def _make_corner_badge(ax, text="", *, y=0.96):
    return ax.text(0.98, y, text, transform=ax.transAxes, ha="right", va="top", fontsize=9, fontfamily="Segoe UI", color="#334155", bbox=dict(boxstyle="round,pad=0.22", facecolor="#f8fafc", edgecolor="#cbd5e1", alpha=0.92))
def _annotate_bars(ax, bars, vals, fmt_fn, *, mult=None, add=0.0, color="#0f172a"):
    for idx, (rect, v) in enumerate(zip(bars, vals)): ax.text(rect.get_x() + rect.get_width() * 0.5, (max(v, 1e-4) * mult) if mult is not None else (v + add), fmt_fn(idx, v), ha="center", va="bottom", fontsize=9, fontweight="bold", color=color)
def _clear_axes_keep_hover(ax, *, full: bool = False):
    keep = set(getattr(ax, "_hover_cursor_artists", ()) or ())
    for grp in ((ax.get_lines(), ax.patches, ax.collections, ax.texts) if full else (ax.get_lines(),)):
        for art in list(grp):
            if art not in keep:
                with suppress(Exception): art.remove()
    if (old_leg := ax.get_legend()) is not None: old_leg.remove()
def _attach_diag_ux(win, fig, axes_list, canvas, nav_bar, status_var, cursor_en_var, meta_map, reset_cb, lock_cb=None):
    from .views_charts import _attach_matlab_data_cursor, _pan2d_delta, _pan2d_flush, _pan2d_make, _pan2d_step
    cids, pan_box, ax_set = [], {"ps": None, "active": False}, set(axes_list)
    cursor_api = _attach_matlab_data_cursor(win, _DiagCursorAdapter(axes_list, canvas, cids), is_cartesian=False, status_var=status_var, enabled_var=cursor_en_var, pan_state=pan_box, custom_axes_meta=meta_map)
    attach_unified_view_controls(win, fig, axes_list, canvas, is_3d=False, reset_cb=reset_cb, parent_frame=nav_bar, cids_out=cids, on_view_changed_cb=lock_cb)
    def _apply_pan(ps, ex_v, ey_v):
        ax, (x0, x1, y0, y1, dx_d, dy_d) = ps["ax"], _pan2d_delta(ps, ex_v, ey_v)
        ax.set(xlim=(x0 + dx_d, x1 + dx_d), ylim=(y0 + dy_d, y1 + dy_d))
        if callable(lock_cb): lock_cb()
        canvas.draw_idle()
    def _on_press(ev):
        ax, btn = getattr(ev, "inaxes", None), getattr(ev, "button", None)
        if ax is None or ax not in ax_set or not ax.get_visible(): return
        if btn == 1 and getattr(ev, "dblclick", False):
            pan_box.update(ps=None, active=False)
            reset_cb()
        elif cursor_api is not None and (btn == 3 or (btn == 1 and _is_shift_event(ev))):
            pan_box.update(ps=None, active=False)
            if (btn == 3 or cursor_en_var is None or bool(cursor_en_var.get())) and (snap := cursor_api["find_nearest"](ax, ev, max_px=28.0)) is not None: cursor_api["pin_point"](snap)
        elif btn == 1: pan_box.update(ps=_pan2d_make(ax, getattr(ev, "x", 0.0) or 0.0, getattr(ev, "y", 0.0) or 0.0), active=True)
    with suppress(Exception):
        cids.extend((canvas.mpl_connect("button_press_event", _on_press), canvas.mpl_connect("motion_notify_event", lambda ev: _pan2d_step(pan_box["ps"], getattr(ev, "x", None), getattr(ev, "y", None), _apply_pan)), canvas.mpl_connect("button_release_event", lambda _e: (_pan2d_flush(pan_box["ps"], _apply_pan), pan_box.update(ps=None, active=False)))))
    if cursor_api is not None: _bind_guarded_hotkeys(win, (("<c>", cursor_api["clear_pins"]), ("<C>", cursor_api["clear_pins"])))
    return cids, cursor_api
def _bind_diag_lifecycle(win, fig, canvas, cids, poll_cb=None, interval_ms=250, on_close_cb=None, *, toolbar=None):
    state = {"closing": False, "poll_id": None}
    def _close_cb():
        if callable(on_close_cb):
            with suppress(Exception): on_close_cb()
        from .plot_data import _close_mpl_figure, _teardown_mpl_tk_widgets
        _teardown_mpl_tk_widgets(canvas, toolbar, cids)
        _close_mpl_figure(fig)
    _attach_poll_close(win, state, "poll_id", interval_ms, poll_cb if callable(poll_cb) else None, _close_cb, run_first=callable(poll_cb))
    if not callable(poll_cb) and canvas is not None: return canvas.draw_idle()
def _pick_first_arr(d, keys, cols=None):
    if isinstance(d, dict):
        for k in keys:
            if (v := d.get(k)) is not None and (arr := np.asarray(v, dtype=np.float64)).size > 0:
                if cols is None: return arr.ravel()
                if arr.ndim == 2 and arr.shape[1] >= cols: return arr[:, :cols]
    return None
def _autoscale_y_safe(ax, y_vals, *, min_span=0.1, floor_zero=False):
    fin = y_vals[np.isfinite(y_vals)] if y_vals is not None and len(y_vals) > 0 else np.empty(0, dtype=np.float64)
    if len(fin) == 0: return ax.set_ylim(0.0 if floor_zero else -min_span, min_span)
    lo, hi = float(np.min(fin)), float(np.max(fin))
    pad = max(0.08 * (hi - lo), 0.5 * min_span if (hi - lo) < min_span else 0.0)
    y0 = 0.0 if floor_zero else (lo - pad)
    ax.set_ylim(y0, max(y0 + max(min_span, 0.1), hi + max(pad, 0.08 * max(abs(hi), min_span))))
def _pack_kpi_strip(parent, kpi_items, *, font_lbl, font_val, sep_pad=6, lbl_pad=3, cols=3, framed=False, frame_pad=(8, 4), pack_pad=(10, (8, 4))):
    if framed: parent = _card_frame(parent, bg="#f8fafc", pad=frame_pad, fill="x", padx=pack_pad[0], pady=pack_pad[1])
    n_cols = max(1, min(int(cols), len(kpi_items)))
    for c_i in range(n_cols): parent.columnconfigure(c_i, weight=1, uniform="kpi_s")
    for idx_k, (lt, vt, cv) in enumerate(kpi_items):
        cell = tk.Frame(parent, bg="#f8fafc", padx=4, pady=1)
        cell.grid(row=idx_k // n_cols, column=idx_k % n_cols, sticky="w", padx=(0, sep_pad), pady=1)
        tk.Label(cell, text=lt, bg="#f8fafc", fg="#334155", font=font_lbl).pack(side="left", padx=(0, lbl_pad))
        tk.Label(cell, text=vt, bg="#f8fafc", fg=cv, font=font_val).pack(side="left")
def _make_diag_cursor_and_bars(win, ctrl_parent):
    ui, _ = _ensure_views_ui_theme(win)
    cursor_en_var = tk.BooleanVar(master=win, value=True)
    tk.Frame(ctrl_parent, bg="#cbd5e1", width=1, bd=0).pack(side="left", fill="y", padx=6, pady=2)
    ui.make_toggle_btn(ctrl_parent, "Bắt điểm", cursor_en_var, compact=True).pack(side="left", fill="y", padx=(0, 3))
    ui.make_btn(ctrl_parent, "Xóa ghim", lambda: getattr(win, "clear_pinned_cursors", lambda: None)(), role="neutral", compact=True).pack(side="left", fill="y", padx=(0, 4))
    nav_bar = _pack_w(tk.Frame(win, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1, padx=8, pady=4), fill="x", padx=8, pady=(0, 4))
    status_var = tk.StringVar(master=win, value="")
    tk.Label(win, textvariable=status_var, width=1, anchor="w", bg="#f1f5f9", fg="#0f172a", font=ui.FONT_UI, padx=10, pady=3).pack(side="bottom", fill="x")
    return cursor_en_var, nav_bar, status_var
def _style_bench_bar_ax(ax, x, labels, ylabel, title, title_fs, lbl_bold, *, ncol=1, leg_loc="upper right", leg_kw=None):
    ax.set(xticks=x, ylabel=ylabel)
    ax.set_xticklabels(labels, fontsize=9, **({"fontweight": "bold"} if lbl_bold else {}))
    ax.set_title(title, fontsize=int(round(title_fs)), fontweight="bold", color="#0f172a")
    ax.grid(True, axis="y", linestyle=":", alpha=0.55)
    if ax.get_legend_handles_labels()[0]: ax.legend(loc=leg_loc, ncol=ncol, fontsize=9, **(leg_kw or {}))
def _reset_saved_limits(orig_limits, canvas, toolbar=None):
    _deactivate_toolbar_mode(toolbar)
    for ar, (xl, yl) in orig_limits.items(): ar.set(xlim=xl, ylim=yl)
    canvas.draw_idle()
def _safe_num(val, default, lo=None, hi=None, as_int=False):
    fb = int(default) if as_int else float(default)
    if isinstance(val, bool): return fb
    try: v = float(val)
    except (TypeError, ValueError, OverflowError): return fb
    if not math.isfinite(v): return fb
    v = int(v) if as_int else v
    if lo is not None and v < lo: v = lo
    if hi is not None and v > hi: v = hi
    return int(v) if as_int else float(v)
def _safe_f(val, default=0.0, *, lo=0.0): return _safe_num(val, default, lo=lo)
def _safe_dict(val): return val if isinstance(val, dict) else {}
def _sanitize_axis_kp(axis_kp_v) -> tuple[float, ...]:
    out = []
    if axis_kp_v is not None and not isinstance(axis_kp_v, (str, bytes)):
        with suppress(TypeError): out = [_safe_num(x, 1.0, 0.05, 4.0) for _, x in zip(range(6), axis_kp_v)]
    return tuple(out) + (1.0,) * (6 - len(out))
def _sanitize_motor_ppr(ppr_v):
    """PY21-E02: Preserve scalar OR 6-axis sequence motor_ppr (e.g. k6_ppr=3200) in [200, 100000]."""
    if ppr_v is not None and not isinstance(ppr_v, (str, bytes, int, float, bool)):
        with suppress(TypeError):
            vals = [_safe_num(x, 4000.0, 200.0, 100000.0) for _, x in zip(range(6), ppr_v)]
            return vals[0] if len(vals) == 1 else (tuple(vals) + (4000.0,) * (6 - len(vals)) if len(vals) > 1 else 4000.0)
    return _safe_num(ppr_v, 4000.0, 200.0, 100000.0)
_DR_NUM_SPECS = (("lqr_mode", "mode", 4, 0, 4, True), ("lqr_flags", "flags", 0xFF, None, None, True), ("gain_scale", None, 1.2, 0.05, 4.0, False), ("shaper_mode", None, 4, 0, 5, True), ("vib_flags", None, _VIB_FLAGS_V505_DEFAULT, None, None, True), ("fn1_hz", None, 12.252, 1.0, 200.0, False), ("zeta1", None, 0.035, 0.001, 0.99, False), ("fn2_hz", None, 14.539, 1.0, 200.0, False), ("zeta2", None, 0.035, 0.001, 0.99, False), ("notch_q", None, 4.5, 0.5, 50.0, False),)
def _sanitize_dry_run_cfg(cfg: dict, preset_label: str = "Dry-Run") -> dict:
    """B2-PY-09 / PY21-E02: Validate all Dry-Run params & preserve 6-axis motor_ppr."""
    c = _safe_dict(cfg)
    out = {k: _safe_num(c.get(k, c.get(alt, d) if alt else d), d, lo, hi, as_int=ai) for k, alt, d, lo, hi, ai in _DR_NUM_SPECS}
    out["lqr_flags"], out["vib_flags"] = out["lqr_flags"] & 0xFF, out["vib_flags"] & 0xFF
    out.update(preset_label=str(preset_label or c.get("label") or "Dry-Run"), axis_kp_scale=_sanitize_axis_kp(c.get("axis_kp_scale", c.get("axis_kp"))), motor_ppr=_sanitize_motor_ppr(c.get("motor_ppr", 4000.0)))
    return out
def _fmt_signed_pct(red_pct: float, digits: int = 1) -> str:
    delta = -_safe_num(red_pct, 0.0)
    return f"{(0.0 if abs(delta) < 0.5 * (10.0 ** (-digits)) else delta):+.{digits}f}%"
def _card_frame(parent, *, bg="#ffffff", pad=(8, 5), **pack_kw):
    return _pack_w(tk.Frame(parent, bg=bg, highlightbackground="#cbd5e1", highlightthickness=1, padx=pad[0], pady=pad[1]), **pack_kw)
def _clear_diag_cursor(cursor_api):
    if cursor_api is not None:
        cursor_api["clear_pins"]()
        cursor_api["hide_hover"](redraw=False)
def _build_diag_fig_canvas(win, nr, nc, *, figsize=(11.6, 5.4), adj_kw=None, facecolor="#f8fafc", pack_canvas=True):
    fig = Figure(figsize=figsize, dpi=100, facecolor=facecolor)
    axes = [fig.add_subplot(nr, nc, i + 1) for i in range(nr * nc)]
    fig.subplots_adjust(**(adj_kw or dict(left=0.095, right=0.985, top=0.93, bottom=0.08, wspace=0.22, hspace=0.30)))
    if not pack_canvas: return fig, axes, None
    canvas = FigureCanvasTkAgg(fig, master=win)
    canvas.get_tk_widget().pack(fill="both", expand=True)
    return fig, axes, canvas
def _build_live_6ax_win(root, title, sum_init, title_fmt, xlabel_bot, ylabel, lbl_fmt, *, pre_ax_fn=None, badge_init="", badge_y=0.96, lims=None, zorder=None, top_extra_fn=None, extra_ax_fn=None):
    win, ui = _make_toplevel_shell(root, title, 1200, 680, 24, 16, bg="#f1f5f9")
    top_bar = _pack_w(tk.Frame(win, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1, padx=8, pady=4), fill="x", padx=8, pady=(6, 4))
    top_ret = top_extra_fn(win, ui, top_bar) if callable(top_extra_fn) else None
    sum_var = tk.StringVar(master=win, value=sum_init)
    tk.Label(top_bar, textvariable=sum_var, bg="#f1f5f9", fg="#0f172a", font=ui.FONT_UI_BOLD, highlightthickness=1, highlightbackground="#cbd5e1", padx=8, pady=2).pack(side="right", fill="y")
    cursor_en_var, nav_bar, status_var = _make_diag_cursor_and_bars(win, top_bar)
    fig, axes_list, canvas = _build_diag_fig_canvas(win, 2, 3)
    extra_ax, lines, badges, legends = (extra_ax_fn(fig) if callable(extra_ax_fn) else None), [], [], []
    for i, ax in enumerate(axes_list):
        _style_matlab_light_ax(ax, title_fmt.format(i + 1), xlabel_bot if i >= 3 else "", ylabel)
        if pre_ax_fn is not None: pre_ax_fn(i, ax)
        lines.append(ax.plot([], [], color=_DIAG_AXIS_COLORS[i], linewidth=1.6, label=lbl_fmt.format(i + 1), **({"zorder": zorder} if zorder is not None else {}))[0])
        badges.append(_make_corner_badge(ax, badge_init, y=badge_y))
        if lims is not None: ax.set(xlim=lims[0], ylim=lims[1])
        legends.append(ax.legend(fontsize=9, loc="upper left", **_LEG_KW))
    return win, ui, top_ret, sum_var, cursor_en_var, nav_bar, status_var, fig, axes_list, extra_ax, canvas, lines, badges, legends
def _plot_decimated_series(ax, specs, *, target_points=1200):
    pool = []
    for t_e, y_e, kw in specs:
        if t_e is not None and y_e is not None and len(t_e) >= 2 and len(y_e) >= 2:
            m = min(len(t_e), len(y_e))
            td, yd = decimate_minmax_envelope_batch(t_e[:m], y_e[:m], target_points=target_points)
            ax.plot(td, yd, **kw)
            pool.append(yd)
    return pool
def _make_diag_poller(get_cb, unwrap_fn, sig_fn, apply_fn, st, snap_key=None):
    def _poll(*, force: bool = False):
        if get_cb is None: return False
        with suppress(Exception):
            data = unwrap_fn(get_cb())
            if isinstance(data, dict) and data:
                if snap_key is not None: st[snap_key] = data
                sig = sig_fn(data)
                if force or sig != st["last_sig"]:
                    st["last_sig"] = sig
                    apply_fn(data, force_rescale=force) if force else apply_fn(data)
                return True
        return False
    return _poll
def _plot_bench_log_pair(ax, x, y1, y2, labels, colors, *, bw, lbl1, lbl2, ylabel, title, title_fs=10, lbl_bold=False, ylim_bot=None, ylim_top=None, alpha2=0.38, hatch2=None, annotate_b2=False):
    y1_c, y2_c = [_safe_f(v, 0.0) for v in y1], [_safe_f(v, 0.0) for v in y2]
    b1 = ax.bar(x - bw / 2, np.maximum(y1_c, 1e-4), width=bw, color=colors, alpha=0.92, label=lbl1)
    b2 = ax.bar(x + bw / 2, np.maximum(y2_c, 1e-4), width=bw, color=colors, alpha=alpha2, edgecolor=colors, linewidth=1.0, label=lbl2, **({"hatch": hatch2} if hatch2 else {}))
    yb = max(_safe_f(ylim_bot, 0.02, lo=1e-4), 1e-4) if ylim_bot is not None else 1e-4
    ax.set(yscale="log", ylim=(yb, max(_safe_f(ylim_top, max(yb * 10.0, 1.0), lo=1e-3), yb * 2.0)))
    _style_bench_bar_ax(ax, x, labels, ylabel, title, title_fs, lbl_bold, ncol=2)
    _annotate_bars(ax, b1, y1_c, lambda _i, v: f"{v:.3f}" if v < 1 else f"{v:.2f}", mult=1.12, color="#0f172a")
    if annotate_b2: _annotate_bars(ax, b2, y2_c, lambda _i, v: f"{v:.2f}" if v < 10 else f"{v:.1f}", mult=1.16, color="#334155")
def _plot_bench_tau_j3(ax, x, tau_max, tau_mean, labels, colors, tau_budget, *, bw=0.36, pct_tr=None, title="", title_fs=10, lbl_bold=False):
    tb = max(1e-3, _safe_f(tau_budget, 54.0, lo=1e-3))
    tm_c, tn_c = [_safe_f(v, 0.0) for v in tau_max], [_safe_f(v, 0.0) for v in tau_mean]
    b3 = ax.bar(x - bw / 2, tm_c, width=bw, color=colors, alpha=0.90, label="τ_J3 Max")
    ax.bar(x + bw / 2, tn_c, width=bw, color=colors, alpha=0.38 if pct_tr else 0.40, edgecolor=colors, linewidth=1.0, label="τ_J3 TB")
    ax.axhline(tb, color="#dc2626", linestyle="--", linewidth=1.3, label=f"100% T_R ({tb:.0f} N·m)" if pct_tr else f"Định mức ({tb:.0f} N·m)")
    if pct_tr is not None: ax.axhline(tb * 0.80, color="#b45309", linestyle=":", linewidth=1.0, label="80% T_R")
    ax.set_ylim(0.0, max(tb, max(tm_c or [10.0])) * (1.82 if pct_tr else 1.56))
    _style_bench_bar_ax(ax, x, labels, "Mô-men J3 (N·m)", title, title_fs, lbl_bold, ncol=(4 if pct_tr else 3), leg_loc="upper center", leg_kw={"columnspacing": 0.7, "handletextpad": 0.35, "handlelength": 1.2, "borderaxespad": 0.25})
    _annotate_bars(ax, b3, tm_c, lambda i, v: f"{v:.1f}\n({_safe_f(pct_tr[i], 0.0):.0f}%)" if pct_tr is not None else f"{v:.1f}", add=(1.0 if pct_tr else 0.8))
def show_lqr_comparison_window(root, comp_result, title="So sánh PD vs LQR vs Deep-LQR V6 Encoder"):
    """Hiển thị đối chiếu 2×2 MATLAB Light giữa PD cố định, LQR tuyến tính và Deep-LQR V6 Encoder."""
    _ensure_mpl_vn_fonts()
    res = _safe_dict(comp_result)
    t_s, tcp_ref = _pick_first_arr(res, ("t_s", "times", "t", "time_s")), _pick_first_arr(res, ("tcp_ref_mm", "tcp_ref", "xyz_ref_mm"), cols=3)
    tcp_pd = _pick_first_arr(res, ("tcp_pd_mm", "tcp_pd", "tcp_open_mm", "tcp_uncomp_mm"), cols=3)
    tcp_deep = _pick_first_arr(res, ("tcp_deep_mm", "tcp_deep_lqr_mm", "tcp_deep_lqr_enc_mm", "tcp_lqr_enc_mm", "tcp_v6_mm"), cols=3)
    tcp_lqr = _pick_first_arr(res, ("tcp_lqr_mm", "tcp_lqr_lin_mm", "tcp_linear_lqr_mm") if tcp_deep is not None else ("tcp_lqr_lin_mm", "tcp_linear_lqr_mm"), cols=3)
    if tcp_deep is None: tcp_deep = _pick_first_arr(res, ("tcp_lqr_mm",), cols=3)
    tcp_pd, tcp_lqr, tcp_deep = (cur if cur is not None else (_pick_first_arr(res[ks], ("tcp_mm", "tcp_link_mm"), cols=3) if isinstance(res.get(ks), dict) else None) for cur, ks in ((tcp_pd, "pd"), (tcp_lqr, "lqr"), (tcp_deep, "deep_lqr")))
    t_s = t_s if t_s is not None else (np.arange(next((len(a) for a in (tcp_ref, tcp_deep, tcp_pd, tcp_lqr) if a is not None and len(a) > 0), 1), dtype=np.float64) * 0.001)
    _err3 = lambda keys, ta: v if (v := _pick_first_arr(res, keys)) is not None else (np.linalg.norm(ta[:(m := min(len(ta), len(tcp_ref)))] - tcp_ref[:m], axis=1) if (ta is not None and tcp_ref is not None) else None)
    err_pd, err_deep, err_lqr = _err3(("err_pd_mm", "err_open_mm"), tcp_pd), _err3(("err_deep_mm", "err_deep_lqr_mm", "err_lqr_enc_mm"), tcp_deep), (_err3(("err_lqr_mm", "err_lqr_lin_mm"), tcp_lqr) if tcp_lqr is not None else _pick_first_arr(res, ("err_lqr_lin_mm",)))
    rmse_map = _safe_dict(res.get("rmse_mm"))
    _rmse = lambda keys, sk, ea: next((fv for v in (*(res.get(k) for k in keys), rmse_map.get(sk)) if v is not None and math.isfinite(fv := float(v))), float(np.sqrt(np.mean(ea * ea))) if (ea is not None and len(ea) > 0) else float("nan"))
    rmse_pd, rmse_deep, rmse_lqr = _rmse(("rmse_pd_mm", "rmse_open_mm"), "pd", err_pd), _rmse(("rmse_deep_mm", "rmse_deep_lqr_mm", "rmse_deep_lqr_enc_mm", "rmse_lqr_enc_mm") + (("rmse_lqr_mm",) if tcp_lqr is None else ()), "deep_lqr_enc", err_deep), _rmse(("rmse_lqr_lin_mm", "rmse_lqr_mm") if tcp_lqr is not None else ("rmse_lqr_lin_mm",), "lqr", err_lqr)
    improve_x = (rmse_pd / rmse_deep) if (math.isfinite(rmse_pd) and math.isfinite(rmse_deep) and rmse_deep > 1e-9) else float("nan")
    drift_steps = int(round(float(np.max(np.abs(da))))) if ((d_raw := res.get("max_abs_drift_steps")) is None and res.get("drift_steps") is not None and (da := np.asarray(res["drift_steps"], dtype=np.float64).ravel()).size) else int(d_raw or 0)
    tau_nm, d_hat_nm = _pick_first_arr(res, ("tau_deep_nm", "tau_nm", "tau_cmd_nm", "tau_lqr_nm"), cols=6), _pick_first_arr(res, ("d_hat_nm", "d_hat_deep_nm", "dob_nm"), cols=6)
    win, ui = _make_toplevel_shell(root, title, 1200, 680, 24, 16)
    fmt_mm, is_trunc = (lambda v: f"{v:.3f} mm" if math.isfinite(v) else "—"), bool(res.get("truncated", False))
    _pack_kpi_strip(win, (("RMSE PD:", fmt_mm(rmse_pd), "#dc2626"), ("RMSE LQR:", fmt_mm(rmse_lqr), "#c2410c"), ("RMSE Deep-LQR-Enc:", fmt_mm(rmse_deep), "#15803d"), ("Cải thiện:", f"{improve_x:.2f}×" if math.isfinite(improve_x) else "—", "#334155"), ("Trôi xung:", "0 step (OK)" if drift_steps == 0 else ("Mẫu 10s (cắt đoạn)" if is_trunc else f"{drift_steps} step"), "#15803d" if drift_steps == 0 else ("#c2410c" if is_trunc else "#dc2626"))), font_lbl=ui.FONT_UI_BOLD, font_val=ui.FONT_UI_BOLD, framed=True)
    ctrl_bar = _pack_w(ttk.Frame(win, padding=(10, 2, 10, 2)), fill="x")
    ttk.Label(ctrl_bar, text="Trục τ / DOB:", font=ui.FONT_UI_BOLD).pack(side="left", padx=(0, 4))
    axis_var = tk.StringVar(master=win, value=(axis_choices := ("K1+K2+K3 (Chính)", "K1", "K2", "K3", "K4", "K5", "K6"))[0])
    cmb_axis = _pack_w(ttk.Combobox(ctrl_bar, textvariable=axis_var, values=axis_choices, state="readonly", width=20), side="left", padx=(0, 8))
    cursor_en_var, nav_bar, status_var = _make_diag_cursor_and_bars(win, ctrl_bar)
    fig, axes_list, canvas = _build_diag_fig_canvas(win, 2, 2, adj_kw=dict(left=0.095, right=0.985, top=0.93, bottom=0.10, wspace=0.20, hspace=0.52))
    ax_xy, ax_z, ax_err, ax_tau = axes_list
    for ax_i, t_i, xl_i, yl_i in ((ax_xy, "Nét chữ XY sau hộp số (mm)", "X (mm)", "Y (mm)"), (ax_z, "Độ võng trọng lực Z(t) (mm)", "Thời gian t (s)", "Z (mm)"), (ax_err, "Sai số bám 3D ‖e_TCP(t)‖ (mm)", "Thời gian t (s)", "‖e_TCP‖ (mm)"), (ax_tau, "Mô-men τ_LQR & Nhiễu ước lượng DOB d̂ (N·m)", "Thời gian t (s)", "Mô-men (N·m)")): _style_matlab_light_ax(ax_i, t_i, xl_i, yl_i, title_pad=4)
    for lbl_s, arr_s, col_s, ls_s, lw_s in (("Mẫu tham chiếu", tcp_ref, "#0f172a", "-", 1.6), ("PD cố định", tcp_pd, "#dc2626", ":", 1.4), ("LQR tuyến tính", tcp_lqr, "#b45309", "--", 1.5), ("Deep-LQR V6 Enc", tcp_deep, "#0284c7", "-", 2.0)):
        if arr_s is not None and len(arr_s) > 0:
            idx_xy = np.linspace(0, len(arr_s) - 1, 1800, dtype=np.intp) if len(arr_s) > 1800 else slice(None)
            ax_xy.plot(arr_s[idx_xy, 0], arr_s[idx_xy, 1], color=col_s, linestyle=ls_s, linewidth=lw_s, label=lbl_s)
            ax_z.plot(*decimate_minmax_envelope_batch(t_s[:len(arr_s)], arr_s[:, 2], target_points=1400), color=col_s, linestyle=ls_s, linewidth=lw_s, label=lbl_s)
    if (xy_pts := [a[:, :2] for a in (tcp_ref, tcp_pd, tcp_lqr, tcp_deep) if a is not None and len(a) > 0]) and np.any(fin_xy := np.all(np.isfinite(cat_xy := np.vstack(xy_pts)), axis=1)):
        c_xy = cat_xy[fin_xy]
        xmn, xmx, ymn, ymx = float(np.min(c_xy[:, 0])), float(np.max(c_xy[:, 0])), float(np.min(c_xy[:, 1])), float(np.max(c_xy[:, 1]))
        cx_m, cy_m, half_s = 0.5 * (xmn + xmx), 0.5 * (ymn + ymx), max(15.0, 0.58 * max(xmx - xmn, ymx - ymn))
        ax_xy.set(xlim=(cx_m - half_s, cx_m + half_s), ylim=(cy_m - half_s, cy_m + half_s))
    ax_xy.set_aspect("equal", adjustable="box")
    err_specs = (("PD cố định", err_pd, rmse_pd, "#dc2626", 1.3, ":"), ("LQR tuyến tính", err_lqr, rmse_lqr, "#b45309", 1.4, "--"), ("Deep-LQR V6 Enc", err_deep, rmse_deep, "#0284c7", 1.9, "-."))
    if (err_all := _plot_decimated_series(ax_err, [(t_s, ea, dict(color=ce, linewidth=le, label=lb)) for lb, ea, _r, ce, le, _ls in err_specs], target_points=1400)): _autoscale_y_safe(ax_err, np.concatenate(err_all), min_span=0.2, floor_zero=True)
    for lb, ea, rm_v, ce, _le, rls in err_specs:
        if ea is not None and len(ea) > 0 and math.isfinite(rm_v): ax_err.axhline(rm_v, color=("#15803d" if "Deep" in lb else ce), linestyle=rls, linewidth=1.1, alpha=0.82, label=f"RMSE {lb}: {rm_v:.3f} mm")
    for ax_r in (ax_xy, ax_z, ax_err):
        if ax_r.get_legend_handles_labels()[0]: ax_r.legend(fontsize=9, loc="best", **_LEG_KW)
    orig_limits = {}
    def _draw_tau_dob(*_args):
        sel = axis_var.get()
        _clear_axes_keep_hover(ax_tau, full=False)
        ax_tau.axhline(0.0, color="#cbd5e1", linestyle="--", linewidth=0.8, label="_zero")
        if sel.startswith("K") and len(sel) == 2 and sel[1].isdigit():
            ai = int(sel[1]) - 1
            specs, ttl_tau, np_t = ((tau_nm, ai, dict(color="#0284c7", linestyle="-", linewidth=1.8, alpha=1.0, label=f"τ_LQR K{ai+1} (N·m)")), (d_hat_nm, ai, dict(color="#b45309", linestyle="--", linewidth=1.5, alpha=1.0, label=f"d̂_DOB K{ai+1} (N·m)"))), f"Mô-men τ_LQR & Nhiễu DOB d̂ — Trục K{ai+1} (N·m)", 1400
        else:
            specs, ttl_tau, np_t = tuple((src_a, ai, dict(color=ca, linestyle=ls_a, linewidth=lw_a, alpha=alp_a, label=f"{pfx_a} K{ai+1}")) for ai, ca in ((0, "#0284c7"), (1, "#dc2626"), (2, "#15803d")) for src_a, ls_a, lw_a, alp_a, pfx_a in ((tau_nm, "-", 1.6, 1.0, "τ"), (d_hat_nm, "--", 1.2, 0.80, "d̂"))), "Mô-men τ_LQR & Nhiễu ước lượng DOB d̂ — K1/K2/K3 (N·m)", 1200
        if (plotted := _plot_decimated_series(ax_tau, [(t_s, s[:, ai], kw) for s, ai, kw in specs if s is not None and len(s) > 0], target_points=np_t)): _autoscale_y_safe(ax_tau, np.concatenate(plotted), min_span=0.5)
        ax_tau.set_title(ttl_tau, fontsize=10, fontweight="bold", color="#0f172a", pad=4)
        if len(t_s) >= 2: ax_tau.set_xlim(float(t_s[0]), max(float(t_s[-1]), float(t_s[0]) + 1e-3))
        if ax_tau.get_legend_handles_labels()[0]:
            lg = ax_tau.legend(fontsize=9, loc="best", ncol=2, **_LEG_KW)
            if hasattr(win, "legend_var"): lg.set_visible(bool(win.legend_var.get()))
        orig_limits[ax_tau] = (ax_tau.get_xlim(), ax_tau.get_ylim())
        canvas.draw_idle()
    _draw_tau_dob()
    orig_limits.update({ar: (ar.get_xlim(), ar.get_ylim()) for ar in axes_list})
    _reset_view = lambda: _reset_saved_limits(orig_limits, canvas)
    cids, _ = _attach_diag_ux(win, fig, axes_list, canvas, nav_bar, status_var, cursor_en_var, {0: {"x_name": "X", "x_unit": "mm", "y_unit": "mm"}, 1: {"x_name": "t", "x_unit": "s", "y_unit": "mm"}, 2: {"x_name": "t", "x_unit": "s", "y_unit": "mm"}, 3: {"x_name": "t", "x_unit": "s", "y_unit": "N·m"}}, _reset_view)
    cmb_axis.bind("<<ComboboxSelected>>", _draw_tau_dob)
    _bind_diag_lifecycle(win, fig, canvas, cids)
    return _set_win_attrs(win, fig=fig, axes=axes_list, canvas=canvas, axis_var=axis_var, reset_view=_reset_view, kpi_metrics={"rmse_pd_mm": rmse_pd, "rmse_lqr_mm": rmse_lqr, "rmse_deep_mm": rmse_deep, "improvement_x": improve_x, "drift_steps": drift_steps})
def _unwrap_lqr_nocopy(r):
    if hasattr(r, "snapshot"):
        try: return r.snapshot(copy=False)
        except TypeError: return r.snapshot()
    return r
def _hyst_y_limits(ax, vals, *, min_span=0.1, floor_zero=False, force=False):
    fin = vals[np.isfinite(vals)] if vals is not None else np.empty(0, dtype=np.float64)
    if len(fin) == 0: return False
    lo_d, hi_d = float(np.min(fin)), float(np.max(fin))
    cur_lo, cur_hi = ax.get_ylim()
    cur_span, data_span = max(1e-9, cur_hi - cur_lo), max(min_span, hi_d - lo_d)
    if (not force) and (lo_d >= cur_lo) and (hi_d <= cur_hi) and (data_span >= 0.35 * cur_span): return False
    pad = max(min_span * 0.15, (hi_d - lo_d) * 0.15)
    new_lo = 0.0 if floor_zero else (lo_d - pad)
    new_hi = max(new_lo + min_span, hi_d + pad)
    ax.set_ylim(new_lo, new_hi)
    return True
def _blit_6ax_frame(fig, canvas, axes_list, lines, badges, st, *, need_full=False):
    if need_full or st.get("bg") is None:
        st["in_bg_cap"] = True
        try:
            for i in range(len(axes_list)):
                lines[i].set_visible(False)
                badges[i].set_visible(False)
            canvas.draw()
            st["bg"] = canvas.copy_from_bbox(fig.bbox)
        except Exception: st["bg"] = None
        finally:
            for i in range(len(axes_list)):
                lines[i].set_visible(True)
                badges[i].set_visible(True)
            st["in_bg_cap"] = False
    if st.get("bg") is not None:
        try:
            canvas.restore_region(st["bg"])
            for i, ax in enumerate(axes_list):
                ax.draw_artist(lines[i])
                ax.draw_artist(badges[i])
            canvas.blit(fig.bbox)
            return
        except Exception: st["bg"] = None
    canvas.draw_idle()
def show_lqr_live_window(root, get_lqr_data_cb=None, title="Giám sát LQR Torque / DOB / Trim & Sai số Encoder"):
    """Cửa sổ giám sát trực tiếp 2×3 MATLAB Light (4 Hz, FastBlit <20ms) cho τ, DOB d̂, sai số Encoder và w_trim."""
    modes = {"tau": ("Mô-men τ (N·m)", "tau_nm", "N·m", "τ (N·m)", 0.5), "dob": ("Nhiễu DOB d̂ (N·m)", "d_hat_nm", "N·m", "d̂ (N·m)", 0.2), "enc_err": ("Sai số Encoder (°)", "enc_err_deg", "°", "e_enc (°)", 0.05), "w_trim": ("Bù tốc w_trim (°/s)", "w_trim_deg_s", "°/s", "w_trim (°/s)", 0.5)}
    def _top_lqr(w, u, tb):
        mv = tk.StringVar(master=w, value="tau")
        tk.Label(tb, text="Kênh:", font=u.FONT_UI_BOLD, bg="#ffffff", fg="#334155").pack(side="left", padx=(0, 6))
        _pack_seg(tb, tuple((mk, ml) for mk, (ml, *_r) in modes.items()), mv, command=lambda *_a: _on_mode_change(), compact=True, pack_kw={"side": "left", "fill": "y", "padx": (0, 2)})
        return mv
    win, _ui, mode_var, kpi_var, cursor_en_var, nav_bar, status_var, fig, axes_list, _, canvas, lines, badges, legends = _build_live_6ax_win(root, title, "Mẫu: 0  |  WCET: 0.0 µs  |  Peak: 0.000", "Khớp K{}", "t (s)", "τ (N·m)", "K{} τ (N·m)", pre_ax_fn=lambda _i, ax: ax.axhline(0.0, color="#cbd5e1", linestyle="--", linewidth=0.8, label="_zero"), top_extra_fn=_top_lqr,)
    st = {"locked": False, "last_sig": None, "last_ylab": "τ (N·m)", "last_leg": True, "bg": None, "in_bg_cap": False}
    def _render_snap(snap, *, force_rescale=False):
        if not isinstance(snap, dict): return
        m_lbl, field_k, unit, ylab, min_span = modes[mode_var.get()]
        leg_vis = bool(win.legend_var.get()) if hasattr(win, "legend_var") else True
        ylab_ch, leg_ch = (ylab != st["last_ylab"]), (leg_vis != st["last_leg"])
        need_full = bool(force_rescale or ylab_ch or leg_ch or st["bg"] is None)
        if ylab_ch: st["last_ylab"] = ylab
        if leg_ch: st["last_leg"] = leg_vis
        if ylab_ch or leg_ch:
            for i, ax in enumerate(axes_list):
                if ylab_ch:
                    lines[i].set_label(lbl_i := f"K{i + 1} {ylab}")
                    ax.set_ylabel(ylab, fontsize=9, color="#334155")
                    if legends[i] is not None and legends[i].get_texts(): legends[i].get_texts()[0].set_text(lbl_i)
                if legends[i] is not None: legends[i].set_visible(leg_vis)
        t_arr, y_raw, wcet = np.asarray(snap.get("t_s", ()), dtype=np.float64).ravel(), snap.get(field_k), np.asarray(snap.get("wcet_us", ()), dtype=np.float64).ravel()
        y_arr = np.asarray(y_raw, dtype=np.float64) if y_raw is not None else np.empty((0, 6), dtype=np.float64)
        if (n := min(len(t_arr), len(y_arr)) if (y_arr.ndim == 2 and y_arr.shape[1] >= 6) else 0) == 0:
            for i in range(6):
                lines[i].set_data([], [])
                badges[i].set_text("Chưa có dữ liệu")
            kpi_var.set(f"Mẫu: 0  |  Chế độ: {m_lbl}")
            return _blit_6ax_frame(fig, canvas, axes_list, lines, badges, st, need_full=True)
        t_use, y_use = decimate_minmax_envelope_batch(t_arr[:n], y_arr[:n, :6], target_points=1200)
        x0, x1, peak_all = float(t_use[0]), max(float(t_use[-1]), float(t_use[0]) + 0.05), 0.0
        for i, ax in enumerate(axes_list):
            yi, fin = y_use[:, i], y_arr[:n, i][np.isfinite(y_arr[:n, i])]
            lines[i].set_data(t_use, yi)
            if len(fin) > 0:
                pk_i, rms_i = float(np.max(np.abs(fin))), float(np.sqrt(np.mean(fin * fin)))
                peak_all = max(peak_all, pk_i)
                badges[i].set_text(f"Pk {pk_i:.3f} | RMS {rms_i:.3f} {unit}")
            else: badges[i].set_text("—")
            if force_rescale or not st["locked"]:
                cx0, cx1 = ax.get_xlim()
                if force_rescale or x1 > cx1 or x0 < cx0 or (cx1 - cx0) < 1e-6:
                    ax.set_xlim(x0, x1 + max(5.0, (x1 - x0) * 0.20))
                    need_full = True
                if _hyst_y_limits(ax, yi, min_span=min_span, force=force_rescale): need_full = True
        kpi_var.set(f"Mẫu: {n}  |  WCET: {(float(wcet[-1]) if len(wcet) > 0 and math.isfinite(float(wcet[-1])) else 0.0):.1f} µs  |  Peak: {peak_all:.3f} {unit}")
        _blit_6ax_frame(fig, canvas, axes_list, lines, badges, st, need_full=need_full)
    _poll_once = _make_diag_poller(get_lqr_data_cb, _unwrap_lqr_nocopy, lambda s: (mk := mode_var.get(), n_t := len(t_a) if (t_a := s.get("t_s")) is not None else 0, _sig_f(t_a[-1], 6) if n_t > 0 else 0.0, _sig_f(np.sum(fld[-1]), 5) if ((fld := s.get(modes[mk][1])) is not None and len(fld) > 0) else 0.0), _render_snap, st, snap_key=None)
    _reset_view = lambda: (st.__setitem__("locked", False), st.__setitem__("bg", None), None if _poll_once(force=True) else canvas.draw_idle())
    cids, cursor_api = _attach_diag_ux(win, fig, axes_list, canvas, nav_bar, status_var, cursor_en_var, lambda _k: {"x_name": "t", "x_unit": "s", "y_unit": modes[mode_var.get()][2]}, _reset_view, lambda: (st.__setitem__("locked", True), st.__setitem__("bg", None)))
    cids.append(canvas.mpl_connect("resize_event", lambda _e: st.__setitem__("bg", None)))
    def _on_mode_change():
        st["locked"], st["last_sig"], st["bg"] = False, None, None
        _clear_diag_cursor(cursor_api)
        if not _poll_once(force=True): canvas.draw_idle()
    _bind_diag_lifecycle(win, fig, canvas, cids, poll_cb=_poll_once if get_lqr_data_cb is not None else None, interval_ms=250)
    return _set_win_attrs(win, fig=fig, axes=axes_list, lines=lines, legends=legends, canvas=canvas, mode_var=mode_var, reset_view=_reset_view, refresh_now=_poll_once)
def show_vibration_fft_window(root, get_fft_cb=None, initial_fft=None, shaper_cfg=None, title="Phổ Dao động FFT & Đáp ứng PA7", *, initial_show_vf=False):
    """Cửa sổ MATLAB Light hiển thị phổ FFT 6 trục K1..K6 (4 Hz) và Đường cong độ nhạy PA7 2-Mode V(f)."""
    cfg = _safe_dict(shaper_cfg)
    fn1, zeta1, fn2, zeta2 = _safe_num(cfg.get("fn1_hz"), 12.252, 0.5, 200.0), _safe_num(cfg.get("zeta1"), 0.035, 0.001, 0.99), _safe_num(cfg.get("fn2_hz"), 14.539, 0.5, 200.0), _safe_num(cfg.get("zeta2"), 0.048, 0.001, 0.99)
    fn3, fn4, v_tol = _safe_num(cfg.get("fn3_hz"), 16.60), _safe_num(cfg.get("fn4_hz"), 25.79), _safe_num(cfg.get("v_tol"), 0.05)
    shaper_choices = ("ZV", "ZVD", "EI", "2-Mode ZVD", "2H-EI")
    init_m = str(cfg.get("mode", cfg.get("shaper_mode", "2-Mode ZVD")) or "2-Mode ZVD").strip()
    init_m = init_m if (init_m.upper() not in ("OFF", "0", "NONE", "") and init_m in shaper_choices) else "2-Mode ZVD"
    def _draw_bands(ax_t, *, show_labels=False):
        for (fv, fl), y_st in zip(((fn1, "f1"), (fn2, "f2"), (fn3, "J3"), (fn4, "f3")), (0.78, 0.66, 0.54, 0.78)):
            if fv > 0.0:
                ax_t.axvspan(fv * 0.94, fv * 1.06, color="#fef3c7", alpha=0.62, zorder=1)
                ax_t.axvline(fv, color="#b45309", linestyle="--", linewidth=1.0, alpha=0.85, zorder=2, label="_res")
                if show_labels: ax_t.text(fv, y_st, f"{fl}={fv:.1f}", transform=ax_t.get_xaxis_transform(), ha="center", va="top", fontsize=9, color="#92400e", fontweight="bold", bbox=dict(boxstyle="round,pad=0.12", facecolor="#fffbeb", edgecolor="#f59e0b", alpha=0.88))
    def _top_fft(w, u, tb):
        sv, mv = tk.BooleanVar(master=w, value=False), tk.StringVar(master=w, value=init_m)
        bs = _pack_w(u.make_toggle_btn(tb, "Đường cong V(f) PA7", sv, command=lambda: _toggle_sensitivity(bool(sv.get())), compact=True), side="left", fill="y", padx=(0, 2))
        return sv, mv, bs
    win, _ui, (show_sens_var, shaper_mode_var, btn_sens), summary_var, cursor_en_var, nav_bar, status_var, fig, fft_axes, sens_ax, canvas, fft_lines, fft_badges, _ = _build_live_6ax_win(root, title, f"fn1={fn1:.2f} | fn2={fn2:.2f} | J3={fn3:.2f} | m3={fn4:.2f} Hz", "Phổ FFT Khớp K{}", "Tần số f (Hz)", "Biên độ (°)", "K{} FFT (°)", pre_ax_fn=lambda i, ax: _draw_bands(ax, show_labels=(i == 0)), badge_init="Chưa có dữ liệu", badge_y=0.95, lims=((0.0, 28.0), (0.0, 0.1)), zorder=4, top_extra_fn=_top_fft, extra_ax_fn=lambda f: (sa := f.add_axes([0.07, 0.11, 0.90, 0.80]), sa.set_visible(False), sa)[2],)
    all_axes = fft_axes + [sens_ax]
    _style_matlab_light_ax(sens_ax, "Đường cong độ nhạy Input Shaper V(f) (%)", "Tần số f (Hz)", "Dao động dư V(f) (%)")
    st, mode_map = {"locked": False, "last_sig": None, "last_fft": None, "bg": None, "in_bg_cap": False}, {"ZV": "ZV", "ZVD": "ZVD", "EI": "EI", "2-Mode ZVD": "2MODE", "2H-EI": "two_hump_ei"}
    def _compute_shaper_curve(m_lbl):
        from . import vibration_shaper as _vs
        des = _vs.design_shaper(mode_map.get(m_lbl, m_lbl), fn1_hz=fn1, zeta1=zeta1, fn2_hz=fn2, zeta2=zeta2, v_tol=v_tol)
        return des, _vs.compute_sensitivity_curve(des["amplitudes"], des["times_s"], f_min=1.0, f_max=28.0, zeta=zeta1, n_pts=271)
    def _render_sens(*_args):
        _clear_axes_keep_hover(sens_ax, full=True)
        _draw_bands(sens_ax, show_labels=True)
        des, cm = _compute_shaper_curve(sel_m := shaper_mode_var.get())
        sens_ax.plot(cm["freqs_hz"], cm["vib_pct"], color="#0284c7", linewidth=2.2, zorder=5, label=f"Đang chọn: {des.get('mode_name', sel_m)}")
        for rm, cr, lsr in (("ZVD", "#15803d", "--"), ("EI", "#0f766e", "-.")):
            if rm != sel_m:
                _, cm_r = _compute_shaper_curve(rm)
                sens_ax.plot(cm_r["freqs_hz"], cm_r["vib_pct"], color=cr, linestyle=lsr, linewidth=1.3, alpha=0.80, zorder=4, label=f"Tham chiếu {rm}")
        sens_ax.axhline(5.0, color="#dc2626", linestyle="--", linewidth=1.3, zorder=4, label="Ngưỡng 5% (V_tol)")
        sens_ax.set(xlim=(1.0, 28.0), ylim=(0.0, 105.0))
        sens_ax.set_title(f"Độ nhạy V(f) — {des.get('mode_name', sel_m)}  |  T={float(des.get('duration_s', 0.0))*1000:.1f} ms  |  Trễ nhóm={float(des.get('group_delay_s', 0.0))*1000:.1f} ms  |  V(fn1)={float(des.get('sensitivity_at_fn1_pct', 0.0)):.2f}%  V(fn2)={float(des.get('sensitivity_at_fn2_pct', 0.0)):.2f}%", fontsize=9, fontweight="bold", color="#0f172a", pad=6)
        lg = sens_ax.legend(fontsize=9, loc="upper right", **_LEG_KW)
        if hasattr(win, "legend_var"): lg.set_visible(bool(win.legend_var.get()))
        canvas.draw_idle()
    def _apply_fft(data, *, force_rescale=False):
        if not isinstance(data, dict) or not data: return
        freqs, spec_raw = np.asarray(data.get("freqs_hz", data.get("freq_hz", ())), dtype=np.float64).ravel(), next((data[k] for k in ("amp_deg", "spectrum_deg", "fft_amp_deg", "mag_deg") if data.get(k) is not None), None)
        if len(freqs) == 0 or spec_raw is None: return
        spec = np.asarray(spec_raw, dtype=np.float64)
        if spec.ndim == 2 and spec.shape[1] == 6 and (spec.shape[0] == len(freqs) or spec.shape[0] != 6): spec = spec.T
        if spec.ndim != 2 or spec.shape[0] < 6: return
        nf = min(len(freqs), spec.shape[1])
        f_use, pk_f, pk_a, rms_v, x_hi = freqs[:nf], data.get("peak_freq_hz"), data.get("peak_amp_deg"), data.get("vib_rms_deg", data.get("rms_deg")), max(28.0, min(float(freqs[nf - 1]) if nf > 0 else 28.0, 50.0))
        need_full = bool(force_rescale or st.get("bg") is None)
        for i, ax in enumerate(fft_axes):
            fft_lines[i].set_data(f_use, ai := spec[i, :nf])
            fp = float(pk_f[i]) if (pk_f is not None and len(pk_f) > i) else (float(f_use[int(np.argmax(ai[1:])) + 1]) if nf > 1 else 0.0)
            ap = float(pk_a[i]) if (pk_a is not None and len(pk_a) > i) else (float(np.max(ai[1:])) if nf > 1 else 0.0)
            fft_badges[i].set_text(f"f_pk={fp:.2f} Hz ({ap:.3f}°)\nRMS={(float(rms_v[i]) if (rms_v is not None and len(rms_v) > i) else 0.0):.3f}°")
            if force_rescale or not st["locked"]:
                if abs(ax.get_xlim()[1] - x_hi) > 1e-3 or abs(ax.get_xlim()[0]) > 1e-3:
                    ax.set_xlim(0.0, x_hi)
                    need_full = True
                if _hyst_y_limits(ax, ai, min_span=0.02, floor_zero=True, force=force_rescale): need_full = True
        summary_var.set(f"Trục chính: {data.get('dominant_axis_name', 'K1')}  |  f_pk={float(data.get('dominant_freq_hz', 0.0)):.2f} Hz  |  RMS={float(data.get('dominant_rms_deg', 0.0)):.3f}°  |  fs={float(data.get('fs_hz', 0.0)):.1f} Hz")
        if not show_sens_var.get(): _blit_6ax_frame(fig, canvas, fft_axes, fft_lines, fft_badges, st, need_full=need_full)
    def _reset_view():
        st["locked"], st["bg"] = False, None
        if show_sens_var.get(): sens_ax.set(xlim=(1.0, 28.0), ylim=(0.0, 105.0))
        elif st["last_fft"] is not None: return _apply_fft(st["last_fft"], force_rescale=True)
        else:
            for ax in fft_axes: ax.set(xlim=(0.0, 28.0), ylim=(0.0, 0.1))
        canvas.draw_idle()
    cids, cursor_api = _attach_diag_ux(win, fig, all_axes, canvas, nav_bar, status_var, cursor_en_var, {**{i: {"x_name": "f", "x_unit": "Hz", "y_unit": "°"} for i in range(6)}, 6: {"x_name": "f", "x_unit": "Hz", "y_unit": "%"}}, _reset_view, lambda: (st.__setitem__("locked", True), st.__setitem__("bg", None)))
    cids.append(canvas.mpl_connect("resize_event", lambda _e: st.__setitem__("bg", None)))
    def _toggle_sensitivity(force=None):
        show_sens_var.set(want := (not show_sens_var.get()) if force is None else bool(force))
        st["bg"] = None
        for ax in fft_axes: ax.set_visible(not want)
        sens_ax.set_visible(want)
        _clear_diag_cursor(cursor_api)
        _render_sens() if want else canvas.draw_idle()
    shaper_mode_var.trace_add("write", lambda *_a: _render_sens() if show_sens_var.get() else None)
    if initial_fft is not None:
        st["last_fft"] = initial_fft
        _apply_fft(initial_fft, force_rescale=True)
    if initial_show_vf: _toggle_sensitivity(True)
    _poll_fft_once = _make_diag_poller(get_fft_cb, lambda r: r.compute_live_fft(fn1, fn2, fn3) if hasattr(r, "compute_live_fft") else r, lambda d: (_safe_num(d.get("n_samples"), len(d["freqs_hz"]) if d.get("freqs_hz") is not None else 0, lo=0, as_int=True), _sig_f(d.get("dominant_freq_hz", 0.0), 4), _sig_f(d.get("dominant_rms_deg", 0.0), 6)), _apply_fft, st, "last_fft")
    _bind_diag_lifecycle(win, fig, canvas, cids, poll_cb=_poll_fft_once if get_fft_cb is not None else None, interval_ms=250)
    return _set_win_attrs(win, fig=fig, fft_axes=fft_axes, sens_ax=sens_ax, axes=all_axes, canvas=canvas, btn_sensitivity_toggle=btn_sens, show_sensitivity_var=show_sens_var, shaper_mode_var=shaper_mode_var, toggle_sensitivity_curve=_toggle_sensitivity, reset_view=_reset_view, refresh_now=_poll_fft_once)
def show_benchmark_comparison_window(root, bench_data: dict, *, source_name: str = "", title: str | None = None):
    """Cửa sổ 2×2 MATLAB Light đối chiếu Benchmark (5 cấu hình v505 + ISO 9283, tương thích ngược 4 cấu hình)."""
    _ensure_mpl_vn_fonts()
    data = _safe_dict(bench_data)
    v505_blk = _safe_dict(data.get("v505_iso9283_20_phrases"))
    has_v505 = isinstance(v505_blk.get("summary_5_configs"), dict) and bool(v505_blk.get("summary_5_configs"))
    meta, v5_meta = _safe_dict(data.get("meta")), (_safe_dict(v505_blk.get("meta")) if has_v505 else {})
    phrases = [p for p in (data.get("phrases") if isinstance(data.get("phrases"), list) else ()) if isinstance(p, dict)]
    summary = _safe_dict(v505_blk.get("summary_5_configs") if has_v505 else data.get("summary_4_configs"))
    raw_phr = v505_blk.get("per_phrase") if has_v505 else phrases
    phr_list = [p for p in (raw_phr if isinstance(raw_phr, list) else ()) if isinstance(p, dict)]
    n_phr = _safe_num(v5_meta.get("phrase_count"), 0, lo=0, as_int=True) or len(phr_list) or _safe_num(meta.get("phrase_count"), 0, lo=0, as_int=True) or len(phrases)
    rated_tr = v5_meta.get("rated_tr_nm")
    tb_raw = _safe_f(rated_tr[2], 0.0) if (has_v505 and isinstance(rated_tr, (list, tuple)) and len(rated_tr) >= 3) else 0.0
    tau_budget = tb_raw if tb_raw > 1e-3 else (_safe_f(meta.get("tau_j3_budget_nm"), 54.0, lo=1e-3) or 54.0)
    cfg_order = _CFG_ORDER_5 if has_v505 else _CFG_ORDER_4
    win_title = title or (f"Benchmark {n_phr} Câu Thư Pháp v505 (5 Cấu hình · ISO 9283): PD → LQR → Deep V6 → v504 PA7 → v505 Full" if has_v505 else f"Benchmark {n_phr} Câu Thư Pháp: PD vs LQR vs Deep-LQR-Enc vs Deep+PA7")
    win, ui = _make_toplevel_shell(root, win_title, 1220, 685, 20, 14)
    try:
        fig, axes_l, _ = _build_diag_fig_canvas(win, 2, 2, figsize=(11.6, 5.2), facecolor="#ffffff", pack_canvas=False, adj_kw=dict(wspace=0.22, hspace=0.46, left=0.095, right=0.98, top=0.93, bottom=0.22))
        ax_rmse, ax_vib, ax_tau, ax_phr = axes_4 = tuple(axes_l)
        labels, colors, x_pos, bw = [c[1] for c in cfg_order], [c[2] for c in cfg_order], np.arange(len(cfg_order), dtype=float), 0.36
        gcol = lambda fld: [_safe_f(_safe_dict(summary.get(k)).get(fld), 0.0) for k, _, _ in cfg_order]
        gphr = lambda blk_k, ck, fk="rmse_tcp_mm": [_safe_f(_safe_dict(_safe_dict(p.get(blk_k)).get(ck)).get(fk), 0.0) for p in phr_list]
        rmse_mean, tau_max, tau_mean = gcol("mean_rmse_tcp_mm"), gcol("max_tau_j3_nm"), gcol("mean_tau_j3_nm")
        if has_v505:
            imp5, at_m, dz_m, co_m = _safe_dict(v505_blk.get("v505_vs_v504_improvements")), gcol("mean_at_mm"), gcol("mean_delta_z_sag_rms_mm"), gcol("mean_co_mm")
            j3_pct = [_safe_f(_safe_dict(summary.get(k)).get("max_j3_pct_tr"), 100.0 * t / max(tau_budget, 1e-6)) for (k, _, _), t in zip(cfg_order, tau_max)]
            imp_pd = _safe_f(imp5.get("improve_v505_vs_pd_x"), 0.0) or ((rmse_mean[0] / max(rmse_mean[4], 1e-6)) if (rmse_mean[0] > 0 and rmse_mean[4] > 0) else 0.0)
            at_red, dz_red = _safe_num(imp5.get("at_reduction_pct"), (1.0 - at_m[4] / max(at_m[3], 1e-6)) * 100.0 if at_m[3] > 0 else 0.0), _safe_num(imp5.get("delta_z_sag_rms_reduction_pct"), (1.0 - dz_m[4] / max(dz_m[3], 1e-6)) * 100.0 if dz_m[3] > 0 else 0.0)
            src_s = ((source_name or "JSON")[:13] + "...") if len(source_name or "JSON") > 16 else (source_name or "JSON")
            kpi_items, kpi_cols = (("Nguồn:", f"{src_s} ({n_phr} câu · 5 CH)", "#0f172a"), ("RMSE v504→v505:", f"{rmse_mean[3]:.3f}→{rmse_mean[4]:.3f} mm ({imp_pd:.1f}× PD)", "#15803d"), ("AT ISO:", f"{at_m[4]:.3f} mm ({_fmt_signed_pct(at_red, 1)})", "#334155"), ("Võng δ_Z:", f"{dz_m[4]:.3f} mm ({_fmt_signed_pct(dz_red, 1)})", "#15803d"), ("J3 Max:", f"{tau_max[4]:.1f} N·m ({j3_pct[4]:.1f}% T_R)", "#15803d" if j3_pct[4] <= 80.0 else ("#c2410c" if j3_pct[4] <= 100.0 else "#dc2626"))), 3
            p1, p2 = [v for v in (rmse_mean + at_m) if v > 1e-4], [v for v in (dz_m + co_m) if v > 1e-4]
            pair_specs = ((ax_rmse, rmse_mean, at_m, "RMSE TB", "AT ISO 9283", "RMSE / AT (mm, log)", "1. Sai số bám TCP: RMSE TB & AT ISO 9283 (5 cấu hình)", 0.42, None, True, max(min(p1) * 0.45, 0.02) if p1 else 0.05, max(max(p1) * 5.2, 4.0) if p1 else 40.0), (ax_vib, dz_m, co_m, "Võng δ_Z RMS", "CO (Vượt góc cua)", "δ_Z / CO (mm, log)", "2. Võng δ_Z RMS & CO Vượt góc cua ISO 9283 (5 cấu hình)", 0.38, "///", True, max(min(p2) * 0.45, 0.015) if p2 else 0.02, max(max(p2) * 5.2, 4.0) if p2 else 40.0))
            tau_kw = dict(pct_tr=j3_pct, title=f"3. Mô-men τ_J3 Max & % T_R vs {tau_budget:.0f} N·m (100% T_R)", lbl_bold=True)
            phr_curves = tuple((gphr("compare_5_iso9283", ck, fk), f, c, lw, ms, lb) for ck, fk, f, c, lw, ms, lb in (("DeepLQR_Enc_PA7", "rmse_tcp_mm", "--o", "#0f766e", 1.35, 3.5, "RMSE v504 PA7"), ("V505_Full_Hybrid", "rmse_tcp_mm", "-s", "#15803d", 1.80, 3.8, "RMSE v505 Full"), ("DeepLQR_Enc_PA7", "delta_z_sag_rms_mm", ":^", "#b45309", 1.35, 3.5, "Võng δ_Z v504"), ("V505_Full_Hybrid", "delta_z_sag_rms_mm", "-d", "#0369a1", 1.70, 3.5, "Võng δ_Z v505")))
            phr_meta = ("RMSE / Võng δ_Z (mm)", f"4. Đối chiếu {len(phr_list)} câu: v504 PA7 vs v505 Full (RMSE & δ_Z)", 2, "Chưa có dữ liệu từng câu v505 trong JSON")
        else:
            rmse_max, vib_mean, vib_max, opt_pt = gcol("max_rmse_tcp_mm"), gcol("mean_peak_vib_mm"), gcol("max_peak_vib_mm"), _safe_dict(data.get("optimal_operating_point"))
            imp_pa7 = (rmse_mean[0] / max(rmse_mean[3], 1e-6)) if (rmse_mean[0] > 0 and rmse_mean[3] > 0) else 0.0
            opt_s = f"{opt_pt.get('key', '—')} (RMSE {_safe_f(opt_pt.get('mean_rmse_tcp_mm'), 0.0):.3f} mm)" if opt_pt else "—"
            kpi_items, kpi_cols = (("Nguồn:", f"{source_name or 'JSON'} ({n_phr} câu)", "#0f172a"), ("PD → PA7:", f"{rmse_mean[0]:.2f} → {rmse_mean[3]:.3f} mm ({imp_pa7:.1f}×)", "#15803d"), ("Rung PA7:", f"{vib_mean[3]:.3f} mm", "#1d4ed8"), ("Top #1:", opt_s, "#15803d")), 2
            pair_specs = ((ax_rmse, rmse_mean, rmse_max, "RMSE TB", "RMSE Max", "RMSE TCP (mm, log)", "1. Sai số bám TCP (RMSE TB & Max)", 0.38, None, False, max(min(rmse_mean) * 0.45, 0.05), max(max(rmse_max or [0.0]) * 4.2, 4.0)), (ax_vib, vib_mean, vib_max, "Peak Vib TB", "Peak Vib Max", "Dao động đỉnh TCP (mm, log)", "2. Triệt tiêu dao động (Peak Vibration)", 0.38, None, False, max(min(vib_mean) * 0.45, 0.05), max(max(vib_max or [0.0]) * 4.2, 2.0)))
            tau_kw = dict(title="3. Kiểm tra Mô-men Khớp J3 (Ngân sách 54 N·m)", lbl_bold=False)
            phr_curves = tuple((gphr("compare_4_configs", ck), f, c, lw, ms, lb) for ck, f, c, lw, ms, lb in (("LQR_Linear", "-o", "#b45309", 1.4, 4, "LQR Tuyến tính"), ("DeepLQR_Enc", "-s", "#0369a1", 1.5, 4, "Deep-LQR-Enc"), ("DeepLQR_Enc_PA7", "-^", "#15803d", 1.8, 4.5, "Deep-LQR + PA7")))
            phr_meta = ("RMSE TCP (mm)", f"4. Đối chiếu RMSE từng câu ({len(phr_list)} câu mẫu)", 1, "Chưa có dữ liệu từng câu trong JSON")
        _pack_kpi_strip(win, kpi_items, font_lbl=ui.FONT_UI_BOLD, font_val=ui.FONT_UI_BOLD, sep_pad=(4 if has_v505 else 5), cols=kpi_cols, framed=True, frame_pad=(6, 4), pack_pad=(8, (6, 4)))
        for ax_p, y1, y2, l1, l2, yl, tt, a2, h2, ab2, yb, yt in pair_specs: _plot_bench_log_pair(ax_p, x_pos, y1, y2, labels, colors, bw=bw, lbl1=l1, lbl2=l2, ylabel=yl, title=tt, title_fs=10, lbl_bold=has_v505, alpha2=a2, hatch2=h2, annotate_b2=ab2, ylim_bot=yb, ylim_top=yt)
        _plot_bench_tau_j3(ax_tau, x_pos, tau_max, tau_mean, labels, colors, tau_budget, bw=bw, title_fs=10, **tau_kw)
        if phr_list:
            xp = np.arange(len(phr_list), dtype=float)
            for ys, fmt_s, col_s, lw_s, ms_s, lb_s in phr_curves: ax_phr.plot(xp, ys, fmt_s, color=col_s, linewidth=lw_s, markersize=ms_s, label=lb_s)
            y_top = max(0.5, (max([v for c in phr_curves for v in c[0]], default=0.0) * 1.48) if has_v505 else (max(phr_curves[0][0], default=0.0) * 1.42))
            ax_phr.set(ylim=(0.0, y_top), xticks=xp, ylabel=phr_meta[0])
            ax_phr.set_xticklabels([f"{i + 1}·{str(p.get('text') or p.get('file') or '').strip()[:6]}" for i, p in enumerate(phr_list)], rotation=90, ha="center", va="top", fontsize=9)
            ax_phr.set_title(phr_meta[1], fontsize=10, fontweight="bold", color="#0f172a")
            ax_phr.grid(True, linestyle=":", alpha=0.55)
            if ax_phr.get_legend_handles_labels()[0]: ax_phr.legend(loc="upper right", ncol=phr_meta[2], fontsize=9)
        else: ax_phr.text(0.5, 0.5, phr_meta[3], ha="center", va="center", fontsize=9, color="#475569")
        for ax in axes_4:
            ax.set_facecolor("#ffffff")
            for sp in ("top", "right"): ax.spines[sp].set_visible(False)
        orig_lims, hk_state = {ax: (ax.get_xlim(), ax.get_ylim()) for ax in axes_4}, {"leg_vis": True}
        canvas, bench_tb = _embed_mpl_canvas_toolbar(win, fig, tb_side="bottom", tb_px=8, tb_py=(0, 6), cv_px=8, cv_py=(2, 2), draw_now=True)
        _reset_bench = lambda: _reset_saved_limits(orig_lims, canvas, bench_tb)
        _bind_diag_leg_reset_hotkeys(win, axes_4, canvas, hk_state, _reset_bench)
        _bind_diag_lifecycle(win, fig, canvas, [], toolbar=bench_tb)
        return _set_win_attrs(win, fig=fig, axes=axes_4, canvas=canvas, is_v505_mode=has_v505, reset_view=_reset_bench)
    except Exception:
        with suppress(Exception): win.destroy()
        raise
# ======================================================================
# Chạy Thử Ảo Toàn Chuỗi (Dry-Run LQR + PA7 · 1 kHz) Engine & ISA-101 UI
# ======================================================================
def _dry_run_select_active_window(points, max_duration_s):
    """Chọn đoạn chuyển động viết năng động nhất dài <= max_duration_s (dịch t[0] = 0.0)."""
    arr = np.asarray(points, dtype=np.float64)
    if arr.ndim != 2 or arr.shape[1] < 7 or len(arr) < 2: raise ValueError("Quỹ đạo chạy thử ảo cần mảng (N, 7) gồm (t_s, q1..q6 deg) với N >= 2")
    if len(arr := arr[np.all(np.isfinite(arr[:, :7]), axis=1)]) < 2: raise ValueError("Quỹ đạo chạy thử ảo chứa quá ít điểm hữu hạn")
    t_raw, q_raw = arr[:, 0] - arr[0, 0], arr[:, 1:7]
    keep = np.concatenate(([True], np.diff(t_raw) > 1.0e-9))
    t_raw, q_raw = t_raw[keep], q_raw[keep]
    if len(t_raw) < 2 or float(t_raw[-1]) <= 0.0: raise ValueError("Thời gian quỹ đạo chạy thử ảo phải tăng dương")
    t_total = float(t_raw[-1])
    if max_duration_s is None or not math.isfinite(float(max_duration_s)) or float(max_duration_s) <= 0.0 or t_total <= max(0.5, float(max_duration_s)) + 1.0e-6: return np.column_stack((t_raw, q_raw)), 0.0, t_total
    max_dur, dq_seg = max(0.5, float(max_duration_s)), np.diff(q_raw, axis=0) / np.maximum(np.diff(t_raw), 1.0e-4)[:, None]
    t_start = max(0.0, min(t_total - max_dur, float(0.5 * (t_raw[:-1] + t_raw[1:])[int(np.argmax(np.sum(dq_seg * dq_seg, axis=1)))]) - 0.5 * max_dur))
    t_end = min(t_total, t_start + max_dur)
    inner = (t_raw > t_start + 1.0e-9) & (t_raw < t_end - 1.0e-9)
    interp_row = lambda tv: np.array([[float(np.interp(tv, t_raw, q_raw[:, j])) for j in range(6)]], dtype=np.float64)
    has_in = bool(np.any(inner))
    t_win = np.concatenate([np.array([t_start]), *([t_raw[inner]] if has_in else ()), np.array([t_end])])
    q_win = np.vstack([interp_row(t_start), *([q_raw[inner]] if has_in else ()), interp_row(t_end)])
    return np.column_stack((t_win - t_win[0], q_win)), t_start, t_total
_DRY_RUN_BASE_CACHE = {}
def _dry_run_apply_physical_grav_sag(q_link_deg, _lqr):
    """Áp dụng độ võng tĩnh trọng trường vật lý (K_j^-1 * τ_g - Δs_gb) đồng nhất với simulate_v505_closed_loop."""
    q_rad = np.radians(np.asarray(q_link_deg, dtype=np.float64))
    with suppress(Exception):
        if hasattr(_lqr, "_load_ext"): _lqr._load_ext()
        w = _lqr._load_weights()
        _, g_ql = _lqr._eval_M6_G6_batch_f64(q_rad, w, np)
        return q_rad - (w["V505_KJ_INV_F64"] * g_ql - (_lqr._gb_grav_deflection_batch(g_ql, np) - _lqr._gb_grav_deflection_batch(np.asarray(_lqr.G_HOME_NM, dtype=np.float64)[None, :], np)))
    return q_rad
def run_dry_run_lqr_pa7(points, *, source_label: str = "Quỹ đạo thử ảo", preset_label: str = "v505 Full Hybrid (PA7+Võng+LuGre+EKF)", lqr_mode: int = 4, lqr_flags: int = 0xFF, gain_scale: float = 1.2, axis_kp_scale=(1.0,) * 6, shaper_mode: int = 4, vib_flags: int = _VIB_FLAGS_V505_DEFAULT, fn1_hz: float = 12.252, zeta1: float = 0.035, fn2_hz: float = 14.539, zeta2: float = 0.035, notch_q: float = 4.5, motor_ppr=4000.0, max_duration_s: float = 4.5, cancel_cb=None,) -> dict:
    """Chạy thử ảo toàn chuỗi 1 kHz so sánh 5 cấu hình (PD / LQR / Deep V6 / v504 PA7 / v505 Full Hybrid) + ISO 9283."""
    t_wall0 = time.perf_counter()
    from . import dh_thuan as _dh, lqr_encoder_ctrl as _lqr, thong_so_robot as _tsr, vibration_shaper as _vs
    def _chk_cancel():
        if callable(cancel_cb) and cancel_cb(): raise _DryRunCancelled("Đã hủy chạy thử ảo (STOP KHẨN).")
    _chk_cancel()
    sc = _sanitize_dry_run_cfg({"lqr_mode": lqr_mode, "lqr_flags": lqr_flags, "gain_scale": gain_scale, "axis_kp_scale": axis_kp_scale, "shaper_mode": shaper_mode, "vib_flags": vib_flags, "fn1_hz": fn1_hz, "zeta1": zeta1, "fn2_hz": fn2_hz, "zeta2": zeta2, "notch_q": notch_q, "motor_ppr": motor_ppr}, preset_label)
    lm, lf, sm, vf, gs, kp6, ppr_v = (sc[k] for k in ("lqr_mode", "lqr_flags", "shaper_mode", "vib_flags", "gain_scale", "axis_kp_scale", "motor_ppr"))
    ppr_key = tuple(round(float(x), 2) for x in ppr_v) if isinstance(ppr_v, tuple) else (round(float(ppr_v), 2),) * 6
    win_pts, win_start_s, total_traj_dur_s = _dry_run_select_active_window(points, max_duration_s)
    base_mode, base_flags = (lm if lm in (3, 4) else 4), (lf if (lm in (3, 4) and (lf & _lqr.LQR_FLAG_ENC_FB)) else 0xFF)
    with (getattr(_tsr, "DH_GEOMETRY_LOCK", None) or nullcontext()):
        dh_key = (tuple(round(float(x), 4) for x in _tsr.A_MM), tuple(round(float(x), 4) for x in _tsr.D_MM), str(getattr(_tsr, "ACTIVE_DH_PROFILE", "")))
        cache_key = (len(win_pts), round(float(win_pts[0, 0]), 6), round(float(win_pts[-1, 0]), 6), round(float(np.sum(win_pts[:, 1:7])), 5), round(float(np.sum(win_pts[0, 1:7] * np.arange(1.0, 7.0))), 5), round(float(np.sum(win_pts[-1, 1:7] * np.arange(1.0, 7.0))), 5), base_mode, base_flags, round(gs, 4), kp6, ppr_key, round(float(max_duration_s or 0.0), 4), dh_key)
        with _DRY_RUN_BASE_CACHE_LOCK: comp = _DRY_RUN_BASE_CACHE.get(cache_key)
        if comp is None:
            _chk_cancel()
            comp = _lqr.compare_controllers(win_pts, motor_ppr=ppr_v, flags=base_flags, gain_scale=gs, axis_kp_scale=kp6, mode=base_mode, max_duration_s=max_duration_s)
            with _DRY_RUN_BASE_CACHE_LOCK:
                if len(_DRY_RUN_BASE_CACHE) >= 4: _DRY_RUN_BASE_CACHE.pop(next(iter(_DRY_RUN_BASE_CACHE)))
                _DRY_RUN_BASE_CACHE[cache_key] = comp
        t_s, q_ref_base, tcp_ref_mm = (np.asarray(comp[k], dtype=np.float64) for k in ("t_s", "q_ref_deg", "tcp_ref_mm"))
        q_ref_base_rad, base_eval = np.radians(q_ref_base), {}
        for k_b, q_k, tau_k in (("PD", "q_link_pd_deg", "tau_pd_nm"), ("LQR_Linear", "q_link_lqr_deg", "tau_lqr_nm"), ("DeepLQR_Enc", "q_link_deep_deg", "tau_deep_nm")):
            _chk_cancel()
            q_phys = _dry_run_apply_physical_grav_sag(comp[q_k], _lqr)
            tcp_b = _dh.fk_tcp_batch(q_phys)
            base_eval[k_b] = (q_phys, np.linalg.norm(tcp_b - tcp_ref_mm, axis=1), _lqr.compute_iso9283_and_sag_metrics(tcp_ref_mm, tcp_b, q_ref_base_rad, q_phys, compliance_active=False), np.asarray(comp[tau_k], dtype=np.float64))
        _chk_cancel()
        eff_sm = (sm if sm > 0 else 4) if lm == 0 else sm
        t_pa7_raw, q_pa7_raw, _ = _vs.shape_joint_trajectory(t_s, q_ref_base, shaper_mode=0 if eff_sm == 5 else eff_sm, fn1_hz=sc["fn1_hz"], zeta1=sc["zeta1"], fn2_hz=sc["fn2_hz"], zeta2=sc["zeta2"], notch_enable=False, notch_q=sc["notch_q"])
        t_pa7_raw, q_pa7_raw = np.asarray(t_pa7_raw, dtype=np.float64).ravel(), np.asarray(q_pa7_raw, dtype=np.float64)
        t_pa7_raw -= t_pa7_raw[0]
        dur_pa7 = float(t_pa7_raw[-1]) if len(t_pa7_raw) > 1 else 0.0
        if len(t_pa7_raw) >= 2 and abs(float(np.median(np.diff(t_pa7_raw))) - 0.001) <= 5.0e-5: t_pa7, q_ref_pa7_deg = t_pa7_raw, q_pa7_raw
        else:
            t_pa7 = np.linspace(0.0, dur_pa7, max(2, int(round(dur_pa7 * 1000.0)) + 1), dtype=np.float64)
            q_ref_pa7_deg = np.column_stack([np.interp(t_pa7, t_pa7_raw, q_pa7_raw[:, j]) for j in range(6)])
        use_v505_primary, sim_opt_kw = (lm != 0 and bool(vf & 0x70)), {}
        with suppress(Exception):
            import inspect as _inspect
            sp = _inspect.signature(_lqr.simulate_v505_closed_loop).parameters
            sim_opt_kw = {k: sc[k] for k in ("fn1_hz", "fn2_hz", "notch_q") if k in sp}
        v504_cfg = (lm, lf, gs, vf & 0x0F) if (lm != 0 and not use_v505_primary) else (base_mode, base_flags, gs, (vf & 0x0F) or 0x07)
        v505_cfg = (lm, lf, gs, vf) if use_v505_primary else (4, 0xFF, max(gs, 1.2), _VIB_FLAGS_V505_DEFAULT)
        sim_v504, sim_v505 = [(_chk_cancel(), _lqr.simulate_v505_closed_loop(t_pa7, q_ref_pa7_deg, lqr_mode=c0, lqr_flags=c1, gain_scale=c2, axis_kp_scale=kp6, vib_flags=c3, motor_ppr=ppr_v, include_gravity_sag=True, **sim_opt_kw))[1] for c0, c1, c2, c3 in (v504_cfg, v505_cfg)]
    _chk_cancel()
    t_pa7_s, t_v505_s, err_pa7_mm, err_v505_mm = (np.asarray(d[k], dtype=np.float64) for d, k in ((sim_v504, "t_s"), (sim_v505, "t_s"), (sim_v504, "err_mm"), (sim_v505, "err_mm")))
    dz_v504_mm, dz_v505_mm = (np.asarray(d["tcp_act_mm"], dtype=np.float64)[:, 2] - np.asarray(d["tcp_ref_mm"], dtype=np.float64)[:, 2] for d in (sim_v504, sim_v505))
    if lm == 0: active_cfg, max_tau_axes_nm, q_fft_ref, q_fft_link, t_fft = "PD", [float(np.max(np.abs(base_eval["PD"][3][:, j]))) for j in range(6)], q_ref_base, np.degrees(base_eval["PD"][0]), t_s
    else:
        sim_act, active_cfg = (sim_v505, "V505_Full_Hybrid") if use_v505_primary else (sim_v504, "DeepLQR_Enc_PA7")
        max_tau_axes_nm, q_fft_ref, q_fft_link, t_fft = list(sim_act["max_tau_axes_nm"]), sim_act["q_ref_deg"], sim_act["q_link_deg"], (t_v505_s if use_v505_primary else t_pa7_s)
    rated_tr_nm = tuple(float(x) for x in _tsr.GEARBOX_RATED_TR_NM)
    tau_pct_tr = [100.0 * max_tau_axes_nm[j] / max(rated_tr_nm[j], 1.0e-9) for j in range(6)]
    fft = _vs.compute_vibration_fft_rms(t_fft, q_fft_ref, q_fft_link, fn1_hz=sc["fn1_hz"], fn2_hz=sc["fn2_hz"], fn3_hz=16.60)
    _pack_row = lambda iso_d, tj3: {**{k: float(iso_d[k]) for k in ("rmse_tcp_mm", "max_err_tcp_mm", "peak_vib_mm", "at_path_accuracy_mm", "co_corner_overshoot_mm", "delta_z_sag_rms_mm", "delta_z_sag_max_mm")}, "max_tau_j3_nm": float(tj3)}
    summary_5 = {**{k: _pack_row(base_eval[k][2], float(np.max(np.abs(base_eval[k][3][:, 2])))) for k in ("PD", "LQR_Linear", "DeepLQR_Enc")}, "DeepLQR_Enc_PA7": _pack_row(sim_v504["iso9283_metrics"], float(sim_v504["max_tau_axes_nm"][2])), "V505_Full_Hybrid": _pack_row(sim_v505["iso9283_metrics"], float(sim_v505["max_tau_axes_nm"][2]))}
    r_pd, r_504, r_505 = summary_5["PD"], summary_5["DeepLQR_Enc_PA7"], summary_5["V505_Full_Hybrid"]
    pct_red = lambda k: float((1.0 - r_505[k] / max(r_504[k], 1.0e-9)) * 100.0)
    return {
        "source_label": str(source_label), "preset_label": str(preset_label), "active_config_key": active_cfg, "t_s": t_s, "t_pa7_s": t_pa7_s, "t_v505_s": t_v505_s,
        "err_pd_mm": base_eval["PD"][1], "err_lqr_mm": base_eval["LQR_Linear"][1], "err_deep_mm": base_eval["DeepLQR_Enc"][1], "err_pa7_mm": err_pa7_mm, "err_v505_mm": err_v505_mm,
        "dz_v504_mm": dz_v504_mm, "dz_v505_mm": dz_v505_mm, "summary_4": {k: summary_5[k] for k in ("PD", "LQR_Linear", "DeepLQR_Enc", "DeepLQR_Enc_PA7")}, "summary_5": summary_5,
        "iso_v504": sim_v504["iso9283_metrics"], "iso_v505": sim_v505["iso9283_metrics"], "dz_sag_reduction_pct": pct_red("delta_z_sag_rms_mm"), "at_reduction_pct": pct_red("at_path_accuracy_mm"),
        "co_reduction_pct": pct_red("co_corner_overshoot_mm"), "max_tau_axes_nm": max_tau_axes_nm, "max_tau_axes_v504_nm": list(sim_v504["max_tau_axes_nm"]), "max_tau_axes_v505_nm": list(sim_v505["max_tau_axes_nm"]),
        "rated_tr_nm": rated_tr_nm, "tau_pct_tr": tau_pct_tr, "all_axes_within_tr": bool(all(p <= 100.0 for p in tau_pct_tr)), "fft": fft,
        "improve_vs_pd": float(r_pd["rmse_tcp_mm"] / max(summary_5[active_cfg]["rmse_tcp_mm"], 1.0e-9)), "improve_v505_vs_pd": float(r_pd["rmse_tcp_mm"] / max(r_505["rmse_tcp_mm"], 1.0e-9)),
        "improve_v505_vs_v504": float(r_504["rmse_tcp_mm"] / max(r_505["rmse_tcp_mm"], 1.0e-9)), "elapsed_s": float(time.perf_counter() - t_wall0), "n_steps": int(len(t_fft)),
        "lqr_mode": lm, "lqr_flags": lf, "gain_scale": gs, "shaper_mode": sm, "eff_shaper_mode": eff_sm, "ref_notch_enable": False, "vib_flags": vf, "v505_vib_flags": v505_cfg[3],
        "fn1_hz": sc["fn1_hz"], "fn2_hz": sc["fn2_hz"], "notch_q": sc["notch_q"], "motor_ppr": ppr_v, "window_start_s": float(win_start_s), "window_duration_s": float(t_s[-1]) if len(t_s) else 0.0, "total_traj_duration_s": float(total_traj_dur_s),
    }
_CSV_CFG_COLS = (("rmse_tcp_mm", 5), ("max_err_tcp_mm", 5), ("peak_vib_mm", 5), ("at_path_accuracy_mm", 5), ("co_corner_overshoot_mm", 5), ("delta_z_sag_rms_mm", 5), ("delta_z_sag_max_mm", 5), ("max_tau_j3_nm", 4))
def export_dry_run_report(fig, result: dict, out_dir: str, prefix: str = "dry_run_v505") -> tuple[str, str]:
    """PY21-E07 / Q21-07: Xuất atomic PNG (200 DPI) + CSV (UTF-8-SIG), dọn sạch tệp tạm/PNG mồ côi khi lỗi."""
    import csv, datetime as _dt, os
    if not isinstance(result, dict): raise ValueError("result phải là dict hợp lệ từ run_dry_run_lqr_pa7")
    target_dir = os.path.abspath(str(out_dir or os.getcwd()))
    os.makedirs(target_dir, exist_ok=True)
    safe_pfx = "".join(ch if (ch.isalnum() or ch in ("_", "-")) else "_" for ch in str(prefix or "dry_run_v505")).strip("_") or "dry_run_v505"
    ts_str = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    png_path, csv_path = os.path.join(target_dir, f"{safe_pfx}_{ts_str}.png"), os.path.join(target_dir, f"{safe_pfx}_{ts_str}.csv")
    png_tmp, csv_tmp, png_committed = png_path + ".tmp", csv_path + ".tmp", False
    s5 = result.get("summary_5") or result.get("summary_4") or {}
    r_504, r_505, fft = s5.get("DeepLQR_Enc_PA7") or {}, s5.get("V505_Full_Hybrid") or {}, _safe_dict(result.get("fft"))
    max_tau, rated_tr, tau_pct = list(result.get("max_tau_axes_nm") or (0.0,) * 6), list(result.get("rated_tr_nm") or (22.5, 128.0, 54.0, 30.0, 30.0, 0.85)), list(result.get("tau_pct_tr") or (0.0,) * 6)
    _at, _arr1 = (lambda seq, j, d=0.0: float(seq[j]) if j < len(seq) else d), (lambda k, fb=(): np.asarray(result.get(k) if result.get(k) is not None else fb, dtype=np.float64).ravel())
    t_s = _arr1("t_s")
    t_pa7 = _arr1("t_pa7_s", t_s)
    t_v505 = _arr1("t_v505_s", t_pa7)
    err_pd, err_lqr, err_deep, err_pa7, err_v505, dz_504, dz_505 = (_arr1(k) for k in ("err_pd_mm", "err_lqr_mm", "err_deep_mm", "err_pa7_mm", "err_v505_mm", "dz_v504_mm", "dz_v505_mm"))
    _rf = lambda d, k, nd=5: f"{float(d.get(k, 0.0)):.{nd}f}"
    meta_rows = [["[METADATA]"], ["Truong", "Gia_tri"], *([k, v] for k, v in (
        ("Timestamp", ts_str), ("Source_Label", str(result.get("source_label", ""))), ("Preset_Label", str(result.get("preset_label", ""))),
        ("Active_Config_Key", str(result.get("active_config_key", "V505_Full_Hybrid"))), ("Elapsed_s", _rf(result, "elapsed_s", 4)), ("N_Steps_1kHz", int(result.get("n_steps", 0))),
        ("Shaper_Mode", int(result.get("shaper_mode", 0))), ("Vib_Flags_Hex", f"0x{int(result.get('vib_flags', 0)):02X}"), ("V505_Vib_Flags_Hex", f"0x{int(result.get('v505_vib_flags', result.get('vib_flags', _VIB_FLAGS_V505_DEFAULT))):02X}"),
        ("Improve_Active_vs_PD_x", f"{float(result.get('improve_vs_pd', 1.0)):.3f}"), ("Improve_v505_vs_PD_x", f"{float(result.get('improve_v505_vs_pd', result.get('improve_vs_pd', 0.0))):.3f}"), ("Improve_v505_vs_v504_x", f"{float(result.get('improve_v505_vs_v504', 1.0)):.3f}"),
        ("ISO9283_AT_v504_mm", _rf(r_504, "at_path_accuracy_mm")), ("ISO9283_AT_v505_mm", _rf(r_505, "at_path_accuracy_mm")), ("ISO9283_AT_Reduction_Pct", _rf(result, "at_reduction_pct", 2)),
        ("ISO9283_CO_v504_mm", _rf(r_504, "co_corner_overshoot_mm")), ("ISO9283_CO_v505_mm", _rf(r_505, "co_corner_overshoot_mm")), ("DeltaZ_Sag_RMS_v504_mm", _rf(r_504, "delta_z_sag_rms_mm")),
        ("DeltaZ_Sag_RMS_v505_mm", _rf(r_505, "delta_z_sag_rms_mm")), ("DeltaZ_Sag_Reduction_Pct", _rf(result, "dz_sag_reduction_pct", 2)), ("All_Axes_Within_TR", "PASS" if result.get("all_axes_within_tr", False) else "OVER_TR"),
    )), [], ["[SO_SANH_5_CAU_HINH_ISO9283]"], ["Cau_hinh", "RMSE_TCP_mm", "Max_Err_TCP_mm", "Peak_Vib_mm", "AT_ISO9283_mm", "CO_ISO9283_mm", "DeltaZ_Sag_RMS_mm", "DeltaZ_Sag_Max_mm", "Max_Tau_J3_Nm"]]
    try:
        fig.savefig(png_tmp, dpi=200, format="png", facecolor="#ffffff")
        with open(csv_tmp, "w", encoding="utf-8-sig", newline="") as f:
            w = csv.writer(f)
            w.writerows(meta_rows)
            w.writerows([k, *(f"{float((s5.get(k) or {}).get(c, 0.0)):.{d}f}" for c, d in _CSV_CFG_COLS)] for k in ("PD", "LQR_Linear", "DeepLQR_Enc", "DeepLQR_Enc_PA7", "V505_Full_Hybrid") if k in s5)
            w.writerows([[], ["[MO_MEN_6_TRUC_VS_TR_DATASHEET]"], ["Truc", "Max_Tau_Nm", "Rated_TR_Nm", "Pct_TR", "Trang_thai"], *([f"K{j + 1}", f"{_at(max_tau, j):.4f}", f"{_at(rated_tr, j, 1.0):.2f}", f"{(pj := _at(tau_pct, j)):.2f}", "OVER" if pj > 100.0 else ("WARN" if pj >= 70.0 else "OK")] for j in range(6))])
            pk_f, pk_a, v_rms, m_pct = (fft.get(k) or (0.0,) * 6 for k in ("peak_freq_hz", "peak_amp_deg", "vib_rms_deg", "modal_band_energy_pct"))
            w.writerows([[], ["[PHO_FFT_DINH_DAO_DONG]"], ["Truc", "Peak_Freq_Hz", "Peak_Amp_deg", "Vib_RMS_deg", "Modal_Band_Energy_Pct"], *([f"K{j + 1}", f"{_at(pk_f, j):.3f}", f"{_at(pk_a, j):.5f}", f"{_at(v_rms, j):.5f}", f"{_at(m_pct, j):.2f}"] for j in range(6)), ["DOMINANT", _rf(fft, "dominant_freq_hz", 3), str(fft.get("dominant_axis_name", "K1")), _rf(fft, "dominant_rms_deg", 5), ""], [], ["[CHUOI_THOI_GIAN_SAI_SO_TCP_5_CAU_HINH]"], ["t_s", "err_pd_mm", "err_lqr_mm", "err_deep_mm", "err_v504_pa7_mm", "err_v505_full_mm", "dz_v504_mm", "dz_v505_mm"]])
            if (n_base := min(len(t_s), len(err_pd), len(err_lqr), len(err_deep))) > 0:
                idxs, t_q = list(range(0, n_base, max(1, n_base // 450))), t_s[:n_base]
                if idxs[-1] != n_base - 1: idxs.append(n_base - 1)
                _ip = lambda ta, ya: np.interp(t_q, ta, ya) if (len(ta) >= 2 and len(ya) == len(ta)) else np.zeros(n_base)
                pa7_i, v505_i, dz4_i, dz5_i = _ip(t_pa7, err_pa7), _ip(t_v505, err_v505), _ip(t_pa7, dz_504), _ip(t_v505, dz_505)
                w.writerows([f"{float(t_s[k]):.4f}", *(f"{float(a[k]):.5f}" for a in (err_pd, err_lqr, err_deep, pa7_i, v505_i, dz4_i, dz5_i))] for k in idxs)
        os.replace(png_tmp, png_path)
        png_committed = True
        os.replace(csv_tmp, csv_path)
    except Exception:
        for p_clean in (png_tmp, csv_tmp, *((png_path,) if png_committed else ())):
            with suppress(OSError):
                if os.path.exists(p_clean): os.unlink(p_clean)
        raise
    return png_path, csv_path
def _ensure_dry_run_ttk_styles(win):
    with suppress(Exception): _ensure_views_ui_theme(win)
_DR_KPI_SPECS = (("rmse", "RMSE TCP (v505 vs v504)", "#15803d"), ("at", "ISO 9283 · AT (Độ chính xác)", "#334155"), ("co", "ISO 9283 · CO (Vượt góc cua)", "#15803d"), ("dz", "Võng δ_Z (v504 → v505)", "#15803d"), ("imp", "Giảm sai số (vs PD / v504)", "#15803d"), ("tr", "Tải cực đại T_R (6 trục)", "#334155"))
_DR_SUBPLOT_TITLES = ("1. So sánh 5 cấu hình: RMSE TCP · Võng δ_Z · AT ISO 9283 (mm)", "2. Sai số bám TCP theo thời gian ‖e_TCP(t)‖ (5 cấu hình)", "3. Phổ Dao động Dư FFT K1/K2/K3 (Hz)", "4. Tải Mô-men cực đại 6 khớp (% T_R Datasheet · v505)")
_DR_DEFAULT_PRESET = {"label": "v505 Full Hybrid", "lqr_mode": 4, "lqr_flags": 0xFF, "gain_scale": 1.20, "axis_kp": (1.0,) * 6, "shaper_mode": 4, "vib_flags": _VIB_FLAGS_V505_DEFAULT, "fn1_hz": 12.252, "zeta1": 0.035, "fn2_hz": 14.539, "zeta2": 0.035, "notch_q": 4.5}
def _bar_color_for_pct(pct: float) -> str:
    return "#dc2626" if pct > 90.0 else ("#c2410c" if pct >= 70.0 else "#15803d")
def _unpack_summary_5(res: dict):
    s5, active_cfg = (res.get("summary_5") or res["summary_4"]), str(res.get("active_config_key") or "V505_Full_Hybrid")
    r504, r505 = s5["DeepLQR_Enc_PA7"], (s5.get("V505_Full_Hybrid") or s5["DeepLQR_Enc_PA7"])
    r_act, is_v505, is_v504, vf_hex = (s5.get(active_cfg) or r505), active_cfg == "V505_Full_Hybrid", active_cfg == "DeepLQR_Enc_PA7", f"0x{int(res.get('vib_flags', 0)):02X}"
    return s5, active_cfg, r504, r505, r_act, is_v505, is_v504, (f"v505 ({vf_hex})" if is_v505 else (f"v504 ({vf_hex})" if is_v504 else "PD Bypass"))
def _build_diag_kpi_and_bars(win, ui, rated_tr_default, state, win_alive_fn):
    kpi_card = _card_frame(win, pad=(6, 4), fill="x", padx=8, pady=(0, 4))
    kpi_strip = _pack_w(tk.Frame(kpi_card, bg="#ffffff"), fill="x", pady=(0, 3))
    tk.Frame(kpi_card, bg="#e2e8f0", height=1).pack(fill="x", pady=(0, 3))
    tr_grid = _pack_w(tk.Frame(kpi_card, bg="#ffffff"), fill="x")
    kpi_vars, kpi_title_vars, kpi_val_labels, axis_bars, axis_val_labels = {}, {}, {}, [], []
    for c_k in range(3): kpi_strip.columnconfigure(c_k, weight=1, uniform="kpi3")
    for idx_k, (k_key, k_title, k_col) in enumerate(_DR_KPI_SPECS):
        tile = tk.Frame(kpi_strip, bg="#f8fafc", highlightbackground="#e2e8f0", highlightthickness=1, padx=5, pady=2)
        tile.grid(row=idx_k // 3, column=idx_k % 3, sticky="ew", padx=(0 if idx_k % 3 == 0 else 4, 0), pady=(0 if idx_k < 3 else 2, 0))
        kpi_vars[k_key], kpi_title_vars[k_key] = tk.StringVar(master=win, value="—"), tk.StringVar(master=win, value=k_title)
        tk.Label(tile, textvariable=kpi_title_vars[k_key], bg="#f8fafc", fg="#4b5563", font=ui.FONT_UI_BOLD, anchor="w").pack(side="left", padx=(0, 6))
        kpi_val_labels[k_key] = _pack_w(tk.Label(tile, textvariable=kpi_vars[k_key], bg="#f8fafc", fg=k_col, font=ui.FONT_UI_BOLD, anchor="e"), side="right")
    for j, tr_j in enumerate(rated_tr_default):
        tr_grid.columnconfigure(j, weight=1, uniform="tr6")
        cell = tk.Frame(tr_grid, bg="#f8fafc", highlightbackground="#e2e8f0", highlightthickness=1, padx=4, pady=3)
        cell.grid(row=0, column=j, sticky="ew", padx=(0 if j == 0 else 3, 0))
        tr_txt = f"{tr_j:.2f}" if tr_j < 5.0 else (f"{tr_j:.0f}" if abs(tr_j - round(tr_j)) < 1e-6 else f"{tr_j:.1f}")
        tk.Label(cell, text=f"K{j + 1} (T_R {tr_txt} N·m)", bg="#f8fafc", fg="#334155", font=ui.FONT_UI_BOLD, anchor="w").pack(fill="x")
        axis_bars.append(_pack_w(tk.Canvas(cell, width=1, height=10, bg="#e2e8f0", highlightthickness=0, bd=0), fill="x", pady=(2, 2)))
        axis_val_labels.append(_pack_w(tk.Label(cell, text="0.0 N·m (0.0%)", bg="#f8fafc", fg="#4b5563", font=ui.FONT_UI_BOLD, anchor="e"), fill="x"))
    def _redraw_bar(j: int, pct: float):
        cv = axis_bars[j]
        with suppress(Exception):
            w_cv, h_cv = max(int(cv.winfo_width()), 60), max(int(cv.winfo_height()), 10)
            cv.delete("all")
            if (fill_w := int(round((max(0.0, min(100.0, float(pct))) / 100.0) * w_cv))) > 0: cv.create_rectangle(0, 0, fill_w, h_cv, fill=_bar_color_for_pct(float(pct)), outline="")
            cv.create_line(int(round(0.80 * w_cv)), 0, int(round(0.80 * w_cv)), h_cv, fill="#cbd5e1", width=1)
    def _flush_bars():
        state["bar_cfg_after_id"] = None
        if win_alive_fn():
            dirty = list(state["bar_cfg_dirty"])
            state["bar_cfg_dirty"].clear()
            for jj in dirty: _redraw_bar(jj, state["last_pcts"][jj])
    def _on_cfg(ev, jj: int):
        w_new = int(getattr(ev, "width", 0) or 0)
        if state["closing"] or (state["bar_cfg_widths"][jj] > 0 and abs(w_new - state["bar_cfg_widths"][jj]) < 4): return
        state["bar_cfg_widths"][jj] = w_new
        state["bar_cfg_dirty"].add(jj)
        _cancel_after_keys(win, state, "bar_cfg_after_id")
        state["bar_cfg_after_id"] = win.after(60, _flush_bars) if win_alive_fn() else None
    for j_idx, cv_i in enumerate(axis_bars): cv_i.bind("<Configure>", lambda _e, jj=j_idx: _on_cfg(_e, jj))
    return kpi_vars, kpi_title_vars, kpi_val_labels, axis_val_labels, _redraw_bar
class _DiagAsyncWorkerRunner:
    """Bộ điều phối chạy nền có khóa _BG_COMPUTE_LOCK, hủy an toàn và poll Tk sau 40 ms."""
    __slots__ = ("win", "state", "alive_fn", "cancel_fn", "on_ok", "on_err", "on_done", "on_cancel_ui", "name")
    def __init__(self, win, state, alive_fn, cancel_fn, on_ok, on_err, on_done, on_cancel_ui, name="DiagWorker"):
        self.win, self.state, self.alive_fn, self.cancel_fn, self.on_ok, self.on_err, self.on_done, self.on_cancel_ui, self.name = win, state, alive_fn, cancel_fn, on_ok, on_err, on_done, on_cancel_ui, name
    def run(self, compute_fn, *, async_mode=False, reraise=False):
        if not async_mode:
            try:
                out = compute_fn()
                if self.alive_fn() and not self.cancel_fn(): self.on_ok(out)
                return out
            except Exception as exc:
                self.on_err(exc)
                if reraise: raise
                return None
            finally: self.on_done()
        import queue
        res_q = queue.Queue(maxsize=1)
        def _worker():
            bg_lock, acquired = None, False
            with suppress(Exception):
                from . import hmi_app_helpers as _hah
                bg_lock = getattr(_hah, "_BG_COMPUTE_LOCK", None)
            try:
                if bg_lock is not None:
                    while not bg_lock.acquire(timeout=0.05):
                        if self.cancel_fn(): raise _DryRunCancelled("Đã hủy chạy thử ảo (STOP KHẨN).")
                    acquired = True
                res_q.put((True, compute_fn()))
            except Exception as exc: res_q.put((False, exc))
            finally:
                if acquired and bg_lock is not None:
                    with suppress(Exception): bg_lock.release()
        def _poll_done():
            self.state["poll_after_id"] = None
            if not self.alive_fn(): return self.state.__setitem__("running", False)
            try: ok, payload = res_q.get_nowait()
            except queue.Empty:
                self.state["poll_after_id"] = self.win.after(40, _poll_done) if self.alive_fn() else None
                return self.state.__setitem__("running", bool(self.state["poll_after_id"]))
            try:
                if self.alive_fn(): (self.on_cancel_ui() if self.cancel_fn() else (self.on_ok(payload) if ok else self.on_err(payload)))
            finally: self.on_done()
        self.state["worker_thread"] = self.win._dry_run_thread = worker = threading.Thread(target=_worker, name=self.name, daemon=True)
        worker.start()
        self.state["poll_after_id"] = self.win.after(40, _poll_done) if self.alive_fn() else None
        self.state["running"] = bool(self.state["poll_after_id"])
        return None
def _render_dry_run_axes(axes_4, res: dict, leg_vis: bool):
    ax_bar, ax_err, ax_fft, ax_tr = axes_4
    s5, active_cfg, _r504, r505, r_act, is_v505, is_v504, cfg_tag = _unpack_summary_5(res)
    at5, co5, ata, coa = float(r505.get("at_path_accuracy_mm", 0.0)), float(r505.get("co_corner_overshoot_mm", 0.0)), float(r_act.get("at_path_accuracy_mm", 0.0)), float(r_act.get("co_corner_overshoot_mm", 0.0))
    tau_axes, rated_tr, pcts = res["max_tau_axes_nm"], res["rated_tr_nm"], res["tau_pct_tr"]
    for a in axes_4: a.clear()
    _style_matlab_light_ax(ax_bar, "1. So sánh 5 cấu hình: RMSE · AT ISO 9283 · Võng δ_Z", "", "Sai số / Võng (mm, log)")
    x5, bw, bar_cols = np.arange(len(_CFG_ORDER_5), dtype=np.float64), 0.26, [c[2] for c in _CFG_ORDER_5]
    gv = lambda fld: [max(float((s5.get(k) or {}).get(fld, 0.0)), 1.0e-4) for k, _, _ in _CFG_ORDER_5]
    rmse_v, at_v, dz_v = gv("rmse_tcp_mm"), gv("at_path_accuracy_mm"), gv("delta_z_sag_rms_mm")
    for bg_i, vg_i, my_i, ct_i, fl_i in ((ax_bar.bar(x5 - bw, rmse_v, width=bw, color=bar_cols, alpha=0.95, label="RMSE TCP"), rmse_v, 1.10, "#0f172a", False), (ax_bar.bar(x5, at_v, width=bw, color=bar_cols, alpha=0.58, edgecolor=bar_cols, linewidth=0.8, label="AT (ISO 9283)"), at_v, 1.45, "#334155", False), (ax_bar.bar(x5 + bw, dz_v, width=bw, color=bar_cols, alpha=0.25, edgecolor=bar_cols, linewidth=1.0, hatch="///", label="Võng δ_Z RMS"), dz_v, 1.10, "#475569", True),):
        _annotate_bars(ax_bar, bg_i, vg_i, lambda _i, v, fl=fl_i: f"{v:.3f}" if (fl and v < 0.2) else (f"{v:.2f}" if v < 10.0 else f"{v:.1f}"), mult=my_i, color=ct_i)
    all_pos = [v for v in (rmse_v + at_v + dz_v) if v > 1.0e-4]
    ax_bar.set(yscale="log", ylim=(max(min(all_pos) * 0.35, 0.015) if all_pos else 0.03, max(max(all_pos) * 6.2, 2.0) if all_pos else 30.0), xticks=x5)
    ax_bar.set_xticklabels([f"[{c[1]}]" if c[0] == active_cfg else c[1] for c in _CFG_ORDER_5], fontsize=9, fontweight="bold")
    ax_bar.legend(loc="upper right", ncol=3, fontsize=9, **_LEG_KW)
    p_d = 3 if is_v504 else 2
    err_ttl = f"2. Sai số ‖e_TCP(t)‖ (v505: AT={at5:.3f}, CO={co5:.3f}, δ_Z {_fmt_signed_pct(res.get('dz_sag_reduction_pct', 0.0), 0)})" if is_v505 else f"2. Sai số ‖e_TCP(t)‖ ({cfg_tag}: RMSE={float(r_act['rmse_tcp_mm']):.{p_d}f}, AT={ata:.{p_d}f}, CO={coa:.{p_d}f})"
    _style_matlab_light_ax(ax_err, err_ttl, "Thời gian t (s)", "‖e_TCP‖ (mm)")
    if (err_pool := _plot_decimated_series(ax_err, [(t_e, y_e, dict(color=c_e, linestyle=ls_e, linewidth=lw_e, label=lb_e)) for lb_e, t_e, y_e, c_e, ls_e, lw_e in (("PD", res["t_s"], res["err_pd_mm"], "#dc2626", ":", 1.15), ("LQR", res["t_s"], res["err_lqr_mm"], "#b45309", "--", 1.25), ("Deep V6", res["t_s"], res["err_deep_mm"], "#0369a1", "-.", 1.35), ("v504 PA7", res["t_pa7_s"], res["err_pa7_mm"], "#0f766e", "--", 1.55), ("v505 Full", res.get("t_v505_s"), res.get("err_v505_mm"), "#15803d", "-", 2.00))], target_points=1200)):
        _autoscale_y_safe(ax_err, np.concatenate(err_pool), min_span=0.25, floor_zero=True)
    ax_err.set_xlim(0.0, max(0.1, *(float(ta[-1]) for ta in (res["t_s"], res["t_pa7_s"], res.get("t_v505_s")) if ta is not None and len(ta))))
    ax_err.legend(loc="upper right", ncol=3, fontsize=9, **_LEG_KW)
    fft = res.get("fft") or {}
    _style_matlab_light_ax(ax_fft, f"3. Phổ Dao động Dư FFT K1–K3 · {cfg_tag} (Đỉnh {fft.get('dominant_axis_name', 'K1')}: {float(fft.get('dominant_freq_hz', 0.0)):.2f} Hz)", "Tần số (Hz)", "Biên độ (°)")
    freqs, amp_m, fn1_v, fn2_v = fft.get("freqs_hz"), fft.get("amp_deg"), float(res.get("fn1_hz", 12.252)), float(res.get("fn2_hz", 14.539))
    if freqs is not None and amp_m is not None and len(freqs) >= 2:
        use_m = bool(np.any(f_mask := (freqs >= 0.5) & (freqs <= 45.0)))
        f_sub, fft_vals = (freqs[f_mask] if use_m else freqs), []
        for ax_i, lbl_f, col_f, lw_f in ((0, "K1", "#0284c7", 1.5), (1, "K2", "#b45309", 1.4), (2, "K3", "#15803d", 1.5)):
            if amp_m.shape[0] > ax_i:
                ax_fft.plot(f_sub, a_sub := (amp_m[ax_i, f_mask] if use_m else amp_m[ax_i]), color=col_f, linewidth=lw_f, label=lbl_f)
                fft_vals.append(a_sub)
        for xv, col_v, ls_v, lw_v, lbl_v in ((fn1_v, "#b45309", "--", 1.1, f"fn1 {fn1_v:.2f} Hz"), (fn2_v, "#dc2626", ":", 1.1, f"fn2 {fn2_v:.2f} Hz"), (16.60, "#0f766e", "-.", 1.0, "J3 16.60 Hz")): ax_fft.axvline(xv, color=col_v, linestyle=ls_v, linewidth=lw_v, alpha=0.85, label=lbl_v)
        ax_fft.set_xlim(0.0, 45.0)
        if fft_vals: _autoscale_y_safe(ax_fft, np.concatenate(fft_vals), min_span=0.01, floor_zero=True)
        ax_fft.legend(loc="upper right", ncol=2, fontsize=9, **_LEG_KW)
    else: ax_fft.text(0.5, 0.5, "Không đủ mẫu FFT", ha="center", va="center", transform=ax_fft.transAxes, fontsize=9, color="#475569")
    _style_matlab_light_ax(ax_tr, f"4. Kiểm tra Mô-men 6 khớp vs T_R Datasheet ({cfg_tag})", "Khớp Robot", "Tải cực đại (% T_R)")
    x6 = np.arange(6, dtype=np.float64)
    b6 = ax_tr.bar(x6, pcts, width=0.56, color=[_bar_color_for_pct(float(p)) for p in pcts], alpha=0.90)
    ax_tr.axhline(100.0, color="#dc2626", linestyle="--", linewidth=1.3, label="Giới hạn 100% T_R")
    ax_tr.axhline(80.0, color="#b45309", linestyle=":", linewidth=1.1, label="Cảnh báo 80% T_R")
    ax_tr.set(ylim=(0.0, max(145.0, (max(pcts) if pcts else 0.0) * 1.48)), xticks=x6)
    ax_tr.set_xticklabels([f"K{j + 1}" for j in range(6)], fontsize=9, fontweight="bold")
    _annotate_bars(ax_tr, b6, pcts, lambda i, p: f"{p:.1f}%\n({(f'{tau_axes[i]:.2f}' if rated_tr[i] < 5.0 else f'{tau_axes[i]:.1f}')})", add=2.0)
    if ax_tr.get_legend_handles_labels()[0]: ax_tr.legend(loc="upper right", fontsize=9, **_LEG_KW)
    if not leg_vis: _set_legs_vis(axes_4, False)
def show_dry_run_window(root, *, list_samples_cb=None, load_sample_points_cb=None, compose_text_points_cb=None, get_current_cfg_cb=None, presets=(), initial_sample: str = "", initial_text: str = "VIỆT NAM", default_export_dir: str = "", title: str = "Chạy Thử Ảo Toàn Chuỗi v505 (5 Cấu hình · ISO 9283 · 1 kHz)",):
    """Cửa sổ ISA-101 Light chạy thử ảo 1 kHz (PD / LQR / Deep V6 / v504 PA7 / v505 Full Hybrid + ISO 9283) & xuất PNG/CSV."""
    import os
    from tkinter import filedialog
    from . import thong_so_robot as _tsr
    win, ui = _make_toplevel_shell(root, title, 1240, 685, 16, 12, bg="#f1f5f9")
    win.minsize(920, 560)
    rated_tr_default = tuple(float(x) for x in _tsr.GEARBOX_RATED_TR_NM)
    fallback_sample_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "du_lieu_test")
    default_presets, tab_cfg_label = (tuple(getattr(ui, "MASTER_CONTROL_PRESETS", ()) or ()) or (_DR_DEFAULT_PRESET,)), "Theo cấu hình Tab 2/3"
    preset_map = {str(it.get("label") or it.get("short_label") or it.get("key") or f"Preset {i + 1}"): dict(it) for i, it in enumerate(presets or default_presets) if isinstance(it, dict)} or {_DR_DEFAULT_PRESET["label"]: dict(_DR_DEFAULT_PRESET)}
    preset_labels = list(preset_map.keys()) + ([tab_cfg_label] if tab_cfg_label not in preset_map else [])
    source_mode_var, sample_var, custom_text_var, preset_var = tk.StringVar(master=win, value="sample"), tk.StringVar(master=win, value=""), tk.StringVar(master=win, value=str(initial_text or "VIỆT NAM")), tk.StringVar(master=win, value=preset_labels[0])
    status_var = tk.StringVar(master=win, value="Sẵn sàng — chọn câu mẫu hoặc gõ chữ rồi nhấn Chạy Thử Ảo 1 kHz.")
    state = {"display_to_file": {}, "file_to_display": {}, "last_pcts": [0.0] * 6, "running": False, "closing": False, "cancelled": False, "poll_after_id": None, "bar_cfg_after_id": None, "bar_cfg_widths": [0] * 6, "bar_cfg_dirty": set(), "worker_thread": None, "leg_vis": True}
    def _cancel_dry_run_timers():
        state["closing"] = state["cancelled"] = True
        _cancel_after_keys(win, state, "poll_after_id", "bar_cfg_after_id")
    ctrl_card = _card_frame(win, fill="x", padx=8, pady=(6, 4))
    r0, r1 = _pack_w(tk.Frame(ctrl_card, bg="#ffffff"), fill="x", pady=(0, 3)), _pack_w(tk.Frame(ctrl_card, bg="#ffffff"), fill="x")
    _pack_seg(r0, (("sample", "Câu mẫu (du_lieu_test)"), ("text", "Gõ chữ tiếng Việt")), source_mode_var, compact=True, pack_kw={"side": "left", "padx": (0, 6)})
    cmb_sample = _pack_w(ttk.Combobox(r0, textvariable=sample_var, state="readonly", width=28), side="left", padx=(0, 4))
    btn_refresh = _pack_w(ui.make_btn(r0, "Làm mới", role="neutral", compact=True), side="left", padx=(0, 6))
    tk.Label(r0, text="|", bg="#ffffff", fg="#cbd5e1", font=ui.FONT_UI_BOLD).pack(side="left", padx=(0, 6))
    ent_text = _pack_w(ttk.Entry(r0, textvariable=custom_text_var, width=24), side="left", padx=(0, 4))
    tk.Label(r1, text="Preset điều khiển:", bg="#ffffff", fg="#334155", font=ui.FONT_UI_BOLD).pack(side="left", padx=(0, 4))
    ttk.Combobox(r1, textvariable=preset_var, values=preset_labels, state="readonly", width=38).pack(side="left", padx=(0, 6))
    btn_run = _pack_w(ui.make_btn(r1, "Chạy Thử Ảo 1 kHz", role="primary", compact=True), side="left", padx=(0, 6))
    btn_export = _pack_w(ui.make_btn(r1, "Xuất báo cáo PNG/CSV", role="neutral", compact=True), side="left", padx=(0, 8))
    lbl_status = _pack_w(tk.Label(r1, textvariable=status_var, width=1, anchor="w", bg="#f8fafc", fg="#334155", font=ui.FONT_UI, padx=5, pady=2, highlightbackground="#e2e8f0", highlightthickness=1), side="left", fill="x", expand=True)
    _win_alive = lambda: (not state["closing"]) and (_tk_alive(win) or (state.__setitem__("closing", True) and False))
    kpi_vars, kpi_title_vars, kpi_val_labels, axis_val_labels, _redraw_axis_bar = _build_diag_kpi_and_bars(win, ui, rated_tr_default, state, _win_alive)
    fig, axes_l, _ = _build_diag_fig_canvas(win, 2, 2, figsize=(12.0, 3.9), facecolor="#ffffff", pack_canvas=False, adj_kw=dict(wspace=0.22, hspace=0.42, left=0.095, right=0.985, top=0.92, bottom=0.10))
    axes_4 = tuple(axes_l)
    for ax_i, t_i in zip(axes_4, _DR_SUBPLOT_TITLES):
        _style_matlab_light_ax(ax_i, t_i)
        ax_i.text(0.5, 0.5, "Nhấn 'Chạy Thử Ảo 1 kHz' để chạy mô phỏng đóng vòng 5 cấu hình", ha="center", va="center", transform=ax_i.transAxes, fontsize=9, color="#475569")
    canvas, dr_toolbar = _embed_mpl_canvas_toolbar(win, fig, tb_side="bottom", tb_px=8, tb_py=(0, 4), cv_px=8, cv_py=(2, 2), draw_now=False)
    def _refresh_samples():
        raw_items = []
        if callable(list_samples_cb):
            with suppress(Exception): raw_items = list(list_samples_cb() or ())
        elif os.path.isdir(fallback_sample_dir):
            with suppress(Exception):
                import re
                raw_items = sorted([fn for fn in os.listdir(fallback_sample_dir) if fn.lower().endswith((".xlsx", ".csv")) and not fn.startswith("~$")], key=lambda s: tuple(int(p) if p.isdigit() else p for p in re.split(r"(\d+)", s.lower())))
        d2f, f2d, disp_list = {}, {}, []
        for item in raw_items:
            fn, lbl = (str(item[0]), str(item[1])) if (isinstance(item, (tuple, list)) and len(item) >= 2) else (str(item), os.path.basename(str(item)))
            lbl = f"{lbl} ({os.path.basename(fn)})" if lbl in d2f else lbl
            d2f[lbl], f2d[fn], f2d[os.path.basename(fn)] = fn, lbl, lbl
            disp_list.append(lbl)
        state["display_to_file"], state["file_to_display"], cmb_sample["values"], cur = d2f, f2d, disp_list, sample_var.get()
        if initial_sample and not cur: sample_var.set(f2d.get(initial_sample) or f2d.get(os.path.basename(initial_sample)) or (disp_list[0] if disp_list else ""))
        elif cur not in d2f and disp_list: sample_var.set(disp_list[0])
    _unwrap_points = lambda r, fb: (r.get("points"), str(r.get("label") or r.get("source_label") or fb)) if isinstance(r, dict) else ((r[0], r[1]) if (isinstance(r, tuple) and len(r) == 2 and isinstance(r[1], str)) else (r, fb))
    def _resolve_active_cfg():
        sel_preset, cfg, cur_cfg = preset_var.get(), dict(default_presets[0]), None
        if callable(get_current_cfg_cb):
            with suppress(Exception): cur_cfg = raw_c if isinstance(raw_c := (get_current_cfg_cb() or {}), dict) else None
        if sel_preset == tab_cfg_label and cur_cfg is not None: cfg.update(cur_cfg)
        else:
            if sel_preset in preset_map: cfg.update(preset_map[sel_preset])
            if cur_cfg is not None and "motor_ppr" in cur_cfg: cfg["motor_ppr"] = cur_cfg["motor_ppr"]
        return _sanitize_dry_run_cfg(cfg, sel_preset or str(cfg.get("label", "Dry-Run")))
    def _plan_standalone(path_or_raw):
        from . import trajectory as _traj
        return _traj.plan_trajectory_for_ui(path_or_raw, spacing_mm=2.0, v_max_rps=_tsr.SAFE_MOTOR_RPS_45V, a_max_rps2=_tsr.SAFE_MOTOR_ACCEL_RPS2_45V, motor_ppr=_tsr.MOTOR_PULSES_PER_REV, use_pvt=True, dt_s=0.010)["points"]
    def _load_trajectory_points(mode_src: str, custom_txt: str, sel_disp: str, fn: str):
        if mode_src == "text":
            if not custom_txt: raise ValueError("Hãy nhập chữ tiếng Việt cần ghép (ví dụ: ĐÀ NẴNG, BÁCH KHOA).")
            if callable(compose_text_points_cb):
                pts, lbl = _unwrap_points(compose_text_points_cb(custom_txt), f"Chữ ghép: {custom_txt}")
                if pts is not None and len(pts) >= 2: return pts, lbl
                raise ValueError(f"Không tạo được quỹ đạo ghép chữ cho '{custom_txt}'.")
            if not any(ch.isalpha() for ch in custom_txt): raise ValueError(f"Không tìm thấy ký tự chữ tiếng Việt hợp lệ trong '{custom_txt}'.")
            try:
                from . import trajectory as _traj
                return _plan_standalone(_traj.compose_vietnamese_text_trajectory(custom_txt)), f"Chữ ghép: {custom_txt}"
            except FileNotFoundError:
                from . import lqr_encoder_ctrl as _lqr
                return _lqr.generate_benchmark_calligraphy_stroke(2.5), f"Nét mẫu ({custom_txt})"
        if callable(load_sample_points_cb) and fn:
            pts, lbl = _unwrap_points(load_sample_points_cb(fn), sel_disp or os.path.basename(fn))
            if pts is not None and len(pts) >= 2: return pts, lbl
        if fn and os.path.isfile(cand := (fn if os.path.isfile(fn) else os.path.join(fallback_sample_dir, fn))): return _plan_standalone(cand), (sel_disp or os.path.basename(cand))
        from . import lqr_encoder_ctrl as _lqr
        return _lqr.generate_benchmark_calligraphy_stroke(2.5), "Nét thư pháp chuẩn 2.5s"
    def _render_result(res: dict):
        _s5, _ac, r504, r505, r_act, is_v505, is_v504, cfg_tag = _unpack_summary_5(res)
        r4_rm, r5_rm, ra_rm = float(r504["rmse_tcp_mm"]), float(r505["rmse_tcp_mm"]), float(r_act["rmse_tcp_mm"])
        at5, co5, ata, coa = float(r505.get("at_path_accuracy_mm", 0.0)), float(r505.get("co_corner_overshoot_mm", 0.0)), float(r_act.get("at_path_accuracy_mm", 0.0)), float(r_act.get("co_corner_overshoot_mm", 0.0))
        dz4, dz5, dza = float(r504.get("delta_z_sag_rms_mm", 0.0)), float(r505.get("delta_z_sag_rms_mm", 0.0)), float(r_act.get("delta_z_sag_rms_mm", 0.0))
        dz_red, at_red, co_red = float(res.get("dz_sag_reduction_pct", 0.0)), float(res.get("at_reduction_pct", 0.0)), float(res.get("co_reduction_pct", 0.0))
        imp_a, imp_5pd, imp_54 = float(res.get("improve_vs_pd", 1.0)), float(res.get("improve_v505_vs_pd", float(res.get("improve_vs_pd", 1.0)))), float(res.get("improve_v505_vs_v504", 1.0))
        tau_axes, rated_tr, pcts = res["max_tau_axes_nm"], res["rated_tr_nm"], res["tau_pct_tr"]
        max_pct, max_ax = (max(pcts) if pcts else 0.0), (int(np.argmax(pcts)) + 1 if pcts else 1)
        _col3 = lambda v, t1, t2, c1: c1 if v < t1 else ("#c2410c" if v < t2 else "#dc2626")
        for k, ttl, val, fg_col in (
            ("rmse", "RMSE TCP (v505 vs v504)" if is_v505 else f"RMSE TCP ({cfg_tag})", f"{r5_rm:.3f} mm (v504: {r4_rm:.2f})" if is_v505 else f"{ra_rm:.3f} mm (v505: {r5_rm:.3f})", _col3(ra_rm, 0.6, 2.0, "#15803d")),
            ("at", f"ISO 9283 · AT ({'v505' if is_v505 else cfg_tag})", f"{at5:.3f} mm ({_fmt_signed_pct(at_red, 0)})" if is_v505 else f"{ata:.3f} mm (v505: {at5:.3f})", _col3(ata, 1.5, 3.0, "#334155")),
            ("co", f"ISO 9283 · CO ({'v505' if is_v505 else cfg_tag})", f"{co5:.3f} mm ({_fmt_signed_pct(co_red, 0)})" if is_v505 else f"{coa:.3f} mm (v505: {co5:.3f})", _col3(coa, 1.5, 3.0, "#15803d")),
            ("dz", "Võng δ_Z (v504 → v505)" if is_v505 else f"Võng δ_Z ({cfg_tag})", f"{dz4:.2f}→{dz5:.3f} mm ({_fmt_signed_pct(dz_red, 0)})" if is_v505 else f"{dza:.3f} mm (v505: {dz5:.3f})", ("#15803d" if dz_red >= 50.0 else "#c2410c") if is_v505 else _col3(dza, 0.5, 1.5, "#15803d")),
            ("imp", "Giảm sai số (vs PD / v504)" if is_v505 else ("Giảm sai số (v504 vs PD)" if is_v504 else "Giảm sai số (PD Bypass)"), f"{imp_5pd:.1f}× PD · {imp_54:.1f}× v504" if is_v505 else (f"{imp_a:.1f}× PD (v505: {imp_5pd:.1f}×)" if is_v504 else f"1.0× PD (v505: {imp_5pd:.1f}×)"), ("#15803d" if imp_5pd >= 10.0 else ("#c2410c" if imp_5pd >= 2.0 else "#dc2626")) if is_v505 else (("#15803d" if imp_a >= 5.0 else ("#c2410c" if imp_a >= 2.0 else "#dc2626")) if is_v504 else "#4b5563")),
            ("tr", f"Tải cực đại T_R ({'v505' if is_v505 else ('v504' if is_v504 else 'PD')} · 6 trục)", f"{max_pct:.1f}% (K{max_ax}) · {'ĐẠT' if res['all_axes_within_tr'] else 'VƯỢT T_R'}", _bar_color_for_pct(max_pct)),
        ):
            kpi_title_vars[k].set(ttl)
            kpi_vars[k].set(val)
            kpi_val_labels[k].configure(fg=fg_col)
        state["last_pcts"] = [float(p) for p in pcts]
        for j in range(6):
            tj, pj, trj = float(tau_axes[j]), float(pcts[j]), float(rated_tr[j])
            axis_val_labels[j].configure(text=f"{(f'{tj:.2f}' if trj < 5.0 else f'{tj:.1f}')} N·m ({pj:.1f}%)", fg=_bar_color_for_pct(pj))
            _redraw_axis_bar(j, pj)
        _render_dry_run_axes(axes_4, res, bool(state.get("leg_vis", True)))
        canvas.draw_idle()
    _is_cancelled = lambda: bool(state.get("cancelled") or state.get("closing"))
    _set_dr_status = lambda msg, bg="#f8fafc", fg="#334155": (status_var.set(msg), lbl_status.configure(bg=bg, fg=fg))
    def _execute_dry_run_compute(mode_src: str, custom_txt: str, sel_disp: str, fn: str, cfg: dict):
        if _is_cancelled(): raise _DryRunCancelled("Đã hủy chạy thử ảo (STOP KHẨN).")
        pts, src_lbl = _load_trajectory_points(mode_src, custom_txt, sel_disp, fn)
        if _is_cancelled(): raise _DryRunCancelled("Đã hủy chạy thử ảo (STOP KHẨN).")
        try: res = run_dry_run_lqr_pa7(pts, source_label=src_lbl, cancel_cb=_is_cancelled, **cfg)
        except TypeError: res = run_dry_run_lqr_pa7(pts, source_label=src_lbl, **cfg)
        return res, src_lbl
    def _apply_dry_run_success(res: dict, src_lbl: str):
        win.last_result = res
        _render_result(res)
        _, _, _, _, r_act, is_v505, _, cfg_tag = _unpack_summary_5(res)
        tail = f"v505 RMSE={r_act['rmse_tcp_mm']:.3f} mm · AT={r_act['at_path_accuracy_mm']:.3f} mm · δ_Z {_fmt_signed_pct(res.get('dz_sag_reduction_pct', 0.0), 0)}" if is_v505 else f"{cfg_tag} RMSE={r_act['rmse_tcp_mm']:.3f} mm · AT={r_act['at_path_accuracy_mm']:.3f} mm · CO={r_act['co_corner_overshoot_mm']:.3f} mm · δ_Z={r_act['delta_z_sag_rms_mm']:.3f} mm"
        _set_dr_status(f"Xong ({res['elapsed_s']:.2f}s · {res['n_steps']} bước) | {src_lbl} | {tail}", "#f1f5f9", "#15803d")
    _cancel_dry_run = lambda: (state.__setitem__("cancelled", True), _set_dr_status("Đã hủy chạy thử ảo (STOP KHẨN).", "#fef3c7", "#c2410c") if (_win_alive() and state.get("running")) else None)
    _apply_dry_run_error = lambda exc: _set_dr_status(str(exc) if isinstance(exc, _DryRunCancelled) else f"Lỗi chạy thử ảo: {exc}", "#fef3c7", "#c2410c" if isinstance(exc, _DryRunCancelled) else "#dc2626") if _win_alive() else None
    _finish_running_ui = lambda: (state.__setitem__("running", False), btn_run.configure(state="normal") if _win_alive() else None)
    _runner = _DiagAsyncWorkerRunner(win, state, _win_alive, _is_cancelled, lambda p: _apply_dry_run_success(*p), _apply_dry_run_error, _finish_running_ui, lambda: _set_dr_status("Đã hủy chạy thử ảo (STOP KHẨN).", "#fef3c7", "#c2410c"), name="DryRunLqrWorker")
    def run_dry_run_now(*, reraise: bool = False, async_mode: bool = False):
        if state["running"] or state["closing"]: return win.last_result
        state["running"], state["cancelled"] = True, False
        try:
            btn_run.configure(state="disabled")
            _set_dr_status("Đang chạy mô phỏng 1 kHz..." if async_mode else "Đang chạy thử ảo đóng vòng 1 kHz (5 cấu hình + ISO 9283)...")
            win.update_idletasks()
            sel_disp = sample_var.get().strip()
            snap_in = (source_mode_var.get(), custom_text_var.get().strip(), sel_disp, state["display_to_file"].get(sel_disp, sel_disp), _resolve_active_cfg())
        except Exception as exc:
            _apply_dry_run_error(exc)
            _finish_running_ui()
            if reraise: raise
            return None
        out = _runner.run(lambda: _execute_dry_run_compute(*snap_in), async_mode=async_mode, reraise=reraise)
        return out[0] if (not async_mode and isinstance(out, tuple)) else out
    def export_report(out_dir=None):
        if win.last_result is None: return _set_dr_status("Chưa có dữ liệu chạy thử ảo — hãy nhấn 'Chạy Thử Ảo 1 kHz' trước.") and None
        if not (target_dir := out_dir or filedialog.askdirectory(parent=win, initialdir=default_export_dir if (default_export_dir and os.path.isdir(default_export_dir)) else os.getcwd(), title="Chọn thư mục xuất báo cáo Dry-Run PNG/CSV")): return None
        try: png_p, csv_p = export_dry_run_report(fig, win.last_result, target_dir)
        except (OSError, PermissionError, ValueError) as exc: return _set_dr_status(f"Lỗi xuất báo cáo PNG/CSV: {exc}", "#fef3c7", "#dc2626") and None
        _set_dr_status(f"Đã xuất PNG & CSV: {os.path.basename(png_p)} | {os.path.basename(csv_p)}", "#f1f5f9", "#15803d")
        return png_p, csv_p
    def _reset_dry_run_view():
        _deactivate_toolbar_mode(dr_toolbar)
        if win.last_result is not None: return _render_result(win.last_result)
        with suppress(Exception): dr_toolbar.home()
        canvas.draw_idle()
    _run_async = lambda: run_dry_run_now(reraise=False, async_mode=True)
    btn_refresh.configure(command=_refresh_samples)
    btn_run.configure(command=_run_async)
    btn_export.configure(command=lambda: export_report(None))
    ent_text.bind("<FocusIn>", lambda _e: source_mode_var.set("text"))
    cmb_sample.bind("<FocusIn>", lambda _e: source_mode_var.set("sample"))
    _bind_diag_leg_reset_hotkeys(win, axes_4, canvas, state, _reset_dry_run_view)
    _bind_guarded_hotkeys(win, (("<F5>", _run_async), ("<Control-Return>", _run_async), ("<Control-s>", export_report), ("<Control-S>", export_report)), guard=False)
    _refresh_samples()
    win.bind("<Destroy>", lambda _e: _cancel_dry_run_timers() if getattr(_e, "widget", None) is win else None, add="+")
    _bind_diag_lifecycle(win, fig, canvas, [], on_close_cb=_cancel_dry_run_timers, toolbar=dr_toolbar)
    return _set_win_attrs(win, last_result=None, _dry_run_state=state, _dry_run_thread=None, _cancel_dry_run_cb=_cancel_dry_run, run_dry_run_now=run_dry_run_now, render_result=_render_result, export_report=export_report, reset_view=_reset_dry_run_view, fig=fig, axes=axes_4, canvas=canvas, source_mode_var=source_mode_var, sample_var=sample_var, custom_text_var=custom_text_var, preset_var=preset_var, status_var=status_var, lbl_status=lbl_status, btn_run=btn_run, kpi_vars=kpi_vars, kpi_title_vars=kpi_title_vars)
