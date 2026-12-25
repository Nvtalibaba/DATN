# v514
"""Offline and online views of robot kinematics and telemetry (Facade + Shared Primitives).
Routes 3D, charts, diagnostic, plot_data, and DH exports lazily via PEP 562 __getattr__.
"""
import math
class suppress:
    __slots__ = ("_excs",)
    def __init__(self, *excs): self._excs = excs
    def __enter__(self): pass
    def __exit__(self, exctype, _inst, _tb): return exctype is not None and issubclass(exctype, self._excs)
class _LazyMod:
    __slots__ = ("_mod_name", "_attr_name", "_bind_name", "_ns", "_mod")
    def __init__(self, mod_name, attr_name, bind_name, ns=None):
        self._mod_name, self._attr_name, self._bind_name, self._ns, self._mod = mod_name, attr_name, bind_name, ns, None
    def __getattr__(self, item):
        if (mod := self._mod) is None:
            import importlib
            mod = importlib.import_module(self._mod_name)
            if self._attr_name: mod = getattr(mod, self._attr_name)
            self._mod = (self._ns if self._ns is not None else globals())[self._bind_name] = mod
        return getattr(mod, item)
_LazyTk = lambda ns=None: _LazyMod("tkinter", None, "tk", ns)
_LazyTtk = lambda ns=None: _LazyMod("tkinter.ttk", None, "ttk", ns)
_LazyNumpy = lambda ns=None: _LazyMod("numpy", None, "np", ns)
tk, ttk, np = _LazyTk(globals()), _LazyTtk(globals()), _LazyNumpy(globals())
class _LazyMplAttr:
    __slots__ = ("_mod_name", "_attr_name", "_target")
    def __init__(self, mod_name, attr_name):
        self._mod_name, self._attr_name, self._target = mod_name, attr_name, None
    def _resolve(self):
        if self._target is None:
            _ensure_mpl_vn_fonts()
            import importlib
            self._target = getattr(importlib.import_module(self._mod_name), self._attr_name)
        return self._target
    def __call__(self, *args, **kwargs): return self._resolve()(*args, **kwargs)
    def __getattr__(self, item): return getattr(self._resolve(), item)
Figure = _LazyMplAttr("matplotlib.figure", "Figure")
FigureCanvasTkAgg = _LazyMplAttr("matplotlib.backends.backend_tkagg", "FigureCanvasTkAgg")
NavigationToolbar2Tk = _LazyMplAttr("matplotlib.backends.backend_tkagg", "NavigationToolbar2Tk")
_DH_EXPORTS = frozenset(("fk_all", "fk_all_joints_batch", "fk_batch", "fk_tcp_batch"))
_PLOT_DATA_EXPORTS = frozenset(("_close_mpl_figure", "_teardown_mpl_tk_widgets", "format_motion_mode_badge", "DoThiKhop", "DoThiDescartes", "quantities", "planned_kinematics", "plot_samples", "decimate_peaks", "smooth_quantized_derivatives", "_is_quantized_staircase", "decimate_min_max_pixels", "compute_trajectory_curvature", "compute_tcp_speed_profile", "lttb_downsampling", "align_series_to_time", "_sanitize_monotonic_time", "_safe_time_gradient", "get_cached_workspace_wireframe", "_SPEED_HEATMAP_LUT_256", "_get_speed_heatmap_lut", "map_speeds_to_rgba_lut", "LqrVibTelemetryRing", "compute_tracking_rms_deg", "DRAG_LOD_POINT_THRESHOLD", "DRAG_LOD_MAX_SEGMENTS", "DRAG_LOD_RESTORE_MS", "decimate_drag_lod_points", "_configure_2d_axis_plain_no_offset", "_autoscale_2d_y_with_floor", "MIN_Y_SPAN_ANGLE_DEG", "MIN_Y_SPAN_XYZ_MM", "MIN_Y_SPAN_VELOCITY", "MIN_Y_SPAN_ACCEL", "resolve_step_scales", "steps_to_degrees_batch"))
_VIEWS_3D_EXPORTS = frozenset(("FastCursorScrubber", "_L_ROT_MM_PER_RAD", "_rpy_deg_to_quat_batch", "_quat_to_R_batch", "_quat_batch_to_rpy_deg", "_se3_arc_length", "_slerp_quats", "_normalize_trajectory_poses_for_3d", "_normalize_trajectory_points_for_3d", "show_simulation", "show_3d_robot"))
_VIEWS_CHARTS_EXPORTS = frozenset(("_bind_plot_tooltip", "_extract_times", "_attach_matlab_data_cursor", "_attach_2d_subplot_ux", "show_joint_graph", "show_cartesian_graph", "transfer_decimated_telemetry_to_joint", "transfer_decimated_telemetry_to_cartesian", "_app_open_single_chart_window", "_app_open_charts_window", "_app_render_charts_window"))
_VIEWS_DIAG_EXPORTS = frozenset(("_DIAG_AXIS_COLORS", "_LEG_KW", "_style_matlab_light_ax", "_DiagCursorAdapter", "_attach_diag_ux", "_bind_diag_lifecycle", "_pick_first_arr", "_autoscale_y_safe", "show_lqr_comparison_window", "show_lqr_live_window", "show_vibration_fft_window", "show_benchmark_comparison_window", "_dry_run_select_active_window", "_DRY_RUN_BASE_CACHE", "_dry_run_apply_physical_grav_sag", "run_dry_run_lqr_pa7", "export_dry_run_report", "_ensure_dry_run_ttk_styles", "show_dry_run_window"))
_LAZY_EXPORT_GROUPS = ((_VIEWS_3D_EXPORTS, ".views_3d"), (_VIEWS_CHARTS_EXPORTS, ".views_charts"), (_VIEWS_DIAG_EXPORTS, ".views_diag"), (_PLOT_DATA_EXPORTS, ".plot_data"), (_DH_EXPORTS, ".dh_thuan"))
def __getattr__(name):
    for exports, rel_mod in _LAZY_EXPORT_GROUPS:
        if name in exports:
            import importlib
            return globals().setdefault(name, getattr(importlib.import_module(rel_mod, __package__), name))
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
def _ensure_mpl_vn_fonts():
    from .plot_data import _ensure_mpl_vn_fonts as _fn
    globals()["_ensure_mpl_vn_fonts"] = _fn
    return _fn()
_UI_MOD = _HMI_NAV_TOOLBAR_CLS = None
def _ensure_views_ui_theme(win):
    global _UI_MOD
    if _UI_MOD is None:
        from . import hmi_lqr_vib_panels as _m
        _UI_MOD = _m
    return _UI_MOD, bool(_UI_MOD.ensure_ui_theme(win))
def _pack_w(w, **kw):
    w.pack(**kw)
    return w
def _pack_seg(parent, options, var, command=None, *, compact=True, uniform=None, pack_kw=None):
    res = _ensure_views_ui_theme(parent)[0].make_seg_group(parent, options, var, command=command, compact=compact, **({} if uniform is None else {"uniform": uniform}))
    (res[0] if isinstance(res, tuple) else res).pack(**(pack_kw or {"side": "left", "padx": 2}))
    return res
_TB_CH_STYLES = {"Label": dict(font=("Segoe UI", 10), bg="#ffffff", fg="#334155"), "Frame": dict(bg="#cbd5e1", relief="flat", width=1), "Button": dict(font=("Segoe UI", 10), bg="#ffffff", fg="#0f172a", activebackground="#e2e8f0", activeforeground="#0f172a")}
def _HmiNavToolbar(canvas, window=None, *, pack_toolbar=True):
    global _HMI_NAV_TOOLBAR_CLS
    if _HMI_NAV_TOOLBAR_CLS is None:
        _Base = NavigationToolbar2Tk._resolve()
        class _HmiNavToolbarImpl(_Base):
            def __init__(self, cnv, win=None, *, pack_toolbar=True):
                super().__init__(cnv, win, pack_toolbar=pack_toolbar)
                dpi_hi = False
                with suppress(Exception): dpi_hi = (float(self.winfo_fpixels("1i")) / 96.0) >= 1.15
                self.configure(bg="#ffffff", borderwidth=0, height=(40 if dpi_hi else 34))
                with suppress(Exception): self._label_font.configure(family="Segoe UI", size=10)
                for ch in self.winfo_children():
                    if (kw := _TB_CH_STYLES.get(ch.winfo_class())) is not None: ch.configure(**kw)
            def _Button(self, text, image_file, toggle, command):
                b = tk.Button(master=self, text=text, command=command, relief="flat", overrelief="flat", borderwidth=0, highlightthickness=0, takefocus=0, cursor="hand2", **_TB_CH_STYLES["Button"])
                b._image_file = image_file
                if image_file is not None: _Base._set_image_for_button(self, b)
                b.pack(side="left", padx=2, pady=1)
                return b
            def _update_buttons_checked(self):
                m_name = str(getattr(getattr(self, "mode", None), "name", "") or "").upper()
                for text, key in (("Zoom", "ZOOM"), ("Pan", "PAN")):
                    if text in self._buttons: self._buttons[text].configure(bg=("#e2e8f0" if m_name == key else "#ffffff"), relief=("flat"))
        _HMI_NAV_TOOLBAR_CLS = _HmiNavToolbarImpl
    return _HMI_NAV_TOOLBAR_CLS(canvas, window, pack_toolbar=pack_toolbar)
def _deactivate_toolbar_mode(tb):
    """PY21-E10: Deactivate active Matplotlib toolbar Zoom/Pan mode & restore flat button state."""
    if tb is None: return
    m = getattr(tb, "mode", None)
    m_name = str(getattr(m, "name", "") or m or "").upper()
    with suppress(Exception):
        if "ZOOM" in m_name and callable(getattr(tb, "zoom", None)): tb.zoom()
        elif "PAN" in m_name and callable(getattr(tb, "pan", None)): tb.pan()
        elif m_name and m_name != "NONE":
            if hasattr(tb, "mode") and hasattr(type(m), "NONE"): tb.mode = type(m).NONE
            if callable(getattr(tb, "_update_buttons_checked", None)): tb._update_buttons_checked()
_TEXT_INPUT_WIDGET_CLASSES = frozenset(("Entry", "TEntry", "Combobox", "TCombobox", "Spinbox", "TSpinbox", "Text"))
def _is_text_input_focused(win, ev=None):
    for w in (getattr(ev, "widget", None), None):
        if w is None:
            with suppress(Exception): w = win.focus_get()
        if w is not None:
            with suppress(Exception):
                if str(w.winfo_class()) in _TEXT_INPUT_WIDGET_CLASSES: return True
    return False
def _bind_guarded_hotkeys(win, bindings, *, guard=True, add="+"):
    with suppress(Exception):
        for seq, fn in bindings: win.bind(seq, (lambda e, _fn=fn: None if _is_text_input_focused(win, e) else _fn()) if guard else (lambda _e, _fn=fn: _fn()), add=add)
def _save_and_hide_artists(groups):
    saved = [(a, bool(getattr(a, "get_visible", lambda: dv)())) for arts, dv in groups for a in arts if hasattr(a, "set_visible")]
    for a, _ in saved: a.set_visible(False)
    return saved
def _restore_artists(saved):
    for a, vis in saved: a.set_visible(vis)
class FastBlitAxisCache:
    def __init__(self, ax, canvas, dynamic_artists=None):
        if hasattr(ax, "copy_from_bbox") and not hasattr(canvas, "copy_from_bbox"): ax, canvas = canvas, ax
        self.ax, self.canvas, self.dynamic_artists = ax, canvas, list(dynamic_artists or [])
        self.bg_cache = self.last_view_sig = self._drag_bg_cache = self._drag_bg_bbox_sig = None
        self._col_proj_cache, self.drag_fast_mode, self.is_dirty, self._cids = {}, False, True, []
        self._has_3d_zlim, self._supports_blit = hasattr(ax, "get_zlim"), (hasattr(canvas, "copy_from_bbox") and hasattr(canvas, "restore_region"))
        with suppress(Exception):
            if (cv := self.canvas if self.canvas is not None else self.ax.figure.canvas) is not None:
                self._cids.extend(cv.mpl_connect(e, self.mark_dirty) for e in ("button_press_event", "button_release_event", "scroll_event", "resize_event"))
    def _get_view_sig(self):
        ax = self.ax
        with suppress(Exception):
            bbox, leg = ax.bbox, ax.get_legend()
            return (ax.get_xlim(), ax.get_ylim(), ax.get_zlim() if self._has_3d_zlim else (0, 0), getattr(ax, "elev", 0.0), getattr(ax, "azim", 0.0), bbox.width, bbox.height, bool(leg.get_visible()) if leg is not None else False)
        return None
    def close(self):
        cv = self.canvas if self.canvas is not None else getattr(getattr(self.ax, "figure", None), "canvas", None)
        if self._cids and cv is not None:
            for cid in list(self._cids):
                with suppress(Exception): cv.mpl_disconnect(cid)
            self._cids.clear()
        self.bg_cache = self._drag_bg_cache = None
        self.dynamic_artists.clear()
    disconnect = close
    def set_drag_fast_mode(self, enabled=True):
        if self.drag_fast_mode != (en := bool(enabled)):
            self.drag_fast_mode = en
            if not en:
                self._drag_bg_cache = None
                self.mark_dirty()
    def mark_dirty(self, *_args):
        self.is_dirty, self.bg_cache = True, None
        self._col_proj_cache.clear()
    def _draw_arts(self, arts, *, proj_sig=None, force_proj=False):
        for a in arts:
            if getattr(a, "get_visible", lambda: True)():
                if self._has_3d_zlim and hasattr(a, "do_3d_projection"):
                    if force_proj or (p_key := (proj_sig, getattr(a, "_proj_ver", None)))[1] is None or self._col_proj_cache.get(id(a)) != p_key:
                        a.do_3d_projection()
                        if not force_proj and p_key[1] is not None: self._col_proj_cache[id(a)] = p_key
                self.ax.draw_artist(a)
    def render_frame(self, artists=None):
        arts = artists if artists is not None else self.dynamic_artists
        if self.drag_fast_mode and self._has_3d_zlim and self._supports_blit:
            try:
                bbox = self.ax.bbox
                b_sig = (round(float(bbox.width), 1), round(float(bbox.height), 1))
                if self._drag_bg_cache is None or self._drag_bg_bbox_sig != b_sig:
                    old_ax3d, leg = getattr(self.ax, "_axis3don", True), self.ax.get_legend()
                    old_lv, saved = (bool(leg.get_visible()) if leg is not None else False), _save_and_hide_artists(((arts, True),))
                    try:
                        self.ax._axis3don = False
                        if leg is not None: leg.set_visible(False)
                        self.canvas.draw()
                        self._drag_bg_cache, self._drag_bg_bbox_sig = self.canvas.copy_from_bbox(bbox), b_sig
                    finally:
                        self.ax._axis3don = old_ax3d
                        if leg is not None: leg.set_visible(old_lv)
                        _restore_artists(saved)
                self.canvas.restore_region(self._drag_bg_cache)
                if hasattr(self.ax, "get_proj"): self.ax.M = self.ax.get_proj()
                self._draw_arts(arts, force_proj=True)
                self.canvas.blit(bbox)
                self.is_dirty = True
                return True
            except Exception: self._drag_bg_cache = None
        if (sig := self._get_view_sig()) != self.last_view_sig: self.last_view_sig, self.is_dirty = sig, True
        if not self._supports_blit:
            self.canvas.draw_idle()
            return False
        try:
            extras = (*(getattr(self.ax, "_pinned_cursor_artists", ()) or ()), *(getattr(self.ax, "_hover_cursor_artists", ()) or ()))
            if self.is_dirty or self.bg_cache is None:
                saved = _save_and_hide_artists(((arts, True), (extras, False)))
                try:
                    self.canvas.draw()
                    self.bg_cache, self.is_dirty = self.canvas.copy_from_bbox(self.ax.bbox), False
                finally: _restore_artists(saved)
            self.canvas.restore_region(self.bg_cache)
            if self._has_3d_zlim and hasattr(self.ax, "get_proj") and getattr(self.ax, "M", None) is None: self.ax.M = self.ax.get_proj()
            self._draw_arts(arts, proj_sig=sig)
            for extra in extras:
                if getattr(extra, "get_visible", lambda: False)(): self.ax.draw_artist(extra)
            self.canvas.blit(self.ax.bbox)
            return True
        except Exception:
            self.is_dirty = True
            self.canvas.draw_idle()
            return False
def attach_unified_view_controls(win, fig, axes_or_ax, canvas, *, is_3d=False, reset_cb=None, parent_frame=None, cids_out=None, legend_cb=None, on_view_changed_cb=None):
    axes_list = list(axes_or_ax.values()) if isinstance(axes_or_ax, dict) else (list(axes_or_ax) if isinstance(axes_or_ax, (list, tuple)) else [axes_or_ax])
    if not is_3d:
        from .plot_data import _configure_2d_axis_plain_no_offset
        for ax_item in axes_list:
            if ax_item is not None: _configure_2d_axis_plain_no_offset(ax_item)
    def _mark_view_changed():
        if callable(on_view_changed_cb):
            with suppress(Exception): on_view_changed_cb()
        if is_3d and (fc := getattr(win, "fast_cache", None)) is not None and hasattr(fc, "mark_dirty"):
            with suppress(Exception): fc.mark_dirty()
        elif not is_3d and (dothi_obj := getattr(win, "dothi", None)) is not None:
            dothi_obj._user_view_locked = True
            if hasattr(dothi_obj, "_chrome_dirty"): dothi_obj._chrome_dirty = True
            for _fc in getattr(dothi_obj, "fast_caches", ()):
                if hasattr(_fc, "mark_dirty"): _fc.mark_dirty()
        if canvas is not None: canvas.draw_idle()
    ui, _ = _ensure_views_ui_theme(win)
    ctrl_bar = parent_frame if parent_frame is not None else ttk.Frame(win, padding=(14, 6, 14, 4))
    if parent_frame is None: ctrl_bar.pack(fill="x", padx=14, pady=(6, 4))
    legend_var = tk.BooleanVar(master=win, value=True)
    def set_legend_visible(visible=True):
        vis = bool(visible)
        with suppress(Exception): legend_var.set(vis)
        if callable(legend_cb):
            with suppress(Exception): legend_cb(vis)
        elif (dothi_obj := getattr(win, "dothi", None)) is not None and hasattr(dothi_obj, "set_legend_visible"):
            with suppress(Exception): dothi_obj.set_legend_visible(vis)
        for ax in dict.fromkeys(axes_list):
            if ax is None: continue
            leg = ax.get_legend()
            if leg is None and vis and any(ln.get_visible() and not str(ln.get_label()).startswith("_") for ln in ax.get_lines()):
                with suppress(Exception): leg = ax.legend(fontsize=9)
            if leg is not None: leg.set_visible(vis)
        if (fc := getattr(win, "fast_cache", None)) is not None and hasattr(fc, "mark_dirty"):
            with suppress(Exception):
                fc.mark_dirty()
                if fc.render_frame(): return vis
        if canvas is not None: canvas.draw_idle()
        return vis
    def get_legend_visible():
        with suppress(Exception): return bool(legend_var.get())
        return True
    toggle_legend, _iter_active = (lambda: set_legend_visible(not get_legend_visible())), (lambda: (ax for ax in axes_list if ax is not None and (is_3d or ax.get_visible())))
    def zoom_view(sx=0.85, sy=0.85, sz=0.85):
        for ax in _iter_active():
            for sc_v, getter, setter, lo_h, hi_h, keep_s in (((sx, ax.get_xlim3d, ax.set_xlim3d, 5.0, 3000.0, False), (sy, ax.get_ylim3d, ax.set_ylim3d, 5.0, 3000.0, False), (sz, ax.get_zlim3d, ax.set_zlim3d, 5.0, 3000.0, False)) if is_3d else ((sx, ax.get_xlim, ax.set_xlim, 5e-7, 5e5, False), (sy, ax.get_ylim, ax.set_ylim, 5e-7, 5e6, True))):
                if sc_v != 1.0:
                    lo, hi = getter()
                    mid, half = 0.5 * (lo + hi), max(lo_h, min(hi_h, 0.5 * abs(hi - lo) * float(sc_v)))
                    dh = -half if (keep_s and hi < lo) else half
                    setter(mid - dh, mid + dh)
        _mark_view_changed()
    def pan_view(dx_frac=0.0, dy_frac=0.0, dz_frac=0.0):
        for ax in _iter_active():
            for frac, getter, setter in (((dx_frac, ax.get_xlim3d, ax.set_xlim3d), (dy_frac, ax.get_ylim3d, ax.set_ylim3d), (dz_frac, ax.get_zlim3d, ax.set_zlim3d)) if is_3d else ((dx_frac, ax.get_xlim, ax.set_xlim), (dy_frac, ax.get_ylim, ax.set_ylim))):
                if frac:
                    lo, hi = getter()
                    setter(lo + (sh := (hi - lo) * float(frac)), hi + sh)
        _mark_view_changed()
    def rotate_view(delev=0.0, dazim=0.0):
        if is_3d:
            for ax in _iter_active():
                if hasattr(ax, "view_init"): ax.view_init(elev=max(-90.0, min(90.0, float(getattr(ax, "elev", 25.0)) + float(delev))), azim=((float(getattr(ax, "azim", -60.0)) + float(dazim) + 180.0) % 360.0) - 180.0)
            _mark_view_changed()
    def flip_view():
        for ax in _iter_active():
            if is_3d and hasattr(ax, "view_init"): ax.view_init(elev=-float(getattr(ax, "elev", 25.0)), azim=((float(getattr(ax, "azim", -60.0)) + 360.0) % 360.0) - 180.0)
            elif not is_3d: ax.set_ylim(*ax.get_ylim()[::-1])
        _mark_view_changed()
    inv_z = 1.0 / 0.85
    zoom_in, zoom_out, zoom_x_in, zoom_x_out, zoom_y_in, zoom_y_out = (lambda: zoom_view(0.85, 0.85, 0.85)), (lambda: zoom_view(inv_z, inv_z, inv_z)), (lambda: zoom_view(0.85, 1.0, 1.0)), (lambda: zoom_view(inv_z, 1.0, 1.0)), (lambda: zoom_view(1.0, 0.85, 1.0)), (lambda: zoom_view(1.0, inv_z, 1.0))
    pan_left, pan_right, pan_up, pan_down = (lambda: pan_view(dx_frac=-0.12)), (lambda: pan_view(dx_frac=0.12)), (lambda: pan_view(dz_frac=0.12 if is_3d else 0.0, dy_frac=0.0 if is_3d else 0.12)), (lambda: pan_view(dz_frac=-0.12 if is_3d else 0.0, dy_frac=0.0 if is_3d else -0.12))
    do_reset = lambda: (reset_cb() if callable(reset_cb) else (canvas.draw_idle() if canvas is not None else None))
    btn_leg = _pack_w(ui.make_toggle_btn(ctrl_bar, "Chú thích", legend_var, command=lambda: set_legend_visible(legend_var.get()), compact=True), side="left", fill="y", padx=(0, 4))
    _sep = lambda: tk.Frame(ctrl_bar, bg="#cbd5e1", width=1, bd=0).pack(side="left", fill="y", padx=6, pady=2)
    _sep()
    for txt, cb, wd, px in (("Zoom +", zoom_in, 7, (0, 3)), ("Zoom -", zoom_out, 7, (0, 6)), ("X+", zoom_x_in, 4, (0, 2)), ("X-", zoom_x_out, 4, (0, 4)), ("Y+", zoom_y_in, 4, (0, 2)), ("Y-", zoom_y_out, 4, (0, 0))):
        ui.make_btn(ctrl_bar, txt, cb, role="neutral", compact=True, width=wd).pack(side="left", fill="y", padx=px)
    _sep()
    for txt, cb, px in (("←", pan_left, (0, 2)), ("→", pan_right, (0, 2)), ("↑", pan_up, (0, 2)), ("↓", pan_down, (0, 0))):
        ui.make_btn(ctrl_bar, txt, cb, role="neutral", compact=True, width=3).pack(side="left", fill="y", padx=px)
    if is_3d:
        _sep()
        for txt, cb, px in (("Xoay ↻", lambda: rotate_view(0.0, 20.0), (0, 3)), ("Lật hướng", flip_view, (0, 0))):
            ui.make_btn(ctrl_bar, txt, cb, role="neutral", compact=True).pack(side="left", fill="y", padx=px)
    if callable(reset_cb): ui.make_btn(ctrl_bar, "Reset View", do_reset, role="neutral", compact=True).pack(side="right", fill="y", padx=(6, 0))
    if cids_out is not None and canvas is not None:
        with suppress(Exception):
            cids_out.append(canvas.mpl_connect("scroll_event", lambda ev: (lambda k, sc: zoom_view(1.0 if "shift" in k else sc, 1.0 if ("control" in k or "ctrl" in k) else sc, sc))(str(getattr(ev, "key", "") or "").lower(), 0.86 if (float(rs) if (rs := getattr(ev, "step", None)) not in (None, 0) else (1.0 if getattr(ev, "button", "") == "up" else -1.0)) > 0.0 else (1.0 / 0.86))))
    _bind_guarded_hotkeys(win, (("<l>", toggle_legend), ("<L>", toggle_legend), ("<r>", do_reset), ("<R>", do_reset), ("<Home>", do_reset), ("<f>", flip_view), ("<F>", flip_view), ("<plus>", zoom_in), ("<equal>", zoom_in), ("<minus>", zoom_out), ("<Left>", pan_left), ("<Right>", pan_right), ("<Up>", pan_up), ("<Down>", pan_down)))
    _set_win_attrs(win, legend_var=legend_var, set_legend_visible=set_legend_visible, get_legend_visible=get_legend_visible, toggle_legend=toggle_legend, zoom_in=zoom_in, zoom_out=zoom_out, zoom_x_in=zoom_x_in, zoom_x_out=zoom_x_out, zoom_y_in=zoom_y_in, zoom_y_out=zoom_y_out, pan_view=pan_view, pan_left=pan_left, pan_right=pan_right, pan_up=pan_up, pan_down=pan_down, rotate_view=rotate_view, flip_view=flip_view, _unified_plot_ctrl_bar=ctrl_bar, btn_toggle_legend=btn_leg)
    return ctrl_bar
def _compute_dpi_safe_geometry(root, base_w=1180, base_h=780, off_x=32, off_y=28):
    dpi_scale, sw, sh = 1.0, 1366, 768
    with suppress(Exception):
        if math.isfinite(dv := float(root.winfo_fpixels("1i"))) and dv > 0.0: dpi_scale = max(1.0, min(1.5, dv / 96.0))
    with suppress(Exception): sw, sh = max(800, int(root.winfo_screenwidth())), max(600, int(root.winfo_screenheight()))
    w, h = min(sw - 36, int(round(base_w * dpi_scale))), min(sh - 64, int(round(base_h * dpi_scale)))
    return f"{w}x{h}+{min(off_x, max(4, sw - w - 16))}+{min(off_y, max(4, sh - h - 40))}"
def _is_shift_event(event):
    if "shift" in str(getattr(event, "key", "") or "").lower(): return True
    with suppress(Exception): return bool(int(getattr(getattr(event, "guiEvent", None), "state", 0) or 0) & 0x0001)
    return False
def _tk_alive(win, closing: bool = False) -> bool:
    if not closing:
        with suppress(Exception): return bool(win is not None and win.winfo_exists())
    return False
def _cancel_after_keys(win, state: dict, *keys) -> None:
    for k in keys:
        aid, state[k] = state.get(k), None
        if aid is not None:
            with suppress(Exception): win.after_cancel(aid)
def _set_win_attrs(win, **attrs):
    for k, v in attrs.items(): setattr(win, k, v)
    return win
def _make_toplevel_shell(root, title, w, h, ox, oy, *, bg="#f8fafc", ensure_fonts=True):
    if ensure_fonts: _ensure_mpl_vn_fonts()
    win = tk.Toplevel(root)
    win.title(title)
    win.configure(bg=bg)
    ui, _ = _ensure_views_ui_theme(win)
    win.geometry(_compute_dpi_safe_geometry(root, w, h, ox, oy))
    return win, ui
def _embed_mpl_canvas_toolbar(parent, fig, *, tb_side="top", tb_px=0, tb_py=0, cv_px=0, cv_py=0, draw_now=False):
    canvas = FigureCanvasTkAgg(fig, master=parent)
    if draw_now: canvas.draw()
    tb = _HmiNavToolbar(canvas, parent, pack_toolbar=False)
    tb.update()
    tb.pack(side=tb_side, fill="x", padx=tb_px, pady=tb_py)
    canvas.get_tk_widget().pack(side="top", fill="both", expand=True, padx=cv_px, pady=cv_py)
    return canvas, tb
def _attach_poll_close(win, st: dict, aid_key: str, poll_ms: int, tick_fn, close_cb, *, run_first: bool = False):
    orig_destroy = win.destroy
    def _on_close():
        if st.get("closing"): return
        st["closing"] = True
        _cancel_after_keys(win, st, aid_key)
        for fn in (close_cb, lambda: orig_destroy() if _tk_alive(win) else None):
            if callable(fn):
                with suppress(Exception): fn()
    win.protocol("WM_DELETE_WINDOW", _on_close)
    win.destroy = _on_close
    if not callable(tick_fn): return None, _on_close
    def _poll():
        if st.get("closing") or not _tk_alive(win): return
        with suppress(Exception): tick_fn()
        if not st.get("closing") and _tk_alive(win):
            with suppress(Exception): st[aid_key] = win.after(poll_ms, _poll)
    if run_first: _poll()
    else:
        with suppress(Exception): st[aid_key] = win.after(poll_ms, _poll)
    return _poll, _on_close
def decimate_minmax_envelope_batch(times, values, target_points=2000, *, max_points=None):
    from .plot_data import decimate_minmax_envelope_batch as _fn
    globals()["decimate_minmax_envelope_batch"] = _fn
    return _fn(times, values, target_points, max_points=max_points)
def _export_with_dialog(parent, path, title, ext, default_name, filetypes, writer_fn, err_title, ok_fmt, status_cb=None):
    out_path = path
    if not out_path:
        from tkinter import filedialog
        out_path = filedialog.asksaveasfilename(parent=parent, title=title, defaultextension=ext, initialfile=default_name, filetypes=filetypes)
    if not out_path: return None
    try: meta = writer_fn(str(out_path))
    except OSError as exc:
        if not path:
            from tkinter import messagebox
            with suppress(Exception): messagebox.showerror(err_title, f"{err_title}:\n{exc}", parent=parent)
        if callable(status_cb): status_cb(f"{err_title}: {exc}")
        return None
    if callable(status_cb): status_cb(ok_fmt.format(path=out_path, meta=meta))
    return str(out_path)
def _export_figure_png(parent, fig, path=None, *, dpi: int = 300, default_name: str = "bieu_do_300dpi.png", status_cb=None):
    dpi_i = max(72, int(dpi))
    return _export_with_dialog(parent, path, f"Xuất ảnh báo cáo PNG ({dpi_i} DPI)", ".png", default_name, (("PNG Image (300 DPI)", "*.png"), ("All files", "*.*")), lambda p: fig.savefig(p, dpi=dpi_i, format="png", facecolor=fig.get_facecolor()), "Lỗi lưu PNG", f"Đã xuất PNG {dpi_i} DPI: {{path}}", status_cb)
def _export_table_csv(parent, headers, rows_iter, path=None, *, default_name: str = "du_lieu_robot.csv", status_cb=None):
    def _write(p: str) -> int:
        import csv
        with open(p, "w", newline="", encoding="utf-8") as fh:
            w, rows = csv.writer(fh), list(rows_iter)
            w.writerow(list(headers))
            w.writerows(rows)
            return len(rows)
    return _export_with_dialog(parent, path, "Xuất dữ liệu CSV", ".csv", default_name, (("CSV UTF-8", "*.csv"), ("All files", "*.*")), _write, "Lỗi lưu CSV", "Đã xuất CSV ({meta} dòng): {path}", status_cb)
