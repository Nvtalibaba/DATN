# -*- coding: utf-8 -*-
"""Đồ thị Matplotlib nhúng trực tiếp (lazy-load 100%) cho Tab 2 (LQR Live) và Tab 4a (FFT & V(f) PA7).

Thiết kế theo chuẩn ISA-101 Light của `robot_control.py`:
- KHÔNG import `numpy` hay `matplotlib` ở mức module -> giữ cold startup `robot_control.py` < 150 ms.
- Chỉ khởi tạo Figure/Canvas khi người dùng mở Tab 2 hoặc Tab 4a lần đầu (`ensure_canvas()`).
- Vòng poll 350 ms tự chạy KHI tab đang hiển thị (`is_visible() == True`) và tự dừng ngay khi ẩn tab (CPU ~ 0%).
- Dọn dẹp sạch `_idle_draw_id`, timer Tk và `plt.close(fig)` trong `cleanup()` để không báo lỗi Tk khi thoát.
"""
from __future__ import annotations

import math
from contextlib import suppress
from typing import Any

from modules import hmi_lqr_vib_panels as _hmi

tk = _hmi.tk
ttk = _hmi.ttk

AXIS_COLORS = ("#0284c7", "#dc2626", "#15803d", "#b45309", "#0f766e", "#334155")
_LEG_KW = {"frameon": True, "facecolor": "#ffffff", "edgecolor": "#cbd5e1", "framealpha": 0.92}

_LQR_CHANNELS: dict[str, tuple[str, str, str, str, float]] = {
    "tau": ("Mô-men τ", "tau_nm", "N·m", "τ (N·m)", 0.50),
    "dob": ("Nhiễu DOB", "d_hat_nm", "N·m", "d̂ (N·m)", 0.25),
    "enc_err": ("Sai số Enc", "enc_err_deg", "°", "e_enc (°)", 0.08),
    "w_trim": ("Bù tốc w_trim", "w_trim_deg_s", "°/s", "w_trim (°/s)", 0.50),
}

_POLL_INTERVAL_MS = 350


def _ensure_mpl_fonts_lazy() -> None:
    with suppress(Exception):
        from modules.plot_data import _ensure_mpl_vn_fonts
        _ensure_mpl_vn_fonts()


def _teardown_mpl_canvas(root, canvas, fig) -> None:
    """Hủy lịch vẽ `idle_draw`, phá hủy Tk canvas và đóng Figure sạch sẽ."""
    if canvas is not None:
        idle_id = getattr(canvas, "_idle_draw_id", None)
        if idle_id:
            with suppress(Exception):
                root.after_cancel(idle_id)
            with suppress(Exception):
                canvas._idle_draw_id = None
        with suppress(Exception):
            w = canvas.get_tk_widget()
            if w is not None and w.winfo_exists():
                w.destroy()
    if fig is not None:
        with suppress(Exception):
            import matplotlib.pyplot as _plt
            _plt.close(fig)


def _style_inline_ax(ax, title: str = "", xlabel: str = "", ylabel: str = "", *, title_size: float = 9.0, tick_size: float = 8.0) -> None:
    ax.set_facecolor("#ffffff")
    for sp in ("top", "right"):
        ax.spines[sp].set_color("#cbd5e1")
        ax.spines[sp].set_linewidth(0.8)
    for sp in ("bottom", "left"):
        ax.spines[sp].set_color("#64748b")
        ax.spines[sp].set_linewidth(0.9)
    ax.grid(True, linestyle=":", color="#cbd5e1", alpha=0.80, zorder=0)
    ax.tick_params(colors="#334155", labelsize=tick_size, length=3.0)
    if title:
        ax.set_title(title, fontsize=title_size, fontweight="bold", color="#0f172a", pad=4)
    if xlabel:
        ax.set_xlabel(xlabel, fontsize=tick_size, color="#334155", labelpad=2)
    if ylabel:
        ax.set_ylabel(ylabel, fontsize=tick_size, color="#334155", labelpad=3)


def _safe_float(val: Any, default: float = 0.0) -> float:
    if isinstance(val, bool):
        return float(default)
    with suppress(TypeError, ValueError):
        fv = float(val)
        if math.isfinite(fv):
            return fv
    return float(default)


def _set_pill_group(btns: dict[str, Any], active_key: str) -> None:
    for k, btn in btns.items():
        with suppress(Exception):
            if btn.winfo_exists():
                btn.configure(style="UI.SegActiveCompact.TButton" if k == active_key else "UI.SegIdleCompact.TButton")


# ---------------------------------------------------------------------------
# 1. ĐỒ THỊ NHÚNG TAB 4A: PHỔ DAO ĐỘNG FFT & ĐỘ NHẠY V(f) PA7
# ---------------------------------------------------------------------------
class EmbeddedVibFftPanel:
    """Bảng đồ thị FFT + V(f) PA7 nhúng trực tiếp vào Tab 4a (3 chế độ: FFT+V(f), FFT 6 khớp, V(f) PA7)."""

    def __init__(self, app, parent) -> None:
        self.app = app
        self.root = app.root
        self.parent = parent

        self.mode_var = tk.StringVar(master=self.root, value="fft_vf")
        self.axis_filter_var = tk.StringVar(master=self.root, value="all")
        self.summary_var = tk.StringVar(master=self.root, value="FFT: Chờ dữ liệu · V(f): đồng bộ Tab 3")

        self.fig = None
        self.canvas = None
        self._visible = False
        self._closed = False
        self._poll_after_id = None
        self._last_sig: tuple | None = None

        self._mode_btns: dict[str, Any] = {}
        self._axis_btns: dict[str, Any] = {}
        self._build_ui()

    def _build_ui(self) -> None:
        self.parent.columnconfigure(0, weight=1)
        self.parent.rowconfigure(0, weight=0)
        self.parent.rowconfigure(1, weight=1)

        # Thanh điều khiển nội bộ gọn 1 hàng
        tb = tk.Frame(self.parent, bg=_hmi.ISA_BG_CARD)
        tb.grid(row=0, column=0, sticky="ew", pady=(0, 3))

        tk.Label(tb, text="Chế độ:", font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_BG_CARD, fg=_hmi.ISA_TEXT_SECONDARY).pack(side="left", padx=(0, 4))
        for mk, ml, tip in (
            ("fft_vf", "FFT + V(f)", "Hiển thị song song Phổ FFT 6 khớp (trái) và Đường cong độ nhạy V(f) PA7 (phải)."),
            ("fft_6ax", "FFT 6 khớp", "Lưới 2×3 tách riêng phổ FFT của từng khớp K1..K6 ngay trong Tab 4a."),
            ("vf_only", "V(f) PA7", "Phóng toàn khung đối chiếu V(f) giữa bộ lọc đang chọn, ZVD và EI 5% kèm vùng lệch tư thế ±15%."),
        ):
            b = _hmi.make_btn(tb, ml, lambda k=mk: self.set_mode(k), role="seg_idle", compact=True, tooltip=tip)
            b.pack(side="left", padx=(0, 2))
            self._mode_btns[mk] = b

        self._flt_wrap = tk.Frame(tb, bg=_hmi.ISA_BG_CARD)
        self._flt_wrap.pack(side="left", padx=(6, 0))
        tk.Frame(self._flt_wrap, bg=_hmi.ISA_BORDER_CARD, width=1).pack(side="left", fill="y", padx=(0, 6), pady=2)
        tk.Label(self._flt_wrap, text="Khớp:", font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_BG_CARD, fg=_hmi.ISA_TEXT_SECONDARY).pack(side="left", padx=(0, 4))
        for fk, fl in (("all", "Tất cả"), ("k13", "K1–K3"), ("k46", "K4–K6")):
            bf = _hmi.make_btn(self._flt_wrap, fl, lambda k=fk: self.set_axis_filter(k), role="seg_idle", compact=True)
            bf.pack(side="left", padx=(0, 2))
            self._axis_btns[fk] = bf

        # Phía phải: nút Phóng to + Làm mới + nhãn tóm tắt
        self.btn_popout = _hmi.make_btn(
            tb,
            "Phóng to ↗",
            self.app.open_vibration_fft_window,
            role="neutral",
            compact=True,
            tooltip="Mở cửa sổ Phổ FFT & Độ nhạy V(f) rời cỡ lớn với con trỏ bắt điểm và phóng to/thu nhỏ chi tiết.",
        )
        self.btn_popout.pack(side="right", padx=(3, 0))
        self.btn_refresh = _hmi.make_btn(
            tb,
            "Làm mới",
            lambda: self.refresh_now(force=True),
            role="neutral",
            compact=True,
            tooltip="Cập nhật lại ngay phổ FFT và đường cong độ nhạy V(f) theo dữ liệu mới nhất.",
        )
        self.btn_refresh.pack(side="right", padx=(4, 0))
        self.lbl_summary = tk.Label(
            tb,
            textvariable=self.summary_var,
            font=_hmi.FONT_UI_SM,
            bg=_hmi.ISA_BG_SURFACE,
            fg=_hmi.ISA_TEXT_SECONDARY,
            padx=7,
            pady=1,
            highlightthickness=1,
            highlightbackground=_hmi.ISA_BG_BTN_HOVER,
        )
        self.lbl_summary.pack(side="right", padx=(6, 2))

        self._plot_host = tk.Frame(self.parent, bg=_hmi.ISA_BG_CARD, highlightthickness=1, highlightbackground=_hmi.ISA_BG_BTN_HOVER)
        self._plot_host.grid(row=1, column=0, sticky="nsew")
        self._placeholder = tk.Label(
            self._plot_host,
            text="Đồ thị Phổ FFT & Độ nhạy V(f) PA7 sẽ tự khởi tạo khi mở Tab 4a.",
            bg=_hmi.ISA_BG_SURFACE,
            fg=_hmi.ISA_TEXT_MUTED,
            font=_hmi.FONT_UI,
            justify="center",
        )
        self._placeholder.pack(fill="both", expand=True)

        _set_pill_group(self._mode_btns, "fft_vf")
        _set_pill_group(self._axis_btns, "all")

    def is_visible(self) -> bool:
        if self._closed or getattr(self.app, "_closed", False):
            return False
        with suppress(Exception):
            nb = getattr(self.app, "notebook", None)
            sub_nb = getattr(self.app, "vib_analysis_nb", None)
            if nb is not None and sub_nb is not None and nb.winfo_exists() and sub_nb.winfo_exists():
                return str(nb.select()) == str(self.app.tab_analysis) and str(sub_nb.select()) == str(self.app.tab_vib_campbell)
        return bool(self._visible)

    def ensure_canvas(self) -> None:
        if self._closed or self.canvas is not None:
            return
        _ensure_mpl_fonts_lazy()
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure

        if self._placeholder is not None:
            with suppress(Exception):
                self._placeholder.destroy()
            self._placeholder = None

        self.fig = Figure(figsize=(10.6, 3.5), dpi=96, facecolor="#ffffff")
        self.canvas = FigureCanvasTkAgg(self.fig, master=self._plot_host)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self._last_sig = None
        self.refresh_now(force=True)

    def set_visible(self, visible: bool) -> None:
        self._visible = bool(visible)
        if self._visible and not self._closed:
            self.ensure_canvas()
            self.refresh_now(force=False)
            self._start_poll()
        else:
            self._stop_poll()

    def set_mode(self, mode: str) -> None:
        mk = mode if mode in ("fft_vf", "fft_6ax", "vf_only") else "fft_vf"
        self.mode_var.set(mk)
        _set_pill_group(self._mode_btns, mk)
        if mk == "fft_vf":
            if not self._flt_wrap.winfo_manager():
                self._flt_wrap.pack(side="left", padx=(6, 0))
        elif self._flt_wrap.winfo_manager():
            self._flt_wrap.pack_forget()
        self._last_sig = None
        if self.canvas is not None:
            self.refresh_now(force=True)

    def set_axis_filter(self, flt: str) -> None:
        fk = flt if flt in ("all", "k13", "k46") else "all"
        self.axis_filter_var.set(fk)
        _set_pill_group(self._axis_btns, fk)
        self._last_sig = None
        if self.canvas is not None and self.mode_var.get() == "fft_vf":
            self.refresh_now(force=True)

    def _start_poll(self) -> None:
        if self._closed or self._poll_after_id is not None:
            return
        with suppress(Exception):
            self._poll_after_id = self.root.after(_POLL_INTERVAL_MS, self._poll_tick)

    def _stop_poll(self) -> None:
        if self._poll_after_id is not None:
            aid, self._poll_after_id = self._poll_after_id, None
            with suppress(Exception):
                self.root.after_cancel(aid)

    def _poll_tick(self) -> None:
        self._poll_after_id = None
        if self._closed or not self.is_visible():
            self._visible = False
            return
        self.refresh_now(force=False)
        self._start_poll()

    def _selected_axes(self) -> tuple[int, ...]:
        fk = self.axis_filter_var.get()
        if fk == "k13":
            return (0, 1, 2)
        if fk == "k46":
            return (3, 4, 5)
        return (0, 1, 2, 3, 4, 5)

    def _read_vib_cfg(self) -> dict[str, Any]:
        vp = {}
        with suppress(Exception):
            vp = dict(self.app.get_vib_config_params() or {})
        en = True
        if hasattr(self.app, "vib_enabled_var"):
            with suppress(Exception):
                en = bool(self.app.vib_enabled_var.get())
        fn1 = _safe_float(vp.get("fn1_hz"), _hmi.PA7_FN1_HZ)
        z1 = _safe_float(vp.get("zeta1"), _hmi.PA7_ZETA1)
        fn2 = _safe_float(vp.get("fn2_hz"), _hmi.PA7_FN2_HZ)
        z2 = _safe_float(vp.get("zeta2"), _hmi.PA7_ZETA2)
        sh_m = int(vp.get("shaper_mode", 4) or 4) if en else 0
        flags = int(vp.get("flags", _hmi.VIB_FLAGS_V505_FULL) or 0)
        eff_on = bool(en and sh_m > 0 and (bool(flags & _hmi.VIB_FLAG_SHAPER) or sh_m == 5))
        return {
            "enabled": eff_on,
            "shaper_mode": sh_m,
            "flags": flags,
            "fn1_hz": max(1.5, min(200.0, fn1)),
            "zeta1": max(0.0, min(0.85, z1)),
            "fn2_hz": max(1.5, min(200.0, fn2)),
            "zeta2": max(0.0, min(0.85, z2)),
            "notch_q": max(1.0, min(20.0, _safe_float(vp.get("notch_q"), _hmi.PA7_NOTCH_Q))),
        }

    def _read_goertzel_diag(self) -> tuple[tuple[float, ...], tuple[float, ...]] | None:
        d = getattr(self.app, "_last_vib_diag", None)
        if not isinstance(d, dict):
            return None
        pf_raw = d.get("peak_freq_hz")
        rms_raw = d.get("vib_rms_deg")
        if not isinstance(pf_raw, (list, tuple)) or not isinstance(rms_raw, (list, tuple)):
            return None
        if len(pf_raw) < 6 or len(rms_raw) < 6:
            return None
        pf = tuple(_safe_float(pf_raw[i], 0.0) for i in range(6))
        rms = tuple(max(0.0, _safe_float(rms_raw[i], 0.0)) for i in range(6))
        if any(v > 1e-6 for v in rms) or any(f > 0.1 for f in pf):
            return pf, rms
        return None

    def _extract_fft_arrays(self, data: dict[str, Any]):
        import numpy as np

        if not isinstance(data, dict) or not data:
            return None
        freqs = np.asarray(data.get("freqs_hz", data.get("freq_hz", ())), dtype=np.float64).ravel()
        spec_raw = next((data[k] for k in ("amp_deg", "spectrum_deg", "fft_amp_deg", "mag_deg") if data.get(k) is not None), None)
        if len(freqs) < 2 or spec_raw is None:
            return None
        spec = np.asarray(spec_raw, dtype=np.float64)
        if spec.ndim == 2 and spec.shape[1] == 6 and (spec.shape[0] == len(freqs) or spec.shape[0] != 6):
            spec = spec.T
        if spec.ndim != 2 or spec.shape[0] < 6:
            return None
        nf = min(len(freqs), spec.shape[1])
        if nf < 2:
            return None
        return freqs[:nf], spec[:6, :nf]

    def _draw_res_bands(self, ax, fn1: float, fn2: float, x_hi: float, *, compact_labels: bool = False) -> None:
        specs = ((fn1, "fn1", "#b45309", "#fef3c7", 0.94), (fn2, "fn2", "#0f766e", "#ccfbf1", 0.78))
        for fv, lbl, col, bg_c, y_pos in specs:
            if 0.0 < fv <= x_hi * 1.02:
                ax.axvspan(fv * 0.94, fv * 1.06, color=bg_c, alpha=0.52, zorder=1)
                ax.axvline(fv, color=col, linestyle="--", linewidth=0.95, alpha=0.85, zorder=2)
                if not compact_labels:
                    ax.text(
                        fv,
                        y_pos,
                        f"{lbl}={fv:.1f}",
                        transform=ax.get_xaxis_transform(),
                        ha="center",
                        va="top",
                        fontsize=7.3,
                        fontweight="bold",
                        color=col,
                        bbox={"boxstyle": "round,pad=0.12", "facecolor": "#ffffff", "edgecolor": col, "alpha": 0.88},
                        zorder=6,
                    )

    def _render_vf_axes(self, ax, cfg: dict[str, Any], *, full_compare: bool = False) -> None:
        from modules import vibration_shaper as _vs

        fn1, z1, fn2, z2 = cfg["fn1_hz"], cfg["zeta1"], cfg["fn2_hz"], cfg["zeta2"]
        f_lo = 1.0 if min(fn1, fn2) < 6.0 else 2.0
        f_hi = max(26.0, math.ceil(max(fn1, fn2) * 1.45 / 2.0) * 2.0)
        f_hi = min(80.0, f_hi)

        _style_inline_ax(ax, "", "Tần số f (Hz)", "Dao động dư V(f) (%)", title_size=8.8, tick_size=7.8)
        ax.axhspan(0.0, 5.0, color="#dcfce7", alpha=0.68, zorder=1, label="Vùng triệt ≤ 5%")
        ax.axhline(5.0, color="#dc2626", linestyle="--", linewidth=1.15, zorder=3, label="Ngưỡng 5%")

        if not cfg["enabled"]:
            ax.axhline(100.0, color="#64748b", linestyle="--", linewidth=1.8, zorder=4, label="Chống rung TẮT (100%)")
            ax.set_xlim(f_lo, f_hi)
            ax.set_ylim(0.0, 108.0)
            ax.set_title("Độ nhạy V(f) PA7 · Đang TẮT (V=100%)", fontsize=8.8, fontweight="bold", color="#64748b", pad=4)
            ax.text(0.5, 0.5, "Chống rung PA7 đang TẮT\nBật tại Tab 3 để xem đặc tuyến triệt rung V(f)", transform=ax.transAxes, ha="center", va="center", fontsize=8.4, color="#475569", bbox={"boxstyle": "round,pad=0.3", "facecolor": "#f8fafc", "edgecolor": "#cbd5e1"})
            return

        sh_m = cfg["shaper_mode"]
        mode_arg = sh_m if sh_m in (1, 2, 3, 4) else _vs.VIB_MODE_2MODE
        des = _vs.design_shaper(mode_arg, fn1_hz=fn1, zeta1=z1, fn2_hz=fn2, zeta2=z2, v_tol=0.05)
        cv = _vs.compute_sensitivity_curve(des["amplitudes"], des["times_s"], f_min=f_lo, f_max=f_hi, zeta=z1, n_pts=240)

        if full_compare:
            ax.axvspan(fn1 * 0.85, fn1 * 1.15, color="#fef3c7", alpha=0.42, zorder=1, label="±15% lệch tư thế")
            if mode_arg == _vs.VIB_MODE_2MODE and abs(fn2 - fn1) > 0.4:
                ax.axvspan(fn2 * 0.85, fn2 * 1.15, color="#fef3c7", alpha=0.32, zorder=1)
            for ref_m, ref_lbl, col_r, ls_r in ((_vs.VIB_MODE_ZVD, "ZVD (1 mode)", "#15803d", "--"), (_vs.VIB_MODE_EI, "EI 5% (1 mode)", "#0f766e", "-.")):
                if ref_m != mode_arg:
                    d_ref = _vs.design_shaper(ref_m, fn1_hz=fn1, zeta1=z1, fn2_hz=fn2, zeta2=z2, v_tol=0.05)
                    c_ref = _vs.compute_sensitivity_curve(d_ref["amplitudes"], d_ref["times_s"], f_min=f_lo, f_max=f_hi, zeta=z1, n_pts=240)
                    ax.plot(c_ref["freqs_hz"], c_ref["vib_pct"], color=col_r, linestyle=ls_r, linewidth=1.3, alpha=0.85, zorder=4, label=ref_lbl)

        ax.plot(cv["freqs_hz"], cv["vib_pct"], color="#0284c7", linewidth=1.95, zorder=5, label=f"Đang chọn: {des['mode_name']}")
        ax.axvline(fn1, color="#b45309", linestyle=":", linewidth=1.15, zorder=3)
        if mode_arg == _vs.VIB_MODE_2MODE:
            ax.axvline(fn2, color="#0f766e", linestyle=":", linewidth=1.15, zorder=3)

        t_ms = float(des.get("duration_s", 0.0)) * 1000.0
        v1 = float(des.get("sensitivity_at_fn1_pct", 0.0))
        v2 = float(des.get("sensitivity_at_fn2_pct", 0.0))
        if full_compare:
            gd_ms = float(des.get("group_delay_s", 0.0)) * 1000.0
            ax.set_title(
                f"Độ nhạy V(f) — {des['mode_name']} · T={t_ms:.1f} ms (nhóm {gd_ms:.1f} ms) · V(fn1)={v1:.2f}% · V(fn2)={v2:.2f}%",
                fontsize=9.0,
                fontweight="bold",
                color="#0f172a",
                pad=4,
            )
        else:
            ax.set_title(f"V(f) {des['mode_name']} · T={t_ms:.1f} ms · V(fn1)={v1:.1f}%", fontsize=8.8, fontweight="bold", color="#0f172a", pad=4)

        ax.set_xlim(f_lo, f_hi)
        ax.set_ylim(0.0, 106.0)
        ax.legend(loc="upper right", fontsize=7.2 if not full_compare else 8.0, ncol=1 if not full_compare else 2, **_LEG_KW)

    def refresh_now(self, *, force: bool = False, if_visible: bool = False) -> None:
        if self._closed or self.canvas is None or self.fig is None:
            return
        if if_visible and not self.is_visible():
            return

        cfg = self._read_vib_cfg()
        mode = self.mode_var.get()
        flt = self.axis_filter_var.get()
        fft_data = {}
        with suppress(Exception):
            fft_data = self.app._get_live_or_sim_fft() or {}
        goertzel = self._read_goertzel_diag()

        fft_sig = (
            int(fft_data.get("n_samples", 0) or 0) if isinstance(fft_data, dict) else 0,
            round(_safe_float(fft_data.get("dominant_freq_hz") if isinstance(fft_data, dict) else 0.0), 3),
            round(_safe_float(fft_data.get("dominant_rms_deg") if isinstance(fft_data, dict) else 0.0), 5),
        )
        g_sig = (tuple(round(x, 2) for x in goertzel[0]), tuple(round(x, 4) for x in goertzel[1])) if goertzel else None
        cfg_sig = (cfg["enabled"], cfg["shaper_mode"], round(cfg["fn1_hz"], 3), round(cfg["zeta1"], 3), round(cfg["fn2_hz"], 3), round(cfg["zeta2"], 3))
        sig = (mode, flt, fft_sig, g_sig, cfg_sig)
        if not force and sig == self._last_sig:
            return
        self._last_sig = sig

        import numpy as np

        parsed = self._extract_fft_arrays(fft_data)
        fn1, fn2 = cfg["fn1_hz"], cfg["fn2_hz"]

        self.fig.clear()
        if mode == "vf_only":
            self.fig.subplots_adjust(left=0.065, right=0.985, top=0.88, bottom=0.16)
            ax_vf = self.fig.add_subplot(1, 1, 1)
            self._render_vf_axes(ax_vf, cfg, full_compare=True)
            self.summary_var.set(f"V(f) PA7 · fn1={fn1:.2f} Hz · fn2={fn2:.2f} Hz")
        elif mode == "fft_6ax":
            gs = self.fig.add_gridspec(2, 3, wspace=0.22, hspace=0.46)
            self.fig.subplots_adjust(left=0.06, right=0.985, top=0.90, bottom=0.13)
            x_hi = max(28.0, min(50.0, max(fn1, fn2) * 1.45))
            if parsed is not None:
                f_use, spec = parsed
                x_hi = max(28.0, min(50.0, float(f_use[-1])))
                pk_f, rms_v = fft_data.get("peak_freq_hz"), fft_data.get("vib_rms_deg", fft_data.get("rms_deg"))
                for i in range(6):
                    ax = self.fig.add_subplot(gs[i // 3, i % 3])
                    _style_inline_ax(ax, f"Khớp K{i + 1}", "f (Hz)" if i >= 3 else "", "°" if i % 3 == 0 else "", title_size=8.4, tick_size=7.4)
                    self._draw_res_bands(ax, fn1, fn2, x_hi, compact_labels=True)
                    ai = spec[i]
                    ax.plot(f_use, ai, color=AXIS_COLORS[i], linewidth=1.35, zorder=4)
                    fp = _safe_float(pk_f[i], 0.0) if (isinstance(pk_f, (list, tuple, np.ndarray)) and len(pk_f) > i) else (float(f_use[int(np.argmax(ai[1:])) + 1]) if len(ai) > 1 else 0.0)
                    rv = _safe_float(rms_v[i], 0.0) if (isinstance(rms_v, (list, tuple, np.ndarray)) and len(rms_v) > i) else 0.0
                    ax.set_xlim(0.0, x_hi)
                    ax.set_ylim(0.0, max(0.025, float(np.max(ai)) * 1.25))
                    ax.text(0.97, 0.92, f"f={fp:.1f}Hz · {rv:.3f}°", transform=ax.transAxes, ha="right", va="top", fontsize=7.2, color="#334155", bbox={"boxstyle": "round,pad=0.15", "facecolor": "#f8fafc", "edgecolor": "#cbd5e1", "alpha": 0.90})
                self.summary_var.set(f"FFT 6 khớp · {fft_data.get('dominant_axis_name', 'K1')}={_safe_float(fft_data.get('dominant_freq_hz')):.2f} Hz · RMS={_safe_float(fft_data.get('dominant_rms_deg')):.3f}°")
            elif goertzel is not None:
                pf_g, rms_g = goertzel
                for i in range(6):
                    ax = self.fig.add_subplot(gs[i // 3, i % 3])
                    _style_inline_ax(ax, f"Khớp K{i + 1} (Goertzel 4 Hz)", "f (Hz)" if i >= 3 else "", "°" if i % 3 == 0 else "", title_size=8.3, tick_size=7.4)
                    self._draw_res_bands(ax, fn1, fn2, x_hi, compact_labels=True)
                    if pf_g[i] > 0.1 or rms_g[i] > 1e-6:
                        ax.vlines([pf_g[i]], 0.0, [rms_g[i]], colors=AXIS_COLORS[i], linewidth=2.2, zorder=4)
                        ax.plot([pf_g[i]], [rms_g[i]], marker="o", markersize=4.5, color=AXIS_COLORS[i], zorder=5)
                    ax.set_xlim(0.0, x_hi)
                    ax.set_ylim(0.0, max(0.05, rms_g[i] * 1.35))
                    ax.text(0.97, 0.92, f"f={pf_g[i]:.1f}Hz · {rms_g[i]:.3f}°", transform=ax.transAxes, ha="right", va="top", fontsize=7.2, color="#334155", bbox={"boxstyle": "round,pad=0.15", "facecolor": "#f8fafc", "edgecolor": "#cbd5e1", "alpha": 0.90})
                dom_i = max(range(6), key=lambda k: rms_g[k])
                self.summary_var.set(f"Goertzel STM32 · K{dom_i + 1}={pf_g[dom_i]:.2f} Hz · RMS={rms_g[dom_i]:.3f}°")
            else:
                for i in range(6):
                    ax = self.fig.add_subplot(gs[i // 3, i % 3])
                    _style_inline_ax(ax, f"Khớp K{i + 1}", "f (Hz)" if i >= 3 else "", "°" if i % 3 == 0 else "", title_size=8.4, tick_size=7.4)
                    self._draw_res_bands(ax, fn1, fn2, x_hi, compact_labels=True)
                    ax.set_xlim(0.0, x_hi)
                    ax.set_ylim(0.0, 0.10)
                    ax.text(0.5, 0.5, "Chờ dữ liệu", transform=ax.transAxes, ha="center", va="center", fontsize=7.6, color="#64748b")
                self.summary_var.set("FFT 6 khớp: Chưa có dữ liệu trực tiếp")
        else:
            # Mặc định: FFT (trái) + V(f) PA7 (phải) đặt cạnh nhau
            gs = self.fig.add_gridspec(1, 2, width_ratios=[1.35, 1.0], wspace=0.20)
            self.fig.subplots_adjust(left=0.062, right=0.985, top=0.87, bottom=0.17)
            ax_fft = self.fig.add_subplot(gs[0, 0])
            ax_vf = self.fig.add_subplot(gs[0, 1])

            sel_axes = self._selected_axes()
            x_hi = max(28.0, min(50.0, max(fn1, fn2) * 1.45))
            _style_inline_ax(ax_fft, "Phổ biên độ FFT 6 khớp (K1..K6)", "Tần số f (Hz)", "Biên độ (°)", title_size=8.8, tick_size=7.8)

            if parsed is not None:
                f_use, spec = parsed
                x_hi = max(28.0, min(50.0, float(f_use[-1])))
                self._draw_res_bands(ax_fft, fn1, fn2, x_hi, compact_labels=False)
                y_max = 0.02
                for i in sel_axes:
                    ai = spec[i]
                    ax_fft.plot(f_use, ai, color=AXIS_COLORS[i], linewidth=1.40, label=f"K{i + 1}", zorder=4)
                    if len(ai):
                        y_max = max(y_max, float(np.max(ai)))
                ax_fft.set_xlim(0.0, x_hi)
                ax_fft.set_ylim(0.0, y_max * 1.25)
                ax_fft.legend(loc="upper right", ncol=3, fontsize=7.4, columnspacing=0.8, handlelength=1.4, **_LEG_KW)
                self.summary_var.set(
                    f"FFT: {fft_data.get('dominant_axis_name', 'K1')}={_safe_float(fft_data.get('dominant_freq_hz')):.2f} Hz · RMS={_safe_float(fft_data.get('dominant_rms_deg')):.3f}°"
                )
            elif goertzel is not None:
                pf_g, rms_g = goertzel
                self._draw_res_bands(ax_fft, fn1, fn2, x_hi, compact_labels=False)
                y_max = 0.04
                for i in sel_axes:
                    if pf_g[i] > 0.1 or rms_g[i] > 1e-6:
                        ax_fft.vlines([pf_g[i]], 0.0, [rms_g[i]], colors=AXIS_COLORS[i], linewidth=2.4, zorder=4)
                        ax_fft.plot([pf_g[i]], [rms_g[i]], marker="o", markersize=5.2, color=AXIS_COLORS[i], label=f"K{i + 1} ({pf_g[i]:.1f}Hz)", zorder=5)
                        y_max = max(y_max, rms_g[i])
                ax_fft.set_title("Đỉnh dao động Goertzel 4 Hz (STM32)", fontsize=8.8, fontweight="bold", color="#0f172a", pad=4)
                ax_fft.set_xlim(0.0, x_hi)
                ax_fft.set_ylim(0.0, y_max * 1.30)
                if ax_fft.get_legend_handles_labels()[0]:
                    ax_fft.legend(loc="upper right", ncol=2, fontsize=7.2, **_LEG_KW)
                dom_i = max(sel_axes, key=lambda k: rms_g[k])
                self.summary_var.set(f"Goertzel: K{dom_i + 1}={pf_g[dom_i]:.2f} Hz · RMS={rms_g[dom_i]:.3f}°")
            else:
                self._draw_res_bands(ax_fft, fn1, fn2, x_hi, compact_labels=False)
                ax_fft.set_xlim(0.0, x_hi)
                ax_fft.set_ylim(0.0, 0.10)
                ax_fft.text(
                    0.5,
                    0.46,
                    "Chưa có dữ liệu FFT trực tiếp\nKết nối COM (Tab 1) & chạy robot để xem phổ 6 khớp",
                    transform=ax_fft.transAxes,
                    ha="center",
                    va="center",
                    fontsize=8.3,
                    color="#475569",
                    bbox={"boxstyle": "round,pad=0.32", "facecolor": "#f8fafc", "edgecolor": "#cbd5e1", "alpha": 0.94},
                    zorder=7,
                )
                self.summary_var.set(f"FFT: Chờ dữ liệu · V(f): fn1={fn1:.2f} Hz")

            self._render_vf_axes(ax_vf, cfg, full_compare=False)

        with suppress(Exception):
            self.canvas.draw_idle()

    def cleanup(self) -> None:
        self._closed = True
        self._visible = False
        self._stop_poll()
        _teardown_mpl_canvas(self.root, self.canvas, self.fig)
        self.canvas = None
        self.fig = None


# ---------------------------------------------------------------------------
# 2. ĐỒ THỊ NHÚNG TAB 2: LQR THỜI GIAN THỰC (6 KHỚP)
# ---------------------------------------------------------------------------
class EmbeddedLqrLivePanel:
    """Đồ thị LQR thời gian thực nhúng trực tiếp vào Tab 2 (4 kênh × 2 bố cục Gộp / Lưới 2×3)."""

    def __init__(self, app, parent) -> None:
        self.app = app
        self.root = app.root
        self.parent = parent

        self.channel_var = tk.StringVar(master=self.root, value="tau")
        self.layout_var = tk.StringVar(master=self.root, value="single")
        self.kpi_var = tk.StringVar(master=self.root, value="Mẫu: 0 | Peak: —")

        self.fig = None
        self.canvas = None
        self._visible = False
        self._closed = False
        self._poll_after_id = None
        self._last_sig: tuple | None = None

        self._ch_btns: dict[str, Any] = {}
        self._lay_btns: dict[str, Any] = {}
        self._build_ui()

    def _build_ui(self) -> None:
        self.parent.columnconfigure(0, weight=1)
        self.parent.rowconfigure(0, weight=0)
        self.parent.rowconfigure(1, weight=1)

        tb = tk.Frame(self.parent, bg=_hmi.ISA_BG_CARD)
        tb.grid(row=0, column=0, sticky="ew", pady=(0, 3))

        tk.Label(tb, text="Kênh:", font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_BG_CARD, fg=_hmi.ISA_TEXT_SECONDARY).pack(side="left", padx=(0, 4))
        for ck, (clbl, *_r) in _LQR_CHANNELS.items():
            b = _hmi.make_btn(tb, clbl, lambda k=ck: self.set_channel(k), role="seg_idle", compact=True)
            b.pack(side="left", padx=(0, 2))
            self._ch_btns[ck] = b

        tk.Frame(tb, bg=_hmi.ISA_BORDER_CARD, width=1).pack(side="left", fill="y", padx=6, pady=2)
        tk.Label(tb, text="Bố cục:", font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_BG_CARD, fg=_hmi.ISA_TEXT_SECONDARY).pack(side="left", padx=(0, 4))
        for lk, ll in (("single", "Gộp 6 khớp"), ("grid2x3", "Lưới 2×3")):
            bl = _hmi.make_btn(tb, ll, lambda k=lk: self.set_layout(k), role="seg_idle", compact=True)
            bl.pack(side="left", padx=(0, 2))
            self._lay_btns[lk] = bl

        self.btn_popout = _hmi.make_btn(
            tb,
            "Phóng to ↗",
            self.app.open_lqr_live_window,
            role="neutral",
            compact=True,
            tooltip="Mở cửa sổ Đồ thị LQR rời cỡ lớn với đầy đủ công cụ phóng to, di chuyển và bắt điểm.",
        )
        self.btn_popout.pack(side="right", padx=(4, 0))
        self.lbl_kpi = tk.Label(
            tb,
            textvariable=self.kpi_var,
            font=_hmi.FONT_UI_SM_BOLD,
            bg=_hmi.ISA_BG_SURFACE,
            fg=_hmi.ISA_TEXT_SECONDARY,
            padx=7,
            pady=1,
            highlightthickness=1,
            highlightbackground=_hmi.ISA_BG_BTN_HOVER,
        )
        self.lbl_kpi.pack(side="right", padx=(6, 2))

        self._plot_host = tk.Frame(self.parent, bg=_hmi.ISA_BG_CARD, highlightthickness=1, highlightbackground=_hmi.ISA_BG_BTN_HOVER)
        self._plot_host.grid(row=1, column=0, sticky="nsew")
        self._placeholder = tk.Label(
            self._plot_host,
            text="Đồ thị LQR thời gian thực sẽ tự khởi tạo khi mở Tab 2.",
            bg=_hmi.ISA_BG_SURFACE,
            fg=_hmi.ISA_TEXT_MUTED,
            font=_hmi.FONT_UI,
            justify="center",
        )
        self._placeholder.pack(fill="both", expand=True)

        _set_pill_group(self._ch_btns, "tau")
        _set_pill_group(self._lay_btns, "single")

    def is_visible(self) -> bool:
        if self._closed or getattr(self.app, "_closed", False):
            return False
        with suppress(Exception):
            nb = getattr(self.app, "notebook", None)
            if nb is not None and nb.winfo_exists():
                return str(nb.select()) == str(self.app.tab_lqr)
        return bool(self._visible)

    def ensure_canvas(self) -> None:
        if self._closed or self.canvas is not None:
            return
        _ensure_mpl_fonts_lazy()
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure

        if self._placeholder is not None:
            with suppress(Exception):
                self._placeholder.destroy()
            self._placeholder = None

        self.fig = Figure(figsize=(10.6, 3.5), dpi=96, facecolor="#ffffff")
        self.canvas = FigureCanvasTkAgg(self.fig, master=self._plot_host)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self._last_sig = None
        self.refresh_now(force=True)

    def set_visible(self, visible: bool) -> None:
        self._visible = bool(visible)
        if self._visible and not self._closed:
            self.ensure_canvas()
            self.refresh_now(force=False)
            self._start_poll()
        else:
            self._stop_poll()

    def set_channel(self, channel: str) -> None:
        ck = channel if channel in _LQR_CHANNELS else "tau"
        self.channel_var.set(ck)
        _set_pill_group(self._ch_btns, ck)
        self._last_sig = None
        if self.canvas is not None:
            self.refresh_now(force=True)

    def set_layout(self, layout: str) -> None:
        lk = layout if layout in ("single", "grid2x3") else "single"
        self.layout_var.set(lk)
        _set_pill_group(self._lay_btns, lk)
        self._last_sig = None
        if self.canvas is not None:
            self.refresh_now(force=True)

    def _start_poll(self) -> None:
        if self._closed or self._poll_after_id is not None:
            return
        with suppress(Exception):
            self._poll_after_id = self.root.after(_POLL_INTERVAL_MS, self._poll_tick)

    def _stop_poll(self) -> None:
        if self._poll_after_id is not None:
            aid, self._poll_after_id = self._poll_after_id, None
            with suppress(Exception):
                self.root.after_cancel(aid)

    def _poll_tick(self) -> None:
        self._poll_after_id = None
        if self._closed or not self.is_visible():
            self._visible = False
            return
        self.refresh_now(force=False)
        self._start_poll()

    def refresh_now(self, *, force: bool = False, if_visible: bool = False) -> None:
        if self._closed or self.canvas is None or self.fig is None:
            return
        if if_visible and not self.is_visible():
            return

        ch_k = self.channel_var.get()
        lay_k = self.layout_var.get()
        ch_lbl, field_k, unit, ylab, min_span = _LQR_CHANNELS.get(ch_k, _LQR_CHANNELS["tau"])

        snap = {}
        with suppress(Exception):
            snap = self.app._get_lqr_plot_snapshot() or {}

        t_raw = snap.get("t_s") if isinstance(snap, dict) else None
        y_raw = snap.get(field_k) if isinstance(snap, dict) else None
        n_pts = len(t_raw) if (t_raw is not None and y_raw is not None) else 0
        t_last = round(_safe_float(t_raw[-1]), 4) if n_pts > 0 else 0.0
        y_sum = round(sum(_safe_float(v) for v in y_raw[-1][:6]), 4) if (n_pts > 0 and len(y_raw) >= n_pts and len(y_raw[-1]) >= 6) else 0.0
        sig = (ch_k, lay_k, n_pts, t_last, y_sum)
        if not force and sig == self._last_sig:
            return
        self._last_sig = sig

        import numpy as np
        from modules.plot_data import decimate_minmax_envelope_batch

        t_arr = np.asarray(t_raw, dtype=np.float64).ravel() if t_raw is not None else np.empty(0, dtype=np.float64)
        y_arr = np.asarray(y_raw, dtype=np.float64) if y_raw is not None else np.empty((0, 6), dtype=np.float64)
        n = min(len(t_arr), len(y_arr)) if (y_arr.ndim == 2 and y_arr.shape[1] >= 6) else 0

        self.fig.clear()
        if n < 2:
            if lay_k == "grid2x3":
                gs = self.fig.add_gridspec(2, 3, wspace=0.22, hspace=0.46)
                self.fig.subplots_adjust(left=0.065, right=0.985, top=0.90, bottom=0.13)
                for i in range(6):
                    ax = self.fig.add_subplot(gs[i // 3, i % 3])
                    _style_inline_ax(ax, f"Khớp K{i + 1}", "t (s)" if i >= 3 else "", ylab if i % 3 == 0 else "", title_size=8.4, tick_size=7.4)
                    ax.axhline(0.0, color="#94a3b8", linestyle="--", linewidth=0.8)
                    ax.set_xlim(0.0, 10.0)
                    ax.set_ylim(-min_span, min_span)
                    ax.text(0.5, 0.5, "Chờ dữ liệu", transform=ax.transAxes, ha="center", va="center", fontsize=7.6, color="#64748b")
            else:
                self.fig.subplots_adjust(left=0.068, right=0.985, top=0.88, bottom=0.17)
                ax = self.fig.add_subplot(1, 1, 1)
                _style_inline_ax(ax, f"{ch_lbl} — 6 khớp K1..K6", "Thời gian t (s)", ylab, title_size=8.9, tick_size=7.9)
                ax.axhline(0.0, color="#94a3b8", linestyle="--", linewidth=0.9)
                ax.set_xlim(0.0, 10.0)
                ax.set_ylim(-min_span, min_span)
                ax.text(
                    0.5,
                    0.5,
                    "Chưa có dữ liệu LQR trực tiếp\nKết nối COM (Tab 1) & bật [● Đọc 4 Hz] để theo dõi thời gian thực",
                    transform=ax.transAxes,
                    ha="center",
                    va="center",
                    fontsize=8.6,
                    color="#475569",
                    bbox={"boxstyle": "round,pad=0.32", "facecolor": "#f8fafc", "edgecolor": "#cbd5e1", "alpha": 0.94},
                )
            self.kpi_var.set(f"Mẫu: 0 | Kênh: {ch_lbl}")
            with suppress(Exception):
                self.canvas.draw_idle()
            return

        t_use, y_use = decimate_minmax_envelope_batch(t_arr[:n], y_arr[:n, :6], target_points=900)
        x0 = float(t_use[0])
        x1 = max(float(t_use[-1]), x0 + 0.1)
        wcet_arr = np.asarray(snap.get("wcet_us", ()), dtype=np.float64).ravel()
        wcet_last = float(wcet_arr[-1]) if (len(wcet_arr) > 0 and math.isfinite(float(wcet_arr[-1]))) else 0.0
        fin_all = y_arr[:n, :6][np.isfinite(y_arr[:n, :6])]
        peak_all = float(np.max(np.abs(fin_all))) if len(fin_all) > 0 else 0.0

        if lay_k == "grid2x3":
            gs = self.fig.add_gridspec(2, 3, wspace=0.22, hspace=0.46)
            self.fig.subplots_adjust(left=0.065, right=0.985, top=0.90, bottom=0.13)
            for i in range(6):
                ax = self.fig.add_subplot(gs[i // 3, i % 3])
                _style_inline_ax(ax, f"Khớp K{i + 1}", "t (s)" if i >= 3 else "", ylab if i % 3 == 0 else "", title_size=8.4, tick_size=7.4)
                ax.axhline(0.0, color="#cbd5e1", linestyle="--", linewidth=0.8, zorder=1)
                yi = y_use[:, i]
                ax.plot(t_use, yi, color=AXIS_COLORS[i], linewidth=1.35, zorder=4)
                ax.set_xlim(x0, x1)
                fin_i = y_arr[:n, i][np.isfinite(y_arr[:n, i])]
                if len(fin_i) > 0:
                    lo, hi = float(np.min(fin_i)), float(np.max(fin_i))
                    span = max(min_span, hi - lo)
                    pad = span * 0.16
                    ax.set_ylim(lo - pad, hi + pad)
                    pk_i = float(np.max(np.abs(fin_i)))
                    rms_i = float(np.sqrt(np.mean(fin_i * fin_i)))
                    ax.text(0.97, 0.92, f"Pk {pk_i:.2f} | RMS {rms_i:.2f}", transform=ax.transAxes, ha="right", va="top", fontsize=7.2, color="#334155", bbox={"boxstyle": "round,pad=0.14", "facecolor": "#f8fafc", "edgecolor": "#cbd5e1", "alpha": 0.90})
                else:
                    ax.set_ylim(-min_span, min_span)
        else:
            self.fig.subplots_adjust(left=0.068, right=0.985, top=0.88, bottom=0.17)
            ax = self.fig.add_subplot(1, 1, 1)
            _style_inline_ax(ax, f"{ch_lbl} thời gian thực (6 khớp K1..K6)", "Thời gian t (s)", ylab, title_size=8.9, tick_size=7.9)
            ax.axhline(0.0, color="#cbd5e1", linestyle="--", linewidth=0.85, zorder=1)
            for i in range(6):
                ax.plot(t_use, y_use[:, i], color=AXIS_COLORS[i], linewidth=1.45, label=f"K{i + 1}", zorder=4)
            ax.set_xlim(x0, x1)
            if len(fin_all) > 0:
                lo, hi = float(np.min(fin_all)), float(np.max(fin_all))
                span = max(min_span, hi - lo)
                pad = span * 0.16
                ax.set_ylim(lo - pad, hi + pad)
            else:
                ax.set_ylim(-min_span, min_span)
            ax.legend(loc="upper right", ncol=6, fontsize=7.6, columnspacing=0.9, handlelength=1.4, **_LEG_KW)

        self.kpi_var.set(f"Mẫu: {n} | WCET: {wcet_last:.0f} µs | Peak: {peak_all:.3f} {unit}")
        with suppress(Exception):
            self.canvas.draw_idle()

    def cleanup(self) -> None:
        self._closed = True
        self._visible = False
        self._stop_poll()
        _teardown_mpl_canvas(self.root, self.canvas, self.fig)
        self.canvas = None
        self.fig = None


__all__ = ["AXIS_COLORS", "EmbeddedVibFftPanel", "EmbeddedLqrLivePanel"]
