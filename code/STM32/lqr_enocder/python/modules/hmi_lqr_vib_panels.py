# -*- coding: utf-8 -*-
"""Các cụm giao diện chuyên sâu chuẩn ISA-101 Light cho Robot 6-DOF STM32H723 (LQR Encoder + Chống rung PA7).

Thiết kế theo triết lý: TỐI GIẢN · DỄ NHÌN · DỄ DÙNG · LOGIC HỢP LÝ · CHUYÊN SÂU.
- 0 import nặng ở top-level (chỉ stdlib + tkinter) để giữ startup siêu nhanh.
- 100% bảng màu ISA-101 Light (0 mã màu bị cấm).
- Tất cả bảng số liệu 6 trục dùng phông Consolas đều chiều rộng (tabular numerals), căn phải, chống giật chữ 50 Hz.
"""

from __future__ import annotations

import os
import tkinter as tk
from tkinter import ttk

# ======================================================================
# ISA-101 Light Theme Design Tokens (WCAG 2.1 AA/AAA)
# ======================================================================
ISA_BG_APP = "#f1f5f9"
ISA_BG_SURFACE = "#f8fafc"
ISA_BG_CARD = "#ffffff"
ISA_BG_BTN = "#e2e8f0"
ISA_BG_BTN_HOVER = "#cbd5e1"
ISA_BORDER_CARD = "#cbd5e1"
ISA_BORDER_CTRL = "#94a3b8"
ISA_TEXT_PRIMARY = "#0f172a"
ISA_TEXT_SECONDARY = "#334155"
ISA_TEXT_MUTED = "#475569"
ISA_OFF_GRAY = "#4b5563"
ISA_ACCENT = "#0369a1"
ISA_ACCENT_HOVER = "#075985"
ISA_ACCENT_SOFT = "#e0f2fe"
ISA_TRACE_PLAN = "#0284c7"
ISA_READY_GREEN = "#15803d"
ISA_READY_SOFT = "#dcfce7"
ISA_READY_BG = "#f0fdf4"
ISA_TEAL = "#0f766e"
ISA_WARN_AMBER = "#b45309"
ISA_WARN_SOFT = "#fef3c7"
ISA_WARN_BG = "#fffbeb"
ISA_ALARM_RED = "#dc2626"
ISA_ALARM_DARK = "#b91c1c"
ISA_ALARM_SOFT = "#fef2f2"

FONT_HDR = ("Segoe UI", 10, "bold")
FONT_SEC = ("Segoe UI", 9, "bold")
FONT_BODY = ("Segoe UI", 9)
FONT_BODY_B = ("Segoe UI", 9, "bold")
FONT_CAP = ("Segoe UI", 8)
FONT_MONO = ("Consolas", 9, "bold")
FONT_MONO_LG = ("Consolas", 10, "bold")

# Mặc định đồng bộ 1:1 với thong_so_nhung_stm32.json (PA7)
PA7_FN1_HZ = 12.252
PA7_ZETA1 = 0.035
PA7_FN2_HZ = 14.539
PA7_ZETA2 = 0.035
PA7_FN3_HZ = 25.790
PA7_F_J3_LOCAL_HZ = 16.600
PA7_NOTCH_Q = 4.5

LQR_MODE_CHOICES = (
    "0: Tắt (Bypass)",
    "1: Deep-LQR Không Enc (MCU)",
    "2: Tiền bù LQR trên PC",
    "3: Deep-LQR V6 + Encoder",
    "4: Deep-LQR V6 + Enc + Chống rung",
)

VIB_MODE_CHOICES = (
    "0: Tắt",
    "1: ZV (2 xung)",
    "2: ZVD (3 xung)",
    "3: EI 5% (PA7 chuẩn)",
    "4: 2-Mode ZVD (9 xung)",
    "5: Biquad Notch",
)

VIB_QUICK_PRESETS = (
    ("PA7 Chuẩn (12.25/14.54)", 3, 0x07, 12.252, 0.035, 14.539, 0.035, 4.5),
    ("Khử lắc K1 (12.25 Hz)", 2, 0x07, 12.252, 0.035, 14.539, 0.035, 4.5),
    ("Khử ạc ạc K2-K3 (2-Mode)", 4, 0x07, 12.252, 0.035, 14.539, 0.035, 4.5),
    ("Harmonic K3 (16.60 Hz)", 2, 0x07, 16.600, 0.035, 25.790, 0.040, 5.0),
    ("Tắt chống rung", 0, 0x00, 12.252, 0.035, 14.539, 0.035, 4.5),
)

DEFAULT_LETTER_DIR = r"E:\DATN\code\tool_ghep_ki_tu\new"


class IndustrialToolTip:
    """Tooltip nhẹ chuẩn ISA-101 (trễ 280 ms, lệch +14/+18 px tránh nhấp nháy)."""

    def __init__(self, widget: tk.Misc, text: str, delay_ms: int = 280):
        self.widget = widget
        self.text = str(text)
        self.delay_ms = int(delay_ms)
        self._aid = None
        self._tip: tk.Toplevel | None = None
        try:
            widget.bind("<Enter>", self._schedule, add="+")
            widget.bind("<Leave>", self._hide, add="+")
            widget.bind("<ButtonPress>", self._hide, add="+")
        except Exception:
            pass

    def _schedule(self, _ev=None) -> None:
        self._cancel()
        try:
            self._aid = self.widget.after(self.delay_ms, self._show)
        except Exception:
            self._aid = None

    def _cancel(self) -> None:
        if self._aid is not None:
            try:
                self.widget.after_cancel(self._aid)
            except Exception:
                pass
            self._aid = None

    def _show(self) -> None:
        self._aid = None
        if self._tip is not None or not self.text:
            return
        try:
            if not self.widget.winfo_exists():
                return
            x = self.widget.winfo_pointerx() + 14
            y = self.widget.winfo_pointery() + 18
            tip = tk.Toplevel(self.widget)
            tip.wm_overrideredirect(True)
            lbl = tk.Label(
                tip,
                text=self.text,
                justify="left",
                bg=ISA_TEXT_PRIMARY,
                fg=ISA_BG_SURFACE,
                font=FONT_CAP,
                wraplength=340,
                padx=8,
                pady=5,
                relief="solid",
                bd=1,
            )
            lbl.pack()
            tip.update_idletasks()
            sw = tip.winfo_screenwidth()
            sh = tip.winfo_screenheight()
            tw = tip.winfo_reqwidth()
            th = tip.winfo_reqheight()
            if x + tw > sw - 8:
                x = max(8, sw - tw - 8)
            if y + th > sh - 8:
                y = max(8, y - th - 26)
            tip.wm_geometry(f"+{x}+{y}")
            self._tip = tip
        except Exception:
            self._tip = None

    def _hide(self, _ev=None) -> None:
        self._cancel()
        if self._tip is not None:
            try:
                self._tip.destroy()
            except Exception:
                pass
            self._tip = None


def attach_tooltip(widget: tk.Misc, text: str) -> IndustrialToolTip:
    return IndustrialToolTip(widget, text)


def _make_card(parent: tk.Misc, title: str, *, pad=(8, 6)) -> tuple[tk.Frame, tk.Frame]:
    """Tạo Card chuẩn ISA-101: nền trắng #ffffff, viền 1px #cbd5e1, thanh tiêu đề #f8fafc."""
    outer = tk.Frame(
        parent,
        bg=ISA_BG_CARD,
        highlightbackground=ISA_BORDER_CARD,
        highlightthickness=1,
        bd=0,
    )
    hdr = tk.Frame(outer, bg=ISA_BG_SURFACE, bd=0)
    hdr.pack(fill="x")
    tk.Label(
        hdr,
        text=title,
        font=FONT_SEC,
        bg=ISA_BG_SURFACE,
        fg=ISA_TEXT_PRIMARY,
        anchor="w",
        padx=8,
        pady=4,
    ).pack(side="left", fill="x", expand=True)
    tk.Frame(outer, bg=ISA_BORDER_CARD, height=1).pack(fill="x")
    body = tk.Frame(outer, bg=ISA_BG_CARD, padx=pad[0], pady=pad[1])
    body.pack(fill="both", expand=True)
    return outer, body


def _make_pill(parent: tk.Misc, textvariable: tk.StringVar, *, bg=ISA_BG_BTN, fg=ISA_TEXT_SECONDARY, width: int = 0) -> tk.Label:
    kw = {"width": width} if width > 0 else {}
    return tk.Label(
        parent,
        textvariable=textvariable,
        font=FONT_MONO,
        bg=bg,
        fg=fg,
        relief="flat",
        bd=0,
        highlightthickness=1,
        highlightbackground=ISA_BORDER_CARD,
        padx=7,
        pady=2,
        **kw,
    )


def configure_isa101_styles(root: tk.Tk) -> None:
    """Cấu hình toàn cục ttk clam chuẩn ISA-101 Light (viền 1px sắc nét, không bevel Win98)."""
    style = ttk.Style(root)
    try:
        if "clam" in style.theme_names():
            style.theme_use("clam")
    except Exception:
        pass

    root.configure(bg=ISA_BG_APP)
    try:
        root.option_add("*TCombobox*Listbox*Background", ISA_BG_CARD)
        root.option_add("*TCombobox*Listbox*Foreground", ISA_TEXT_PRIMARY)
        root.option_add("*TCombobox*Listbox*selectBackground", ISA_ACCENT)
        root.option_add("*TCombobox*Listbox*selectForeground", "#ffffff")
        root.option_add("*TCombobox*Listbox*Font", FONT_BODY)
    except Exception:
        pass

    style.configure(
        ".",
        font=FONT_BODY,
        background=ISA_BG_APP,
        foreground=ISA_TEXT_PRIMARY,
        focusthickness=0,
    )
    style.configure("App.TFrame", background=ISA_BG_APP)
    style.configure("Card.TFrame", background=ISA_BG_CARD)
    style.configure("Surface.TFrame", background=ISA_BG_SURFACE)

    style.configure(
        "Card.TLabelframe",
        background=ISA_BG_CARD,
        bordercolor=ISA_BORDER_CARD,
        lightcolor=ISA_BG_CARD,
        darkcolor=ISA_BG_CARD,
        borderwidth=1,
        relief="solid",
    )
    style.configure(
        "Card.TLabelframe.Label",
        background=ISA_BG_CARD,
        foreground=ISA_TEXT_PRIMARY,
        font=FONT_SEC,
    )
    style.configure("Card.TLabel", background=ISA_BG_CARD, foreground=ISA_TEXT_PRIMARY, font=FONT_BODY)
    style.configure("CardMuted.TLabel", background=ISA_BG_CARD, foreground=ISA_TEXT_MUTED, font=FONT_CAP)
    style.configure("Hdr.TLabel", background=ISA_BG_CARD, foreground=ISA_TEXT_SECONDARY, font=FONT_BODY_B)

    style.configure(
        "TButton",
        font=FONT_BODY,
        background=ISA_BG_BTN,
        foreground=ISA_TEXT_PRIMARY,
        bordercolor=ISA_BORDER_CTRL,
        lightcolor=ISA_BG_BTN,
        darkcolor=ISA_BG_BTN,
        borderwidth=1,
        relief="solid",
        padding=(7, 3),
        focusthickness=0,
    )
    style.map(
        "TButton",
        background=[("disabled", ISA_BG_APP), ("pressed", ISA_BG_BTN_HOVER), ("active", ISA_BG_BTN_HOVER)],
        foreground=[("disabled", ISA_BORDER_CTRL)],
        bordercolor=[("focus", ISA_ACCENT), ("disabled", ISA_BORDER_CARD)],
    )

    style.configure(
        "Gon.TButton",
        font=FONT_BODY_B,
        background=ISA_BG_BTN,
        foreground=ISA_TEXT_PRIMARY,
        bordercolor=ISA_BORDER_CTRL,
        lightcolor=ISA_BG_BTN,
        darkcolor=ISA_BG_BTN,
        borderwidth=1,
        relief="solid",
        padding=(6, 3),
        focusthickness=0,
    )
    style.map(
        "Gon.TButton",
        background=[("disabled", ISA_BG_APP), ("pressed", ISA_BG_BTN_HOVER), ("active", ISA_BG_BTN_HOVER)],
        foreground=[("disabled", ISA_BORDER_CTRL)],
        bordercolor=[("focus", ISA_ACCENT), ("disabled", ISA_BORDER_CARD)],
    )

    style.configure(
        "Compact.TButton",
        font=FONT_CAP,
        background=ISA_BG_BTN,
        foreground=ISA_TEXT_PRIMARY,
        bordercolor=ISA_BORDER_CTRL,
        lightcolor=ISA_BG_BTN,
        darkcolor=ISA_BG_BTN,
        borderwidth=1,
        relief="solid",
        padding=(5, 2),
        focusthickness=0,
    )
    style.map(
        "Compact.TButton",
        background=[("disabled", ISA_BG_APP), ("pressed", ISA_BG_BTN_HOVER), ("active", ISA_BG_BTN_HOVER)],
        foreground=[("disabled", ISA_BORDER_CTRL)],
    )

    style.configure(
        "Primary.TButton",
        font=FONT_BODY_B,
        background=ISA_ACCENT,
        foreground="#ffffff",
        bordercolor=ISA_ACCENT_HOVER,
        lightcolor=ISA_ACCENT,
        darkcolor=ISA_ACCENT,
        borderwidth=1,
        relief="solid",
        padding=(8, 4),
        focusthickness=0,
    )
    style.map(
        "Primary.TButton",
        background=[("disabled", ISA_OFF_GRAY), ("pressed", ISA_ACCENT_HOVER), ("active", ISA_ACCENT_HOVER)],
        foreground=[("disabled", "#e2e8f0"), ("active", "#ffffff")],
        bordercolor=[("active", ISA_ACCENT_HOVER)],
    )

    style.configure(
        "Teal.TButton",
        font=FONT_BODY_B,
        background=ISA_TEAL,
        foreground="#ffffff",
        bordercolor="#115e59",
        lightcolor=ISA_TEAL,
        darkcolor=ISA_TEAL,
        borderwidth=1,
        relief="solid",
        padding=(8, 4),
        focusthickness=0,
    )
    style.map(
        "Teal.TButton",
        background=[("disabled", ISA_OFF_GRAY), ("pressed", "#115e59"), ("active", "#115e59")],
        foreground=[("disabled", "#e2e8f0"), ("active", "#ffffff")],
    )

    style.configure(
        "SoftStop.TButton",
        font=FONT_BODY_B,
        background=ISA_TEXT_SECONDARY,
        foreground="#ffffff",
        bordercolor="#1e293b",
        lightcolor=ISA_TEXT_SECONDARY,
        darkcolor=ISA_TEXT_SECONDARY,
        borderwidth=1,
        relief="solid",
        padding=(9, 4),
        focusthickness=0,
    )
    style.map(
        "SoftStop.TButton",
        background=[("pressed", "#1e293b"), ("active", "#1e293b")],
        foreground=[("active", "#ffffff")],
    )

    style.configure(
        "TEntry",
        fieldbackground=ISA_BG_CARD,
        foreground=ISA_TEXT_PRIMARY,
        bordercolor=ISA_BORDER_CTRL,
        lightcolor=ISA_BG_CARD,
        darkcolor=ISA_BG_CARD,
        padding=(4, 2),
    )
    style.map("TEntry", bordercolor=[("focus", ISA_ACCENT)])

    style.configure(
        "TCombobox",
        fieldbackground=ISA_BG_CARD,
        background=ISA_BG_BTN,
        foreground=ISA_TEXT_PRIMARY,
        bordercolor=ISA_BORDER_CTRL,
        lightcolor=ISA_BG_CARD,
        darkcolor=ISA_BG_CARD,
        arrowcolor=ISA_TEXT_PRIMARY,
        arrowsize=13,
        padding=(4, 2),
    )
    style.map(
        "TCombobox",
        fieldbackground=[("readonly", ISA_BG_CARD)],
        bordercolor=[("focus", ISA_ACCENT)],
    )

    style.configure("Card.TCheckbutton", background=ISA_BG_CARD, foreground=ISA_TEXT_PRIMARY, font=FONT_BODY)
    style.map("Card.TCheckbutton", background=[("active", ISA_BG_SURFACE)])
    style.configure("Bold.TCheckbutton", background=ISA_BG_CARD, foreground=ISA_TEXT_PRIMARY, font=FONT_BODY_B)
    style.map("Bold.TCheckbutton", background=[("active", ISA_BG_SURFACE)])

    # Notebook chuẩn ISA-101 gọn sắc nét
    style.configure(
        "HMI.TNotebook",
        background=ISA_BG_APP,
        borderwidth=0,
        tabmargins=(2, 2, 2, 0),
    )
    style.configure(
        "HMI.TNotebook.Tab",
        font=FONT_SEC,
        background=ISA_BG_BTN,
        foreground=ISA_TEXT_SECONDARY,
        bordercolor=ISA_BORDER_CARD,
        lightcolor=ISA_BG_BTN,
        darkcolor=ISA_BG_BTN,
        padding=(12, 5),
        focusthickness=0,
    )
    style.map(
        "HMI.TNotebook.Tab",
        background=[("selected", ISA_BG_CARD), ("active", ISA_BG_SURFACE)],
        foreground=[("selected", ISA_ACCENT), ("active", ISA_TEXT_PRIMARY)],
        lightcolor=[("selected", ISA_ACCENT)],
        expand=[("selected", (0, 1, 0, 0))],
    )


def build_top_header_bar(app, parent: tk.Misc) -> tk.Frame:
    """Thanh tiêu đề cố định trên cùng: Tên hệ thống | KPI trực tiếp | DỪNG LỆNH | STOP KHẨN (IEC 60204-1)."""
    bar = tk.Frame(
        parent,
        bg=ISA_BG_CARD,
        highlightbackground=ISA_BORDER_CARD,
        highlightthickness=1,
        padx=8,
        pady=4,
    )
    bar.pack(fill="x", padx=6, pady=(4, 2))
    app.frm_top_header = bar

    left = tk.Frame(bar, bg=ISA_BG_CARD)
    left.pack(side="left", fill="y")
    tk.Label(
        left,
        text="ROBOT 6-DOF STM32H723",
        font=("Segoe UI", 10, "bold"),
        bg=ISA_BG_CARD,
        fg=ISA_TEXT_PRIMARY,
    ).pack(side="left")
    tk.Label(
        left,
        text=" · Deep-LQR V6 Encoder & Chống rung PA7",
        font=FONT_BODY,
        bg=ISA_BG_CARD,
        fg=ISA_TEXT_MUTED,
    ).pack(side="left", padx=(2, 10))

    # Các pill KPI nhỏ gọn (tự cập nhật từ 0x06 / 0xB1 / 0xB3)
    pills = tk.Frame(bar, bg=ISA_BG_CARD)
    pills.pack(side="left", fill="y")
    app.lbl_hdr_lqr_pill = _make_pill(pills, app.hdr_lqr_pill_var, bg=ISA_ACCENT_SOFT, fg=ISA_ACCENT)
    app.lbl_hdr_lqr_pill.pack(side="left", padx=2)
    app.lbl_hdr_wcet_pill = _make_pill(pills, app.hdr_wcet_pill_var, bg=ISA_BG_SURFACE, fg=ISA_TEAL)
    app.lbl_hdr_wcet_pill.pack(side="left", padx=2)
    app.lbl_hdr_vib_pill = _make_pill(pills, app.hdr_vib_pill_var, bg=ISA_BG_SURFACE, fg=ISA_TEXT_SECONDARY)
    app.lbl_hdr_vib_pill.pack(side="left", padx=2)

    # Cụm dừng an toàn bên phải: DỪNG LỆNH (Slate) + STOP KHẨN (Đỏ duy nhất IEC 60204-1)
    right = tk.Frame(bar, bg=ISA_BG_CARD)
    right.pack(side="right")

    app.btn_soft_stop_hdr = ttk.Button(
        right,
        text="DỪNG LỆNH",
        style="SoftStop.TButton",
        command=app.pause_or_cancel_motion,
    )
    app.btn_soft_stop_hdr.pack(side="left", padx=(0, 8))
    attach_tooltip(app.btn_soft_stop_hdr, "Tạm dừng / hủy dòng lệnh mềm, vẫn giữ phanh & ON/ENA.")

    stop_bezel = tk.Frame(right, bg=ISA_WARN_SOFT, padx=2, pady=2)
    stop_bezel.pack(side="left")
    app.btn_estop_hdr = tk.Button(
        stop_bezel,
        text="STOP KHẨN",
        font=("Segoe UI", 9, "bold"),
        bg=ISA_ALARM_RED,
        fg="#ffffff",
        activebackground=ISA_ALARM_DARK,
        activeforeground="#ffffff",
        relief="flat",
        bd=0,
        padx=12,
        pady=3,
        cursor="hand2",
        command=app.emergency_stop,
    )
    app.btn_estop_hdr.pack()
    attach_tooltip(app.btn_estop_hdr, "Dừng khẩn cấp (ESC): cắt phát xung ngay lập tức & khóa phanh PB14.")
    return bar


def build_quick_compose_row(app, body: tk.Frame, *, row: int = 2) -> tk.Frame:
    """Hàng Ghép chữ nhanh tiếng Việt từ tool_ghep_ki_tu\\new & nạp nhanh file du_lieu_test."""
    wrap = tk.Frame(body, bg=ISA_BG_SURFACE, highlightbackground=ISA_BORDER_CARD, highlightthickness=1, padx=4, pady=3)
    wrap.grid(row=row, column=0, columnspan=5, sticky="ew", pady=(4, 0))
    wrap.columnconfigure(1, weight=1)
    wrap.columnconfigure(3, weight=1)

    tk.Label(wrap, text="Ghép chữ:", font=FONT_CAP, bg=ISA_BG_SURFACE, fg=ISA_TEXT_SECONDARY).grid(
        row=0, column=0, sticky="w", padx=(0, 3)
    )
    app.ent_quick_text = ttk.Entry(wrap, textvariable=app.quick_compose_text_var, width=12)
    app.ent_quick_text.grid(row=0, column=1, sticky="ew", padx=(0, 3))
    app.ent_quick_text.bind("<Return>", lambda _e=None: app.compose_quick_vietnamese_text())

    app.btn_quick_compose = ttk.Button(
        wrap,
        text="Ghép & Nạp",
        style="Compact.TButton",
        command=app.compose_quick_vietnamese_text,
    )
    app.btn_quick_compose.grid(row=0, column=2, sticky="ew", padx=(0, 6))
    attach_tooltip(
        app.btn_quick_compose,
        f"Ghép chuỗi ký tự tiếng Việt trực tiếp từ {DEFAULT_LETTER_DIR} thành quỹ đạo D2 và kiểm tra IK.",
    )

    app.cmb_test_samples = ttk.Combobox(
        wrap,
        textvariable=app.test_sample_file_var,
        values=app._list_du_lieu_test_files(),
        width=13,
        state="readonly",
    )
    app.cmb_test_samples.grid(row=0, column=3, sticky="ew", padx=(0, 3))
    app.cmb_test_samples.bind("<<ComboboxSelected>>", lambda _e=None: app.load_selected_test_sample())

    app.btn_refresh_samples = ttk.Button(
        wrap,
        text="↻",
        width=2,
        style="Compact.TButton",
        command=app.refresh_test_samples_list,
    )
    app.btn_refresh_samples.grid(row=0, column=4, sticky="e")
    attach_tooltip(app.btn_refresh_samples, "Làm mới danh sách tệp mẫu trong du_lieu_test/.")
    return wrap


def build_tab_lqr_encoder(app, parent: tk.Misc) -> ttk.Frame:
    """Tab 2: Trung tâm Bộ điều khiển Deep-LQR V6 + LQI & Giám sát Encoder 0x30/0x31/0xB1."""
    tab = ttk.Frame(parent, style="App.TFrame", padding=(6, 6))
    tab.columnconfigure(0, weight=1)
    tab.rowconfigure(0, weight=0)
    tab.rowconfigure(1, weight=1)

    # --- Card 1: Cấu hình CMD 0x30 ---
    c1, b1 = _make_card(tab, "CẤU HÌNH BỘ ĐIỀU KHIỂN DEEP-LQR V6 + LQI ENCODER (CMD 0x30)", pad=(10, 6))
    c1.grid(row=0, column=0, sticky="ew", pady=(0, 6))
    b1.columnconfigure(0, weight=1)

    # Hàng 0: Chọn Mode + Gain tổng + Các nút thao tác
    r0 = tk.Frame(b1, bg=ISA_BG_CARD)
    r0.grid(row=0, column=0, sticky="ew", pady=(0, 6))
    r0.columnconfigure(1, weight=1)

    tk.Label(r0, text="Chế độ LQR:", font=FONT_BODY_B, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY).grid(
        row=0, column=0, sticky="w", padx=(0, 6)
    )
    app.cmb_lqr_mode = ttk.Combobox(
        r0,
        textvariable=app.lqr_mode_label_var,
        values=LQR_MODE_CHOICES,
        width=32,
        state="readonly",
    )
    app.cmb_lqr_mode.grid(row=0, column=1, sticky="ew", padx=(0, 12))
    app.cmb_lqr_mode.bind("<<ComboboxSelected>>", lambda _e=None: app.on_lqr_ui_changed())

    tk.Label(r0, text="Gain tổng:", font=FONT_BODY_B, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY).grid(
        row=0, column=2, sticky="w", padx=(0, 4)
    )
    app.ent_lqr_gain = ttk.Entry(r0, textvariable=app.lqr_gain_scale_var, width=7, justify="right", font=FONT_MONO)
    app.ent_lqr_gain.grid(row=0, column=3, sticky="w", padx=(0, 12))
    attach_tooltip(app.ent_lqr_gain, "Hệ số khuếch đại tổng [0.05 .. 4.0], mặc định 1.00.")

    app.btn_lqr_send = ttk.Button(r0, text="Gửi STM32 (0x30)", style="Primary.TButton", command=app.send_lqr_config)
    app.btn_lqr_send.grid(row=0, column=4, padx=(0, 4))

    app.btn_lqr_read = ttk.Button(r0, text="Đọc chẩn đoán (0x31)", style="Gon.TButton", command=app.request_lqr_diag)
    app.btn_lqr_read.grid(row=0, column=5, padx=(0, 4))

    app.btn_lqr_reset = ttk.Button(r0, text="Mặc định V6", style="Gon.TButton", command=app.reset_lqr_defaults)
    app.btn_lqr_reset.grid(row=0, column=6, padx=(0, 4))

    app.btn_lqr_compare = ttk.Button(
        r0,
        text="So sánh PD / LQR / Deep-LQR",
        style="Teal.TButton",
        command=app.open_lqr_comparison_window,
    )
    app.btn_lqr_compare.grid(row=0, column=7, padx=(0, 4))

    app.btn_lqr_live_plot = ttk.Button(
        r0,
        text="Đồ thị LQR Live",
        style="Gon.TButton",
        command=app.open_lqr_live_window,
    )
    app.btn_lqr_live_plot.grid(row=0, column=8)

    # Hàng 1: 8 cờ bitmask (lưới 2x4 đều nhau)
    r1 = tk.Frame(b1, bg=ISA_BG_SURFACE, highlightbackground=ISA_BORDER_CARD, highlightthickness=1, padx=8, pady=5)
    r1.grid(row=1, column=0, sticky="ew", pady=(0, 6))
    for ci in range(4):
        r1.columnconfigure(ci, weight=1, uniform="lqr_flg")

    flag_specs = (
        ("mlp", "MLP 30→96→96→6 (0x01)", 0, 0),
        ("torsion", "Bù xoắn 5 hộp số (0x02)", 0, 1),
        ("backlash", "Bù khe hở Backlash (0x04)", 0, 2),
        ("preview", "Dự báo Preview 2 bước (0x08)", 0, 3),
        ("enc_fb", "Phản hồi Encoder 4000 CPR (0x10)", 1, 0),
        ("notch", "Lọc Biquad Notch (0x20)", 1, 1),
        ("zvd", "Input Shaper ZVD/EI (0x40)", 1, 2),
        ("res_guard", "Chống cộng hưởng ResGuard (0x80)", 1, 3),
    )
    app.lqr_flag_checkbuttons = {}
    for key_f, label_f, rr, cc in flag_specs:
        chk = ttk.Checkbutton(
            r1,
            text=label_f,
            variable=app.lqr_flag_vars[key_f],
            style="Card.TCheckbutton",
            command=app.on_lqr_ui_changed,
        )
        chk.grid(row=rr, column=cc, sticky="w", padx=4, pady=2)
        app.lqr_flag_checkbuttons[key_f] = chk

    # Hàng 2: Hệ số Kp từng khớp K1..K6 (axis_kp_milli = Kp * 1000) + Auto poll
    r2 = tk.Frame(b1, bg=ISA_BG_CARD)
    r2.grid(row=2, column=0, sticky="ew")
    r2.columnconfigure(0, weight=0, minsize=120)
    for ci in range(1, 7):
        r2.columnconfigure(ci, weight=1, uniform="kp_col")
    r2.columnconfigure(7, weight=0)

    tk.Label(r2, text="Tỷ lệ Kp từng trục:", font=FONT_BODY_B, bg=ISA_BG_CARD, fg=ISA_TEXT_SECONDARY).grid(
        row=0, column=0, sticky="w", padx=(0, 6)
    )
    app.lqr_kp_entries = []
    for idx in range(6):
        cell = tk.Frame(r2, bg=ISA_BG_CARD)
        cell.grid(row=0, column=idx + 1, sticky="ew", padx=3)
        cell.columnconfigure(1, weight=1)
        tk.Label(cell, text=f"K{idx + 1}", font=FONT_BODY_B, bg=ISA_BG_CARD, fg=ISA_ACCENT).grid(
            row=0, column=0, sticky="w", padx=(0, 3)
        )
        ent = ttk.Entry(
            cell,
            textvariable=app.lqr_kp_vars[idx],
            width=6,
            justify="right",
            font=FONT_MONO,
        )
        ent.grid(row=0, column=1, sticky="ew")
        app.lqr_kp_entries.append(ent)

    app.chk_lqr_autopoll = ttk.Checkbutton(
        r2,
        text="Tự đọc 0x31/0x33 (4 Hz)",
        variable=app.lqr_autopoll_var,
        style="Card.TCheckbutton",
    )
    app.chk_lqr_autopoll.grid(row=0, column=7, sticky="e", padx=(10, 0))

    # --- Card 2: Giám sát thời gian thực RESP 0xB1 (128B) ---
    c2, b2 = _make_card(tab, "GIÁM SÁT THỜI GIAN THỰC LQR & SAI SỐ ENCODER (RESP 0xB1 · 128B)", pad=(10, 8))
    c2.grid(row=1, column=0, sticky="nsew")
    b2.columnconfigure(0, weight=1)

    kpi_row = tk.Frame(b2, bg=ISA_BG_CARD)
    kpi_row.grid(row=0, column=0, sticky="ew", pady=(0, 8))
    app.lbl_lqr_mcu_mode = _make_pill(kpi_row, app.lqr_diag_mode_var, bg=ISA_ACCENT_SOFT, fg=ISA_ACCENT)
    app.lbl_lqr_mcu_mode.pack(side="left", padx=(0, 6))
    app.lbl_lqr_wcet = _make_pill(kpi_row, app.lqr_diag_wcet_var, bg=ISA_READY_BG, fg=ISA_READY_GREEN)
    app.lbl_lqr_wcet.pack(side="left", padx=(0, 6))
    app.lbl_lqr_ticks = _make_pill(kpi_row, app.lqr_diag_ticks_var, bg=ISA_BG_SURFACE, fg=ISA_TEXT_SECONDARY)
    app.lbl_lqr_ticks.pack(side="left", padx=(0, 6))
    app.lbl_lqr_weights = _make_pill(kpi_row, app.lqr_weights_status_var, bg=ISA_READY_BG, fg=ISA_TEAL)
    app.lbl_lqr_weights.pack(side="left", padx=(0, 6))
    app.lbl_lqr_enc_rms = _make_pill(kpi_row, app.lqr_enc_rms_var, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY)
    app.lbl_lqr_enc_rms.pack(side="right")

    # Bảng 7 cột ngang K1..K6
    tbl = tk.Frame(b2, bg=ISA_BG_CARD)
    tbl.grid(row=1, column=0, sticky="nsew")
    tbl.columnconfigure(0, weight=0, minsize=155)
    for ci in range(1, 7):
        tbl.columnconfigure(ci, weight=1, uniform="lqr_tbl")

    tk.Label(tbl, text="Thông số / Khớp", font=FONT_BODY_B, bg=ISA_BG_SURFACE, fg=ISA_TEXT_SECONDARY, anchor="w", padx=6, pady=4).grid(
        row=0, column=0, sticky="ew", padx=1, pady=1
    )
    for j in range(6):
        tk.Label(
            tbl,
            text=f"Khớp K{j + 1}",
            font=FONT_BODY_B,
            bg=ISA_BG_SURFACE,
            fg=ISA_TEXT_PRIMARY,
            anchor="center",
            padx=4,
            pady=4,
        ).grid(row=0, column=j + 1, sticky="ew", padx=1, pady=1)

    row_specs = (
        ("tau", "Mô-men τ LQR (N·m)"),
        ("d_hat", "Nhiễu DOB d̂ (N·m)"),
        ("enc_err", "Sai số Encoder (°)"),
        ("w_trim", "Bù tốc w_trim (°/s)"),
        ("vib_rms", "Rung RMS (°)"),
    )
    app.lqr_diag_cells = {k: [] for k, _ in row_specs}
    for r_idx, (rk, rlabel) in enumerate(row_specs, start=1):
        tk.Label(
            tbl,
            text=rlabel,
            font=FONT_BODY_B,
            bg=ISA_BG_CARD,
            fg=ISA_TEXT_SECONDARY,
            anchor="w",
            padx=6,
            pady=5,
        ).grid(row=r_idx, column=0, sticky="ew", padx=1, pady=2)
        for j in range(6):
            cell_lbl = tk.Label(
                tbl,
                textvariable=app.lqr_diag_vars[rk][j],
                font=FONT_MONO_LG,
                bg=ISA_BG_SURFACE,
                fg=ISA_TEXT_PRIMARY,
                anchor="e",
                padx=8,
                pady=4,
                highlightthickness=1,
                highlightbackground="#e2e8f0",
            )
            cell_lbl.grid(row=r_idx, column=j + 1, sticky="ew", padx=2, pady=2)
            app.lqr_diag_cells[rk].append(cell_lbl)

    return tab


def build_tab_vibration_fft(app, parent: tk.Misc) -> ttk.Frame:
    """Tab 3: Chống rung PA7, Input Shaper (0x32/0x33/0xB3), Phổ FFT & Dải cộng hưởng Campbell."""
    tab = ttk.Frame(parent, style="App.TFrame", padding=(6, 6))
    tab.columnconfigure(0, weight=1, uniform="vib_half")
    tab.columnconfigure(1, weight=1, uniform="vib_half")
    tab.rowconfigure(0, weight=0)
    tab.rowconfigure(1, weight=1)

    # --- Card 1 (Full Width): Cấu hình PA7 & CMD 0x32 ---
    c1, b1 = _make_card(tab, "CHỐNG RUNG PA7 · INPUT SHAPER & BIQUAD NOTCH (CMD 0x32)", pad=(10, 6))
    c1.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 6))
    b1.columnconfigure(0, weight=1)

    # Hàng 0: Preset 1-click (Khử lắc K1, Khử ạc ạc K2-K3, PA7 Chuẩn...)
    p_row = tk.Frame(b1, bg=ISA_BG_CARD)
    p_row.grid(row=0, column=0, sticky="ew", pady=(0, 6))
    tk.Label(p_row, text="Preset nhanh:", font=FONT_BODY_B, bg=ISA_BG_CARD, fg=ISA_TEXT_SECONDARY).pack(
        side="left", padx=(0, 6)
    )
    app.vib_preset_buttons = {}
    for p_name, p_mode, p_flags, p_f1, p_z1, p_f2, p_z2, p_q in VIB_QUICK_PRESETS:
        sty = "Primary.TButton" if p_name.startswith("PA7") else "Compact.TButton"
        btn_p = ttk.Button(
            p_row,
            text=p_name,
            style=sty,
            command=lambda m=p_mode, fl=p_flags, f1=p_f1, z1=p_z1, f2=p_f2, z2=p_z2, q=p_q, nm=p_name: app.apply_vibration_preset(
                nm, m, fl, f1, z1, f2, z2, q
            ),
        )
        btn_p.pack(side="left", padx=2)
        app.vib_preset_buttons[p_name] = btn_p

    # Hàng 1: Mode + 4 Flags
    r1 = tk.Frame(b1, bg=ISA_BG_SURFACE, highlightbackground=ISA_BORDER_CARD, highlightthickness=1, padx=8, pady=5)
    r1.grid(row=1, column=0, sticky="ew", pady=(0, 6))
    r1.columnconfigure(1, weight=1)

    tk.Label(r1, text="Bộ lọc Shaper:", font=FONT_BODY_B, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY).grid(
        row=0, column=0, sticky="w", padx=(0, 6)
    )
    app.cmb_vib_mode = ttk.Combobox(
        r1,
        textvariable=app.vib_mode_label_var,
        values=VIB_MODE_CHOICES,
        width=22,
        state="readonly",
    )
    app.cmb_vib_mode.grid(row=0, column=1, sticky="ew", padx=(0, 10))
    app.cmb_vib_mode.bind("<<ComboboxSelected>>", lambda _e=None: app.on_vib_ui_changed())

    vflags = (
        ("notch", "Biquad Notch K1-K3", 2),
        ("shaper", "Input Shaper", 3),
        ("res_guard", "Chống cộng hưởng", 4),
        ("adaptive", "Thích nghi tư thế", 5),
    )
    app.vib_flag_checkbuttons = {}
    for fk, ft, col_i in vflags:
        chk = ttk.Checkbutton(
            r1,
            text=ft,
            variable=app.vib_flag_vars[fk],
            style="Card.TCheckbutton",
            command=app.on_vib_ui_changed,
        )
        chk.grid(row=0, column=col_i, sticky="w", padx=6)
        app.vib_flag_checkbuttons[fk] = chk

    # Hàng 2: fn1, zeta1, fn2, zeta2, Q + Nút lệnh
    r2 = tk.Frame(b1, bg=ISA_BG_CARD)
    r2.grid(row=2, column=0, sticky="ew")
    param_specs = (
        ("fn1 (Hz):", app.vib_fn1_var, 7),
        ("ζ1:", app.vib_zeta1_var, 6),
        ("fn2 (Hz):", app.vib_fn2_var, 7),
        ("ζ2:", app.vib_zeta2_var, 6),
        ("Notch Q:", app.vib_notch_q_var, 5),
    )
    col_c = 0
    for plbl, pvar, pw in param_specs:
        tk.Label(r2, text=plbl, font=FONT_BODY_B, bg=ISA_BG_CARD, fg=ISA_TEXT_SECONDARY).grid(
            row=0, column=col_c, sticky="w", padx=(0, 3)
        )
        col_c += 1
        ent = ttk.Entry(r2, textvariable=pvar, width=pw, justify="right", font=FONT_MONO)
        ent.grid(row=0, column=col_c, sticky="w", padx=(0, 8))
        col_c += 1

    r2.columnconfigure(col_c, weight=1)
    act_box = tk.Frame(r2, bg=ISA_BG_CARD)
    act_box.grid(row=0, column=col_c, sticky="e")

    app.btn_vib_send = ttk.Button(act_box, text="Gửi STM32 (0x32)", style="Primary.TButton", command=app.send_vib_config)
    app.btn_vib_send.pack(side="left", padx=2)
    app.btn_vib_read = ttk.Button(act_box, text="Đọc (0x33)", style="Gon.TButton", command=app.request_vib_diag)
    app.btn_vib_read.pack(side="left", padx=2)
    app.btn_vib_est = ttk.Button(act_box, text="Ước lượng tư thế", style="Gon.TButton", command=app.estimate_pose_vibration_freqs)
    app.btn_vib_est.pack(side="left", padx=2)
    app.btn_vib_fft = ttk.Button(act_box, text="Mở Phổ FFT & V(f)", style="Teal.TButton", command=app.open_vibration_fft_window)
    app.btn_vib_fft.pack(side="left", padx=(2, 0))

    # --- Card 2 (Bottom Left): Giám sát RESP 0xB3 & FFT thực ---
    c2, b2 = _make_card(tab, "GIÁM SÁT RUNG & PHỔ FFT THỜI GIAN THỰC (RESP 0xB3)", pad=(8, 6))
    c2.grid(row=1, column=0, sticky="nsew", padx=(0, 4))
    b2.columnconfigure(0, weight=1)

    vkpi = tk.Frame(b2, bg=ISA_BG_CARD)
    vkpi.grid(row=0, column=0, sticky="ew", pady=(0, 6))
    app.lbl_vib_mcu_mode = _make_pill(vkpi, app.vib_diag_mode_var, bg=ISA_ACCENT_SOFT, fg=ISA_ACCENT)
    app.lbl_vib_mcu_mode.pack(side="left", padx=(0, 4))
    app.lbl_vib_resguard = _make_pill(vkpi, app.vib_resguard_scale_var, bg=ISA_READY_BG, fg=ISA_READY_GREEN)
    app.lbl_vib_resguard.pack(side="left", padx=(0, 4))
    app.lbl_vib_dom = _make_pill(vkpi, app.vib_dom_peak_var, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY)
    app.lbl_vib_dom.pack(side="right")

    vtbl = tk.Frame(b2, bg=ISA_BG_CARD)
    vtbl.grid(row=1, column=0, sticky="nsew")
    vtbl.columnconfigure(0, weight=0, minsize=108)
    for ci in range(1, 7):
        vtbl.columnconfigure(ci, weight=1, uniform="vt_col")

    tk.Label(vtbl, text="Khớp", font=FONT_BODY_B, bg=ISA_BG_SURFACE, fg=ISA_TEXT_SECONDARY, anchor="w", padx=5, pady=3).grid(
        row=0, column=0, sticky="ew", padx=1, pady=1
    )
    for j in range(6):
        tk.Label(vtbl, text=f"K{j + 1}", font=FONT_BODY_B, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, pady=3).grid(
            row=0, column=j + 1, sticky="ew", padx=1, pady=1
        )

    app.vib_diag_cells = {"rms": [], "peak_hz": [], "state": []}
    for r_i, (vk, vtitle) in enumerate((("rms", "Rung RMS (°)"), ("peak_hz", "Đỉnh FFT (Hz)"), ("state", "Trạng thái")), start=1):
        tk.Label(vtbl, text=vtitle, font=FONT_BODY_B, bg=ISA_BG_CARD, fg=ISA_TEXT_SECONDARY, anchor="w", padx=5, pady=4).grid(
            row=r_i, column=0, sticky="ew", padx=1, pady=2
        )
        for j in range(6):
            lbl = tk.Label(
                vtbl,
                textvariable=app.vib_diag_vars[vk][j],
                font=FONT_MONO,
                bg=ISA_BG_SURFACE,
                fg=ISA_TEXT_PRIMARY,
                anchor="center" if vk == "state" else "e",
                padx=4,
                pady=4,
                highlightthickness=1,
                highlightbackground="#e2e8f0",
            )
            lbl.grid(row=r_i, column=j + 1, sticky="ew", padx=1, pady=2)
            app.vib_diag_cells[vk].append(lbl)

    # --- Card 3 (Bottom Right): Cảnh báo Dải vận tốc cộng hưởng Campbell ---
    c3, b3 = _make_card(tab, "CẢNH BÁO DẢI VẬN TỐC CỘNG HƯỞNG CAMPBELL (K1 / K2 / K3)", pad=(8, 6))
    c3.grid(row=1, column=1, sticky="nsew", padx=(4, 0))
    b3.columnconfigure(0, weight=1)
    b3.rowconfigure(1, weight=1)

    cr_top = tk.Frame(b3, bg=ISA_BG_CARD)
    cr_top.grid(row=0, column=0, sticky="ew", pady=(0, 5))
    app.lbl_res_badge = _make_pill(cr_top, app.res_warning_badge_var, bg=ISA_READY_BG, fg=ISA_READY_GREEN)
    app.lbl_res_badge.pack(side="left")

    app.btn_res_apply_feed = ttk.Button(
        cr_top,
        text="Áp dụng Feed an toàn",
        style="Compact.TButton",
        command=app.apply_safe_resonance_feed,
    )
    app.btn_res_apply_feed.pack(side="right", padx=(4, 0))
    app.btn_res_analyze = ttk.Button(
        cr_top,
        text="Phân tích quỹ đạo",
        style="Compact.TButton",
        command=app.run_trajectory_resonance_analysis,
    )
    app.btn_res_analyze.pack(side="right")

    app.txt_res_report = tk.Text(
        b3,
        height=7,
        wrap="word",
        font=("Consolas", 8),
        bg=ISA_BG_SURFACE,
        fg=ISA_TEXT_PRIMARY,
        relief="solid",
        bd=1,
        highlightthickness=0,
        padx=6,
        pady=4,
    )
    app.txt_res_report.grid(row=1, column=0, sticky="nsew")
    default_res_txt = (
        "Dải vận tốc cộng hưởng cần tránh (PA7 · 4000 PPR · thong_so_nhung_stm32.json):\n"
        "• K1 (lắc đế): tránh [2.02..3.51] °/s (đỉnh 2.81°/s) & [52.07..70.45] °/s | Khuyên dùng: 6.0..42.0 °/s\n"
        "• K2 (ạc ạc):  tránh [1.06..3.39] °/s (1.41/2.83°/s), [15.89..21.50] & [31.78..42.99] °/s | Khuyên: 4.5..15.0 °/s\n"
        "• K3 (ạc ạc):  tránh [1.01..3.23] °/s (1.34/2.69°/s), [11.12..15.05] (13.1°/s) & [19.73..30.10] (26.1°/s) | Khuyên: 4.0..11.0 °/s\n"
        "→ Bấm [TÍNH] quỹ đạo hoặc [Phân tích quỹ đạo] để kiểm tra tự động."
    )
    app.txt_res_report.insert("1.0", default_res_txt)
    app.txt_res_report.configure(state="disabled")
    return tab


def build_tab_charts_analysis(app, parent: tk.Misc) -> ttk.Frame:
    """Tab 4: Trung tâm Biểu đồ MATLAB Light 2D/3D + Data Cursor & Tóm tắt chỉ tiêu."""
    tab = ttk.Frame(parent, style="App.TFrame", padding=(6, 6))
    tab.columnconfigure(0, weight=1)
    tab.rowconfigure(0, weight=0)
    tab.rowconfigure(1, weight=1)

    c1, b1 = _make_card(tab, "BIỂU ĐỒ 2D / 3D CHUẨN MATLAB LIGHT & DATA CURSOR", pad=(10, 8))
    c1.grid(row=0, column=0, sticky="ew", pady=(0, 6))
    for ci in range(4):
        b1.columnconfigure(ci, weight=1, uniform="ch_btn")

    btn_specs = (
        ("Biểu đồ Tổng hợp (12 chế độ)", "Primary.TButton", app.open_charts_window, 0, 0),
        ("Mô phỏng 3D Robot (3 mô hình)", "Primary.TButton", app.open_3d_robot_window, 0, 1),
        ("Đồ thị Khớp riêng (K1..K6)", "Gon.TButton", app._open_views_joint_window, 0, 2),
        ("Đồ thị TCP (XYZ / RPY)", "Gon.TButton", app._open_views_cartesian_window, 0, 3),
        ("So sánh PD / LQR / Deep-LQR", "Teal.TButton", app.open_lqr_comparison_window, 1, 0),
        ("Giám sát LQR Live (τ / d̂ / Trim)", "Gon.TButton", app.open_lqr_live_window, 1, 1),
        ("Phổ FFT Dao động & Shaper V(f)", "Teal.TButton", app.open_vibration_fft_window, 1, 2),
        ("Mô phỏng Quỹ đạo 3D (Offline)", "Gon.TButton", app.simulate_trajectory, 1, 3),
    )
    app.analysis_launcher_buttons = {}
    for title_b, sty_b, cmd_b, rr, cc in btn_specs:
        b = ttk.Button(b1, text=title_b, style=sty_b, command=cmd_b)
        b.grid(row=rr, column=cc, sticky="ew", padx=4, pady=4)
        app.analysis_launcher_buttons[title_b] = b

    c2, b2 = _make_card(tab, "TỔNG HỢP CHỈ TIÊU QUỸ ĐẠO · LQR ENCODER · CHỐNG RUNG PA7", pad=(10, 8))
    c2.grid(row=1, column=0, sticky="nsew")
    b2.columnconfigure(0, weight=1, uniform="sum_col")
    b2.columnconfigure(1, weight=1, uniform="sum_col")

    summary_rows = (
        ("Quỹ đạo hiện hành", "traj_summary", 0, 0),
        ("Thời gian các pha (d1 / d2 / d3)", "phase_summary", 1, 0),
        ("Cảnh báo cộng hưởng Campbell", "res_summary", 2, 0),
        ("Chế độ LQR & WCET STM32", "lqr_summary", 0, 1),
        ("Đối chiếu RMSE (PD → LQR → Deep)", "cmp_summary", 1, 1),
        ("Chống rung PA7 & Đỉnh FFT", "vib_summary", 2, 1),
    )
    app.analysis_kpi_labels = {}
    for lbl_txt, key_s, rr, cc in summary_rows:
        box = tk.Frame(b2, bg=ISA_BG_SURFACE, highlightbackground=ISA_BORDER_CARD, highlightthickness=1, padx=8, pady=6)
        box.grid(row=rr, column=cc, sticky="nsew", padx=4, pady=4)
        tk.Label(box, text=lbl_txt, font=FONT_CAP, bg=ISA_BG_SURFACE, fg=ISA_TEXT_MUTED, anchor="w").pack(fill="x")
        val_lbl = tk.Label(
            box,
            textvariable=app.analysis_kpi_vars[key_s],
            font=FONT_MONO,
            bg=ISA_BG_SURFACE,
            fg=ISA_TEXT_PRIMARY,
            anchor="w",
            justify="left",
        )
        val_lbl.pack(fill="x", pady=(2, 0))
        app.analysis_kpi_labels[key_s] = val_lbl
    return tab
