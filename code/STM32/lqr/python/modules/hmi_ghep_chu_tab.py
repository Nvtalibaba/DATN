# -*- coding: utf-8 -*-
"""Tab 5 — Ghép chữ tiếng Việt chuẩn QĐ 31/2002/QĐ-BGDĐT cho `robot_control.py` (ISA-101 Light).

Thiết kế đồng bộ 100% phong cách ISA-101 Light của Tabs 1–4:
- Lazy-import Matplotlib & lõi `modules.ghep_chu` để không làm chậm cold-start `robot_control.py`.
- Không tạo file Excel tạm ra đĩa khi `Tạo & Xem` hoặc `Nạp vào Điều khiển & TÍNH`.
- Hỗ trợ đủ 29 chữ cái tiếng Việt + 5 dấu thanh + xuống dòng `\n`, kiểm tra đầu vào trực quan,
  cảnh báo vượt tầm với kèm gợi ý cỡ chữ `u_max`, vẽ nét mực mô phỏng + lưới ô li 0,5u + Roll/Pitch/Yaw.
"""
from __future__ import annotations

import math
import os
import tkinter as tk
from contextlib import suppress
from tkinter import filedialog, ttk
from typing import Any, Dict, Optional, Tuple

from modules import hmi_lqr_vib_panels as _hmi

SHEET_DISPLAY_CHOICES = ("Tự do", "A4 (297×210 mm)", "A3 (420×297 mm)")
_SHEET_LABEL_TO_CODE = {
    "Tự do": "FREE",
    "FREE": "FREE",
    "A4 (297×210 mm)": "A4",
    "A4": "A4",
    "A3 (420×297 mm)": "A3",
    "A3": "A3",
}


def _parse_float_opt(raw: str, name: str, lo: float, hi: float, *, allow_empty: bool = True, default: Optional[float] = None) -> Optional[float]:
    s = str(raw or "").strip().replace(",", ".")
    if not s:
        if allow_empty:
            return default
        raise ValueError(f"{name} không được để trống")
    try:
        v = float(s)
    except ValueError as exc:
        raise ValueError(f"{name} phải là số hợp lệ (nhận {raw!r})") from exc
    if not math.isfinite(v) or v < lo or v > hi:
        raise ValueError(f"{name} phải nằm trong [{lo:g}, {hi:g}] (nhận {v:g})")
    return v


def read_compose_params_from_app(app, *, override_text: Optional[str] = None) -> Dict[str, Any]:
    """Đọc & kiểm tra toàn bộ thông số ghép chữ hiện hành của Tab 5 (dùng chung cho Tab 5 & nút GHÉP ở Tab 1)."""
    raw_txt = override_text if override_text is not None else str(getattr(app, "gc_text_var", None).get() if hasattr(app, "gc_text_var") else "HOA")
    # Hỗ trợ nhập chuỗi nhiều dòng bằng '\n' hoặc Enter trong ô nhập
    chuoi = str(raw_txt or "").replace("\\n", "\n")

    u_mm = _parse_float_opt(
        app.gc_co_chu_var.get() if hasattr(app, "gc_co_chu_var") else "40",
        "Chiều cao chữ a/o (mm)",
        10.0,
        120.0,
        allow_empty=False,
    )
    he_so_rong = _parse_float_opt(
        app.gc_he_so_rong_var.get() if hasattr(app, "gc_he_so_rong_var") else "1.0",
        "Chiều rộng chữ (hệ số)",
        0.4,
        2.0,
        allow_empty=True,
        default=1.0,
    )
    kc_chu = _parse_float_opt(
        app.gc_kc_chu_var.get() if hasattr(app, "gc_kc_chu_var") else "",
        "Khoảng cách chữ (mm)",
        0.0,
        200.0,
        allow_empty=True,
        default=None,
    )
    kc_tu = _parse_float_opt(
        app.gc_kc_tu_var.get() if hasattr(app, "gc_kc_tu_var") else "",
        "Khoảng cách từ (mm)",
        0.0,
        300.0,
        allow_empty=True,
        default=None,
    )
    kc_dong = _parse_float_opt(
        app.gc_kc_dong_var.get() if hasattr(app, "gc_kc_dong_var") else "",
        "Khoảng cách dòng (mm)",
        10.0,
        500.0,
        allow_empty=True,
        default=None,
    )
    giay_x = _parse_float_opt(
        app.gc_giay_x_var.get() if hasattr(app, "gc_giay_x_var") else "400",
        "Tâm giấy X (mm)",
        150.0,
        650.0,
        allow_empty=True,
        default=400.0,
    )
    giay_y = _parse_float_opt(
        app.gc_giay_y_var.get() if hasattr(app, "gc_giay_y_var") else "0",
        "Tâm giấy Y (mm)",
        -350.0,
        350.0,
        allow_empty=True,
        default=0.0,
    )
    giay_z = _parse_float_opt(
        app.gc_giay_z_var.get() if hasattr(app, "gc_giay_z_var") else "0",
        "Mặt giấy Z (mm)",
        -150.0,
        250.0,
        allow_empty=True,
        default=0.0,
    )
    giay_yaw = _parse_float_opt(
        app.gc_giay_yaw_var.get() if hasattr(app, "gc_giay_yaw_var") else "0",
        "Xoay giấy Yaw (°)",
        -180.0,
        180.0,
        allow_empty=True,
        default=0.0,
    )
    sheet_lbl = str(app.gc_sheet_var.get() if hasattr(app, "gc_sheet_var") else "Tự do").strip()
    kho_giay = _SHEET_LABEL_TO_CODE.get(sheet_lbl, "FREE")
    do_dam_bat = bool(app.gc_do_dam_var.get()) if hasattr(app, "gc_do_dam_var") else True

    return {
        "chuoi": chuoi,
        "co_chu_mm": float(u_mm),
        "he_so_rong": float(he_so_rong if he_so_rong is not None else 1.0),
        "khoang_chu_mm": kc_chu,
        "khoang_tu_mm": kc_tu,
        "khoang_dong_mm": kc_dong,
        "vi_tri_giay": {
            "letter_center_robot_mm": [float(giay_x), float(giay_y)],
            "paper_z_robot_mm": float(giay_z),
            "paper_yaw_deg": float(giay_yaw),
            "kho_giay": kho_giay,
        },
        "do_dam_net_bat": do_dam_bat,
    }


def _sync_dh_from_app(app) -> None:
    """Đồng bộ d1 (lót đế) và d6 đang cấu hình trên Tab 1 vào `modules/thong_so_robot.py` trước khi giải IK."""
    with suppress(Exception):
        from modules import hmi_app_helpers as _hah

        pad_mm = float(getattr(app, "_last_valid_base_pad_mm", 0.0) or 0.0)
        d6_mm = float(app._active_d6_mm()) if callable(getattr(app, "_active_d6_mm", None)) else 258.0
        _hah._sync_dh_on_main_thread(pad_mm, d6_mm)


def build_tab_ghep_chu(app, parent):
    """Dựng Tab 5 — Ghép chữ tiếng Việt QĐ 31/2002 theo chuẩn ISA-101 Light."""
    cd = bool(getattr(app, "_compact_dpi", False))
    hi_dpi = float(getattr(app, "_dpi_scale", 1.0)) >= 1.35

    outer = ttk.Frame(parent, style="App.TFrame", padding=(4, 3) if cd else (6, 5))
    outer.columnconfigure(0, weight=39, minsize=395 if cd else 435)
    outer.columnconfigure(1, weight=61, minsize=540)
    outer.rowconfigure(0, weight=1)

    # Khởi tạo biến trạng thái Tab 5
    root = app.root
    app.gc_text_var = tk.StringVar(master=root, value="HOA")
    app.gc_co_chu_var = tk.StringVar(master=root, value="40")
    app.gc_he_so_rong_var = tk.StringVar(master=root, value="1.0")
    app.gc_kc_chu_var = tk.StringVar(master=root, value="")
    app.gc_kc_tu_var = tk.StringVar(master=root, value="")
    app.gc_kc_dong_var = tk.StringVar(master=root, value="")
    app.gc_giay_x_var = tk.StringVar(master=root, value="400")
    app.gc_giay_y_var = tk.StringVar(master=root, value="0")
    app.gc_giay_z_var = tk.StringVar(master=root, value="0")
    app.gc_giay_yaw_var = tk.StringVar(master=root, value="0")
    app.gc_sheet_var = tk.StringVar(master=root, value=SHEET_DISPLAY_CHOICES[0])
    app.gc_do_dam_var = tk.BooleanVar(master=root, value=True)
    app.gc_view_frame_var = tk.StringVar(master=root, value="reading")
    app.gc_verdict_var = tk.StringVar(master=root, value="Chưa tạo quỹ đạo — nhập chuỗi ký tự rồi bấm [Tạo & Xem].")
    app.gc_input_hint_var = tk.StringVar(master=root, value="Hỗ trợ 29 chữ cái tiếng Việt + 5 dấu thanh; dùng \\n để xuống dòng.")
    app._gc_last_quydao = None
    app._gc_fig = None
    app._gc_canvas = None
    app._gc_axes = None
    app._gc_adv_open = False

    # === CỘT TRÁI: THÔNG SỐ + VỊ TRÍ GIẤY THU GỌN + 3 NÚT HÀNH ĐỘNG + KẾT LUẬN & THÔNG TIN ===
    left_wrap, left = _hmi._wrap_auto_vscroll(outer, cd, pad=(0, 0), expand_row1=False)
    left_wrap.grid(row=0, column=0, sticky="nsew", padx=(0, 5 if cd else 7))
    left.columnconfigure(0, weight=1)

    card_pad = (7, 5) if cd else (9, 7)
    card_gap = (0, 5 if cd else 6)
    rh_in = 24 if hi_dpi else 26

    # Card 1: Thông số cơ bản QĐ 31/2002
    _, b_in = _hmi._make_card_at(left, "THÔNG SỐ GHÉP CHỮ (QĐ 31/2002/QĐ-BGDĐT)", 0, 0, "ew", 0, card_gap, pad=card_pad, compact=cd)
    b_in.columnconfigure(0, weight=0)
    b_in.columnconfigure(1, weight=1)

    app._gc_entries = {}
    fields_basic = (
        ("chuoi", "Chuỗi ký tự:", app.gc_text_var, "Nhập chữ cái/từ tiếng Việt (hoa/thường, 5 dấu thanh, dấu cách, dùng \\n để xuống dòng)."),
        ("co_chu", "Chiều cao a/o (mm):", app.gc_co_chu_var, "Chiều cao 1u của chữ a/o (10..120 mm, mặc định 40 mm; b/h/k/l/g/y tự nhân 2,5u)."),
        ("he_so_rong", "Chiều rộng (hệ số):", app.gc_he_so_rong_var, "Hệ số co giãn ngang chữ (0.4..2.0, mặc định 1.0 giữ đúng tỉ lệ chuẩn)."),
        ("kc_chu", "Khoảng cách chữ (mm):", app.gc_kc_chu_var, "Khe hở ngang giữa 2 chữ liền nhau (mm). Để trống = 0,3u."),
        ("kc_tu", "Khoảng cách từ (mm):", app.gc_kc_tu_var, "Khoảng cách giữa các từ cách bởi dấu cách (mm). Để trống = 1,0u."),
        ("kc_dong", "Khoảng cách dòng (mm):", app.gc_kc_dong_var, "Khoảng cách giữa các dòng kẻ chân (mm). Để trống = 5,0u."),
    )
    for r_i, (key, lbl_txt, var, tip) in enumerate(fields_basic):
        b_in.rowconfigure(r_i, minsize=rh_in)
        lbl = tk.Label(b_in, text=lbl_txt, font=_hmi.FONT_UI_SM_BOLD if cd else _hmi.FONT_UI_BOLD, bg=_hmi.ISA_BG_CARD, fg=_hmi.ISA_TEXT_SECONDARY, anchor="w")
        lbl.grid(row=r_i, column=0, sticky="w", padx=(0, 8), pady=1)
        ent = ttk.Entry(b_in, textvariable=var, width=18, font=_hmi.FONT_UI, exportselection=0)
        ent.grid(row=r_i, column=1, sticky="ew", pady=1)
        _hmi.attach_tooltip(lbl, tip)
        _hmi.attach_tooltip(ent, tip)
        app._gc_entries[key] = ent

    app.ent_gc_text = app._gc_entries["chuoi"]
    app.lbl_gc_input_hint = tk.Label(
        b_in,
        textvariable=app.gc_input_hint_var,
        font=_hmi.FONT_UI_SM,
        bg=_hmi.ISA_BG_CARD,
        fg=_hmi.ISA_TEXT_MUTED,
        anchor="w",
        justify="left",
        wraplength=360,
    )
    app.lbl_gc_input_hint.grid(row=len(fields_basic), column=0, columnspan=2, sticky="ew", pady=(3, 0))

    # Khung Vị trí giấy & Nét (thu gọn mặc định)
    adv_outer = tk.Frame(left, bg=_hmi.ISA_BG_CARD, highlightthickness=1, highlightbackground=_hmi.ISA_BORDER_CARD)
    adv_outer.grid(row=1, column=0, sticky="ew", pady=card_gap)
    adv_outer.columnconfigure(0, weight=1)
    adv_hdr = tk.Frame(adv_outer, bg=_hmi.ISA_BG_SURFACE)
    adv_hdr.grid(row=0, column=0, sticky="ew")
    adv_hdr.columnconfigure(0, weight=1)

    adv_body = tk.Frame(adv_outer, bg=_hmi.ISA_BG_CARD, padx=card_pad[0], pady=card_pad[1])
    adv_body.columnconfigure(1, weight=1)
    adv_body.columnconfigure(3, weight=1)

    def _fmt_adv_hdr(opened: bool) -> str:
        arrow = "▼" if opened else "▶"
        gx = str(app.gc_giay_x_var.get()).strip() or "400"
        gy = str(app.gc_giay_y_var.get()).strip() or "0"
        gz = str(app.gc_giay_z_var.get()).strip() or "0"
        gyaw = str(app.gc_giay_yaw_var.get()).strip() or "0"
        kg = _SHEET_LABEL_TO_CODE.get(str(app.gc_sheet_var.get() or "Tự do").strip(), "FREE")
        kg_s = "Tự do" if kg == "FREE" else kg
        return f"{arrow} VỊ TRÍ GIẤY & NÉT (X={gx}, Y={gy}, Z={gz}, Yaw={gyaw}°, {kg_s})"

    def _toggle_paper_adv():
        app._gc_adv_open = not bool(app._gc_adv_open)
        if app._gc_adv_open:
            adv_body.grid(row=1, column=0, sticky="ew")
        else:
            adv_body.grid_forget()
        app.btn_gc_toggle_adv.configure(text=_fmt_adv_hdr(app._gc_adv_open))
        with suppress(Exception):
            left_wrap._scroll_sync()

    app._gc_refresh_adv_hdr = lambda: app.btn_gc_toggle_adv.configure(text=_fmt_adv_hdr(bool(app._gc_adv_open)))

    app.btn_gc_toggle_adv = tk.Button(
        adv_hdr,
        text="▶ VỊ TRÍ GIẤY & NÉT (X=400, Y=0, Z=0, Yaw=0°, Tự do)",
        command=_toggle_paper_adv,
        font=_hmi.FONT_UI_SM_BOLD,
        bg=_hmi.ISA_BG_SURFACE,
        fg=_hmi.ISA_TEXT_PRIMARY,
        activebackground=_hmi.ISA_BG_BTN_HOVER,
        activeforeground=_hmi.ISA_TEXT_PRIMARY,
        relief="flat",
        bd=0,
        anchor="w",
        padx=8,
        pady=4,
        cursor="hand2",
    )
    app.btn_gc_toggle_adv.grid(row=0, column=0, sticky="ew")

    # 2 hàng lưới 4 cột cho Tâm giấy X/Y, Mặt giấy Z, Xoay giấy Yaw
    paper_grid = (
        (0, 0, "Tâm giấy X (mm):", app.gc_giay_x_var, "Tọa độ X tâm giấy trong hệ robot (150..650 mm, mặc định 400)."),
        (0, 2, "Tâm giấy Y (mm):", app.gc_giay_y_var, "Tọa độ Y tâm giấy trong hệ robot (-350..350 mm, mặc định 0)."),
        (1, 0, "Mặt giấy Z (mm):", app.gc_giay_z_var, "Cao độ mặt giấy Z trong hệ robot (-150..250 mm, mặc định 0)."),
        (1, 2, "Xoay Yaw (°):", app.gc_giay_yaw_var, "Góc xoay tờ giấy quanh trục Z robot (-180..180°, mặc định 0°)."),
    )
    for r_p, c_p, l_p, v_p, tip_p in paper_grid:
        lp = tk.Label(adv_body, text=l_p, font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_BG_CARD, fg=_hmi.ISA_TEXT_SECONDARY, anchor="w")
        lp.grid(row=r_p, column=c_p, sticky="w", padx=(0 if c_p == 0 else 8, 4), pady=2)
        ep = ttk.Entry(adv_body, textvariable=v_p, width=7, justify="center", font=_hmi.FONT_UI_SM, exportselection=0)
        ep.grid(row=r_p, column=c_p + 1, sticky="ew", pady=2)
        _hmi.attach_tooltip(lp, tip_p)
        _hmi.attach_tooltip(ep, tip_p)
        app._gc_entries[l_p] = ep

    tk.Label(adv_body, text="Khổ giấy:", font=_hmi.FONT_UI_SM_BOLD, bg=_hmi.ISA_BG_CARD, fg=_hmi.ISA_TEXT_SECONDARY, anchor="w").grid(row=2, column=0, sticky="w", padx=(0, 4), pady=(3, 1))
    app.cmb_gc_sheet = ttk.Combobox(adv_body, textvariable=app.gc_sheet_var, values=SHEET_DISPLAY_CHOICES, state="readonly", width=15)
    app.cmb_gc_sheet.grid(row=2, column=1, sticky="ew", pady=(3, 1))
    _hmi.attach_tooltip(app.cmb_gc_sheet, "Khổ giấy kiểm tra vùng viết: Tự do (không ép xuống dòng), A4 ngang (267×180 mm) hoặc A3 ngang (400×267 mm).")

    app.chk_gc_do_dam = _hmi.make_toggle_btn(
        adv_body,
        "Độ đậm nét",
        app.gc_do_dam_var,
        compact=True,
        text_on="● Độ đậm nét: BẬT",
        text_off="○ Độ đậm nét: TẮT",
        role_on="success",
        role_off="toggle_muted",
        tooltip="Chuẩn hóa độ ấn bút Z theo cỡ chữ (0,14u) để mọi chữ và dấu thanh có độ đậm đều như cùng 1 cây bút.",
    )
    app.chk_gc_do_dam.grid(row=2, column=2, columnspan=2, sticky="ew", padx=(8, 0), pady=(3, 1))

    # 3 nút hành động chính rõ ràng
    act_card = tk.Frame(left, bg=_hmi.ISA_BG_WINDOW)
    act_card.grid(row=2, column=0, sticky="ew", pady=card_gap)
    act_card.columnconfigure(0, weight=1, uniform="gc_act")
    act_card.columnconfigure(1, weight=1, uniform="gc_act")

    app.btn_gc_preview = _hmi.make_btn(
        act_card,
        "Tạo & Xem",
        lambda: on_compose_preview(app),
        role="primary",
        compact=cd,
        tooltip="Ghép quỹ đạo chữ trong RAM, giải IK 6-DOF, kiểm tra tầm với & vẽ xem trước ngay (0 ghi file tạm).",
    )
    app.btn_gc_preview.grid(row=0, column=0, sticky="ew", padx=(0, 3), pady=(0, 4), ipady=2)

    app.btn_gc_export_xlsx = _hmi.make_btn(
        act_card,
        "Xuất Excel (.xlsx)...",
        lambda: on_export_excel(app),
        role="neutral",
        compact=cd,
        tooltip="Lưu quỹ đạo đã ghép ra file .xlsx đúng chuẩn QUY_DAO 7 cột (x, y, z, rx, ry, rz, t) kèm kiểm đọc ngược.",
    )
    app.btn_gc_export_xlsx.grid(row=0, column=1, sticky="ew", padx=(3, 0), pady=(0, 4), ipady=2)

    app.btn_gc_load_and_compute = _hmi.make_btn(
        act_card,
        "Nạp vào Điều khiển & TÍNH",
        lambda: on_load_to_control_and_compute(app),
        role="success",
        compact=cd,
        tooltip="Chuyển thẳng quỹ đạo trong RAM sang Tab 1 (Điều khiển), tự chuyển Tab 1 và chạy [TÍNH] để sẵn sàng mô phỏng 3D hoặc chạy robot thật.",
    )
    app.btn_gc_load_and_compute.grid(row=1, column=0, columnspan=2, sticky="ew", ipady=3)

    # Khung Kết luận kiểm tra & Thông tin quỹ đạo
    _, b_kl = _hmi._make_card_at(left, "KẾT LUẬN KIỂM TRA & THÔNG TIN QUỸ ĐẠO", 3, 0, "nsew", 0, 0, pad=card_pad, compact=cd)
    left.rowconfigure(3, weight=1)
    b_kl.columnconfigure(0, weight=1)
    b_kl.rowconfigure(1, weight=1)

    app.lbl_gc_verdict = tk.Label(
        b_kl,
        textvariable=app.gc_verdict_var,
        font=_hmi.FONT_UI_SM_BOLD,
        bg=_hmi.ISA_BG_SURFACE,
        fg=_hmi.ISA_TEXT_PRIMARY,
        anchor="w",
        justify="left",
        wraplength=370,
        padx=7,
        pady=5,
        highlightthickness=1,
        highlightbackground=_hmi.ISA_BORDER_CARD,
    )
    app.lbl_gc_verdict.grid(row=0, column=0, sticky="ew", pady=(0, 5))

    app.txt_gc_info, app.scr_gc_info = _hmi._build_scrolled_view(
        b_kl,
        tk.Text,
        r=1,
        c=0,
        width=40,
        height=7 if not hi_dpi else 5,
        wrap="word",
        font=("Consolas", 8),
        bg=_hmi.ISA_BG_SURFACE,
        fg=_hmi.ISA_TEXT_PRIMARY,
        relief="flat",
        bd=0,
        highlightthickness=1,
        highlightbackground=_hmi.ISA_BG_BTN_HOVER,
        padx=6,
        pady=4,
        state="disabled",
    )
    app.txt_gc_info.tag_configure("ok", foreground=_hmi.ISA_READY_GREEN, font=("Consolas", 8, "bold"))
    app.txt_gc_info.tag_configure("warn", foreground=_hmi.ISA_ALARM_DARK, font=("Consolas", 8, "bold"))

    # === CỘT PHẢI: ĐỒ THỊ XEM TRƯỚC TRỰC TIẾP (LAZY MATPLOTLIB) ===
    def _build_plot_hdr(hdr):
        rb_rob = tk.Radiobutton(
            hdr,
            text="Hệ robot (X, Y)",
            value="robot",
            variable=app.gc_view_frame_var,
            command=lambda: _draw_preview(app),
            bg=_hmi.ISA_BG_SURFACE,
            fg=_hmi.ISA_TEXT_PRIMARY,
            activebackground=_hmi.ISA_BG_SURFACE,
            selectcolor=_hmi.ISA_BG_CARD,
            font=_hmi.FONT_UI_SM_BOLD,
            cursor="hand2",
        )
        rb_rob.pack(side="right", padx=(4, 6))
        rb_read = tk.Radiobutton(
            hdr,
            text="Hướng đọc trên giấy (ô li 0,5u)",
            value="reading",
            variable=app.gc_view_frame_var,
            command=lambda: _draw_preview(app),
            bg=_hmi.ISA_BG_SURFACE,
            fg=_hmi.ISA_TEXT_PRIMARY,
            activebackground=_hmi.ISA_BG_SURFACE,
            selectcolor=_hmi.ISA_BG_CARD,
            font=_hmi.FONT_UI_SM_BOLD,
            cursor="hand2",
        )
        rb_read.pack(side="right", padx=(6, 4))

    _, b_plot = _hmi._make_card_at(
        outer,
        "XEM TRƯỚC NÉT CHỮ, LƯỚI Ô LI & GÓC BÚT (ROLL / PITCH / YAW)",
        0,
        1,
        "nsew",
        0,
        0,
        pad=(5, 4),
        compact=cd,
        rows=((0, 1),),
        header_builder=_build_plot_hdr,
    )
    app._gc_plot_host = b_plot
    app._gc_plot_placeholder = tk.Label(
        b_plot,
        text="Nhập chuỗi chữ tiếng Việt bên trái rồi bấm [Tạo & Xem]\nđể xem đường nét mực mô phỏng, lưới ô li 0,5u và góc Roll/Pitch/Yaw.",
        font=_hmi.FONT_UI,
        bg=_hmi.ISA_BG_SURFACE,
        fg=_hmi.ISA_TEXT_MUTED,
        justify="center",
    )
    app._gc_plot_placeholder.grid(row=0, column=0, sticky="nsew")

    # Kiểm tra đầu vào trực quan ngay khi gõ & Enter để Tạo & Xem
    def _validate_live(_ev=None):
        raw_s = app.gc_text_var.get().replace("\\n", "\n")
        if not raw_s.strip():
            app.gc_input_hint_var.set("Hãy nhập ít nhất 1 chữ cái tiếng Việt (vd: HOA, VIỆT NAM).")
            app.lbl_gc_input_hint.configure(fg=_hmi.ISA_WARN_AMBER)
            return
        try:
            from modules.ghep_chu import ti_le_chu_viet as _tl

            ok, msg, _ = _tl.kiem_tra_chuoi_ky_tu(raw_s)
            if ok:
                n_ch = sum(1 for c in raw_s if not c.isspace())
                n_ln = len([ln for ln in raw_s.split("\n") if ln.strip()])
                app.gc_input_hint_var.set(f"✓ Hợp lệ: {n_ch} ký tự · {max(1, n_ln)} dòng (nhấn Enter hoặc bấm [Tạo & Xem]).")
                app.lbl_gc_input_hint.configure(fg=_hmi.ISA_READY_GREEN)
            else:
                app.gc_input_hint_var.set(f"⚠ {msg}")
                app.lbl_gc_input_hint.configure(fg=_hmi.ISA_ALARM_DARK)
        except Exception:
            pass

    app.ent_gc_text.bind("<KeyRelease>", _validate_live, add="+")
    app.ent_gc_text.bind("<Return>", lambda _e=None: on_compose_preview(app), add="+")
    for k_ent in ("co_chu", "he_so_rong", "kc_chu", "kc_tu", "kc_dong"):
        app._gc_entries[k_ent].bind("<Return>", lambda _e=None: on_compose_preview(app), add="+")

    # Gắn phương thức công khai lên app để test / gọi chéo gọn gàng
    app.ghep_chu_preview = lambda *, sync=True: on_compose_preview(app, sync=sync)
    app.ghep_chu_load_and_compute = lambda *, sync=True: on_load_to_control_and_compute(app, sync=sync)
    app.ghep_chu_export_excel = lambda path=None: on_export_excel(app, dest_path=path)

    return outer


def _ensure_matplotlib_canvas(app):
    """Khởi tạo Figure/Canvas Matplotlib theo kiểu lười (chỉ tạo khi vẽ lần đầu -> không chậm startup)."""
    if getattr(app, "_gc_canvas", None) is not None:
        return app._gc_fig, app._gc_canvas, app._gc_axes
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    from matplotlib.figure import Figure

    if getattr(app, "_gc_plot_placeholder", None) is not None:
        with suppress(Exception):
            app._gc_plot_placeholder.destroy()
        app._gc_plot_placeholder = None

    fig = Figure(figsize=(7.4, 5.8), dpi=96, facecolor="#ffffff")
    gs = fig.add_gridspec(2, 3, height_ratios=[2.15, 1.0], hspace=0.40, wspace=0.28)
    ax_path = fig.add_subplot(gs[0, :])
    ax_r = fig.add_subplot(gs[1, 0])
    ax_p = fig.add_subplot(gs[1, 1])
    ax_y = fig.add_subplot(gs[1, 2])
    fig.subplots_adjust(left=0.075, right=0.80, top=0.92, bottom=0.09)

    canvas = FigureCanvasTkAgg(fig, master=app._gc_plot_host)
    canvas.get_tk_widget().grid(row=0, column=0, sticky="nsew")
    app._gc_fig = fig
    app._gc_canvas = canvas
    app._gc_axes = (ax_path, ax_r, ax_p, ax_y)
    return fig, canvas, app._gc_axes


def _update_info_and_verdict(app, qd) -> None:
    meta = qd.meta or {}
    tl = meta.get("ti_le_chu_viet") or {}
    ik = meta.get("ik") or {}
    tv = meta.get("tam_voi_robot") or {}
    vua_ik = bool(meta.get("vua_tam_voi_va_ik", False))
    vua_giay = bool(tl.get("vua_giay", True))
    cb_tv = tl.get("canh_bao_tam_voi")
    cb_giay = tl.get("canh_bao_kho_giay")

    blk = tl.get("block_box_read_mm") or [0.0, 0.0, 0.0, 0.0]
    w_mm = max(0.0, float(blk[2]) - float(blk[0]))
    h_mm = max(0.0, float(blk[3]) - float(blk[1]))
    n_chars = len(tl.get("char_records") or [])
    n_lines = max(1, len(tl.get("baselines_read_y_mm") or []))
    t_dur = float(qd.t_s[-1] - qd.t_s[0]) if len(qd.t_s) >= 2 else 0.0

    # Cập nhật khung Kết luận
    if vua_ik and vua_giay:
        app.gc_verdict_var.set(
            f"✓ ĐẠT: {n_chars} ký tự ({w_mm:.1f}×{h_mm:.1f} mm) · IK 6-DOF hợp lệ 100% (dự trữ khớp {ik.get('q_min_margin_deg', 0):.1f}°). Sẵn sàng nạp sang Điều khiển!"
        )
        app.lbl_gc_verdict.configure(bg="#dcfce7", fg="#14532d", highlightbackground="#86efac")
    else:
        warns = []
        if cb_tv and cb_tv.get("thong_bao"):
            warns.append(str(cb_tv["thong_bao"]))
        elif not vua_ik:
            warns.append(f"Lỗi IK ({ik.get('status')}: {ik.get('failed_count', 0)} điểm lỗi, {ik.get('jump_count', 0)} nhảy nhánh).")
        if cb_giay and cb_giay.get("thong_bao"):
            warns.append(str(cb_giay["thong_bao"]))
        app.gc_verdict_var.set("⚠ CẢNH BÁO: " + " | ".join(warns))
        app.lbl_gc_verdict.configure(bg="#fee2e2", fg="#991b1b", highlightbackground="#fca5a5")

    # Cập nhật hộp Thông tin quỹ đạo
    dh_d = (ik.get("dh") or {}).get("d_mm") or [134, 0, 0, 373, 0, 258]
    dd = meta.get("do_dam_net") or {}
    lines = [
        f"Chuỗi ký tự   : {meta.get('chuoi', '')!r}",
        f"Số ký tự/dòng : {n_chars} ký tự · {n_lines} dòng · {len(qd)} điểm nút",
        f"Vùng viết     : {w_mm:.1f} × {h_mm:.1f} mm  (1u = {tl.get('u_mm', 40.0):g} mm, ô li = {tl.get('o_li_mm', 20.0):g} mm)",
        f"Khoảng cách   : chữ={meta.get('khoang_chu_mm', 0):.1f} · từ={meta.get('khoang_tu_mm', 0):.1f} · dòng={meta.get('khoang_dong_mm', 0):.1f} mm",
        f"Thời gian gốc : {t_dur:.2f} s  (tạo trong RAM: {meta.get('thoi_gian_tao_s', 0)*1000:.0f} ms)",
        f"Tầm với robot : R_3D max = {tv.get('r_3d_max_mm', 0):.1f} / {tv.get('r_tcp_max_gioi_han_mm', 0):.1f} mm | Z = [{tv.get('z_min_mm', 0):.2f}, {tv.get('z_max_mm', 0):.2f}] mm",
        f"Trạng thái IK : {ik.get('status', '—')} (lỗi={ik.get('failed_count', 0)}, nhảy nhánh={ik.get('jump_count', 0)}, d6={dh_d[5]:g} mm)",
        f"Độ đậm nét    : {'BẬT (mục tiêu ' + str(dd.get('be_rong_dich_mm', '—')) + ' mm)' if dd.get('bat') else 'TẮT'}",
    ]
    if cb_tv and cb_tv.get("u_max_vua_tam_voi_mm"):
        lines.append(f"Gợi ý cỡ chữ  : u_max vừa tầm với = {cb_tv['u_max_vua_tam_voi_mm']:.1f} mm ({cb_tv.get('de_xuat_chia_dong', '')})")

    txt = app.txt_gc_info
    txt.configure(state="normal")
    txt.delete("1.0", "end")
    txt.insert("1.0", "\n".join(lines))
    txt.configure(state="disabled")


def _draw_preview(app) -> None:
    """Vẽ nét mực mô phỏng + đường nét xử lý + đường nhấc bút + lưới ô li 0,5u + Roll/Pitch/Yaw."""
    qd = getattr(app, "_gc_last_quydao", None)
    if qd is None:
        return
    import numpy as np
    from matplotlib.collections import LineCollection
    from matplotlib.patches import Rectangle

    fig, canvas, (ax, ax_r, ax_p, ax_y) = _ensure_matplotlib_canvas(app)
    for a in (ax, ax_r, ax_p, ax_y):
        a.clear()
        a.grid(True, linestyle=":", alpha=0.45)

    meta = qd.meta or {}
    tl_meta = meta.get("ti_le_chu_viet") or {}
    is_reading = str(app.gc_view_frame_var.get() or "reading") == "reading"

    t_rp = tl_meta.get("T_robot_paper") or {}
    R_rp = np.asarray(t_rp["R"], dtype=np.float64) if "R" in t_rp else None
    t_rp_v = np.asarray(t_rp["t_mm"], dtype=np.float64) if "t_mm" in t_rp else None

    def _tx(xyz_arr: np.ndarray) -> np.ndarray:
        if is_reading and R_rp is not None and t_rp_v is not None:
            return ((xyz_arr - t_rp_v[None, :]) @ R_rp)[:, :2]
        return xyz_arr[:, :2]

    n_xy = _tx(qd.xyz_mm)
    pd_n = np.asarray(qd.but_xuong, dtype=bool)
    w_ink = np.asarray(meta.get("width_ink_mm"), dtype=np.float64) if meta.get("width_ink_mm") is not None else None

    # 1) Bề rộng nét mực mô phỏng + đường nét xử lý
    on_seg = pd_n[:-1] & pd_n[1:]
    if np.any(on_seg):
        segs = np.stack([n_xy[:-1][on_seg], n_xy[1:][on_seg]], axis=1)
        if w_ink is not None and len(w_ink) == len(n_xy):
            w_seg = 0.5 * (w_ink[:-1][on_seg] + w_ink[1:][on_seg])
            lw_ink = np.clip(w_seg * 1.25, 2.2, 14.0)
            ax.add_collection(LineCollection(segs, colors="#93c5fd", linewidths=lw_ink, alpha=0.50, zorder=1))
            ax.plot([], [], color="#93c5fd", linewidth=5.5, alpha=0.55, label="Bề rộng mực mô phỏng")
        ax.add_collection(LineCollection(segs, colors="#1d4ed8", linewidths=1.8, alpha=0.95, zorder=2))
        ax.plot([], [], color="#1d4ed8", linewidth=1.8, label="Đường nét xử lý")

    # 2) Đường nhấc bút nét đứt
    n_pts = len(n_xy)
    idx = 0
    lbl_air = False
    while idx < n_pts:
        st = bool(pd_n[idx])
        j = idx + 1
        while j < n_pts and bool(pd_n[j]) == st:
            j += 1
        if not st:
            s0 = max(0, idx - 1)
            e0 = min(n_pts, j + 1)
            if e0 - s0 >= 2:
                ax.plot(
                    n_xy[s0:e0, 0],
                    n_xy[s0:e0, 1],
                    color="#d97706",
                    linewidth=0.9,
                    linestyle="--",
                    alpha=0.75,
                    zorder=2,
                    label="Nhấc bút" if not lbl_air else None,
                )
                lbl_air = True
        idx = j

    ax.scatter([n_xy[0, 0]], [n_xy[0, 1]], color="#15803d", s=38, zorder=5, label="Đầu")
    ax.scatter([n_xy[-1, 0]], [n_xy[-1, 1]], color="#dc2626", marker="x", s=44, zorder=5, label="Cuối")

    # 3) Lưới ô li 0,5u & khung khổ giấy khi vẽ theo hướng đọc trên giấy
    if is_reading and tl_meta.get("bat"):
        u_mm = float(tl_meta.get("u_mm", 40.0))
        o_li = float(tl_meta.get("o_li_mm", 0.5 * u_mm))
        blk = tl_meta.get("block_box_read_mm") or [
            float(n_xy[:, 0].min()), float(n_xy[:, 1].min()),
            float(n_xy[:, 0].max()), float(n_xy[:, 1].max()),
        ]
        bx0, by0, bx1, by1 = (float(v) for v in blk)
        baselines_r = [float(y) for y in (tl_meta.get("baselines_read_y_mm") or [])]
        has_desc = any(
            float(r.get("muc_tieu_y_bot_u", 0.0)) < -1e-6 for r in (tl_meta.get("char_records") or [])
        ) or (bool(baselines_r) and by1 > max(baselines_r) + 0.15 * u_mm)

        x_lo = bx0 - max(0.35 * u_mm, 8.0)
        x_hi = bx1 + max(0.90 * u_mm, 22.0)
        x_lbl = bx1 + max(0.12 * u_mm, 3.5)

        if o_li > 1e-6:
            gx = np.arange(math.floor(x_lo / o_li) * o_li, x_hi + 0.25 * o_li, o_li)
            for xv in gx:
                if x_lo - 1e-6 <= xv <= x_hi + 1e-6:
                    ax.axvline(float(xv), color="#cbd5e1", linewidth=0.6, alpha=0.72, zorder=0)

        h_cao_u = float(tl_meta.get("he_so_chu_cao_u", 2.5))
        duong_u = sorted(set(list(tl_meta.get("cac_duong_luoi_u") or [-1.5, -1.0, 0.0, 1.0, 1.25, 1.5, 2.0, 2.5]) + [-0.5, 0.5]))
        if not has_desc:
            duong_u = [lv for lv in duong_u if float(lv) >= -0.5 - 1e-6]
        lbl_moc = {round(1.0 - h_cao_u, 4), -1.0, 0.0, 1.0, 1.5, 2.0, round(h_cao_u, 4)}

        for b_idx, y_base in enumerate(baselines_r):
            for lv in duong_u:
                lv_f = float(lv)
                y_lv = float(y_base) - lv_f * u_mm
                is_base = abs(lv_f) < 1e-9
                is_1u = abs(lv_f - 1.0) < 1e-9
                is_25u = abs(lv_f - h_cao_u) < 1e-6
                is_half = abs((lv_f / 0.5) - round(lv_f / 0.5)) < 1e-6
                if is_base:
                    col_l, lw_l, ls_l, alp = "#1d4ed8", 1.5, "-", 0.90
                elif is_1u:
                    col_l, lw_l, ls_l, alp = "#2563eb", 1.15, "-", 0.85
                elif is_25u:
                    col_l, lw_l, ls_l, alp = "#15803d", 1.15, "-", 0.85
                elif is_half:
                    col_l, lw_l, ls_l, alp = "#93c5fd", 0.70, "-", 0.75
                else:
                    col_l, lw_l, ls_l, alp = "#d97706", 0.75, "--", 0.80
                ax.axhline(y_lv, color=col_l, linewidth=lw_l, linestyle=ls_l, alpha=alp, zorder=0)
                if b_idx == 0 and any(abs(lv_f - m) < 1e-6 for m in lbl_moc):
                    lbl_lv = "0" if is_base else f"{lv_f:g}u"
                    ax.text(x_lbl, y_lv, f" {lbl_lv}", fontsize=6.8, fontweight="bold" if (is_base or is_1u or is_25u) else "normal", color=col_l, va="center", ha="left")

        y_top = min(by0, (min(baselines_r) - h_cao_u * u_mm) if baselines_r else by0) - 0.25 * u_mm
        y_bot = (max(by1, (max(baselines_r) + (h_cao_u - 1.0) * u_mm) if baselines_r else by1) + 0.25 * u_mm) if has_desc else (max(by1, max(baselines_r) if baselines_r else by1) + 0.45 * u_mm)

        kg_cur = str(tl_meta.get("kho_giay") or "FREE").upper()
        vv = tl_meta.get("vung_viet_mm")
        if kg_cur in ("A4", "A3") and isinstance(vv, (list, tuple)) and len(vv) == 2:
            vw, vh = float(vv[0]), float(vv[1])
            rect = Rectangle(
                (-0.5 * vw, -0.5 * vh),
                vw,
                vh,
                fill=False,
                edgecolor="#15803d" if tl_meta.get("vua_giay", True) else "#dc2626",
                linewidth=1.2,
                linestyle="--",
                zorder=1,
                label=f"Khổ {kg_cur} ({vw:.0f}×{vh:.0f})",
            )
            ax.add_patch(rect)

        ax.set_aspect("equal", adjustable="box")
        ax.set_xlim(x_lo, x_hi)
        ax.set_ylim(y_bot, y_top)
        ax.set_xlabel("X đọc trên giấy (mm)", fontsize=8)
        ax.set_ylabel("Y trên giấy (mm)", fontsize=8)
        ax.set_title(
            f"Chữ '{str(meta.get('chuoi', '')).replace(chr(10), ' / ')}' — QĐ 31/2002 (1u={u_mm:g} mm, ô li={o_li:g} mm)",
            fontsize=9.2,
            fontweight="bold",
        )
    else:
        x0_r, x1_r = float(n_xy[:, 0].min()), float(n_xy[:, 0].max())
        y0_r, y1_r = float(n_xy[:, 1].min()), float(n_xy[:, 1].max())
        pad_x = max(0.10 * max(x1_r - x0_r, 1.0), 10.0)
        pad_y = max(0.10 * max(y1_r - y0_r, 1.0), 10.0)
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlim(x0_r - pad_x, x1_r + pad_x)
        ax.set_ylim(y0_r - pad_y, y1_r + pad_y)
        ax.set_xlabel("X robot (mm)", fontsize=8)
        ax.set_ylabel("Y robot (mm)", fontsize=8)
        ax.set_title(f"Chữ '{str(meta.get('chuoi', '')).replace(chr(10), ' / ')}' — Hệ tọa độ robot (X, Y)", fontsize=9.2, fontweight="bold")

    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=7.2, borderaxespad=0.0, framealpha=0.9)
    ax.tick_params(labelsize=7.8)

    # 4) 3 đồ thị nhỏ Roll (Rx), Pitch (Ry), Yaw (Rz) theo chiều dài cung s (mm)
    s_arc = np.asarray(meta.get("s_arc_mm"), dtype=np.float64) if meta.get("s_arc_mm") is not None else np.arange(len(qd), dtype=np.float64)
    for title_r, col_i, axis_r, col_c in (
        ("Roll Rx (°)", 0, ax_r, "#1d4ed8"),
        ("Pitch Ry (°)", 1, ax_p, "#15803d"),
        ("Yaw Rz (°)", 2, ax_y, "#c2410c"),
    ):
        axis_r.plot(s_arc, qd.rpy_deg[:, col_i], color="#cbd5e1", linewidth=0.8, zorder=1)
        if np.any(pd_n):
            axis_r.scatter(s_arc[pd_n], qd.rpy_deg[pd_n, col_i], color=col_c, s=5, alpha=0.85, zorder=2)
        axis_r.set_title(title_r, fontsize=8.3, fontweight="bold")
        axis_r.set_xlabel("Cung s (mm)", fontsize=7.5)
        axis_r.tick_params(labelsize=7.3)

    canvas.draw_idle()


def on_compose_preview(app, *, sync: bool = True) -> Optional[Any]:
    """Ghép quỹ đạo chữ trong RAM, kiểm IK/tầm với và vẽ xem trước ngay trên Tab 5."""
    del sync
    try:
        params = read_compose_params_from_app(app)
        _sync_dh_from_app(app)
        from modules.ghep_chu.ti_le_chu_viet import tao_quy_dao_ti_le_chu_viet

        qd = tao_quy_dao_ti_le_chu_viet(**params)
    except Exception as exc:
        app.gc_verdict_var.set(f"⚠ LỖI GHÉP CHỮ: {exc}")
        app.lbl_gc_verdict.configure(bg="#fee2e2", fg="#991b1b", highlightbackground="#fca5a5")
        app._log(f"LỖI GHÉP CHỮ: {exc}", "GHÉP CHỮ")
        return None

    app._gc_last_quydao = qd
    if callable(getattr(app, "_gc_refresh_adv_hdr", None)):
        with suppress(Exception):
            app._gc_refresh_adv_hdr()
    _update_info_and_verdict(app, qd)
    _draw_preview(app)
    tl = (qd.meta or {}).get("ti_le_chu_viet") or {}
    blk = tl.get("block_box_read_mm") or [0, 0, 0, 0]
    app._log(
        f"Đã tạo xem trước '{params['chuoi']}': {len(qd)} điểm · {blk[2]-blk[0]:.1f}×{blk[3]-blk[1]:.1f} mm · "
        f"IK={'ĐẠT' if qd.meta.get('vua_tam_voi_va_ik') else 'CẢNH BÁO'}",
        "GHÉP CHỮ",
    )
    return qd


def on_load_to_control_and_compute(app, *, sync: Optional[bool] = None) -> bool:
    """Chuyển thẳng quỹ đạo đã ghép trong RAM sang Tab 1, tự chuyển Tab 1 và chạy [TÍNH] (0 file Excel tạm)."""
    if app._is_motion_busy():
        app._log("Không thể nạp quỹ đạo ghép chữ khi robot đang chạy hoặc đang tạm dừng", "GHÉP CHỮ")
        return False
    qd = on_compose_preview(app)
    if qd is None:
        return False
    if not qd.meta.get("vua_tam_voi_va_ik", False):
        app._log("CẢNH BÁO: Quỹ đạo vượt tầm với / IK robot — hãy giảm chiều cao chữ a/o (u) hoặc chia dòng trước khi nạp!", "GHÉP CHỮ")
        return False

    raw_d2 = qd.to_raw_d2()
    chuoi_lbl = str((qd.meta or {}).get("chuoi", "")).replace("\n", " / ")
    u_mm = float((qd.meta or {}).get("co_chu_mm", 40.0))

    # Đồng bộ ô text Tab 1 và chuyển thẳng về Tab 1
    if hasattr(app, "quick_compose_text_var"):
        app.quick_compose_text_var.set(chuoi_lbl)
    if hasattr(app, "notebook") and hasattr(app, "tab_control"):
        with suppress(Exception):
            app.notebook.select(app.tab_control)

    from modules import hmi_app_helpers as _hah

    def _after_validate(ok_chk: bool) -> None:
        if ok_chk:
            app.compute_trajectory(sync=sync)

    res = _hah._run_load_and_validate_d2(
        app,
        label=f"Đang nạp '{chuoi_lbl[:16]}'",
        tag="GHÉP CHỮ",
        load_fn=lambda: raw_d2,
        path_val=f"<Ghép chữ QĐ31: {chuoi_lbl} (u={u_mm:g}mm)>",
        log_loaded_fn=lambda r: f"Đã nạp quỹ đạo ghép chữ '{chuoi_lbl}' ({len(r['P'])} điểm, u={u_mm:g} mm) từ RAM sang Điều khiển",
        err_prefix=f"LỖI nạp '{chuoi_lbl}'",
        err_ctx="nạp quỹ đạo ghép chữ",
        sync=sync,
        on_done=_after_validate,
        return_chk_ok=True,
    )
    return bool(res)


def on_export_excel(app, *, dest_path: Optional[str] = None) -> Optional[Dict[str, Any]]:
    """Xuất quỹ đạo hiện tại ra file .xlsx chuẩn QUY_DAO 7 cột (kèm kiểm đọc ngược)."""
    qd = getattr(app, "_gc_last_quydao", None)
    if qd is None:
        qd = on_compose_preview(app)
        if qd is None:
            return None

    out_fp = dest_path
    if not out_fp:
        chuoi_raw = str((qd.meta or {}).get("chuoi", "chu")).strip().replace("\n", "_")
        safe_stem = "".join(c if c.isalnum() or c in ("_", "-") else "_" for c in chuoi_raw)[:28] or "quy_dao"
        u_mm = int(round(float((qd.meta or {}).get("co_chu_mm", 40.0))))
        out_fp = filedialog.asksaveasfilename(
            parent=app.root,
            title="Xuất quỹ đạo Excel (.xlsx — chuẩn QUY_DAO 7 cột)",
            initialfile=f"ghep_{safe_stem}_u{u_mm}.xlsx",
            defaultextension=".xlsx",
            filetypes=[("Excel Workbook", "*.xlsx")],
        )
        if not out_fp:
            return None

    try:
        from modules.ghep_chu.xuat_excel import ghi_xlsx_quydao

        chk = ghi_xlsx_quydao(qd, out_fp)
        app._log(
            f"Đã xuất Excel QUY_DAO 7 cột: {os.path.basename(out_fp)} ({chk['rows']} dòng · kiểm đọc ngược ĐẠT, lệch≤{max(chk['max_xyz_mm'], chk['max_rpy_deg']):.1e})",
            "GHÉP CHỮ",
        )
        return chk
    except Exception as exc:
        app._log(f"LỖI xuất Excel: {exc}", "GHÉP CHỮ")
        return None


__all__ = [
    "SHEET_DISPLAY_CHOICES",
    "read_compose_params_from_app",
    "build_tab_ghep_chu",
    "on_compose_preview",
    "on_load_to_control_and_compute",
    "on_export_excel",
]
