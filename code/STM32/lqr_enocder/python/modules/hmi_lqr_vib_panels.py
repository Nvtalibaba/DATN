# -*- coding: utf-8 -*-
"""Các cụm giao diện chuyên sâu ISA-101 Light (Segoe UI 10pt, 0 import nặng) cho Robot 6-DOF STM32H723."""
import math
import os
import sys
import time
from modules.thong_so_robot import LazyMod as _LazyMod, suppress
re, tk, ttk = _LazyMod("re"), _LazyMod("tkinter"), _LazyMod("tkinter.ttk")
# HMI v2.0 Design System Tokens — Modern Industrial Dashboard ISA-101 Light (đúng 12 hex, tương phản rõ)
ISA_BG_WINDOW = ISA_BG_APP = "#f1f5f9"
ISA_BG_CARD = "#ffffff"
ISA_BG_SURFACE = "#f8fafc"
ISA_BG_BTN_HOVER = ISA_ACCENT_SOFT = "#e2e8f0"
ISA_BORDER_CARD = ISA_BORDER_INPUT = "#cbd5e1"
ISA_TEXT_PRIMARY, ISA_TEXT_SECONDARY, ISA_TEXT_MUTED, ISA_OFF_GRAY = "#0f172a", "#334155", "#4b5563", "#4b5563"
ISA_ACCENT = ISA_ACCENT_DARK = "#334155"
ISA_READY_GREEN, ISA_READY_SOFT, ISA_READY_BG = "#15803d", "#f1f5f9", "#f1f5f9"
ISA_WARN_AMBER, ISA_WARN_SOFT, ISA_WARN_BG = "#c2410c", "#fef3c7", "#fef3c7"
ISA_ALARM_RED, ISA_ALARM_DARK, ISA_ALARM_SOFT = "#dc2626", "#c2410c", "#fef3c7"
UI_FONT_FAMILY, UI_FONT_SIZE = "Segoe UI", 10
FONT_UI = FONT_BODY = (UI_FONT_FAMILY, UI_FONT_SIZE)
FONT_UI_BOLD = (UI_FONT_FAMILY, UI_FONT_SIZE, "bold")
# Mặc định đồng bộ 1:1 với thong_so_nhung_stm32.json (PA7) & CMD 0x32 (v505)
PA7_FN1_HZ, PA7_ZETA1, PA7_FN2_HZ, PA7_ZETA2 = 12.252, 0.035, 14.539, 0.035
PA7_FN3_HZ, PA7_NOTCH_Q = 25.790, 4.5
VIB_FLAG_NOTCH, VIB_FLAG_SHAPER, VIB_FLAG_RES_GUARD, VIB_FLAG_ADAPTIVE = 0x01, 0x02, 0x04, 0x08
VIB_FLAG_COMPLIANCE, VIB_FLAG_LUGRE_FRIC, VIB_FLAG_EKF_VEL, VIB_FLAG_ENC_STRICT = 0x10, 0x20, 0x40, 0x80
VIB_FLAGS_V504_DEFAULT, VIB_FLAGS_V505_FULL = 0x07, 0x77
LQR_MODE_CHOICES = ("0: Tắt", "1: LQR Không Enc", "2: Tiền bù PC", "3: LQR + Encoder", "4: LQR + Enc + Chống rung")
VIB_MODE_CHOICES = ("0: Tắt", "1: ZV (2 xung)", "2: ZVD (3 xung)", "3: EI 5%", "4: 2-Mode PA7", "5: Biquad Notch")
_LQR_FLAG_BITS = (("mlp", 0x01), ("torsion", 0x02), ("backlash", 0x04), ("preview", 0x08), ("enc_fb", 0x10), ("notch", 0x20), ("zvd", 0x40), ("res_guard", 0x80))
_VIB_FLAG_BITS = (("notch", VIB_FLAG_NOTCH), ("shaper", VIB_FLAG_SHAPER), ("res_guard", VIB_FLAG_RES_GUARD), ("adaptive", VIB_FLAG_ADAPTIVE), ("compliance", VIB_FLAG_COMPLIANCE), ("lugre", VIB_FLAG_LUGRE_FRIC), ("ekf", VIB_FLAG_EKF_VEL), ("enc_strict", VIB_FLAG_ENC_STRICT))
_VIB_ENC_STRICT_SPEC = ("enc_strict", "Khóa Enc nghiêm ngặt", "VIB_FLAG_ENC_STRICT (0x80, CMD 0x32): Bật chốt lỗi Encoder nghiêm ngặt khi sai lệch vượt ngưỡng (mặc định Tắt).")
def get_default_letter_dir():
    if env_dir := os.environ.get("ROBOT_LETTER_DIR", "").strip(): return os.path.normpath(env_dir)
    from .trajectory import _resolve_default_letter_dir
    return _resolve_default_letter_dir()
CALLIGRAPHY_TEST_SAMPLES = (
    ("01_chu_A.xlsx", "[Ngắn] 01 · A"), ("02_chu_D_gach.xlsx", "[Ngắn] 02 · Đ"), ("03_chu_U_moc.xlsx", "[Ngắn] 03 · Ư"), ("04_chu_X.xlsx", "[Ngắn] 04 · X"),
    ("05_tu_TAM.xlsx", "[TB] 05 · TÂM"), ("06_tu_DUC.xlsx", "[TB] 06 · ĐỨC"), ("07_tu_PHUC.xlsx", "[TB] 07 · PHÚC"), ("08_tu_NHAN.xlsx", "[TB] 08 · NHẪN"),
    ("09_cum_VIET_NAM.xlsx", "[TB] 09 · VIỆT NAM"), ("10_cum_BACH_KHOA.xlsx", "[TB] 10 · BÁCH KHOA"), ("11_cau_TOI_YEU_VIET_NAM.xlsx", "[Dài] 11 · TÔI YÊU VIỆT NAM"), ("12_cau_UONG_NUOC_NHO_NGUON.xlsx", "[Dài] 12 · UỐNG NƯỚC NHỚ NGUỒN"),
    ("13_tu_TRI_TUE.xlsx", "[TB] 13 · TRÍ TUỆ"), ("14_cum_DA_NANG.xlsx", "[TB] 14 · ĐÀ NẴNG"), ("15_cau_HOC_HOC_NUA_HOC_MAI.xlsx", "[Dài] 15 · HỌC HỌC NỮA HỌC MÃI"), ("16_cau_DOAN_KET_THANH_CONG.xlsx", "[Dài] 16 · ĐOÀN KẾT THÀNH CÔNG"),
    ("17_cum_TIENG_VIET_NGAN_NAM.xlsx", "[TB] 17 · TIẾNG VIỆT NGÀN NĂM"), ("18_cum_RONG_BAY_PHUONG_MUA.xlsx", "[TB] 18 · RỒNG BAY PHƯỢNG MÚA"), ("19_cau_NHAT_TU_VI_SU_BAN_TU_VI_SU.xlsx", "[Dài] 19 · NHẤT TỰ VI SƯ BÁN TỰ VI SƯ"), ("20_cau_KHONG_CO_GI_QUY_HON_DOC_LAP_TU_DO.xlsx", "[Dài] 20 · KHÔNG CÓ GÌ QUÝ HƠN ĐỘC LẬP TỰ DO"),
)
_KNOWN_SAMPLE_LABELS = dict(CALLIGRAPHY_TEST_SAMPLES)
def natural_filename_sort_key(filename):
    """Khóa sắp xếp tự nhiên theo số (01, 02, ..., 12, 13, 16) cho tệp mẫu du_lieu_test."""
    parts = re.split(r"(\d+)", str(filename or "").lower())
    return tuple(int(p) if p.isdigit() else p for p in parts)
def format_du_lieu_test_label(filename):
    if not (fn := os.path.basename(str(filename or "").strip())): return ""
    if fn in _KNOWN_SAMPLE_LABELS: return _KNOWN_SAMPLE_LABELS[fn]
    stem = os.path.splitext(fn)[0]
    if m := re.match(r"^(\d+)[_\-\s]+([a-zA-Z]+)[_\-\s]+(.+)$", stem):
        cat = {"chu": "Ngắn", "ky": "Ngắn", "short": "Ngắn", "tu": "TB", "cum": "TB", "med": "TB", "medium": "TB", "cau": "Dài", "doan": "Dài", "bai": "Dài", "long": "Dài"}.get(m.group(2).lower(), "Mẫu")
        return f"[{cat}] {m.group(1)} · {m.group(3).replace('_', ' ').strip().upper()}"
    m2 = re.match(r"^(\d+)[_\-\s]+(.+)$", stem)
    return f"[Mẫu] {m2.group(1)} · {m2.group(2).replace('_', ' ').strip().upper()}" if m2 else f"[Mẫu] {stem.replace('_', ' ').strip()}"
def _read_stm32_header_version_num(stm_dir):
    if not os.path.isfile(hdr_path := os.path.join(stm_dir, "Core", "Inc", "robot_app_version.h")): return None
    with suppress(OSError), open(hdr_path, "r", encoding="utf-8", errors="ignore") as fh:
        for line in fh:
            if m := re.match(r"^\s*#define\s+ROBOT_APP_VERSION\s+(\d+)", line): return int(m.group(1))
    return None
def get_expected_stm32_version(base_python_dir):
    stm_dir = os.path.normpath(os.path.join(base_python_dir, "..", "stm", "ENCODER"))
    hv, (_, bt) = (_read_stm32_header_version_num(stm_dir) if os.path.isdir(stm_dir) else None), find_latest_stm32_flash_bat(base_python_dir)
    bv = int(bt[1:]) if (bt and bt.startswith("v") and bt[1:].isdigit()) else None
    return max(hv, bv) if (hv is not None and bv is not None) else (hv if hv is not None else bv)
def find_latest_stm32_flash_bat(base_python_dir):
    if not os.path.isdir(stm_dir := os.path.normpath(os.path.join(base_python_dir, "..", "stm", "ENCODER"))): return (None, None)
    matched, canonical, fallback, hdr_ver = [], None, [], _read_stm32_header_version_num(stm_dir)
    hdr_tag = f"v{hdr_ver}" if hdr_ver is not None else None
    with suppress(OSError):
        for fn in os.listdir(stm_dir):
            if not (fl := fn.lower()).endswith(".bat"): continue
            fp = os.path.join(stm_dir, fn)
            if m := re.match(r"^nap_code_lqr_v(\d+)([_-].*)?\.bat$", fl): matched.append((int(m.group(1)), 0 if m.group(2) else 1, f"v{int(m.group(1))}", fp))
            elif fl == "nap_code_lqr.bat": canonical = fp
            elif fl.startswith("nap_code") and "lqr" in fl: fallback.append(fp)
    if matched:
        best_v, _, best_tag, best_p = max(matched, key=lambda x: (x[0], x[1]))
        return (canonical, hdr_tag) if (canonical and hdr_ver is not None and hdr_ver > best_v) else (best_p, best_tag)
    return (canonical, hdr_tag) if canonical else ((sorted(fallback, reverse=True)[0], hdr_tag) if fallback else (None, None))
class IndustrialToolTip:
    def __init__(self, widget, text, delay_ms = 280):
        self.widget, self.text, self.delay_ms, self._aid, self._tip = widget, str(text), int(delay_ms), None, None
        with suppress(Exception):
            for ev, cb in (("<Enter>", self._schedule), ("<Leave>", self._hide), ("<ButtonPress>", self._hide), ("<Unmap>", self._hide), ("<Destroy>", self._hide)): widget.bind(ev, cb, add="+")
    def _schedule(self, _ev=None):
        self._cancel()
        with suppress(Exception): self._aid = self.widget.after(self.delay_ms, self._show)
    def _cancel(self):
        if (aid := self._aid) is not None:
            self._aid = None
            with suppress(Exception): self.widget.after_cancel(aid)
    def _show(self):
        self._aid = None
        if self._tip is not None or not self.text: return
        with suppress(Exception):
            if not self.widget.winfo_exists() or not self.widget.winfo_ismapped(): return
            x, y, tip = self.widget.winfo_pointerx() + 14, self.widget.winfo_pointery() + 18, tk.Toplevel(self.widget)
            tip.wm_overrideredirect(True)
            tk.Label(tip, text=self.text, justify="left", bg=ISA_TEXT_PRIMARY, fg=ISA_BG_SURFACE, font=FONT_UI, wraplength=340, padx=8, pady=5, relief="solid", bd=1).pack()
            tip.update_idletasks()
            sw, sh, tw, th = tip.winfo_screenwidth(), tip.winfo_screenheight(), tip.winfo_reqwidth(), tip.winfo_reqheight()
            tip.wm_geometry(f"+{max(8, sw - tw - 8) if x + tw > sw - 8 else x}+{max(8, y - th - 26) if y + th > sh - 8 else y}")
            self._tip = tip
    def _hide(self, _ev=None):
        self._cancel()
        if (tip := self._tip) is not None:
            self._tip = None
            with suppress(Exception): tip.destroy()
def attach_tooltip(widget, text):
    """Lũy đẳng (B2-PY-10): tái sử dụng _isa_tooltip hiện có, 0 rò rỉ event binding."""
    if isinstance(tip := getattr(widget, "_isa_tooltip", None), IndustrialToolTip):
        tip.text = str(text)
        return tip
    tip = IndustrialToolTip(widget, text)
    with suppress(Exception): widget._isa_tooltip = tip
    return tip
def _ensure_str_var(app, attr, default = ""):
    if (v := getattr(app, attr, None)) is None:
        v = tk.StringVar(master=app.root, value=default)
        setattr(app, attr, v)
    return v
def _safe_float(d, key, default = 0.0):
    if isinstance(d, dict):
        with suppress(TypeError, ValueError):
            v = float(d.get(key, default))
            if math.isfinite(v): return v
    return float(default)
def _safe_int(d, key, default = 0):
    return int(round(_safe_float(d, key, float(default))))
def _gw(w, r, c, st = "ew", px=0, py=0, **kw):
    w.grid(row=r, column=c, sticky=st, padx=px, pady=py, **kw)
    return w
def _pw(w, side = "left", px=0, py=0, **kw):
    w.pack(side=side, padx=px, pady=py, **kw)
    return w
def _bind_events(widget, events, fn):
    for ev in events: widget.bind(ev, lambda _e=None, _f=fn: _f())
def _pack_pills(parent, app, specs, *, compact = False):
    for attr, var, bg_c, fg_c, side, px in specs: setattr(app, attr, _pw(_make_pill(parent, var, bg=bg_c, fg=fg_c, compact=compact), side, px))
def _build_action_buttons(parent, app, specs, *, layout = "pack", side = "left", row = 0, start_col = 0, compact = False, sticky = "ew"):
    for idx, (attr, txt, role_or_sty, cmd, tip, px) in enumerate(specs):
        role = role_or_sty if role_or_sty in _ROLE_STYLE_MAP else _LEGACY_STY_ROLE.get(role_or_sty, "neutral")
        btn = make_btn(parent, txt, cmd, role=role, compact=compact, tooltip=tip)
        btn.grid(row=row, column=start_col + idx, sticky=sticky, padx=px) if layout == "grid" else btn.pack(side=side, padx=px)
        setattr(app, attr, btn)
def _tier_colors(val, ok_max, warn_max):
    return (ISA_BG_SURFACE, ISA_TEXT_PRIMARY) if val <= ok_max else ((ISA_WARN_BG, ISA_WARN_AMBER) if val <= warn_max else (ISA_WARN_AMBER, "#ffffff"))
def _cfg_cols(parent, weights, *, uniform = None, start = 0):
    for i, w in enumerate(weights, start=start): parent.columnconfigure(i, weight=w, **({"uniform": uniform} if (uniform and w) else {}))
def _grid_lbl_entry(parent, row, col, text, var, width, *, lbl_bg=ISA_BG_CARD, lbl_fg=ISA_TEXT_SECONDARY, font_lbl=FONT_UI_BOLD, justify="right", font_ent=FONT_UI, ent_padx=(0, 8), lbl_padx=(0, 3), bind_fn=None):
    _gw(tk.Label(parent, text=text, font=font_lbl, bg=lbl_bg, fg=lbl_fg), row, col, "w", lbl_padx)
    ent = _gw(ttk.Entry(parent, textvariable=var, width=width, justify=justify, font=font_ent), row, col + 1, "w", ent_padx)
    if bind_fn is not None: _bind_events(ent, ("<Return>", "<FocusOut>"), bind_fn)
    return ent
def _make_card(parent, title, *, pad=(8, 6), compact = False, header_builder=None):
    """Card chuẩn Industrial Dashboard: nền #ffffff, viền cứng 1px #cbd5e1, thanh tiêu đề #f8fafc + vạch #e2e8f0."""
    outer = tk.Frame(parent, bg=ISA_BG_CARD, highlightbackground=ISA_BORDER_CARD, highlightthickness=1, bd=0)
    hdr = _pw(tk.Frame(outer, bg=ISA_BG_SURFACE, bd=0), "top", fill="x")
    _pw(tk.Label(hdr, text=title, font=FONT_UI_BOLD, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, anchor="w", padx=6 if compact else 8, pady=2 if compact else 4), "left")
    if callable(header_builder): header_builder(hdr)
    _pw(tk.Frame(outer, bg=ISA_BG_BTN_HOVER, height=1), "top", fill="x")
    body = _pw(tk.Frame(outer, bg=ISA_BG_CARD, padx=min(pad[0], 6) if compact else pad[0], pady=min(pad[1], 3) if compact else pad[1]), "top", fill="both", expand=True)
    return outer, body
def _build_tab_shell(parent, cd, *, pad=(6, 6), cols=(1,), uniform = None, expand_row = 1):
    tab = ttk.Frame(parent, style="App.TFrame", padding=(3, 2) if cd else pad)
    _cfg_cols(tab, cols, uniform=uniform)
    tab.rowconfigure(expand_row, weight=1)
    return tab
def _build_scrolled_view(parent, widget_cls, *, r = 1, c = 0, xscroll = False, **kw):
    w = _gw(widget_cls(parent, **kw), r, c, "nsew")
    ys = _gw(ttk.Scrollbar(parent, orient="vertical", command=w.yview), r, c + 1, "ns")
    w.configure(yscrollcommand=ys.set)
    if xscroll:
        xs = _gw(ttk.Scrollbar(parent, orient="horizontal", command=w.xview), r + 1, c, "ew")
        w.configure(xscrollcommand=xs.set)
        return w, ys, xs
    return w, ys
def _make_card_at(parent, title, r, c, st = "ew", px=0, py=0, *, pad=(8, 6), compact = False, cols=(1,), uniform = None, rows=(), header_builder=None, **gkw):
    outer, body = _make_card(parent, title, pad=pad, compact=compact, header_builder=header_builder)
    _gw(outer, r, c, st, px, py, **gkw)
    if cols: _cfg_cols(body, cols, uniform=uniform)
    for ri, wt in rows: body.rowconfigure(ri, weight=wt)
    return outer, body
def _make_box(parent, r, c, st = "ew", px=0, py=0, *, bg=ISA_BG_SURFACE, pad=(4, 2), compact = False, bdr=True, cols=(), uniform = None, **gkw):
    kw = {"highlightbackground": ISA_BORDER_CARD, "highlightthickness": 1} if bdr else {}
    frm = _gw(tk.Frame(parent, bg=bg, padx=pad[0] if compact else pad[1], pady=pad[2] if (len(pad) > 2 and compact) else (pad[3] if len(pad) > 3 else 0), **kw), r, c, st, px, py, **gkw)
    if cols: _cfg_cols(frm, cols, uniform=uniform)
    return frm
def _set_aliases(app, obj, *names):
    for n in names: setattr(app, n, obj)
def _cfg_colors(app, specs):
    for attr, bg_c, fg_c in specs:
        if (w := getattr(app, attr, None)) is not None: w.configure(bg=bg_c, fg=fg_c)
def _make_collapsible_adv(parent, closed_txt, open_txt, r, c, *, pad=(6, 4), cols=(1,), py=(2, 0)):
    wrap = _gw(tk.Frame(parent, bg=ISA_BG_SURFACE, highlightthickness=1, highlightbackground=ISA_BORDER_CARD), r, c, "ew", 0, py)
    wrap.columnconfigure(0, weight=1)
    st = [False]
    hdr = _gw(tk.Button(wrap, text=closed_txt, font=FONT_UI_BOLD, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, activebackground=ISA_BG_BTN_HOVER, activeforeground=ISA_TEXT_PRIMARY, relief="flat", bd=0, anchor="w", padx=8, pady=2, cursor="hand2"), 0, 0, "ew")
    body = _gw(tk.Frame(wrap, bg=ISA_BG_CARD, padx=pad[0], pady=pad[1]), 1, 0, "ew")
    _cfg_cols(body, cols), body.grid_remove()
    def _toggle(open_state = None):
        st[0] = (not st[0]) if open_state is None else bool(open_state)
        (body.grid if st[0] else body.grid_remove)(), hdr.configure(text=open_txt if st[0] else closed_txt)
    hdr.configure(command=_toggle)
    wrap.toggle, wrap.is_open = _toggle, lambda: st[0]
    return wrap, hdr, body
def _make_pill(parent, textvariable, *, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, width = 0, compact = False):
    return tk.Label(parent, textvariable=textvariable, font=FONT_UI_BOLD, bg=bg, fg=fg, relief="flat", bd=0, highlightthickness=1, highlightbackground=ISA_BORDER_CARD, padx=5 if compact else 7, pady=1 if compact else 2, **({"width": width} if width > 0 else {}))
def _build_diag_grid(parent, corner_text, col_fmt, min_c0, uniform_tag, row_specs, vars_map, cell_font, *, hdr_pad=(6, 4), lbl_pad=(6, 4), cell_pad=(4, 4), cell_padx = 0, cell_pady = 0, center_keys = (), row_in_parent = 0):
    """Bảng giám sát kẻ lưới viền 1px #cbd5e1 sắc nét từng ô, hàng tiêu đề #e2e8f0, hàng dữ liệu zebra #ffffff / #f8fafc."""
    tbl = _gw(tk.Frame(parent, bg=ISA_BORDER_CARD, bd=0), row_in_parent, 0, "nsew")
    tbl.columnconfigure(0, weight=0, minsize=min_c0)
    _cfg_cols(tbl, (1,) * 6, uniform=uniform_tag, start=1)
    _gw(tk.Label(tbl, text=corner_text, font=FONT_UI_BOLD, bg=ISA_BG_BTN_HOVER, fg=ISA_TEXT_PRIMARY, anchor="w", padx=hdr_pad[0], pady=hdr_pad[1]), 0, 0, "nsew", (1, 1), (1, 1))
    for j in range(6): _gw(tk.Label(tbl, text=col_fmt.format(j + 1), font=FONT_UI_BOLD, bg=ISA_BG_BTN_HOVER, fg=ISA_TEXT_PRIMARY, anchor="center", padx=4, pady=hdr_pad[1]), 0, j + 1, "nsew", (0, 1), (1, 1))
    cells = {k: [] for k, _ in row_specs}
    for r_i, (rk, rtitle) in enumerate(row_specs, start=1):
        tbl.rowconfigure(r_i, weight=1)
        row_bg = ISA_BG_CARD if (r_i % 2 == 1) else ISA_BG_SURFACE
        _gw(tk.Label(tbl, text=rtitle, font=FONT_UI_BOLD, bg=row_bg, fg=ISA_TEXT_SECONDARY, anchor="w", padx=lbl_pad[0], pady=lbl_pad[1]), r_i, 0, "nsew", (1, 1), (0, 1))
        anch = "center" if rk in center_keys else "e"
        for j in range(6): cells[rk].append(_gw(tk.Label(tbl, textvariable=vars_map[rk][j], font=cell_font, bg=row_bg, fg=ISA_TEXT_PRIMARY, anchor=anch, padx=cell_pad[0], pady=cell_pad[1]), r_i, j + 1, "nsew", (0, 1), (0, 1)))
    return cells
_ROLE_STYLE_MAP = {"neutral": "Neutral", "primary": "Primary", "toggle_on": "ToggleOn", "toggle_off": "ToggleOff", "toggle_muted": "ToggleMuted", "warning": "Warning", "danger": "Danger", "seg_active": "SegActive", "seg_idle": "SegIdle", "slate": "Slate", "success": "Success"}
_LEGACY_STY_ROLE = {"Primary.TButton": "primary", "Teal.TButton": "neutral", "Gon.TButton": "neutral", "Compact.TButton": "neutral", "SoftStop.TButton": "slate", "TButton": "neutral"}
_HW_HOVER_MAP = {"#dc2626": "#c2410c", "#15803d": "#334155", "#c2410c": "#334155", "#4b5563": "#334155", "#334155": "#0f172a"}
def configure_hmi_v2_styles(style_or_root, compact = False, *, compact_dpi = None):
    """Cấu hình HMI v2.0 (ttk clam, 1 phông Segoe UI 9pt, K3 Soft-Tint ToggleOn, K4 WCAG Disabled, 0 Check/Radio)."""
    cd = bool(compact_dpi) if compact_dpi is not None else bool(compact)
    style, root = (style_or_root, getattr(style_or_root, "master", None)) if isinstance(style_or_root, ttk.Style) else (ttk.Style(style_or_root.winfo_toplevel() if hasattr(style_or_root, "winfo_toplevel") else style_or_root), style_or_root.winfo_toplevel() if hasattr(style_or_root, "winfo_toplevel") else style_or_root)
    with suppress(Exception):
        if "clam" in style.theme_names(): style.theme_use("clam")
    ui_ls = 16
    if root is not None:
        with suppress(Exception):
            root.configure(bg=ISA_BG_WINDOW)
            from tkinter import font as _tkfont
            for fn_nm in ("TkDefaultFont", "TkTextFont", "TkFixedFont", "TkMenuFont", "TkHeadingFont", "TkCaptionFont", "TkSmallCaptionFont", "TkIconFont", "TkTooltipFont"):
                with suppress(Exception): _tkfont.nametofont(fn_nm, root=root).configure(family=UI_FONT_FAMILY, size=UI_FONT_SIZE)
            ui_ls = max(14, int(_tkfont.Font(root=root, font=FONT_UI).metrics("linespace")))
            for opt, val in (("*TCombobox*Listbox*Background", ISA_BG_CARD), ("*TCombobox*Listbox*Foreground", ISA_TEXT_PRIMARY), ("*TCombobox*Listbox*selectBackground", ISA_ACCENT), ("*TCombobox*Listbox*selectForeground", "#ffffff"), ("*TCombobox*Listbox*Font", FONT_UI)): root.option_add(opt, val)
    style.configure(".", font=FONT_UI, background=ISA_BG_WINDOW, foreground=ISA_TEXT_PRIMARY, focusthickness=0)
    for st_n, bg_c in (("TFrame", ISA_BG_WINDOW), ("App.TFrame", ISA_BG_WINDOW), ("Card.TFrame", ISA_BG_CARD), ("Surface.TFrame", ISA_BG_SURFACE)): style.configure(st_n, background=bg_c)
    for lf_n in ("TLabelframe", "Card.TLabelframe"):
        style.configure(lf_n, background=ISA_BG_CARD, bordercolor=ISA_BORDER_CARD, lightcolor=ISA_BG_CARD, darkcolor=ISA_BG_CARD, borderwidth=1, relief="solid")
        style.configure(f"{lf_n}.Label", background=ISA_BG_CARD, foreground=ISA_TEXT_PRIMARY, font=FONT_UI_BOLD)
    for st_n, bg_c, fg_c, fnt in (("TLabel", ISA_BG_WINDOW, ISA_TEXT_PRIMARY, FONT_UI), ("Card.TLabel", ISA_BG_CARD, ISA_TEXT_PRIMARY, FONT_UI), ("CardMuted.TLabel", ISA_BG_CARD, ISA_TEXT_MUTED, FONT_UI), ("Hdr.TLabel", ISA_BG_CARD, ISA_TEXT_SECONDARY, FONT_UI_BOLD)):
        style.configure(st_n, background=bg_c, foreground=fg_c, font=fnt)
    hi_dpi = False
    if root is not None:
        with suppress(Exception): hi_dpi = (float(root.winfo_fpixels("1i")) / 96.0) >= 1.35
    pad_n, pad_c, d_sol, d_lit = ((5, 0) if hi_dpi else ((6, 1) if cd else (8, 2))), ((3, 0) if hi_dpi else ((4, 1) if cd else (5, 1))), ("#cbd5e1", "#4b5563", "#cbd5e1"), ("#f8fafc", "#4b5563", "#cbd5e1")
    btn_specs = {
        "Neutral": (FONT_UI, "#f8fafc", "#0f172a", "#cbd5e1", "#e2e8f0", "#cbd5e1", *d_lit),
        "Primary": (FONT_UI_BOLD, "#334155", "#ffffff", "#334155", "#0f172a", "#0f172a", *d_sol),
        "ToggleOn": (FONT_UI_BOLD, "#334155", "#ffffff", "#334155", "#0f172a", "#0f172a", *d_sol),
        "ToggleOff": (FONT_UI, "#f8fafc", "#0f172a", "#cbd5e1", "#e2e8f0", "#cbd5e1", *d_lit),
        "ToggleMuted": (FONT_UI_BOLD, "#4b5563", "#ffffff", "#4b5563", "#334155", "#0f172a", *d_sol),
        "Warning": (FONT_UI_BOLD, "#c2410c", "#ffffff", "#c2410c", "#334155", "#0f172a", *d_sol),
        "Danger": (FONT_UI_BOLD, "#dc2626", "#ffffff", "#dc2626", "#c2410c", "#0f172a", *d_sol),
        "SegActive": (FONT_UI_BOLD, "#334155", "#ffffff", "#334155", "#0f172a", "#0f172a", *d_sol),
        "SegIdle": (FONT_UI, "#f8fafc", "#0f172a", "#cbd5e1", "#e2e8f0", "#cbd5e1", *d_lit),
        "Slate": (FONT_UI_BOLD, "#334155", "#ffffff", "#334155", "#0f172a", "#0f172a", *d_sol),
        "Success": (FONT_UI_BOLD, "#15803d", "#ffffff", "#15803d", "#334155", "#0f172a", *d_sol),
        "SectionHdr": (FONT_UI_BOLD, ISA_BG_CARD, ISA_TEXT_PRIMARY, ISA_BG_CARD, ISA_BG_BTN_HOVER, ISA_BORDER_CARD, ISA_BG_CARD, ISA_TEXT_MUTED, ISA_BG_CARD),
    }
    btn_layout_nofocus = [("Button.border", {"sticky": "nswe", "border": "1", "children": [("Button.padding", {"sticky": "nswe", "children": [("Button.label", {"sticky": "nswe"})]})]})]
    def _reg_btn(st_name, spec, pad_v):
        fnt, bg_c, fg_c, bdr_c, hov_c, prs_c, dis_bg, dis_fg, dis_bdr = spec
        with suppress(Exception): style.layout(st_name, btn_layout_nofocus)
        style.configure(st_name, font=fnt, background=bg_c, foreground=fg_c, bordercolor=bdr_c, lightcolor=bg_c, darkcolor=bg_c, borderwidth=1, relief="solid", padding=pad_v, focusthickness=0, width=0)
        style.map(st_name, background=[("disabled", dis_bg), ("pressed", prs_c), ("active", hov_c)], foreground=[("disabled", dis_fg), ("active", fg_c)], bordercolor=[("disabled", dis_bdr), ("active", bdr_c)])
    for b_nm, b_sp in btn_specs.items():
        _reg_btn(f"UI.{b_nm}.TButton", b_sp, pad_n)
        _reg_btn(f"UI.{b_nm}Compact.TButton", b_sp, pad_c)
    for leg_nm, ref_nm, is_c in (("TButton", "Neutral", False), ("Gon.TButton", "Neutral", False), ("Teal.TButton", "Neutral", False), ("Compact.TButton", "Neutral", True), ("Primary.TButton", "Primary", False), ("SoftStop.TButton", "Slate", False)): _reg_btn(leg_nm, btn_specs[ref_nm], pad_c if is_c else pad_n)
    inp_kw = {"font": FONT_UI, "fieldbackground": ISA_BG_CARD, "foreground": ISA_TEXT_PRIMARY, "bordercolor": ISA_BORDER_INPUT, "lightcolor": ISA_BORDER_INPUT, "darkcolor": ISA_BORDER_INPUT, "padding": (3, 0) if hi_dpi else ((3, 1) if cd else (4, 1))}
    style.configure("TEntry", **inp_kw)
    style.map("TEntry", bordercolor=[("focus", ISA_ACCENT)], lightcolor=[("focus", ISA_ACCENT)], darkcolor=[("focus", ISA_ACCENT)])
    style.configure("TCombobox", background=ISA_BG_SURFACE, arrowcolor=ISA_TEXT_PRIMARY, arrowsize=11 if cd else 13, **inp_kw)
    style.map("TCombobox", fieldbackground=[("disabled", ISA_BG_SURFACE), ("readonly", ISA_BG_CARD)], foreground=[("disabled", ISA_TEXT_MUTED), ("readonly", "focus", ISA_TEXT_PRIMARY), ("readonly", ISA_TEXT_PRIMARY)], selectforeground=[("readonly", ISA_TEXT_PRIMARY)], selectbackground=[("readonly", ISA_BG_SURFACE)], background=[("pressed", ISA_BORDER_INPUT), ("active", ISA_BG_BTN_HOVER)], bordercolor=[("focus", ISA_ACCENT)])
    tab_layout_nofocus = [("Notebook.tab", {"sticky": "nswe", "children": [("Notebook.padding", {"side": "top", "sticky": "nswe", "children": [("Notebook.label", {"side": "top", "sticky": ""})]})]})]
    for nb_p in ("TNotebook", "HMI.TNotebook"):
        style.configure(nb_p, background=ISA_BG_WINDOW, borderwidth=0, tabmargins=(2, 2, 2, 0))
        with suppress(Exception): style.layout(f"{nb_p}.Tab", tab_layout_nofocus)
        style.configure(f"{nb_p}.Tab", font=FONT_UI_BOLD, background=ISA_BG_BTN_HOVER, foreground=ISA_TEXT_SECONDARY, bordercolor=ISA_BORDER_CARD, lightcolor=ISA_BG_BTN_HOVER, darkcolor=ISA_BG_BTN_HOVER, padding=(6, 1) if hi_dpi else ((8, 2) if cd else (12, 4)), focusthickness=0)
        style.map(f"{nb_p}.Tab", background=[("selected", ISA_BG_CARD), ("active", ISA_BG_SURFACE)], foreground=[("selected", ISA_TEXT_PRIMARY), ("active", ISA_TEXT_PRIMARY)], lightcolor=[("selected", ISA_TEXT_SECONDARY)], expand=[("selected", (0, 1, 0, 0))])
    for tv_p in ("Treeview", "Benchmark.Treeview"):
        style.configure(tv_p, font=FONT_UI, background=ISA_BG_CARD, fieldbackground=ISA_BG_CARD, foreground=ISA_TEXT_PRIMARY, rowheight=max(20, ui_ls + 4), bordercolor=ISA_BORDER_CARD, borderwidth=1)
        style.configure(f"{tv_p}.Heading", font=FONT_UI_BOLD, background=ISA_BG_SURFACE, foreground=ISA_TEXT_SECONDARY, bordercolor=ISA_BORDER_CARD, relief="solid", padding=(3, 1) if cd else (4, 3))
        style.map(tv_p, background=[("selected", ISA_ACCENT_SOFT)], foreground=[("selected", ISA_TEXT_PRIMARY)])
    style.configure("ISA.Horizontal.TScale", background=ISA_BG_CARD, troughcolor=ISA_BG_SURFACE, bordercolor=ISA_BORDER_INPUT, lightcolor=ISA_ACCENT, darkcolor=ISA_ACCENT)
def configure_isa101_styles(root, *, compact_dpi = False):
    configure_hmi_v2_styles(root, compact=bool(compact_dpi))
def ensure_ui_theme(widget, *, compact_dpi = None):
    """Lũy đẳng: tự cấu hình HMI v2.0 1 lần cho mỗi (toplevel, compact_dpi)."""
    root = widget.winfo_toplevel()
    cd = bool(compact_dpi) if compact_dpi is not None else (float(root.winfo_fpixels("1i")) / 96.0 >= 1.15)
    if getattr(root, "_hmi_v2_theme_key", None) != (key := (str(root), cd)):
        configure_hmi_v2_styles(root, compact=cd)
        root._hmi_v2_theme_key = key
    return cd
def make_btn(parent, text = "", command=None, role = "neutral", *, compact = False, width = None, **kw):
    """Factory nút nhấn ttk chuẩn HMI v2.0 (takefocus=0, 0 viền focus đen chấm chấm)."""
    tip = kw.pop("tooltip", None)
    kw.setdefault("style", f"UI.{_ROLE_STYLE_MAP.get(str(role or 'neutral').lower(), 'Neutral')}{'Compact' if compact else ''}.TButton")
    kw.setdefault("cursor", "hand2")
    kw.setdefault("takefocus", 0)
    kw.update({k: v for k, v in (("command", command), ("width", int(width) if width is not None else None), ("text", text if "textvariable" not in kw else None)) if v is not None})
    btn = ttk.Button(parent, **kw)
    return attach_tooltip(btn, tip) and btn if tip else btn
def make_hw_btn(parent, text, command=None, *, bg = "#4b5563", fg = "#ffffff", bold = True, width = None, padx = 6, pady = 0, **kw):
    """Factory nút phần cứng tk.Button (bảo toàn .cget('bg') cho 16 nút phần cứng & btn_estop_hdr, 0 viền focus đen)."""
    tip, dis, bbg, abg = kw.pop("tooltip", None), bool(kw.pop("disabled", False)), kw.pop("border_bg", None), kw.pop("active_bg", None)
    kw.pop("compact_dpi", None)
    kw.setdefault("activebackground", abg or _HW_HOVER_MAP.get(str(bg).lower(), "#0f172a"))
    for k, v in (("font", FONT_UI_BOLD if bold else FONT_UI), ("activeforeground", fg), ("disabledforeground", "#ffffff"), ("relief", "flat"), ("bd", 0), ("cursor", "hand2"), ("takefocus", 0), ("highlightthickness", 1 if bbg is not None else 0), *( (("highlightbackground", bbg),) if bbg is not None else () )): kw.setdefault(k, v)
    kw.update({k: v for k, v in (("width", int(width) if width is not None else None), ("state", "disabled" if dis else None), ("command", command)) if v is not None})
    btn = tk.Button(parent, text=text, bg=bg, fg=fg, padx=padx, pady=pady, **kw)
    return attach_tooltip(btn, tip) and btn if tip else btn
def _bind_var_trace(widget, var, render_fn):
    box = [var.trace_add("write", render_fn)]
    render_fn()
    def _cleanup(ev=None):
        if (ev is None or ev.widget is widget) and box[0] is not None:
            tid, box[0] = box[0], None
            with suppress(Exception): var.trace_remove("write", tid)
    widget.bind("<Destroy>", _cleanup, add="+")
def make_toggle_btn(parent, text, var, command=None, *, compact = False, width = None, prefix_on = "● ", prefix_off = "○ ", **kw):
    tooltip, show_dot = kw.pop("tooltip", None), bool(kw.pop("show_dot", True))
    text_on, text_off, role_on, role_off, suf = kw.pop("text_on", None), kw.pop("text_off", None), kw.pop("role_on", None), kw.pop("role_off", None), ("Compact" if compact else "")
    st_off = kw.pop("style_off", f"UI.{_ROLE_STYLE_MAP.get(str(role_off).lower(), 'ToggleOff') if role_off else 'ToggleOff'}{suf}.TButton")
    st_on = kw.pop("style_on", f"UI.{_ROLE_STYLE_MAP.get(str(role_on).lower(), 'ToggleOn') if role_on else 'ToggleOn'}{suf}.TButton")
    base = [str(text)]
    def _render(*_a):
        with suppress(Exception):
            if btn.winfo_exists():
                on = bool(var.get())
                lbl = str(text_on) if (on and text_on is not None) else (str(text_off) if (not on and text_off is not None) else f"{(prefix_on if on else prefix_off) if show_dot else ''}{base[0]}")
                btn.configure(text=lbl, style=st_on if on else st_off)
    def _on_click():
        var.set(not bool(var.get()))
        if callable(command): command()
    def _set_base(t):
        base[0] = btn._ui_base_text = str(t)
        _render()
    kw.setdefault("style", st_off)
    kw.setdefault("cursor", "hand2")
    kw.setdefault("takefocus", 0)
    btn = ttk.Button(parent, command=_on_click, **({"width": int(width)} if width is not None else {}), **kw)
    _bind_var_trace(btn, var, _render)
    btn._ui_var, btn._ui_base_text, btn.set_base_text, btn.sync_visual = var, base[0], _set_base, _render
    return attach_tooltip(btn, tooltip) and btn if tooltip else btn
def make_seg_group(parent, options, var, command=None, *, compact = False, uniform = "seg", weights=None, padx = 2, **kw):
    warn_vals, bg_opt, sty_opt = frozenset(kw.pop("warn_values", ())), kw.pop("bg", None), kw.pop("style", None)
    bar = ttk.Frame(parent, style=sty_opt or ("Surface.TFrame" if bg_opt == ISA_BG_SURFACE else "Card.TFrame"), **kw)
    suf = "Compact" if compact else ""
    st_act, st_idle, st_warn = f"UI.SegActive{suf}.TButton", f"UI.SegIdle{suf}.TButton", f"UI.Warning{suf}.TButton"
    btns, btn_list = {}, []
    def _render(*_a):
        with suppress(Exception):
            if bar.winfo_exists():
                cur, cur_s = var.get(), str(var.get())
                for val, b in btns.items(): b.configure(style=(st_warn if val in warn_vals else st_act) if (val == cur or str(val) == cur_s) else st_idle)
    def _select(val):
        var.set(val)
        if callable(command): command(val)
    for idx, item in enumerate(options):
        val, lbl, tip = item[0], item[1], (item[2] if len(item) > 2 else None)
        b = make_btn(bar, lbl, lambda v=val: _select(v), role="seg_idle", compact=compact, tooltip=tip)
        if uniform or weights:
            w_i = int(weights[idx]) if (weights and idx < len(weights)) else 1
            bar.columnconfigure(idx, weight=w_i, **({"uniform": uniform} if (uniform and w_i) else {}))
            b.grid(row=0, column=idx, sticky="ew", padx=(0 if idx == 0 else padx, 0))
        else: b.pack(side="left", padx=(0 if idx == 0 else padx, 0))
        btns[val] = b
        btn_list.append(b)
    _bind_var_trace(bar, var, _render)
    bar.buttons, bar.button_list, bar._ui_var, bar.sync_visual = btns, btn_list, var, _render
    return bar
def build_top_header_bar(app, parent):
    cd = bool(getattr(app, "_compact_dpi", False))
    bar = app.frm_top_header = tk.Frame(parent, bg=ISA_BG_CARD, highlightbackground=ISA_BORDER_CARD, highlightthickness=1, padx=4 if cd else 8, pady=1 if cd else 3)
    bar.pack(fill="x", padx=4 if cd else 6, pady=(2, 1) if cd else (3, 2))
    left = _pw(tk.Frame(bar, bg=ISA_BG_CARD), "left", fill="y")
    _pw(tk.Label(left, text="ROBOT 6-DOF H723", font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY), "left", (0, 6 if cd else 10))
    pills, p_px = _pw(tk.Frame(bar, bg=ISA_BG_CARD), "left", fill="y"), (1 if cd else 2)
    pill_specs = [("lbl_hdr_lqr_pill", app.hdr_lqr_pill_var, ISA_BG_SURFACE, ISA_TEXT_PRIMARY, "left", p_px), ("lbl_hdr_vib_pill", app.hdr_vib_pill_var, ISA_BG_SURFACE, ISA_TEXT_PRIMARY, "left", p_px), ("lbl_hdr_wcet_pill", app.hdr_wcet_pill_var, ISA_BG_SURFACE, ISA_TEXT_PRIMARY, "left", p_px)]
    if hasattr(app, "hdr_fw_pill_var"): pill_specs.append(("lbl_hdr_fw_pill", app.hdr_fw_pill_var, ISA_BG_SURFACE, ISA_TEXT_PRIMARY, "left", p_px))
    _pack_pills(pills, app, pill_specs, compact=cd)
    right = _pw(tk.Frame(bar, bg=ISA_BG_CARD), "right")
    _, _bat_ver = find_latest_stm32_flash_bat(getattr(app, "_base_python_dir", None) or os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    flash_lbl = f"NẠP {_bat_ver}" if _bat_ver else "NẠP FW"
    if (fv := getattr(app, "flash_btn_label_var", None)) is not None: fv.set(flash_lbl)
    btn_flash_kw = {"textvariable": fv} if fv is not None else {"text": flash_lbl}
    app.btn_flash_stm32_hdr = app.btn_flash_v503_hdr = _pw(make_btn(right, command=getattr(app, "flash_stm32_latest", None) or app.flash_stm32_v503, role="neutral", tooltip="Yêu cầu dừng robot, tắt ON, khóa PHANH PB14 và xác nhận trước khi tự ngắt COM & chạy nap_code_lqr_v*.bat mới nhất trong ..\\stm\\ENCODER\\.", **btn_flash_kw), "left", (0, 4) if cd else (0, 8), fill="y")
    app.sep_hdr_flash_stop = _pw(ttk.Separator(right, orient="vertical"), "left", (0, 4) if cd else (0, 8), 1 if cd else 2, fill="y")
    app.btn_soft_stop_hdr = _pw(make_btn(right, "DỪNG LỆNH", app.pause_or_cancel_motion, role="slate", tooltip="Tạm dừng / hủy dòng lệnh mềm, vẫn giữ phanh & ON/ENA."), "left", (0, 3) if cd else (0, 6), fill="y")
    from tkinter import font as _tkfont
    f_hdr_b = _tkfont.Font(root=parent.winfo_toplevel(), font=FONT_UI_BOLD)
    bezel_h = max(25, int(f_hdr_b.metrics("linespace")) + (4 if float(getattr(app, "_dpi_scale", 1.0)) >= 1.35 else 6))
    stop_bezel = _pw(tk.Frame(right, bg=ISA_BORDER_INPUT, height=bezel_h, width=f_hdr_b.measure("STOP KHẨN") + (18 if cd else 24)), "left", fill="y")
    stop_bezel.pack_propagate(False)
    app.btn_estop_hdr = make_hw_btn(stop_bezel, "STOP KHẨN", app.emergency_stop, bg=ISA_ALARM_RED, active_bg=ISA_ALARM_DARK, padx=0, pady=0, tooltip="Dừng khẩn cấp (ESC): cắt phát xung ngay lập tức & khóa phanh PB14.")
    app.btn_estop_hdr.pack(fill="both", expand=True, padx=1, pady=1)
    return bar
def build_quick_compose_row(app, body, *, row = 2):
    """Đưa Ghép chữ + Mẫu (du_lieu_test) thẳng vào CÙNG 1 lưới 4 cột `q4` của Card QUỸ ĐẠO (0 khung lồng đôi, thẳng cột 3 tuyệt đối)."""
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    py_r = (0, 2 if hi_dpi else (4 if cd else 5))
    r2_l = _gw(ttk.Frame(body, style="Card.TFrame"), row, 0, "nsew", (0, 4), py_r, columnspan=3)
    r2_l.columnconfigure(1, weight=1)
    r2_l.rowconfigure(0, weight=1)
    _gw(tk.Label(r2_l, text="Ghép chữ:", font=FONT_UI, bg=ISA_BG_CARD, fg=ISA_TEXT_SECONDARY, width=8, anchor="w"), 0, 0, "w", (0, 4))
    app.ent_quick_text = _gw(ttk.Entry(r2_l, textvariable=app.quick_compose_text_var, width=10 if hi_dpi else 14), 0, 1, "nsew")
    app.ent_quick_text.bind("<Return>", lambda _e=None: app.compose_quick_vietnamese_text())
    app.btn_quick_compose = _gw(make_btn(body, "GHÉP", app.compose_quick_vietnamese_text, role="primary", compact=cd, tooltip="Ghép chuỗi ký tự tiếng Việt trực tiếp từ thư mục ký tự mẫu (tool_ghep_ki_tu\\new) thành quỹ đạo D2 và tự kiểm tra IK."), row, 3, "nsew", 0, py_r)
    sample_labels = app._list_du_lieu_test_display_items()
    cnt_txt, cv = f"Mẫu ({len(sample_labels)}):", getattr(app, "test_samples_count_label_var", None)
    if cv is not None: cv.set(cnt_txt)
    r3_l = _gw(ttk.Frame(body, style="Card.TFrame"), row + 1, 0, "nsew", (0, 4), 0, columnspan=3)
    r3_l.columnconfigure(1, weight=1)
    r3_l.rowconfigure(0, weight=1)
    app.lbl_test_samples_cnt = _gw(tk.Label(r3_l, font=FONT_UI, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY, width=8, anchor="w", **({"textvariable": cv} if cv is not None else {"text": cnt_txt})), 0, 0, "w", (0, 4))
    if sample_labels and not app.test_sample_file_var.get(): app.test_sample_file_var.set(sample_labels[0])
    app.cmb_test_samples = _gw(ttk.Combobox(r3_l, textvariable=app.test_sample_file_var, values=sample_labels, width=10 if hi_dpi else 14, state="readonly"), 0, 1, "nsew")
    app.cmb_test_samples.bind("<<ComboboxSelected>>", lambda _e=None: app.load_selected_test_sample())
    r3_b = _gw(ttk.Frame(body, style="Card.TFrame"), row + 1, 3, "nsew")
    _cfg_cols(r3_b, (1, 1), uniform="smp_act")
    r3_b.rowconfigure(0, weight=1)
    for attr, txt, col_i, px, cmd, tip in (("btn_load_sample", "NẠP", 0, (0, 2), app.load_selected_test_sample, "Nạp nhanh câu/từ thư pháp mẫu đang chọn từ du_lieu_test\\ và kiểm tra IK."), ("btn_refresh_samples", "MỚI", 1, (2, 0), lambda: app.refresh_test_samples_list(silent=False), "Quét động lại toàn bộ tệp *.xlsx trong du_lieu_test\\.")):
        setattr(app, attr, _gw(make_btn(r3_b, txt, cmd, role="neutral", compact=True, width=4, tooltip=tip), 0, col_i, "nsew", px))
    return r2_l
def _wrap_auto_vscroll(parent, cd, *, pad=(6, 6)):
    outer = ttk.Frame(parent, style="App.TFrame")
    outer.columnconfigure(0, weight=1)
    outer.rowconfigure(0, weight=1)
    cvs = _gw(tk.Canvas(outer, bg=ISA_BG_WINDOW, bd=0, highlightthickness=0, yscrollincrement=24), 0, 0, "nsew")
    vsb = ttk.Scrollbar(outer, orient="vertical", command=cvs.yview)
    cvs.configure(yscrollcommand=vsb.set)
    inner = ttk.Frame(cvs, style="App.TFrame", padding=(3, 2) if cd else pad)
    inner.columnconfigure(0, weight=1)
    inner.rowconfigure(1, weight=1)
    win_id = cvs.create_window((0, 0), window=inner, anchor="nw")
    def _sync_scroll(_e=None):
        with suppress(Exception):
            if not cvs.winfo_exists(): return
            cw, ch, rh = max(1, int(cvs.winfo_width())), max(1, int(cvs.winfo_height())), max(1, int(inner.winfo_reqheight()))
            cvs.itemconfigure(win_id, width=cw, height=max(ch, rh))
            cvs.configure(scrollregion=(0, 0, cw, max(ch, rh)))
            if rh > ch + 2: vsb.grid(row=0, column=1, sticky="ns")
            else:
                vsb.grid_remove()
                cvs.yview_moveto(0.0)
    def _on_wheel(ev):
        with suppress(Exception):
            if cvs.winfo_exists() and int(inner.winfo_reqheight()) > int(cvs.winfo_height()) + 2: cvs.yview_scroll(-1 if int(getattr(ev, "delta", 0)) > 0 else 1, "units")
    inner.bind("<Configure>", _sync_scroll, add="+")
    cvs.bind("<Configure>", _sync_scroll, add="+")
    cvs.bind("<MouseWheel>", _on_wheel, add="+")
    inner.bind("<MouseWheel>", _on_wheel, add="+")
    outer._scroll_canvas, outer._scroll_sync = cvs, _sync_scroll
    return outer, inner
def build_tab_lqr_vib_unified(app, parent):
    """Tab 2 Modern Dashboard đối xứng laser: 2 Card 50/50 cùng tọa độ Y 3 hàng (34/30/30px) + lưới l4/r5/r6 + Giám sát 6 khớp + Campbell."""
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    outer, tab = _wrap_auto_vscroll(parent, cd, pad=(6, 6))
    tab.rowconfigure(0, weight=0)
    tab.rowconfigure(1, weight=3)
    tab.rowconfigure(2, weight=2)
    py_b, row_gap = (0, 4 if cd else 6), (0, 4 if hi_dpi else 6)
    rh1, rh2, rh3 = (30 if hi_dpi else 34), (27 if hi_dpi else 30), (27 if hi_dpi else 30)
    top_pair = _gw(tk.Frame(tab, bg=ISA_BG_WINDOW), 0, 0, "ew", 0, py_b)
    _cfg_cols(top_pair, (1, 1), uniform="t2_top")
    top_pair.rowconfigure(0, weight=1)
    card_pad = (8, 6) if cd else (10, 8)
    _, b1 = _make_card_at(top_pair, "ĐIỀU KHIỂN LQR & CHỐNG RUNG (BẬT / TẮT ĐỘC LẬP)", 0, 0, "nsew", (0, 4), pad=card_pad, compact=False)
    _cfg_cols(b1, (1, 1, 1, 1), uniform="l4")
    for ri, mn in ((0, rh1), (1, rh2), (2, rh3)): b1.rowconfigure(ri, minsize=mn, weight=0)
    app.btn_toggle_lqr = _gw(make_toggle_btn(b1, "LQR", app.lqr_enabled_var, command=app.on_lqr_toggle_changed, compact=False, text_on="● LQR: BẬT", text_off="○ LQR: TẮT", role_on="success", role_off="toggle_muted", tooltip="Bật/tắt bộ điều khiển LQR + Encoder trên STM32 (độc lập 100% với Chống rung; bấm là gửi ngay khi đã kết nối COM)."), 0, 0, "nsew", (0, 3), row_gap, columnspan=2)
    app.btn_toggle_vib = _gw(make_toggle_btn(b1, "Chống rung", app.vib_enabled_var, command=app.on_vib_toggle_changed, compact=False, text_on="● Chống rung: BẬT", text_off="○ Chống rung: TẮT", role_on="success", role_off="toggle_muted", tooltip="Bật/tắt Chống rung PA7 2-Mode + Biquad Notch + ResGuard trên STM32 (độc lập 100% với LQR; bấm là gửi ngay khi đã kết nối COM)."), 0, 2, "nsew", (3, 0), row_gap, columnspan=2)
    r_gain = _gw(tk.Frame(b1, bg=ISA_BG_CARD), 1, 0, "nsew", (0, 4), row_gap, columnspan=3)
    _cfg_cols(r_gain, (0, 1, 0))
    r_gain.rowconfigure(0, weight=1)
    _gw(tk.Label(r_gain, text="Gain:", font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY), 0, 0, "w", (0, 6))
    if hasattr(app, "lqr_gain_slider_var"): app.sld_lqr_gain = _gw(ttk.Scale(r_gain, from_=0.05, to=2.00, orient="horizontal", variable=app.lqr_gain_slider_var, style="ISA.Horizontal.TScale", command=app.on_lqr_gain_slider_changed), 0, 1, "ew", (0, 6))
    app.ent_lqr_gain = _gw(ttk.Entry(r_gain, textvariable=app.lqr_gain_scale_var, width=6, justify="center", font=FONT_UI), 0, 2, "nsew")
    _bind_events(app.ent_lqr_gain, ("<Return>", "<FocusOut>"), app.sync_lqr_gain_from_entry)
    attach_tooltip(app.ent_lqr_gain, "Hệ số khuếch đại LQR [0.05 .. 4.00], mặc định 1.20 (đồng bộ thanh trượt).")
    app.btn_lqr_send = _gw(make_btn(b1, "Lưu cấu hình", app.send_lqr_vib_config, role="primary", compact=cd, tooltip="Lưu cục bộ (khi chưa kết nối) hoặc gửi đồng bộ cấu hình LQR (0x30) + Chống rung (0x32) xuống STM32."), 1, 3, "nsew", (2, 0), row_gap)
    for ci, (attr, txt, cmd, tip) in enumerate((
        ("btn_lqr_read", "Đọc MCU", app.request_lqr_vib_diag, "Đọc chẩn đoán thời gian thực LQR (0x31) và Rung/FFT (0x33) từ STM32 (hoạt động độc lập ở mọi tổ hợp Bật/Tắt)."),
        ("btn_lqr_live_plot", "Đồ thị LQR", app.open_lqr_live_window, "Mở đồ thị mô-men LQR, nhiễu DOB và sai số Encoder thời gian thực."),
        ("btn_vib_fft", "Phổ FFT", app.open_vibration_fft_window, "Mở cửa sổ phân tích Phổ FFT và biên độ dao động V(f)."),
        ("btn_res_analyze", "Phân tích QĐ", app.run_trajectory_resonance_analysis, "Phân tích cộng hưởng Campbell (K1/K2/K3) cho quỹ đạo hiện hành."),
    )):
        px_c = (0, 2) if ci == 0 else ((2, 0) if ci == 3 else (2, 2))
        setattr(app, attr, _gw(make_btn(b1, txt, cmd, role="neutral", compact=cd, tooltip=tip), 2, ci, "nsew", px_c, 0))
    app.btn_vib_send, app.btn_vib_read = app.btn_lqr_send, app.btn_lqr_read
    adv_outer = app.frm_lqr_adv = app.frm_vib_adv = _gw(tk.Frame(top_pair, bg=ISA_BG_CARD, highlightbackground=ISA_BORDER_CARD, highlightthickness=1, bd=0), 0, 1, "nsew", (4, 0))
    adv_hdr = _pw(tk.Frame(adv_outer, bg=ISA_BG_SURFACE, bd=0), "top", fill="x")
    adv_st = [True]
    app.btn_lqr_adv_toggle = app.btn_vib_adv_toggle = _pw(tk.Button(adv_hdr, text="▾ TÙY CHỈNH NÂNG CAO (PA7 · NOTCH · Kp)", font=FONT_UI_BOLD, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, activebackground=ISA_BG_BTN_HOVER, activeforeground=ISA_TEXT_PRIMARY, relief="flat", bd=0, highlightthickness=0, takefocus=0, anchor="w", padx=6 if cd else 8, pady=2 if cd else 4, cursor="hand2"), "left", fill="x", expand=True)
    _pw(tk.Frame(adv_outer, bg=ISA_BG_BTN_HOVER, height=1), "top", fill="x")
    adv_b = _pw(tk.Frame(adv_outer, bg=ISA_BG_CARD, padx=card_pad[0], pady=card_pad[1]), "top", fill="both", expand=True)
    _cfg_cols(adv_b, (1, 1, 1, 1, 1), uniform="r5")
    for ri, mn in ((0, rh1), (1, rh2), (2, rh3)): adv_b.rowconfigure(ri, minsize=mn, weight=0)
    def _toggle_adv_card(open_state = None):
        adv_st[0] = (not adv_st[0]) if open_state is None else bool(open_state)
        (adv_b.pack(side="top", fill="both", expand=True) if adv_st[0] else adv_b.pack_forget())
        app.btn_lqr_adv_toggle.configure(text=("▾ TÙY CHỈNH NÂNG CAO (PA7 · NOTCH · Kp)" if adv_st[0] else "▸ TÙY CHỈNH NÂNG CAO (PA7 · NOTCH · Kp)"))
    app.btn_lqr_adv_toggle.configure(command=_toggle_adv_card)
    adv_outer.toggle, adv_outer.is_open = _toggle_adv_card, lambda: adv_st[0]
    san_v, app.vib_param_entries = getattr(app, "sanitize_vib_entries", None), []
    for i, (plbl, pvar) in enumerate((("fn1", app.vib_fn1_var), ("ζ1", app.vib_zeta1_var), ("fn2", app.vib_fn2_var), ("ζ2", app.vib_zeta2_var), ("Q", app.vib_notch_q_var))):
        px_c = (0, 2) if i == 0 else ((2, 0) if i == 4 else (2, 2))
        cell = _gw(tk.Frame(adv_b, bg=ISA_BG_CARD), 0, i, "nsew", px_c, row_gap)
        cell.columnconfigure(1, weight=1)
        cell.rowconfigure(0, weight=1)
        _gw(tk.Label(cell, text=plbl, font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_SECONDARY, anchor="w"), 0, 0, "w", (0, 4))
        ev = _gw(ttk.Entry(cell, textvariable=pvar, width=5, justify="center", font=FONT_UI), 0, 1, "nsew")
        if san_v is not None: _bind_events(ev, ("<Return>", "<FocusOut>"), san_v)
        app.vib_param_entries.append(ev)
    a_r1 = _gw(tk.Frame(adv_b, bg=ISA_BG_CARD), 1, 0, "nsew", 0, row_gap, columnspan=5)
    a_r1.columnconfigure(0, weight=0)
    for idx in range(6):
        a_r1.columnconfigure(1 + idx * 2, weight=1, uniform="r6")
        if idx < 5: a_r1.columnconfigure(2 + idx * 2, weight=0, minsize=4)
    a_r1.rowconfigure(0, weight=1)
    _gw(tk.Label(a_r1, text="Kp:", font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_SECONDARY), 0, 0, "w", (0, 6))
    app.lqr_kp_entries, san_l = [], getattr(app, "sanitize_lqr_entries", None)
    for idx in range(6):
        cell_k = _gw(tk.Frame(a_r1, bg=ISA_BG_CARD), 0, 1 + idx * 2, "nsew")
        cell_k.columnconfigure(1, weight=1)
        cell_k.rowconfigure(0, weight=1)
        _gw(tk.Label(cell_k, text=f"K{idx + 1}", font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY, width=2, anchor="w"), 0, 0, "w", (0, 3))
        ent = _gw(ttk.Entry(cell_k, textvariable=app.lqr_kp_vars[idx], width=4, justify="center", font=FONT_UI), 0, 1, "nsew")
        if san_l is not None: _bind_events(ent, ("<Return>", "<FocusOut>"), san_l)
        app.lqr_kp_entries.append(ent)
    app.chk_lqr_autopoll = _gw(make_toggle_btn(adv_b, "Đọc 4 Hz", app.lqr_autopoll_var, compact=True, role_on="success", role_off="toggle_muted", tooltip="Tự động thăm dò chẩn đoán LQR (0x31) và Rung/FFT (0x33) ở 4 Hz khi đã kết nối."), 2, 0, "nsew", (0, 2), 0)
    app.chk_enc_strict = _gw(make_toggle_btn(adv_b, "Khóa Enc", app.vib_flag_vars["enc_strict"], command=app.on_vib_ui_changed, compact=True, role_on="success", role_off="toggle_muted", tooltip=_VIB_ENC_STRICT_SPEC[2]), 2, 1, "nsew", (2, 2), 0)
    app.btn_vib_est = _gw(make_btn(adv_b, "Ước lượng", app.estimate_pose_vibration_freqs, role="neutral", compact=True, tooltip="Ước lượng tần số riêng fn1/fn2 theo tư thế robot hiện tại."), 2, 2, "nsew", (2, 2), 0)
    app.btn_res_apply_feed = _gw(make_btn(adv_b, "Feed an toàn", app.apply_safe_resonance_feed, role="neutral", compact=True, tooltip="Áp dụng mức Feed an toàn tránh vùng cộng hưởng Campbell."), 2, 3, "nsew", (2, 2), 0)
    app.btn_lqr_reset = _gw(make_btn(adv_b, "Mặc định", app.reset_lqr_defaults, role="neutral", compact=True, tooltip="Khôi phục thông số mặc định: LQR BẬT (Gain 1.20, Kp=1.00) + Chống rung PA7 BẬT (fn1=12.252, fn2=14.539 Hz, Q=4.5)."), 2, 4, "nsew", (2, 0), 0)
    def _build_kpi_hdr(hdr):
        kpi_row = _pw(tk.Frame(hdr, bg=ISA_BG_SURFACE), "right", (4, 6), 2)
        px_k = (0, 4 if cd else 5)
        _pack_pills(kpi_row, app, (
            ("lbl_lqr_mcu_mode", app.lqr_diag_mode_var, ISA_BG_CARD, ISA_TEXT_PRIMARY, "left", px_k),
            ("lbl_lqr_wcet", app.lqr_diag_wcet_var, ISA_BG_CARD, ISA_TEXT_PRIMARY, "left", px_k),
            ("lbl_vib_resguard", app.vib_resguard_scale_var, ISA_BG_CARD, ISA_TEXT_PRIMARY, "left", px_k),
            ("lbl_vib_dom", app.vib_dom_peak_var, ISA_BG_CARD, ISA_TEXT_PRIMARY, "left", px_k),
            ("lbl_lqr_enc_rms", app.lqr_enc_rms_var, ISA_BG_CARD, ISA_TEXT_PRIMARY, "left", 0),
        ), compact=cd)
    _, b2 = _make_card_at(tab, "GIÁM SÁT THỜI GIAN THỰC (6 KHỚP K1..K6)", 1, 0, "nsew", 0, py_b, pad=(8, 6), compact=cd, rows=((0, 1),), header_builder=_build_kpi_hdr)
    pad_t = (5, 2) if hi_dpi else ((6, 3) if cd else (8, 4))
    diag_keys = ("tau", "d_hat", "enc_err", "w_trim", "vib_rms", "peak_hz")
    app.lqr_diag_cells = _build_diag_grid(b2, "Thông số / Khớp", "K{}", 152 if cd else 164, "jcol", (
        ("tau", "Mô-men LQR (N·m)"),
        ("d_hat", "Nhiễu DOB (N·m)"),
        ("enc_err", "Sai số Encoder (°)"),
        ("w_trim", "Bù tốc w_trim (°/s)"),
        ("vib_rms", "Rung RMS (°)"),
        ("peak_hz", "Đỉnh FFT (Hz)"),
    ), app.lqr_diag_vars, FONT_UI_BOLD, hdr_pad=pad_t, lbl_pad=pad_t, cell_pad=pad_t, center_keys=diag_keys, row_in_parent=0)
    app.vib_diag_cells = {"rms": app.lqr_diag_cells["vib_rms"], "peak_hz": app.lqr_diag_cells["peak_hz"]}
    def _build_res_hdr(hdr):
        app.lbl_res_badge = _pw(_make_pill(hdr, app.res_warning_badge_var, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY, compact=cd), "left", (6, 4), 2)
    _, b3 = _make_card_at(tab, "PHÂN TÍCH CỘNG HƯỞNG CAMPBELL (K1/K2/K3)", 2, 0, "nsew", pad=(8, 6), compact=cd, rows=((0, 1),), header_builder=_build_res_hdr)
    app.txt_res_report, app.scr_res_report = _build_scrolled_view(b3, tk.Text, r=0, c=0, width=56 if cd else 68, height=4 if hi_dpi else 5, wrap="word", font=FONT_UI, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, relief="flat", bd=0, highlightthickness=1, highlightbackground=ISA_BORDER_CARD, padx=6, pady=4)
    app.txt_res_report.insert("1.0", ("Dải vận tốc cộng hưởng cần tránh (PA7 · 4000 PPR) — bấm [TÍNH] hoặc [Phân tích QĐ]:\n" "• K1 (lắc đế): tránh [2.02..3.51] & [52.07..70.45] °/s | Khuyên dùng: 6.0..42.0 °/s\n" "• K2: tránh [1.06..3.39], [15.89..21.50] & [31.78..42.99] °/s | Khuyên dùng: 4.5..15.0 °/s\n" "• K3: tránh [1.01..3.23], [11.12..15.05] & [19.73..30.10] °/s | Khuyên dùng: 4.0..11.0 °/s"))
    app.txt_res_report.configure(state="disabled")
    return outer
build_tab_lqr_encoder = build_tab_lqr_vib_unified
# ======================================================================
# Lazy-Loaded Runtime Controllers (giữ cold import realtime_gon < 150 ms)
# ======================================================================
def _log_ret(app, msg, tag, ret = False):
    app._log(msg, tag)
    return ret
def _apply_lqr_vib_ui_values(app, lqr_mode, gain_scale, lqr_flags, axis_kp, shaper_mode, vib_flags, fn1, z1, fn2, z2, nq):
    lqr_m, sh_m, g_val = max(0, min(len(LQR_MODE_CHOICES) - 1, int(lqr_mode))), max(0, min(len(VIB_MODE_CHOICES) - 1, int(shaper_mode))), float(gain_scale)
    lqr_on, vib_on = bool(lqr_m > 0), bool(sh_m > 0 and (bool(int(vib_flags) & VIB_FLAG_SHAPER) or sh_m == 5))
    if hasattr(app, "lqr_enabled_var"): app.lqr_enabled_var.set(lqr_on)
    if hasattr(app, "vib_enabled_var"): app.vib_enabled_var.set(vib_on)
    app.lqr_mode_label_var.set(LQR_MODE_CHOICES[lqr_m])
    app._syncing_gain_slider = True
    try:
        app.lqr_gain_scale_var.set(f"{g_val:.2f}")
        if (sl_v := getattr(app, "lqr_gain_slider_var", None)) is not None: sl_v.set(min(2.0, max(0.05, g_val)))
    finally: app._syncing_gain_slider = False
    for vmap, bits, mask in ((app.lqr_flag_vars, _LQR_FLAG_BITS, int(lqr_flags)), (app.vib_flag_vars, _VIB_FLAG_BITS, int(vib_flags))):
        for fk, bit in bits:
            if fk in vmap: vmap[fk].set(bool(mask & bit))
    for i, kp_v in enumerate(tuple(axis_kp)[:6]): app.lqr_kp_vars[i].set(f"{float(kp_v):.2f}")
    app.vib_mode_label_var.set(VIB_MODE_CHOICES[sh_m])
    for var, val, fmt in ((app.vib_fn1_var, fn1, ".3f"), (app.vib_zeta1_var, z1, ".3f"), (app.vib_fn2_var, fn2, ".3f"), (app.vib_zeta2_var, z2, ".3f"), (app.vib_notch_q_var, nq, ".1f")): var.set(format(float(val), fmt))
    app.on_lqr_ui_changed(mark_dirty=False)
    app.on_vib_ui_changed(mark_dirty=False)
    return lqr_m, sh_m, g_val
def app_reset_diag_ui_offline(app):
    """Đưa toàn bộ hiển thị chẩn đoán LQR/Vib/WCET/Header về trạng thái ngắt kết nối trung tính chuẩn ISA-101."""
    with suppress(Exception):
        for attr, val in (("hdr_wcet_pill_var", "WCET: — µs"), ("hdr_fw_pill_var", "FW: —"), ("lqr_diag_mode_var", "MCU Mode: Chưa kết nối"), ("lqr_diag_wcet_var", "WCET: — / 1000 µs"), ("lqr_enc_rms_var", "RMSE Enc: —°"), ("vib_resguard_scale_var", "ResGuard: 100%"), ("vib_dom_peak_var", "Đỉnh FFT: — Hz")):
            if (sv := getattr(app, attr, None)) is not None: sv.set(val)
        _cfg_colors(app, (("lbl_hdr_wcet_pill", ISA_BG_SURFACE, ISA_TEXT_PRIMARY), ("lbl_hdr_fw_pill", ISA_BG_SURFACE, ISA_TEXT_PRIMARY), ("lbl_lqr_wcet", ISA_BG_SURFACE, ISA_TEXT_PRIMARY), ("lbl_vib_resguard", ISA_BG_SURFACE, ISA_TEXT_PRIMARY)))
        for vmap_name, cmap_name in (("lqr_diag_vars", "lqr_diag_cells"), ("vib_diag_vars", "vib_diag_cells")):
            for vars_list in getattr(app, vmap_name, {}).values():
                for v in vars_list: v.set("—")
            for cells in getattr(app, cmap_name, {}).values():
                for cell in cells: cell.configure(bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY)
def app_flash_stm32_latest(app, base_python_dir, bat_path = None, *, show_dialog = True):
    if app._is_motion_busy() or bool(getattr(app, "brake_released", False)) or bool(getattr(app, "on", False)): return _log_ret(app, "CHẶN NẠP FIRMWARE: Hãy dừng robot, tắt ON và khóa PHANH PB14 trước khi nạp Firmware.", "STM32")
    if (prev_proc := getattr(app, "_flash_proc", None)) is not None and callable(getattr(prev_proc, "poll", None)):
        with suppress(Exception):
            if prev_proc.poll() is None: return _log_ret(app, "Trình nạp Firmware STM32 đang chạy — vui lòng chờ cửa sổ nạp hoàn tất.", "STM32")
    if bat_path:
        target_bat = os.path.normpath(bat_path)
        m = re.search(r"v(\d+)", os.path.basename(target_bat).lower())
        ver_tag = f"v{m.group(1)}" if m else (f"v{hv}" if (hv := _read_stm32_header_version_num(os.path.dirname(target_bat))) is not None else None)
    else:
        target_bat, ver_tag = find_latest_stm32_flash_bat(base_python_dir)
        if hasattr(app, "flash_btn_label_var"): app.flash_btn_label_var.set(f"NẠP {ver_tag}" if ver_tag else "NẠP FW")
    if not target_bat or not os.path.isfile(target_bat):
        expected_dir = os.path.normpath(os.path.join(base_python_dir, "..", "stm", "ENCODER"))
        if show_dialog:
            with suppress(Exception): __import__("tkinter.messagebox", fromlist=["showwarning"]).showwarning("Chưa có tệp nạp Firmware", f"Chưa tìm thấy tệp nạp nap_code_lqr_v*.bat hoặc nap_code_lqr.bat trong:\n{expected_dir}", parent=app.root)
        return _log_ret(app, f"KHÔNG TÌM THẤY nap_code_lqr_v*.bat / nap_code_lqr.bat tại {expected_dir}", "STM32")
    if show_dialog:
        confirmed = False
        with suppress(Exception):
            confirmed = bool(__import__("tkinter.messagebox", fromlist=["askyesno"]).askyesno("Xác nhận nạp Firmware STM32", f"Bạn có chắc muốn ngắt cổng COM hiện tại và nạp Firmware STM32 ({ver_tag or os.path.basename(target_bat)})?\n\nTệp nạp: {target_bat}\nĐảm bảo robot đã dừng hẳn, tắt ON và đã khóa PHANH PB14.", parent=app.root))
        if not confirmed: return _log_ret(app, "Đã hủy thao tác nạp Firmware STM32 theo xác nhận người vận hành.", "STM32")
    if app._is_link_open() or getattr(app, "connected", False) or (getattr(app, "link", None) is not None and app.link.is_open):
        app._log(f"Đang tự ngắt cổng COM trước khi nạp Firmware STM32 ({ver_tag or 'mới nhất'})...", "STM32")
        app.disconnect(silent=False, save_disconnect_pose=False)
    try:
        import subprocess
        kw_p = {"creationflags": getattr(subprocess, "CREATE_NEW_CONSOLE", 0)} if sys.platform == "win32" else {}
        app._flash_proc = subprocess.Popen((["cmd.exe", "/c", target_bat] if sys.platform == "win32" else [target_bat]), cwd=os.path.dirname(target_bat), **kw_p)
        return _log_ret(app, f"Đã khởi chạy trình nạp Firmware STM32 ({ver_tag or os.path.basename(target_bat)}): {target_bat}", "STM32", True)
    except Exception as exc:
        fmt_fn = getattr(app, "_format_operator_error_vi", None)
        return _log_ret(app, f"LỖI khởi chạy trình nạp Firmware: {fmt_fn(exc, 'khởi chạy trình nạp Firmware') if callable(fmt_fn) else exc}", "STM32")
def _safe_wire_vec6(raw):
    vals = list(raw) if isinstance(raw, (list, tuple)) else []
    def _one(j):
        with suppress(TypeError, ValueError): return float(vals[j]) if j < len(vals) else float("nan")
        return float("nan")
    return tuple(_one(j) for j in range(6))
def _safe_int_nonneg(raw, default = 0):
    with suppress(TypeError, ValueError):
        if math.isfinite(fv := float(raw)) and fv >= 0.0: return int(round(fv))
    return default
def app_apply_lqr_diag_dict(app, d, stamp):
    app._last_lqr_diag = dict(d)
    mode, flags = _safe_int_nonneg(d.get("mode", d.get("lqr_mode", 0)), 0), _safe_int_nonneg(d.get("flags", d.get("comp_flags", 0)), 0)
    wcet = _safe_int_nonneg(d.get("wcet_us", -1), -1)
    tau, dhat, e_enc, wtrim, vrms = (_safe_wire_vec6(d.get(k, (0.0,) * 6)) for k in ("tau_nm", "d_hat_nm", "enc_err_deg", "w_trim_deg_s", "vib_rms_deg"))
    app.lqr_diag_mode_var.set(f"MCU Mode: M{mode} ({bin(flags & 0xFF).count('1')}/8 cờ)")
    if hasattr(app, "hdr_lqr_pill_var"): app.hdr_lqr_pill_var.set("LQR: BẬT" if mode > 0 else "LQR: TẮT")
    app.lqr_diag_wcet_var.set(f"WCET: {wcet} / 1000 µs" if wcet >= 0 else "WCET: — / 1000 µs")
    app.hdr_wcet_pill_var.set(f"WCET: {wcet} µs" if wcet >= 0 else "WCET: — µs")
    wcet_bg, wcet_fg = _tier_colors(wcet, 450, 750) if wcet >= 0 else (ISA_BG_SURFACE, ISA_TEXT_PRIMARY)
    fin_enc = [v for v in e_enc if math.isfinite(v)]
    app.lqr_enc_rms_var.set(f"RMSE Enc: {math.sqrt(sum(v * v for v in fin_enc) / len(fin_enc)):.3f}°" if fin_enc else "RMSE Enc: —°")
    _cfg_colors(app, (("lbl_lqr_wcet", wcet_bg, wcet_fg), ("lbl_hdr_wcet_pill", wcet_bg, wcet_fg)))
    cells_e = getattr(app, "lqr_diag_cells", {}).get("enc_err")
    for j in range(6):
        for rk, vec, fmt in (("tau", tau, "+.2f"), ("d_hat", dhat, "+.2f"), ("enc_err", e_enc, "+.3f"), ("w_trim", wtrim, "+.2f"), ("vib_rms", vrms, ".3f")): app.lqr_diag_vars[rk][j].set(format(vec[j], fmt) if math.isfinite(vec[j]) else "—")
        if cells_e and j < len(cells_e):
            ebg, efg = _tier_colors(abs(e_enc[j]), 0.35, 1.0) if math.isfinite(e_enc[j]) else (ISA_BG_SURFACE, ISA_TEXT_MUTED)
            cells_e[j].configure(bg=ebg, fg=efg)
    with suppress(Exception):
        if (ring := app._ensure_lqr_vib_ring()) is not None and not bool(getattr(app, "paused", False)) and (t0_h := getattr(app, "_host_t0_s", None)) is not None and wcet >= 0 and all(math.isfinite(x) for vec in (tau, dhat, e_enc, wtrim, vrms) for x in vec):
            t_rel = max(0.0, float(stamp) - float(t0_h) - float(getattr(app, "_mcu_paused_total_ms", 0) or 0) * 1e-3)
            if math.isfinite(t_rel): ring.push_lqr_diag(t_rel, tau, dhat, e_enc, wtrim, vrms, float(wcet))
def app_apply_vib_diag_dict(app, d, _stamp):
    app._last_vib_diag = dict(d)
    sm, fl = _safe_int_nonneg(d.get("shaper_mode", d.get("mode", 0)), 0), _safe_int_nonneg(d.get("flags", 0), 0)
    rg_raw = d.get("res_guard_scale_permille", d.get("reserved", 1000))
    rg = _safe_int_nonneg(rg_raw if rg_raw not in (None, 0) else 1000, 1000) or 1000
    vrms, pfreq = _safe_wire_vec6(d.get("vib_rms_deg", (0.0,) * 6)), _safe_wire_vec6(d.get("peak_freq_hz", (0.0,) * 6))
    if hasattr(app, "hdr_vib_pill_var"):
        sh_eff = (sm != 0) and (bool(fl & VIB_FLAG_SHAPER) or sm == 5)
        app.hdr_vib_pill_var.set("Chống rung: BẬT" if sh_eff else "Chống rung: TẮT")
    app.vib_resguard_scale_var.set(f"ResGuard: {rg / 10.0:.1f}%")
    if hasattr(app, "lbl_vib_resguard"): app.lbl_vib_resguard.configure(bg=ISA_WARN_BG if rg < 995 else ISA_BG_SURFACE, fg=ISA_WARN_AMBER if rg < 995 else ISA_TEXT_PRIMARY)
    valid_idxs = [i for i in range(6) if math.isfinite(vrms[i])]
    dom_i = max(valid_idxs, key=lambda i: vrms[i]) if valid_idxs else -1
    app.vib_dom_peak_var.set(f"Đỉnh FFT: K{dom_i + 1} · {f'{pfreq[dom_i]:.2f} Hz' if math.isfinite(pfreq[dom_i]) else '— Hz'}" if dom_i >= 0 else "Đỉnh FFT: — Hz")
    cells_r = getattr(app, "lqr_diag_cells", {}).get("vib_rms")
    for j in range(6):
        app.vib_diag_vars["rms"][j].set(f"{vrms[j]:.3f}" if math.isfinite(vrms[j]) else "—")
        app.vib_diag_vars["peak_hz"][j].set(f"{pfreq[j]:.2f}" if math.isfinite(pfreq[j]) else "—")
        if "state" in app.vib_diag_vars: app.vib_diag_vars["state"][j].set("—" if not math.isfinite(vrms[j]) else ("ÊM" if vrms[j] <= 0.15 else ("RUNG NHẸ" if vrms[j] <= 0.45 else "RUNG CAO")))
        if cells_r and j < len(cells_r):
            rbg, rfg = _tier_colors(vrms[j], 0.15, 0.45) if math.isfinite(vrms[j]) else (ISA_BG_SURFACE, ISA_TEXT_MUTED)
            cells_r[j].configure(bg=rbg, fg=rfg)
def app_apply_resonance_report(app, report):
    app._last_resonance_check = dict(report)
    sev, safe_scale, has_warn = str(report.get("severity", "OK")).upper(), float(report.get("safe_feed_scale", 1.0)), bool(report.get("has_warning", False))
    badge_txt = f"Campbell: {sev} · Feed đề xuất {safe_scale * 100.0:.0f}%" if has_warn else "Campbell: AN TOÀN (100% Feed)"
    app.res_warning_badge_var.set(badge_txt)
    if hasattr(app, "lbl_res_badge"):
        bg_c, fg_c = (ISA_BG_SURFACE, ISA_TEXT_PRIMARY) if not has_warn else ((ISA_WARN_AMBER, "#ffffff") if sev in ("HIGH", "CRITICAL") else (ISA_WARN_BG, ISA_WARN_AMBER))
        app.lbl_res_badge.configure(bg=bg_c, fg=fg_c)
    if (txt := getattr(app, "txt_res_report", None)) is not None:
        lines, axes_info = [str(report.get("summary_vi", badge_txt))], report.get("axes")
        ax_items = ([(str(d.get("axis_name") or f"K{i + 1}"), d) for i, d in enumerate(axes_info[:3]) if isinstance(d, dict)] if isinstance(axes_info, (list, tuple)) else ([(k, axes_info[k]) for k in ("J1", "J2", "J3", "K1", "K2", "K3") if isinstance(axes_info.get(k), dict)] if isinstance(axes_info, dict) else []))
        for ax_nm, ax_d in ax_items:
            if seen_d := list(dict.fromkeys(desc for x in (ax_d.get("bands_hit") or ax_d.get("hits") or ()) if (desc := (str(x.get("detail_vi") or x.get("label_vi") or x.get("band_name") or "") if isinstance(x, dict) else str(x)).strip()))): lines.append(f"• {ax_nm}: " + " | ".join(seen_d[:2]))
        lines.append("Khuyên dùng PA7: K1 [6..42] °/s | K2 [4.5..15] °/s | K3 [4..11] °/s · 4000 PPR + PA7 2-Mode + Notch.")
        with suppress(Exception):
            txt.configure(state="normal")
            txt.delete("1.0", "end")
            txt.insert("1.0", "\n".join(lines))
            txt.configure(state="disabled")
def compute_resonance_report_from_pts(pts, vp, ppr_val):
    """Tính báo cáo cộng hưởng Campbell thuần NumPy (an toàn chạy trong worker thread P08, hỗ trợ scalar & 6-tuple)."""
    if pts is None or len(pts) < 3: return None
    import numpy as np
    from modules import vibration_shaper as _vs
    t_arr, q_arr = (pts._t_view, pts._q_view) if (hasattr(pts, "_t_view") and hasattr(pts, "_q_view")) else ((arr := np.asarray(pts, dtype=np.float64))[:, 0], arr[:, 1:7])
    dt = np.diff(t_arr)
    ppr_arg = tuple(float(x) for x in ppr_val) if isinstance(ppr_val, (tuple, list)) else float(ppr_val)
    return _vs.analyze_velocity_resonance(np.diff(q_arr, axis=0) / np.where(dt > 1e-6, dt, 1e-6)[:, None], fn1_hz=vp["fn1_hz"], fn2_hz=vp["fn2_hz"], zeta=vp["zeta1"], ppr=ppr_arg)
def app_run_trajectory_resonance_analysis(app, *, silent = False, sync = None):
    pts = app.points if (app.points is not None and len(app.points) >= 3) else app.checked_points
    if pts is None or len(pts) < 3: return _log_ret(app, "Chưa có quỹ đạo để phân tích cộng hưởng Campbell — hãy bấm NHẬP / GHÉP CHỮ và TÍNH trước", "CHỐNG RUNG", None) if not silent else None
    vp = app.get_vib_config_params()
    ppr_val = tuple(float(x) for x in app.get_advanced_ui_config()["axis_pprs"]) if hasattr(app, "get_advanced_ui_config") else float(app.motor_ppr_var.get() or 4000)
    def _on_ok(rep):
        if isinstance(rep, dict):
            app_apply_resonance_report(app, rep)
            if not silent: app._log(str(rep.get("summary_vi", "Đã hoàn tất phân tích cộng hưởng Campbell")), "CHỐNG RUNG")
        return rep
    def _on_err(exc):
        fmt_fn = getattr(app, "_format_operator_error_vi", None)
        return _log_ret(app, f"LỖI phân tích cộng hưởng: {fmt_fn(exc, 'phân tích cộng hưởng') if callable(fmt_fn) else exc}", "CHỐNG RUNG", None) if not silent else None
    if (not silent) and callable(run_bg := getattr(app, "_run_bg_job", None)): return run_bg(label="Phân tích cộng hưởng", work_fn=lambda: compute_resonance_report_from_pts(pts, vp, ppr_val), on_success=_on_ok, on_error=_on_err, sync=sync)
    try:
        return _on_ok(compute_resonance_report_from_pts(pts, vp, ppr_val))
    except Exception as exc: return _on_err(exc)
def _resolve_test_sample_path(app, raw_sel):
    dmap = getattr(app, "_test_sample_display_map", None)
    if not isinstance(dmap, dict) or raw_sel not in dmap:
        app._list_du_lieu_test_display_items()
        dmap = getattr(app, "_test_sample_display_map", {})
    fname = dmap.get(raw_sel, raw_sel)
    return fname, os.path.join(app._du_lieu_test_dir(), fname)
def app_build_frame_dieu_khien(app, parent):
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    frm, body = app._create_collapsible_section(parent, "ĐIỀU KHIỂN", "btn_toggle_dieu_khien", body_padding=(5, 2))
    app.frm_dieu_khien, hw_px, dk_py, en_py = _gw(frm, 3, 0, "ew"), (3 if cd else 5), (0 if hi_dpi else (2 if cd else 3)), (0 if hi_dpi else (1 if cd else 2))
    body.columnconfigure(0, weight=1)
    seq_tip = "Trình tự: EN1..6 → PHANH → ON → ĐẶT GỐC."
    ctl4 = _gw(ttk.Frame(body, style="Card.TFrame"), 0, 0, "ew", 0, (0, 2))
    _cfg_cols(ctl4, (1, 1, 1, 1), uniform="ctl4")
    for r_i, specs in (
        (0, (("btn_on", "ON", ISA_OFF_GRAY, app.toggle_on, False, f"Bật/tắt ON. {seq_tip}"), ("btn_brake", "PHANH", ISA_OFF_GRAY, app.toggle_brake, False, f"Mở/khóa Phanh PB14. {seq_tip}"), ("btn_set_home", "ĐẶT GỐC", ISA_OFF_GRAY, app.set_home_origin, False, f"Đặt gốc tọa độ. {seq_tip}"), ("btn_home", "HOME", ISA_OFF_GRAY, app.return_home, False, f"Đưa robot về HOME. {seq_tip}"))),
        (1, (("btn_run_qd", "CHẠY QĐ", ISA_OFF_GRAY, app.run_trajectory, False, f"Chạy quỹ đạo đã tính. {seq_tip}"), ("btn_pause", "TẠM DỪNG", ISA_OFF_GRAY, app.pause_motion, True, "Tạm dừng chuyển động."), ("btn_resume", "TIẾP TỤC", ISA_OFF_GRAY, app.resume_motion, True, "Tiếp tục chuyển động đã tạm dừng."), ("btn_en_all", "EN ALL", ISA_OFF_GRAY, app.toggle_all_drivers, False, f"Bật/tắt đồng loạt 6 driver EN1..EN6 (mask 0x3F/0x00). {seq_tip}"))),
    ):
        for ci, (attr, txt, bg_c, cmd, dis, tip_s) in enumerate(specs):
            setattr(app, attr, _gw(make_hw_btn(ctl4, txt, cmd, bg=bg_c, padx=hw_px, pady=dk_py, disabled=dis, tooltip=tip_s), r_i, ci, "ew", (0 if ci == 0 else 2, 0), (0, 2) if r_i == 0 else 0))
    app.btn_start_qd, app.btn_return_home = app.btn_run_qd, app.btn_home
    en_row = _gw(ttk.Frame(body, style="Card.TFrame"), 1, 0, "ew")
    _cfg_cols(en_row, (1,) * 6, uniform="en6")
    app.btn_en = [_gw(make_hw_btn(en_row, f"EN{idx + 1}", lambda ax=idx: app.toggle_driver(ax), bg=ISA_OFF_GRAY, padx=hw_px, pady=en_py, tooltip=f"Bật/tắt Driver EN{idx + 1}. {seq_tip}"), 0, idx, "ew", (0 if idx == 0 else 2, 0)) for idx in range(6)]
def app_build_frame_chay_tay(app, parent):
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    row_py = 1 if hi_dpi else 2
    frm, body = app._create_collapsible_section(parent, "CHẠY TAY", "btn_toggle_chay_tay", body_padding=(6, 4), extra_header_builder=lambda hdr: _set_aliases(app, _pw(make_btn(hdr, "ST/ENC: STEP", app.toggle_theta_sync_source, role="neutral", compact=True), "left", (4 if cd else 6, 2)), "btn_st_enc", "btn_sync_source"))
    app.frm_chay_tay = _gw(frm, 0, 0, "nsew")
    body.columnconfigure(0, weight=0, minsize=24)
    body.columnconfigure(1, weight=5)
    body.columnconfigure(2, weight=2, uniform="jog_pm")
    body.columnconfigure(3, weight=2, uniform="jog_pm")
    _gw(ttk.Label(body, text="", style="Hdr.TLabel"), 0, 0, "w")
    _gw(ttk.Label(body, text="θ (°)", style="Hdr.TLabel"), 0, 1, "n", 0, (0, 2))
    _set_aliases(app, _gw(ttk.Entry(body, textvariable=app.jog_step_deg_var, width=5 if cd else 6, justify="center"), 0, 2, "ew", (3, 0), (0, 2), columnspan=2), "ent_jog_step_deg", "ent_joint_jog_deg", "entry_joint_jog_deg")
    app.ent_theta, app.btn_minus, app.btn_plus = [], [], []
    def _mark_edit(_e=None):
        app._theta_dirty, app._theta_from_enc_unmodified = True, False
    for idx, h_def in enumerate(("0", "90", "0", "0", "-90", "0")):
        _gw(ttk.Label(body, text=f"K{idx + 1}", style="Hdr.TLabel"), idx + 1, 0, "w", (0, 4), row_py)
        et = _gw(ttk.Entry(body, width=6 if cd else 7, justify="center"), idx + 1, 1, "ew", (0, 4), row_py)
        et.insert(0, h_def)
        _bind_events(et, ("<KeyRelease>", "<<Paste>>"), _mark_edit)
        app.ent_theta.append(et)
        for col_b, txt_b, sgn, px, lst in ((2, "-", -1.0, (0, 2), app.btn_minus), (3, "+", +1.0, (2, 0), app.btn_plus)): lst.append(_gw(make_btn(body, txt_b, lambda ax=idx, s=sgn: app.jog_joint_step(ax, s), role="neutral", compact=cd, width=4), idx + 1, col_b, "ew", px, row_py))
    act_box = _gw(ttk.Frame(body, style="Card.TFrame"), 7, 0, "ew", 0, (4 if cd else 6, 0), columnspan=4)
    _cfg_cols(act_box, (1, 1), uniform="man_act")
    for ci, (attr, txt, role_a, cmd, px) in enumerate((("btn_save_angle", "LƯU GÓC", "neutral", app.save_current_angle_as_origin, (0, 3)), ("btn_run", "CHẠY", "primary", app.run_manual_angles, (3, 0)))): setattr(app, attr, _gw(make_btn(act_box, txt, cmd, role=role_a, compact=cd), 0, ci, "ew", px, row_py, ipady=2 if not hi_dpi else 0))
    cj_box = _gw(ttk.Frame(body, style="Card.TFrame"), 8, 0, "ew", 0, (4 if cd else 6, 0), columnspan=4)
    _cfg_cols(cj_box, (1,) * 6, uniform="cj_col")
    cj_hdr = _gw(ttk.Frame(cj_box, style="Card.TFrame"), 0, 0, "ew", 0, (0, 3), columnspan=6)
    _pw(ttk.Label(cj_hdr, text="Jog TCP/Bút:", style="Hdr.TLabel"), "left", (0, 4))
    for lbl_s, attr, alias, var, px in (("Δmm", "ent_jog_mm", "entry_cart_jog_mm", app.cart_jog_step_mm_var, (2, 6)), ("Δ°", "ent_jog_deg", "entry_cart_jog_deg", app.cart_jog_step_deg_var, (2, 0))):
        _pw(ttk.Label(cj_hdr, text=lbl_s, style="Card.TLabel"))
        _set_aliases(app, _pw(ttk.Entry(cj_hdr, textvariable=var, width=4, justify="center"), "left", px), attr, alias)
    app.cart_jog_buttons = {lbl_j: _gw(make_btn(cj_box, lbl_j, lambda a=ax_j, s=sgn_j: app.jog_tcp(a, s), role="neutral", compact=True), row_i, col_i, "ew", 1, py) for row_i, py, specs in ((1, row_py, (("-X", "x", -1.0), ("+X", "x", 1.0), ("-Y", "y", -1.0), ("+Y", "y", 1.0), ("-Z", "z", -1.0), ("+Z", "z", 1.0))), (2, 0, (("-R", "roll", -1.0), ("+R", "roll", 1.0), ("-P", "pitch", -1.0), ("+P", "pitch", 1.0), ("-Yw", "yaw", -1.0), ("+Yw", "yaw", 1.0)))) for col_i, (lbl_j, ax_j, sgn_j) in enumerate(specs)}
def app_build_frame_goc(app, parent, goc_row_keys):
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    def _build_goc_hdr(hdr):
        app.lbl_singularity_hud = tk.Label(hdr, textvariable=_ensure_str_var(app, "singularity_hud_var", ""), font=FONT_UI_BOLD, bg=ISA_WARN_SOFT, fg=ISA_WARN_AMBER, padx=4, pady=0, relief="flat", bd=0)
        attach_tooltip(app.lbl_singularity_hud, "Cảnh báo cận kỳ dị cổ tay (|q5| < 8°): tốc độ quay K4/K6 có thể tăng đột biến.")
    frm, body = app._create_collapsible_section(parent, "GÓC", "btn_toggle_goc", initial_open=True, body_padding=(4, 3) if cd else (6, 4), extra_header_builder=_build_goc_hdr)
    app.frm_goc = _gw(frm, 0, 0, "nsew")
    body.columnconfigure(0, weight=1)
    body.rowconfigure(0, weight=1)
    tbl = _gw(tk.Frame(body, bg=ISA_BORDER_CARD, bd=0), 0, 0, "nsew")
    tbl.columnconfigure(0, weight=0, minsize=26 if cd else 30)
    _cfg_cols(tbl, (1, 1), uniform="goc_col", start=1)
    for ci, txt, anch in ((0, "", "center"), (1, "STEP", "center"), (2, "ENCODER", "center")):
        _gw(tk.Label(tbl, text=txt, font=FONT_UI_BOLD, bg=ISA_BG_BTN_HOVER, fg=ISA_TEXT_PRIMARY, anchor=anch, padx=4, pady=2 if cd else 3), 0, ci, "nsew", (1 if ci == 0 else 0, 1), (1, 1))
    app.lbl_goc_step, app.lbl_goc_enc = {}, {}
    for r_idx, row_key in enumerate(goc_row_keys, start=1):
        tbl.rowconfigure(r_idx, weight=1)
        is_tcp, is_sep = (row_key in ("R", "P", "Y", "x", "y", "z")), (row_key in ("R", "x"))
        r_py = (2 if is_sep else 0, 1)
        lbl_bg = ISA_BG_SURFACE if is_tcp else ISA_BG_CARD
        _gw(tk.Label(tbl, text=row_key, font=FONT_UI_BOLD if is_tcp else FONT_UI, bg=lbl_bg, fg=ISA_TEXT_SECONDARY if is_tcp else ISA_TEXT_PRIMARY, anchor="center", padx=3, pady=1), r_idx, 0, "nsew", (1, 1), r_py)
        for col_i, vmap, store, bg_col in ((1, app.goc_step_vars, app.lbl_goc_step, ISA_BG_CARD if not is_tcp else ISA_BG_SURFACE), (2, app.goc_enc_vars, app.lbl_goc_enc, ISA_BG_SURFACE if not is_tcp else ISA_BG_CARD)):
            store[row_key] = _gw(tk.Label(tbl, textvariable=vmap[row_key], font=FONT_UI_BOLD if is_tcp else FONT_UI, bg=bg_col, fg=ISA_TEXT_PRIMARY, anchor="e", bd=0, padx=4 if cd else 6, pady=1), r_idx, col_i, "nsew", (0, 1), r_py)
    btn_bar = _gw(ttk.Frame(body, style="Card.TFrame"), 1, 0, "ew", 0, (4 if cd else 6, 0))
    _cfg_cols(btn_bar, (1, 1), uniform="goc_act")
    for ci, (attr, txt, role_g, cmd, px) in enumerate((("btn_open_3d_robot", "3D ROBOT", "neutral", app.open_3d_robot_window, (0, 3)), ("btn_open_charts", "BIỂU ĐỒ", "primary", app.open_charts_window, (3, 0)))): setattr(app, attr, _gw(make_btn(btn_bar, txt, cmd, role=role_g, compact=cd), 0, ci, "ew", px, 0, ipady=2 if not hi_dpi else 0))
def app_build_frame_cau_hinh_nang_cao(app, parent, choices):
    """U03/B2-PY-03/K8/M51-08: 2 hàng × 5 cột gọn, 0 cắt Combobox/Button & req_w <= 1220px ở 120/144 DPI."""
    cd, hi_dpi, ry = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35, 1
    frm, body = app._create_collapsible_section(parent, "CẤU HÌNH NÂNG CAO", "btn_toggle_cau_hinh_nang_cao", initial_open=False, body_padding=(2, 1) if hi_dpi else ((3, 1) if cd else (6, 2)))
    app.frm_cau_hinh_nang_cao = app.frm_adv_config = _gw(frm, 2, 0, "ew", 0, (0, 1), columnspan=4)
    app.btn_toggle_adv = app.btn_toggle_cau_hinh_nang_cao
    body.columnconfigure(10, weight=1)
    px_l, px_g, px_s = (0, 1 if hi_dpi else (2 if cd else 4)), (0, 2 if hi_dpi else (3 if cd else 5)), (0, 1 if hi_dpi else (2 if cd else 4))
    w_s, w_m, w_d6 = (6 if hi_dpi else (8 if cd else 10)), (7 if hi_dpi else (9 if cd else 11)), (10 if hi_dpi else (12 if cd else 16))
    for r_i, c_i, lbl_t, var, vals, w_cb, px, on_sel, names in ((0, 0, "Vi bước", app.motor_ppr_var, choices["ppr"], w_s, px_g, app._on_ppr_changed, ("cmb_ppr", "motor_ppr_selector")), (0, 2, "Chu kỳ" if hi_dpi else "Chu kỳ PVT", app.pvt_dt_var, choices["pvt_dt"], w_m, px_s, None, ("cmb_pvt_dt", "pvt_dt_selector", "cmb_pvt_period")), (1, 2, "Bo góc" if hi_dpi else "Bo góc G2", app.corner_blend_var, choices["corner_blend"], w_m, px_s, None, ("cmb_corner_blend", "corner_blend_selector")), (0, 7, "Đàn hồi" if hi_dpi else "Bù đàn hồi", app.compliance_ff_var, choices["compliance"], w_m, px_s, None, ("cmb_compliance", "compliance_ff_selector")),):
        _gw(ttk.Label(body, text=lbl_t, style="Card.TLabel"), r_i, c_i, "w", px_l, ry)
        cb = _gw(ttk.Combobox(body, textvariable=var, values=vals, width=w_cb, state="readonly"), r_i, c_i + 1, "ew", px, ry)
        if on_sel is not None: cb.bind("<<ComboboxSelected>>", lambda _e=None, fn=on_sel: fn())
        _set_aliases(app, cb, *names)
    for r_i, c_i, lbl_t, cb_var, cb_vals, cb_w, evs, cb_fn, cb_names, btn_t, btn_fn, btn_names in ((1, 0, "K6 (1:1)", app.k6_ppr_var, choices["k6_ppr"], w_s, ("<<ComboboxSelected>>",), app._on_ppr_changed, ("cmb_k6_ppr", "k6_ppr_selector", "cmb_ppr_k6"), "K6 3200", lambda: app.set_k6_ppr("3200"), ("btn_k6_3200", "btn_k6_3200_quick")), (1, 5, "Bút d6" if hi_dpi else "Đầu bút d6", app.dh_profile_var, app._dh_d6_choices, w_d6, ("<<ComboboxSelected>>", "<Return>", "<FocusOut>"), app._on_dh_d6_changed, ("cmb_dh_d6", "dh_profile_selector"), "Sửa d6", app.toggle_edit_d6, ("btn_edit_d6",)),):
        _gw(ttk.Label(body, text=lbl_t, style="Card.TLabel"), r_i, c_i, "w", px_l, ry)
        cell = _gw(ttk.Frame(body, style="Card.TFrame"), r_i, c_i + 1, "ew", px_g, ry)
        cell.columnconfigure(0, weight=1)
        cb = _gw(ttk.Combobox(cell, textvariable=cb_var, values=cb_vals, width=cb_w, state="readonly"), 0, 0, "ew", (0, 2))
        _bind_events(cb, evs, cb_fn)
        _set_aliases(app, cb, *cb_names)
        _set_aliases(app, _gw(make_btn(cell, btn_t, btn_fn, role="neutral", compact=True), 0, 1, "e"), *btn_names)
    for sep_attr, col_s in (("sep_adv_1", 4), ("sep_adv_2", 9)): setattr(app, sep_attr, _gw(tk.Frame(body, bg=ISA_BORDER_CARD, width=1), 0, col_s, "ns", 1 if hi_dpi else (2 if cd else 4), ry, rowspan=2))
    _gw(ttk.Label(body, text="Trễ" if hi_dpi else "Trễ bút", style="Card.TLabel"), 0, 5, "w", px_l, ry)
    lp_cell = _gw(ttk.Frame(body, style="Card.TFrame"), 0, 6, "ew", px_g, ry)
    ent_lag = _pw(ttk.Entry(lp_cell, textvariable=app.brush_lag_var, width=3 if hi_dpi else (4 if cd else 5), justify="center"), "left", (0, 2 if hi_dpi else (3 if cd else 6)))
    if hasattr(app, "sanitize_brush_lag_entry"): _bind_events(ent_lag, ("<Return>", "<FocusOut>"), app.sanitize_brush_lag_entry)
    _set_aliases(app, ent_lag, "ent_brush_lag", "entry_brush_lag", "ent_lag_mm")
    _pw(ttk.Label(lp_cell, text="Đế" if hi_dpi else "Lót đế", style="Card.TLabel"), "left", (0, 2 if cd else 3))
    app.ent_base_pad_mm = _pw(ttk.Entry(lp_cell, textvariable=app.base_pad_mm_var, width=3 if hi_dpi else (4 if cd else 5), justify="center"))
    _bind_events(app.ent_base_pad_mm, ("<Return>", "<FocusOut>"), app._on_base_pad_changed)
    attach_tooltip(app.ent_base_pad_mm, "Chiều cao tấm lót đế bổ sung vào d1 (mm, [0..200]).")
    _set_aliases(app, _gw(make_toggle_btn(body, "Shaper PC", app.use_zvd_var, command=app._on_shaper_check_toggled, compact=True, tooltip="Input Shaper lọc trên PC trước khi xuất PVT (độc lập với Chống rung MCU ở Tab 2; nếu bật sẽ tự tắt Shaper MCU khi chạy để tránh double-shaping)."), 1, 7, "w", px_l, ry), "chk_shaper", "chk_use_zvd")
    cb_sh = _gw(ttk.Combobox(body, textvariable=app.shaper_mode_var, values=choices["shaper"], width=w_m, state="readonly"), 1, 8, "ew", px_s, ry)
    cb_sh.bind("<<ComboboxSelected>>", lambda _e=None: app._on_shaper_combo_selected())
    _set_aliases(app, cb_sh, "cmb_shaper", "shaper_mode_selector")
    for r_i, specs in (
        (0, (("PVT Q17", app.use_pvt_var, None, px_s, "Phát quỹ đạo theo chuẩn PVT Q17.46 (CMD 0x26) mượt không giật bước.", ("chk_pvt", "chk_use_pvt", "chk_pvt_q17")),
             ("Gom PVT", app.use_adaptive_pvt_var, None, px_s, "Gom các đoạn PVT thẳng hàng để tăng hiệu suất đệm phát xung STM32.", ("chk_adaptive_pvt", "chk_pvt_pack")),
             ("Q46 PC", app.use_host_q46_var, None, 0, "Tiền tính đa thức Q17.46 trên PC (CMD 0x2A) giảm tải cho STM32.", ("chk_host_q46", "chk_pvt_q46")))),
        (1, (("TOPP-RA", app.use_toppra_var, None, px_s, "Tối ưu tốc độ theo biên mô-men thực tế TOPP-RA 45V NEMA 23.", ("chk_toppra", "chk_use_toppra")),
             ("Lưu CSV", app.telemetry_csv_var, app._on_telemetry_csv_toggled, px_s, "Lưu nhật ký Telemetry ra tệp CSV đệm trong quá trình chạy robot.", ("chk_telemetry_csv", "chk_telemetry")),
             ("Soft-Lim", app.soft_limits_var, app._on_soft_limits_toggled, 0, "Bật/tắt Giới hạn mềm góc khớp trên STM32 (CMD 0x36/0x37, v515+).", ("chk_soft_limits",)))),
    ):
        row_f = _gw(ttk.Frame(body, style="Card.TFrame"), r_i, 10, "w", 0, ry)
        for txt, var, cmd, px, tip, names in specs: _set_aliases(app, _pw(make_toggle_btn(row_f, txt, var, command=cmd, compact=True, tooltip=tip), "left", px), *names)
        if r_i == 1: app.btn_clear_soft_limits = make_btn(row_f, "Xóa chốt SL", app.clear_soft_limits_trip, role="warning", compact=True, tooltip="Xóa chốt chạm giới hạn mềm MCU (CMD 0x36 clear_trip=True).")
def app_build_frame_thong_bao(app, parent):
    cd = bool(getattr(app, "_compact_dpi", False))
    def _build_hdr(hdr):
        for attr, txt, cmd, px in (("btn_clear_log", "XÓA", app.clear_log, (4 if cd else 8, 2)), ("btn_copy_log", "CHÉP", app.copy_log, (0, 2)), ("btn_expand_log", "▲ MỞ RỘNG", app._toggle_expand_log, (0, 2))): setattr(app, attr, _pw(make_btn(hdr, txt, cmd, role="neutral", compact=True), "left", px))
        if hasattr(app, "auto_scroll_var"): app.chk_auto_scroll = _pw(make_toggle_btn(hdr, "Tự cuộn", app.auto_scroll_var, compact=True, tooltip="Tự động cuộn xuống dòng nhật ký mới nhất khi có thông báo."), "left", (2 if cd else 4, 2))
        app.pbar_bg_job = ttk.Progressbar(hdr, mode="indeterminate", length=95 if cd else 110)
        app.lbl_bg_job = tk.Label(hdr, textvariable=_ensure_str_var(app, "_bg_job_status_var", ""), font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY, anchor="e")
    frm, body = app._create_collapsible_section(parent, "THÔNG BÁO", "btn_toggle_thong_bao", initial_open=True, body_padding=(3, 1) if cd else (4, 2), extra_header_builder=_build_hdr)
    app.frm_thong_bao = _gw(frm, 0, 0, "nsew")
    body.columnconfigure(0, weight=1)
    body.rowconfigure(0, weight=1)
    app.txt_log, app.scr_log = _build_scrolled_view(body, tk.Text, r=0, c=0, height=2, wrap="word", font=FONT_UI, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, relief="flat", bd=0, highlightthickness=1, highlightbackground=ISA_BORDER_CARD, padx=4 if cd else 6, pady=1 if cd else 2, state="disabled")
    for tag, kw in (("info", {"foreground": ISA_TEXT_PRIMARY}), ("success", {"foreground": ISA_READY_GREEN, "font": FONT_UI_BOLD}), ("warning", {"foreground": ISA_WARN_AMBER, "background": ISA_WARN_BG, "font": FONT_UI_BOLD}), ("error", {"foreground": ISA_ALARM_DARK, "background": ISA_ALARM_SOFT, "font": FONT_UI_BOLD})):
        app.txt_log.tag_configure(tag, **kw)
    for ev, fn in (("<MouseWheel>", app._on_log_mousewheel), ("<Button-4>", lambda _e: app._scroll_log_units(-3)), ("<Button-5>", lambda _e: app._scroll_log_units(3))): app.txt_log.bind(ev, fn)
_APP_HELPER_EXPORTS = frozenset((
    "app_apply_base_pad_and_d6", "app_apply_preset", "app_build_feed_and_hw_strip", "app_build_frame_canh_bao", "app_build_frame_ket_noi", "app_build_frame_quy_dao", "app_build_frame_thong_so", "app_build_ui", "app_check_trajectory", "app_clear_estop_latch", "app_close_charts_window",
    "app_compose_quick_vietnamese_text", "app_compute_planned_xyz_rpy_cached", "app_compute_trajectory", "app_create_collapsible_section", "app_get_live_or_sim_fft", "app_get_lqr_config_params", "app_get_lqr_plot_snapshot", "app_get_vib_config_params", "app_invalidate_bg_jobs", "app_jog_cartesian_openloop", "app_load_raw_d2_file", "app_load_selected_test_sample",
    "app_on_vib_ui_changed", "app_open_3d_robot_window", "app_open_lqr_live_window", "app_open_vibration_fft_window", "app_open_views_cartesian_window", "app_open_views_joint_window", "app_parse_manual_segment_times", "app_poll_bg_jobs", "app_reset_all_charts_zoom", "app_reset_lqr_defaults",
    "app_return_home", "app_run_bg_job", "app_run_manual_angles", "app_schedule_charts_refresh", "app_set_bg_job_ui", "app_show_disconnect_pose_dialog", "app_simulate_trajectory", "app_sync_chart_channel_bar", "app_sync_lqr_vib_independent_state", "app_toggle_section", "app_update_goc_table_ui",
))
def __getattr__(name):
    if name == "DEFAULT_LETTER_DIR": return get_default_letter_dir()
    if name in _APP_HELPER_EXPORTS:
        from modules import hmi_app_helpers as _ah
        val = getattr(_ah, name)
        globals()[name] = val
        return val
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
