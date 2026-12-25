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
FONT_UI_SM = (UI_FONT_FAMILY, 9)
FONT_UI_SM_BOLD = (UI_FONT_FAMILY, 9, "bold")
FONT_KPI_VAL = (UI_FONT_FAMILY, 11, "bold")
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
    def __init__(self, widget, text, delay_ms = 250):
        self.widget, self.text, self.delay_ms, self._aid, self._tip = widget, str(text), int(delay_ms), None, None
        with suppress(Exception):
            for ev, cb in (("<Enter>", self._schedule), ("<Leave>", self._hide), ("<ButtonPress>", self._hide), ("<FocusOut>", self._hide), ("<Unmap>", self._hide), ("<Destroy>", self._on_destroy)): widget.bind(ev, cb, add="+")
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
            px, py = self.widget.winfo_pointerx(), self.widget.winfo_pointery()
            wx, wy, ww, wh = self.widget.winfo_rootx(), self.widget.winfo_rooty(), self.widget.winfo_width(), self.widget.winfo_height()
            x, y = (px + 14, py + 18) if (wx <= px <= wx + ww and wy <= py <= wy + wh) else (wx + min(max(ww // 4, 8), 40), wy + wh + 6)
            tip = tk.Toplevel(self.widget)
            tip.wm_overrideredirect(True)
            with suppress(Exception): tip.wm_attributes("-topmost", True)
            tip.configure(bg="#475569", bd=0)
            tk.Label(tip, text=self.text, justify="left", bg="#1e293b", fg="#f8fafc", font=FONT_UI_SM, wraplength=340, padx=8, pady=5, relief="flat", bd=0).pack(padx=1, pady=1)
            tip.update_idletasks()
            sw, sh, tw, th = tip.winfo_screenwidth(), tip.winfo_screenheight(), tip.winfo_reqwidth(), tip.winfo_reqheight()
            x = max(8, min(x, sw - tw - 8))
            y = max(8, (wy - th - 6) if (y + th > sh - 8 and wy - th - 6 >= 8) else min(y, sh - th - 8))
            tip.wm_geometry(f"+{x}+{y}")
            self._tip = tip
    def _hide(self, _ev=None):
        self._cancel()
        if (tip := self._tip) is not None:
            self._tip = None
            with suppress(Exception): tip.destroy()
    def _on_destroy(self, ev=None):
        self._hide()
        if ev is None or getattr(ev, "widget", None) is self.widget:
            with suppress(Exception):
                if isinstance(reg := getattr(self.widget.winfo_toplevel(), "_app_tooltips", None), dict): reg.pop(self.widget, None)
ToolTip = IndustrialToolTip
def attach_tooltip(widget, text, *, registry = None):
    """Lũy đẳng (B2-PY-10): tái sử dụng _isa_tooltip hiện có, ghi vào registry app._tooltips, 0 rò rỉ event binding."""
    txt = str(text or "").strip()
    if not txt: return None
    if isinstance(tip := getattr(widget, "_isa_tooltip", None), IndustrialToolTip): tip.text = txt
    else:
        tip = IndustrialToolTip(widget, txt)
        with suppress(Exception): widget._isa_tooltip = tip
    with suppress(Exception):
        reg = registry if isinstance(registry, dict) else getattr(widget.winfo_toplevel(), "_app_tooltips", None)
        if isinstance(reg, dict): reg[widget] = txt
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
    outer._title_lbl = _pw(tk.Label(hdr, text=title, font=FONT_UI_BOLD, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, anchor="w", padx=6 if compact else 8, pady=3 if compact else 5), "left")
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
def _set_kpi_tile_colors(w, bg_c, fg_c):
    tile = getattr(w, "_kpi_tile", None)
    if tile is not None:
        is_norm = (str(bg_c).lower() == ISA_BG_SURFACE)
        bdr_c = ISA_BG_BTN_HOVER if is_norm else (ISA_WARN_AMBER if str(bg_c).lower() in (ISA_WARN_BG, ISA_WARN_AMBER) else ISA_BORDER_CARD)
        tile.configure(bg=bg_c, highlightbackground=bdr_c)
        if (tl := getattr(w, "_kpi_title", None)) is not None:
            tl.configure(bg=bg_c, fg=ISA_TEXT_MUTED if is_norm else fg_c)
    w.configure(bg=bg_c, fg=fg_c)
def _cfg_colors(app, specs):
    for attr, bg_c, fg_c in specs:
        if (w := getattr(app, attr, None)) is not None: _set_kpi_tile_colors(w, bg_c, fg_c)
def _make_kpi_tile(parent, title_txt, textvariable, col, *, px=0, py=0, compact=False, tooltip=None):
    """Ô KPI chỉ đọc chuẩn Dashboard công nghiệp: nền #f8fafc, viền mảnh #e2e8f0, tiêu đề 9pt muted trên / giá trị 11pt bold dưới."""
    tile = _gw(tk.Frame(parent, bg=ISA_BG_SURFACE, highlightbackground=ISA_BG_BTN_HOVER, highlightthickness=1, bd=0, padx=7 if compact else 10, pady=4 if compact else 6), 0, col, "nsew", px, py)
    tile.columnconfigure(0, weight=1)
    lbl_t = _gw(tk.Label(tile, text=title_txt, font=FONT_UI_SM_BOLD, bg=ISA_BG_SURFACE, fg=ISA_TEXT_MUTED, anchor="w"), 0, 0, "ew", 0, (0, 1))
    lbl_v = _gw(tk.Label(tile, textvariable=textvariable, font=FONT_KPI_VAL, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, anchor="w"), 1, 0, "ew", 0, 0)
    lbl_v._kpi_tile, lbl_v._kpi_title = tile, lbl_t
    if tooltip:
        attach_tooltip(lbl_t, tooltip)
        attach_tooltip(lbl_v, tooltip)
    return tile, lbl_v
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
def _make_pill(parent, textvariable, *, bg=ISA_BG_WINDOW, fg=ISA_TEXT_SECONDARY, width = 0, compact = False):
    return tk.Label(parent, textvariable=textvariable, font=FONT_UI_SM_BOLD, bg=bg, fg=fg, relief="flat", bd=0, highlightthickness=0, padx=6 if compact else 8, pady=2 if compact else 3, **({"width": width} if width > 0 else {}))
def _build_diag_grid(parent, corner_text, col_fmt, min_c0, uniform_tag, row_specs, vars_map, cell_font, *, hdr_pad=(6, 4), lbl_pad=(6, 4), cell_pad=(4, 4), cell_padx = 0, cell_pady = 0, center_keys = (), row_in_parent = 0, row_minsize = 0, expand_rows = True, row_tooltips = None):
    """Bảng giám sát kẻ lưới viền 1px #cbd5e1 sắc nét từng ô, hàng tiêu đề #e2e8f0, hàng dữ liệu zebra #ffffff / #f8fafc."""
    tbl = _gw(tk.Frame(parent, bg=ISA_BORDER_CARD, bd=0), row_in_parent, 0, "nsew" if expand_rows else "ew")
    tbl.columnconfigure(0, weight=0, minsize=min_c0)
    _cfg_cols(tbl, (1,) * 6, uniform=uniform_tag, start=1)
    if row_minsize: tbl.rowconfigure(0, minsize=max(26, int(row_minsize) - 2), weight=0)
    _gw(tk.Label(tbl, text=corner_text, font=FONT_UI_BOLD, bg=ISA_BG_BTN_HOVER, fg=ISA_TEXT_PRIMARY, anchor="w", padx=hdr_pad[0], pady=hdr_pad[1]), 0, 0, "nsew", (1, 1), (1, 1))
    for j in range(6): _gw(tk.Label(tbl, text=col_fmt.format(j + 1), font=FONT_UI_BOLD, bg=ISA_BG_BTN_HOVER, fg=ISA_TEXT_PRIMARY, anchor="center", padx=4, pady=hdr_pad[1]), 0, j + 1, "nsew", (0, 1), (1, 1))
    cells = {k: [] for k, _ in row_specs}
    for r_i, (rk, rtitle) in enumerate(row_specs, start=1):
        tbl.rowconfigure(r_i, weight=(1 if expand_rows else 0), **({"minsize": int(row_minsize)} if row_minsize else {}))
        row_bg = ISA_BG_CARD if (r_i % 2 == 1) else ISA_BG_SURFACE
        rlbl = _gw(tk.Label(tbl, text=rtitle, font=FONT_UI_BOLD, bg=row_bg, fg=ISA_TEXT_SECONDARY, anchor="w", padx=lbl_pad[0], pady=lbl_pad[1]), r_i, 0, "nsew", (1, 1), (0, 1))
        if isinstance(row_tooltips, dict) and (rtip := row_tooltips.get(rk)): attach_tooltip(rlbl, rtip)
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
    pad_n, pad_c, d_sol, d_lit = ((5, 0) if hi_dpi else ((6, 1) if cd else (9, 2))), ((4, 0) if hi_dpi else ((5, 1) if cd else (7, 2))), ("#e2e8f0", "#4b5563", "#cbd5e1"), ("#f8fafc", "#4b5563", "#cbd5e1")
    btn_specs = {
        "Neutral": (FONT_UI, "#f1f5f9", "#0f172a", "#cbd5e1", "#e2e8f0", "#cbd5e1", *d_lit),
        "Primary": (FONT_UI_BOLD, "#334155", "#ffffff", "#334155", "#0f172a", "#0f172a", *d_sol),
        "ToggleOn": (FONT_UI_BOLD, "#334155", "#ffffff", "#334155", "#0f172a", "#0f172a", *d_sol),
        "ToggleOff": (FONT_UI, "#f1f5f9", "#4b5563", "#cbd5e1", "#e2e8f0", "#cbd5e1", *d_lit),
        "ToggleMuted": (FONT_UI_BOLD, "#4b5563", "#ffffff", "#4b5563", "#334155", "#0f172a", *d_sol),
        "Warning": (FONT_UI_BOLD, "#c2410c", "#ffffff", "#c2410c", "#334155", "#0f172a", *d_sol),
        "Danger": (FONT_UI_BOLD, "#dc2626", "#ffffff", "#dc2626", "#c2410c", "#0f172a", *d_sol),
        "SegActive": (FONT_UI_BOLD, "#334155", "#ffffff", "#334155", "#0f172a", "#0f172a", *d_sol),
        "SegIdle": (FONT_UI, "#f1f5f9", "#334155", "#cbd5e1", "#e2e8f0", "#cbd5e1", *d_lit),
        "Slate": (FONT_UI_BOLD, "#334155", "#ffffff", "#334155", "#0f172a", "#0f172a", *d_sol),
        "Success": (FONT_UI_BOLD, "#15803d", "#ffffff", "#15803d", "#334155", "#0f172a", *d_sol),
        "SectionHdr": (FONT_UI_BOLD, ISA_BG_SURFACE, ISA_TEXT_PRIMARY, ISA_BG_SURFACE, ISA_BG_BTN_HOVER, ISA_BORDER_CARD, ISA_BG_SURFACE, ISA_TEXT_MUTED, ISA_BG_SURFACE),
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
    inp_kw = {"font": FONT_UI, "fieldbackground": ISA_BG_CARD, "foreground": ISA_TEXT_PRIMARY, "bordercolor": ISA_BORDER_INPUT, "lightcolor": ISA_BORDER_INPUT, "darkcolor": ISA_BORDER_INPUT, "padding": (3, 0) if hi_dpi else ((4, 1) if cd else (5, 2))}
    style.configure("TEntry", selectbackground=ISA_ACCENT_SOFT, selectforeground=ISA_TEXT_PRIMARY, **inp_kw)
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
def make_addon_entry(parent, label_text, var, *, ent_width = 5, lbl_width = 0, justify = "center", bind_fn=None, tooltip=None, compact = False):
    """Ô nhập gắn nhãn liền khối chuẩn Industrial HMI (1 viền #cbd5e1, nhãn nền #f1f5f9 | ô số #ffffff, 0 dính chữ)."""
    box = tk.Frame(parent, bg=ISA_BORDER_INPUT, bd=0, highlightthickness=0)
    box.columnconfigure(2, weight=1)
    box.rowconfigure(0, weight=1)
    lbl = tk.Label(box, text=label_text, font=FONT_UI_BOLD, bg=ISA_BG_WINDOW, fg=ISA_TEXT_SECONDARY, anchor="center", padx=4 if compact else 6, pady=1, **({"width": int(lbl_width)} if lbl_width else {}))
    lbl.grid(row=0, column=0, sticky="nsew", padx=(1, 0), pady=1)
    tk.Frame(box, bg=ISA_BORDER_INPUT, width=1, bd=0).grid(row=0, column=1, sticky="ns", pady=1)
    wrap = tk.Frame(box, bg=ISA_BG_CARD, bd=0, highlightthickness=0)
    wrap.grid(row=0, column=2, sticky="nsew", padx=(0, 1), pady=1)
    ent = tk.Entry(wrap, textvariable=var, width=int(ent_width), justify=justify, font=FONT_UI, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY, insertbackground=ISA_TEXT_PRIMARY, disabledbackground=ISA_BG_SURFACE, disabledforeground=ISA_TEXT_MUTED, selectbackground=ISA_ACCENT_SOFT, selectforeground=ISA_TEXT_PRIMARY, exportselection=0, relief="flat", bd=0, highlightthickness=0)
    ent.pack(fill="both", expand=True, padx=3 if compact else 5, pady=1)
    ent.bind("<FocusIn>", lambda _e: box.configure(bg=ISA_ACCENT), add="+")
    ent.bind("<FocusOut>", lambda _e: box.configure(bg=ISA_BORDER_INPUT), add="+")
    if bind_fn is not None: _bind_events(ent, ("<Return>", "<FocusOut>"), bind_fn)
    if tooltip:
        attach_tooltip(lbl, tooltip)
        attach_tooltip(ent, tooltip)
    box.entry, box.label = ent, lbl
    return box, ent
def make_flat_slider(parent, *, from_ = 0.0, to = 100.0, variable=None, command=None, bg = ISA_BG_CARD, height = 22):
    """Thanh trượt phẳng chuẩn công nghiệp trên tk.Canvas (thay thế ttk.Scale Win95, đúng 12 hex ISA-101)."""
    lo, hi = float(from_), float(to)
    span = max(1e-9, hi - lo)
    cvs = tk.Canvas(parent, bg=bg, height=int(height), bd=0, highlightthickness=0, takefocus=0, cursor="hand2")
    st = {"val": float(variable.get()) if variable is not None else lo, "hover": False, "drag": False, "sync": False, "disabled": False}
    def _clamp(v): return max(lo, min(hi, float(v)))
    def _draw(_e=None):
        with suppress(Exception):
            if not cvs.winfo_exists(): return
            w, h = max(36, int(cvs.winfo_width())), max(16, int(cvs.winfo_height()))
            cvs.delete("all")
            pad, cy, th = 8, h // 2, 4
            tw = max(10, w - 2 * pad)
            frac = (_clamp(st["val"]) - lo) / span
            tx = pad + frac * tw
            cvs.create_rectangle(pad, cy - th // 2, w - pad, cy + th // 2, fill=ISA_BG_BTN_HOVER, outline=ISA_BORDER_CARD, width=1)
            if tx > pad + 1: cvs.create_rectangle(pad, cy - th // 2, tx, cy + th // 2, fill=ISA_OFF_GRAY if st["disabled"] else ISA_ACCENT, outline="")
            fill_k = ISA_OFF_GRAY if st["disabled"] else (ISA_TEXT_PRIMARY if (st["drag"] or st["hover"]) else ISA_ACCENT)
            cvs.create_rectangle(tx - 6, cy - 7, tx + 6, cy + 7, fill=fill_k, outline=ISA_BG_CARD, width=1)
            cvs.create_line(tx, cy - 3, tx, cy + 4, fill=ISA_BG_CARD, width=1)
    def _apply(v, fire_cmd = True):
        nv = _clamp(v)
        st["val"] = nv
        if variable is not None and not st["sync"]:
            st["sync"] = True
            try: variable.set(nv)
            finally: st["sync"] = False
        _draw()
        if fire_cmd and callable(command): command(f"{nv:.6f}")
    def _from_x(x):
        w = max(36, int(cvs.winfo_width()))
        return lo + max(0.0, min(1.0, (float(x) - 8.0) / max(10.0, float(w - 16)))) * span
    def _on_press(ev):
        if st["disabled"]: return
        st["drag"] = True
        _apply(_from_x(ev.x), fire_cmd=True)
    def _on_drag(ev):
        if not st["disabled"] and st["drag"]: _apply(_from_x(ev.x), fire_cmd=True)
    def _on_rel(_ev):
        st["drag"] = False
        _draw()
    cvs.bind("<Configure>", _draw, add="+")
    cvs.bind("<ButtonPress-1>", _on_press, add="+")
    cvs.bind("<B1-Motion>", _on_drag, add="+")
    cvs.bind("<ButtonRelease-1>", _on_rel, add="+")
    cvs.bind("<Enter>", lambda _e: (st.__setitem__("hover", True), _draw()), add="+")
    cvs.bind("<Leave>", lambda _e: (st.__setitem__("hover", False), _draw()), add="+")
    if variable is not None:
        def _on_var(*_a):
            if not st["sync"]:
                with suppress(Exception):
                    st["val"] = _clamp(variable.get())
                    _draw()
        _bind_var_trace(cvs, variable, _on_var)
    cvs.set = lambda v: _apply(v, fire_cmd=False)
    cvs.get = lambda: float(st["val"])
    orig_cfg = cvs.configure
    def _cfg_wrap(cnf=None, **kw):
        if "state" in kw:
            st["disabled"] = (str(kw.pop("state")).lower() == "disabled")
            _draw()
        if cnf is not None or kw: return orig_cfg(cnf, **kw) if cnf is not None else orig_cfg(**kw)
    cvs.configure = cvs.config = _cfg_wrap
    _draw()
    return cvs
def build_top_header_bar(app, parent):
    cd = bool(getattr(app, "_compact_dpi", False))
    bar = app.frm_top_header = tk.Frame(parent, bg=ISA_BG_CARD, highlightbackground=ISA_BORDER_CARD, highlightthickness=1, padx=4 if cd else 8, pady=1 if cd else 3)
    bar.pack(fill="x", padx=4 if cd else 6, pady=(2, 1) if cd else (3, 2))
    left = _pw(tk.Frame(bar, bg=ISA_BG_CARD), "left", fill="y")
    app.lbl_hdr_title = _pw(tk.Label(left, text="ROBOT 6-DOF H723", font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY), "left", (0, 6 if cd else 10))
    attach_tooltip(app.lbl_hdr_title, "Tay máy Robot 6 bậc tự do (6-DOF) điều khiển bởi vi điều khiển STM32H723ZGT6 (Cortex-M7 550 MHz).")
    _pw(tk.Frame(left, bg=ISA_BORDER_CARD, width=1), "left", (0, 6 if cd else 10), 3, fill="y")
    pills, p_px = _pw(tk.Frame(bar, bg=ISA_BG_CARD), "left", fill="y"), ((0, 5) if cd else (0, 8))
    pill_specs = [("lbl_hdr_lqr_pill", app.hdr_lqr_pill_var, ISA_BG_WINDOW, ISA_TEXT_SECONDARY, "left", p_px), ("lbl_hdr_vib_pill", app.hdr_vib_pill_var, ISA_BG_WINDOW, ISA_TEXT_SECONDARY, "left", p_px), ("lbl_hdr_wcet_pill", app.hdr_wcet_pill_var, ISA_BG_WINDOW, ISA_TEXT_SECONDARY, "left", p_px)]
    if hasattr(app, "hdr_fw_pill_var"): pill_specs.append(("lbl_hdr_fw_pill", app.hdr_fw_pill_var, ISA_BG_WINDOW, ISA_TEXT_SECONDARY, "left", (0, 0)))
    _pack_pills(pills, app, pill_specs, compact=cd)
    attach_tooltip(app.lbl_hdr_lqr_pill, "LQR (Linear Quadratic Regulator): Bộ điều khiển phản hồi trạng thái tối ưu giúp giữ quỹ đạo bám sát bằng Encoder.")
    attach_tooltip(app.lbl_hdr_wcet_pill, "WCET (Worst-Case Execution Time): Thời gian thực thi lâu nhất của vòng điều khiển 1 kHz trên STM32 (giới hạn an toàn < 1000 µs).")
    if hasattr(app, "lbl_hdr_fw_pill"): attach_tooltip(app.lbl_hdr_fw_pill, "FW (Firmware): Phiên bản phần mềm nhúng hiện đang chạy trên bo mạch STM32H723.")
    right = _pw(tk.Frame(bar, bg=ISA_BG_CARD), "right")
    diag_v = getattr(app, "diag_record_var", None)
    if diag_v is None:
        diag_v = tk.BooleanVar(master=parent.winfo_toplevel(), value=False)
        app.diag_record_var = diag_v
    app.btn_diag_record = _pw(make_toggle_btn(right, "GHI LOG", diag_v, command=getattr(app, "_on_diag_record_toggled", None), text_on="● LƯU LOG", text_off="○ GHI LOG", role_on="success", role_off="neutral", tooltip="Ghi toàn bộ dữ liệu chẩn đoán (telemetry 100 Hz, đệm MCU, lỗi UART, phân đoạn PVT, LQR/rung, sự kiện truyền) ra 1 tệp .zip để kiểm tra nguyên nhân giật."), "left", (0, 4) if cd else (0, 6), fill="y")
    _, _bat_ver = find_latest_stm32_flash_bat(getattr(app, "_base_python_dir", None) or os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    flash_lbl = f"NẠP {_bat_ver}" if _bat_ver else "NẠP FW"
    if (fv := getattr(app, "flash_btn_label_var", None)) is not None: fv.set(flash_lbl)
    btn_flash_kw = {"textvariable": fv} if fv is not None else {"text": flash_lbl}
    app.btn_flash_stm32_hdr = app.btn_flash_v503_hdr = _pw(make_btn(right, command=getattr(app, "flash_stm32_latest", None) or app.flash_stm32_v503, role="neutral", tooltip="Nạp mã Firmware mới nhất xuống vi điều khiển STM32 qua ST-Link (tự ngắt COM; yêu cầu dừng robot, tắt ON và khóa phanh trước).", **btn_flash_kw), "left", (0, 4) if cd else (0, 8), fill="y")
    app.sep_hdr_flash_stop = _pw(ttk.Separator(right, orient="vertical"), "left", (0, 4) if cd else (0, 8), 1 if cd else 2, fill="y")
    app.btn_soft_stop_hdr = _pw(make_btn(right, "DỪNG LỆNH", app.pause_or_cancel_motion, role="slate"), "left", (0, 3) if cd else (0, 6), fill="y")
    from tkinter import font as _tkfont
    f_hdr_b = _tkfont.Font(root=parent.winfo_toplevel(), font=FONT_UI_BOLD)
    bezel_h = max(25, int(f_hdr_b.metrics("linespace")) + (4 if float(getattr(app, "_dpi_scale", 1.0)) >= 1.35 else 6))
    stop_bezel = _pw(tk.Frame(right, bg=ISA_BORDER_INPUT, height=bezel_h, width=f_hdr_b.measure("STOP KHẨN") + (18 if cd else 24)), "left", fill="y")
    stop_bezel.pack_propagate(False)
    app.btn_estop_hdr = make_hw_btn(stop_bezel, "STOP KHẨN", app.emergency_stop, bg=ISA_ALARM_RED, active_bg=ISA_ALARM_DARK, padx=0, pady=0)
    app.btn_estop_hdr.pack(fill="both", expand=True, padx=1, pady=1)
    return bar
def build_quick_compose_row(app, body, *, row = 2):
    """Đưa Ghép chữ + Mẫu (du_lieu_test) thẳng vào lưới 3 cột `q3` của Card QUỸ ĐẠO (tự nạp khi chọn combobox, 0 nút thừa)."""
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    py_r = (0, 2 if hi_dpi else (4 if cd else 5))
    r2_l = _gw(ttk.Frame(body, style="Card.TFrame"), row, 0, "nsew", (0, 4), py_r, columnspan=2)
    r2_l.columnconfigure(1, weight=1)
    r2_l.rowconfigure(0, weight=1)
    _gw(tk.Label(r2_l, text="Ghép chữ:", font=FONT_UI, bg=ISA_BG_CARD, fg=ISA_TEXT_SECONDARY, width=8, anchor="w"), 0, 0, "w", (0, 4))
    app.ent_quick_text = _gw(ttk.Entry(r2_l, textvariable=app.quick_compose_text_var, width=10 if hi_dpi else 14, exportselection=0), 0, 1, "nsew")
    app.ent_quick_text.bind("<Return>", lambda _e=None: app.compose_quick_vietnamese_text())
    app.btn_quick_compose = _gw(make_btn(body, "GHÉP", app.compose_quick_vietnamese_text, role="primary", compact=cd), row, 2, "nsew", 0, py_r)
    sample_labels = app._list_du_lieu_test_display_items()
    cnt_txt, cv = f"Mẫu ({len(sample_labels)}):", getattr(app, "test_samples_count_label_var", None)
    if cv is not None: cv.set(cnt_txt)
    r3_l = _gw(ttk.Frame(body, style="Card.TFrame"), row + 1, 0, "nsew", 0, 0, columnspan=3)
    r3_l.columnconfigure(1, weight=1)
    r3_l.rowconfigure(0, weight=1)
    app.lbl_test_samples_cnt = _gw(tk.Label(r3_l, font=FONT_UI, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY, width=8, anchor="w", **({"textvariable": cv} if cv is not None else {"text": cnt_txt})), 0, 0, "w", (0, 4))
    if sample_labels and not app.test_sample_file_var.get(): app.test_sample_file_var.set(sample_labels[0])
    app.cmb_test_samples = _gw(ttk.Combobox(r3_l, textvariable=app.test_sample_file_var, values=sample_labels, width=10 if hi_dpi else 14, state="readonly"), 0, 1, "nsew")
    app.cmb_test_samples.bind("<<ComboboxSelected>>", lambda _e=None: app.load_selected_test_sample())
    return r2_l
def _wrap_auto_vscroll(parent, cd, *, pad=(6, 6), expand_row1 = True):
    outer = ttk.Frame(parent, style="App.TFrame")
    outer.columnconfigure(0, weight=1)
    outer.rowconfigure(0, weight=1)
    cvs = _gw(tk.Canvas(outer, bg=ISA_BG_WINDOW, bd=0, highlightthickness=0, yscrollincrement=24), 0, 0, "nsew")
    vsb = ttk.Scrollbar(outer, orient="vertical", command=cvs.yview)
    cvs.configure(yscrollcommand=vsb.set)
    inner = ttk.Frame(cvs, style="App.TFrame", padding=(3, 2) if cd else pad)
    inner.columnconfigure(0, weight=1)
    inner.rowconfigure(1, weight=1 if expand_row1 else 0)
    win_id = cvs.create_window((0, 0), window=inner, anchor="nw")
    def _sync_scroll(_e=None):
        with suppress(Exception):
            if not cvs.winfo_exists(): return
            cw, ch, rh = max(1, int(cvs.winfo_width())), max(1, int(cvs.winfo_height())), max(1, int(inner.winfo_reqheight()))
            cvs.itemconfigure(win_id, width=cw, height=(max(ch, rh) if expand_row1 else rh))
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
def _compute_2mode_zvd_pure(fn1, z1, fn2, z2):
    """Tính 9 xung Input Shaper 2-Mode ZVD thuần math (0 import NumPy/Matplotlib) + hàm độ nhạy V(f) (%)."""
    def _zvd1(fn, zt):
        f_c = max(1.5, min(250.0, float(fn)))
        z_c = max(0.0, min(0.85, float(zt)))
        rt = math.sqrt(max(1.0 - z_c * z_c, 1e-12))
        k_v = math.exp(-z_c * math.pi / rt)
        inv = 1.0 / (1.0 + 2.0 * k_v + k_v * k_v)
        ht = 0.5 / (f_c * rt)
        return ((inv, 0.0), (2.0 * k_v * inv, ht), (k_v * k_v * inv, 2.0 * ht))
    p1, p2 = _zvd1(fn1, z1), _zvd1(fn2, z2)
    imps = [(a1 * a2, t1 + t2) for a1, t1 in p1 for a2, t2 in p2]
    t_max = max(tk for _, tk in imps)
    z_ev = max(0.0, min(0.85, float(z1)))
    sq = math.sqrt(max(1.0 - z_ev * z_ev, 1e-12))
    two_pi = 2.0 * math.pi
    def _vf_pct(f_hz):
        wn = two_pi * float(f_hz)
        wd = wn * sq
        c_s = s_s = 0.0
        for a, tk in imps:
            w = a * math.exp(-z_ev * wn * (t_max - tk))
            ang = wd * tk
            c_s += w * math.cos(ang)
            s_s += w * math.sin(ang)
        return 100.0 * math.hypot(c_s, s_s)
    return imps, t_max * 1000.0, _vf_pct
def _make_addon_readonly(parent, label_text, var, *, lbl_width = 7, tooltip=None, compact = False):
    """Ô hiển thị chỉ đọc gắn nhãn liền khối khớp 100% chiều cao/chiều rộng với make_addon_entry."""
    box = tk.Frame(parent, bg=ISA_BORDER_INPUT, bd=0, highlightthickness=0)
    box.columnconfigure(2, weight=1)
    box.rowconfigure(0, weight=1)
    lbl = tk.Label(box, text=label_text, font=FONT_UI_BOLD, bg=ISA_BG_WINDOW, fg=ISA_TEXT_SECONDARY, anchor="center", padx=4 if compact else 6, pady=1, **({"width": int(lbl_width)} if lbl_width else {}))
    lbl.grid(row=0, column=0, sticky="nsew", padx=(1, 0), pady=1)
    tk.Frame(box, bg=ISA_BORDER_INPUT, width=1, bd=0).grid(row=0, column=1, sticky="ns", pady=1)
    val = tk.Label(box, textvariable=var, font=FONT_UI_BOLD, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, anchor="center", padx=4 if compact else 6, pady=1)
    val.grid(row=0, column=2, sticky="nsew", padx=(0, 1), pady=1)
    if tooltip:
        attach_tooltip(lbl, tooltip)
        attach_tooltip(val, tooltip)
    box.label, box.value = lbl, val
    return box, val
def build_tab_lqr_only(app, parent, compliance_choices = ("Tắt (0%)", "50%", "100%", "125%")):
    """Tab 2 — Thuần 100% Điều khiển LQR: 38% Trái (Điều khiển + Kp/Bù đàn hồi/An toàn) | 62% Phải (3 KPI + Bảng 4×6)."""
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    outer, tab = _wrap_auto_vscroll(parent, cd, pad=(6, 6) if cd else (8, 8), expand_row1=False)
    row_gap, card_gap = (0, 5 if hi_dpi else 7), (0, 6 if cd else 8)
    rh1, rh2, rh3 = (30 if hi_dpi else 34), (27 if hi_dpi else 30), (27 if hi_dpi else 30)
    card_pad = (8, 6) if cd else (10, 8)
    main_g = _gw(tk.Frame(tab, bg=ISA_BG_WINDOW), 0, 0, "nsew")
    main_g.columnconfigure(0, weight=38, uniform="t2_cols")
    main_g.columnconfigure(1, weight=62, uniform="t2_cols")
    main_g.rowconfigure(0, weight=1)
    left_col = _gw(tk.Frame(main_g, bg=ISA_BG_WINDOW), 0, 0, "nsew", (0, 4 if cd else 6))
    left_col.columnconfigure(0, weight=1)
    left_col.rowconfigure(1, weight=1)
    _, b1 = _make_card_at(left_col, "ĐIỀU KHIỂN LQR", 0, 0, "ew", 0, card_gap, pad=card_pad, compact=False)
    _cfg_cols(b1, (1, 1), uniform="lqr2")
    for ri, mn in ((0, rh1), (1, rh2), (2, rh3)): b1.rowconfigure(ri, minsize=mn, weight=0)
    app.btn_toggle_lqr = _gw(make_toggle_btn(b1, "LQR", app.lqr_enabled_var, command=app.on_lqr_toggle_changed, compact=False, text_on="● LQR: BẬT", text_off="○ LQR: TẮT", role_on="success", role_off="toggle_muted", tooltip="LQR (Linear Quadratic Regulator): Bật/tắt bộ điều khiển vòng kín tối ưu dùng phản hồi Encoder trên STM32 (độc lập với Chống rung Tab 3)."), 0, 0, "nsew", (0, 3), row_gap)
    app.chk_lqr_autopoll = _gw(make_toggle_btn(b1, "Đọc 4 Hz", app.lqr_autopoll_var, compact=cd, text_on="● Đọc 4 Hz", text_off="○ Đọc 4 Hz", role_on="success", role_off="toggle_muted"), 0, 1, "nsew", (3, 0), row_gap)
    r_gain = _gw(tk.Frame(b1, bg=ISA_BG_CARD), 1, 0, "nsew", 0, row_gap, columnspan=2)
    _cfg_cols(r_gain, (0, 1, 0))
    r_gain.rowconfigure(0, weight=1)
    gain_tip = "Gain LQR: Hệ số khuếch đại tổng của bộ điều khiển LQR [0.05 .. 4.00] (mặc định 1.20; tự áp xuống STM32 khi đang kết nối)."
    lbl_gain = _gw(tk.Label(r_gain, text="Gain:", font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_SECONDARY), 0, 0, "w", (0, 8))
    attach_tooltip(lbl_gain, gain_tip)
    if hasattr(app, "lqr_gain_slider_var"): app.sld_lqr_gain = _gw(make_flat_slider(r_gain, from_=0.05, to=2.00, variable=app.lqr_gain_slider_var, command=app.on_lqr_gain_slider_changed, bg=ISA_BG_CARD, height=22), 0, 1, "ew", (0, 8))
    app.ent_lqr_gain = _gw(ttk.Entry(r_gain, textvariable=app.lqr_gain_scale_var, width=6, justify="center", font=FONT_UI, exportselection=0), 0, 2, "nsew")
    _bind_events(app.ent_lqr_gain, ("<Return>", "<FocusOut>"), lambda: app.sync_lqr_gain_from_entry(auto_send=True))
    attach_tooltip(app.ent_lqr_gain, gain_tip)
    app.btn_lqr_live_plot = _gw(make_btn(b1, "Đồ thị LQR", app.open_lqr_live_window, role="neutral", compact=cd), 2, 0, "nsew", (0, 3), 0)
    app.btn_lqr_reset = _gw(make_btn(b1, "Mặc định", app.reset_lqr_only_defaults, role="neutral", compact=cd), 2, 1, "nsew", (3, 0), 0)
    _, b2 = _make_card_at(left_col, "THÔNG SỐ & AN TOÀN LQR", 1, 0, "nsew", 0, 0, pad=card_pad, compact=False)
    b2.columnconfigure(0, weight=1)
    kp_tip = "Kp (Proportional Gain): Hệ số khuếch đại tỉ lệ riêng từng khớp K1..K6 [0.20 .. 3.00] (tự áp xuống STM32 khi đang kết nối)."
    lbl_kp_sub = _gw(tk.Label(b2, text="Hệ số Kp từng khớp (0.20 – 3.00):", font=FONT_UI_SM_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_MUTED, anchor="w"), 0, 0, "ew", 0, (0, 5))
    attach_tooltip(lbl_kp_sub, kp_tip)
    kp_grid = _gw(tk.Frame(b2, bg=ISA_BG_CARD), 1, 0, "ew", 0, (0, 7))
    _cfg_cols(kp_grid, (1, 1, 1), uniform="kp3")
    kp_grid.rowconfigure(0, minsize=rh2)
    kp_grid.rowconfigure(1, minsize=rh2)
    app.lqr_kp_entries = []
    san_l = (lambda: app.sanitize_lqr_entries(auto_send=True)) if hasattr(app, "sanitize_lqr_entries") else None
    for idx in range(6):
        ri_k, ci_k = divmod(idx, 3)
        px_k = (0, 3) if ci_k == 0 else ((3, 0) if ci_k == 2 else (3, 3))
        box_k, ent = make_addon_entry(kp_grid, f"K{idx + 1}", app.lqr_kp_vars[idx], ent_width=5, lbl_width=3, bind_fn=san_l, tooltip=kp_tip, compact=cd)
        _gw(box_k, ri_k, ci_k, "nsew", px_k, (0, 5) if ri_k == 0 else 0)
        app.lqr_kp_entries.append(ent)
    comp_row = _gw(tk.Frame(b2, bg=ISA_BG_CARD), 2, 0, "ew", 0, (0, 8))
    _cfg_cols(comp_row, (0, 1))
    comp_row.rowconfigure(0, minsize=rh2)
    comp_tip = "Bù đàn hồi (Gravity Compliance FF): Bù độ võng tĩnh do trọng lực và độ đàn hồi hộp số khi mang tải."
    lbl_comp = _gw(tk.Label(comp_row, text="Bù đàn hồi:", font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_SECONDARY), 0, 0, "w", (0, 8))
    cb_comp = _gw(ttk.Combobox(comp_row, textvariable=app.compliance_ff_var, values=compliance_choices, width=14, state="readonly"), 0, 1, "nsew")
    attach_tooltip(lbl_comp, comp_tip)
    attach_tooltip(cb_comp, comp_tip)
    _set_aliases(app, cb_comp, "cmb_compliance", "compliance_ff_selector")
    b2.rowconfigure(3, weight=1)
    tog_r = _gw(tk.Frame(b2, bg=ISA_BG_CARD), 4, 0, "sew", 0, 0)
    tog_r.columnconfigure(0, weight=1)
    tog_r.rowconfigure(0, minsize=rh3)
    app.chk_enc_strict = _gw(make_toggle_btn(tog_r, "Khóa Enc", app.vib_flag_vars["enc_strict"], command=lambda: app.on_vib_ui_changed(auto_send=True), compact=cd, text_on="● Khóa Enc", text_off="○ Khóa Enc", role_on="success", role_off="toggle_muted", tooltip="Khóa Enc nghiêm ngặt (VIB_FLAG_ENC_STRICT 0x80): Tự dừng chốt lỗi khi sai lệch góc giữa Encoder và lệnh vượt ngưỡng an toàn (tự áp xuống STM32)."), 0, 0, "nsew", 0, 0)
    _, b_mon = _make_card_at(main_g, "GIÁM SÁT LQR THỜI GIAN THỰC (6 KHỚP K1..K6)", 0, 1, "nsew", (4 if cd else 6, 0), 0, pad=card_pad, compact=cd, rows=((0, 0), (1, 1)))
    kpi_bar = _gw(tk.Frame(b_mon, bg=ISA_BG_CARD), 0, 0, "ew", 0, (0, 8 if not cd else 6))
    _cfg_cols(kpi_bar, (1, 1, 1), uniform="lqr_kpi3")
    for ci, (attr, ktitle, kvar, ktip) in enumerate((
        ("lbl_lqr_mcu_mode", "CHẾ ĐỘ MCU", app.lqr_diag_mode_var, None),
        ("lbl_lqr_wcet", "WCET (1000 µs)", app.lqr_diag_wcet_var, "WCET (Worst-Case Execution Time): Thời gian tính vòng lặp LQR 1 kHz lâu nhất trên STM32 (chu kỳ cho phép 1000 µs)."),
        ("lbl_lqr_enc_rms", "RMSE ENCODER", app.lqr_enc_rms_var, "RMSE Encoder (Root Mean Square Error): Sai số bám góc hiệu dụng trung bình của 6 khớp đo bằng Encoder."),
    )):
        px_k = (0, 4) if ci == 0 else ((4, 0) if ci == 2 else (4, 4))
        _, lbl_v = _make_kpi_tile(kpi_bar, ktitle, kvar, ci, px=px_k, compact=cd, tooltip=ktip)
        setattr(app, attr, lbl_v)
    pad_l, pad_v = (10 if not cd else 8, 4), (6, 4)
    lqr_keys = ("tau", "d_hat", "enc_err", "w_trim")
    app.lqr_diag_cells = _build_diag_grid(b_mon, "Thông số / Khớp", "K{}", 176 if not cd else 156, "lqr_jcol", (
        ("tau", "Mô-men LQR (N·m)"),
        ("d_hat", "Nhiễu DOB (N·m)"),
        ("enc_err", "Sai số Encoder (°)"),
        ("w_trim", "Bù tốc w_trim (°/s)"),
    ), app.lqr_diag_vars, FONT_UI_BOLD, hdr_pad=pad_l, lbl_pad=pad_l, cell_pad=pad_v, center_keys=lqr_keys, row_in_parent=1, row_minsize=30 if hi_dpi else 36, expand_rows=True, row_tooltips={
        "d_hat": "DOB (Disturbance Observer): Bộ quan sát ước lượng mô-men nhiễu tải ngoài và ma sát tác động lên từng khớp (N·m).",
        "w_trim": "w_trim (°/s): Vận tốc góc bù tinh mà bộ LQR cộng thêm để triệt tiêu sai số Encoder theo thời gian thực.",
    })
    return outer
def build_tab_vibration_only(app, parent, compliance_choices = ("Tắt (0%)", "50%", "100%", "125%")):
    """Tab 3 — Thuần 100% Chống rung chủ động PA7: 38% Trái (Điều khiển + Shaper/Notch 3×2 + 3 tầng) | 62% Phải (3 KPI + Đồ thị V(f) Canvas thuần)."""
    del compliance_choices
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    outer, tab = _wrap_auto_vscroll(parent, cd, pad=(6, 6) if cd else (8, 8), expand_row1=False)
    row_gap, card_gap = (0, 5 if hi_dpi else 7), (0, 6 if cd else 8)
    rh1, rh2, rh3 = (30 if hi_dpi else 34), (27 if hi_dpi else 30), (27 if hi_dpi else 30)
    card_pad = (8, 6) if cd else (10, 8)
    main_g = _gw(tk.Frame(tab, bg=ISA_BG_WINDOW), 0, 0, "nsew")
    main_g.columnconfigure(0, weight=38, uniform="t3_cols")
    main_g.columnconfigure(1, weight=62, uniform="t3_cols")
    main_g.rowconfigure(0, weight=1)
    left_col = _gw(tk.Frame(main_g, bg=ISA_BG_WINDOW), 0, 0, "nsew", (0, 4 if cd else 6))
    left_col.columnconfigure(0, weight=1)
    left_col.rowconfigure(1, weight=1)
    pa7_tip = "Chống rung PA7: Tổ hợp Input Shaper 2-Mode (triệt 2 tần số riêng) + bộ lọc khía Biquad Notch + ResGuard bảo vệ cộng hưởng."
    c_vib, b1 = _make_card_at(left_col, "ĐIỀU KHIỂN CHỐNG RUNG PA7", 0, 0, "ew", 0, card_gap, pad=card_pad, compact=False)
    attach_tooltip(c_vib._title_lbl, pa7_tip)
    _cfg_cols(b1, (1, 1), uniform="vib2")
    b1.rowconfigure(0, minsize=rh1, weight=0)
    b1.rowconfigure(1, minsize=rh3, weight=0)
    app.btn_toggle_vib = _gw(make_toggle_btn(b1, "Chống rung", app.vib_enabled_var, command=app.on_vib_toggle_changed, compact=False, text_on="● Chống rung: BẬT", text_off="○ Chống rung: TẮT", role_on="success", role_off="toggle_muted", tooltip=pa7_tip), 0, 0, "nsew", 0, row_gap, columnspan=2)
    app.btn_vib_est = _gw(make_btn(b1, "Ước lượng", app.estimate_pose_vibration_freqs, role="neutral", compact=cd), 1, 0, "nsew", (0, 3), 0)
    app.btn_vib_reset = _gw(make_btn(b1, "Mặc định", app.reset_vib_defaults, role="neutral", compact=cd), 1, 1, "nsew", (3, 0), 0)
    delay_var = _ensure_str_var(app, "vib_shaper_delay_var", "150.5 ms")
    mode_var = _ensure_str_var(app, "vib_filter_mode_var", "2-Mode ZVD")
    vf_badge_var = _ensure_str_var(app, "vib_vf_badge_var", "V(fn1)=0.0% · V(fn2)=0.0%")
    t1_var = _ensure_str_var(app, "vib_tier1_desc_var", "2-Mode ZVD · Q31 (0 trôi bước)")
    t2_var = _ensure_str_var(app, "vib_tier2_desc_var", "5 tầng RBJ · Q=4.5 (K1 · K2 · K3×3)")
    t3_var = _ensure_str_var(app, "vib_tier3_desc_var", "Tự hạ tốc Campbell (75%–100%)")
    _, b2 = _make_card_at(left_col, "THÔNG SỐ BỘ LỌC (SHAPER & NOTCH)", 1, 0, "nsew", 0, 0, pad=card_pad, compact=False)
    b2.columnconfigure(0, weight=1)
    p_grid = _gw(tk.Frame(b2, bg=ISA_BG_CARD), 0, 0, "ew", 0, (0, 8))
    p_grid.columnconfigure(0, weight=33, uniform="vp_c")
    p_grid.columnconfigure(1, weight=25, uniform="vp_c")
    p_grid.columnconfigure(2, weight=42, uniform="vp_c")
    p_grid.rowconfigure(0, minsize=rh2)
    p_grid.rowconfigure(1, minsize=rh2)
    san_v = (lambda: app.sanitize_vib_entries(auto_send=True)) if hasattr(app, "sanitize_vib_entries") else None
    app.vib_param_entries = []
    for ri_p, ci_p, plbl, lw, pvar, px_p, ptip in (
        (0, 0, "fn1", 4, app.vib_fn1_var, (0, 3), "fn1 (Hz): Tần số dao động riêng bậc 1 của kết cấu tay máy (mặc định PA7 = 12.252 Hz)."),
        (0, 1, "ζ1", 3, app.vib_zeta1_var, (3, 3), "ζ1 (Damping Ratio): Hệ số tắt dần dao động tương ứng với tần số riêng bậc 1 fn1 (mặc định 0.035)."),
        (0, 2, "Notch Q", 7, app.vib_notch_q_var, (3, 0), "Notch Q (Quality Factor): Độ sắc nét của bộ lọc khía Biquad Notch triệt tần số cộng hưởng (Q cao → dải cắt hẹp hơn, mặc định 4.5)."),
        (1, 0, "fn2", 4, app.vib_fn2_var, (0, 3), "fn2 (Hz): Tần số dao động riêng bậc 2 của kết cấu tay máy (mặc định PA7 = 14.539 Hz)."),
        (1, 1, "ζ2", 3, app.vib_zeta2_var, (3, 3), "ζ2 (Damping Ratio): Hệ số tắt dần dao động tương ứng với tần số riêng bậc 2 fn2 (mặc định 0.035)."),
    ):
        box_p, ev = make_addon_entry(p_grid, plbl, pvar, ent_width=5, lbl_width=lw, bind_fn=san_v, tooltip=ptip, compact=cd)
        _gw(box_p, ri_p, ci_p, "nsew", px_p, (0, 6) if ri_p == 0 else 0)
        app.vib_param_entries.append(ev)
    delay_tip = "Độ trễ Shaper T = Td1 + Td2 (ms): Tổng thời gian chập 9 xung của bộ Input Shaper 2-Mode ZVD (tự tính từ fn1, ζ1, fn2, ζ2)."
    box_td, app.lbl_vib_delay_chip = _make_addon_readonly(p_grid, "Trễ T", delay_var, lbl_width=7, tooltip=delay_tip, compact=cd)
    _gw(box_td, 1, 2, "nsew", (3, 0), 0)
    _gw(tk.Frame(b2, bg=ISA_BG_BTN_HOVER, height=1), 1, 0, "ew", 0, (0, 7))
    _gw(tk.Label(b2, text="3 TẦNG CHỐNG RUNG PA7", font=FONT_UI_SM_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_MUTED, anchor="w"), 2, 0, "ew", 0, (0, 5))
    tier_tbl = _gw(tk.Frame(b2, bg=ISA_BORDER_CARD, bd=0), 3, 0, "nsew")
    tier_tbl.columnconfigure(0, weight=0, minsize=102 if cd else 112)
    tier_tbl.columnconfigure(1, weight=1)
    for ti_r, (t_lbl, t_var, t_tip) in enumerate((
        ("Input Shaper:", t1_var, "Tầng 1 (Input Shaper 2-Mode ZVD): Chập 9 xung định dạng Q31 trực tiếp trên dòng quỹ đạo để triệt đồng thời fn1 và fn2 (0 trôi xung)."),
        ("Biquad Notch:", t2_var, "Tầng 2 (Biquad Notch RBJ): 5 bộ lọc khía bậc 2 triệt nhiễu cộng hưởng cơ khí tại các khớp K1, K2 và K3."),
        ("ResGuard:", t3_var, "Tầng 3 (ResGuard): Tự động hạ tỷ lệ vận tốc xuống 75%–100% khi phát hiện rung động cộng hưởng tiến gần ngưỡng cảnh báo."),
    )):
        tier_tbl.rowconfigure(ti_r, weight=1, minsize=28 if hi_dpi else 32)
        r_bg = ISA_BG_CARD if (ti_r % 2 == 0) else ISA_BG_SURFACE
        l_k = _gw(tk.Label(tier_tbl, text=t_lbl, font=FONT_UI_SM_BOLD, bg=r_bg, fg=ISA_TEXT_SECONDARY, anchor="w", padx=7, pady=4), ti_r, 0, "nsew", (1, 1), (1 if ti_r == 0 else 0, 1))
        attach_tooltip(l_k, t_tip)
        _gw(tk.Label(tier_tbl, textvariable=t_var, font=FONT_UI_SM, bg=r_bg, fg=ISA_TEXT_PRIMARY, anchor="w", padx=7, pady=4), ti_r, 1, "nsew", (0, 1), (1 if ti_r == 0 else 0, 1))
    b2.rowconfigure(3, weight=1)
    right_col = _gw(tk.Frame(main_g, bg=ISA_BG_WINDOW), 0, 1, "nsew", (4 if cd else 6, 0))
    right_col.columnconfigure(0, weight=1)
    right_col.rowconfigure(1, weight=1)
    _, b_kpi = _make_card_at(right_col, "TRẠNG THÁI BỘ LỌC CHỐNG RUNG", 0, 0, "ew", 0, card_gap, pad=card_pad, compact=cd)
    t3_kpi = _gw(tk.Frame(b_kpi, bg=ISA_BG_CARD), 0, 0, "ew")
    _cfg_cols(t3_kpi, (1, 1, 1), uniform="t3_kpi3")
    for ci, (attr, ktitle, kvar, ktip) in enumerate((
        ("lbl_vib_filter_mode", "CHẾ ĐỘ LỌC", mode_var, "Chế độ lọc chống rung chủ động đang kích hoạt trên STM32 (2-Mode ZVD + Notch hoặc TẮT)."),
        ("lbl_vib_resguard", "RESGUARD", app.vib_resguard_scale_var, "ResGuard (%): Hệ số tự động giảm tốc tức thời của STM32 khi phát hiện biên độ dao động gần ngưỡng cộng hưởng."),
        ("lbl_vib_shaper_delay", "ĐỘ TRỄ SHAPER", delay_var, delay_tip),
    )):
        px_k = (0, 4) if ci == 0 else ((4, 0) if ci == 2 else (4, 4))
        _, lbl_v = _make_kpi_tile(t3_kpi, ktitle, kvar, ci, px=px_k, compact=cd, tooltip=ktip)
        setattr(app, attr, lbl_v)
    vf_tip = "Đường cong độ nhạy V(f) (%): Phần trăm dao động dư còn lại theo tần số riêng thực tế của tay máy sau khi qua Input Shaper PA7."
    def _build_vf_hdr(hdr):
        app.lbl_vib_vf_summary = _pw(tk.Label(hdr, textvariable=vf_badge_var, font=FONT_UI_SM_BOLD, bg=ISA_BG_SURFACE, fg=ISA_TEXT_MUTED, padx=6, pady=2), "right", (4, 6), 1)
    c_vf, b_vf = _make_card_at(right_col, "ĐẶC TUYẾN TRIỆT RUNG V(f) — PA7", 1, 0, "nsew", 0, 0, pad=card_pad, compact=cd, rows=((0, 1),), header_builder=_build_vf_hdr)
    attach_tooltip(c_vf._title_lbl, vf_tip)
    cvs = app.cvs_vib_vf = _gw(tk.Canvas(b_vf, bg=ISA_BG_CARD, height=195 if hi_dpi else (210 if cd else 225), bd=0, highlightthickness=1, highlightbackground=ISA_BG_BTN_HOVER, takefocus=0), 0, 0, "nsew")
    def _parse_v(var, dft, lo, hi):
        with suppress(Exception):
            fv = float(str(var.get() or "").strip().replace(",", "."))
            if math.isfinite(fv): return max(lo, min(hi, fv))
        return float(dft)
    def _refresh_vib_vf_ui(*_a):
        with suppress(Exception):
            en = bool(app.vib_enabled_var.get()) if hasattr(app, "vib_enabled_var") else True
            fn1 = _parse_v(app.vib_fn1_var, PA7_FN1_HZ, 1.5, 250.0)
            z1 = _parse_v(app.vib_zeta1_var, PA7_ZETA1, 0.0, 0.85)
            fn2 = _parse_v(app.vib_fn2_var, PA7_FN2_HZ, 1.5, 250.0)
            z2 = _parse_v(app.vib_zeta2_var, PA7_ZETA2, 0.0, 0.85)
            nq = _parse_v(app.vib_notch_q_var, PA7_NOTCH_Q, 1.0, 20.0)
            _, td_ms, vf_fn = _compute_2mode_zvd_pure(fn1, z1, fn2, z2)
            mode_var.set("2-Mode ZVD" if en else "TẮT")
            delay_var.set(f"{td_ms:.1f} ms" if en else "0.0 ms")
            t1_var.set(f"2-Mode ZVD · {fn1:.2f}/{fn2:.2f} Hz · Q31 (0 trôi)" if en else "Đang TẮT (không lọc đầu vào)")
            t2_var.set(f"5 tầng RBJ · Q={nq:.1f} (K1 · K2 · K3×3)" if en else "Đang TẮT (bypass Notch)")
            t3_var.set("Tự hạ tốc Campbell (75%–100%)" if en else "Đang TẮT (100% Feed)")
            v_f1, v_f2 = (vf_fn(fn1), vf_fn(fn2)) if en else (100.0, 100.0)
            vf_badge_var.set(f"V(fn1)={v_f1:.1f}% · V(fn2)={v_f2:.1f}%" if en else "Chống rung TẮT · V(f)=100%")
            if not cvs.winfo_exists(): return
            w, h = max(260, int(cvs.winfo_width())), max(140, int(cvs.winfo_height()))
            cvs.delete("all")
            pad_l, pad_r, pad_t, pad_b = 46, 16, 16, 38
            pw, ph = max(80, w - pad_l - pad_r), max(60, h - pad_t - pad_b)
            f_lo, f_hi, y_hi = 2.0, 26.0, 105.0
            sx = lambda f: pad_l + (max(f_lo, min(f_hi, float(f))) - f_lo) / (f_hi - f_lo) * pw
            sy = lambda v: pad_t + ph - (max(0.0, min(y_hi, float(v))) / y_hi) * ph
            cvs.create_rectangle(pad_l, pad_t, pad_l + pw, pad_t + ph, fill=ISA_BG_CARD, outline=ISA_BORDER_CARD, width=1)
            for yv in (0, 20, 40, 60, 80, 100):
                yy = sy(yv)
                if 0 < yv < 105: cvs.create_line(pad_l + 1, yy, pad_l + pw - 1, yy, fill=ISA_BG_BTN_HOVER, width=1)
                cvs.create_text(pad_l - 6, yy, text=f"{yv}%", anchor="e", font=FONT_UI_SM, fill=ISA_TEXT_MUTED)
            for fv in (2, 6, 10, 14, 18, 22, 26):
                xx = sx(fv)
                if f_lo < fv < f_hi: cvs.create_line(xx, pad_t + 1, xx, pad_t + ph - 1, fill=ISA_BG_BTN_HOVER, width=1)
                cvs.create_text(xx, pad_t + ph + 4, text=f"{fv}", anchor="n", font=FONT_UI_SM, fill=ISA_TEXT_MUTED)
            cvs.create_text(pad_l + pw // 2, h - 3, text="Tần số riêng f (Hz)", anchor="s", font=FONT_UI_SM_BOLD, fill=ISA_TEXT_SECONDARY)
            y5 = sy(5.0)
            cvs.create_line(pad_l + 1, y5, pad_l + pw - 1, y5, fill=ISA_WARN_AMBER, width=1, dash=(4, 3))
            cvs.create_text(pad_l + pw - 4, y5 - 3, text="Ngưỡng 5%", anchor="se", font=FONT_UI_SM, fill=ISA_WARN_AMBER)
            if not en:
                y100 = sy(100.0)
                cvs.create_line(pad_l + 1, y100, pad_l + pw - 1, y100, fill=ISA_OFF_GRAY, width=2, dash=(6, 4))
                cvs.create_text(pad_l + pw // 2, pad_t + ph // 2, text="Chống rung PA7 đang TẮT — Dao động dư V(f) = 100% (không lọc)", font=FONT_UI_BOLD, fill=ISA_TEXT_MUTED)
                return
            pts = []
            n_pts = 121
            for i in range(n_pts):
                ff = f_lo + (f_hi - f_lo) * (i / (n_pts - 1))
                pts.extend((sx(ff), sy(min(y_hi, vf_fn(ff)))))
            cvs.create_line(*pts, fill=ISA_ACCENT, width=2.2, smooth=False)
            markers = []
            if f_lo <= fn1 <= f_hi: markers.append((fn1, v_f1, f"fn1={fn1:.2f} Hz"))
            if f_lo <= fn2 <= f_hi: markers.append((fn2, v_f2, f"fn2={fn2:.2f} Hz"))
            for idx_m, (fm, vm, mlbl) in enumerate(markers):
                xm, ym = sx(fm), sy(vm)
                cvs.create_line(xm, pad_t + 1, xm, pad_t + ph - 1, fill=ISA_READY_GREEN, width=1, dash=(3, 3))
                cvs.create_oval(xm - 4, ym - 4, xm + 4, ym + 4, fill=ISA_READY_GREEN, outline=ISA_BG_CARD, width=1)
                lbl_x = (xm - 5) if (len(markers) == 2 and idx_m == 0 and markers[0][0] <= markers[1][0]) else (xm + 5)
                lbl_anch = "ne" if lbl_x < xm else "nw"
                cvs.create_text(lbl_x, pad_t + 4, text=mlbl, anchor=lbl_anch, font=FONT_UI_SM_BOLD, fill=ISA_READY_GREEN)
    app._refresh_vib_vf_ui = _refresh_vib_vf_ui
    cvs.bind("<Configure>", _refresh_vib_vf_ui, add="+")
    for v_tr in (app.vib_fn1_var, app.vib_zeta1_var, app.vib_fn2_var, app.vib_zeta2_var, app.vib_notch_q_var, app.vib_enabled_var):
        _bind_var_trace(cvs, v_tr, _refresh_vib_vf_ui)
    return outer
def build_tab_vib_analysis(app, parent):
    """Tab 4 — Thuần 100% Đo đạc, Phổ FFT & Campbell: 38% Trái (Đo đạc + Bảng dải tránh) | 62% Phải (3 KPI + Bảng 6 khớp + Campbell)."""
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    outer, tab = _wrap_auto_vscroll(parent, cd, pad=(6, 6) if cd else (8, 8), expand_row1=False)
    row_gap, card_gap = (0, 5 if hi_dpi else 7), (0, 6 if cd else 8)
    rh1, rh2, rh3 = (30 if hi_dpi else 34), (27 if hi_dpi else 30), (27 if hi_dpi else 30)
    card_pad = (8, 6) if cd else (10, 8)
    main_g = _gw(tk.Frame(tab, bg=ISA_BG_WINDOW), 0, 0, "nsew")
    main_g.columnconfigure(0, weight=38, uniform="t4_cols")
    main_g.columnconfigure(1, weight=62, uniform="t4_cols")
    main_g.rowconfigure(0, weight=1)
    left_col = _gw(tk.Frame(main_g, bg=ISA_BG_WINDOW), 0, 0, "nsew", (0, 4 if cd else 6))
    left_col.columnconfigure(0, weight=1)
    left_col.rowconfigure(1, weight=1)
    _, b1 = _make_card_at(left_col, "ĐO ĐẠC & PHÂN TÍCH", 0, 0, "ew", 0, card_gap, pad=card_pad, compact=False)
    _cfg_cols(b1, (1, 1), uniform="an2")
    b1.rowconfigure(0, minsize=rh1, weight=0)
    b1.rowconfigure(1, minsize=rh3, weight=0)
    app.chk_vib_autopoll = _gw(make_toggle_btn(b1, "Đọc 4 Hz", app.lqr_autopoll_var, compact=cd, text_on="● Đọc 4 Hz", text_off="○ Đọc 4 Hz", role_on="success", role_off="toggle_muted"), 0, 0, "nsew", (0, 3), row_gap)
    app.btn_vib_fft = _gw(make_btn(b1, "Phổ FFT", app.open_vibration_fft_window, role="neutral", compact=cd, tooltip="FFT (Fast Fourier Transform): Biến đổi Fourier nhanh phân tích phổ tần số dao động 6 khớp và đường cong độ nhạy V(f)."), 0, 1, "nsew", (3, 0), row_gap)
    app.btn_res_apply_feed = _gw(make_btn(b1, "Áp Feed an toàn", app.apply_safe_resonance_feed, role="neutral", compact=cd, tooltip="Tự động đặt tỷ lệ Feed Override an toàn để đưa vận tốc khớp ra khỏi vùng cộng hưởng Campbell."), 1, 0, "nsew", 0, 0, columnspan=2)
    campbell_tip = "Biểu đồ Campbell: Xác định dải vận tốc khớp dễ kích thích cộng hưởng cơ khí (bội tần bước trùng tần số riêng fn1/fn2)."
    c_band, b2 = _make_card_at(left_col, "DẢI VẬN TỐC CỘNG HƯỞNG CẦN TRÁNH (K1/K2/K3)", 1, 0, "nsew", 0, 0, pad=card_pad, compact=False)
    attach_tooltip(c_band._title_lbl, campbell_tip)
    b2.columnconfigure(0, weight=1)
    btbl = _gw(tk.Frame(b2, bg=ISA_BORDER_CARD, bd=0), 0, 0, "ew", 0, (0, 8))
    btbl.columnconfigure(0, weight=24, uniform="cb_c")
    btbl.columnconfigure(1, weight=52, uniform="cb_c")
    btbl.columnconfigure(2, weight=24, uniform="cb_c")
    for ci, htxt, anch in ((0, "Trục", "w"), (1, "Dải cấm (°/s)", "w"), (2, "Khuyên dùng", "center")):
        _gw(tk.Label(btbl, text=htxt, font=FONT_UI_SM_BOLD, bg=ISA_BG_BTN_HOVER, fg=ISA_TEXT_PRIMARY, anchor=anch, padx=6, pady=4), 0, ci, "nsew", (1 if ci == 0 else 0, 1), (1, 1))
    for r_i, (ax_s, ban_s, ok_s) in enumerate((
        ("K1 (Lắc đế)", "2.02–3.51 · 52.07–70.45", "6.0–42.0"),
        ("K2 (Vai)", "1.06–3.39 · 15.89–21.50 · 31.78–42.99", "4.5–15.0"),
        ("K3 (Khuỷu)", "1.01–3.23 · 11.12–15.05 · 19.73–30.10", "4.0–11.0"),
    ), start=1):
        btbl.rowconfigure(r_i, minsize=28 if hi_dpi else 32)
        r_bg = ISA_BG_CARD if (r_i % 2 == 1) else ISA_BG_SURFACE
        _gw(tk.Label(btbl, text=ax_s, font=FONT_UI_SM_BOLD, bg=r_bg, fg=ISA_TEXT_SECONDARY, anchor="w", padx=6, pady=4), r_i, 0, "nsew", (1, 1), (0, 1))
        _gw(tk.Label(btbl, text=ban_s, font=FONT_UI_SM, bg=r_bg, fg=ISA_TEXT_PRIMARY, anchor="w", padx=6, pady=4), r_i, 1, "nsew", (0, 1), (0, 1))
        _gw(tk.Label(btbl, text=ok_s, font=FONT_UI_SM_BOLD, bg=r_bg, fg=ISA_READY_GREEN, anchor="center", padx=5, pady=4), r_i, 2, "nsew", (0, 1), (0, 1))
    b2.rowconfigure(1, weight=1)
    lbl_enc_note = _gw(tk.Label(b2, text="Đo trực tiếp từ 6 Encoder (HPF 1.5 Hz + EWMA RMS + Goertzel 8 tần số / 250 ms).", font=FONT_UI_SM, bg=ISA_BG_SURFACE, fg=ISA_TEXT_MUTED, anchor="w", justify="left", padx=8, pady=5, highlightthickness=1, highlightbackground=ISA_BG_BTN_HOVER), 2, 0, "sew", 0, 0)
    attach_tooltip(lbl_enc_note, "HPF 1.5 Hz (High-Pass Filter): Lọc bỏ chuyển động chậm để tách riêng dao động rung; EWMA RMS: Tính biên độ hiệu dụng trượt; Goertzel: Tính phổ biên độ nhanh tại 8 tần số đặc trưng mỗi 250 ms.")
    right_col = _gw(tk.Frame(main_g, bg=ISA_BG_WINDOW), 0, 1, "nsew", (4 if cd else 6, 0))
    right_col.columnconfigure(0, weight=1)
    right_col.rowconfigure(1, weight=1)
    _, b_vib = _make_card_at(right_col, "GIÁM SÁT DAO ĐỘNG 6 KHỚP (K1..K6)", 0, 0, "ew", 0, card_gap, pad=card_pad, compact=cd, rows=((0, 0), (1, 0)))
    rms_max_var = _ensure_str_var(app, "vib_rms_max_var", "—°")
    safe_feed_var = _ensure_str_var(app, "res_safe_feed_var", "100%")
    _ensure_str_var(app, "vib_summary_kpi_var", "Mẫu FFT: 0  |  RMS lớn nhất: —°  |  Tần số đỉnh: — Hz")
    vkpi_bar = _gw(tk.Frame(b_vib, bg=ISA_BG_CARD), 0, 0, "ew", 0, (0, 8 if not cd else 6))
    _cfg_cols(vkpi_bar, (1, 1, 1), uniform="t4_kpi3")
    rms_tip = "Rung RMS (Root Mean Square): Biên độ dao động hiệu dụng của khớp quanh quỹ đạo mục tiêu (độ)."
    for ci, (attr, ktitle, kvar, ktip) in enumerate((
        ("lbl_vib_summary_kpi", "RUNG RMS MAX", rms_max_var, rms_tip),
        ("lbl_vib_dom", "ĐỈNH FFT", app.vib_dom_peak_var, "Tần số đỉnh (Hz) có biên độ dao động mạnh nhất trong phổ FFT đo từ Encoder 6 khớp."),
        ("lbl_res_safe_feed", "FEED AN TOÀN", safe_feed_var, "Tỷ lệ Feed Override an toàn đề xuất từ phân tích cộng hưởng Campbell (tự cập nhật mỗi khi bấm TÍNH)."),
    )):
        px_k = (0, 4) if ci == 0 else ((4, 0) if ci == 2 else (4, 4))
        _, lbl_v = _make_kpi_tile(vkpi_bar, ktitle, kvar, ci, px=px_k, compact=cd, tooltip=ktip)
        setattr(app, attr, lbl_v)
    pad_l, pad_v = (8 if cd else 10, 3), (5, 3)
    app.vib_diag_cells = _build_diag_grid(b_vib, "Dao động / Khớp", "K{}", 142 if cd else 156, "vib_jcol", (
        ("rms", "Rung RMS (°)"),
        ("peak_hz", "Đỉnh FFT (Hz)"),
    ), app.vib_diag_vars, FONT_UI_BOLD, hdr_pad=pad_l, lbl_pad=pad_l, cell_pad=pad_v, center_keys=("rms", "peak_hz"), row_in_parent=1, row_minsize=28 if hi_dpi else 32, expand_rows=False, row_tooltips={"rms": rms_tip, "peak_hz": "Tần số đỉnh dao động mạnh nhất (Hz) đo bằng phân tích FFT trên từng khớp."})
    if isinstance(getattr(app, "lqr_diag_cells", None), dict):
        app.lqr_diag_cells["vib_rms"], app.lqr_diag_cells["peak_hz"] = app.vib_diag_cells["rms"], app.vib_diag_cells["peak_hz"]
    def _build_res_hdr(hdr):
        app.lbl_res_badge = _pw(tk.Label(hdr, textvariable=app.res_warning_badge_var, font=FONT_UI_SM_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_SECONDARY, relief="flat", bd=0, highlightthickness=1, highlightbackground=ISA_BG_BTN_HOVER, padx=6 if cd else 8, pady=1 if hi_dpi else 2), "right", (4, 6), 2)
        attach_tooltip(app.lbl_res_badge, campbell_tip)
    c_res, b_res = _make_card_at(right_col, "PHÂN TÍCH CỘNG HƯỞNG CAMPBELL (K1/K2/K3)", 1, 0, "nsew", 0, 0, pad=card_pad, compact=cd, rows=((0, 1),), header_builder=_build_res_hdr)
    attach_tooltip(c_res._title_lbl, campbell_tip)
    app.txt_res_report, app.scr_res_report = _build_scrolled_view(b_res, tk.Text, r=0, c=0, width=32 if cd else 38, height=5, wrap="word", font=FONT_UI, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, relief="flat", bd=0, highlightthickness=1, highlightbackground=ISA_BG_BTN_HOVER, padx=8, pady=5)
    app.txt_res_report.insert("1.0", ("Dải vận tốc cộng hưởng cần tránh (4000 PPR) — tự động phân tích mỗi khi bấm [TÍNH]:\n" "• K1 (lắc đế): tránh [2.02..3.51] & [52.07..70.45] °/s | Khuyên dùng: 6.0..42.0 °/s\n" "• K2 (vai): tránh [1.06..3.39], [15.89..21.50] & [31.78..42.99] °/s | Khuyên dùng: 4.5..15.0 °/s\n" "• K3 (khuỷu): tránh [1.01..3.23], [11.12..15.05] & [19.73..30.10] °/s | Khuyên dùng: 4.0..11.0 °/s"))
    app.txt_res_report.configure(state="disabled")
    return outer
build_tab_lqr_vib_unified = build_tab_lqr_encoder = build_tab_lqr_only
# ======================================================================
# Lazy-Loaded Runtime Controllers (giữ cold import robot_control < 150 ms)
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
        for attr, val in (("hdr_wcet_pill_var", "WCET: — µs"), ("hdr_fw_pill_var", "FW: —"), ("lqr_diag_mode_var", "Chưa kết nối"), ("lqr_diag_wcet_var", "— µs"), ("lqr_enc_rms_var", "—°"), ("vib_resguard_scale_var", "100%"), ("vib_dom_peak_var", "— Hz"), ("vib_rms_max_var", "—°"), ("res_safe_feed_var", "100%"), ("vib_summary_kpi_var", "Mẫu FFT: 0  |  RMS lớn nhất: —°  |  Tần số đỉnh: — Hz")):
            if (sv := getattr(app, attr, None)) is not None: sv.set(val)
        _cfg_colors(app, (("lbl_hdr_wcet_pill", ISA_BG_WINDOW, ISA_TEXT_SECONDARY), ("lbl_hdr_fw_pill", ISA_BG_WINDOW, ISA_TEXT_SECONDARY), ("lbl_lqr_wcet", ISA_BG_SURFACE, ISA_TEXT_PRIMARY), ("lbl_vib_resguard", ISA_BG_SURFACE, ISA_TEXT_PRIMARY), ("lbl_res_safe_feed", ISA_BG_SURFACE, ISA_TEXT_PRIMARY)))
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
    app.lqr_diag_mode_var.set(f"M{mode} ({bin(flags & 0xFF).count('1')}/8 cờ)")
    if hasattr(app, "hdr_lqr_pill_var"): app.hdr_lqr_pill_var.set("LQR: BẬT" if mode > 0 else "LQR: TẮT")
    app.lqr_diag_wcet_var.set(f"{wcet} µs" if wcet >= 0 else "— µs")
    app.hdr_wcet_pill_var.set(f"WCET: {wcet} µs" if wcet >= 0 else "WCET: — µs")
    wcet_bg, wcet_fg = _tier_colors(wcet, 450, 750) if wcet >= 0 else (ISA_BG_SURFACE, ISA_TEXT_PRIMARY)
    hdr_wcet_bg, hdr_wcet_fg = (ISA_BG_WINDOW, ISA_TEXT_SECONDARY) if wcet_bg == ISA_BG_SURFACE else (wcet_bg, wcet_fg)
    fin_enc = [v for v in e_enc if math.isfinite(v)]
    app.lqr_enc_rms_var.set(f"{math.sqrt(sum(v * v for v in fin_enc) / len(fin_enc)):.3f}°" if fin_enc else "—°")
    _cfg_colors(app, (("lbl_lqr_wcet", wcet_bg, wcet_fg), ("lbl_hdr_wcet_pill", hdr_wcet_bg, hdr_wcet_fg)))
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
        pc_sh_sup = bool(getattr(app, "_mcu_shaper_suppressed_for_pc_traj", False)) and bool(getattr(app, "vib_enabled_var", None) and app.vib_enabled_var.get())
        sh_eff = ((sm != 0) and (bool(fl & VIB_FLAG_SHAPER) or sm == 5)) or pc_sh_sup
        app.hdr_vib_pill_var.set("Chống rung: BẬT" if sh_eff else "Chống rung: TẮT")
    app.vib_resguard_scale_var.set(f"{rg / 10.0:.1f}%")
    if (lbl_rg := getattr(app, "lbl_vib_resguard", None)) is not None: _set_kpi_tile_colors(lbl_rg, ISA_WARN_BG if rg < 995 else ISA_BG_SURFACE, ISA_WARN_AMBER if rg < 995 else ISA_TEXT_PRIMARY)
    valid_idxs = [i for i in range(6) if math.isfinite(vrms[i])]
    dom_i = max(valid_idxs, key=lambda i: vrms[i]) if valid_idxs else -1
    app.vib_dom_peak_var.set(f"K{dom_i + 1} · {f'{pfreq[dom_i]:.2f} Hz' if math.isfinite(pfreq[dom_i]) else '— Hz'}" if dom_i >= 0 else "— Hz")
    rms_s = f"{vrms[dom_i]:.3f}°" if (dom_i >= 0 and math.isfinite(vrms[dom_i])) else "—°"
    if hasattr(app, "vib_rms_max_var"): app.vib_rms_max_var.set(rms_s)
    if hasattr(app, "vib_summary_kpi_var"):
        n_fft = max(int(getattr(getattr(app, "_lqr_vib_ring", None), "step_enc_count", 0) or 0), len(getattr(app, "_live_chart_history", ()) or ()))
        f_s = f"{pfreq[dom_i]:.2f} Hz" if (dom_i >= 0 and math.isfinite(pfreq[dom_i])) else "— Hz"
        app.vib_summary_kpi_var.set(f"Mẫu FFT: {n_fft}  |  RMS lớn nhất: {rms_s}  |  Tần số đỉnh: {f_s}")
    cells_r = getattr(app, "vib_diag_cells", {}).get("rms") or getattr(app, "lqr_diag_cells", {}).get("vib_rms")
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
    if (sf_v := getattr(app, "res_safe_feed_var", None)) is not None: sf_v.set(f"{safe_scale * 100.0:.0f}%")
    if (lbl_sf := getattr(app, "lbl_res_safe_feed", None)) is not None:
        _set_kpi_tile_colors(lbl_sf, (ISA_WARN_BG if has_warn else ISA_BG_SURFACE), (ISA_WARN_AMBER if has_warn else ISA_TEXT_PRIMARY))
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
    ctl_r0 = _gw(ttk.Frame(body, style="Card.TFrame"), 0, 0, "ew", 0, (0, 2))
    _cfg_cols(ctl_r0, (1, 1, 1, 1), uniform="ctl4")
    for ci, (attr, txt, bg_c, cmd, dis, tip_s) in enumerate((("btn_on", "ON", ISA_OFF_GRAY, app.toggle_on, False, None), ("btn_brake", "PHANH", ISA_OFF_GRAY, app.toggle_brake, False, None), ("btn_set_home", "ĐẶT GỐC", ISA_OFF_GRAY, app.set_home_origin, False, None), ("btn_home", "HOME", ISA_OFF_GRAY, app.return_home, False, None))):
        setattr(app, attr, _gw(make_hw_btn(ctl_r0, txt, cmd, bg=bg_c, padx=hw_px, pady=dk_py, disabled=dis, tooltip=tip_s), 0, ci, "ew", (0 if ci == 0 else 3, 0), 0))
    ctl_r1 = _gw(ttk.Frame(body, style="Card.TFrame"), 1, 0, "ew", 0, 0)
    _cfg_cols(ctl_r1, (1, 1, 1), uniform="ctl3")
    for ci, (attr, txt, bg_c, cmd, dis, tip_s) in enumerate((("btn_run_qd", "CHẠY QĐ", ISA_OFF_GRAY, app.run_trajectory, False, None), ("btn_pause", "TẠM DỪNG", ISA_OFF_GRAY, app.toggle_pause_resume, True, None), ("btn_en_all", "EN ALL", ISA_OFF_GRAY, app.toggle_all_drivers, False, "EN ALL (Enable All): Bật hoặc tắt đồng loạt nguồn kích 6 bộ điều khiển động cơ (Driver EN1..EN6)."))):
        setattr(app, attr, _gw(make_hw_btn(ctl_r1, txt, cmd, bg=bg_c, padx=hw_px, pady=dk_py, disabled=dis, tooltip=tip_s), 0, ci, "ew", (0 if ci == 0 else 3, 0), 0))
    app.btn_resume, app.btn_start_qd, app.btn_return_home = app.btn_pause, app.btn_run_qd, app.btn_home
    _gw(ttk.Separator(body, orient="horizontal"), 2, 0, "ew", 0, (2 if hi_dpi else 3))
    en_row = _gw(ttk.Frame(body, style="Card.TFrame"), 3, 0, "ew")
    _cfg_cols(en_row, (1,) * 6, uniform="en6")
    app.btn_en = [_gw(make_hw_btn(en_row, f"EN{idx + 1}", lambda ax=idx: app.toggle_driver(ax), bg=ISA_OFF_GRAY, padx=hw_px, pady=en_py, tooltip=f"EN{idx + 1} (Enable Driver khớp K{idx + 1}): Bật/tắt tín hiệu kích hoạt Driver động cơ trục K{idx + 1}."), 0, idx, "ew", (0 if idx == 0 else 3, 0)) for idx in range(6)]
def app_build_frame_chay_tay(app, parent):
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    row_py = 1 if hi_dpi else 2
    frm, body = app._create_collapsible_section(parent, "CHẠY TAY", "btn_toggle_chay_tay", body_padding=(6, 4), extra_header_builder=lambda hdr: _set_aliases(app, _pw(make_btn(hdr, "TT/ENC: TT", app.toggle_theta_sync_source, role="neutral", compact=True, tooltip="Chọn nguồn góc đồng bộ cho ô chạy tay: TT (góc Tính toán) hoặc ENC (góc đọc từ Encoder thực tế)."), "right", (4, 6 if not cd else 4), 2 if not hi_dpi else 1), "btn_st_enc", "btn_sync_source"))
    app.frm_chay_tay = _gw(frm, 0, 0, "nsew")
    pm_min = 34 if hi_dpi else (36 if cd else 40)
    body.columnconfigure(0, weight=0, minsize=28)
    body.columnconfigure(1, weight=3)
    body.columnconfigure(2, weight=0, minsize=pm_min, uniform="jog_pm")
    body.columnconfigure(3, weight=0, minsize=pm_min, uniform="jog_pm")
    _gw(ttk.Label(body, text="", style="Hdr.TLabel"), 0, 0, "w")
    _gw(ttk.Label(body, text="θ (°)", style="Hdr.TLabel"), 0, 1, "n", 0, (0, 2))
    step_row = _gw(ttk.Frame(body, style="Card.TFrame"), 0, 2, "ew", 0, (0, 2), columnspan=2)
    step_row.columnconfigure(1, weight=1)
    _gw(ttk.Label(step_row, text="Bước°", style="Hdr.TLabel"), 0, 0, "w", (0, 3))
    step_ent = _gw(ttk.Entry(step_row, textvariable=app.jog_step_deg_var, width=5, justify="center", exportselection=0), 0, 1, "ew")
    _set_aliases(app, step_ent, "ent_jog_step_deg", "ent_joint_jog_deg", "entry_joint_jog_deg")
    app.ent_theta, app.btn_minus, app.btn_plus = [], [], []
    def _mark_edit(_e=None):
        app._theta_dirty, app._theta_from_enc_unmodified = True, False
    for idx, h_def in enumerate(("0", "90", "0", "0", "-90", "0")):
        _gw(ttk.Label(body, text=f"K{idx + 1}", style="Hdr.TLabel"), idx + 1, 0, "w", (0, 4), row_py)
        et = _gw(ttk.Entry(body, width=8 if cd else 10, justify="center", exportselection=0), idx + 1, 1, "ew", (0, 8), row_py)
        et.insert(0, h_def)
        _bind_events(et, ("<KeyRelease>", "<<Paste>>"), _mark_edit)
        app.ent_theta.append(et)
        for col_b, txt_b, sgn, px, lst in ((2, "-", -1.0, (0, 2), app.btn_minus), (3, "+", +1.0, (2, 0), app.btn_plus)): lst.append(_gw(make_btn(body, txt_b, lambda ax=idx, s=sgn: app.jog_joint_step(ax, s), role="neutral", compact=True, width=3), idx + 1, col_b, "nsew", px, row_py))
    act_box = _gw(ttk.Frame(body, style="Card.TFrame"), 7, 0, "ew", 0, (4 if cd else 6, 0), columnspan=4)
    _cfg_cols(act_box, (1, 1), uniform="man_act")
    for ci, (attr, txt, role_a, cmd, px) in enumerate((("btn_save_angle", "LƯU GÓC", "neutral", app.save_current_angle_as_origin, (0, 3)), ("btn_run", "CHẠY", "primary", app.run_manual_angles, (3, 0)))): setattr(app, attr, _gw(make_btn(act_box, txt, cmd, role=role_a, compact=cd), 0, ci, "ew", px, row_py, ipady=2 if not hi_dpi else 0))
    _gw(ttk.Separator(body, orient="horizontal"), 8, 0, "ew", 0, (4 if cd else 6, 4 if cd else 6), columnspan=4)
    cj_box = _gw(ttk.Frame(body, style="Card.TFrame"), 9, 0, "ew", 0, 0, columnspan=4)
    _cfg_cols(cj_box, (1,) * 6, uniform="cj_col")
    cj_hdr = _gw(ttk.Frame(cj_box, style="Card.TFrame"), 0, 0, "ew", 0, (0, 4), columnspan=6)
    lbl_jog_tcp = _pw(ttk.Label(cj_hdr, text="Jog TCP:", style="Hdr.TLabel"), "left", (0, 8))
    attach_tooltip(lbl_jog_tcp, "Jog TCP (Tool Center Point): Nhích từng bước điểm đầu ngòi bút theo tọa độ không gian Đề-các (X, Y, Z) và góc nghiêng (R, P, Yw).")
    for lbl_s, attr, alias, var, px, jtip in (
        ("Δmm", "ent_jog_mm", "entry_cart_jog_mm", app.cart_jog_step_mm_var, (3, 10), "Bước dịch chuyển tịnh tiến mỗi lần nhấn Jog TCP theo trục X, Y, Z (đơn vị mm)."),
        ("Δ°", "ent_jog_deg", "entry_cart_jog_deg", app.cart_jog_step_deg_var, (3, 0), "Bước xoay góc định hướng mỗi lần nhấn Jog TCP theo Roll (R), Pitch (P), Yaw (Yw) (đơn vị độ)."),
    ):
        jlbl = _pw(ttk.Label(cj_hdr, text=lbl_s, style="Hdr.TLabel"), "left", 0)
        jent = _pw(ttk.Entry(cj_hdr, textvariable=var, width=4 if cd else 5, justify="center", exportselection=0), "left", px)
        attach_tooltip(jlbl, jtip)
        attach_tooltip(jent, jtip)
        _set_aliases(app, jent, attr, alias)
    _orient_tips = {
        "-R": "Roll (R): Xoay đầu bút quanh trục X của hệ tọa độ công cụ.", "+R": "Roll (R): Xoay đầu bút quanh trục X của hệ tọa độ công cụ.",
        "-P": "Pitch (P): Nghiêng đầu bút quanh trục Y của hệ tọa độ công cụ.", "+P": "Pitch (P): Nghiêng đầu bút quanh trục Y của hệ tọa độ công cụ.",
        "-Yw": "Yaw (Yw): Xoay hướng đầu bút quanh trục Z của hệ tọa độ công cụ.", "+Yw": "Yaw (Yw): Xoay hướng đầu bút quanh trục Z của hệ tọa độ công cụ.",
    }
    app.cart_jog_buttons = {lbl_j: _gw(make_btn(cj_box, lbl_j, lambda a=ax_j, s=sgn_j: app.jog_tcp(a, s), role="neutral", compact=True, tooltip=_orient_tips.get(lbl_j)), row_i, col_i, "ew", 1, py) for row_i, py, specs in ((1, row_py, (("-X", "x", -1.0), ("+X", "x", 1.0), ("-Y", "y", -1.0), ("+Y", "y", 1.0), ("-Z", "z", -1.0), ("+Z", "z", 1.0))), (2, 0, (("-R", "roll", -1.0), ("+R", "roll", 1.0), ("-P", "pitch", -1.0), ("+P", "pitch", 1.0), ("-Yw", "yaw", -1.0), ("+Yw", "yaw", 1.0)))) for col_i, (lbl_j, ax_j, sgn_j) in enumerate(specs)}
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
    for ci, txt, anch, htip in (
        (0, "", "center", None),
        (1, "TÍNH TOÁN", "center", "Góc khớp và tọa độ TCP (X, Y, Z, R, P, Y) tính toán lý thuyết từ quỹ đạo / động học thuận."),
        (2, "ENCODER", "center", "Góc khớp và tọa độ TCP đo phản hồi thực tế từ 6 bộ mã hóa vòng quay (Encoder) trên robot."),
    ):
        hlbl = _gw(tk.Label(tbl, text=txt, font=FONT_UI_BOLD, bg=ISA_BG_BTN_HOVER, fg=ISA_TEXT_PRIMARY, anchor=anch, padx=4, pady=2 if cd else 3), 0, ci, "nsew", (1 if ci == 0 else 0, 1), (1, 1))
        if htip: attach_tooltip(hlbl, htip)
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
    _cfg_cols(btn_bar, (58, 42))
    for ci, (attr, txt, role_g, cmd, px) in enumerate((("btn_open_3d_robot", "3D / MÔ PHỎNG", "neutral", app.open_3d_robot_window, (0, 3)), ("btn_open_charts", "BIỂU ĐỒ", "primary", app.open_charts_window, (3, 0)))): setattr(app, attr, _gw(make_btn(btn_bar, txt, cmd, role=role_g, compact=True), 0, ci, "ew", px, 0, ipady=2 if not hi_dpi else 0))
    app.btn_sim = app.btn_open_3d_robot
def app_build_frame_cau_hinh_nang_cao(app, parent, choices):
    """Tab 1 Cấu hình nâng cao gọn 1 hàng ngang duy nhất (6 mục phần cứng/vận hành — phần tối ưu quỹ đạo đã tự chạy trong [TÍNH])."""
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    ry = 1 if hi_dpi else 2
    frm, body = app._create_collapsible_section(parent, "CẤU HÌNH NÂNG CAO", "btn_toggle_cau_hinh_nang_cao", initial_open=False, body_padding=(4, 2) if hi_dpi else ((6, 2) if cd else (8, 4)))
    app.frm_cau_hinh_nang_cao = app.frm_adv_config = _gw(frm, 2, 0, "ew", 0, (0, 1), columnspan=4)
    app.btn_toggle_adv = app.btn_toggle_cau_hinh_nang_cao
    body.columnconfigure(12, weight=1, minsize=8)
    rh = 25 if hi_dpi else 28
    body.rowconfigure(0, minsize=rh)
    px_l = (0, 5 if cd else 6)
    w_ppr, w_d6, w_num = (7 if hi_dpi else 8), (15 if hi_dpi else (16 if cd else 17)), (5 if hi_dpi else 6)
    # 1) Vi bước
    _gw(ttk.Label(body, text="Vi bước", style="Card.TLabel"), 0, 0, "w", px_l, ry)
    cb_ppr = _gw(ttk.Combobox(body, textvariable=app.motor_ppr_var, values=choices["ppr"], width=w_ppr, state="readonly"), 0, 1, "ew", 0, ry)
    cb_ppr.bind("<<ComboboxSelected>>", lambda _e=None: app._on_ppr_changed())
    _set_aliases(app, cb_ppr, "cmb_ppr", "motor_ppr_selector")
    # 2) Đầu bút d6 + Sửa d6
    d6_tip = "d6 (mm): Chiều dài từ cổ tay (khớp 6) đến đầu ngòi bút theo bảng tham số động học Denavit-Hartenberg (DH)."
    lbl_d6 = _gw(ttk.Label(body, text="Đầu bút d6", style="Card.TLabel"), 0, 3, "w", px_l, ry)
    cb_d6 = _gw(ttk.Combobox(body, textvariable=app.dh_profile_var, values=app._dh_d6_choices, width=w_d6, state="readonly"), 0, 4, "ew", (0, 4), ry)
    _bind_events(cb_d6, ("<<ComboboxSelected>>", "<Return>", "<FocusOut>"), app._on_dh_d6_changed)
    attach_tooltip(lbl_d6, d6_tip)
    attach_tooltip(cb_d6, d6_tip)
    _set_aliases(app, cb_d6, "cmb_dh_d6", "dh_profile_selector")
    _set_aliases(app, _gw(make_btn(body, "Sửa d6", app.toggle_edit_d6, role="neutral", compact=True, tooltip="Mở khóa cho phép nhập tùy chỉnh chiều dài đầu bút d6 (mm) trực tiếp."), 0, 5, "nsew", 0, ry), "btn_edit_d6")
    # 3) Lót đế
    pad_tip = "Lót đế (mm): Chiều cao tấm kê đế robot cộng thêm vào thông số động học d1 (0..200 mm)."
    lbl_pad = _gw(ttk.Label(body, text="Lót đế", style="Card.TLabel"), 0, 7, "w", px_l, ry)
    app.ent_base_pad_mm = _gw(ttk.Entry(body, textvariable=app.base_pad_mm_var, width=w_num, justify="center", exportselection=0), 0, 8, "ew", 0, ry)
    _bind_events(app.ent_base_pad_mm, ("<Return>", "<FocusOut>"), app._on_base_pad_changed)
    attach_tooltip(lbl_pad, pad_tip)
    attach_tooltip(app.ent_base_pad_mm, pad_tip)
    # 4) Trễ bút
    lag_tip = "Trễ bút (mm): Bù khoảng kéo trễ cơ học của ngòi bút lông thư pháp dọc theo hướng chuyển động."
    lbl_lag = _gw(ttk.Label(body, text="Trễ bút", style="Card.TLabel"), 0, 10, "w", px_l, ry)
    ent_lag = _gw(ttk.Entry(body, textvariable=app.brush_lag_var, width=w_num, justify="center", exportselection=0), 0, 11, "ew", 0, ry)
    if hasattr(app, "sanitize_brush_lag_entry"): _bind_events(ent_lag, ("<Return>", "<FocusOut>"), app.sanitize_brush_lag_entry)
    attach_tooltip(lbl_lag, lag_tip)
    attach_tooltip(ent_lag, lag_tip)
    _set_aliases(app, ent_lag, "ent_brush_lag", "entry_brush_lag", "ent_lag_mm")
    for sep_attr, col_s in (("sep_adv_1", 2), ("sep_adv_2", 6), ("sep_adv_3", 9), ("sep_adv_4", 13)): setattr(app, sep_attr, _gw(tk.Frame(body, bg=ISA_BG_BTN_HOVER, width=1), 0, col_s, "ns", 6 if cd else 9, ry))
    # 5-6) Lưu CSV & Soft-Lim
    tog_grid = _gw(ttk.Frame(body, style="Card.TFrame"), 0, 14, "nsew", 0, 0)
    tog_min = 90 if hi_dpi else (96 if cd else 104)
    for ci in range(2): tog_grid.columnconfigure(ci, weight=1, uniform="adv2", minsize=tog_min)
    tog_grid.rowconfigure(0, weight=1, minsize=rh)
    for ci, (txt, var, cmd, tip, names) in enumerate((
        ("Lưu CSV", app.telemetry_csv_var, app._on_telemetry_csv_toggled, "Ghi dữ liệu đo thời gian thực (Telemetry: góc tính toán, Encoder, LQR, rung) ra tệp CSV.", ("chk_telemetry_csv", "chk_telemetry")),
        ("Soft-Lim", app.soft_limits_var, app._on_soft_limits_toggled, "Soft-Limits (CMD 0x36): Giới hạn mềm góc khớp chạy ngay trên STM32 để chặn va chạm cơ khí.", ("chk_soft_limits",)),
    )):
        _set_aliases(app, _gw(make_toggle_btn(tog_grid, txt, var, command=cmd, compact=True, tooltip=tip), 0, ci, "nsew", (0 if ci == 0 else 4, 0), ry), *names)
    sl_host = _gw(ttk.Frame(body, style="Card.TFrame"), 0, 15, "e", (4, 0), ry)
    app.btn_clear_soft_limits = make_btn(sl_host, "Xóa chốt SL", app.clear_soft_limits_trip, role="warning", compact=True, tooltip="Xóa chốt lỗi chạm giới hạn mềm (Soft-Limit) trên STM32 (CMD 0x36).")
def app_build_frame_thong_bao(app, parent):
    cd = bool(getattr(app, "_compact_dpi", False))
    def _build_hdr(hdr):
        for attr, txt, cmd, px in (("btn_clear_log", "XÓA", app.clear_log, (4 if cd else 8, 3)), ("btn_copy_log", "CHÉP", app.copy_log, (0, 3)), ("btn_expand_log", "▲ MỞ RỘNG", app._toggle_expand_log, (0, 3))): setattr(app, attr, _pw(make_btn(hdr, txt, cmd, role="neutral", compact=True), "left", px, 2))
        if hasattr(app, "auto_scroll_var"): app.chk_auto_scroll = _pw(make_toggle_btn(hdr, "Tự cuộn", app.auto_scroll_var, compact=True), "left", (2 if cd else 4, 3), 2)
        app.pbar_bg_job = ttk.Progressbar(hdr, mode="indeterminate", length=95 if cd else 110)
        app.lbl_bg_job = tk.Label(hdr, textvariable=_ensure_str_var(app, "_bg_job_status_var", ""), font=FONT_UI_BOLD, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, anchor="e")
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
    "app_on_vib_ui_changed", "app_open_3d_robot_window", "app_open_lqr_live_window", "app_open_vibration_fft_window", "app_open_views_cartesian_window", "app_open_views_joint_window", "app_parse_manual_segment_times", "app_poll_bg_jobs", "app_reset_all_charts_zoom", "app_reset_lqr_defaults", "app_reset_lqr_only_defaults", "app_reset_vib_defaults",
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
