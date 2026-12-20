# -*- coding: utf-8 -*-
"""Các cụm giao diện chuyên sâu ISA-101 Light (Segoe UI 10pt, 0 import nặng) cho Robot 6-DOF STM32H723."""

import math
import os
import sys
import time

from modules.thong_so_robot import LazyMod as _LazyMod, suppress

re, tk, ttk = _LazyMod("re"), _LazyMod("tkinter"), _LazyMod("tkinter.ttk")

# HMI v2.0 Design System Tokens — ISA-101 Light (WCAG 2.1 AA/AAA, 0 Teal/Sky/Cyan/Cam)
ISA_BG_WINDOW = ISA_BG_APP = "#f8fafc"
ISA_BG_CARD = "#ffffff"
ISA_BG_SURFACE = "#f1f5f9"
ISA_BG_BTN_HOVER = ISA_BORDER_CARD = "#e2e8f0"
ISA_BORDER_INPUT = "#cbd5e1"
ISA_TEXT_PRIMARY, ISA_TEXT_SECONDARY, ISA_TEXT_MUTED, ISA_OFF_GRAY = "#0f172a", "#334155", "#475569", "#4b5563"
ISA_ACCENT, ISA_ACCENT_SOFT, ISA_ACCENT_DARK = "#1d4ed8", "#dbeafe", "#1e3a8a"
ISA_READY_GREEN, ISA_READY_SOFT, ISA_READY_BG = "#15803d", "#dcfce7", "#f0fdf4"
ISA_WARN_AMBER, ISA_WARN_SOFT, ISA_WARN_BG = "#b45309", "#fef3c7", "#fffbeb"
ISA_ALARM_RED, ISA_ALARM_DARK, ISA_ALARM_SOFT = "#dc2626", "#b91c1c", "#fef2f2"

UI_FONT_FAMILY, UI_FONT_SIZE = "Segoe UI", 10
FONT_UI = FONT_BODY = (UI_FONT_FAMILY, UI_FONT_SIZE)
FONT_UI_BOLD = (UI_FONT_FAMILY, UI_FONT_SIZE, "bold")

# Mặc định đồng bộ 1:1 với thong_so_nhung_stm32.json (PA7) & CMD 0x32 (v505)
PA7_FN1_HZ, PA7_ZETA1, PA7_FN2_HZ, PA7_ZETA2 = 12.252, 0.035, 14.539, 0.035
PA7_FN3_HZ, PA7_NOTCH_Q = 25.790, 4.5
VIB_FLAG_NOTCH, VIB_FLAG_SHAPER, VIB_FLAG_RES_GUARD, VIB_FLAG_ADAPTIVE = 0x01, 0x02, 0x04, 0x08
VIB_FLAG_COMPLIANCE, VIB_FLAG_LUGRE_FRIC, VIB_FLAG_EKF_VEL, VIB_FLAG_ENC_STRICT = 0x10, 0x20, 0x40, 0x80
VIB_FLAGS_V504_DEFAULT, VIB_FLAGS_V505_FULL = 0x07, 0x77

LQR_MODE_CHOICES = (
    "0: Tắt (Bypass)", "1: Deep-LQR Không Enc (MCU)", "2: Tiền bù LQR trên PC",
    "3: Deep-LQR V6 + Encoder", "4: Deep-LQR V6 + Enc + Chống rung",
)
VIB_MODE_CHOICES = (
    "0: Tắt (Bypass)", "1: ZV (2 xung)", "2: ZVD (3 xung)",
    "3: EI 5% (PA7 chuẩn)", "4: 2-Mode PA7 (9 xung)", "5: Biquad Notch",
)

VIB_QUICK_PRESETS = (
    ("PA7 Chuẩn (12.25/14.54)", 3, 0x07, 12.252, 0.035, 14.539, 0.035, 4.5),
    ("Khử lắc K1 (12.25 Hz)", 2, 0x07, 12.252, 0.035, 14.539, 0.035, 4.5),
    ("2-Mode K2-K3 (PA7)", 4, 0x07, 12.252, 0.035, 14.539, 0.035, 4.5),
    ("Harmonic K3 (16.60 Hz)", 2, 0x07, 16.600, 0.035, 25.790, 0.040, 5.0),
    ("Tắt chống rung", 0, 0x00, 12.252, 0.035, 14.539, 0.035, 4.5),
)
_VIB_PRESET_TIPS = {
    "PA7 Chuẩn (12.25/14.54)": "EI 5% PA7 chuẩn: fn1=12.252 Hz, fn2=14.539 Hz, Q=4.5, cờ 0x07.", "Khử lắc K1 (12.25 Hz)": "ZVD 3 xung khử lắc đế K1 tại 12.252 Hz, cờ 0x07.",
    "2-Mode K2-K3 (PA7)": "Khử rung cộng hưởng K2-K3 (2-Mode PA7 9 xung: fn1=12.252 Hz, fn2=14.539 Hz, Q=4.5).", "Harmonic K3 (16.60 Hz)": "ZVD khử cộng hưởng cục bộ Harmonic K3 (fn1=16.600 Hz, fn2=25.790 Hz, Q=5.0).",
    "Tắt chống rung": "Bypass chống rung (0x32=0, cờ 0x00) để đối chứng chạy gốc.",
}

def _mk_master_preset(key, fw_mode_tag, label, btn_label, short_label, style, lqr_mode, lqr_flags, gain_scale, shaper_mode, vib_flags, tooltip):
    return {"key": key, "fw_mode_tag": fw_mode_tag, "label": label, "btn_label": btn_label, "short_label": short_label, "style": style, "lqr_mode": lqr_mode, "lqr_flags": lqr_flags, "gain_scale": gain_scale, "axis_kp": (1.00,) * 6, "shaper_mode": shaper_mode, "vib_flags": vib_flags, "fn1_hz": PA7_FN1_HZ, "zeta1": PA7_ZETA1, "fn2_hz": PA7_FN2_HZ, "zeta2": PA7_ZETA2, "notch_q": PA7_NOTCH_Q, "tooltip": tooltip}

_LQR_FLAG_SPECS = (
    ("mlp", 0x01, "MLP 30→96→96→6", "LQR_FLAG_MLP (0x01): Bù phi tuyến động lực học bằng mạng MLP 30→96→96→6."),
    ("torsion", 0x02, "Bù xoắn 5 hộp số", "LQR_FLAG_TORSION (0x02): Bù độ xoắn đàn hồi trên 5 hộp số hành tinh/harmonic."),
    ("backlash", 0x04, "Bù khe hở Backlash", "LQR_FLAG_BACKLASH (0x04): Bù độ rơ khe hở đảo chiều hộp số."),
    ("preview", 0x08, "Dự báo Preview 2 bước", "LQR_FLAG_PREVIEW (0x08): Điều khiển dự báo trước 2 bước quỹ đạo."),
    ("enc_fb", 0x10, "Encoder 4000 CPR", "LQR_FLAG_ENC_FB (0x10): Bật phản hồi vòng kín Encoder quang 4000 CPR."),
    ("notch", 0x20, "Lọc Biquad Notch", "LQR_FLAG_NOTCH (0x20): Bật bộ lọc cắt dải cộng hưởng Biquad Notch."),
    ("zvd", 0x40, "Input Shaper ZVD/EI", "LQR_FLAG_ZVD (0x40): Bật Input Shaper ZVD/EI chống rung trên MCU."),
    ("res_guard", 0x80, "Chống CH ResGuard", "LQR_FLAG_RES_GUARD (0x80): Tự động giảm tốc tránh dải cộng hưởng Campbell."),
)
_LQR_FLAG_BITS = tuple((k, b) for k, b, _, _ in _LQR_FLAG_SPECS)
_VIB_FLAG_BITS = (("notch", VIB_FLAG_NOTCH), ("shaper", VIB_FLAG_SHAPER), ("res_guard", VIB_FLAG_RES_GUARD), ("adaptive", VIB_FLAG_ADAPTIVE), ("compliance", VIB_FLAG_COMPLIANCE), ("lugre", VIB_FLAG_LUGRE_FRIC), ("ekf", VIB_FLAG_EKF_VEL), ("enc_strict", VIB_FLAG_ENC_STRICT))
_V505_CHECK_SPECS = (
    ("compliance", "Bù võng TCP", "VIB_FLAG_COMPLIANCE (0x10, CMD 0x32): Bù võng đàn hồi tĩnh K_j^-1 · τ_g(q), α=0.985, giới hạn ±0.35°/trục, LPF 8 ms."),
    ("lugre", "Bù ma sát LuGre", "VIB_FLAG_LUGRE_FRIC (0x20, CMD 0x32): Bù ma sát Coulomb/Stribeck mềm bằng tanh(ω/v_ε) + LPF 8 ms, kẹp 25% T_R."),
    ("ekf", "Lọc EKF", "VIB_FLAG_EKF_VEL (0x40, CMD 0x32): Bộ lọc Kalman mở rộng 3 trạng thái [q, ω, d] khử nhiễu vận tốc encoder 4000 CPR."),
)
_VIB_ENC_STRICT_SPEC = ("enc_strict", "Khóa Enc nghiêm ngặt", "VIB_FLAG_ENC_STRICT (0x80, CMD 0x32): Bật chốt lỗi Encoder (0x80) nghiêm ngặt khi sai lệch vượt ngưỡng (mặc định Tắt).")

# 5 Preset điều khiển tổng hợp (đồng bộ 1-1 với lqr_enc_vib.h CMD 0x30 + CMD 0x32: v505 Full Hybrid / EI 5% / v504 2-Mode / Safe / Bypass)
MASTER_CONTROL_PRESETS = (
    _mk_master_preset("v505_full_hybrid", "v505 Full Hybrid", "v505 Full Hybrid (PA7+Võng+LuGre+EKF)", "★ v505 Full Hybrid", "v505 Full Hybrid", "Primary.TButton", 4, 0xFF, 1.20, 4, VIB_FLAGS_V505_FULL, "Tối ưu đỉnh v505 Full Hybrid (0x30 Mode 4, g=1.20, 0xFF + 0x32 2-Mode PA7, flags=0x77): bật đủ Bù võng TCP (0x10) + Bù ma sát LuGre (0x20) + Lọc EKF (0x40)."),
    _mk_master_preset("balanced_ei5", "EI 5%", "Tối ưu Cân bằng: LQR-Enc + EI 5% (g=1.0)", "Cân bằng: EI 5% (g=1.0)", "EI 5% (g=1.0)", "UI.Neutral.TButton", 4, 0xFF, 1.00, 3, VIB_FLAGS_V504_DEFAULT, "Tối ưu cân bằng 192 lượt (0x32=VIB_MODE_EI, 0x07): Deep-LQR V6 Mode 4 (g=1.0, 0xFF) + EI 5% PA7 (τ_J3 < 30 N·m)."),
    _mk_master_preset("precision_2mode", "2-Mode PA7", "Siêu Chính Xác #1: LQR-Enc + 2-Mode (g=1.2)", "v504: 2-Mode PA7 (g=1.2)", "v504 2-Mode (g=1.2)", "UI.Neutral.TButton", 4, 0xFF, 1.20, 4, VIB_FLAGS_V504_DEFAULT, "Điểm tối ưu v504 #1 (0x32=VIB_MODE_2MODE, g=1.2, 0x07): RMSE ≈ 0.25 mm, Peak Vib ≈ 0.28 mm, τ_J3 max ≈ 25.9 N·m."),
    _mk_master_preset("safe_low_speed", "Safe", "An toàn Tốc độ thấp (g=0.8 + EI 5%)", "An toàn (g=0.8 + EI 5%)", "Safe (g=0.8)", "UI.Neutral.TButton", 4, 0xFF, 0.80, 3, VIB_FLAGS_V504_DEFAULT, "Chế độ An toàn (Safe, 0x32=VIB_MODE_EI + g=0.80, 0x07): chạy êm, giữ biên độ mô-men thấp nhất."),
    _mk_master_preset("bypass_raw", "Bypass", "Tắt LQR / Chạy gốc (Bypass)", "Tắt LQR (Bypass)", "Bypass", "UI.Warning.TButton", 0, 0x00, 1.00, 0, 0x00, "Bypass (0x30=LQR_MODE_OFF, 0x32=VIB_MODE_OFF): tắt toàn bộ LQR & Input Shaper để đối chứng chạy gốc."),
)

def get_default_letter_dir():
    if env_dir := os.environ.get("ROBOT_LETTER_DIR", "").strip():
        return os.path.normpath(env_dir)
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
    if not (fn := os.path.basename(str(filename or "").strip())):
        return ""
    if fn in _KNOWN_SAMPLE_LABELS:
        return _KNOWN_SAMPLE_LABELS[fn]
    stem = os.path.splitext(fn)[0]
    if m := re.match(r"^(\d+)[_\-\s]+([a-zA-Z]+)[_\-\s]+(.+)$", stem):
        cat = {"chu": "Ngắn", "ky": "Ngắn", "short": "Ngắn", "tu": "TB", "cum": "TB", "med": "TB", "medium": "TB", "cau": "Dài", "doan": "Dài", "bai": "Dài", "long": "Dài"}.get(m.group(2).lower(), "Mẫu")
        return f"[{cat}] {m.group(1)} · {m.group(3).replace('_', ' ').strip().upper()}"
    m2 = re.match(r"^(\d+)[_\-\s]+(.+)$", stem)
    return f"[Mẫu] {m2.group(1)} · {m2.group(2).replace('_', ' ').strip().upper()}" if m2 else f"[Mẫu] {stem.replace('_', ' ').strip()}"

def _read_stm32_header_version_num(stm_dir):
    if not os.path.isfile(hdr_path := os.path.join(stm_dir, "Core", "Inc", "robot_app_version.h")):
        return None
    with suppress(OSError), open(hdr_path, "r", encoding="utf-8", errors="ignore") as fh:
        for line in fh:
            if m := re.match(r"^\s*#define\s+ROBOT_APP_VERSION\s+(\d+)", line):
                return int(m.group(1))
    return None

def get_expected_stm32_version(base_python_dir):
    stm_dir = os.path.normpath(os.path.join(base_python_dir, "..", "stm", "ENCODER"))
    hv, (_, bt) = (_read_stm32_header_version_num(stm_dir) if os.path.isdir(stm_dir) else None), find_latest_stm32_flash_bat(base_python_dir)
    bv = int(bt[1:]) if (bt and bt.startswith("v") and bt[1:].isdigit()) else None
    return max(hv, bv) if (hv is not None and bv is not None) else (hv if hv is not None else bv)

def find_latest_stm32_flash_bat(base_python_dir):
    if not os.path.isdir(stm_dir := os.path.normpath(os.path.join(base_python_dir, "..", "stm", "ENCODER"))):
        return (None, None)
    matched, canonical, fallback, hdr_ver = [], None, [], _read_stm32_header_version_num(stm_dir)
    hdr_tag = f"v{hdr_ver}" if hdr_ver is not None else None
    with suppress(OSError):
        for fn in os.listdir(stm_dir):
            if not (fl := fn.lower()).endswith(".bat"):
                continue
            fp = os.path.join(stm_dir, fn)
            if m := re.match(r"^nap_code_lqr_v(\d+)([_-].*)?\.bat$", fl):
                matched.append((int(m.group(1)), 0 if m.group(2) else 1, f"v{int(m.group(1))}", fp))
            elif fl == "nap_code_lqr.bat":
                canonical = fp
            elif fl.startswith("nap_code") and "lqr" in fl:
                fallback.append(fp)
    if matched:
        best_v, _, best_tag, best_p = max(matched, key=lambda x: (x[0], x[1]))
        return (canonical, hdr_tag) if (canonical and hdr_ver is not None and hdr_ver > best_v) else (best_p, best_tag)
    return (canonical, hdr_tag) if canonical else ((sorted(fallback, reverse=True)[0], hdr_tag) if fallback else (None, None))

def find_and_load_benchmark_json(base_python_dir):
    dirs = (os.path.join(base_python_dir, "tests"), base_python_dir, os.path.join(base_python_dir, "du_lieu_test"))
    ranked = [(int(m.group(1)), -prio, os.path.join(d, fn)) for prio, d in enumerate(dirs) if os.path.isdir(d) for fn in os.listdir(d) if (m := re.match(r"^optimization_(\d+)_phrases_results\.json$", fn.lower()))]
    if ranked:
        import json
        for _n, _pr, fp in sorted(ranked, key=lambda x: (x[0], x[1]), reverse=True):
            with suppress(Exception), open(fp, "r", encoding="utf-8-sig") as f:
                if isinstance(data := json.load(f), dict) and (data.get("summary_4_configs") or data.get("phrases")):
                    return (fp, data)
    return (None, None)

class IndustrialToolTip:
    def __init__(self, widget, text, delay_ms = 280):
        self.widget, self.text, self.delay_ms, self._aid, self._tip = widget, str(text), int(delay_ms), None, None
        with suppress(Exception):
            for ev, cb in (("<Enter>", self._schedule), ("<Leave>", self._hide), ("<ButtonPress>", self._hide), ("<Unmap>", self._hide), ("<Destroy>", self._hide)):
                widget.bind(ev, cb, add="+")
    def _schedule(self, _ev=None):
        self._cancel()
        with suppress(Exception):
            self._aid = self.widget.after(self.delay_ms, self._show)
    def _cancel(self):
        if (aid := self._aid) is not None:
            self._aid = None
            with suppress(Exception):
                self.widget.after_cancel(aid)
    def _show(self):
        self._aid = None
        if self._tip is not None or not self.text:
            return
        with suppress(Exception):
            if not self.widget.winfo_exists() or not self.widget.winfo_ismapped():
                return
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
            with suppress(Exception):
                tip.destroy()

def attach_tooltip(widget, text):
    """Lũy đẳng (B2-PY-10): tái sử dụng _isa_tooltip hiện có, 0 rò rỉ event binding."""
    if isinstance(tip := getattr(widget, "_isa_tooltip", None), IndustrialToolTip):
        tip.text = str(text)
        return tip
    tip = IndustrialToolTip(widget, text)
    with suppress(Exception):
        widget._isa_tooltip = tip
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
            if math.isfinite(v):
                return v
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
    for ev in events:
        widget.bind(ev, lambda _e=None, _f=fn: _f())

def _pack_pills(parent, app, specs, *, compact = False):
    for attr, var, bg_c, fg_c, side, px in specs:
        setattr(app, attr, _pw(_make_pill(parent, var, bg=bg_c, fg=fg_c, compact=compact), side, px))

def _build_action_buttons(parent, app, specs, *, layout = "pack", side = "left", row = 0, start_col = 0, compact = False, sticky = "ew"):
    for idx, (attr, txt, role_or_sty, cmd, tip, px) in enumerate(specs):
        role = role_or_sty if role_or_sty in _ROLE_STYLE_MAP else _LEGACY_STY_ROLE.get(role_or_sty, "neutral")
        btn = make_btn(parent, txt, cmd, role=role, compact=compact, tooltip=tip)
        btn.grid(row=row, column=start_col + idx, sticky=sticky, padx=px) if layout == "grid" else btn.pack(side=side, padx=px)
        setattr(app, attr, btn)

def _tier_colors(val, ok_max, warn_max):
    return (ISA_READY_BG, ISA_READY_GREEN) if val <= ok_max else ((ISA_WARN_BG, ISA_WARN_AMBER) if val <= warn_max else (ISA_ALARM_SOFT, ISA_ALARM_DARK))

def _cfg_cols(parent, weights, *, uniform = None, start = 0):
    for i, w in enumerate(weights, start=start):
        parent.columnconfigure(i, weight=w, **({"uniform": uniform} if (uniform and w) else {}))

def _grid_lbl_entry(parent, row, col, text, var, width, *, lbl_bg=ISA_BG_CARD, lbl_fg=ISA_TEXT_SECONDARY, font_lbl=FONT_UI_BOLD, justify="right", font_ent=FONT_UI, ent_padx=(0, 8), lbl_padx=(0, 3), bind_fn=None):
    _gw(tk.Label(parent, text=text, font=font_lbl, bg=lbl_bg, fg=lbl_fg), row, col, "w", lbl_padx)
    ent = _gw(ttk.Entry(parent, textvariable=var, width=width, justify=justify, font=font_ent), row, col + 1, "w", ent_padx)
    if bind_fn is not None:
        _bind_events(ent, ("<Return>", "<FocusOut>"), bind_fn)
    return ent

def _make_card(parent, title, *, pad=(8, 6), compact = False):
    """Tạo Card chuẩn ISA-101: nền trắng #ffffff, viền 1px #e2e8f0, thanh tiêu đề #f1f5f9."""
    outer = tk.Frame(parent, bg=ISA_BG_CARD, highlightbackground=ISA_BORDER_CARD, highlightthickness=1, bd=0)
    hdr = _pw(tk.Frame(outer, bg=ISA_BG_SURFACE, bd=0), "top", fill="x")
    _pw(tk.Label(hdr, text=title, font=FONT_UI_BOLD, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, anchor="w", padx=5 if compact else 8, pady=1 if compact else 4), "left", fill="x", expand=True)
    _pw(tk.Frame(outer, bg=ISA_BORDER_CARD, height=1), "top", fill="x")
    body = _pw(tk.Frame(outer, bg=ISA_BG_CARD, padx=min(pad[0], 5) if compact else pad[0], pady=min(pad[1], 2) if compact else pad[1]), "top", fill="both", expand=True)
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

def _make_card_at(parent, title, r, c, st = "ew", px=0, py=0, *, pad=(8, 6), compact = False, cols=(1,), uniform = None, rows=(), **gkw):
    outer, body = _make_card(parent, title, pad=pad, compact=compact)
    _gw(outer, r, c, st, px, py, **gkw)
    if cols:
        _cfg_cols(body, cols, uniform=uniform)
    for ri, wt in rows:
        body.rowconfigure(ri, weight=wt)
    return outer, body

def _make_box(parent, r, c, st = "ew", px=0, py=0, *, bg=ISA_BG_SURFACE, pad=(4, 2), compact = False, bdr=True, cols=(), uniform = None, **gkw):
    kw = {"highlightbackground": ISA_BORDER_CARD, "highlightthickness": 1} if bdr else {}
    frm = _gw(tk.Frame(parent, bg=bg, padx=pad[0] if compact else pad[1], pady=pad[2] if (len(pad) > 2 and compact) else (pad[3] if len(pad) > 3 else 0), **kw), r, c, st, px, py, **gkw)
    if cols:
        _cfg_cols(frm, cols, uniform=uniform)
    return frm

def _set_aliases(app, obj, *names):
    for n in names:
        setattr(app, n, obj)

def _cfg_colors(app, specs):
    for attr, bg_c, fg_c in specs:
        if (w := getattr(app, attr, None)) is not None:
            w.configure(bg=bg_c, fg=fg_c)

def _make_master_preset_seg(parent, app, *, use_btn_label, uniform, compact):
    opts = tuple((p["key"], p.get("btn_label", p["short_label"]) if use_btn_label else p["short_label"], p["tooltip"]) for p in MASTER_CONTROL_PRESETS)
    return make_seg_group(parent, opts, _ensure_str_var(app, "_master_preset_key_var", "v505_full_hybrid"), command=lambda k: app.apply_master_control_preset(k), compact=compact, uniform=uniform, padx=2, bg=ISA_BG_SURFACE, warn_values=frozenset(("bypass_raw",)))

def _make_toggle_grid(parent, specs, var_map, cmd, *, start_row = 0, cols = 4):
    return {
        item[0]: _gw(make_toggle_btn(parent, item[1], var_map[item[0]], command=cmd, compact=True, tooltip=item[2] if len(item) > 2 else None), start_row + idx // cols, idx % cols, "ew", 2, 1)
        for idx, item in enumerate(specs) if item[0] in var_map
    }

def _make_pill(parent, textvariable, *, bg=ISA_BG_SURFACE, fg=ISA_TEXT_SECONDARY, width = 0, compact = False):
    return tk.Label(parent, textvariable=textvariable, font=FONT_UI_BOLD, bg=bg, fg=fg, relief="flat", bd=0,
                    highlightthickness=1, highlightbackground=ISA_BORDER_CARD, padx=4 if compact else 7, pady=0 if compact else 2, **({"width": width} if width > 0 else {}))

def _build_diag_grid(parent, corner_text, col_fmt, min_c0, uniform_tag, row_specs, vars_map, cell_font, *, hdr_pad=(5, 3), lbl_pad=(5, 4), cell_pad=(4, 4), cell_padx = 1, cell_pady = 2, center_keys = ()):
    tbl = _gw(tk.Frame(parent, bg=ISA_BG_CARD), 1, 0, "nsew")
    tbl.columnconfigure(0, weight=0, minsize=min_c0)
    _cfg_cols(tbl, (1,) * 6, uniform=uniform_tag, start=1)
    _gw(tk.Label(tbl, text=corner_text, font=FONT_UI_BOLD, bg=ISA_BG_SURFACE, fg=ISA_TEXT_SECONDARY, anchor="w", padx=hdr_pad[0], pady=hdr_pad[1]), 0, 0, "ew", 1, 1)
    for j in range(6):
        _gw(tk.Label(tbl, text=col_fmt.format(j + 1), font=FONT_UI_BOLD, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, anchor="center", padx=4, pady=hdr_pad[1]), 0, j + 1, "ew", 1, 1)
    cells = {k: [] for k, _ in row_specs}
    for r_i, (rk, rtitle) in enumerate(row_specs, start=1):
        tbl.rowconfigure(r_i, weight=1)
        _gw(tk.Label(tbl, text=rtitle, font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_SECONDARY, anchor="w", padx=lbl_pad[0], pady=lbl_pad[1]), r_i, 0, "nsew", 1, cell_pady)
        anch = "center" if rk in center_keys else "e"
        for j in range(6):
            cells[rk].append(_gw(tk.Label(tbl, textvariable=vars_map[rk][j], font=cell_font, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, anchor=anch, padx=cell_pad[0], pady=cell_pad[1], highlightthickness=1, highlightbackground=ISA_BORDER_CARD), r_i, j + 1, "nsew", cell_padx, cell_pady))
    return cells

_ROLE_STYLE_MAP = {"neutral": "Neutral", "primary": "Primary", "toggle_on": "ToggleOn", "toggle_off": "ToggleOff", "warning": "Warning", "danger": "Danger", "seg_active": "SegActive", "seg_idle": "SegIdle", "slate": "Slate", "success": "Success"}
_LEGACY_STY_ROLE = {"Primary.TButton": "primary", "Teal.TButton": "neutral", "Gon.TButton": "neutral", "Compact.TButton": "neutral", "SoftStop.TButton": "slate", "TButton": "neutral"}
_HW_HOVER_MAP = {"#dc2626": "#b91c1c", "#15803d": "#166534", "#b45309": "#92400e", "#4b5563": "#374151", "#334155": "#1e293b", "#1d4ed8": "#1e40af"}

def configure_hmi_v2_styles(style_or_root, compact = False, *, compact_dpi = None):
    """Cấu hình HMI v2.0 (ttk clam, 1 phông Segoe UI 9pt, K3 Soft-Tint ToggleOn, K4 WCAG Disabled, 0 Check/Radio)."""
    cd = bool(compact_dpi) if compact_dpi is not None else bool(compact)
    style, root = (style_or_root, getattr(style_or_root, "master", None)) if isinstance(style_or_root, ttk.Style) else (ttk.Style(style_or_root.winfo_toplevel() if hasattr(style_or_root, "winfo_toplevel") else style_or_root), style_or_root.winfo_toplevel() if hasattr(style_or_root, "winfo_toplevel") else style_or_root)
    with suppress(Exception):
        if "clam" in style.theme_names():
            style.theme_use("clam")
    ui_ls = 16
    if root is not None:
        with suppress(Exception):
            root.configure(bg=ISA_BG_WINDOW)
            from tkinter import font as _tkfont
            for fn_nm in ("TkDefaultFont", "TkTextFont", "TkFixedFont", "TkMenuFont", "TkHeadingFont", "TkCaptionFont", "TkSmallCaptionFont", "TkIconFont", "TkTooltipFont"):
                with suppress(Exception):
                    _tkfont.nametofont(fn_nm, root=root).configure(family=UI_FONT_FAMILY, size=UI_FONT_SIZE)
            ui_ls = max(14, int(_tkfont.Font(root=root, font=FONT_UI).metrics("linespace")))
            for opt, val in (("*TCombobox*Listbox*Background", ISA_BG_CARD), ("*TCombobox*Listbox*Foreground", ISA_TEXT_PRIMARY), ("*TCombobox*Listbox*selectBackground", ISA_ACCENT), ("*TCombobox*Listbox*selectForeground", "#ffffff"), ("*TCombobox*Listbox*Font", FONT_UI)):
                root.option_add(opt, val)
    style.configure(".", font=FONT_UI, background=ISA_BG_WINDOW, foreground=ISA_TEXT_PRIMARY, focusthickness=0)
    for st_n, bg_c in (("TFrame", ISA_BG_WINDOW), ("App.TFrame", ISA_BG_WINDOW), ("Card.TFrame", ISA_BG_CARD), ("Surface.TFrame", ISA_BG_SURFACE)):
        style.configure(st_n, background=bg_c)
    for lf_n in ("TLabelframe", "Card.TLabelframe"):
        style.configure(lf_n, background=ISA_BG_CARD, bordercolor=ISA_BORDER_CARD, lightcolor=ISA_BG_CARD, darkcolor=ISA_BG_CARD, borderwidth=1, relief="solid")
        style.configure(f"{lf_n}.Label", background=ISA_BG_CARD, foreground=ISA_TEXT_PRIMARY, font=FONT_UI_BOLD)
    for st_n, bg_c, fg_c, fnt in (("TLabel", ISA_BG_WINDOW, ISA_TEXT_PRIMARY, FONT_UI), ("Card.TLabel", ISA_BG_CARD, ISA_TEXT_PRIMARY, FONT_UI), ("CardMuted.TLabel", ISA_BG_CARD, ISA_TEXT_MUTED, FONT_UI), ("Hdr.TLabel", ISA_BG_CARD, ISA_TEXT_SECONDARY, FONT_UI_BOLD)):
        style.configure(st_n, background=bg_c, foreground=fg_c, font=fnt)
    hi_dpi = False
    if root is not None:
        with suppress(Exception):
            hi_dpi = (float(root.winfo_fpixels("1i")) / 96.0) >= 1.35
    pad_n, pad_c, d_sol, d_lit = ((5, 0) if hi_dpi else ((6, 1) if cd else (8, 2))), ((3, 0) if hi_dpi else ((4, 1) if cd else (5, 2))), ("#cbd5e1", "#334155", "#94a3b8"), ("#f8fafc", "#64748b", "#e2e8f0")
    btn_specs = {
        "Neutral": (FONT_UI, "#f1f5f9", "#0f172a", "#cbd5e1", "#e2e8f0", "#cbd5e1", *d_lit),
        "Primary": (FONT_UI_BOLD, "#1d4ed8", "#ffffff", "#1e3a8a", "#1e40af", "#1e3a8a", *d_sol),
        "ToggleOn": (FONT_UI_BOLD, "#dbeafe", "#1e3a8a", "#1d4ed8", "#bfdbfe", "#93c5fd", "#e2e8f0", "#475569", "#cbd5e1"),
        "ToggleOff": (FONT_UI, "#f8fafc", "#475569", "#cbd5e1", "#e2e8f0", "#cbd5e1", *d_lit),
        "Warning": (FONT_UI_BOLD, "#b45309", "#ffffff", "#92400e", "#92400e", "#78350f", *d_sol),
        "Danger": (FONT_UI_BOLD, "#dc2626", "#ffffff", "#b91c1c", "#b91c1c", "#991b1b", *d_sol),
        "SegActive": (FONT_UI_BOLD, "#1d4ed8", "#ffffff", "#1e3a8a", "#1e40af", "#1e3a8a", *d_sol),
        "SegIdle": (FONT_UI, "#f1f5f9", "#334155", "#cbd5e1", "#e2e8f0", "#cbd5e1", *d_lit),
        "Slate": (FONT_UI_BOLD, "#334155", "#ffffff", "#1e293b", "#1e293b", "#0f172a", *d_sol),
        "Success": (FONT_UI_BOLD, "#15803d", "#ffffff", "#166534", "#166534", "#14532d", *d_sol),
        "SectionHdr": (FONT_UI_BOLD, ISA_BG_CARD, ISA_TEXT_PRIMARY, ISA_BG_CARD, ISA_BG_BTN_HOVER, ISA_BORDER_CARD, ISA_BG_CARD, ISA_TEXT_MUTED, ISA_BG_CARD),
    }
    def _reg_btn(st_name, spec, pad_v):
        fnt, bg_c, fg_c, bdr_c, hov_c, prs_c, dis_bg, dis_fg, dis_bdr = spec
        style.configure(st_name, font=fnt, background=bg_c, foreground=fg_c, bordercolor=bdr_c, lightcolor=bg_c, darkcolor=bg_c, borderwidth=1, relief="solid", padding=pad_v, focusthickness=0, width=0)
        style.map(st_name, background=[("disabled", dis_bg), ("pressed", prs_c), ("active", hov_c)], foreground=[("disabled", dis_fg), ("active", fg_c)], bordercolor=[("disabled", dis_bdr), ("focus", ISA_ACCENT), ("active", bdr_c)])
    for b_nm, b_sp in btn_specs.items():
        _reg_btn(f"UI.{b_nm}.TButton", b_sp, pad_n)
        _reg_btn(f"UI.{b_nm}Compact.TButton", b_sp, pad_c)
    for leg_nm, ref_nm, is_c in (("TButton", "Neutral", False), ("Gon.TButton", "Neutral", False), ("Teal.TButton", "Neutral", False), ("Compact.TButton", "Neutral", True), ("Primary.TButton", "Primary", False), ("SoftStop.TButton", "Slate", False)):
        _reg_btn(leg_nm, btn_specs[ref_nm], pad_c if is_c else pad_n)
    inp_kw = {"font": FONT_UI, "fieldbackground": ISA_BG_CARD, "foreground": ISA_TEXT_PRIMARY, "bordercolor": ISA_BORDER_INPUT, "lightcolor": ISA_BG_CARD, "darkcolor": ISA_BG_CARD, "padding": (2, 0) if hi_dpi else ((3, 1) if cd else (4, 2))}
    style.configure("TEntry", **inp_kw)
    style.map("TEntry", bordercolor=[("focus", ISA_ACCENT)])
    style.configure("TCombobox", background=ISA_BG_SURFACE, arrowcolor=ISA_TEXT_PRIMARY, arrowsize=11 if cd else 13, **inp_kw)
    style.map("TCombobox", fieldbackground=[("readonly", ISA_BG_CARD)], bordercolor=[("focus", ISA_ACCENT)])
    for nb_p in ("TNotebook", "HMI.TNotebook"):
        style.configure(nb_p, background=ISA_BG_WINDOW, borderwidth=0, tabmargins=(2, 1 if cd else 2, 2, 0))
        style.configure(f"{nb_p}.Tab", font=FONT_UI_BOLD, background=ISA_BG_SURFACE, foreground=ISA_TEXT_SECONDARY, bordercolor=ISA_BORDER_CARD, lightcolor=ISA_BG_SURFACE, darkcolor=ISA_BG_SURFACE, padding=(5, 0) if hi_dpi else ((7, 1) if cd else (12, 4)), focusthickness=0)
        style.map(f"{nb_p}.Tab", background=[("selected", ISA_BG_CARD), ("active", ISA_BG_WINDOW)], foreground=[("selected", ISA_ACCENT), ("active", ISA_TEXT_PRIMARY)], lightcolor=[("selected", ISA_ACCENT)], expand=[("selected", (0, 1, 0, 0))])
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
    """Factory nút nhấn ttk chuẩn HMI v2.0."""
    tip = kw.pop("tooltip", None)
    kw.setdefault("style", f"UI.{_ROLE_STYLE_MAP.get(str(role or 'neutral').lower(), 'Neutral')}{'Compact' if compact else ''}.TButton")
    kw.setdefault("cursor", "hand2")
    kw.update({k: v for k, v in (("command", command), ("width", int(width) if width is not None else None), ("text", text if "textvariable" not in kw else None)) if v is not None})
    btn = ttk.Button(parent, **kw)
    return attach_tooltip(btn, tip) and btn if tip else btn

def make_hw_btn(parent, text, command=None, *, bg = "#4b5563", fg = "#ffffff", bold = True, width = None, padx = 6, pady = 0, **kw):
    """Factory nút phần cứng tk.Button (bảo toàn .cget('bg') cho 16 nút phần cứng & btn_estop_hdr)."""
    tip, dis, bbg, abg = kw.pop("tooltip", None), bool(kw.pop("disabled", False)), kw.pop("border_bg", None), kw.pop("active_bg", None)
    kw.pop("compact_dpi", None)
    kw.setdefault("activebackground", abg or _HW_HOVER_MAP.get(str(bg).lower(), "#1e293b"))
    for k, v in (("font", FONT_UI_BOLD if bold else FONT_UI), ("activeforeground", fg), ("disabledforeground", "#cbd5e1"), ("relief", "flat"), ("bd", 0), ("cursor", "hand2"), ("highlightthickness", 1 if bbg is not None else 0), *( (("highlightbackground", bbg),) if bbg is not None else () )):
        kw.setdefault(k, v)
    kw.update({k: v for k, v in (("width", int(width) if width is not None else None), ("state", "disabled" if dis else None), ("command", command)) if v is not None})
    btn = tk.Button(parent, text=text, bg=bg, fg=fg, padx=padx, pady=pady, **kw)
    return attach_tooltip(btn, tip) and btn if tip else btn

def _bind_var_trace(widget, var, render_fn):
    box = [var.trace_add("write", render_fn)]
    render_fn()
    def _cleanup(ev=None):
        if (ev is None or ev.widget is widget) and box[0] is not None:
            tid, box[0] = box[0], None
            with suppress(Exception):
                var.trace_remove("write", tid)
    widget.bind("<Destroy>", _cleanup, add="+")

def make_toggle_btn(parent, text, var, command=None, *, compact = False, width = None, prefix_on = "● ", prefix_off = "○ ", **kw):
    tooltip, show_dot = kw.pop("tooltip", None), bool(kw.pop("show_dot", True))
    text_on, text_off, role_on, suf = kw.pop("text_on", None), kw.pop("text_off", None), kw.pop("role_on", None), ("Compact" if compact else "")
    st_off = kw.pop("style_off", f"UI.ToggleOff{suf}.TButton")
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
        if callable(command):
            command()
    def _set_base(t):
        base[0] = btn._ui_base_text = str(t)
        _render()
    kw.setdefault("style", st_off)
    kw.setdefault("cursor", "hand2")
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
                for val, b in btns.items():
                    b.configure(style=(st_warn if val in warn_vals else st_act) if (val == cur or str(val) == cur_s) else st_idle)
    def _select(val):
        var.set(val)
        if callable(command):
            command(val)
    for idx, item in enumerate(options):
        val, lbl, tip = item[0], item[1], (item[2] if len(item) > 2 else None)
        b = make_btn(bar, lbl, lambda v=val: _select(v), role="seg_idle", compact=compact, tooltip=tip)
        if uniform or weights:
            w_i = int(weights[idx]) if (weights and idx < len(weights)) else 1
            bar.columnconfigure(idx, weight=w_i, **({"uniform": uniform} if (uniform and w_i) else {}))
            b.grid(row=0, column=idx, sticky="ew", padx=(0 if idx == 0 else padx, 0))
        else:
            b.pack(side="left", padx=(0 if idx == 0 else padx, 0))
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
    _pw(tk.Label(left, text="ROBOT 6-DOF H723" if cd else "ROBOT 6-DOF STM32H723", font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY))
    _pw(tk.Label(left, text=" · LQR V6" if cd else " · Deep-LQR V6 Enc & PA7", font=FONT_UI, bg=ISA_BG_CARD, fg=ISA_TEXT_MUTED), "left", (1, 4) if cd else (2, 8))
    pills, p_px = _pw(tk.Frame(bar, bg=ISA_BG_CARD), "left", fill="y"), (1 if cd else 2)
    pill_specs = [("lbl_hdr_lqr_pill", app.hdr_lqr_pill_var, ISA_ACCENT_SOFT, ISA_ACCENT_DARK, "left", p_px), ("lbl_hdr_wcet_pill", app.hdr_wcet_pill_var, ISA_BG_SURFACE, ISA_READY_GREEN, "left", p_px), ("lbl_hdr_vib_pill", app.hdr_vib_pill_var, ISA_BG_SURFACE, ISA_TEXT_SECONDARY, "left", p_px)]
    if hasattr(app, "hdr_fw_pill_var"):
        pill_specs.append(("lbl_hdr_fw_pill", app.hdr_fw_pill_var, ISA_BG_SURFACE, ISA_TEXT_MUTED, "left", p_px))
    _pack_pills(pills, app, pill_specs, compact=cd)
    right = _pw(tk.Frame(bar, bg=ISA_BG_CARD), "right")
    _, _bat_ver = find_latest_stm32_flash_bat(getattr(app, "_base_python_dir", None) or os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    flash_lbl = f"NẠP {_bat_ver}" if _bat_ver else "NẠP FW"
    if (fv := getattr(app, "flash_btn_label_var", None)) is not None:
        fv.set(flash_lbl)
    btn_flash_kw = {"textvariable": fv} if fv is not None else {"text": flash_lbl}
    app.btn_flash_stm32_hdr = app.btn_flash_v503_hdr = _pw(make_btn(right, command=getattr(app, "flash_stm32_latest", None) or app.flash_stm32_v503, role="neutral", tooltip="Yêu cầu dừng robot, tắt ON, khóa PHANH PB14 và xác nhận trước khi tự ngắt COM & chạy nap_code_lqr_v*.bat mới nhất trong ..\\stm\\ENCODER\\.", **btn_flash_kw), "left", (0, 4) if cd else (0, 8), fill="y")
    app.sep_hdr_flash_stop = _pw(ttk.Separator(right, orient="vertical"), "left", (0, 4) if cd else (0, 8), 1 if cd else 2, fill="y")
    app.btn_soft_stop_hdr = _pw(make_btn(right, "DỪNG LỆNH", app.pause_or_cancel_motion, role="slate", tooltip="Tạm dừng / hủy dòng lệnh mềm, vẫn giữ phanh & ON/ENA."), "left", (0, 3) if cd else (0, 6), fill="y")
    from tkinter import font as _tkfont
    f_hdr_b = _tkfont.Font(root=parent.winfo_toplevel(), font=FONT_UI_BOLD)
    bezel_h = max(25, int(f_hdr_b.metrics("linespace")) + (4 if float(getattr(app, "_dpi_scale", 1.0)) >= 1.35 else 6))
    stop_bezel = _pw(tk.Frame(right, bg=ISA_WARN_SOFT, height=bezel_h, width=f_hdr_b.measure("STOP KHẨN") + (18 if cd else 24)), "left", fill="y")
    stop_bezel.pack_propagate(False)
    app.btn_estop_hdr = make_hw_btn(stop_bezel, "STOP KHẨN", app.emergency_stop, bg=ISA_ALARM_RED, active_bg=ISA_ALARM_DARK, padx=0, pady=0, tooltip="Dừng khẩn cấp (ESC): cắt phát xung ngay lập tức & khóa phanh PB14.")
    app.btn_estop_hdr.pack(fill="both", expand=True, padx=1, pady=1)
    return bar

def build_quick_compose_row(app, body, *, row = 2):
    """Cụm Ghép chữ nhanh tiếng Việt (tool_ghep_ki_tu\\new) + Chọn nhanh câu mẫu (du_lieu_test)."""
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    py_q = (0, 0 if hi_dpi else (1 if cd else 2))
    wrap = _gw(tk.Frame(body, bg=ISA_BG_SURFACE, highlightbackground=ISA_BORDER_CARD, highlightthickness=1, padx=3 if cd else 5, pady=0 if hi_dpi else (1 if cd else 3)), row, 0, "ew", 0, (0, 0) if hi_dpi else ((2, 0) if cd else (4, 0)), columnspan=5)
    wrap.columnconfigure(1, weight=1)
    _gw(tk.Label(wrap, text="Ghép chữ:", font=FONT_UI, bg=ISA_BG_SURFACE, fg=ISA_TEXT_SECONDARY), 0, 0, "w", (0, 3 if cd else 4), py_q)
    app.ent_quick_text = _gw(ttk.Entry(wrap, textvariable=app.quick_compose_text_var, width=10 if hi_dpi else (12 if cd else 18)), 0, 1, "ew", (0, 3 if cd else 4), py_q)
    app.ent_quick_text.bind("<Return>", lambda _e=None: app.compose_quick_vietnamese_text())
    app.btn_quick_compose = _gw(make_btn(wrap, "GHÉP", app.compose_quick_vietnamese_text, role="primary", compact=True, tooltip="Ghép chuỗi ký tự tiếng Việt trực tiếp từ thư mục ký tự mẫu (tool_ghep_ki_tu\\new) thành quỹ đạo D2 và tự kiểm tra IK."), 0, 2, "ew", 0, py_q, columnspan=2)
    sample_labels = app._list_du_lieu_test_display_items()
    cnt_txt, cv = f"Mẫu ({len(sample_labels)}):", getattr(app, "test_samples_count_label_var", None)
    if cv is not None:
        cv.set(cnt_txt)
    app.lbl_test_samples_cnt = _gw(tk.Label(wrap, font=FONT_UI, bg=ISA_BG_SURFACE, fg=ISA_ACCENT, **({"textvariable": cv} if cv is not None else {"text": cnt_txt})), 1, 0, "w", (0, 3 if cd else 4))
    if sample_labels and not app.test_sample_file_var.get():
        app.test_sample_file_var.set(sample_labels[0])
    app.cmb_test_samples = _gw(ttk.Combobox(wrap, textvariable=app.test_sample_file_var, values=sample_labels, width=10 if hi_dpi else (14 if cd else 20), state="readonly"), 1, 1, "ew", (0, 3 if cd else 4))
    app.cmb_test_samples.bind("<<ComboboxSelected>>", lambda _e=None: app.load_selected_test_sample())
    for attr, txt, col_i, st_k, px, cmd, tip in (
        ("btn_load_sample", "NẠP", 2, "ew", (0, 2), app.load_selected_test_sample, "Nạp nhanh câu/từ thư pháp mẫu đang chọn từ du_lieu_test\\ và kiểm tra IK."),
        ("btn_refresh_samples", "LÀM MỚI", 3, "ew", 0, lambda: app.refresh_test_samples_list(silent=False), "Quét động lại toàn bộ tệp *.xlsx trong du_lieu_test\\."),
    ):
        setattr(app, attr, _gw(make_btn(wrap, txt, cmd, role="neutral", compact=True, tooltip=tip), 1, col_i, st_k, px))
    return wrap

def build_tab_lqr_encoder(app, parent):
    """Tab 2: Trung tâm Bộ điều khiển Deep-LQR V6 + LQI & Giám sát Encoder 0x30/0x31/0xB1."""
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    tab, py_b = _build_tab_shell(parent, cd), (0, 1 if hi_dpi else (2 if cd else 5))
    _, b1 = _make_card_at(tab, "CẤU HÌNH BỘ ĐIỀU KHIỂN DEEP-LQR V6 + LQI ENCODER & v505 HYBRID", 0, 0, "ew", 0, py_b, pad=(10, 5), compact=cd)
    p_card = _make_box(b1, 0, 0, "ew", 0, py_b, pad=(4, 6, 1 if hi_dpi else 2, 4), compact=cd, cols=(1,))
    p_hdr = _gw(tk.Frame(p_card, bg=ISA_BG_SURFACE), 0, 0, "ew", 0, (0, 0 if hi_dpi else (1 if cd else 3)))
    _pw(tk.Label(p_hdr, text="Preset 1-Click tối ưu (v505 Full Hybrid & 192 lượt · tự đồng bộ Slider + Shaper + STM32):", font=FONT_UI, bg=ISA_BG_SURFACE, fg=ISA_TEXT_SECONDARY))
    if hasattr(app, "active_control_preset_var"):
        app.lbl_active_preset_lqr = _pw(_make_pill(p_hdr, app.active_control_preset_var, bg=ISA_READY_BG, fg=ISA_READY_GREEN, compact=cd), "right")
    seg_mp = _gw(_make_master_preset_seg(p_card, app, use_btn_label=True, uniform="lqr_preset", compact=cd), 1, 0, "ew")
    app._seg_master_lqr, app.master_preset_buttons = seg_mp, seg_mp.buttons
    r0 = _make_box(b1, 1, 0, "ew", 0, py_b, bg=ISA_BG_CARD, pad=(0, 0), bdr=False, cols=(0, 1))
    _gw(tk.Label(r0, text="Chế độ LQR:", font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY), 0, 0, "w", (0, 3 if cd else 6))
    app.cmb_lqr_mode = _gw(ttk.Combobox(r0, textvariable=app.lqr_mode_label_var, values=LQR_MODE_CHOICES, width=13 if hi_dpi else (18 if cd else 28), state="readonly"), 0, 1, "ew", (0, 3 if hi_dpi else (4 if cd else 8)))
    app.cmb_lqr_mode.bind("<<ComboboxSelected>>", lambda _e=None: app.on_lqr_ui_changed())
    _gw(tk.Label(r0, text="Gain:", font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY), 0, 2, "w", (0, 2 if cd else 4))
    if hasattr(app, "lqr_gain_slider_var"):
        app.sld_lqr_gain = _gw(ttk.Scale(r0, from_=0.05, to=2.00, orient="horizontal", variable=app.lqr_gain_slider_var, length=42 if hi_dpi else (56 if cd else 88), style="ISA.Horizontal.TScale", command=app.on_lqr_gain_slider_changed), 0, 3, "w", (0, 2 if cd else 4))
    app.ent_lqr_gain = _gw(ttk.Entry(r0, textvariable=app.lqr_gain_scale_var, width=4 if hi_dpi else (5 if cd else 6), justify="right", font=FONT_UI), 0, 4, "w", (0, 3 if hi_dpi else (4 if cd else 8)))
    _bind_events(app.ent_lqr_gain, ("<Return>", "<FocusOut>"), app.sync_lqr_gain_from_entry)
    attach_tooltip(app.ent_lqr_gain, "Hệ số khuếch đại tổng [0.05 .. 4.0], mặc định 1.00 (đồng bộ với thanh trượt).")
    px_g = (0, 2 if cd else 4)
    _build_action_buttons(r0, app, (
        ("btn_lqr_send", "Gửi STM32", "primary", app.send_lqr_config, "Gửi cấu hình Deep-LQR V6 + LQI Encoder xuống STM32 (giao thức CMD 0x30).", px_g),
        ("btn_lqr_read", "Đọc chẩn đoán", "neutral", app.request_lqr_diag, "Đọc gói chẩn đoán LQR & Encoder thời gian thực từ STM32 (CMD 0x31 → RESP 0xB1, 128B).", px_g),
        ("btn_lqr_reset", "Mặc định V6", "neutral", app.reset_lqr_defaults, None, px_g),
        ("btn_lqr_compare", "So sánh PD/LQR/Deep", "neutral", app.open_lqr_comparison_window, None, px_g),
        ("btn_lqr_live_plot", "Đồ thị LQR Live", "neutral", app.open_lqr_live_window, None, 0),
    ), layout="grid", start_col=5, compact=cd)
    r1 = _make_box(b1, 2, 0, "ew", 0, (0, 1 if hi_dpi else (2 if cd else 4)), pad=(4, 6, 1 if hi_dpi else 2, 4), compact=cd, cols=(1, 1, 1, 1), uniform="lqr_tog")
    app.lqr_flag_checkbuttons = _make_toggle_grid(r1, tuple((k, lbl, tip) for k, _, lbl, tip in _LQR_FLAG_SPECS), app.lqr_flag_vars, app.on_lqr_ui_changed)
    app.lqr_v505_checkbuttons = _make_toggle_grid(r1, _V505_CHECK_SPECS, app.vib_flag_vars, app.on_vib_ui_changed, start_row=2)
    app.chk_lqr_autopoll = _gw(make_toggle_btn(r1, "Tự đọc CĐ (4 Hz)", app.lqr_autopoll_var, compact=True, tooltip="Tự động thăm dò gói chẩn đoán LQR (CMD 0x31) và Chống rung (CMD 0x33) ở tần số 4 Hz."), 2, 3, "ew", 2, 1)
    r2 = _gw(tk.Frame(b1, bg=ISA_BG_CARD), 3, 0, "ew")
    r2.columnconfigure(0, weight=0, minsize=95 if cd else 120)
    _cfg_cols(r2, (1,) * 6, uniform="kp_col", start=1)
    _gw(tk.Label(r2, text="Tỷ lệ Kp từng trục:", font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_SECONDARY), 0, 0, "w", (0, 4 if cd else 6))
    app.lqr_kp_entries, san_fn = [], getattr(app, "sanitize_lqr_entries", None)
    for idx in range(6):
        cell = _make_box(r2, 0, idx + 1, "ew", 1 if cd else 3, bg=ISA_BG_CARD, pad=(0, 0), bdr=False, cols=(0, 1))
        ent = _grid_lbl_entry(cell, 0, 0, f"K{idx + 1}", app.lqr_kp_vars[idx], 4 if cd else 6, lbl_fg=ISA_ACCENT, ent_padx=0, bind_fn=san_fn)
        ent.grid_configure(sticky="ew")
        app.lqr_kp_entries.append(ent)
    if hasattr(app, "vib_flags_hex_var"):
        app.lbl_v505_flags_pill = _gw(_make_pill(r2, app.vib_flags_hex_var, bg=ISA_BG_SURFACE, fg=ISA_READY_GREEN, compact=cd), 0, 7, "e", (4 if cd else 8, 3))
    app.btn_v505_send_0x32 = _gw(make_btn(r2, "Gửi chống rung", app.send_vib_config, role="neutral", compact=True, tooltip="Gửi ngay gói CMD 0x32 (Shaper + 3 cờ v505 0x10/0x20/0x40) xuống STM32."), 0, 8, "e", (2, 0))
    _, b2 = _make_card_at(tab, "GIÁM SÁT THỜI GIAN THỰC LQR & SAI SỐ ENCODER", 1, 0, "nsew", pad=(8, 4), compact=cd, rows=((1, 1),))
    kpi_row = _gw(tk.Frame(b2, bg=ISA_BG_CARD), 0, 0, "ew", 0, (0, 1 if hi_dpi else (3 if cd else 4)))
    px_k = (0, 3 if cd else 6)
    _pack_pills(kpi_row, app, (
        ("lbl_lqr_mcu_mode", app.lqr_diag_mode_var, ISA_ACCENT_SOFT, ISA_ACCENT_DARK, "left", px_k),
        ("lbl_lqr_wcet", app.lqr_diag_wcet_var, ISA_READY_BG, ISA_READY_GREEN, "left", px_k),
        ("lbl_lqr_ticks", app.lqr_diag_ticks_var, ISA_BG_SURFACE, ISA_TEXT_SECONDARY, "left", px_k),
        ("lbl_lqr_weights", app.lqr_weights_status_var, ISA_READY_BG, ISA_READY_GREEN, "left", px_k),
        ("lbl_lqr_enc_rms", app.lqr_enc_rms_var, ISA_BG_SURFACE, ISA_TEXT_PRIMARY, "right", 0),
    ))
    pad_t = (2, 0) if hi_dpi else ((3, 1) if cd else (6, 2))
    app.lqr_diag_cells = _build_diag_grid(
        b2, "Thông số / Khớp", "Khớp K{}", 130 if cd else 155, "lqr_tbl",
        (("tau", "Mô-men τ LQR (N·m)"), ("d_hat", "Nhiễu DOB d̂ (N·m)"), ("enc_err", "Sai số Encoder (°)"), ("w_trim", "Bù tốc w_trim (°/s)"), ("vib_rms", "Rung RMS (°)")),
        app.lqr_diag_vars, FONT_UI_BOLD, hdr_pad=pad_t, lbl_pad=pad_t, cell_pad=pad_t, cell_padx=1 if cd else 2, cell_pady=0 if hi_dpi else 2,
    )
    return tab

def build_tab_vibration_fft(app, parent):
    """Tab 3: Chống rung PA7, Input Shaper (0x32/0x33/0xB3), Phổ FFT & Dải cộng hưởng Campbell."""
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    tab = _build_tab_shell(parent, cd, cols=(1, 1))
    _, b1 = _make_card_at(tab, "CHỐNG RUNG PA7 · INPUT SHAPER & BIQUAD NOTCH", 0, 0, "ew", 0, (0, 2 if cd else 6), pad=(10, 6), compact=cd, columnspan=2)
    mp_row = _make_box(b1, 0, 0, "ew", 0, (0, 2 if cd else 4), pad=(4, 6, 1, 3), compact=cd, cols=(0, 1))
    _gw(tk.Label(mp_row, text="Preset Tổng hợp:", font=FONT_UI_BOLD, bg=ISA_BG_SURFACE, fg=ISA_ACCENT), 0, 0, "w", (0, 4 if cd else 6))
    seg_vm = _gw(_make_master_preset_seg(mp_row, app, use_btn_label=False, uniform=None, compact=True), 0, 1, "ew")
    app._seg_master_vib, app.vib_master_preset_buttons = seg_vm, seg_vm.buttons
    if hasattr(app, "vib_flags_hex_var"):
        _gw(_make_pill(mp_row, app.vib_flags_hex_var, bg=ISA_BG_CARD, fg=ISA_READY_GREEN, compact=cd), 0, 2, "e", (4, 0))
    p_row = _make_box(b1, 1, 0, "ew", 0, (0, 2 if cd else 4), bg=ISA_BG_CARD, pad=(0, 0), bdr=False, cols=(0, 1))
    _gw(tk.Label(p_row, text="Preset Shaper:", font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_SECONDARY), 0, 0, "w", (0, 4 if cd else 6))
    vp_map = {it[0]: it for it in VIB_QUICK_PRESETS}
    seg_vp = _gw(make_seg_group(p_row, tuple((it[0], it[0], _VIB_PRESET_TIPS.get(it[0])) for it in VIB_QUICK_PRESETS), _ensure_str_var(app, "_vib_preset_key_var", ""), command=lambda nm: app.apply_vibration_preset(*vp_map[nm]) if nm in vp_map else None, compact=True, uniform=None, padx=2, bg=ISA_BG_CARD, warn_values=frozenset(("Tắt chống rung",))), 0, 1, "ew")
    app._seg_vib_preset, app.vib_preset_buttons = seg_vp, seg_vp.buttons
    r1 = _make_box(b1, 2, 0, "ew", 0, (0, 2 if cd else 4), pad=(4, 6, 2, 3), compact=cd, cols=(1, 1, 1, 1), uniform="vib_tog")
    app.vib_flag_checkbuttons = _make_toggle_grid(r1, (("notch", "Biquad Notch K1-K3"), ("shaper", "Input Shaper"), ("res_guard", "Chống cộng hưởng"), ("adaptive", "Thích nghi tư thế (Dự phòng)")) + _V505_CHECK_SPECS + (_VIB_ENC_STRICT_SPEC,), app.vib_flag_vars, app.on_vib_ui_changed)
    r2 = _make_box(b1, 3, 0, "ew", bg=ISA_BG_CARD, pad=(0, 0), bdr=False, cols=(0, 1))
    _gw(tk.Label(r2, text="Bộ lọc Shaper:", font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_TEXT_PRIMARY), 0, 0, "w", (0, 3 if hi_dpi else (4 if cd else 6)))
    app.cmb_vib_mode = _gw(ttk.Combobox(r2, textvariable=app.vib_mode_label_var, values=VIB_MODE_CHOICES, width=14 if hi_dpi else (17 if cd else 22), state="readonly"), 0, 1, "ew", (0, 4 if hi_dpi else (6 if cd else 10)))
    app.cmb_vib_mode.bind("<<ComboboxSelected>>", lambda _e=None: app.on_vib_ui_changed())
    san_v, pw_v = getattr(app, "sanitize_vib_entries", None), ((6, 5, 6, 5, 5) if cd else (8, 7, 8, 7, 6))
    app.vib_param_entries = [
        _grid_lbl_entry(r2, 0, 2 + i * 2, plbl, pvar, pw_v[i], ent_padx=(0, 2 if hi_dpi else (4 if cd else 8)), bind_fn=san_v)
        for i, (plbl, pvar) in enumerate((("fn1 (Hz):", app.vib_fn1_var), ("ζ1:", app.vib_zeta1_var), ("fn2 (Hz):", app.vib_fn2_var), ("ζ2:", app.vib_zeta2_var), ("Notch Q:", app.vib_notch_q_var)))
    ]
    act_box = _make_box(b1, 4, 0, "ew", 0, (2 if cd else 4, 0), bg=ISA_BG_CARD, pad=(0, 0), bdr=False, cols=(1, 1, 1, 1), uniform="vib_act")
    _build_action_buttons(act_box, app, (
        ("btn_vib_send", "Gửi STM32", "primary", app.send_vib_config, "Gửi cấu hình Chống rung PA7 + mở rộng v505 xuống STM32 (CMD 0x32).", (0, 2)),
        ("btn_vib_read", "Đọc chẩn đoán", "neutral", app.request_vib_diag, "Đọc chẩn đoán Rung & Đỉnh FFT từ STM32 (CMD 0x33 → RESP 0xB3).", 2),
        ("btn_vib_est", "Ước lượng tư thế", "neutral", app.estimate_pose_vibration_freqs, None, 2),
        ("btn_vib_fft", "Mở Phổ FFT & V(f)", "neutral", app.open_vibration_fft_window, None, (2, 0)),
    ), layout="grid", start_col=0, compact=cd)
    _, b2 = _make_card_at(tab, "GIÁM SÁT RUNG & PHỔ FFT THỜI GIAN THỰC", 1, 0, "nsew", (0, 2 if cd else 4), pad=(8, 6), compact=cd, rows=((1, 1),))
    vkpi = _gw(tk.Frame(b2, bg=ISA_BG_CARD), 0, 0, "ew", 0, (0, 3 if cd else 6))
    _pack_pills(vkpi, app, (
        ("lbl_vib_mcu_mode", app.vib_diag_mode_var, ISA_ACCENT_SOFT, ISA_ACCENT_DARK, "left", (0, 3 if cd else 4)),
        ("lbl_vib_resguard", app.vib_resguard_scale_var, ISA_READY_BG, ISA_READY_GREEN, "left", (0, 3 if cd else 4)),
        ("lbl_vib_dom", app.vib_dom_peak_var, ISA_BG_SURFACE, ISA_TEXT_PRIMARY, "right", 0),
    ))
    app.vib_diag_cells = _build_diag_grid(b2, "Khớp", "K{}", 92 if cd else 108, "vt_col", (("rms", "Rung RMS (°)"), ("peak_hz", "Đỉnh FFT (Hz)"), ("state", "Trạng thái")), app.vib_diag_vars, FONT_UI_BOLD, hdr_pad=(3, 1) if cd else (5, 3), lbl_pad=(3, 1) if cd else (5, 4), cell_pad=(2, 1) if cd else (4, 4), center_keys=("state",))
    _, b3 = _make_card_at(tab, "CẢNH BÁO CỘNG HƯỞNG CAMPBELL (K1/K2/K3)", 1, 1, "nsew", (2 if cd else 4, 0), pad=(8, 6), compact=cd, rows=((1, 1),))
    cr_top = _gw(tk.Frame(b3, bg=ISA_BG_CARD), 0, 0, "ew", 0, (0, 2 if cd else 5), columnspan=2)
    app.lbl_res_badge = _pw(_make_pill(cr_top, app.res_warning_badge_var, bg=ISA_READY_BG, fg=ISA_READY_GREEN, compact=cd))
    _build_action_buttons(cr_top, app, (
        ("btn_res_apply_feed", "Áp dụng Feed an toàn", "neutral", app.apply_safe_resonance_feed, None, (2 if cd else 4, 0)),
        ("btn_res_analyze", "Phân tích quỹ đạo", "neutral", app.run_trajectory_resonance_analysis, None, 0),
    ), side="right", compact=True)
    app.txt_res_report, app.scr_res_report = _build_scrolled_view(b3, tk.Text, width=34 if hi_dpi else (40 if cd else 52), height=4 if cd else 6, wrap="word", font=FONT_UI, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, relief="solid", bd=1, highlightthickness=0, padx=4 if cd else 6, pady=2 if cd else 4)
    app.txt_res_report.insert("1.0", (
        "Dải vận tốc cộng hưởng cần tránh (PA7 · 4000 PPR · thong_so_nhung_stm32.json):\n"
        "• K1 (lắc đế): tránh [2.02..3.51] °/s (đỉnh 2.81°/s) & [52.07..70.45] °/s | Khuyên dùng: 6.0..42.0 °/s\n"
        "• K2 (rung cộng hưởng): tránh [1.06..3.39] °/s (1.41/2.83°/s), [15.89..21.50] & [31.78..42.99] °/s | Khuyên: 4.5..15.0 °/s\n"
        "• K3 (rung cộng hưởng): tránh [1.01..3.23] °/s (1.34/2.69°/s), [11.12..15.05] (13.1°/s) & [19.73..30.10] (26.1°/s) | Khuyên: 4.0..11.0 °/s\n"
        "→ Bấm [TÍNH] quỹ đạo hoặc [Phân tích quỹ đạo] để kiểm tra tự động."
    ))
    app.txt_res_report.configure(state="disabled")
    return tab

def build_tab_charts_analysis(app, parent):
    """Tab 4: Trung tâm Biểu đồ MATLAB Light 2D/3D + Chỉ tiêu + Bảng & Biểu đồ Benchmark 20/16/12 câu."""
    cd = bool(getattr(app, "_compact_dpi", False))
    tab = _build_tab_shell(parent, cd, pad=(6, 4), expand_row=2)
    _, b1 = _make_card_at(tab, "BIỂU ĐỒ 2D / 3D CHUẨN MATLAB LIGHT & DATA CURSOR", 0, 0, "ew", 0, (0, 2 if cd else 4), pad=(8, 4), compact=cd, cols=(1, 1, 1, 1), uniform="ch_btn")
    app.analysis_launcher_buttons = {
        title_b: _gw(make_btn(b1, title_b, cmd_b, role=role_b, compact=cd), idx_b // 4, idx_b % 4, "ew", 2 if cd else 3, 1 if cd else 2)
        for idx_b, (title_b, role_b, cmd_b) in enumerate((
            ("Biểu đồ Tổng hợp (12 chế độ)", "primary", app.open_charts_window), ("Mô phỏng 3D (3 mô hình)", "primary", app.open_3d_robot_window),
            ("Đồ thị Khớp riêng (K1..K6)", "neutral", app._open_views_joint_window), ("Đồ thị TCP (XYZ / RPY)", "neutral", app._open_views_cartesian_window),
            ("So sánh PD / LQR / Deep-LQR", "neutral", app.open_lqr_comparison_window), ("Giám sát LQR Live (τ / d̂ / Trim)", "neutral", app.open_lqr_live_window),
            ("Phổ FFT Dao động & Shaper V(f)", "neutral", app.open_vibration_fft_window), ("Mô phỏng Quỹ đạo 3D (Offline)", "neutral", app.simulate_trajectory),
        ))
    }
    _, b2 = _make_card_at(tab, "TỔNG HỢP CHỈ TIÊU QUỸ ĐẠO · LQR ENCODER · CHỐNG RUNG PA7", 1, 0, "ew", 0, (0, 2 if cd else 4), pad=(8, 4), compact=cd, cols=(1, 1, 1), uniform="sum_col3")
    app.analysis_kpi_labels = {}
    for idx_k, (lbl_txt, key_s) in enumerate((
        ("Quỹ đạo hiện hành", "traj_summary"), ("Thời gian các pha (d1 / d2 / d3)", "phase_summary"),
        ("Cảnh báo cộng hưởng Campbell", "res_summary"), ("Chế độ LQR & WCET STM32", "lqr_summary"),
        ("Đối chiếu RMSE (PD → LQR → Deep)", "cmp_summary"), ("Chống rung PA7 & Đỉnh FFT", "vib_summary"),
    )):
        box = _make_box(b2, idx_k // 3, idx_k % 3, "nsew", 2 if cd else 3, 1 if cd else 2, pad=(4, 6, 1, 3), compact=cd)
        _pw(tk.Label(box, text=lbl_txt, font=FONT_UI, bg=ISA_BG_SURFACE, fg=ISA_TEXT_MUTED, anchor="w"), "top", fill="x")
        app.analysis_kpi_labels[key_s] = _pw(tk.Label(box, textvariable=app.analysis_kpi_vars[key_s], font=FONT_UI_BOLD, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, anchor="w", justify="left", wraplength=380), "top", 0, (1, 0), fill="x")
    _, b3 = _make_card_at(tab, "BENCHMARK SO SÁNH (20/16/12 CÂU) & CHẠY THỬ ẢO TOÀN CHUỖI (DRY-RUN v505 · ISO 9283)", 2, 0, "nsew", pad=(8, 5), compact=cd, cols=(64, 36), uniform="bm_split", rows=((1, 1),))
    bm_tb = _gw(tk.Frame(b3, bg=ISA_BG_CARD), 0, 0, "ew", 0, (0, 2 if cd else 4), columnspan=2)
    app.lbl_bench_status = _pw(_make_pill(bm_tb, app.bench_status_var, bg=ISA_ACCENT_SOFT, fg=ISA_ACCENT_DARK, compact=cd), "left", (0, 4 if cd else 6))
    seg_bm = _pw(make_seg_group(
        bm_tb, (("summary", "Tổng hợp 5 cấu hình"), ("phrases", "Chi tiết từng câu")),
        app.bench_view_mode_var, command=lambda _v: app._render_benchmark_table(), compact=True, uniform=None, padx=2, bg=ISA_BG_CARD,
    ), "left", (0, 4 if cd else 6))
    app._seg_bench_mode, app.rb_bench_summary, app.rb_bench_phrases = seg_bm, seg_bm.buttons["summary"], seg_bm.buttons["phrases"]
    _build_action_buttons(bm_tb, app, (
        ("btn_dry_run", "Chạy Thử Ảo (Dry-Run v505)", "primary", app.open_dry_run_window, "Chạy mô phỏng vòng kín 1 kHz so sánh 5 cấu hình (PD / LQR / Deep V6 / v504 PA7 / v505 Full Hybrid) + ISO 9283 (AT, CO, δ_Z) & xuất PNG/CSV.", (2 if cd else 4, 0)),
        ("btn_bench_mpl", "Biểu đồ Benchmark", "neutral", app.open_benchmark_chart_window, "Mở cửa sổ biểu đồ 2×2 MATLAB Light so sánh PD / LQR / Deep-LQR-Enc / Deep+PA7 trên toàn bộ bộ câu.", (2 if cd else 4, 0)),
        ("btn_bench_refresh", "Làm mới JSON", "neutral", lambda: app.refresh_benchmark_panel(silent=False), "Tự động quét lại file optimization_*_phrases_results.json mới nhất (20/16/12 câu).", 0),
    ), side="right", compact=True)
    tbl_wrap = _make_box(b3, 1, 0, "nsew", (0, 3 if cd else 5), bg=ISA_BG_CARD, pad=(0, 0), cols=(1,))
    tbl_wrap.configure(width=420 if cd else 520, height=120 if cd else 165)
    tbl_wrap.grid_propagate(False)
    tbl_wrap.rowconfigure(0, weight=1)
    app.tree_benchmark, _, app.scr_bm_x = _build_scrolled_view(tbl_wrap, ttk.Treeview, r=0, c=0, xscroll=True, columns=("c1", "c2", "c3", "c4", "c5", "c6", "c7"), show="headings", height=4 if cd else 6, style="Benchmark.Treeview")
    _setup_bench_cols(app.tree_benchmark, (("c1", "Cấu hình (ISO · 20 câu)", 124 if cd else 148, "w"), ("c2", "RMSE TB", 58 if cd else 66, "e"), ("c3", "AT ISO", 56 if cd else 64, "e"), ("c4", "CO ISO", 56 if cd else 64, "e"), ("c5", "δ_Z RMS", 58 if cd else 66, "e"), ("c6", "J3 % T_R", 60 if cd else 68, "e"), ("c7", "Giảm PD", 66 if cd else 74, "e")))
    for t_name, t_bg, t_fg in (("cfg_pd", ISA_ALARM_SOFT, ISA_ALARM_DARK), ("cfg_lqr", ISA_WARN_BG, ISA_WARN_AMBER), ("cfg_deep", ISA_ACCENT_SOFT, ISA_ACCENT), ("cfg_pa7", ISA_READY_BG, ISA_READY_GREEN), ("cfg_opt", ISA_READY_SOFT, ISA_READY_GREEN), ("odd", ISA_BG_SURFACE, None), ("even", ISA_BG_CARD, None)):
        app.tree_benchmark.tag_configure(t_name, background=t_bg, **({"foreground": t_fg} if t_fg else {}))
    chart_wrap = _make_box(b3, 1, 1, "nsew", bg=ISA_BG_SURFACE, pad=(0, 0), cols=(1,))
    chart_wrap.rowconfigure(0, weight=1)
    app.canvas_benchmark = _gw(tk.Canvas(chart_wrap, bg=ISA_BG_CARD, highlightthickness=0, width=1, height=115 if cd else 165), 0, 0, "nsew")
    app._bench_cfg_after_id, app._bench_cfg_last_size, app._bench_cfg_last_draw_ts = None, (0, 0), 0.0
    _cancel_bm = lambda _e=None: app._cancel_after("_bench_cfg_after_id", getattr(app, "canvas_benchmark", None))
    def _draw_now(w, h, now):
        app._bench_cfg_last_size, app._bench_cfg_last_draw_ts = (w, h), now
        app._draw_benchmark_canvas()
    def _redraw_bm():
        app._bench_cfg_after_id = None
        if (cvs := getattr(app, "canvas_benchmark", None)) is not None:
            with suppress(Exception):
                if cvs.winfo_exists(): _draw_now(int(cvs.winfo_width()), int(cvs.winfo_height()), time.monotonic())
    def _on_bm_cfg(e=None):
        if (cvs := getattr(app, "canvas_benchmark", None)) is None: return
        with suppress(Exception):
            w, h, (lw, lh) = int(getattr(e, "width", 0) or cvs.winfo_width()), int(getattr(e, "height", 0) or cvs.winfo_height()), getattr(app, "_bench_cfg_last_size", (0, 0))
            if lw > 1 and lh > 1 and abs(w - lw) < 4 and abs(h - lh) < 4: return
            _cancel_bm()
            if (now := time.monotonic()) - float(getattr(app, "_bench_cfg_last_draw_ts", 0.0) or 0.0) >= 0.060: _draw_now(w, h, now)
            else: app._bench_cfg_after_id = cvs.after(60, _redraw_bm)
    app.canvas_benchmark.bind("<Configure>", _on_bm_cfg)
    app.canvas_benchmark.bind("<Destroy>", _cancel_bm)
    return tab

# ======================================================================
# Lazy-Loaded Runtime Controllers (giữ cold import realtime_gon < 150 ms)
# ======================================================================
def _log_ret(app, msg, tag, ret = False):
    app._log(msg, tag)
    return ret

def _set_preset_badge(app, text, bg, fg):
    if (sv := getattr(app, "active_control_preset_var", None)) is not None: sv.set(text)
    if (lbl_p := getattr(app, "lbl_active_preset_lqr", None)) is not None: lbl_p.configure(bg=bg, fg=fg)

def _apply_lqr_vib_ui_values(app, lqr_mode, gain_scale, lqr_flags, axis_kp, shaper_mode, vib_flags, fn1, z1, fn2, z2, nq):
    lqr_m, sh_m, g_val = max(0, min(len(LQR_MODE_CHOICES) - 1, int(lqr_mode))), max(0, min(len(VIB_MODE_CHOICES) - 1, int(shaper_mode))), float(gain_scale)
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
    app.on_lqr_ui_changed()
    app.on_vib_ui_changed()
    return lqr_m, sh_m, g_val

def app_apply_master_control_preset(app, preset_key):
    if (spec := next((p for p in MASTER_CONTROL_PRESETS if p["key"] == preset_key), None)) is None:
        raise KeyError(f"Không tìm thấy preset điều khiển '{preset_key}'")
    cur_es = VIB_FLAG_ENC_STRICT if ((ev := getattr(app, "vib_flag_vars", {}).get("enc_strict")) is not None and bool(ev.get())) else 0
    lqr_fl, v_fl = int(spec["lqr_flags"]), int(spec["vib_flags"]) | cur_es
    lqr_m, sh_m, g_val = _apply_lqr_vib_ui_values(app, spec["lqr_mode"], spec["gain_scale"], lqr_fl, spec.get("axis_kp", (1.00,) * 6), spec["shaper_mode"], v_fl, spec["fn1_hz"], spec["zeta1"], spec["fn2_hz"], spec["zeta2"], spec["notch_q"])
    if (mp_v := getattr(app, "_master_preset_key_var", None)) is not None:
        mp_v.set(spec["key"])
    is_bp = spec["key"] == "bypass_raw"
    _set_preset_badge(app, f"Preset: {spec['short_label']}", ISA_WARN_BG if is_bp else ISA_READY_BG, ISA_WARN_AMBER if is_bp else ISA_READY_GREEN)
    app._log(f"Đã áp dụng Preset [{spec['label']}]: LQR M{lqr_m} (g={g_val:.2f}, 0x{lqr_fl:02X}) + Shaper 0x32={sh_m} ({spec.get('fw_mode_tag', '')}, 0x{v_fl:02X})", "LQR")
    sent_30 = bool(app.send_lqr_config()) if app._is_link_open() else False
    sent_32 = bool(app.send_vib_config()) if (sent_30 and app._is_link_open()) else False
    return {"preset_key": preset_key, "fw_mode_tag": spec.get("fw_mode_tag", ""), "sent_0x30": sent_30, "sent_0x32": sent_32, "lqr_cfg": app.get_lqr_config_params(), "vib_cfg": app.get_vib_config_params()}

def app_sync_active_preset_badge(app):
    if not any(hasattr(app, a) for a in ("active_control_preset_var", "_master_preset_key_var", "_vib_preset_key_var")):
        return
    with suppress(Exception):
        lc, vc = app.get_lqr_config_params(), app.get_vib_config_params()
        vf_cmp = int(vc["flags"]) & ~VIB_FLAG_ENC_STRICT
        matched = next((s for s in MASTER_CONTROL_PRESETS if int(lc["mode"]) == int(s["lqr_mode"]) and int(lc["flags"]) == int(s["lqr_flags"]) and abs(float(lc["gain_scale"]) - float(s["gain_scale"])) < 0.015 and int(vc["shaper_mode"]) == int(s["shaper_mode"]) and vf_cmp == (int(s["vib_flags"]) & ~VIB_FLAG_ENC_STRICT) and all(abs(int(lc["axis_kp_milli"][i]) - int(round(float(s["axis_kp"][i]) * 1000.0))) <= 5 for i in range(6))), None)
        if hasattr(app, "_master_preset_key_var") and app._master_preset_key_var.get() != (want_mp := matched["key"] if matched is not None else ""):
            app._master_preset_key_var.set(want_mp)
        if hasattr(app, "_vib_preset_key_var"):
            want_vp = next((nm for nm, pm, pfl, pf1, pz1, pf2, pz2, pq in VIB_QUICK_PRESETS if int(vc["shaper_mode"]) == int(pm) and vf_cmp == (int(pfl) & ~VIB_FLAG_ENC_STRICT) and abs(float(vc["fn1_hz"]) - float(pf1)) < 0.02 and abs(float(vc["zeta1"]) - float(pz1)) < 0.002 and abs(float(vc["fn2_hz"]) - float(pf2)) < 0.02 and abs(float(vc["zeta2"]) - float(pz2)) < 0.002 and abs(float(vc["notch_q"]) - float(pq)) < 0.1), "")
            if app._vib_preset_key_var.get() != want_vp:
                app._vib_preset_key_var.set(want_vp)
        is_bp = matched is not None and matched["key"] == "bypass_raw"
        _set_preset_badge(app, f"Preset: {matched['short_label']}" if matched is not None else "Preset: Tùy chỉnh", (ISA_WARN_BG if is_bp else ISA_READY_BG) if matched is not None else ISA_ACCENT_SOFT, (ISA_WARN_AMBER if is_bp else ISA_READY_GREEN) if matched is not None else ISA_ACCENT_DARK)

def app_reset_diag_ui_offline(app):
    """Đưa toàn bộ hiển thị chẩn đoán LQR/Vib/WCET/Header về trạng thái ngắt kết nối trung tính chuẩn ISA-101."""
    with suppress(Exception):
        for attr, val in (
            ("hdr_wcet_pill_var", "WCET: — µs"), ("hdr_fw_pill_var", "FW: —"),
            ("lqr_diag_mode_var", "MCU Mode: Chưa kết nối"), ("lqr_diag_wcet_var", "WCET: — / 1000 µs"),
            ("lqr_diag_ticks_var", "Ticks 1 kHz: 0"), ("lqr_enc_rms_var", "RMSE Enc: —°"),
            ("vib_diag_mode_var", "Shaper MCU: —"), ("vib_resguard_scale_var", "ResGuard: 100%"), ("vib_dom_peak_var", "Đỉnh FFT: — Hz"),
        ):
            if (sv := getattr(app, attr, None)) is not None:
                sv.set(val)
        _cfg_colors(app, (("lbl_hdr_wcet_pill", ISA_BG_SURFACE, ISA_TEXT_MUTED), ("lbl_hdr_fw_pill", ISA_BG_SURFACE, ISA_TEXT_MUTED), ("lbl_lqr_wcet", ISA_OFF_GRAY, "#ffffff"), ("lbl_vib_resguard", ISA_OFF_GRAY, "#ffffff")))
        for vmap_name, cmap_name in (("lqr_diag_vars", "lqr_diag_cells"), ("vib_diag_vars", "vib_diag_cells")):
            for vars_list in getattr(app, vmap_name, {}).values():
                for v in vars_list:
                    v.set("—")
            for cells in getattr(app, cmap_name, {}).values():
                for cell in cells:
                    cell.configure(bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY)

def app_flash_stm32_latest(app, base_python_dir, bat_path = None, *, show_dialog = True):
    if app._is_motion_busy() or bool(getattr(app, "brake_released", False)) or bool(getattr(app, "on", False)):
        return _log_ret(app, "CHẶN NẠP FIRMWARE: Hãy dừng robot, tắt ON và khóa PHANH PB14 trước khi nạp Firmware.", "STM32")
    if (prev_proc := getattr(app, "_flash_proc", None)) is not None and callable(getattr(prev_proc, "poll", None)):
        with suppress(Exception):
            if prev_proc.poll() is None:
                return _log_ret(app, "Trình nạp Firmware STM32 đang chạy — vui lòng chờ cửa sổ nạp hoàn tất.", "STM32")
    if bat_path:
        target_bat = os.path.normpath(bat_path)
        m = re.search(r"v(\d+)", os.path.basename(target_bat).lower())
        ver_tag = f"v{m.group(1)}" if m else (f"v{hv}" if (hv := _read_stm32_header_version_num(os.path.dirname(target_bat))) is not None else None)
    else:
        target_bat, ver_tag = find_latest_stm32_flash_bat(base_python_dir)
        if hasattr(app, "flash_btn_label_var"):
            app.flash_btn_label_var.set(f"NẠP {ver_tag}" if ver_tag else "NẠP FW")
    if not target_bat or not os.path.isfile(target_bat):
        expected_dir = os.path.normpath(os.path.join(base_python_dir, "..", "stm", "ENCODER"))
        if show_dialog:
            with suppress(Exception):
                __import__("tkinter.messagebox", fromlist=["showwarning"]).showwarning("Chưa có tệp nạp Firmware", f"Chưa tìm thấy tệp nạp nap_code_lqr_v*.bat hoặc nap_code_lqr.bat trong:\n{expected_dir}", parent=app.root)
        return _log_ret(app, f"KHÔNG TÌM THẤY nap_code_lqr_v*.bat / nap_code_lqr.bat tại {expected_dir}", "STM32")
    if show_dialog:
        confirmed = False
        with suppress(Exception):
            confirmed = bool(__import__("tkinter.messagebox", fromlist=["askyesno"]).askyesno("Xác nhận nạp Firmware STM32", f"Bạn có chắc muốn ngắt cổng COM hiện tại và nạp Firmware STM32 ({ver_tag or os.path.basename(target_bat)})?\n\nTệp nạp: {target_bat}\nĐảm bảo robot đã dừng hẳn, tắt ON và đã khóa PHANH PB14.", parent=app.root))
        if not confirmed:
            return _log_ret(app, "Đã hủy thao tác nạp Firmware STM32 theo xác nhận người vận hành.", "STM32")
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
        with suppress(TypeError, ValueError):
            return float(vals[j]) if j < len(vals) else float("nan")
        return float("nan")
    return tuple(_one(j) for j in range(6))

def _safe_int_nonneg(raw, default = 0):
    with suppress(TypeError, ValueError):
        if math.isfinite(fv := float(raw)) and fv >= 0.0:
            return int(round(fv))
    return default

def app_apply_lqr_diag_dict(app, d, stamp):
    app._last_lqr_diag = dict(d)
    mode, flags = _safe_int_nonneg(d.get("mode", d.get("lqr_mode", 0)), 0), _safe_int_nonneg(d.get("flags", d.get("comp_flags", 0)), 0)
    wcet, ticks = _safe_int_nonneg(d.get("wcet_us", -1), -1), _safe_int_nonneg(d.get("tick_count", 0), 0)
    tau, dhat, e_enc, wtrim, vrms = (_safe_wire_vec6(d.get(k, (0.0,) * 6)) for k in ("tau_nm", "d_hat_nm", "enc_err_deg", "w_trim_deg_s", "vib_rms_deg"))
    app.lqr_diag_mode_var.set(f"MCU Mode: {mode} ({bin(flags & 0xFF).count('1')}/8 cờ)")
    app.lqr_diag_wcet_var.set(f"WCET: {wcet} / 1000 µs ({wcet * 0.1:.1f}%)" if wcet >= 0 else "WCET: — / 1000 µs")
    app.hdr_wcet_pill_var.set(f"WCET: {wcet} µs" if wcet >= 0 else "WCET: — µs")
    wcet_bg, wcet_fg = _tier_colors(wcet, 450, 750) if wcet >= 0 else (ISA_BG_SURFACE, ISA_TEXT_MUTED)
    app.lqr_diag_ticks_var.set(f"Ticks 1 kHz: {ticks}")
    fin_enc = [v for v in e_enc if math.isfinite(v)]
    app.lqr_enc_rms_var.set(f"RMSE Enc: {math.sqrt(sum(v * v for v in fin_enc) / len(fin_enc)):.3f}°" if fin_enc else "RMSE Enc: —°")
    _cfg_colors(app, (("lbl_lqr_wcet", wcet_bg, wcet_fg), ("lbl_hdr_wcet_pill", wcet_bg, wcet_fg)))
    cells_e = getattr(app, "lqr_diag_cells", {}).get("enc_err")
    for j in range(6):
        for rk, vec, fmt in (("tau", tau, "+.2f"), ("d_hat", dhat, "+.2f"), ("enc_err", e_enc, "+.3f"), ("w_trim", wtrim, "+.2f"), ("vib_rms", vrms, ".3f")):
            app.lqr_diag_vars[rk][j].set(format(vec[j], fmt) if math.isfinite(vec[j]) else "—")
        if cells_e and j < len(cells_e):
            ebg, efg = _tier_colors(abs(e_enc[j]), 0.35, 1.0) if math.isfinite(e_enc[j]) else (ISA_BG_SURFACE, ISA_TEXT_MUTED)
            cells_e[j].configure(bg=ebg, fg=efg)
    with suppress(Exception):
        if (ring := app._ensure_lqr_vib_ring()) is not None and not bool(getattr(app, "paused", False)) and (t0_h := getattr(app, "_host_t0_s", None)) is not None and wcet >= 0 and all(math.isfinite(x) for vec in (tau, dhat, e_enc, wtrim, vrms) for x in vec):
            t_rel = max(0.0, float(stamp) - float(t0_h) - float(getattr(app, "_mcu_paused_total_ms", 0) or 0) * 1e-3)
            if math.isfinite(t_rel):
                ring.push_lqr_diag(t_rel, tau, dhat, e_enc, wtrim, vrms, float(wcet))
    app._refresh_analysis_summary_kpis()

def app_apply_vib_diag_dict(app, d, _stamp):
    app._last_vib_diag = dict(d)
    sm, fl = _safe_int_nonneg(d.get("shaper_mode", d.get("mode", 0)), 0), _safe_int_nonneg(d.get("flags", 0), 0)
    rg_raw = d.get("res_guard_scale_permille", d.get("reserved", 1000))
    rg = _safe_int_nonneg(rg_raw if rg_raw not in (None, 0) else 1000, 1000) or 1000
    vrms, pfreq = _safe_wire_vec6(d.get("vib_rms_deg", (0.0,) * 6)), _safe_wire_vec6(d.get("peak_freq_hz", (0.0,) * 6))
    app.vib_diag_mode_var.set(f"Shaper MCU: M{sm} ({bin(fl & 0xFF).count('1')}/8 cờ)")
    app.vib_resguard_scale_var.set(f"ResGuard: {rg / 10.0:.1f}%")
    if hasattr(app, "lbl_vib_resguard"):
        app.lbl_vib_resguard.configure(bg=ISA_WARN_BG if rg < 995 else ISA_READY_BG, fg=ISA_WARN_AMBER if rg < 995 else ISA_READY_GREEN)
    valid_idxs = [i for i in range(6) if math.isfinite(vrms[i])]
    dom_i = max(valid_idxs, key=lambda i: vrms[i]) if valid_idxs else -1
    app.vib_dom_peak_var.set(f"Đỉnh chính: K{dom_i + 1} · {f'{pfreq[dom_i]:.2f} Hz' if math.isfinite(pfreq[dom_i]) else '— Hz'}" if dom_i >= 0 else "Đỉnh chính: — Hz")
    cells_s = getattr(app, "vib_diag_cells", {}).get("state")
    for j in range(6):
        app.vib_diag_vars["rms"][j].set(f"{vrms[j]:.3f}" if math.isfinite(vrms[j]) else "—")
        app.vib_diag_vars["peak_hz"][j].set(f"{pfreq[j]:.2f}" if math.isfinite(pfreq[j]) else "—")
        st_t, (sbg, sfg) = ("—", (ISA_BG_SURFACE, ISA_TEXT_MUTED)) if not math.isfinite(vrms[j]) else ("ÊM" if vrms[j] <= 0.15 else ("RUNG NHẸ" if vrms[j] <= 0.45 else "RUNG CAO"), _tier_colors(vrms[j], 0.15, 0.45))
        app.vib_diag_vars["state"][j].set(st_t)
        if cells_s and j < len(cells_s):
            cells_s[j].configure(bg=sbg, fg=sfg)
    app._refresh_analysis_summary_kpis()

def app_apply_resonance_report(app, report):
    app._last_resonance_check = dict(report)
    sev, safe_scale, has_warn = str(report.get("severity", "OK")).upper(), float(report.get("safe_feed_scale", 1.0)), bool(report.get("has_warning", False))
    badge_txt = f"Campbell: {sev} · Feed đề xuất {safe_scale * 100.0:.0f}%" if has_warn else "Campbell: AN TOÀN (100% Feed)"
    app.res_warning_badge_var.set(badge_txt)
    if hasattr(app, "lbl_res_badge"):
        bg_c, fg_c = (ISA_READY_BG, ISA_READY_GREEN) if not has_warn else ((ISA_ALARM_SOFT, ISA_ALARM_DARK) if sev in ("HIGH", "CRITICAL") else (ISA_WARN_BG, ISA_WARN_AMBER))
        app.lbl_res_badge.configure(bg=bg_c, fg=fg_c)
    if (txt := getattr(app, "txt_res_report", None)) is not None:
        lines, axes_info = [str(report.get("summary_vi", badge_txt))], report.get("axes")
        ax_items = ([(str(d.get("axis_name") or f"K{i + 1}"), d) for i, d in enumerate(axes_info[:3]) if isinstance(d, dict)] if isinstance(axes_info, (list, tuple))
                    else ([(k, axes_info[k]) for k in ("J1", "J2", "J3", "K1", "K2", "K3") if isinstance(axes_info.get(k), dict)] if isinstance(axes_info, dict) else []))
        for ax_nm, ax_d in ax_items:
            if seen_d := list(dict.fromkeys(desc for x in (ax_d.get("bands_hit") or ax_d.get("hits") or ()) if (desc := (str(x.get("detail_vi") or x.get("label_vi") or x.get("band_name") or "") if isinstance(x, dict) else str(x)).strip()))):
                lines.append(f"• {ax_nm}: " + " | ".join(seen_d[:2]))
        lines.append("Khuyên dùng PA7: K1 [6..42] °/s | K2 [4.5..15] °/s | K3 [4..11] °/s · 4000 PPR + EI 5% + Notch.")
        with suppress(Exception):
            txt.configure(state="normal")
            txt.delete("1.0", "end")
            txt.insert("1.0", "\n".join(lines))
            txt.configure(state="disabled")

def compute_resonance_report_from_pts(pts, vp, ppr_val):
    """Tính báo cáo cộng hưởng Campbell thuần NumPy (an toàn chạy trong worker thread P08, hỗ trợ scalar & 6-tuple)."""
    if pts is None or len(pts) < 3:
        return None
    import numpy as np
    from modules import vibration_shaper as _vs
    t_arr, q_arr = (pts._t_view, pts._q_view) if (hasattr(pts, "_t_view") and hasattr(pts, "_q_view")) else ((arr := np.asarray(pts, dtype=np.float64))[:, 0], arr[:, 1:7])
    dt = np.diff(t_arr)
    ppr_arg = tuple(float(x) for x in ppr_val) if isinstance(ppr_val, (tuple, list)) else float(ppr_val)
    return _vs.analyze_velocity_resonance(np.diff(q_arr, axis=0) / np.where(dt > 1e-6, dt, 1e-6)[:, None], fn1_hz=vp["fn1_hz"], fn2_hz=vp["fn2_hz"], zeta=vp["zeta1"], ppr=ppr_arg)

def app_run_trajectory_resonance_analysis(app, *, silent = False, sync = None):
    if (pts := app.points or app.checked_points) is None or len(pts) < 3:
        return _log_ret(app, "Chưa có quỹ đạo để phân tích cộng hưởng Campbell — hãy bấm NHẬP / GHÉP CHỮ và TÍNH trước", "CHỐNG RUNG", None) if not silent else None
    vp = app.get_vib_config_params()
    ppr_val = tuple(float(x) for x in app.get_advanced_ui_config()["axis_pprs"]) if hasattr(app, "get_advanced_ui_config") else float(app.motor_ppr_var.get() or 4000)
    def _on_ok(rep):
        if isinstance(rep, dict):
            app_apply_resonance_report(app, rep)
            app._refresh_analysis_summary_kpis()
            if not silent:
                app._log(str(rep.get("summary_vi", "Đã hoàn tất phân tích cộng hưởng Campbell")), "CHỐNG RUNG")
        return rep
    def _on_err(exc):
        fmt_fn = getattr(app, "_format_operator_error_vi", None)
        return _log_ret(app, f"LỖI phân tích cộng hưởng: {fmt_fn(exc, 'phân tích cộng hưởng') if callable(fmt_fn) else exc}", "CHỐNG RUNG", None) if not silent else None
    if (not silent) and callable(run_bg := getattr(app, "_run_bg_job", None)):
        return run_bg(label="Phân tích cộng hưởng", work_fn=lambda: compute_resonance_report_from_pts(pts, vp, ppr_val), on_success=_on_ok, on_error=_on_err, sync=sync)
    try:
        return _on_ok(compute_resonance_report_from_pts(pts, vp, ppr_val))
    except Exception as exc:
        return _on_err(exc)

def _extract_v5_summary(data):
    v5_blk = data.get("v505_iso9283_20_phrases") if isinstance(data, dict) and isinstance(data.get("v505_iso9283_20_phrases"), dict) else None
    v5_sm5 = (v5_blk.get("summary_5_configs") if v5_blk else None) or (data.get("summary_5_configs") if isinstance(data, dict) else None)
    return v5_blk, v5_sm5, (isinstance(v5_sm5, dict) and "V505_Full_Hybrid" in v5_sm5)

def _setup_bench_cols(tree, cols, minw = 42):
    dpi_s, f_hdr = 1.0, None
    with suppress(Exception):
        from tkinter import font as _tkfont
        dpi_s = max(1.0, min(1.16, float(tree.winfo_fpixels("1i")) / 96.0))
        f_hdr = _tkfont.Font(root=tree.winfo_toplevel(), font=FONT_UI_BOLD)
    for cid, ctitle, cw, canch in cols:
        hdr_w = (int(f_hdr.measure(ctitle)) + 8) if f_hdr is not None else cw
        w_eff = max(int(round(cw * dpi_s)), hdr_w)
        mw_eff = max(int(round(minw * dpi_s)), min(w_eff, hdr_w))
        tree.heading(cid, text=ctitle, anchor=canch)
        tree.column(cid, width=w_eff, minwidth=mw_eff, anchor=canch, stretch=(cid == "c1"))

def app_refresh_benchmark_panel(app, base_python_dir, *, silent = True):
    fp, data = find_and_load_benchmark_json(base_python_dir)
    app._benchmark_json_path, app._benchmark_data = fp, data
    if not isinstance(data, dict):
        app.bench_status_var.set("Chưa có JSON benchmark (20/16/12 câu)")
        app_render_benchmark_table(app)
        app_draw_benchmark_canvas(app)
        return _log_ret(app, "Không tìm thấy optimization_*_phrases_results.json", "BENCHMARK") if not silent else False
    fname, meta = os.path.basename(fp or ""), (data.get("meta") if isinstance(data.get("meta"), dict) else {})
    n_phr = _safe_int(meta, "phrase_count", 0) or len(data.get("phrases") if isinstance(data.get("phrases"), list) else ())
    v5_blk, v5_sm5, has_v5 = _extract_v5_summary(data)
    kpi_vars = getattr(app, "analysis_kpi_vars", {})
    if has_v5:
        v5_imp = v5_blk.get("v505_vs_v504_improvements") if isinstance(v5_blk, dict) else {}
        dz_red, imp_pd = _safe_float(v5_imp, "delta_z_sag_rms_reduction_pct"), _safe_float(v5_imp, "improve_v505_vs_pd_x")
        rm505, rm504 = _safe_float(v5_sm5.get("V505_Full_Hybrid"), "mean_rmse_tcp_mm"), _safe_float(v5_sm5.get("DeepLQR_Enc_PA7"), "mean_rmse_tcp_mm")
        app.bench_status_var.set(f"JSON {n_phr} câu · v505: {rm505:.3f} mm · δ_Z {-dz_red:+.0f}%")
        if app._last_lqr_comparison is None and "cmp_summary" in kpi_vars:
            kpi_vars["cmp_summary"].set(f"v504 {rm504:.2f} → v505 {rm505:.3f} mm (δ_Z {-dz_red:+.0f}%, {imp_pd:.0f}× PD)")
    else:
        opt = data.get("optimal_operating_point") if isinstance(data.get("optimal_operating_point"), dict) else {}
        app.bench_status_var.set(f"JSON {n_phr} câu" + (f" · #1: {opt.get('key', '')} ({_safe_float(opt, 'mean_rmse_tcp_mm'):.3f} mm)" if opt else ""))
        sm4 = data.get("summary_4_configs") if isinstance(data.get("summary_4_configs"), dict) else {}
        if app._last_lqr_comparison is None and sm4 and "cmp_summary" in kpi_vars:
            r_pd, r_lq, r_dp, r_pa = (_safe_float(sm4.get(k), "mean_rmse_tcp_mm") for k in ("PD", "LQR_Linear", "DeepLQR_Enc", "DeepLQR_Enc_PA7"))
            if r_pd > 0 and r_pa > 0:
                kpi_vars["cmp_summary"].set(f"PD {r_pd:.2f} → LQR {r_lq:.2f} → Deep {r_dp:.3f} → PA7 {r_pa:.3f} mm ({r_pd / r_pa:.0f}×)")
    if getattr(app, "lbl_bench_status", None) is not None:
        attach_tooltip(app.lbl_bench_status, f"Nguồn Benchmark: {fname} ({n_phr} câu thư pháp)")
    app_render_benchmark_table(app)
    app_draw_benchmark_canvas(app)
    return _log_ret(app, f"Đã nạp dữ liệu Benchmark từ {fname} ({n_phr} câu thư pháp).", "BENCHMARK", True) if not silent else True
_BENCH_CFG_META = (("PD", "PD (Cố định)", "cfg_pd"), ("LQR_Linear", "LQR Tuyến tính", "cfg_lqr"), ("DeepLQR_Enc", "Deep-LQR V6", "cfg_deep"), ("DeepLQR_Enc_PA7", "v504 PA7", "cfg_pa7"), ("V505_Full_Hybrid", "★ v505 Full Hybrid", "cfg_opt"))
_BENCH_COLS = {
    ("phrases", True): (("c1", "Câu / Tệp mẫu", 150, "w"), ("c2", "Loại", 56, "center"), ("c3", "v504 RMSE", 70, "e"), ("c4", "v505 RMSE", 70, "e"), ("c5", "v505 AT", 66, "e"), ("c6", "δ_Z (504→505)", 86, "e"), ("c7", "J3 % T_R", 64, "e")),
    ("phrases", False): (("c1", "Câu / Tệp mẫu", 160, "w"), ("c2", "Loại", 56, "center"), ("c3", "PD (mm)", 68, "e"), ("c4", "LQR (mm)", 68, "e"), ("c5", "Deep (mm)", 72, "e"), ("c6", "Deep+PA7", 74, "e"), ("c7", "τ_J3 PA7", 68, "e")),
    ("summary", True): (("c1", "Cấu hình (ISO · 20 câu)", 132, "w"), ("c2", "RMSE TB", 62, "e"), ("c3", "AT ISO", 60, "e"), ("c4", "CO ISO", 60, "e"), ("c5", "δ_Z RMS", 62, "e"), ("c6", "J3 % T_R", 64, "e"), ("c7", "Giảm PD", 70, "e")),
    ("summary", False): (("c1", "Cấu hình điều khiển", 155, "w"), ("c2", "RMSE TB", 68, "e"), ("c3", "RMSE Max", 68, "e"), ("c4", "Rung Peak", 68, "e"), ("c5", "τ_J3 Max", 68, "e"), ("c6", "Giảm vs PD", 72, "e"), ("c7", "Chu kỳ (s)", 66, "e")),
}

def app_render_benchmark_table(app):
    if (tree := getattr(app, "tree_benchmark", None)) is None:
        return
    try:
        tree.delete(*tree.get_children())
    except Exception:
        return
    data, mode = app._benchmark_data, str(app.bench_view_mode_var.get() or "summary")
    v5_blk, v5_sm5, has_v5 = _extract_v5_summary(data)
    cat_vi = lambda p: {"short": "Ngắn", "medium": "TB", "long": "Dài", "extra_long": "Rất dài"}.get(str((p or {}).get("category", "")).lower(), str((p or {}).get("category", "")))
    fmt_mm = lambda v, suf="": f"{v:.3f}{suf}" if v < 10.0 else f"{v:.2f}{suf}"
    imp_txt = lambda is_pd, pd_r, rm: "1.0×" if is_pd else (f"{pd_r / rm:.1f}×" if (pd_r > 0 and rm > 1e-6) else "—")
    if mode == "phrases":
        v5_phr = v5_blk.get("per_phrase") if isinstance(v5_blk, dict) else None
        use_v5p = isinstance(v5_phr, list) and bool(v5_phr)
        _setup_bench_cols(tree, _BENCH_COLS[("phrases", use_v5p)])
        for i, p in enumerate(v5_phr if use_v5p else (((data or {}).get("phrases") if isinstance(data, dict) else []) or ())):
            if not isinstance(p, dict):
                continue
            lbl_p = f"{i + 1:02d}. {p.get('text') or p.get('file', '')}"
            if use_v5p:
                c5 = p.get("compare_5_iso9283") if isinstance(p.get("compare_5_iso9283"), dict) else {}
                p4, p5 = c5.get("DeepLQR_Enc_PA7"), c5.get("V505_Full_Hybrid")
                vals = (lbl_p, cat_vi(p), f"{_safe_float(p4, 'rmse_tcp_mm'):.3f}", f"{_safe_float(p5, 'rmse_tcp_mm'):.3f}", f"{_safe_float(p5, 'at_path_accuracy_mm'):.3f}", f"{_safe_float(p4, 'delta_z_sag_rms_mm'):.2f}→{_safe_float(p5, 'delta_z_sag_rms_mm'):.3f}", f"{_safe_float(p5, 'j3_pct_tr'):.1f}%")
            else:
                c4 = p.get("compare_4_configs") if isinstance(p.get("compare_4_configs"), dict) else {}
                pd_r, lq_r, dp_r, pa_r = (_safe_float(c4.get(k), "rmse_tcp_mm") for k in ("PD", "LQR_Linear", "DeepLQR_Enc", "DeepLQR_Enc_PA7"))
                vals = (lbl_p, cat_vi(p), f"{pd_r:.2f}", f"{lq_r:.2f}", f"{dp_r:.3f}", f"{pa_r:.3f}", f"{_safe_float(c4.get('DeepLQR_Enc_PA7'), 'max_tau_j3_nm'):.1f} Nm")
            tree.insert("", "end", tags=("even" if i % 2 == 0 else "odd",), values=vals)
        return
    _setup_bench_cols(tree, _BENCH_COLS[("summary", has_v5)], minw=48 if has_v5 else 50)
    src_sm = v5_sm5 if has_v5 else ((data or {}).get("summary_4_configs") if isinstance(data, dict) else None)
    if not isinstance(src_sm, dict) or not src_sm:
        return tree.insert("", "end", values=("Chưa có dữ liệu JSON",) + ("—",) * 6)
    pd_rmse = _safe_float(src_sm.get("PD"), "mean_rmse_tcp_mm")
    rows_spec = [(nm, src_sm.get(k), tag, k == "PD") for k, nm, tag in _BENCH_CFG_META] if has_v5 else [(("Deep-LQR-Enc" if k == "DeepLQR_Enc" else ("Deep-LQR-Enc + PA7" if k == "DeepLQR_Enc_PA7" else nm)), src_sm.get(k), tag, k == "PD") for k, nm, tag in _BENCH_CFG_META[:4]]
    if not has_v5 and isinstance(opt := ((data or {}).get("optimal_operating_point") if isinstance(data, dict) else None), dict) and opt.get("mean_rmse_tcp_mm") is not None:
        rows_spec.append((f"★ Top #1 ({opt.get('key', 'Opt')})", opt, "cfg_opt", False))
    for nm, rd, tag, is_pd in rows_spec:
        rm = _safe_float(rd, "mean_rmse_tcp_mm")
        vals = (nm, fmt_mm(rm, " mm"), fmt_mm(_safe_float(rd, "mean_at_mm")), fmt_mm(_safe_float(rd, "mean_co_mm")), fmt_mm(_safe_float(rd, "mean_delta_z_sag_rms_mm")), f"{_safe_float(rd, 'max_j3_pct_tr'):.1f}%", imp_txt(is_pd, pd_rmse, rm)) if has_v5 else (nm, f"{rm:.3f} mm", f"{_safe_float(rd, 'max_rmse_tcp_mm'):.3f} mm", f"{_safe_float(rd, 'mean_peak_vib_mm'):.3f} mm", f"{_safe_float(rd, 'max_tau_j3_nm'):.1f} Nm", imp_txt(is_pd, pd_rmse, rm), f"{_safe_float(rd, 'mean_cycle_time_s'):.1f}s")
        tree.insert("", "end", tags=(tag,), values=vals)
def _fit_canvas_text(text, max_px, measure_fn):
    if max_px <= 16 or measure_fn(text) <= max_px:
        return text
    s = str(text)
    while len(s) > 4 and measure_fn(s + "…") > max_px:
        s = s[:-1]
    return s.rstrip() + "…"

def _draw_bench_bars(cvs, title, title_y, y_base, avail_h, cfgs, vals, labels, log_scale, pad_l, bar_w_max, *, x_off = 0, col_w = 0, ls = 15, min_bw = 4, font_row=None, font_title=None, measure_fn=None):
    f_t, f_row = (font_title or FONT_UI_BOLD), (font_row or FONT_UI_BOLD)
    t_disp = _fit_canvas_text(title, max(40, col_w - 14), measure_fn) if (col_w > 0 and callable(measure_fn)) else title
    cvs.create_text(x_off + 6, title_y, anchor="w", text=t_disp, fill=ISA_TEXT_PRIMARY, font=f_t)
    lmax, rh = (max(math.log10(1.0 + max(0.0, v) * log_scale) for v in vals) or 1.0), max(1.0, float(avail_h) / float(max(1, len(cfgs))))
    bh = max(4.0, min(rh - 2.0, max(6.0, float(ls) * 0.65)))
    for i, ((_k, short_n, col), v, txt_v) in enumerate(zip(cfgs, vals, labels)):
        y_row = y_base + i * rh
        y0, cy = y_row + (rh - bh) * 0.5, y_row + rh * 0.5
        bw = max(min_bw, int(round((math.log10(1.0 + max(0.0, v) * log_scale) / lmax) * bar_w_max)))
        cvs.create_text(x_off + pad_l - 4, cy, anchor="e", text=short_n, fill=ISA_TEXT_SECONDARY, font=f_row)
        cvs.create_rectangle(x_off + pad_l, y0, x_off + pad_l + bar_w_max, y0 + bh, fill=ISA_BG_SURFACE, outline="#e2e8f0")
        cvs.create_rectangle(x_off + pad_l, y0, x_off + pad_l + bw, y0 + bh, fill=col, outline="")
        cvs.create_text(x_off + pad_l + bar_w_max + 4, cy, anchor="w", text=txt_v, fill=col, font=f_row)

def app_draw_benchmark_canvas(app):
    if (cvs := getattr(app, "canvas_benchmark", None)) is None:
        return
    try:
        cvs.delete("all")
        raw_w, raw_h = int(cvs.winfo_width()), int(cvs.winfo_height())
        if raw_w > 1 and raw_h > 1:
            app._bench_cfg_last_size = (raw_w, raw_h)
        w, h = max(240, raw_w), max(120, raw_h)
    except Exception:
        return
    data = app._benchmark_data
    _, v5_sm5, has_v5 = _extract_v5_summary(data)
    src_sm = v5_sm5 if has_v5 else ((data or {}).get("summary_4_configs") if isinstance(data, dict) else None)
    if not isinstance(src_sm, dict) or not src_sm:
        cvs.create_text(w // 2, h // 2, text="Chưa có dữ liệu Benchmark JSON\nBấm [Làm mới JSON] để nạp lại.", fill=ISA_TEXT_MUTED, font=FONT_BODY, justify="center")
        return
    _BAR_SPECS = {
        True: ((("PD", "PD", ISA_ALARM_DARK), ("LQR_Linear", "LQR", ISA_WARN_AMBER), ("DeepLQR_Enc", "Deep V6", ISA_ACCENT), ("DeepLQR_Enc_PA7", "v504 PA7", ISA_TEXT_SECONDARY), ("V505_Full_Hybrid", "v505 Full", ISA_READY_GREEN)), "mean_delta_z_sag_rms_mm", "max_j3_pct_tr", "Võng TCP δ_Z (mm) & J3 (%T_R):", 20.0, lambda d, j: f"{d:.2f}·{j:.0f}%" if d >= 1.0 else f"{d:.3f}·{j:.0f}%"),
        False: ((("PD", "PD", ISA_ALARM_DARK), ("LQR_Linear", "LQR", ISA_WARN_AMBER), ("DeepLQR_Enc", "Deep", ISA_ACCENT), ("DeepLQR_Enc_PA7", "Deep+PA7", ISA_READY_GREEN)), "mean_peak_vib_mm", "max_tau_j3_nm", "Đỉnh rung Peak (mm) & τ_J3 (<54Nm):", 12.0, lambda vv, tv: f"{vv:.2f}m·{tv:.0f}Nm" if vv >= 1.0 else f"{vv:.3f}·{tv:.0f}Nm"),
    }
    cfgs, k_m2, k_sub, m2_title, m2_scale, fmt_m2 = _BAR_SPECS[has_v5]
    rmse_vals = [_safe_float(src_sm.get(k), "mean_rmse_tcp_mm") for k, _, _ in cfgs]
    rmse_lbls = [f"{v:.3f} mm" if v < 1.0 else f"{v:.2f} mm" for v in rmse_vals]
    m2_vals = [_safe_float(src_sm.get(k), k_m2) for k, _, _ in cfgs]
    m2_lbls = [fmt_m2(v, _safe_float(src_sm.get(k), k_sub)) for (k, _, _), v in zip(cfgs, m2_vals)]
    ls, meas = 15, (lambda s: len(str(s)) * 7)
    with suppress(Exception):
        from tkinter import font as _tkfont
        f_b = _tkfont.Font(root=cvs.winfo_toplevel(), font=FONT_UI_BOLD)
        ls, meas = max(14, int(f_b.metrics("linespace"))), f_b.measure
    title_h, pad_l = ls + 3, max(meas(sn) for _, sn, _ in cfgs) + 8
    pad_r1, pad_r2 = max(meas(lb) for lb in rmse_lbls) + 8, max(meas(lb) for lb in m2_lbls) + 8
    pad_r, need_stacked_h, kw_c = max(pad_r1, pad_r2), 2 * (title_h + len(cfgs) * ls + 4), {"ls": ls, "measure_fn": meas}
    if (w // 2) >= (pad_l + pad_r + 28) and h < need_stacked_h:
        hw, ah = w // 2, max(float(len(cfgs) * 8), float(h - title_h - 4))
        panels, div = ((("RMSE TCP (mm, log):", title_h * 0.5, float(title_h), ah, rmse_vals, rmse_lbls, 12.0, max(24, hw - pad_l - pad_r1 - 4), 0, hw), (m2_title, title_h * 0.5, float(title_h), ah, m2_vals, m2_lbls, m2_scale, max(24, (w - hw) - pad_l - pad_r2 - 4), hw, w - hw)), (hw, 4, hw, h - 4))
    elif h < need_stacked_h:
        panels, div = ((("RMSE TCP TB (mm · thang log):", title_h * 0.5, float(title_h), max(float(len(cfgs) * 8), float(h - title_h - 4)), rmse_vals, rmse_lbls, 12.0, max(28, w - pad_l - pad_r - 4), 0, w),), None)
    else:
        my, bwm = h // 2, max(28, w - pad_l - pad_r - 4)
        panels, div = ((("RMSE TCP TB (mm · thang log — nhỏ hơn là tốt hơn):", title_h * 0.5, float(title_h), max(20.0, float(my - title_h - 3)), rmse_vals, rmse_lbls, 12.0, bwm, 0, w), (m2_title, my + title_h * 0.5 + 1, float(my + title_h + 1), max(20.0, float(h - my - title_h - 4)), m2_vals, m2_lbls, m2_scale, bwm, 0, w)), (6, my, w - 6, my))
    for t_s, ty, yb, ah_i, vs, lbs, sc_i, bw_i, xo, cw_i in panels:
        _draw_bench_bars(cvs, t_s, ty, yb, ah_i, cfgs, vs, lbs, sc_i, pad_l, bw_i, x_off=xo, col_w=cw_i, **kw_c)
    if div is not None:
        cvs.create_line(*div, fill=ISA_BORDER_CARD)

def app_refresh_analysis_summary_kpis(app):
    if not isinstance(kv := getattr(app, "analysis_kpi_vars", None), dict):
        return
    if app.excel_path:
        n_d2 = len(app.raw_d2.get("P", ())) if isinstance(app.raw_d2, dict) else 0
        base_nm = os.path.basename(app.excel_path) if os.path.exists(app.excel_path) else str(app.excel_path)
        kv["traj_summary"].set(f"{base_nm} · D2={n_d2} điểm · Mẫu QĐ={len(app.points) if app.points else 0}")
    if app.durations and len(app.durations) == 3:
        kv["phase_summary"].set(f"d1={app.durations[0]:.2f}s · d2={app.durations[1]:.2f}s · d3={app.durations[2]:.2f}s (Tổng {sum(app.durations):.2f}s)")
    if isinstance(r := app._last_resonance_check, dict):
        kv["res_summary"].set(f"{r.get('severity', 'OK')} · Feed an toàn {float(r.get('safe_feed_scale', 1.0)) * 100.0:.0f}%")
    cfg, wcet_ok = app.get_lqr_config_params(), (_safe_int_nonneg(app._last_lqr_diag.get("wcet_us"), -1) if isinstance(app._last_lqr_diag, dict) else -1)
    kv["lqr_summary"].set(f"Mode {cfg['mode']} ({bin(cfg['flags'] & 0xFF).count('1')}/8 cờ) · Gain {cfg['gain_scale']:.2f} · WCET {f'{wcet_ok} µs' if wcet_ok >= 0 else '— µs'}")
    if isinstance(app._last_lqr_comparison, dict):
        r_pd, r_lq, r_dp, imp, _dr, _trc = app._extract_lqr_comparison_kpis(app._last_lqr_comparison)
        kv["cmp_summary"].set(f"PD {r_pd:.2f} → LQR {r_lq:.2f} → Deep {r_dp:.3f} mm ({imp:.1f}×)")
    vp = app.get_vib_config_params()
    dom_s = str(app.vib_dom_peak_var.get() or "— Hz").replace("Đỉnh chính:", "FFT:").replace("Đỉnh FFT:", "FFT:")
    kv["vib_summary"].set(f"M{vp['shaper_mode']} ({bin(vp['flags'] & 0xFF).count('1')}/8) · fn1={vp['fn1_hz']:.2f}, fn2={vp['fn2_hz']:.2f} Hz · {dom_s}")

def _resolve_test_sample_path(app, raw_sel):
    dmap = getattr(app, "_test_sample_display_map", None)
    if not isinstance(dmap, dict) or raw_sel not in dmap:
        app._list_du_lieu_test_display_items()
        dmap = getattr(app, "_test_sample_display_map", {})
    fname = dmap.get(raw_sel, raw_sel)
    return fname, os.path.join(app._du_lieu_test_dir(), fname)

def app_open_dry_run_window(app, base_python_dir):
    """Mở cửa sổ Chạy Thử Ảo Toàn Chuỗi (Dry-Run LQR + PA7) 1 kHz (100% lazy-loaded, single-instance)."""
    from modules import hmi_app_helpers as _hah
    if (old_w := _hah._lift_existing_popup(app, "show_dry_run")) is not None:
        return old_w
    try:
        from modules import views as _vw, trajectory as _tr
        def _snapshot_plan_cfg():
            adv = dict(app.get_advanced_ui_config()) if hasattr(app, "get_advanced_ui_config") else {}
            sp, v_rps, a_rps2 = 2.0, (4.5, 11.7, 13.9, 11.9, 11.7, 1.5), (6.0, 25.0, 30.0, 30.0, 29.0, 4.0)
            with suppress(Exception):
                sp = float(app._read_step_mm())
            with suppress(Exception):
                v_rps, a_rps2 = app._read_motor_limits_steps()[:2]
            if not getattr(app, "_test_sample_display_map", None):
                app._list_du_lieu_test_display_items()
            adv_c = {**adv, "shaper_mode": "OFF", "input_shaper": "OFF", "enable_zvd": False, "notch_enable": False}
            app._dry_run_plan_snap = {"spacing_mm": sp, "v_max_rps": tuple(float(x) for x in v_rps), "a_max_rps2": tuple(float(x) for x in a_rps2), "axis_pprs": tuple(float(x) for x in adv.get("axis_pprs", (4000.0,) * 6)), "use_pvt": bool(adv.get("use_pvt_0x26", True)), "adv_cfg": adv_c, "sample_map": dict(getattr(app, "_test_sample_display_map", {}) or {}), "sample_dir": app._du_lieu_test_dir(), "letter_dir": get_default_letter_dir()}
            return app._dry_run_plan_snap
        _snapshot_plan_cfg()
        def _plan_pts(src):
            sn = app._dry_run_plan_snap
            return _tr.plan_trajectory_for_ui(src, spacing_mm=sn["spacing_mm"], v_max_rps=sn["v_max_rps"], a_max_rps2=sn["a_max_rps2"], motor_ppr=sn["axis_pprs"], use_pvt=sn["use_pvt"], enable_zvd=False, shaper_mode="OFF", notch_enable=False, adv_cfg=sn["adv_cfg"])["points"]
        def _load_sample_pts(sel):
            sn = app._dry_run_plan_snap
            fname = sn["sample_map"].get(sel, sel)
            if not os.path.isfile(fp := os.path.join(sn["sample_dir"], fname)):
                raise FileNotFoundError(f"Không tìm thấy tệp mẫu: {fp}")
            return _plan_pts(fp), f"du_lieu_test\\{fname}"
        def _compose_text_pts(vn_text):
            if not (txt_c := str(vn_text or "").strip()):
                raise ValueError("Hãy nhập chữ tiếng Việt cần ghép để chạy thử ảo.")
            return _plan_pts(_tr.compose_vietnamese_text_trajectory(txt_c, letter_dir=app._dry_run_plan_snap["letter_dir"])), f"Ghép chữ: {txt_c}"
        def _get_cur_cfg():
            sn, lc, vc = _snapshot_plan_cfg(), app.get_lqr_config_params(), app.get_vib_config_params()
            return {"lqr_mode": lc["mode"], "lqr_flags": lc["flags"], "gain_scale": lc["gain_scale"], "axis_kp_scale": tuple(float(m) / 1000.0 for m in lc["axis_kp_milli"]), "shaper_mode": vc["shaper_mode"], "vib_flags": vc["flags"], "fn1_hz": vc["fn1_hz"], "zeta1": vc["zeta1"], "fn2_hz": vc["fn2_hz"], "zeta2": vc["zeta2"], "notch_q": vc["notch_q"], "motor_ppr": sn["axis_pprs"]}
        def _list_samples():
            items = app.refresh_test_samples_list(silent=True)
            _snapshot_plan_cfg()
            return items
        win = _hah._register_singleton_popup(app, "show_dry_run", _vw.show_dry_run_window(app.root, list_samples_cb=_list_samples, load_sample_points_cb=_load_sample_pts, compose_text_points_cb=_compose_text_pts, get_current_cfg_cb=_get_cur_cfg, presets=MASTER_CONTROL_PRESETS, initial_sample=str(app.test_sample_file_var.get() or ""), initial_text=str(app.quick_compose_text_var.get() or "VIỆT NAM"), default_export_dir=base_python_dir))
        return _log_ret(app, "Đã mở cửa sổ Chạy Thử Ảo Toàn Chuỗi (Dry-Run v505 · ISO 9283 · 1 kHz).", "BENCHMARK", win)
    except Exception as exc:
        return _log_ret(app, f"LỖI mở Chạy Thử Ảo (Dry-Run v505): {exc}", "BENCHMARK", None)

def app_build_frame_dieu_khien(app, parent):
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    frm, body = app._create_collapsible_section(parent, "ĐIỀU KHIỂN", "btn_toggle_dieu_khien", body_padding=(4, 2))
    app.frm_dieu_khien, hw_px, dk_py = _gw(frm, 3, 0, "ew"), (3 if cd else 5), (0 if hi_dpi else (2 if cd else 3))
    body.columnconfigure(0, weight=1)
    seq_tip = "Trình tự: EN1..6 → PHANH → ON → ĐẶT GỐC."
    for r_i, u_tag, specs in (
        (0, "dk_r0", (("btn_on", "ON", ISA_OFF_GRAY, app.toggle_on, False, f"Bật/tắt ON. {seq_tip}"), ("btn_brake", "PHANH", ISA_OFF_GRAY, app.toggle_brake, False, f"Mở/khóa Phanh PB14. {seq_tip}"), ("btn_set_home", "ĐẶT GỐC", ISA_TEXT_SECONDARY, app.set_home_origin, False, f"Đặt gốc tọa độ. {seq_tip}"), ("btn_home", "HOME", ISA_TEXT_SECONDARY, app.return_home, False, f"Đưa robot về HOME. {seq_tip}"))),
        (1, "dk_r1", (("btn_run_qd", "CHẠY QĐ", ISA_TEXT_SECONDARY, app.run_trajectory, False, f"Chạy quỹ đạo đã tính. {seq_tip}"), ("btn_pause", "TẠM DỪNG", ISA_OFF_GRAY, app.pause_motion, True, "Tạm dừng chuyển động."), ("btn_resume", "TIẾP TỤC", ISA_OFF_GRAY, app.resume_motion, True, "Tiếp tục chuyển động đã tạm dừng."))),
    ):
        rf = _gw(ttk.Frame(body, style="Card.TFrame"), r_i, 0, "ew", 0, (0, 1))
        _cfg_cols(rf, (1,) * len(specs), uniform=u_tag)
        for ci, (attr, txt, bg_c, cmd, dis, tip_s) in enumerate(specs):
            setattr(app, attr, _gw(make_hw_btn(rf, txt, cmd, bg=bg_c, padx=hw_px, pady=dk_py, disabled=dis, tooltip=tip_s), 0, ci, "ew", (0 if ci == 0 else 2, 0)))
    app.btn_start_qd, app.btn_return_home = app.btn_run_qd, app.btn_home
    en_row = _gw(ttk.Frame(body, style="Card.TFrame"), 2, 0, "ew")
    _cfg_cols(en_row, (1,) * 6, uniform="en_col")
    app.btn_en = [_gw(make_hw_btn(en_row, f"EN{idx + 1}", lambda ax=idx: app.toggle_driver(ax), bg=ISA_OFF_GRAY, padx=hw_px, pady=dk_py, tooltip=f"Bật/tắt Driver EN{idx + 1}. {seq_tip}"), 0, idx, "ew", (0 if idx == 0 else 2, 0)) for idx in range(6)]
def app_build_frame_chay_tay(app, parent):
    cd, hi_dpi = bool(getattr(app, "_compact_dpi", False)), float(getattr(app, "_dpi_scale", 1.0)) >= 1.35
    row_py = 0 if hi_dpi else 1
    frm, body = app._create_collapsible_section(parent, "CHẠY TAY", "btn_toggle_chay_tay", extra_header_builder=lambda hdr: _set_aliases(app, _pw(make_btn(hdr, "ST/ENC: STEP", app.toggle_theta_sync_source, role="neutral", compact=True), "left", (4 if cd else 6, 2)), "btn_st_enc", "btn_sync_source"))
    app.frm_chay_tay = _gw(frm, 0, 0, "nsew")
    body.columnconfigure(0, weight=0, minsize=20 if cd else 24)
    body.columnconfigure(1, weight=1)
    _gw(ttk.Label(body, text="", style="Hdr.TLabel"), 0, 0, "w")
    _gw(ttk.Label(body, text="θ (°)", style="Hdr.TLabel"), 0, 1, "n", 0, (0, 0 if cd else 1))
    _set_aliases(app, _gw(ttk.Entry(body, textvariable=app.jog_step_deg_var, width=4 if cd else 6, justify="center"), 0, 2, "ew", (2, 0), (0, 0 if cd else 1), columnspan=2), "ent_jog_step_deg", "ent_joint_jog_deg", "entry_joint_jog_deg")
    app.ent_theta, app.btn_minus, app.btn_plus = [], [], []
    def _mark_edit(_e=None):
        app._theta_dirty, app._theta_from_enc_unmodified = True, False
    for idx, h_def in enumerate(("0", "90", "0", "0", "-90", "0")):
        _gw(ttk.Label(body, text=f"K{idx + 1}", style="Card.TLabel"), idx + 1, 0, "w", (0, 2 if cd else 3), row_py)
        et = _gw(ttk.Entry(body, width=6 if cd else 9, justify="center"), idx + 1, 1, "ew", 1 if cd else 2, row_py)
        et.insert(0, h_def)
        _bind_events(et, ("<KeyRelease>", "<<Paste>>"), _mark_edit)
        app.ent_theta.append(et)
        for col_b, txt_b, sgn, px, lst in ((2, "-", -1.0, (1 if cd else 2, 1), app.btn_minus), (3, "+", +1.0, (1, 0), app.btn_plus)):
            lst.append(_gw(make_btn(body, txt_b, lambda ax=idx, s=sgn: app.jog_joint_step(ax, s), role="neutral", compact=True, width=3), idx + 1, col_b, "ew", px, row_py))
    act_box = _gw(ttk.Frame(body, style="Card.TFrame"), 7, 0, "ew", 0, (2 if cd else 4, 0), columnspan=4)
    _cfg_cols(act_box, (1, 1), uniform="man_act")
    for ci, (attr, txt, role_a, cmd, px) in enumerate((("btn_save_angle", "LƯU GÓC", "neutral", app.save_current_angle_as_origin, (0, 2)), ("btn_run", "CHẠY", "primary", app.run_manual_angles, (2, 0)))):
        setattr(app, attr, _gw(make_btn(act_box, txt, cmd, role=role_a, compact=cd), 0, ci, "ew", px, row_py))
    cj_box = _gw(ttk.Frame(body, style="Card.TFrame"), 8, 0, "ew", 0, (1 if cd else 3, 0), columnspan=4)
    _cfg_cols(cj_box, (1,) * 6, uniform="cj_col")
    cj_hdr = _gw(ttk.Frame(cj_box, style="Card.TFrame"), 0, 0, "ew", 0, (0, 1), columnspan=6)
    _pw(ttk.Label(cj_hdr, text="Jog TCP/Bút:", style="Hdr.TLabel"), "left", (0, 2 if cd else 3))
    for lbl_s, attr, alias, var, px in (("Δmm", "ent_jog_mm", "entry_cart_jog_mm", app.cart_jog_step_mm_var, (1 if cd else 2, 3 if cd else 5)), ("Δ°", "ent_jog_deg", "entry_cart_jog_deg", app.cart_jog_step_deg_var, (1 if cd else 2, 0))):
        _pw(ttk.Label(cj_hdr, text=lbl_s, style="Card.TLabel"))
        _set_aliases(app, _pw(ttk.Entry(cj_hdr, textvariable=var, width=3 if cd else 4, justify="center"), "left", px), attr, alias)
    app.cart_jog_buttons = {lbl_j: _gw(make_btn(cj_box, lbl_j, lambda a=ax_j, s=sgn_j: app.jog_tcp(a, s), role="neutral", compact=True), row_i, col_i, "ew", 1, py) for row_i, py, specs in ((1, row_py, (("-X", "x", -1.0), ("+X", "x", 1.0), ("-Y", "y", -1.0), ("+Y", "y", 1.0), ("-Z", "z", -1.0), ("+Z", "z", 1.0))), (2, 0, (("-R", "roll", -1.0), ("+R", "roll", 1.0), ("-P", "pitch", -1.0), ("+P", "pitch", 1.0), ("-Yw", "yaw", -1.0), ("+Yw", "yaw", 1.0)))) for col_i, (lbl_j, ax_j, sgn_j) in enumerate(specs)}
def app_build_frame_goc(app, parent, goc_row_keys):
    cd = bool(getattr(app, "_compact_dpi", False))
    def _build_goc_hdr(hdr):
        app.lbl_singularity_hud = tk.Label(hdr, textvariable=_ensure_str_var(app, "singularity_hud_var", ""), font=FONT_UI_BOLD, bg=ISA_WARN_SOFT, fg=ISA_WARN_AMBER, padx=4, pady=0, relief="flat", bd=0)
        attach_tooltip(app.lbl_singularity_hud, "Cảnh báo cận kỳ dị cổ tay (|q5| < 8°): tốc độ quay K4/K6 có thể tăng đột biến.")
    frm, body = app._create_collapsible_section(parent, "GÓC", "btn_toggle_goc", initial_open=True, body_padding=(3, 1) if cd else (5, 2), extra_header_builder=_build_goc_hdr)
    app.frm_goc = _gw(frm, 0, 0, "nsew")
    body.columnconfigure(0, weight=0, minsize=20 if cd else 24)
    _cfg_cols(body, (1, 1), uniform="goc_col", start=1)
    for ci, txt, st_k, px in ((0, "", "w", 0), (1, "STEP", "e", 2 if cd else 3), (2, "ENCODER", "e", 2 if cd else 3)):
        _gw(ttk.Label(body, text=txt, style="Hdr.TLabel"), 0, ci, st_k, px, (0, 0 if cd else 1))
    app.lbl_goc_step, app.lbl_goc_enc = {}, {}
    for r_idx, row_key in enumerate(goc_row_keys, start=1):
        is_tcp, pad_top = (row_key in ("R", "P", "Y", "x", "y", "z")), (1 if row_key in ("R", "x") else 0)
        _gw(ttk.Label(body, text=row_key, style="Hdr.TLabel" if is_tcp else "Card.TLabel"), r_idx, 0, "w", (0, 2), (pad_top, 0))
        for col_i, vmap, store, bg_tcp, fg_tcp in ((1, app.goc_step_vars, app.lbl_goc_step, "#eff6ff", ISA_ACCENT), (2, app.goc_enc_vars, app.lbl_goc_enc, "#f0fdf4", ISA_READY_GREEN)):
            store[row_key] = _gw(tk.Label(body, textvariable=vmap[row_key], font=FONT_UI_BOLD if is_tcp else FONT_UI, bg=bg_tcp if is_tcp else ISA_BG_SURFACE, fg=fg_tcp if is_tcp else ISA_TEXT_PRIMARY, anchor="e", bd=0, padx=2 if cd else 3, pady=1), r_idx, col_i, "ew", 1 if cd else 2, (pad_top, 0))
    btn_bar = _gw(ttk.Frame(body, style="Card.TFrame"), len(goc_row_keys) + 1, 0, "ew", 1, (2, 0) if cd else (3, 0), columnspan=3)
    _cfg_cols(btn_bar, (1, 1), uniform="goc_act")
    for ci, (attr, txt, role_g, cmd, px) in enumerate((("btn_open_3d_robot", "3D ROBOT", "neutral", app.open_3d_robot_window, (0, 2)), ("btn_open_charts", "BIỂU ĐỒ", "primary", app.open_charts_window, (2, 0)))):
        setattr(app, attr, _gw(make_btn(btn_bar, txt, cmd, role=role_g, compact=cd), 0, ci, "ew", px))

def app_build_frame_cau_hinh_nang_cao(app, parent, choices):
    """U03/B2-PY-03/K8: 2 hàng × 5 cột gọn, 0 cắt Combobox/Button & 0 OOB ở 1280×720 cả 96 & 120 DPI."""
    cd, ry = bool(getattr(app, "_compact_dpi", False)), 1
    frm, body = app._create_collapsible_section(parent, "CẤU HÌNH NÂNG CAO", "btn_toggle_cau_hinh_nang_cao", initial_open=False, body_padding=(3, 1) if cd else (6, 2))
    app.frm_cau_hinh_nang_cao = app.frm_adv_config = _gw(frm, 2, 0, "ew", 0, (0, 1), columnspan=4)
    app.btn_toggle_adv = app.btn_toggle_cau_hinh_nang_cao
    body.columnconfigure(10, weight=1)
    px_l, px_g, px_s = (0, 2 if cd else 4), (0, 3 if cd else 5), (0, 2 if cd else 4)
    for r_i, c_i, lbl_t, var, vals, w_cb, px, on_sel, names in (
        (0, 0, "Vi bước", app.motor_ppr_var, choices["ppr"], 10, px_g, app._on_ppr_changed, ("cmb_ppr", "motor_ppr_selector")),
        (0, 2, "Chu kỳ PVT", app.pvt_dt_var, choices["pvt_dt"], 11, px_s, None, ("cmb_pvt_dt", "pvt_dt_selector", "cmb_pvt_period")),
        (1, 2, "Bo góc G2", app.corner_blend_var, choices["corner_blend"], 11, px_s, None, ("cmb_corner_blend", "corner_blend_selector")),
        (0, 7, "Bù đàn hồi", app.compliance_ff_var, choices["compliance"], 11, px_s, None, ("cmb_compliance", "compliance_ff_selector")),
    ):
        _gw(ttk.Label(body, text=lbl_t, style="Card.TLabel"), r_i, c_i, "w", px_l, ry)
        cb = _gw(ttk.Combobox(body, textvariable=var, values=vals, width=w_cb, state="readonly"), r_i, c_i + 1, "ew", px, ry)
        if on_sel is not None:
            cb.bind("<<ComboboxSelected>>", lambda _e=None, fn=on_sel: fn())
        _set_aliases(app, cb, *names)
    for r_i, c_i, lbl_t, cb_var, cb_vals, cb_w, evs, cb_fn, cb_names, btn_t, btn_fn, btn_names in (
        (1, 0, "K6 (1:1)", app.k6_ppr_var, choices["k6_ppr"], 11, ("<<ComboboxSelected>>",), app._on_ppr_changed, ("cmb_k6_ppr", "k6_ppr_selector", "cmb_ppr_k6"), "K6 3200", lambda: app.set_k6_ppr("3200"), ("btn_k6_3200", "btn_k6_3200_quick")),
        (1, 5, "Đầu bút d6", app.dh_profile_var, app._dh_d6_choices, 16, ("<<ComboboxSelected>>", "<Return>", "<FocusOut>"), app._on_dh_d6_changed, ("cmb_dh_d6", "dh_profile_selector"), "Sửa d6", app.toggle_edit_d6, ("btn_edit_d6",)),
    ):
        _gw(ttk.Label(body, text=lbl_t, style="Card.TLabel"), r_i, c_i, "w", px_l, ry)
        cell = _gw(ttk.Frame(body, style="Card.TFrame"), r_i, c_i + 1, "ew", px_g, ry)
        cell.columnconfigure(0, weight=1)
        cb = _gw(ttk.Combobox(cell, textvariable=cb_var, values=cb_vals, width=cb_w, state="readonly"), 0, 0, "ew", (0, 2))
        _bind_events(cb, evs, cb_fn)
        _set_aliases(app, cb, *cb_names)
        _set_aliases(app, _gw(make_btn(cell, btn_t, btn_fn, role="neutral", compact=True), 0, 1, "e"), *btn_names)
    for sep_attr, col_s in (("sep_adv_1", 4), ("sep_adv_2", 9)):
        setattr(app, sep_attr, _gw(tk.Frame(body, bg=ISA_BORDER_CARD, width=1), 0, col_s, "ns", 2 if cd else 4, ry, rowspan=2))
    _gw(ttk.Label(body, text="Trễ bút", style="Card.TLabel"), 0, 5, "w", px_l, ry)
    lp_cell = _gw(ttk.Frame(body, style="Card.TFrame"), 0, 6, "ew", px_g, ry)
    ent_lag = _pw(ttk.Entry(lp_cell, textvariable=app.brush_lag_var, width=4 if cd else 5, justify="center"), "left", (0, 3 if cd else 6))
    if hasattr(app, "sanitize_brush_lag_entry"):
        _bind_events(ent_lag, ("<Return>", "<FocusOut>"), app.sanitize_brush_lag_entry)
    _set_aliases(app, ent_lag, "ent_brush_lag", "entry_brush_lag", "ent_lag_mm")
    _pw(ttk.Label(lp_cell, text="Lót đế", style="Card.TLabel"), "left", (0, 2 if cd else 3))
    app.ent_base_pad_mm = _pw(ttk.Entry(lp_cell, textvariable=app.base_pad_mm_var, width=4 if cd else 5, justify="center"))
    _bind_events(app.ent_base_pad_mm, ("<Return>", "<FocusOut>"), app._on_base_pad_changed)
    attach_tooltip(app.ent_base_pad_mm, "Chiều cao tấm lót đế bổ sung vào d1 (mm, [0..200]).")
    _set_aliases(app, _gw(make_toggle_btn(body, "Chống rung", app.use_zvd_var, command=app._on_shaper_check_toggled, compact=True), 1, 7, "w", px_l, ry), "chk_shaper", "chk_use_zvd")
    cb_sh = _gw(ttk.Combobox(body, textvariable=app.shaper_mode_var, values=choices["shaper"], width=11, state="readonly"), 1, 8, "ew", px_s, ry)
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
        for txt, var, cmd, px, tip, names in specs:
            _set_aliases(app, _pw(make_toggle_btn(row_f, txt, var, command=cmd, compact=True, tooltip=tip), "left", px), *names)
        if r_i == 1:
            app.btn_clear_soft_limits = make_btn(row_f, "Xóa chốt SL", app.clear_soft_limits_trip, role="warning", compact=True, tooltip="Xóa chốt chạm giới hạn mềm MCU (CMD 0x36 clear_trip=True).")

def app_build_frame_thong_bao(app, parent):
    cd = bool(getattr(app, "_compact_dpi", False))
    def _build_hdr(hdr):
        for attr, txt, cmd, px in (("btn_clear_log", "XÓA", app.clear_log, (4 if cd else 8, 2)), ("btn_copy_log", "CHÉP", app.copy_log, (0, 2)), ("btn_expand_log", "▲ MỞ RỘNG", app._toggle_expand_log, (0, 2))):
            setattr(app, attr, _pw(make_btn(hdr, txt, cmd, role="neutral", compact=True), "left", px))
        if hasattr(app, "auto_scroll_var"):
            app.chk_auto_scroll = _pw(make_toggle_btn(hdr, "Tự cuộn", app.auto_scroll_var, compact=True, tooltip="Tự động cuộn xuống dòng nhật ký mới nhất khi có thông báo."), "left", (2 if cd else 4, 2))
        app.pbar_bg_job = ttk.Progressbar(hdr, mode="indeterminate", length=95 if cd else 110)
        app.lbl_bg_job = tk.Label(hdr, textvariable=_ensure_str_var(app, "_bg_job_status_var", ""), font=FONT_UI_BOLD, bg=ISA_BG_CARD, fg=ISA_ACCENT, anchor="e")
    frm, body = app._create_collapsible_section(parent, "THÔNG BÁO", "btn_toggle_thong_bao", initial_open=True, body_padding=(3, 1) if cd else (4, 2), extra_header_builder=_build_hdr)
    app.frm_thong_bao = _gw(frm, 0, 0, "nsew")
    body.columnconfigure(0, weight=1)
    body.rowconfigure(0, weight=1)
    app.txt_log, app.scr_log = _build_scrolled_view(body, tk.Text, r=0, c=0, height=2, wrap="word", font=FONT_UI, bg=ISA_BG_SURFACE, fg=ISA_TEXT_PRIMARY, relief="flat", bd=0, highlightthickness=1, highlightbackground=ISA_BORDER_CARD, padx=4 if cd else 6, pady=1 if cd else 2, state="disabled")
    for tag, kw in (("info", {"foreground": ISA_TEXT_PRIMARY}), ("success", {"foreground": ISA_READY_GREEN, "font": FONT_UI_BOLD}), ("warning", {"foreground": ISA_WARN_AMBER, "background": ISA_WARN_BG, "font": FONT_UI_BOLD}), ("error", {"foreground": ISA_ALARM_DARK, "background": ISA_ALARM_SOFT, "font": FONT_UI_BOLD})):
        app.txt_log.tag_configure(tag, **kw)
    for ev, fn in (("<MouseWheel>", app._on_log_mousewheel), ("<Button-4>", lambda _e: app._scroll_log_units(-3)), ("<Button-5>", lambda _e: app._scroll_log_units(3))):
        app.txt_log.bind(ev, fn)

_APP_HELPER_EXPORTS = frozenset((
    "app_apply_base_pad_and_d6", "app_apply_preset", "app_apply_vibration_preset", "app_build_feed_and_hw_strip", "app_build_frame_canh_bao", "app_build_frame_ket_noi", "app_build_frame_quy_dao", "app_build_frame_thong_so", "app_build_ui", "app_check_trajectory", "app_clear_estop_latch", "app_close_charts_window",
    "app_compose_quick_vietnamese_text", "app_compute_planned_xyz_rpy_cached", "app_compute_trajectory", "app_create_collapsible_section", "app_get_live_or_sim_fft", "app_get_lqr_config_params", "app_get_lqr_plot_snapshot", "app_get_vib_config_params", "app_invalidate_bg_jobs", "app_jog_cartesian_openloop", "app_load_raw_d2_file", "app_load_selected_test_sample",
    "app_on_vib_ui_changed", "app_open_3d_robot_window", "app_open_benchmark_chart_window", "app_open_lqr_comparison_window", "app_open_lqr_live_window", "app_open_vibration_fft_window", "app_open_views_cartesian_window", "app_open_views_joint_window", "app_parse_manual_segment_times", "app_poll_bg_jobs", "app_reset_all_charts_zoom", "app_reset_lqr_defaults",
    "app_return_home", "app_run_bg_job", "app_run_manual_angles", "app_schedule_charts_refresh", "app_set_bg_job_ui", "app_show_disconnect_pose_dialog", "app_simulate_trajectory", "app_sync_chart_channel_bar", "app_toggle_section", "app_update_goc_table_ui",
))

def __getattr__(name):
    if name == "DEFAULT_LETTER_DIR":
        return get_default_letter_dir()
    if name in _APP_HELPER_EXPORTS:
        from modules import hmi_app_helpers as _ah
        val = getattr(_ah, name)
        globals()[name] = val
        return val
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
