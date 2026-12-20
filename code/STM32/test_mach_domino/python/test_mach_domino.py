# -*- coding: utf-8 -*-
"""Giao diện Test Mạch Domino 38 Chân — robot6dof_shield (STM32H723ZGT6).

Thiết kế tối giản, trực quan, dễ dùng nhất để kiểm tra bo mạch mới hàn xong
chỉ với NGUỒN 5V + ĐỒNG HỒ ĐO (ASCII UART @ 115200 bps 8N1 trên USART1 PA9/PA10).

Chạy trực tiếp:
    python -B test_mach_domino.py
"""

from __future__ import annotations

import os
import queue
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

# ======================================================================
# Chuẩn màu ISA-101 Light Theme (0 mã màu bị cấm)
# ======================================================================
CLR_BG_APP = "#f1f5f9"
CLR_BG_SURFACE = "#f8fafc"
CLR_BG_CARD = "#ffffff"
CLR_BG_BTN = "#e2e8f0"
CLR_BG_BTN_HOVER = "#cbd5e1"
CLR_BORDER = "#cbd5e1"
CLR_BORDER_CTRL = "#94a3b8"
CLR_TEXT = "#0f172a"
CLR_TEXT_SEC = "#334155"
CLR_TEXT_MUTED = "#475569"
CLR_OFF_GRAY = "#4b5563"
CLR_ACCENT = "#0369a1"
CLR_ACCENT_DARK = "#075985"
CLR_ACCENT_SOFT = "#e0f2fe"
CLR_TEAL = "#0f766e"
CLR_TEAL_DARK = "#115e59"
CLR_GREEN = "#15803d"
CLR_GREEN_DARK = "#166534"
CLR_GREEN_SOFT = "#dcfce7"
CLR_GREEN_BG = "#f0fdf4"
CLR_AMBER = "#b45309"
CLR_AMBER_SOFT = "#fef3c7"
CLR_AMBER_BG = "#fffbeb"
CLR_RED = "#dc2626"
CLR_RED_DARK = "#b91c1c"
CLR_RED_SOFT = "#fee2e2"
CLR_RED_BG = "#fef2f2"

FONT_TITLE = ("Segoe UI", 10, "bold")
FONT_SEC = ("Segoe UI", 9, "bold")
FONT_BODY = ("Segoe UI", 9)
FONT_BODY_B = ("Segoe UI", 9, "bold")
FONT_CAP = ("Segoe UI", 8)
FONT_CAP_B = ("Segoe UI", 8, "bold")
FONT_MONO = ("Consolas", 9, "bold")
FONT_MONO_SM = ("Consolas", 8, "bold")

DEFAULT_BAUD = 115200
BAUD_CHOICES = ("115200", "230400", "460800")
PERIOD_CHOICES = ("500", "1000", "2000")
PUPD_CHOICES = ("NONE", "UP", "DOWN")
PUPD_UI_MAP: tuple[tuple[str, str], ...] = (
    ("Tắt (Thả nổi)", "NONE"),
    ("Kéo lên 3.3V", "UP"),
    ("Kéo xuống 0V", "DOWN"),
)
PUPD_UI_CHOICES: tuple[str, ...] = tuple(lbl for lbl, _ in PUPD_UI_MAP)
PUPD_LABEL_TO_CODE: dict[str, str] = {lbl: code for lbl, code in PUPD_UI_MAP}
PUPD_CODE_TO_LABEL: dict[str, str] = {code: lbl for lbl, code in PUPD_UI_MAP}
MCU_MODE_VI: dict[str, str] = {
    "IDLE": "Chờ lệnh",
    "STOP": "Đang dừng",
    "MANUAL": "Tự do",
    "ISO": "Bật 1 chân",
    "BLINK": "Nháy 1 chân",
    "BLINKALL": "Nháy 19 chân",
    "WALK": "Chạy đuổi",
}

# ======================================================================
# Bản đồ chính xác 38 chân Domino (19 OUTPUT + 19 INPUT)
# ======================================================================
# 19 OUTPUT:
#   0..5  : STEP1..6 -> PE9(J1.4), PB4(J2.4), PD12(J3.4), PA0(J4.4), PC6(J5.4), PE5(J6.4)
#   6..11 : DIR1..6  -> PD0(J1.3), PD1(J2.3), PD3(J3.3),  PD4(J4.3), PD5(J5.3), PD6(J6.3)
#   12..17: ENA1..6  -> PE2(J1.1), PE6(J2.1), PE7(J3.1),  PE8(J4.1), PE10(J5.1), PE12(J6.1)
#   18    : BRAKE    -> PB14(J_BRK1.2 + LED_BRK1)
OUTPUT_PINS: tuple[dict, ...] = (
    {"idx": 0, "sig": "STEP1", "short": "ST", "domino": "J1.4", "mcu": "PE9", "axis": 1, "col": 4},
    {"idx": 1, "sig": "STEP2", "short": "ST", "domino": "J2.4", "mcu": "PB4", "axis": 2, "col": 4},
    {"idx": 2, "sig": "STEP3", "short": "ST", "domino": "J3.4", "mcu": "PD12", "axis": 3, "col": 4},
    {"idx": 3, "sig": "STEP4", "short": "ST", "domino": "J4.4", "mcu": "PA0", "axis": 4, "col": 4},
    {"idx": 4, "sig": "STEP5", "short": "ST", "domino": "J5.4", "mcu": "PC6", "axis": 5, "col": 4},
    {"idx": 5, "sig": "STEP6", "short": "ST", "domino": "J6.4", "mcu": "PE5", "axis": 6, "col": 4},
    {"idx": 6, "sig": "DIR1", "short": "DR", "domino": "J1.3", "mcu": "PD0", "axis": 1, "col": 3},
    {"idx": 7, "sig": "DIR2", "short": "DR", "domino": "J2.3", "mcu": "PD1", "axis": 2, "col": 3},
    {"idx": 8, "sig": "DIR3", "short": "DR", "domino": "J3.3", "mcu": "PD3", "axis": 3, "col": 3},
    {"idx": 9, "sig": "DIR4", "short": "DR", "domino": "J4.3", "mcu": "PD4", "axis": 4, "col": 3},
    {"idx": 10, "sig": "DIR5", "short": "DR", "domino": "J5.3", "mcu": "PD5", "axis": 5, "col": 3},
    {"idx": 11, "sig": "DIR6", "short": "DR", "domino": "J6.3", "mcu": "PD6", "axis": 6, "col": 3},
    {"idx": 12, "sig": "ENA1", "short": "EN", "domino": "J1.1", "mcu": "PE2", "axis": 1, "col": 1},
    {"idx": 13, "sig": "ENA2", "short": "EN", "domino": "J2.1", "mcu": "PE6", "axis": 2, "col": 1},
    {"idx": 14, "sig": "ENA3", "short": "EN", "domino": "J3.1", "mcu": "PE7", "axis": 3, "col": 1},
    {"idx": 15, "sig": "ENA4", "short": "EN", "domino": "J4.1", "mcu": "PE8", "axis": 4, "col": 1},
    {"idx": 16, "sig": "ENA5", "short": "EN", "domino": "J5.1", "mcu": "PE10", "axis": 5, "col": 1},
    {"idx": 17, "sig": "ENA6", "short": "EN", "domino": "J6.1", "mcu": "PE12", "axis": 6, "col": 1},
    {"idx": 18, "sig": "BRAKE", "short": "BRK", "domino": "J_BRK1.2", "mcu": "PB14", "axis": 0, "col": 0},
)

# 19 INPUT:
#   0..5  : ALM1..6     -> PF2(J1.2), PF3(J2.2), PF4(J3.2), PF5(J4.2), PE13(J5.2), PE14(J6.2)
#   6..17 : ENC1A..6B   -> PA8(J1.5), PE11(J1.6), PA15(J2.5), PB3(J2.6), PA6(J3.5), PA7(J3.6),
#                          PB6(J4.5), PB7(J4.6), PF0(J5.5), PF1(J5.6), PF11(J6.5), PF12(J6.6)
#   18    : ESTOP       -> PC0(J_ESTOP1.1)
INPUT_PINS: tuple[dict, ...] = (
    {"idx": 0, "sig": "ALM1", "short": "AL", "domino": "J1.2", "mcu": "PF2", "axis": 1, "col": 2},
    {"idx": 1, "sig": "ALM2", "short": "AL", "domino": "J2.2", "mcu": "PF3", "axis": 2, "col": 2},
    {"idx": 2, "sig": "ALM3", "short": "AL", "domino": "J3.2", "mcu": "PF4", "axis": 3, "col": 2},
    {"idx": 3, "sig": "ALM4", "short": "AL", "domino": "J4.2", "mcu": "PF5", "axis": 4, "col": 2},
    {"idx": 4, "sig": "ALM5", "short": "AL", "domino": "J5.2", "mcu": "PE13", "axis": 5, "col": 2},
    {"idx": 5, "sig": "ALM6", "short": "AL", "domino": "J6.2", "mcu": "PE14", "axis": 6, "col": 2},
    {"idx": 6, "sig": "ENC1A", "short": "A+", "domino": "J1.5", "mcu": "PA8", "axis": 1, "col": 5},
    {"idx": 7, "sig": "ENC1B", "short": "B+", "domino": "J1.6", "mcu": "PE11", "axis": 1, "col": 6},
    {"idx": 8, "sig": "ENC2A", "short": "A+", "domino": "J2.5", "mcu": "PA15", "axis": 2, "col": 5},
    {"idx": 9, "sig": "ENC2B", "short": "B+", "domino": "J2.6", "mcu": "PB3", "axis": 2, "col": 6},
    {"idx": 10, "sig": "ENC3A", "short": "A+", "domino": "J3.5", "mcu": "PA6", "axis": 3, "col": 5},
    {"idx": 11, "sig": "ENC3B", "short": "B+", "domino": "J3.6", "mcu": "PA7", "axis": 3, "col": 6},
    {"idx": 12, "sig": "ENC4A", "short": "A+", "domino": "J4.5", "mcu": "PB6", "axis": 4, "col": 5},
    {"idx": 13, "sig": "ENC4B", "short": "B+", "domino": "J4.6", "mcu": "PB7", "axis": 4, "col": 6},
    {"idx": 14, "sig": "ENC5A", "short": "A+", "domino": "J5.5", "mcu": "PF0", "axis": 5, "col": 5},
    {"idx": 15, "sig": "ENC5B", "short": "B+", "domino": "J5.6", "mcu": "PF1", "axis": 5, "col": 6},
    {"idx": 16, "sig": "ENC6A", "short": "A+", "domino": "J6.5", "mcu": "PF11", "axis": 6, "col": 5},
    {"idx": 17, "sig": "ENC6B", "short": "B+", "domino": "J6.6", "mcu": "PF12", "axis": 6, "col": 6},
    {"idx": 18, "sig": "ESTOP", "short": "ESTOP", "domino": "J_ESTOP1.1", "mcu": "PC0", "axis": 0, "col": 0},
)

NUM_OUTPUTS = len(OUTPUT_PINS)  # 19
NUM_INPUTS = len(INPUT_PINS)    # 19
ALL_OUT_MASK = (1 << NUM_OUTPUTS) - 1  # 0x7FFFF


def format_pin_label(pin: dict) -> str:
    return f"{pin['domino']} {pin['short']} [{pin['mcu']}]"


# ======================================================================
# Bộ giải mã & định dạng giao thức ASCII DOMINO_TEST
# ======================================================================
def parse_state_line(line: str) -> dict | None:
    """Giải mã dòng telemetry 20Hz từ STM32:
    STATE <out_hex5> <in_hex5> <mode_str> <active_idx> <uptime_ms> <c0>,<c1>,...,<c18>
    """
    txt = str(line or "").strip()
    if not txt.startswith("STATE "):
        return None
    parts = txt.split()
    if len(parts) < 7:
        return None
    try:
        out_mask = int(parts[1], 16) & ALL_OUT_MASK
        in_mask = int(parts[2], 16) & ALL_OUT_MASK
        mode_str = str(parts[3]).upper()
        active_idx = int(parts[4])
        uptime_ms = int(parts[5])
        raw_cnts = parts[6].split(",")
        counts = [0] * NUM_INPUTS
        for i in range(min(NUM_INPUTS, len(raw_cnts))):
            counts[i] = int(raw_cnts[i])
        return {
            "out_mask": out_mask,
            "in_mask": in_mask,
            "mode_str": mode_str,
            "active_idx": active_idx,
            "uptime_ms": uptime_ms,
            "counts": tuple(counts),
        }
    except (ValueError, IndexError):
        return None


def parse_diag_in_line(line: str) -> dict | None:
    """Giải mã: DIAG_IN <np_hex5> <up_hex5> <dn_hex5>"""
    parts = str(line or "").strip().split()
    if len(parts) < 4 or parts[0].upper() != "DIAG_IN":
        return None
    try:
        return {
            "np": int(parts[1], 16) & ALL_OUT_MASK,
            "up": int(parts[2], 16) & ALL_OUT_MASK,
            "dn": int(parts[3], 16) & ALL_OUT_MASK,
        }
    except ValueError:
        return None


def _parse_diag_pair_field(token: str, kind: str) -> dict:
    """Giải mã trường o2o/o2i dạng 'NONE', 'O0-O1,O2-O3,+5', 'O0-I2' hoặc bitmask hex."""
    raw = str(token or "").strip()
    up = raw.upper()
    if not up or up == "NONE":
        return {"raw": "NONE", "pairs": (), "overflow": 0, "mask": 0}
    if ("-" in up) or ("," in up) or up.startswith(("O", "I", "+")):
        pairs: list[tuple[int, int]] = []
        overflow = 0
        mask = 0
        for item in up.split(","):
            item = item.strip()
            if not item:
                continue
            if item.startswith("+"):
                try:
                    overflow += int(item[1:])
                except ValueError:
                    pass
                continue
            if "-" in item:
                left_s, right_s = item.split("-", 1)
                try:
                    a = int(left_s.lstrip("OI"))
                    b = int(right_s.lstrip("OI"))
                except ValueError:
                    continue
                if kind == "o2o" and 0 <= a < NUM_OUTPUTS and 0 <= b < NUM_OUTPUTS:
                    pairs.append((a, b))
                    mask |= (1 << a) | (1 << b)
                elif kind == "o2i" and 0 <= a < NUM_OUTPUTS and 0 <= b < NUM_INPUTS:
                    pairs.append((a, b))
                    mask |= (1 << a)
        return {"raw": raw, "pairs": tuple(pairs), "overflow": overflow, "mask": mask}
    # Dự phòng tương thích bitmask hex (vd '00000' hoặc '00003')
    m = int(up, 16) & ALL_OUT_MASK
    return {"raw": raw, "pairs": (), "overflow": 0, "mask": m}


def parse_diag_out_line(line: str) -> dict | None:
    """Giải mã: DIAG_OUT <stuck_lo> <stuck_hi> <base_np> <o2o_csv_or_NONE> <o2i_csv_or_NONE>"""
    parts = str(line or "").strip().split()
    if len(parts) < 6 or parts[0].upper() != "DIAG_OUT":
        return None
    try:
        o2o_info = _parse_diag_pair_field(parts[4], "o2o")
        o2i_info = _parse_diag_pair_field(parts[5], "o2i")
        return {
            "stuck_lo": int(parts[1], 16) & ALL_OUT_MASK,
            "stuck_hi": int(parts[2], 16) & ALL_OUT_MASK,
            "base_np": int(parts[3], 16) & ALL_OUT_MASK,
            "o2o": int(o2o_info["mask"]),
            "o2i": int(o2i_info["mask"]),
            "o2o_pairs": o2o_info["pairs"],
            "o2o_overflow": int(o2o_info["overflow"]),
            "o2o_raw": str(o2o_info["raw"]),
            "o2i_pairs": o2i_info["pairs"],
            "o2i_overflow": int(o2i_info["overflow"]),
            "o2i_raw": str(o2i_info["raw"]),
        }
    except ValueError:
        return None


def parse_diag_end_line(line: str) -> dict | None:
    """Giải mã: DIAG_END <status> [extra...]"""
    parts = str(line or "").strip().split()
    if len(parts) < 2 or parts[0].upper() != "DIAG_END":
        return None
    return {"status": parts[1].upper(), "detail": " ".join(parts[2:])}


def parse_mcu_line(line: str) -> tuple[str, object]:
    """Phân loại một dòng phản hồi từ STM32 -> ('state'|'pong'|'diag_*'|'ok'|'err'|'info', payload)."""
    txt = str(line or "").strip()
    if not txt:
        return ("empty", "")
    if txt.startswith("STATE "):
        parsed = parse_state_line(txt)
        if parsed is not None:
            return ("state", parsed)
    if txt.startswith("DIAG_IN "):
        parsed = parse_diag_in_line(txt)
        if parsed is not None:
            return ("diag_in", parsed)
    if txt.startswith("DIAG_OUT "):
        parsed = parse_diag_out_line(txt)
        if parsed is not None:
            return ("diag_out", parsed)
    if txt.startswith("DIAG_END"):
        parsed = parse_diag_end_line(txt)
        if parsed is not None:
            return ("diag_end", parsed)
    if txt.startswith("DIAG_"):
        return ("diag_extra", txt)
    if txt.startswith("PONG"):
        return ("pong", txt)
    if txt.startswith("OK"):
        return ("ok", txt)
    if txt.startswith("ERR") or txt.startswith("ERROR") or txt.startswith("NACK"):
        return ("err", txt)
    return ("info", txt)


def _mask_to_pin_labels(mask: int, pins: tuple[dict, ...], indices=None) -> list[str]:
    idxs = range(len(pins)) if indices is None else indices
    return [format_pin_label(pins[i]) for i in idxs if (mask >> i) & 1]


def analyze_diag_report(diag_in: dict | None, diag_out: dict | None, diag_end: dict | None, extra_lines: list[str] | None = None) -> dict:
    """Phân tích vật lý gói chẩn đoán DIAG (v1.1) theo đúng sơ đồ mạch robot6dof_shield."""
    findings: list[tuple[str, str]] = []  # (level: 'ok'|'warn'|'err'|'info', text)
    has_err = False
    has_warn = False
    power_5v_on = None

    if isinstance(diag_in, dict):
        np_m = int(diag_in["np"])
        up_m = int(diag_in["up"])
        dn_m = int(diag_in["dn"])

        # 1. Nguồn +5V đánh giá trên 18 chân ALM1..6 & ENC1A..6B (bit 0..17)
        mask18 = 0x3FFFF
        ones_np_18 = bin(np_m & mask18).count("1")
        ones_dn_18 = bin(dn_m & mask18).count("1")
        if ones_np_18 <= 3 and ones_dn_18 <= 3:
            power_5v_on = False
            has_warn = True
            findings.append((
                "warn",
                f"Nguồn +5V: ĐANG TẮT hoặc chưa cấp 5V (chỉ {ones_np_18}/18 chân ALM/ENC ở mức HIGH khi NOPULL).",
            ))
        elif ones_np_18 >= 15:
            power_5v_on = True
            findings.append((
                "ok",
                f"Nguồn +5V: ĐANG BẬT ổn định ({ones_np_18}/18 chân ALM/ENC ở mức HIGH qua U5/U6/U7).",
            ))
        else:
            power_5v_on = True
            has_warn = True
            findings.append((
                "warn",
                f"Nguồn +5V / Cụm U5-U6-U7 bất thường: chỉ {ones_np_18}/18 chân ALM/ENC ở mức HIGH.",
            ))

        # 2. Hở mối hàn (thả nổi: up=1 & dn=0) và chạm cứng GND / 3V3 trên 18 chân Input (0..17)
        floating_in: list[str] = []
        stuck_gnd_in: list[str] = []
        stuck_3v3_in: list[str] = []
        for i in range(18):
            up_b = (up_m >> i) & 1
            dn_b = (dn_m >> i) & 1
            lbl = format_pin_label(INPUT_PINS[i])
            if up_b == 1 and dn_b == 0:
                floating_in.append(lbl)
            elif up_b == 0 and dn_b == 0 and power_5v_on:
                stuck_gnd_in.append(lbl)
            elif up_b == 1 and dn_b == 1 and (power_5v_on is False):
                stuck_3v3_in.append(lbl)

        if floating_in:
            has_err = True
            findings.append(("err", f"HỞ MỐI HÀN / THẢ NỔI chân U5/U6/U7 ({len(floating_in)} chân): {', '.join(floating_in)}"))
        else:
            findings.append(("ok", "18 chân Input (ALM1..6, ENC1A..6B): KHÔNG phát hiện chân hở mối hàn (thả nổi)."))

        if stuck_gnd_in:
            has_err = True
            findings.append(("err", f"Input KẸT GND khi 5V BẬT ({len(stuck_gnd_in)} chân): {', '.join(stuck_gnd_in)}"))
        if stuck_3v3_in:
            has_err = True
            findings.append(("err", f"Input KẸT +3.3V khi 5V TẮT ({len(stuck_3v3_in)} chân): {', '.join(stuck_3v3_in)}"))

        # 3. Kiểm tra R_PD_ESTOP1 (10k xuống GND) trên PC0 (bit 18)
        np_e = (np_m >> 18) & 1
        up_e = (up_m >> 18) & 1
        dn_e = (dn_m >> 18) & 1
        if np_e == 0 and up_e == 0 and dn_e == 0:
            findings.append(("ok", "R_PD_ESTOP1 (10k xuống GND trên PC0): ĐẠT (kéo chắc 0V ngay cả khi bật Pull-Up nội)."))
        elif up_e == 1 and dn_e == 0:
            has_err = True
            findings.append(("err", "R_PD_ESTOP1 (10k trên PC0): NGHI HỞ/THIẾU ĐIỆN TRỞ (PC0 thả nổi theo Pull-Up nội)!"))
        elif np_e == 1 and up_e == 1 and dn_e == 1:
            findings.append((
                "ok",
                "J_ESTOP1 [PC0]: Đang nối mạch kín +5V (HIGH ổn định — tháo jumper J_ESTOP1 nếu muốn kiểm tra R_PD_ESTOP1 10k).",
            ))
        else:
            has_warn = True
            findings.append(("warn", f"J_ESTOP1 [PC0]: trạng thái lạ (np={np_e}, up={up_e}, dn={dn_e})."))

    if isinstance(diag_out, dict):
        s_lo = int(diag_out["stuck_lo"])
        s_hi = int(diag_out["stuck_hi"])
        b_np = int(diag_out["base_np"])
        o2o = int(diag_out.get("o2o", 0))
        o2i = int(diag_out.get("o2i", 0))
        o2o_pairs = tuple(diag_out.get("o2o_pairs", ()))
        o2o_ov = int(diag_out.get("o2o_overflow", 0))
        o2i_pairs = tuple(diag_out.get("o2i_pairs", ()))
        o2i_ov = int(diag_out.get("o2i_overflow", 0))

        # 4. Kiểm tra kẹt LOW/HIGH & chạm chập Output (hỗ trợ cả danh sách cặp Oa-Ob/Oi-Ik lẫn bitmask)
        lo_pins = _mask_to_pin_labels(s_lo, OUTPUT_PINS)
        hi_pins = _mask_to_pin_labels(s_hi, OUTPUT_PINS)

        if lo_pins:
            has_err = True
            findings.append(("err", f"OUTPUT KẸT 0V / CHẠM GND ({len(lo_pins)} chân): {', '.join(lo_pins)}"))
        if hi_pins:
            has_err = True
            findings.append(("err", f"OUTPUT KẸT HIGH / CHẠM +3.3V ({len(hi_pins)} chân): {', '.join(hi_pins)}"))
        if not lo_pins and not hi_pins:
            findings.append(("ok", "19 chân OUTPUT (STEP/DIR/ENA/BRK): Không kẹt GND, không kẹt +3.3V."))

        has_o2o = bool(o2o_pairs or o2o_ov or o2o)
        has_o2i = bool(o2i_pairs or o2i_ov or o2i)
        if o2o_pairs:
            has_err = True
            pair_strs = [f"{format_pin_label(OUTPUT_PINS[a])} ↔ {format_pin_label(OUTPUT_PINS[b])}" for a, b in o2o_pairs]
            extra_s = f" (+{o2o_ov} cặp nữa)" if o2o_ov > 0 else ""
            findings.append((
                "err",
                f"CHẠM CHẬP THIẾC OUTPUT ↔ OUTPUT ({len(o2o_pairs) + o2o_ov} cặp): {'; '.join(pair_strs)}{extra_s}",
            ))
        elif o2o or o2o_ov:
            has_err = True
            o2o_pins = _mask_to_pin_labels(o2o, OUTPUT_PINS)
            findings.append(("err", f"CHẠM CHẬP THIẾC OUTPUT ↔ OUTPUT ({len(o2o_pins)} chân): {', '.join(o2o_pins)}"))

        if o2i_pairs:
            has_err = True
            pair_strs = [f"{format_pin_label(OUTPUT_PINS[a])} ↔ {format_pin_label(INPUT_PINS[b])}" for a, b in o2i_pairs]
            extra_s = f" (+{o2i_ov} cặp nữa)" if o2i_ov > 0 else ""
            findings.append((
                "err",
                f"CHẠM CHẬP THIẾC OUTPUT ↔ INPUT ({len(o2i_pairs) + o2i_ov} cặp): {'; '.join(pair_strs)}{extra_s}",
            ))
        elif o2i or o2i_ov:
            has_err = True
            o2i_pins = _mask_to_pin_labels(o2i, OUTPUT_PINS)
            findings.append(("err", f"CHẠM CHẬP THIẾC OUTPUT ↔ INPUT ({len(o2i_pins)} chân): {', '.join(o2i_pins)}"))

        if not has_o2o and not has_o2i:
            findings.append(("ok", "Kiểm tra chạm chập chéo Output↔Output & Output↔Input: SẠCH (0 cặp chạm)."))

        # 5. Kiểm tra điện trở kéo lên 10k của ENA1..6 (bits 12..17 trong base_np)
        ena_ok = [i for i in range(12, 18) if (b_np >> i) & 1]
        ena_missing = [format_pin_label(OUTPUT_PINS[i]) for i in range(12, 18) if not ((b_np >> i) & 1)]
        if len(ena_ok) == 6:
            findings.append(("ok", "Điện trở kéo lên ENA1..6 (10k): ĐẠT 6/6 chân (base_np HIGH)."))
        else:
            has_warn = True
            findings.append((
                "warn",
                f"ENA pull-up 10k chưa lên HIGH ở {len(ena_missing)}/6 chân (kiểm tra 3V3/5V hoặc R_PU_ENA): {', '.join(ena_missing)}",
            ))

    for ex in (extra_lines or ()):
        findings.append(("info", f"Chi tiết MCU: {ex}"))

    mcu_status = str((diag_end or {}).get("status", "DONE")).upper()
    if mcu_status in ("FAIL", "ERROR", "ERR"):
        has_err = True
    elif mcu_status in ("WARN", "WARNING"):
        has_warn = True

    verdict = "FAIL" if has_err else ("WARN" if has_warn else "PASS")
    verdict_vi = (
        "PHÁT HIỆN LỖI PHẦN CỨNG — XEM CHI TIẾT BÊN DƯỚI"
        if verdict == "FAIL"
        else ("CẢNH BÁO (KIỂM TRA NGUỒN +5V / PULL-UP)" if verdict == "WARN" else "ĐẠT 100% — BO MẠCH SẠCH CHẠM CHẬP & ĐỦ KẾT NỐI")
    )
    return {
        "verdict": verdict,
        "verdict_vi": verdict_vi,
        "mcu_status": mcu_status,
        "power_5v_on": power_5v_on,
        "findings": findings,
    }


def format_cmd_out(idx: int, level: int) -> str:
    return f"OUT {int(idx)} {1 if level else 0}"


def format_cmd_iso(idx: int) -> str:
    return f"ISO {int(idx)}"


def format_cmd_mask(mask: int) -> str:
    return f"MASK {int(mask) & ALL_OUT_MASK:05X}"


def format_cmd_blink(idx: int, period_ms: int) -> str:
    return f"BLINK {int(idx)} {max(100, int(period_ms))}"


def format_cmd_blinkall(period_ms: int) -> str:
    return f"BLINKALL {max(100, int(period_ms))}"


def format_cmd_walk(step_ms: int) -> str:
    return f"WALK {max(100, int(step_ms))}"


def format_cmd_pupd(mode: str) -> str:
    m = str(mode or "NONE").strip().upper()
    if m not in ("NONE", "UP", "DOWN"):
        m = "NONE"
    return f"PUPD {m}"


# ======================================================================
# Bộ theo dõi trạng thái Input PASS & Phát hiện chạm chập (>=2 chân đảo cùng lúc)
# ======================================================================
class InputBringupTracker:
    """Theo dõi mức 0/1 từng chân Input, đánh dấu PASS và phát hiện chạm chập mối hàn."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.has_baseline: bool = False
        self.last_in_mask: int = 0
        self.seen_low: list[bool] = [False] * NUM_INPUTS
        self.seen_high: list[bool] = [False] * NUM_INPUTS
        self.passed: list[bool] = [False] * NUM_INPUTS
        self.counts: list[int] = [0] * NUM_INPUTS
        self.short_suspects: set[int] = set()
        self.last_short_pins: tuple[int, ...] = ()
        self._ignore_short_until: float = 0.0

    def suppress_short_check(self, duration_s: float = 0.45) -> None:
        """Tạm bỏ kiểm tra chạm chập ngắn hạn khi vừa đổi PUPD (chân thả nổi đổi mức cùng lúc)."""
        self._ignore_short_until = max(self._ignore_short_until, time.monotonic() + float(duration_s))

    def clear_short_alert(self) -> None:
        self.short_suspects.clear()
        self.last_short_pins = ()

    @property
    def passed_count(self) -> int:
        return sum(1 for ok in self.passed if ok)

    def update(self, in_mask: int, counts: tuple[int, ...] | list[int], now_s: float | None = None) -> dict:
        now = time.monotonic() if now_s is None else float(now_s)
        mask = int(in_mask) & ALL_OUT_MASK
        newly_passed: list[int] = []
        short_detected_pins: list[int] = []
        power_5v_event: dict | None = None

        if self.has_baseline:
            changed = self.last_in_mask ^ mask
            changed_pins = [i for i in range(NUM_INPUTS) if (changed >> i) & 1]
            if len(changed_pins) >= 8 and now >= self._ignore_short_until:
                # Bật/Tắt nguồn +5V làm 8..18 chân ALM/ENC đổi mức cùng lúc -> KHÔNG khóa đỏ short_suspects!
                went_high = sum(1 for i in changed_pins if (mask >> i) & 1)
                went_low = len(changed_pins) - went_high
                direction = "ON" if went_high >= went_low else "OFF"
                power_5v_event = {
                    "direction": direction,
                    "count": len(changed_pins),
                    "went_high": went_high,
                    "went_low": went_low,
                }
                self.short_suspects.clear()
                self.last_short_pins = ()
                # Cập nhật lại mốc baseline cho các chân chưa PASS để không chấm PASS nhầm do bật/tắt 5V
                for i in range(NUM_INPUTS):
                    bit = (mask >> i) & 1
                    if i < len(counts):
                        self.counts[i] = int(counts[i])
                    if not self.passed[i]:
                        self.seen_low[i] = (bit == 0)
                        self.seen_high[i] = (bit == 1)
                self.last_in_mask = mask
                return {
                    "newly_passed": (),
                    "short_pins": (),
                    "power_5v_event": power_5v_event,
                    "passed_count": self.passed_count,
                }
            if 2 <= len(changed_pins) <= 7 and now >= self._ignore_short_until:
                short_detected_pins = changed_pins
                self.short_suspects.update(changed_pins)
                self.last_short_pins = tuple(changed_pins)
        else:
            self.has_baseline = True

        for i in range(NUM_INPUTS):
            bit = (mask >> i) & 1
            if i < len(counts):
                self.counts[i] = int(counts[i])
            if i in short_detected_pins:
                # Không đánh dấu PASS cho chân vừa bị nghi chạm chập cùng lúc
                continue
            if bit == 0:
                self.seen_low[i] = True
            else:
                self.seen_high[i] = True
            if (not self.passed[i]) and (i not in self.short_suspects) and self.seen_low[i] and self.seen_high[i]:
                self.passed[i] = True
                newly_passed.append(i)

        self.last_in_mask = mask
        return {
            "newly_passed": tuple(newly_passed),
            "short_pins": tuple(short_detected_pins),
            "power_5v_event": None,
            "passed_count": self.passed_count,
        }


# ======================================================================
# Luồng Serial ASCII không nghẽn luồng giao diện
# ======================================================================
_SERIAL_MOD = None
_LIST_PORTS_MOD = None


def _get_serial_module():
    global _SERIAL_MOD
    if _SERIAL_MOD is None:
        import serial as _ser
        _SERIAL_MOD = _ser
    return _SERIAL_MOD


def _get_list_ports_module():
    global _LIST_PORTS_MOD
    if _LIST_PORTS_MOD is None:
        from serial.tools import list_ports as _lp
        _LIST_PORTS_MOD = _lp
    return _LIST_PORTS_MOD


class AsciiSerialLink:
    """Quản lý kết nối UART ASCII 115200 8N1 trên luồng nền, đẩy dòng về queue.Queue."""

    def __init__(self, event_queue: queue.Queue, *, serial_factory=None) -> None:
        self.events = event_queue
        self._serial_factory = serial_factory
        self._lock = threading.Lock()
        self._ser = None
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None
        self.port_name: str = ""
        self.baudrate: int = DEFAULT_BAUD

    @property
    def is_open(self) -> bool:
        with self._lock:
            return self._ser is not None and bool(getattr(self._ser, "is_open", True))

    def open(self, port: str, baudrate: int = DEFAULT_BAUD) -> None:
        self.close()
        if self._serial_factory is not None:
            ser = self._serial_factory(port, int(baudrate), timeout=0.05)
        else:
            serial_mod = _get_serial_module()
            ser = serial_mod.Serial(
                port=str(port),
                baudrate=int(baudrate),
                bytesize=8,
                parity="N",
                stopbits=1,
                timeout=0.05,
                write_timeout=0.25,
            )
            try:
                ser.reset_input_buffer()
            except Exception:
                pass
        with self._lock:
            self._ser = ser
            self.port_name = str(port)
            self.baudrate = int(baudrate)
            self._stop_evt.clear()
        self._thread = threading.Thread(target=self._reader_loop, name="DominoSerialRx", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop_evt.set()
        with self._lock:
            ser = self._ser
            self._ser = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        th = self._thread
        self._thread = None
        if th is not None and th.is_alive() and th is not threading.current_thread():
            try:
                th.join(timeout=0.35)
            except Exception:
                pass

    def send_line(self, cmd: str) -> bool:
        raw = (str(cmd).strip() + "\n").encode("ascii", errors="ignore")
        with self._lock:
            ser = self._ser
            if ser is None:
                return False
            try:
                ser.write(raw)
                if hasattr(ser, "flush"):
                    ser.flush()
                return True
            except Exception as exc:
                self.events.put(("disconnect", f"Lỗi ghi UART: {exc}", time.monotonic()))
                return False

    def _reader_loop(self) -> None:
        buf = bytearray()
        while not self._stop_evt.is_set():
            with self._lock:
                ser = self._ser
            if ser is None:
                break
            try:
                waiting = getattr(ser, "in_waiting", 0)
                n_read = max(1, min(4096, int(waiting))) if waiting else 1
                chunk = ser.read(n_read)
            except Exception as exc:
                if not self._stop_evt.is_set():
                    self.events.put(("disconnect", f"Mất kết nối COM: {exc}", time.monotonic()))
                break
            if not chunk:
                continue
            buf.extend(chunk)
            while b"\n" in buf:
                nl = buf.index(b"\n")
                raw_line = bytes(buf[:nl]).rstrip(b"\r")
                del buf[: nl + 1]
                if not raw_line:
                    continue
                try:
                    line = raw_line.decode("ascii", errors="replace").strip()
                except Exception:
                    continue
                if line:
                    self.events.put(("line", line, time.monotonic()))
            if len(buf) > 4096:
                buf.clear()


# ======================================================================
# Giao diện chính Test Mạch Domino 38 Chân
# ======================================================================
class DominoTestApp:
    """Giao diện trực quan kiểm tra 38 chân Domino bo mạch robot6dof_shield."""

    def __init__(self, root: tk.Tk | tk.Toplevel, *, serial_factory=None, auto_scan: bool = True) -> None:
        self.root = root
        self.root.title("Test Mạch Domino 38 Chân — robot6dof_shield (STM32H723 · 5V + Đồng Hồ Đo)")
        self.root.configure(bg=CLR_BG_APP)
        self.root.minsize(1160, 640)

        self.events: queue.Queue = queue.Queue()
        self.link = AsciiSerialLink(self.events, serial_factory=serial_factory)
        self.tracker = InputBringupTracker()

        self.connected: bool = False
        self.out_mask: int = 0
        self.in_mask: int = 0
        self.mcu_mode: str = "IDLE"
        self.mcu_active_idx: int = -1
        self.mcu_uptime_ms: int = 0
        self.last_pong_ts: float = 0.0
        self.last_ping_tx_ts: float = 0.0
        self.last_state_ts: float = 0.0
        self._poll_after_id = None
        self._flash_proc = None
        self.out_tested: set[int] = set()
        self._diag_in_buf: dict | None = None
        self._diag_out_buf: dict | None = None
        self._diag_extra_lines: list[str] = []
        self.last_diag_report: dict | None = None
        self._diag_win: tk.Toplevel | None = None
        self.show_diag_popup: bool = True

        # Tk Variables
        self.port_var = tk.StringVar(master=root, value="")
        self.baud_var = tk.StringVar(master=root, value=str(DEFAULT_BAUD))
        self.ping_status_var = tk.StringVar(master=root, value="CHƯA KẾT NỐI")
        self.out_click_mode_var = tk.StringVar(master=root, value="TOGGLE")  # TOGGLE | ISO | BLINK
        self.period_ms_var = tk.StringVar(master=root, value="1000")
        self.pupd_var = tk.StringVar(master=root, value=PUPD_CODE_TO_LABEL["NONE"])
        self.pass_progress_var = tk.StringVar(master=root, value="Đã đạt: 0 / 19 chân vào")
        self.mcu_status_var = tk.StringVar(master=root, value="MCU: Chưa kết nối · Bật 0/19")
        self.short_alert_var = tk.StringVar(master=root, value="An toàn: Chưa phát hiện chạm chập chân vào")
        self.show_state_log_var = tk.BooleanVar(master=root, value=False)

        # Widget registries for fast O(1) dirty updates
        self.out_buttons: dict[int, tk.Button] = {}
        self.in_cells: dict[int, dict[str, tk.Widget]] = {}
        self._rendered_out_state: dict[int, tuple] = {}
        self._rendered_in_state: dict[int, tuple] = {}
        self._port_map: dict[str, str] = {}

        self._configure_styles()
        self._build_ui()
        self._refresh_all_outputs_ui(force=True)
        self._refresh_all_inputs_ui(force=True)
        self._sync_connection_ui(False)

        self.root.bind("<Escape>", lambda _e=None: self.cmd_stop_all(), add="+")
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

        if auto_scan:
            self.scan_ports(silent=True)

        self._poll_after_id = self.root.after(40, self._poll_loop)

    # ------------------------------------------------------------------
    # Styles ISA-101 Light
    # ------------------------------------------------------------------
    def _configure_styles(self) -> None:
        style = ttk.Style(self.root)
        try:
            if "clam" in style.theme_names():
                style.theme_use("clam")
        except Exception:
            pass
        try:
            self.root.option_add("*TCombobox*Listbox*Background", CLR_BG_CARD)
            self.root.option_add("*TCombobox*Listbox*Foreground", CLR_TEXT)
            self.root.option_add("*TCombobox*Listbox*selectBackground", CLR_ACCENT)
            self.root.option_add("*TCombobox*Listbox*selectForeground", "#ffffff")
            self.root.option_add("*TCombobox*Listbox*Font", FONT_BODY)
        except Exception:
            pass

        style.configure(".", font=FONT_BODY, background=CLR_BG_APP, foreground=CLR_TEXT, focusthickness=0)
        style.configure("App.TFrame", background=CLR_BG_APP)
        style.configure("Card.TFrame", background=CLR_BG_CARD)
        style.configure("Card.TLabel", background=CLR_BG_CARD, foreground=CLR_TEXT, font=FONT_BODY)
        style.configure("CardMuted.TLabel", background=CLR_BG_CARD, foreground=CLR_TEXT_MUTED, font=FONT_CAP)
        style.configure("Card.TRadiobutton", background=CLR_BG_SURFACE, foreground=CLR_TEXT, font=FONT_CAP_B)
        style.map("Card.TRadiobutton", background=[("active", CLR_BG_BTN)])
        style.configure("Card.TCheckbutton", background=CLR_BG_SURFACE, foreground=CLR_TEXT, font=FONT_CAP)

        style.configure(
            "TButton",
            font=FONT_CAP_B,
            background=CLR_BG_BTN,
            foreground=CLR_TEXT,
            bordercolor=CLR_BORDER_CTRL,
            lightcolor=CLR_BG_BTN,
            darkcolor=CLR_BG_BTN,
            borderwidth=1,
            relief="solid",
            padding=(7, 3),
        )
        style.map(
            "TButton",
            background=[("active", CLR_BG_BTN_HOVER), ("pressed", CLR_BG_BTN_HOVER), ("disabled", CLR_BG_APP)],
            foreground=[("disabled", CLR_BORDER_CTRL)],
        )

        style.configure(
            "Primary.TButton",
            font=FONT_BODY_B,
            background=CLR_ACCENT,
            foreground="#ffffff",
            bordercolor=CLR_ACCENT_DARK,
            lightcolor=CLR_ACCENT,
            darkcolor=CLR_ACCENT,
            borderwidth=1,
            relief="solid",
            padding=(9, 4),
        )
        style.map(
            "Primary.TButton",
            background=[("active", CLR_ACCENT_DARK), ("pressed", CLR_ACCENT_DARK)],
            foreground=[("active", "#ffffff")],
        )

        style.configure(
            "Teal.TButton",
            font=FONT_BODY_B,
            background=CLR_TEAL,
            foreground="#ffffff",
            bordercolor=CLR_TEAL_DARK,
            lightcolor=CLR_TEAL,
            darkcolor=CLR_TEAL,
            borderwidth=1,
            relief="solid",
            padding=(8, 4),
        )
        style.map(
            "Teal.TButton",
            background=[("active", CLR_TEAL_DARK), ("pressed", CLR_TEAL_DARK)],
            foreground=[("active", "#ffffff")],
        )

        style.configure(
            "TCombobox",
            fieldbackground=CLR_BG_CARD,
            background=CLR_BG_BTN,
            foreground=CLR_TEXT,
            bordercolor=CLR_BORDER_CTRL,
            lightcolor=CLR_BG_CARD,
            darkcolor=CLR_BG_CARD,
            padding=(4, 2),
        )
        style.configure(
            "Pass.Horizontal.TProgressbar",
            troughcolor=CLR_BG_BTN,
            background=CLR_GREEN,
            bordercolor=CLR_BORDER,
            lightcolor=CLR_GREEN,
            darkcolor=CLR_GREEN,
            thickness=14,
        )

    # ------------------------------------------------------------------
    # Xây dựng giao diện
    # ------------------------------------------------------------------
    def _make_card(self, parent: tk.Misc, title: str, *, pad=(8, 6)) -> tuple[tk.Frame, tk.Frame]:
        outer = tk.Frame(parent, bg=CLR_BG_CARD, highlightbackground=CLR_BORDER, highlightthickness=1, bd=0)
        hdr = tk.Frame(outer, bg=CLR_BG_SURFACE)
        hdr.pack(fill="x")
        tk.Label(
            hdr, text=title, font=FONT_SEC, bg=CLR_BG_SURFACE, fg=CLR_TEXT, anchor="w", padx=8, pady=4
        ).pack(side="left", fill="x", expand=True)
        tk.Frame(outer, bg=CLR_BORDER, height=1).pack(fill="x")
        body = tk.Frame(outer, bg=CLR_BG_CARD, padx=pad[0], pady=pad[1])
        body.pack(fill="both", expand=True)
        return outer, body

    def _build_ui(self) -> None:
        self._build_top_bar()

        main = ttk.Frame(self.root, style="App.TFrame", padding=(6, 4, 6, 6))
        main.pack(fill="both", expand=True)
        main.columnconfigure(0, weight=8, minsize=860)
        main.columnconfigure(1, weight=3, minsize=340)
        main.rowconfigure(0, weight=1)

        self._build_left_domino_panel(main)
        self._build_right_guide_and_log(main)

    def _build_top_bar(self) -> None:
        bar = tk.Frame(self.root, bg=CLR_BG_CARD, highlightbackground=CLR_BORDER, highlightthickness=1, padx=8, pady=5)
        bar.pack(fill="x", padx=6, pady=(6, 2))
        self.frm_top_bar = bar

        # Left: Connection controls
        left = tk.Frame(bar, bg=CLR_BG_CARD)
        left.pack(side="left", fill="y")

        tk.Label(left, text="TEST MẠCH DOMINO", font=FONT_TITLE, bg=CLR_BG_CARD, fg=CLR_TEXT).pack(
            side="left", padx=(0, 8)
        )

        self.btn_scan = ttk.Button(left, text="Quét COM", command=self.scan_ports)
        self.btn_scan.pack(side="left", padx=(0, 4))

        self.cmb_port = ttk.Combobox(left, textvariable=self.port_var, width=18, state="readonly")
        self.cmb_port.pack(side="left", padx=(0, 4))

        tk.Label(left, text="Baud:", font=FONT_CAP_B, bg=CLR_BG_CARD, fg=CLR_TEXT_SEC).pack(side="left", padx=(2, 2))
        self.cmb_baud = ttk.Combobox(left, textvariable=self.baud_var, values=BAUD_CHOICES, width=8)
        self.cmb_baud.pack(side="left", padx=(0, 6))

        self.btn_connect = ttk.Button(left, text="KẾT NỐI", style="Primary.TButton", command=self.toggle_connection)
        self.btn_connect.pack(side="left", padx=(0, 6))

        self.lbl_ping = tk.Label(
            left,
            textvariable=self.ping_status_var,
            font=FONT_MONO_SM,
            bg=CLR_BG_BTN,
            fg=CLR_TEXT_SEC,
            padx=8,
            pady=3,
            highlightthickness=1,
            highlightbackground=CLR_BORDER,
        )
        self.lbl_ping.pack(side="left", padx=(0, 4))

        # Right: Flash STM32 + Emergency STOP
        right = tk.Frame(bar, bg=CLR_BG_CARD)
        right.pack(side="right")

        self.btn_flash = ttk.Button(
            right,
            text="NẠP CODE STM32",
            style="Teal.TButton",
            command=self.launch_flash_stm32,
        )
        self.btn_flash.pack(side="left", padx=(0, 8))

        stop_bezel = tk.Frame(right, bg=CLR_AMBER_SOFT, padx=2, pady=2)
        stop_bezel.pack(side="left")
        self.btn_stop_all = tk.Button(
            stop_bezel,
            text="TẮT HẾT AN TOÀN",
            font=FONT_BODY_B,
            bg=CLR_RED,
            fg="#ffffff",
            activebackground=CLR_RED_DARK,
            activeforeground="#ffffff",
            relief="flat",
            bd=0,
            padx=11,
            pady=3,
            cursor="hand2",
            command=self.cmd_stop_all,
        )
        self.btn_stop_all.pack()

    def _build_left_domino_panel(self, parent: ttk.Frame) -> None:
        card, body = self._make_card(
            parent,
            "BẢNG TRỰC QUAN 38 CHÂN DOMINO — ĐÚNG THỨ TỰ VẬT LÝ J_AXIS1..6 (1:EN | 2:AL | 3:DR | 4:ST | 5:A+ | 6:B+)",
            pad=(7, 5),
        )
        card.grid(row=0, column=0, sticky="nsew", padx=(0, 5))
        self.frm_domino_board = card
        body.columnconfigure(0, weight=1)
        body.rowconfigure(3, weight=1)

        # --- Hàng 0: Chế độ bấm chân ra ---
        out_bar = tk.Frame(body, bg=CLR_BG_SURFACE, highlightbackground=CLR_BORDER, highlightthickness=1, padx=6, pady=4)
        out_bar.grid(row=0, column=0, sticky="ew", pady=(0, 4))

        tk.Label(out_bar, text="Chế độ bấm:", font=FONT_CAP_B, bg=CLR_BG_SURFACE, fg=CLR_ACCENT).pack(
            side="left", padx=(0, 4)
        )
        for val_m, txt_m in (
            ("TOGGLE", "Bật/Tắt tự do"),
            ("ISO", "Chỉ bật 1 chân"),
            ("BLINK", "Nháy 5V/0V"),
        ):
            ttk.Radiobutton(
                out_bar, text=txt_m, value=val_m, variable=self.out_click_mode_var, style="Card.TRadiobutton"
            ).pack(side="left", padx=4)

        tk.Label(out_bar, text="Chu kỳ (ms):", font=FONT_CAP_B, bg=CLR_BG_SURFACE, fg=CLR_TEXT_SEC).pack(
            side="left", padx=(10, 2)
        )
        self.cmb_period = ttk.Combobox(
            out_bar, textvariable=self.period_ms_var, values=PERIOD_CHOICES, width=5, state="readonly"
        )
        self.cmb_period.pack(side="left", padx=(0, 6))

        # Hàng 1: Nút lệnh nhanh chân ra + Trạng thái MCU
        act_bar = tk.Frame(body, bg=CLR_BG_CARD)
        act_bar.grid(row=1, column=0, sticky="ew", pady=(0, 4))

        self.btn_blink_all = ttk.Button(act_bar, text="Nháy 19 chân", command=self.cmd_blink_all)
        self.btn_blink_all.pack(side="left", padx=(0, 3))

        self.btn_walk = ttk.Button(act_bar, text="Chạy đuổi 19 chân", command=self.cmd_walk)
        self.btn_walk.pack(side="left", padx=(0, 3))

        self.btn_all_on = ttk.Button(act_bar, text="Bật hết OUT 5V", command=self.cmd_all_on)
        self.btn_all_on.pack(side="left", padx=(0, 3))

        self.btn_all_off = ttk.Button(act_bar, text="Tắt hết OUT 0V", command=self.cmd_stop_all)
        self.btn_all_off.pack(side="left", padx=(0, 4))

        self.btn_diag = ttk.Button(
            act_bar,
            text="Tự kiểm tra mạch (DIAG)",
            style="Teal.TButton",
            command=self.cmd_run_diag,
        )
        self.btn_diag.pack(side="left", padx=(0, 6))

        self.lbl_mcu_status = tk.Label(
            act_bar,
            textvariable=self.mcu_status_var,
            font=FONT_MONO_SM,
            bg=CLR_ACCENT_SOFT,
            fg=CLR_ACCENT,
            padx=6,
            pady=2,
            highlightthickness=1,
            highlightbackground=CLR_BORDER,
        )
        self.lbl_mcu_status.pack(side="right")

        # --- Hàng 2: Thanh tiến độ chân vào + Cảnh báo chạm chập + Điện trở kéo / Đặt lại ---
        in_bar = tk.Frame(body, bg=CLR_BG_SURFACE, highlightbackground=CLR_BORDER, highlightthickness=1, padx=6, pady=4)
        in_bar.grid(row=2, column=0, sticky="ew", pady=(0, 5))
        in_bar.columnconfigure(1, weight=1)

        top_in = tk.Frame(in_bar, bg=CLR_BG_SURFACE)
        top_in.pack(fill="x")

        self.lbl_pass_count = tk.Label(
            top_in,
            textvariable=self.pass_progress_var,
            font=FONT_MONO,
            bg=CLR_BG_CARD,
            fg=CLR_TEXT,
            padx=7,
            pady=2,
            highlightthickness=1,
            highlightbackground=CLR_BORDER,
        )
        self.lbl_pass_count.pack(side="left", padx=(0, 6))

        self.pb_pass = ttk.Progressbar(
            top_in, orient="horizontal", mode="determinate", maximum=NUM_INPUTS, style="Pass.Horizontal.TProgressbar"
        )
        self.pb_pass.pack(side="left", fill="x", expand=True, padx=(0, 8))

        tk.Label(top_in, text="Điện trở kéo:", font=FONT_CAP_B, bg=CLR_BG_SURFACE, fg=CLR_TEXT_SEC).pack(
            side="left", padx=(0, 3)
        )
        self.cmb_pupd = ttk.Combobox(
            top_in, textvariable=self.pupd_var, values=PUPD_UI_CHOICES, width=13, state="readonly"
        )
        self.cmb_pupd.pack(side="left", padx=(0, 5))
        self.cmb_pupd.bind("<<ComboboxSelected>>", lambda _e=None: self.cmd_set_pupd())

        self.btn_read_now = ttk.Button(top_in, text="Đọc lại", command=self.cmd_read_now)
        self.btn_read_now.pack(side="left", padx=(0, 4))

        self.btn_reset_pass = ttk.Button(top_in, text="Đặt lại (Chưa test)", command=self.cmd_reset_pass)
        self.btn_reset_pass.pack(side="left")

        # Dải cảnh báo chạm chập mối hàn (2–7 chân đổi cùng lúc báo ĐỎ; ≥8 chân báo VÀNG bật/tắt 5V)
        alert_row = tk.Frame(in_bar, bg=CLR_BG_SURFACE)
        alert_row.pack(fill="x", pady=(4, 0))
        self.lbl_short_alert = tk.Label(
            alert_row,
            textvariable=self.short_alert_var,
            font=FONT_CAP_B,
            bg=CLR_GREEN_BG,
            fg=CLR_GREEN,
            anchor="w",
            padx=8,
            pady=3,
            highlightthickness=1,
            highlightbackground=CLR_BORDER,
        )
        self.lbl_short_alert.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.btn_clear_short = ttk.Button(alert_row, text="Xóa cảnh báo", command=self.clear_short_alert)
        self.btn_clear_short.pack(side="right")

        # --- Hàng 3: Bảng 6 Domino Trục J_AXIS1..6 (Đúng thứ tự 1:EN | 2:AL | 3:DR | 4:ST | 5:A+ | 6:B+) ---
        grid_frm = tk.Frame(body, bg=CLR_BG_CARD)
        grid_frm.grid(row=3, column=0, sticky="nsew", pady=(0, 5))
        grid_frm.columnconfigure(0, weight=0, minsize=68)
        for ci in range(1, 7):
            grid_frm.columnconfigure(ci, weight=1, uniform="dom_col")
        grid_frm.rowconfigure(0, weight=0)
        for ri in range(1, 7):
            grid_frm.rowconfigure(ri, weight=1)

        col_headers = (
            ("Domino", CLR_BG_SURFACE, CLR_TEXT_SEC),
            ("1: EN (RA)", CLR_ACCENT_SOFT, CLR_ACCENT),
            ("2: AL (VÀO)", CLR_GREEN_BG, CLR_TEAL),
            ("3: DR (RA)", CLR_ACCENT_SOFT, CLR_ACCENT),
            ("4: ST (RA)", CLR_ACCENT_SOFT, CLR_ACCENT),
            ("5: A+ (VÀO)", CLR_GREEN_BG, CLR_TEAL),
            ("6: B+ (VÀO)", CLR_GREEN_BG, CLR_TEAL),
        )
        for c_i, (ctitle, cbg, cfg) in enumerate(col_headers):
            tk.Label(
                grid_frm,
                text=ctitle,
                font=FONT_CAP_B,
                bg=cbg,
                fg=cfg,
                pady=4,
                padx=3,
                highlightthickness=1,
                highlightbackground=CLR_BORDER,
            ).grid(row=0, column=c_i, sticky="ew", padx=1, pady=(0, 2))

        out_by_pos = {(p["axis"], p["col"]): p for p in OUTPUT_PINS if p["axis"] > 0}
        in_by_pos = {(p["axis"], p["col"]): p for p in INPUT_PINS if p["axis"] > 0}

        for axis in range(1, 7):
            tk.Label(
                grid_frm,
                text=f"J_AXIS{axis}\n(J{axis}.1..6)",
                font=FONT_CAP_B,
                bg=CLR_BG_SURFACE,
                fg=CLR_TEXT,
                justify="center",
                padx=4,
                pady=4,
                highlightthickness=1,
                highlightbackground=CLR_BORDER,
            ).grid(row=axis, column=0, sticky="nsew", padx=1, pady=2)

            for col_i in range(1, 7):
                if (axis, col_i) in out_by_pos:
                    pin = out_by_pos[(axis, col_i)]
                    self._create_output_cell(grid_frm, pin, row=axis, col=col_i)
                elif (axis, col_i) in in_by_pos:
                    pin = in_by_pos[(axis, col_i)]
                    self._create_input_cell(grid_frm, pin, row=axis, col=col_i)

        # --- Hàng 4: 2 Khối đặc biệt J_BRK1 (PB14) & J_ESTOP1 (PC0) ---
        sp_row = tk.Frame(body, bg=CLR_BG_CARD)
        sp_row.grid(row=4, column=0, sticky="ew")
        sp_row.columnconfigure(0, weight=1, uniform="sp_half")
        sp_row.columnconfigure(1, weight=1, uniform="sp_half")

        # J_BRK1 (Output 18)
        brk_box = tk.Frame(sp_row, bg=CLR_BG_SURFACE, highlightbackground=CLR_BORDER, highlightthickness=1, padx=6, pady=4)
        brk_box.grid(row=0, column=0, sticky="nsew", padx=(0, 3))
        brk_box.columnconfigure(1, weight=1)
        tk.Label(brk_box, text="J_BRK1 (PHANH 24V · CHÂN RA)", font=FONT_CAP_B, bg=CLR_BG_SURFACE, fg=CLR_ACCENT).grid(
            row=0, column=0, columnspan=2, sticky="w", pady=(0, 3)
        )
        btn_brk = tk.Button(
            brk_box,
            text="J_BRK1.2 BRK [PB14]\nCHƯA KẾT NỐI",
            font=FONT_MONO_SM,
            bg=CLR_BG_BTN,
            fg=CLR_TEXT_MUTED,
            activebackground=CLR_BG_BTN_HOVER,
            activeforeground=CLR_TEXT,
            relief="flat",
            bd=0,
            highlightthickness=2,
            highlightbackground=CLR_BORDER,
            padx=8,
            pady=5,
            cursor="hand2",
            command=lambda: self.on_output_clicked(18),
        )
        btn_brk.grid(row=1, column=0, sticky="ew", padx=(0, 6))
        self.out_buttons[18] = btn_brk
        tk.Label(
            brk_box,
            text="Que ĐỎ → J_BRK1.1 (+5V), ĐEN → J_BRK1.2:\nOUT 5V: đo ~5.0V & đèn LED_BRK1 SÁNG.\nOUT 0V: đo ~0.0V & đèn LED_BRK1 TẮT.",
            font=FONT_CAP,
            bg=CLR_BG_SURFACE,
            fg=CLR_TEXT_MUTED,
            justify="left",
            anchor="w",
        ).grid(row=1, column=1, sticky="w")

        # J_ESTOP1 (Input 18 — R_PD_ESTOP1 10k xuống GND, J_ESTOP1.2 = +5V)
        est_box = tk.Frame(sp_row, bg=CLR_BG_SURFACE, highlightbackground=CLR_BORDER, highlightthickness=1, padx=6, pady=4)
        est_box.grid(row=0, column=1, sticky="nsew", padx=(3, 0))
        est_box.columnconfigure(1, weight=1)
        tk.Label(est_box, text="J_ESTOP1 (DỪNG KHẨN · CHÂN VÀO)", font=FONT_CAP_B, bg=CLR_BG_SURFACE, fg=CLR_TEAL).grid(
            row=0, column=0, columnspan=2, sticky="w", pady=(0, 3)
        )
        self._create_input_cell(est_box, INPUT_PINS[18], row=1, col=0, padx=(0, 6), pady=0)
        tk.Label(
            est_box,
            text="Hở mạch: ô hiện IN 0V.\nChập tạm J_ESTOP1.1 ↔ J_ESTOP1.2 (+5V):\n→ Ô chuyển IN 5V, tăng đếm & báo ĐẠT.",
            font=FONT_CAP,
            bg=CLR_BG_SURFACE,
            fg=CLR_TEXT_MUTED,
            justify="left",
            anchor="w",
        ).grid(row=1, column=1, sticky="w")

    def _create_output_cell(self, parent: tk.Misc, pin: dict, *, row: int, col: int) -> None:
        idx = int(pin["idx"])
        btn = tk.Button(
            parent,
            text=f"{format_pin_label(pin)}\nCHƯA KẾT NỐI",
            font=FONT_MONO_SM,
            bg=CLR_BG_BTN,
            fg=CLR_TEXT_MUTED,
            activebackground=CLR_BG_BTN_HOVER,
            activeforeground=CLR_TEXT,
            relief="flat",
            bd=0,
            highlightthickness=2,
            highlightbackground=CLR_BORDER,
            padx=3,
            pady=4,
            cursor="hand2",
            command=lambda i=idx: self.on_output_clicked(i),
        )
        btn.grid(row=row, column=col, sticky="nsew", padx=2, pady=2)
        self.out_buttons[idx] = btn

    def _create_input_cell(
        self, parent: tk.Misc, pin: dict, *, row: int, col: int, padx=2, pady=2
    ) -> None:
        idx = int(pin["idx"])
        box = tk.Frame(parent, bg=CLR_BG_SURFACE, highlightbackground=CLR_BORDER, highlightthickness=2, padx=4, pady=2)
        box.grid(row=row, column=col, sticky="nsew", padx=padx, pady=pady)

        lbl_name = tk.Label(box, text=format_pin_label(pin), font=FONT_MONO_SM, bg=CLR_BG_SURFACE, fg=CLR_TEXT, anchor="w")
        lbl_name.pack(fill="x")

        lbl_val = tk.Label(
            box,
            text="CHƯA KẾT NỐI",
            font=FONT_MONO_SM,
            bg=CLR_BG_SURFACE,
            fg=CLR_TEXT_MUTED,
            anchor="w",
        )
        lbl_val.pack(fill="x")

        bot = tk.Frame(box, bg=CLR_BG_SURFACE)
        bot.pack(fill="x")
        lbl_cnt = tk.Label(
            bot,
            text="Chưa test · Đếm: 0",
            font=FONT_CAP,
            bg=CLR_BG_SURFACE,
            fg=CLR_TEXT_MUTED,
            anchor="w",
        )
        lbl_cnt.pack(fill="x")
        lbl_pass = tk.Label(bot, text="", font=FONT_CAP_B, bg=CLR_BG_SURFACE, fg=CLR_GREEN)

        self.in_cells[idx] = {
            "box": box,
            "bot": bot,
            "name": lbl_name,
            "val": lbl_val,
            "cnt": lbl_cnt,
            "pass": lbl_pass,
        }

    def _build_right_guide_and_log(self, parent: ttk.Frame) -> None:
        right = ttk.Frame(parent, style="App.TFrame")
        right.grid(row=0, column=1, sticky="nsew")
        right.columnconfigure(0, weight=1)
        right.rowconfigure(0, weight=0)
        right.rowconfigure(1, weight=1)

        # --- Khung 1: Hướng dẫn đo 4 bước cực dễ hiểu ---
        c_guide, b_guide = self._make_card(right, "HƯỚNG DẪN ĐO 4 BƯỚC (5V + ĐỒNG HỒ ĐO)", pad=(8, 6))
        c_guide.grid(row=0, column=0, sticky="ew", pady=(0, 5))

        steps_data = (
            (
                "Bước 1 — Đo nguồn (trước khi kiểm tra chân):",
                "Cấp 5V vào mạch (chưa cần 24V/54V). Que đen vào GND, đo TP_5V1 = 4.85–5.20V, "
                "TP_3V3 = 3.25–3.35V, đèn LED_5V sáng ổn định.",
            ),
            (
                "Bước 2 — Kiểm tra 19 chân RA (EN / DR / ST / BRK):",
                "Chọn [Chỉ bật 1 chân] hoặc [Nháy 5V/0V]. Bấm từng nút (chuyển từ CHƯA TEST → OUT 5V / OUT 0V) "
                "và đo EN/DR/ST trên J1..J6 nhảy ~5V ↔ 0V. Với J_BRK1: que ĐỎ vào J_BRK1.1 (+5V), que ĐEN vào J_BRK1.2 — "
                "OUT 5V đo ~5.0V & LED_BRK1 SÁNG; OUT 0V đo ~0.0V & LED_BRK1 TẮT.",
            ),
            (
                "Bước 3 — Kiểm tra 18 chân VÀO (AL / A+ / B+):",
                "Cắm 1 dây nối từ GND quẹt lần lượt vào AL (chân 2), A+ (chân 5), B+ (chân 6) của J1..J6. "
                "Ô tương ứng đổi IN 5V → IN 0V, tăng bộ đếm và hiện [Đếm: N · ĐẠT]. Nếu báo ĐỎ (2–7 chân đổi cùng lúc) "
                "→ kiểm tra chạm thiếc! (Bật/tắt 5V sẽ báo VÀNG, không khóa lỗi.)",
            ),
            (
                "Bước 4 — Kiểm tra J_ESTOP1 & Tự kiểm tra mạch:",
                "Hở mạch: ô ESTOP hiện IN 0V. Chập tạm J_ESTOP1.1 với J_ESTOP1.2 (+5V) → ô đổi sang IN 5V và báo ĐẠT. "
                "Bấm [Tự kiểm tra mạch (DIAG)] để kiểm tra tự động cả 38 chân, R_PD_ESTOP1, ENA 10k & chạm chập!",
            ),
        )
        for idx_s, (hdr_s, desc_s) in enumerate(steps_data):
            frm_s = tk.Frame(b_guide, bg=CLR_BG_SURFACE, highlightbackground=CLR_BORDER, highlightthickness=1, padx=6, pady=4)
            frm_s.pack(fill="x", pady=(0, 4 if idx_s < 3 else 0))
            tk.Label(frm_s, text=hdr_s, font=FONT_CAP_B, bg=CLR_BG_SURFACE, fg=CLR_ACCENT, anchor="w").pack(fill="x")
            tk.Label(
                frm_s,
                text=desc_s,
                font=FONT_CAP,
                bg=CLR_BG_SURFACE,
                fg=CLR_TEXT_SEC,
                justify="left",
                anchor="w",
                wraplength=315,
            ).pack(fill="x", pady=(1, 0))

        # --- Khung 2: Log UART gọn ---
        c_log, b_log = self._make_card(right, "LOG UART (115200 bps 8N1)", pad=(6, 5))
        c_log.grid(row=1, column=0, sticky="nsew")
        b_log.columnconfigure(0, weight=1)
        b_log.rowconfigure(1, weight=1)

        log_tb = tk.Frame(b_log, bg=CLR_BG_SURFACE)
        log_tb.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 4))
        ttk.Checkbutton(
            log_tb, text="Hiện dòng STATE 20Hz", variable=self.show_state_log_var, style="Card.TCheckbutton"
        ).pack(side="left")
        ttk.Button(log_tb, text="Chép", command=self.copy_log).pack(side="right", padx=(3, 0))
        ttk.Button(log_tb, text="Xóa", command=self.clear_log).pack(side="right")

        self.txt_log = tk.Text(
            b_log,
            height=8,
            wrap="word",
            font=("Consolas", 8),
            bg=CLR_BG_SURFACE,
            fg=CLR_TEXT,
            relief="solid",
            bd=1,
            padx=5,
            pady=4,
            state="disabled",
        )
        self.txt_log.grid(row=1, column=0, sticky="nsew")
        scr = ttk.Scrollbar(b_log, orient="vertical", command=self.txt_log.yview)
        scr.grid(row=1, column=1, sticky="ns")
        self.txt_log.configure(yscrollcommand=scr.set)

        self.txt_log.tag_configure("tx", foreground=CLR_ACCENT, font=("Consolas", 8, "bold"))
        self.txt_log.tag_configure("ok", foreground=CLR_GREEN, font=("Consolas", 8, "bold"))
        self.txt_log.tag_configure("warn", foreground=CLR_AMBER, background=CLR_AMBER_BG, font=("Consolas", 8, "bold"))
        self.txt_log.tag_configure("err", foreground=CLR_RED_DARK, background=CLR_RED_BG, font=("Consolas", 8, "bold"))
        self.txt_log.tag_configure("info", foreground=CLR_TEXT_SEC)

    # ------------------------------------------------------------------
    # Kết nối COM & Nạp code STM32
    # ------------------------------------------------------------------
    def scan_ports(self, *, silent: bool = False) -> list[str]:
        ports_disp: list[str] = []
        self._port_map.clear()
        try:
            lp = _get_list_ports_module()
            for p in lp.comports():
                dev = str(p.device)
                desc = str(getattr(p, "description", "") or "")
                short_desc = desc[:26] if desc else ""
                disp = f"{dev} ({short_desc})" if short_desc and dev not in short_desc else (short_desc or dev)
                self._port_map[disp] = dev
                ports_disp.append(disp)
        except Exception as exc:
            if not silent:
                self._log(f"Không quét được COM (thiếu pyserial?): {exc}", "warn")
        self.cmb_port.configure(values=ports_disp)
        if ports_disp:
            if self.port_var.get() not in self._port_map:
                self.port_var.set(ports_disp[0])
            if not silent:
                self._log(f"Tìm thấy {len(ports_disp)} cổng COM: {', '.join(self._port_map.values())}", "info")
        else:
            self.port_var.set("")
            if not silent:
                self._log("Không tìm thấy cổng COM nào. Kiểm tra cáp USB-UART (PA9/PA10).", "warn")
        return list(self._port_map.values())

    def _selected_com_device(self) -> str:
        raw = str(self.port_var.get() or "").strip()
        if raw in self._port_map:
            return self._port_map[raw]
        return raw.split()[0] if raw else ""

    def toggle_connection(self) -> bool:
        if self.connected:
            return self.disconnect()
        return self.connect()

    def connect(self, port: str | None = None, baudrate: int | None = None) -> bool:
        dev = str(port).strip() if port else self._selected_com_device()
        if not dev:
            self._log("Chưa chọn cổng COM — bấm [Quét COM] trước khi kết nối.", "warn")
            return False
        try:
            baud = int(baudrate if baudrate is not None else str(self.baud_var.get() or DEFAULT_BAUD).strip())
        except ValueError:
            baud = DEFAULT_BAUD
            self.baud_var.set(str(DEFAULT_BAUD))
        try:
            self.link.open(dev, baud)
        except Exception as exc:
            self._log(f"LỖI mở cổng {dev} @ {baud}: {exc}", "err")
            self._sync_connection_ui(False)
            return False

        self.connected = True
        self.last_pong_ts = 0.0
        self.last_state_ts = 0.0
        self.out_mask = 0
        self.out_tested.clear()
        self.tracker.reset()
        self._sync_connection_ui(True)
        self._refresh_all_outputs_ui(force=True)
        self._refresh_all_inputs_ui(force=True)
        self._log(f"Đã mở {dev} @ {baud} bps 8N1 — đang kiểm tra kết nối STM32...", "ok")
        self._send_cmd("PING")
        self._send_cmd("READ")
        self.last_ping_tx_ts = time.monotonic()
        return True

    def disconnect(self, *, silent: bool = False) -> bool:
        was = self.connected
        self.link.close()
        self.connected = False
        self.last_pong_ts = 0.0
        self.last_state_ts = 0.0
        self.out_mask = 0
        self.out_tested.clear()
        self.tracker.reset()
        self._sync_connection_ui(False)
        self._refresh_all_outputs_ui(force=True)
        self._refresh_all_inputs_ui(force=True)
        if was and not silent:
            self._log("Đã ngắt kết nối cổng COM.", "info")
        return True

    def _sync_connection_ui(self, is_conn: bool) -> None:
        self.btn_connect.configure(text="NGẮT COM" if is_conn else "KẾT NỐI")
        if not is_conn:
            self.ping_status_var.set("CHƯA KẾT NỐI")
            self.lbl_ping.configure(bg=CLR_BG_BTN, fg=CLR_TEXT_SEC)
        else:
            self.ping_status_var.set("ĐANG KIỂM TRA KẾT NỐI...")
            self.lbl_ping.configure(bg=CLR_AMBER_BG, fg=CLR_AMBER)

    def launch_flash_stm32(self) -> bool:
        bat_path = os.path.normpath(
            os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "stm", "DOMINO_TEST", "nap_code_stlink.bat")
        )
        if not os.path.isfile(bat_path):
            self._log(f"Chưa tìm thấy file nạp: {bat_path}", "warn")
            try:
                messagebox.showwarning("Chưa có file nạp", f"Không tìm thấy:\n{bat_path}", parent=self.root)
            except Exception:
                pass
            return False
        if self.connected:
            self.disconnect(silent=False)
        try:
            if sys.platform == "win32":
                creation = getattr(subprocess, "CREATE_NEW_CONSOLE", 0)
                self._flash_proc = subprocess.Popen(
                    ["cmd.exe", "/c", bat_path],
                    cwd=os.path.dirname(bat_path),
                    creationflags=creation,
                )
            else:
                self._flash_proc = subprocess.Popen([bat_path], cwd=os.path.dirname(bat_path))
            self._log(f"Đã mở trình nạp code STM32: {bat_path}", "ok")
            return True
        except Exception as exc:
            self._log(f"LỖI chạy nap_code_stlink.bat: {exc}", "err")
            return False

    # ------------------------------------------------------------------
    # Gửi lệnh điều khiển OUTPUT & INPUT
    # ------------------------------------------------------------------
    def _send_cmd(self, cmd: str, *, log_tx: bool = True) -> bool:
        if not self.connected or not self.link.is_open:
            self._log(f"Chưa kết nối COM — không gửi được lệnh: {cmd}", "warn")
            return False
        ok = self.link.send_line(cmd)
        if ok and log_tx:
            self._log(f"TX → {cmd}", "tx")
        return ok

    def _get_period_ms(self) -> int:
        try:
            v = int(str(self.period_ms_var.get() or "1000").strip())
            return max(100, min(10000, v))
        except ValueError:
            return 1000

    def on_output_clicked(self, idx: int) -> bool:
        if not (0 <= idx < NUM_OUTPUTS):
            return False
        mode = str(self.out_click_mode_var.get() or "TOGGLE")
        if mode == "ISO":
            ok = self._send_cmd(format_cmd_iso(idx))
        elif mode == "BLINK":
            ok = self._send_cmd(format_cmd_blink(idx, self._get_period_ms()))
        else:
            cur_bit = (self.out_mask >> idx) & 1
            ok = self._send_cmd(format_cmd_out(idx, 0 if cur_bit else 1))
        if ok:
            self.out_tested.add(idx)
            self._refresh_all_outputs_ui(force=False)
        return ok

    def cmd_blink_all(self) -> bool:
        ok = self._send_cmd(format_cmd_blinkall(self._get_period_ms()))
        if ok:
            self.out_tested.update(range(NUM_OUTPUTS))
            self._refresh_all_outputs_ui(force=False)
        return ok

    def cmd_walk(self) -> bool:
        ok = self._send_cmd(format_cmd_walk(self._get_period_ms()))
        if ok:
            self.out_tested.update(range(NUM_OUTPUTS))
            self._refresh_all_outputs_ui(force=False)
        return ok

    def cmd_all_on(self) -> bool:
        ok = self._send_cmd(format_cmd_mask(ALL_OUT_MASK))
        if ok:
            self.out_tested.update(range(NUM_OUTPUTS))
            self._refresh_all_outputs_ui(force=False)
        return ok

    def cmd_stop_all(self) -> bool:
        if not self.connected:
            self._log("Tắt hết an toàn (cục bộ — chưa kết nối COM)", "warn")
            return False
        ok = self._send_cmd("STOP")
        if ok:
            self.out_tested.update(range(NUM_OUTPUTS))
            self.out_mask = 0
            self.mcu_mode = "STOP"
            self.mcu_active_idx = -1
            self._refresh_all_outputs_ui(force=True)
        return ok

    def cmd_set_pupd(self) -> bool:
        raw = str(self.pupd_var.get() or "").strip()
        mode = PUPD_LABEL_TO_CODE.get(raw, raw.upper())
        if mode not in PUPD_CHOICES:
            mode = "NONE"
        self.tracker.suppress_short_check(0.5)
        return self._send_cmd(format_cmd_pupd(mode))

    def cmd_read_now(self) -> bool:
        return self._send_cmd("READ")

    def cmd_run_diag(self) -> bool:
        """Gửi lệnh DIAG tự kiểm tra 38 chân xuống STM32 DOMINO_TEST v1.1."""
        self._diag_in_buf = None
        self._diag_out_buf = None
        self._diag_extra_lines = []
        self.tracker.suppress_short_check(1.2)
        if not self.connected:
            self._log("Chưa kết nối COM — không thể chạy Tự kiểm tra mạch (DIAG).", "warn")
            return False
        self._update_short_banner("Đang chạy TỰ KIỂM TRA MẠCH (DIAG) trên STM32...", level="warn")
        return self._send_cmd("DIAG")

    def cmd_reset_pass(self) -> bool:
        self.tracker.reset()
        self.out_tested.clear()
        self.out_mask = 0
        self.mcu_mode = "STOP"
        self.mcu_active_idx = -1
        self._update_short_banner(None)
        self._refresh_all_outputs_ui(force=True)
        self._refresh_all_inputs_ui(force=True)
        self._log("Đã đặt lại toàn bộ 38 chân về trạng thái CHƯA TEST & bộ đếm = 0.", "info")
        if self.connected:
            self._send_cmd("STOP", log_tx=False)
            return self._send_cmd("RESET_CNT")
        return True

    def clear_short_alert(self) -> None:
        self.tracker.clear_short_alert()
        self._update_short_banner(None)
        self._refresh_all_inputs_ui(force=True)

    # ------------------------------------------------------------------
    # Xử lý dữ liệu UART & cập nhật giao diện 20-25 Hz
    # ------------------------------------------------------------------
    def _handle_line(self, line: str, stamp: float) -> None:
        kind, payload = parse_mcu_line(line)
        if kind == "empty":
            return
        if kind == "pong":
            self.last_pong_ts = stamp
            self.ping_status_var.set("ĐÃ KẾT NỐI · STM32H723")
            self.lbl_ping.configure(bg=CLR_GREEN_SOFT, fg=CLR_GREEN_DARK)
            self._log(f"RX ← {payload}", "ok")
            return
        if kind == "diag_in":
            self._diag_in_buf = payload
            self._log(
                f"RX ← DIAG_IN np={payload['np']:05X} up={payload['up']:05X} dn={payload['dn']:05X}",
                "info",
            )
            return
        if kind == "diag_out":
            self._diag_out_buf = payload
            self._log(
                f"RX ← DIAG_OUT slo={payload['stuck_lo']:05X} shi={payload['stuck_hi']:05X} "
                f"base={payload['base_np']:05X} o2o={payload['o2o_raw']} o2i={payload['o2i_raw']}",
                "info",
            )
            return
        if kind == "diag_extra":
            self._diag_extra_lines.append(str(payload))
            self._log(f"RX ← {payload}", "info")
            return
        if kind == "diag_end":
            # STM32 v1.1 tự trả Input về NOPULL và Output về STOP sau DIAG
            self.pupd_var.set(PUPD_CODE_TO_LABEL["NONE"])
            report = analyze_diag_report(
                self._diag_in_buf,
                self._diag_out_buf,
                payload,
                self._diag_extra_lines,
            )
            self.last_diag_report = report
            self._present_diag_report(report)
            return
        if kind == "state":
            st = payload
            self.last_state_ts = stamp
            if self.last_pong_ts == 0.0:
                self.last_pong_ts = stamp
                self.ping_status_var.set("ĐÃ KẾT NỐI · STM32H723")
                self.lbl_ping.configure(bg=CLR_GREEN_SOFT, fg=CLR_GREEN_DARK)
            self.out_mask = int(st["out_mask"])
            self.in_mask = int(st["in_mask"])
            self.mcu_mode = str(st["mode_str"])
            self.mcu_active_idx = int(st["active_idx"])
            self.mcu_uptime_ms = int(st["uptime_ms"])
            for i_o in range(NUM_OUTPUTS):
                if (self.out_mask >> i_o) & 1:
                    self.out_tested.add(i_o)
            if self.mcu_mode in ("BLINKALL", "WALK"):
                self.out_tested.update(range(NUM_OUTPUTS))
            elif self.mcu_mode in ("BLINK", "ISO") and 0 <= self.mcu_active_idx < NUM_OUTPUTS:
                self.out_tested.add(self.mcu_active_idx)

            upd = self.tracker.update(self.in_mask, st["counts"], now_s=stamp)
            pwr_ev = upd.get("power_5v_event")
            if pwr_ev is not None:
                dir_vi = "BẬT +5V" if pwr_ev["direction"] == "ON" else "TẮT / RÚT +5V"
                msg = (
                    f"THAY ĐỔI NGUỒN +5V ({dir_vi} · {pwr_ev['count']} chân đổi mức cùng lúc): "
                    "đã tự cập nhật mốc chuẩn, KHÔNG khóa lỗi chạm chập!"
                )
                self._update_short_banner(msg, level="warn")
                self._log(msg, "warn")
            elif upd["short_pins"]:
                names = " + ".join(format_pin_label(INPUT_PINS[i]) for i in upd["short_pins"])
                msg = f"CẢNH BÁO CHẠM CHẬP MỐI HÀN ({len(upd['short_pins'])} chân đảo cùng lúc): {names}"
                self._update_short_banner(msg, level="err")
                self._log(msg, "err")
            for idx_p in upd["newly_passed"]:
                self._log(f"ĐẠT chân vào: {format_pin_label(INPUT_PINS[idx_p])} ({upd['passed_count']}/19)", "ok")
            if self.show_state_log_var.get():
                self._log(f"RX ← {line}", "info")

            self._refresh_all_outputs_ui(force=False)
            self._refresh_all_inputs_ui(force=False)
            return
        if kind == "ok":
            self._log(f"RX ← {payload}", "ok")
            return
        if kind == "err":
            self._log(f"RX ← {payload}", "err")
            return
        self._log(f"RX ← {payload}", "info")

    def _update_short_banner(self, alert_text: str | None, *, level: str = "err") -> None:
        if alert_text:
            self.short_alert_var.set(alert_text)
            if level == "warn":
                self.lbl_short_alert.configure(bg=CLR_AMBER_SOFT, fg=CLR_AMBER, highlightbackground=CLR_AMBER)
            elif level == "ok":
                self.lbl_short_alert.configure(bg=CLR_GREEN_SOFT, fg=CLR_GREEN_DARK, highlightbackground=CLR_GREEN)
            else:
                self.lbl_short_alert.configure(bg=CLR_RED, fg="#ffffff", highlightbackground=CLR_RED_DARK)
        else:
            self.short_alert_var.set("An toàn: Chưa phát hiện chạm chập chân vào (2–7 chân đổi cùng lúc báo ĐỎ; ≥8 chân = bật/tắt 5V)")
            self.lbl_short_alert.configure(bg=CLR_GREEN_BG, fg=CLR_GREEN, highlightbackground=CLR_BORDER)

    def _present_diag_report(self, report: dict) -> None:
        verdict = report["verdict"]
        verdict_vi = report["verdict_vi"]
        lvl = "ok" if verdict == "PASS" else ("warn" if verdict == "WARN" else "err")
        self._update_short_banner(f"KẾT QUẢ DIAG ({verdict}): {verdict_vi}", level=lvl)
        self._log(f"=== KẾT QUẢ TỰ CHẨN ĐOÁN MẠCH (DIAG: {verdict}) ===", lvl)
        for f_lvl, f_txt in report["findings"]:
            self._log(f"  • {f_txt}", f_lvl)
        if self.show_diag_popup:
            self._open_diag_summary_dialog(report)

    def _open_diag_summary_dialog(self, report: dict):
        old_w = getattr(self, "_diag_win", None)
        if old_w is not None:
            try:
                if old_w.winfo_exists():
                    old_w.destroy()
            except Exception:
                pass
        win = tk.Toplevel(self.root)
        win.title(f"Kết quả Tự chẩn đoán mạch (DIAG — {report['verdict']})")
        win.configure(bg=CLR_BG_APP)
        win.geometry("780x440")
        self._diag_win = win

        verdict = report["verdict"]
        hdr_bg = CLR_GREEN_SOFT if verdict == "PASS" else (CLR_AMBER_SOFT if verdict == "WARN" else CLR_RED_SOFT)
        hdr_fg = CLR_GREEN_DARK if verdict == "PASS" else (CLR_AMBER if verdict == "WARN" else CLR_RED_DARK)

        hdr = tk.Frame(win, bg=hdr_bg, highlightbackground=CLR_BORDER, highlightthickness=1, padx=10, pady=8)
        hdr.pack(side="top", fill="x", padx=8, pady=(8, 4))
        tk.Label(
            hdr,
            text=f"KẾT QUẢ DIAG: {verdict} — {report['verdict_vi']}",
            font=FONT_TITLE,
            bg=hdr_bg,
            fg=hdr_fg,
            anchor="w",
        ).pack(fill="x")

        foot = tk.Frame(win, bg=CLR_BG_APP, padx=8, pady=6)
        foot.pack(side="bottom", fill="x")

        def _copy_rep():
            lines_c = [f"DIAG: {verdict} — {report['verdict_vi']}"] + [f"- {t}" for _, t in report["findings"]]
            win.clipboard_clear()
            win.clipboard_append("\n".join(lines_c))

        ttk.Button(foot, text="Chép báo cáo", command=_copy_rep).pack(side="left")
        ttk.Button(foot, text="Đóng", style="Primary.TButton", command=win.destroy).pack(side="right")

        body = tk.Frame(win, bg=CLR_BG_CARD, highlightbackground=CLR_BORDER, highlightthickness=1, padx=6, pady=6)
        body.pack(side="top", fill="both", expand=True, padx=8, pady=4)
        txt = tk.Text(
            body,
            height=14,
            wrap="word",
            font=("Consolas", 9),
            bg=CLR_BG_SURFACE,
            fg=CLR_TEXT,
            relief="flat",
            padx=6,
            pady=6,
        )
        scr = ttk.Scrollbar(body, orient="vertical", command=txt.yview)
        txt.configure(yscrollcommand=scr.set)
        txt.pack(side="left", fill="both", expand=True)
        scr.pack(side="right", fill="y")
        txt.tag_configure("ok", foreground=CLR_GREEN_DARK, font=("Consolas", 9, "bold"))
        txt.tag_configure("warn", foreground=CLR_AMBER, background=CLR_AMBER_BG, font=("Consolas", 9, "bold"))
        txt.tag_configure("err", foreground=CLR_RED_DARK, background=CLR_RED_BG, font=("Consolas", 9, "bold"))
        txt.tag_configure("info", foreground=CLR_TEXT_SEC)
        for f_lvl, f_txt in report["findings"]:
            prefix = "[ĐẠT] " if f_lvl == "ok" else ("[LƯU Ý] " if f_lvl == "warn" else ("[LỖI] " if f_lvl == "err" else "[CT] "))
            txt.insert("end", prefix + f_txt + "\n", f_lvl)
        txt.configure(state="disabled")
        return win

    def _refresh_all_outputs_ui(self, *, force: bool = False) -> None:
        on_cnt = bin(self.out_mask & ALL_OUT_MASK).count("1") if self.connected else 0
        if not self.connected:
            self.mcu_status_var.set("MCU: Chưa kết nối · Bật 0/19")
        else:
            mode_vi = MCU_MODE_VI.get(str(self.mcu_mode).upper(), str(self.mcu_mode))
            self.mcu_status_var.set(f"MCU: {mode_vi} · Bật {on_cnt}/19")

        for pin in OUTPUT_PINS:
            idx = int(pin["idx"])
            is_high = bool((self.out_mask >> idx) & 1) if self.connected else False
            is_tested = (idx in self.out_tested) or is_high
            is_blink = self.connected and (
                self.mcu_mode == "BLINKALL"
                or (self.mcu_mode in ("BLINK", "WALK") and self.mcu_active_idx == idx)
            )
            state_key = (self.connected, is_high, is_tested, is_blink)
            if (not force) and self._rendered_out_state.get(idx) == state_key:
                continue
            self._rendered_out_state[idx] = state_key
            btn = self.out_buttons.get(idx)
            if btn is None:
                continue
            if not self.connected:
                sub = "CHƯA KẾT NỐI"
                bg, fg, abg, afg, bd_col = CLR_BG_BTN, CLR_TEXT_MUTED, CLR_BG_BTN_HOVER, CLR_TEXT, CLR_BORDER
            elif is_high:
                sub = "OUT 5V · NHÁY" if is_blink else "OUT 5V"
                bg, fg, abg, afg = CLR_GREEN, "#ffffff", CLR_GREEN_DARK, "#ffffff"
                bd_col = CLR_AMBER if is_blink else CLR_GREEN_DARK
            elif not is_tested:
                sub = "CHƯA TEST"
                bg, fg, abg, afg, bd_col = CLR_BG_BTN, CLR_TEXT_SEC, CLR_BG_BTN_HOVER, CLR_TEXT, CLR_BORDER_CTRL
            else:
                sub = "OUT 0V · NHÁY" if is_blink else "OUT 0V"
                bg, fg, abg, afg = CLR_OFF_GRAY, "#ffffff", CLR_TEXT_SEC, "#ffffff"
                bd_col = CLR_AMBER if is_blink else CLR_BORDER_CTRL
            btn.configure(
                text=f"{format_pin_label(pin)}\n{sub}",
                bg=bg,
                fg=fg,
                activebackground=abg,
                activeforeground=afg,
                highlightbackground=bd_col,
            )

    def _refresh_all_inputs_ui(self, *, force: bool = False) -> None:
        p_cnt = self.tracker.passed_count
        self.pass_progress_var.set(f"Đã đạt: {p_cnt} / {NUM_INPUTS} chân vào")
        self.pb_pass.configure(value=p_cnt)
        if p_cnt == NUM_INPUTS:
            self.lbl_pass_count.configure(bg=CLR_GREEN_SOFT, fg=CLR_GREEN_DARK)
        elif p_cnt > 0:
            self.lbl_pass_count.configure(bg=CLR_ACCENT_SOFT, fg=CLR_ACCENT)
        else:
            self.lbl_pass_count.configure(bg=CLR_BG_CARD, fg=CLR_TEXT)

        for pin in INPUT_PINS:
            idx = int(pin["idx"])
            bit = (self.in_mask >> idx) & 1
            cnt = self.tracker.counts[idx]
            is_pass = self.tracker.passed[idx]
            is_short = idx in self.tracker.short_suspects
            has_base = self.tracker.has_baseline
            state_key = (self.connected, has_base, bit, cnt, is_pass, is_short)
            if (not force) and self._rendered_in_state.get(idx) == state_key:
                continue
            self._rendered_in_state[idx] = state_key
            cell = self.in_cells.get(idx)
            if cell is None:
                continue

            if not self.connected:
                bg, border = CLR_BG_SURFACE, CLR_BORDER
                val_txt, vfg = "CHƯA KẾT NỐI", CLR_TEXT_MUTED
                st_txt, sfg, sfont = "Chưa test · Đếm: 0", CLR_TEXT_MUTED, FONT_CAP
            elif not has_base:
                bg, border = CLR_BG_SURFACE, CLR_BORDER
                val_txt, vfg = "CHƯA CÓ TÍN HIỆU", CLR_TEXT_MUTED
                st_txt, sfg, sfont = "Chưa test · Đếm: 0", CLR_TEXT_MUTED, FONT_CAP
            else:
                val_txt = "IN 5V" if bit == 1 else "IN 0V"
                if is_short:
                    bg, border = CLR_RED_SOFT, CLR_RED
                    vfg, sfg, sfont = CLR_RED_DARK, CLR_RED_DARK, FONT_CAP_B
                    st_txt = f"Đếm: {cnt} · CHẠM!"
                elif is_pass:
                    bg, border = CLR_GREEN_SOFT, CLR_GREEN
                    vfg, sfg, sfont = CLR_GREEN_DARK, CLR_GREEN_DARK, FONT_CAP_B
                    st_txt = f"Đếm: {cnt} · ĐẠT"
                elif cnt > 0:
                    bg, border = CLR_ACCENT_SOFT, CLR_ACCENT
                    vfg, sfg, sfont = CLR_ACCENT_DARK, CLR_ACCENT, FONT_CAP_B
                    st_txt = f"Đếm: {cnt}"
                else:
                    bg, border = CLR_BG_SURFACE, CLR_BORDER
                    vfg = CLR_ACCENT if bit == 1 else CLR_TEXT_SEC
                    st_txt, sfg, sfont = "Chưa test · Đếm: 0", CLR_TEXT_MUTED, FONT_CAP

            cell["box"].configure(bg=bg, highlightbackground=border)
            cell["bot"].configure(bg=bg)
            cell["name"].configure(bg=bg, fg=CLR_RED_DARK if is_short else CLR_TEXT)
            cell["val"].configure(bg=bg, fg=vfg, text=val_txt)
            cell["cnt"].configure(bg=bg, fg=sfg, font=sfont, text=st_txt)
            cell["pass"].configure(bg=bg, fg=sfg, text="")

    def poll_once(self) -> int:
        """Xử lý toàn bộ sự kiện UART trong hàng đợi (gọi bởi _poll_loop hoặc unit test)."""
        handled = 0
        for _ in range(64):
            try:
                ev = self.events.get_nowait()
            except queue.Empty:
                break
            handled += 1
            tag = ev[0]
            if tag == "line":
                self._handle_line(ev[1], ev[2])
            elif tag == "disconnect":
                self._log(str(ev[1]), "err")
                self.disconnect(silent=True)

        if self.connected:
            now = time.monotonic()
            if (now - self.last_ping_tx_ts) >= 2.0:
                self.last_ping_tx_ts = now
                self._send_cmd("PING", log_tx=False)
            last_alive = max(self.last_pong_ts, self.last_state_ts)
            if last_alive > 0.0 and (now - last_alive) > 3.5:
                self.ping_status_var.set("MẤT PHẢN HỒI STM32")
                self.lbl_ping.configure(bg=CLR_RED_SOFT, fg=CLR_RED_DARK)
        return handled

    def _poll_loop(self) -> None:
        self._poll_after_id = None
        try:
            self.poll_once()
        except Exception:
            pass
        try:
            if self.root.winfo_exists():
                self._poll_after_id = self.root.after(40 if self.connected else 80, self._poll_loop)
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Nhật ký UART gọn
    # ------------------------------------------------------------------
    def _log(self, msg: str, tag: str = "info") -> None:
        txt = getattr(self, "txt_log", None)
        if txt is None:
            return
        line = f"[{time.strftime('%H:%M:%S')}] {msg}\n"
        try:
            txt.configure(state="normal")
            txt.insert("end", line, tag)
            n_lines = int(txt.index("end-1c").split(".")[0])
            if n_lines > 400:
                txt.delete("1.0", f"{n_lines - 300}.0")
            txt.see("end")
            txt.configure(state="disabled")
        except Exception:
            pass

    def clear_log(self) -> None:
        try:
            self.txt_log.configure(state="normal")
            self.txt_log.delete("1.0", "end")
            self.txt_log.configure(state="disabled")
        except Exception:
            pass

    def copy_log(self) -> None:
        try:
            content = self.txt_log.get("1.0", "end-1c")
            self.root.clipboard_clear()
            self.root.clipboard_append(content)
            self._log("Đã sao chép Log UART vào clipboard.", "info")
        except Exception:
            pass

    def _on_close(self) -> None:
        if self._poll_after_id is not None:
            try:
                self.root.after_cancel(self._poll_after_id)
            except Exception:
                pass
            self._poll_after_id = None
        try:
            if self.connected:
                self.link.send_line("STOP")
        except Exception:
            pass
        self.disconnect(silent=True)
        try:
            self.root.destroy()
        except Exception:
            pass


# ======================================================================
# High-DPI & Khởi chạy an toàn không bị Taskbar che
# ======================================================================
def _enable_dpi_awareness() -> None:
    if sys.platform != "win32":
        return
    try:
        import ctypes
        try:
            if ctypes.windll.user32.SetProcessDpiAwarenessContext(ctypes.c_void_p(-4)):
                return
        except Exception:
            pass
        try:
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
            return
        except Exception:
            pass
        ctypes.windll.user32.SetProcessDPIAware()
    except Exception:
        pass


def _get_workarea(root: tk.Tk) -> tuple[int, int, int, int]:
    sw, sh = int(root.winfo_screenwidth()), int(root.winfo_screenheight())
    if sys.platform == "win32":
        try:
            import ctypes
            import ctypes.wintypes as wt

            rc = wt.RECT()
            if ctypes.windll.user32.SystemParametersInfoW(0x0030, 0, ctypes.byref(rc), 0):
                return (int(rc.left), int(rc.top), max(900, int(rc.right - rc.left)), max(600, int(rc.bottom - rc.top)))
        except Exception:
            pass
    return (0, 0, sw, max(600, sh - 48))


def main() -> int:
    _enable_dpi_awareness()
    root = tk.Tk()
    dpi_scale = max(1.0, min(1.5, float(root.winfo_fpixels("1i")) / 96.0))
    wx, wy, aw, ah = _get_workarea(root)
    w = min(int(round(1350 * dpi_scale)), max(1160, aw - 16))
    h = min(int(round(750 * dpi_scale)), max(640, ah - 24))
    px = wx + max(0, (aw - w) // 2)
    py = wy + max(0, (ah - h) // 2)
    root.geometry(f"{w}x{h}+{px}+{py}")
    DominoTestApp(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
