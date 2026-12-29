# -*- coding: utf-8 -*-
"""Ghép chữ tiếng Việt chuẩn QĐ 31/2002/QĐ-BGDĐT (lưới ô li 0,5u, 34 chữ cái + 5 dấu thanh)
tự chứa 100% trong `E:\\DATN\\code\\STM32\\lqr\\python\\modules\\ghep_chu\\`.

Đấu nối trực tiếp với động học & IK sẵn có của dự án:
`modules/dh_nghich.py`, `modules/dh_thuan.py`, `modules/thong_so_robot.py`.
Không ghi file Excel tạm ra đĩa; không phụ thuộc bất kỳ thư mục ngoài nào.
"""
from __future__ import annotations

import copy
import json
import math
import threading
import time
import unicodedata
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from . import DATA_DIR, chu_hoan_thien, do_dam_net, goc_but
from .he_truc import R_sang_rpy_deg_lien_tuc, giay_sang_base, rpy_deg_sang_R
from .quy_dao import QuyDao

CONFIG_PATH = DATA_DIR / "ti_le_chu_viet.json"
TOOL_CONFIG_PATH = DATA_DIR / "tool_config.json"

KHO_GIAY_VUNG_VIET_MM: Dict[str, Tuple[float, float]] = {
    "A4": (267.0, 180.0),  # A4 ngang 297x210 mm trừ lề 15 mm mỗi cạnh
    "A3": (400.0, 267.0),  # A3 ngang 420x297 mm trừ lề 15 mm mỗi cạnh
}

_LOCK = threading.RLock()
_CFG_CACHE: Optional[Dict[str, Any]] = None
_CFG_MTIME_NS: Optional[int] = None
_TOOL_CFG_CACHE: Optional[Dict[str, Any]] = None

_CHU_CAI_THANH_PHAN_DAU_PHU = {"Ă", "Â", "Ê", "I", "Ô", "Ơ", "Ư"}

_COMB_TONE_MAP = {
    "\u0301": "DAU_SAC",
    "\u0300": "DAU_HUYEN",
    "\u0309": "DAU_HOI",
    "\u0303": "DAU_NGA",
    "\u0323": "DAU_NANG",
}


def doc_cau_hinh_ti_le_chu_viet() -> Dict[str, Any]:
    """Đọc bảng tỉ lệ và tham số bố cục QĐ 31/2002 từ `modules/ghep_chu_data/ti_le_chu_viet.json`."""
    global _CFG_CACHE, _CFG_MTIME_NS
    with _LOCK:
        if not CONFIG_PATH.is_file():
            raise FileNotFoundError(f"Không tìm thấy cấu hình tỉ lệ chữ: {CONFIG_PATH}")
        st_mtime = CONFIG_PATH.stat().st_mtime_ns
        if _CFG_CACHE is not None and _CFG_MTIME_NS == st_mtime:
            return copy.deepcopy(_CFG_CACHE)
        data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        _CFG_CACHE = data
        _CFG_MTIME_NS = st_mtime
        return copy.deepcopy(data)


def doc_cau_hinh_tool() -> Dict[str, Any]:
    """Đọc mặc định `robot_d1_export` từ `modules/ghep_chu_data/tool_config.json`."""
    global _TOOL_CFG_CACHE
    with _LOCK:
        if _TOOL_CFG_CACHE is None:
            if TOOL_CONFIG_PATH.is_file():
                raw = json.loads(TOOL_CONFIG_PATH.read_text(encoding="utf-8"))
                _TOOL_CFG_CACHE = dict(raw.get("robot_d1_export") or {})
            else:
                _TOOL_CFG_CACHE = {}
        return copy.deepcopy(_TOOL_CFG_CACHE)


def lay_he_so_chu_cao_u(cfg_tbl: Optional[Dict[str, Any]] = None) -> float:
    tbl = cfg_tbl or doc_cau_hinh_ti_le_chu_viet()
    dv = tbl.get("don_vi_mac_dinh") or {}
    val = float(dv.get("he_so_chu_cao_u", 2.5))
    if val <= 1.0:
        raise ValueError(f"he_so_chu_cao_u phải > 1.0, nhận {val}")
    return val


def phan_tich_ky_tu_viet(ch: str) -> Dict[str, Any]:
    """Tách 1 ký tự tiếng Việt thành `base_tok` (vd `Ê`, `Ă`, `A`, `Đ`, `Y`) và `tone_key` (nếu có)."""
    if not ch or ch in (" ", "\n", "\t", "\r"):
        return {"token": ch, "base_tok": ch, "tone_key": None, "zone": None}
    c_up = unicodedata.normalize("NFC", str(ch).upper())
    if c_up == "Đ":
        return {"token": "Đ", "base_tok": "Đ", "tone_key": None, "zone": None}
    nfd = unicodedata.normalize("NFD", c_up)
    tone_key: Optional[str] = None
    kept: List[str] = []
    for sub in nfd:
        if sub in _COMB_TONE_MAP and tone_key is None:
            tone_key = _COMB_TONE_MAP[sub]
        else:
            kept.append(sub)
    base_tok = unicodedata.normalize("NFC", "".join(kept)) or c_up
    zone = ("BELOW" if tone_key == "DAU_NANG" else "ABOVE") if tone_key is not None else None
    return {"token": c_up, "base_tok": base_tok, "tone_key": tone_key, "zone": zone}


def kiem_tra_chuoi_ky_tu(chuoi: str) -> Tuple[bool, str, List[str]]:
    """Kiểm tra nhanh chuỗi đầu vào trước khi ghép -> (hop_le, thong_bao, ds_khong_ho_tro)."""
    txt = unicodedata.normalize("NFC", str(chuoi or ""))
    if not txt.strip():
        return False, "Hãy nhập chuỗi ký tự tiếng Việt (vd: HOA, VIỆT NAM).", []
    ho_tro = set(chu_hoan_thien.danh_sach_ho_tro())
    missing: List[str] = []
    has_char = False
    for ch in txt:
        if ch == "\n" or ch.isspace():
            continue
        has_char = True
        pt = phan_tich_ky_tu_viet(ch)
        if pt["base_tok"] not in ho_tro and ch not in missing:
            missing.append(ch)
        if pt["tone_key"] is not None and pt["tone_key"] not in ho_tro and ch not in missing:
            missing.append(ch)
    if not has_char:
        return False, "Chuỗi ký tự đang rỗng.", []
    if missing:
        return (
            False,
            f"Ký tự chưa có mẫu: {', '.join(repr(c) for c in missing)} "
            "(hỗ trợ 29 chữ cái tiếng Việt A..Y, Ă Â Đ Ê Ô Ơ Ư + 5 dấu thanh).",
            missing,
        )
    return True, "Chuỗi hợp lệ", []


def _spec_ky_tu(base_tok: str, cfg_tbl: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    tbl = cfg_tbl or doc_cau_hinh_ti_le_chu_viet()
    nhom = tbl.get("nhom_ky_tu") or {}
    key = unicodedata.normalize("NFC", str(base_tok).upper())
    if key in nhom:
        sp = dict(nhom[key])
    else:
        b2 = phan_tich_ky_tu_viet(key)["base_tok"]
        sp = dict(nhom[b2]) if b2 in nhom else {"y_bot_u": 0.0, "y_top_u": 1.0, "tong_cao_u": 1.0, "nhom": "1u"}
    he_so_cao = lay_he_so_chu_cao_u(tbl)
    nhom_name = str(sp.get("nhom", ""))
    if nhom_name == "2.5u_len":
        sp["y_bot_u"], sp["y_top_u"], sp["tong_cao_u"] = 0.0, float(he_so_cao), float(he_so_cao)
    elif nhom_name == "2.5u_xuong":
        sp["y_top_u"], sp["y_bot_u"], sp["tong_cao_u"] = 1.0, float(1.0 - he_so_cao), float(he_so_cao)
    return sp


def _robot_to_reading_canon(
    xyz_mm: np.ndarray, center_xy: Sequence[float] = (400.0, 0.0), paper_z: float = 0.0
) -> Tuple[np.ndarray, np.ndarray]:
    arr = np.asarray(xyz_mm, dtype=np.float64)
    xr = -(arr[:, 1] - float(center_xy[1]))
    yr = -(arr[:, 0] - float(center_xy[0]))
    zr = arr[:, 2] - float(paper_z)
    return np.column_stack([xr, yr]), zr


def tach_cac_doan_but_xuong(but_xuong: np.ndarray) -> List[Tuple[int, int]]:
    idx_pd = np.flatnonzero(np.asarray(but_xuong, dtype=bool))
    if len(idx_pd) == 0:
        return []
    cuts = np.flatnonzero(np.diff(idx_pd) > 1) + 1
    runs = np.split(idx_pd, cuts)
    return [(int(r[0]), int(r[-1]) + 1) for r in runs if len(r) > 0]


def lay_ky_tu_chuan(base_tok: str) -> Dict[str, Any]:
    return chu_hoan_thien.lay(unicodedata.normalize("NFC", str(base_tok).upper()), "V42.5", False)


def lay_dau_thanh_chuan(tone_key: str) -> Dict[str, Any]:
    return chu_hoan_thien.lay(str(tone_key).strip().upper(), "V42.5", True)


def _snap_luoi(val_mm: float, grid_step_mm: float) -> float:
    if grid_step_mm <= 1e-9:
        return float(val_mm)
    return float(round(float(val_mm) / grid_step_mm) * grid_step_mm)


def _cau_noi_nhac_but(
    p0: np.ndarray,
    rpy0: np.ndarray,
    p1: np.ndarray,
    rpy1: np.ndarray,
    *,
    lift_abs_mm: float = 12.0,
    speed_mm_s: float = 60.0,
    hz: float = 20.0,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    p0 = np.asarray(p0, dtype=np.float64)
    p1 = np.asarray(p1, dtype=np.float64)
    rpy0 = np.asarray(rpy0, dtype=np.float64)
    rpy1 = np.asarray(rpy1, dtype=np.float64)
    xy_dist = float(np.hypot(p1[0] - p0[0], p1[1] - p0[1]))
    d_rpy = (rpy1 - rpy0 + 180.0) % 360.0 - 180.0
    max_drpy = float(np.max(np.abs(d_rpy)))
    z_apex = max(float(p0[2]), float(p1[2]), float(lift_abs_mm))
    path_3d_est = xy_dist + abs(z_apex - float(p0[2])) + abs(z_apex - float(p1[2]))
    dur = max(1.35 * path_3d_est / max(speed_mm_s, 15.0), 0.30)
    n = max(
        int(math.ceil(dur * hz)),
        int(math.ceil(path_3d_est / 3.5)),
        int(math.ceil(max_drpy / 8.0)),
        6,
    )
    u = np.linspace(0.0, 1.0, n + 2)[1:-1]
    s = u ** 3 * (10.0 - 15.0 * u + 6.0 * u ** 2)
    xy_mid = p0[:2][None, :] + s[:, None] * (p1[:2] - p0[:2])[None, :]
    z_lin = p0[2] + s * (p1[2] - p0[2])
    z_arc = np.maximum(z_lin, z_lin + (z_apex - np.minimum(p0[2], p1[2])) * 0.45 * np.sin(np.pi * u) ** 0.7)
    z_arc = np.maximum(z_arc, np.where((u > 0.15) & (u < 0.85), max(lift_abs_mm * 0.65, 6.5), z_lin))
    p_mid = np.column_stack([xy_mid, z_arc])
    rpy_mid = rpy0[None, :] + s[:, None] * d_rpy[None, :]
    dt_arr = np.full(len(u), dur / max(len(u) + 1, 1), dtype=np.float64)
    return p_mid, rpy_mid, dt_arr


def _tinh_to_chuoi_dong_de_xuat(tokens_raw: Sequence[Dict[str, Any]], max_cols_u: float) -> str:
    words: List[str] = []
    cur: List[str] = []
    for t in tokens_raw:
        ch = t["raw_char"]
        if ch == "\n":
            if cur:
                words.append("".join(cur)); cur = []
            words.append("\n")
        elif ch.isspace():
            if cur:
                words.append("".join(cur)); cur = []
        else:
            cur.append(ch)
    if cur:
        words.append("".join(cur))
    lines_out: List[str] = [""]
    est_chars = max(int(max_cols_u // 1.25), 2)
    for w in words:
        if w == "\n":
            lines_out.append("")
            continue
        if not lines_out[-1]:
            lines_out[-1] = w
        elif len(lines_out[-1]) + 1 + len(w) <= est_chars:
            lines_out[-1] += " " + w
        else:
            lines_out.append(w)
    return "\\n".join(ln for ln in lines_out if ln)


def bo_cuc_va_ghep_ti_le(
    chuoi: str,
    co_chu_mm: float = 40.0,
    *,
    he_so_rong: float = 1.0,
    khoang_chu_u: Optional[float] = None,
    khoang_tu_u: Optional[float] = None,
    khoang_dong_u: Optional[float] = None,
    chieu_rong_dong_mm: float = 0.0,
    tu_xuong_dong: bool = False,
) -> Dict[str, Any]:
    """Đo, co giãn đồng dạng theo QĐ 31/2002 và đặt ký tự + dấu thanh lên lưới ô li 0,5u."""
    u = float(co_chu_mm)
    if u <= 0.0:
        raise ValueError(f"Chiều cao chữ a/o (1u) phải > 0 mm, nhận {u}")
    w_scale = float(he_so_rong)
    if w_scale <= 0.0:
        raise ValueError(f"Hệ số chiều rộng chữ phải > 0, nhận {w_scale}")

    cfg_tbl = doc_cau_hinh_ti_le_chu_viet()
    dv = cfg_tbl["don_vi_mac_dinh"]
    bc = cfg_tbl["bo_cuc_theo_u"]
    dt_cfg = cfg_tbl["dau_thanh"]
    he_so_cao_u = lay_he_so_chu_cao_u(cfg_tbl)

    gap_u = float(bc["khe_ho_ky_tu_u"]) if khoang_chu_u is None else float(khoang_chu_u)
    space_u = float(bc["khoang_cach_tu_u"]) if khoang_tu_u is None else float(khoang_tu_u)
    line_u = float(bc["khoang_cach_dong_u"]) if khoang_dong_u is None else float(khoang_dong_u)
    tone_collide_gap_u = float(bc.get("khe_tranh_va_cham_ngang_u", 0.15))
    snap_step_mm = float(dv.get("buoc_luoi_ngang_theo_u", 0.125)) * u

    tone_box_u = float(dt_cfg["o_vuong_u"])
    tone_gap_above_u = float(dt_cfg["khoang_cach_tren_u"])
    tone_gap_below_u = float(dt_cfg["khoang_cach_duoi_u"])
    dau_nang_max_u = float(dt_cfg.get("dau_nang_max_u", 0.22))

    txt_nfc = unicodedata.normalize("NFC", str(chuoi or ""))
    tokens: List[Dict[str, Any]] = []
    for raw_ch in txt_nfc:
        if raw_ch == "\n":
            tokens.append({"kind": "NL", "raw_char": "\n"})
        elif raw_ch.isspace():
            tokens.append({"kind": "SPACE", "raw_char": " "})
        else:
            pt = phan_tich_ky_tu_viet(raw_ch)
            glyph = lay_ky_tu_chuan(pt["base_tok"])
            spec = _spec_ky_tu(pt["base_tok"], cfg_tbl)
            y_bot_u = float(spec["y_bot_u"])
            y_top_u = float(spec["y_top_u"])
            span_u = max(y_top_u - y_bot_u, 1e-6)
            s_glyph = (span_u * u) / max(float(glyph["body_h"]), 1e-6)

            bbox = glyph["body_box"]
            anchor_x0 = float(bbox[0])
            anchor_y_base = float(bbox[1]) + (y_top_u / span_u) * float(glyph["body_h"])

            xy_rel = s_glyph * (np.asarray(glyph["xy_read"], dtype=np.float64) - np.array([anchor_x0, anchor_y_base]))
            if abs(w_scale - 1.0) > 1e-9:
                xy_rel[:, 0] *= w_scale
            pd_rel = np.asarray(glyph["but_xuong"], dtype=bool)
            body_rel = np.asarray(glyph["body_mask"], dtype=bool)
            ux0 = s_glyph * (float(glyph["upper_x_span"][0]) - anchor_x0) * w_scale
            ux1 = s_glyph * (float(glyph["upper_x_span"][1]) - anchor_x0) * w_scale

            all_pts_rel = xy_rel[pd_rel]
            full_x0, full_x1 = float(np.min(all_pts_rel[:, 0])), float(np.max(all_pts_rel[:, 0]))
            full_y0, full_y1 = float(np.min(all_pts_rel[:, 1])), float(np.max(all_pts_rel[:, 1]))

            body_pts_rel = xy_rel[body_rel]
            body_x0_rel, body_x1_rel = float(np.min(body_pts_rel[:, 0])), float(np.max(body_pts_rel[:, 0]))
            body_y0_rel, body_y1_rel = float(np.min(body_pts_rel[:, 1])), float(np.max(body_pts_rel[:, 1]))

            tone_obj = None
            if pt["tone_key"] is not None:
                tg = lay_dau_thanh_chuan(pt["tone_key"])
                max_side = max(float(tg["tone_w"]), float(tg["tone_h"]), 1e-6)
                if pt["tone_key"] == "DAU_NANG":
                    s_tone = min((dau_nang_max_u * u) / max_side, (tone_box_u * u) / max_side)
                else:
                    s_tone = (tone_box_u * u) / max_side
                t_center_raw = np.asarray(tg["center_raw"], dtype=np.float64)
                txy_rel = s_tone * (np.asarray(tg["xy_read"], dtype=np.float64) - t_center_raw[None, :])
                if abs(w_scale - 1.0) > 1e-9:
                    txy_rel[:, 0] *= w_scale
                t_pd_mask = np.asarray(tg["but_xuong"], dtype=bool)
                t_pd_pts = txy_rel[t_pd_mask]
                tw_s = float(np.max(t_pd_pts[:, 0]) - np.min(t_pd_pts[:, 0]))
                th_s = float(np.max(t_pd_pts[:, 1]) - np.min(t_pd_pts[:, 1]))
                cx_t_rel = 0.5 * (ux0 + ux1)
                if pt["zone"] == "ABOVE":
                    bot_t = full_y0 - tone_gap_above_u * u
                    cy_t_rel = bot_t - float(np.max(t_pd_pts[:, 1]))
                else:
                    top_t = max(0.0, body_y1_rel) + tone_gap_below_u * u
                    cy_t_rel = top_t - float(np.min(t_pd_pts[:, 1]))
                txy_placed_rel = txy_rel + np.array([cx_t_rel, cy_t_rel], dtype=np.float64)[None, :]
                t_placed_pd = txy_placed_rel[t_pd_mask]
                full_x0 = min(full_x0, float(np.min(t_placed_pd[:, 0])))
                full_x1 = max(full_x1, float(np.max(t_placed_pd[:, 0])))
                full_y0 = min(full_y0, float(np.min(t_placed_pd[:, 1])))
                full_y1 = max(full_y1, float(np.max(t_placed_pd[:, 1])))
                tone_obj = {
                    "tone_key": pt["tone_key"],
                    "zone": pt["zone"],
                    "s_tone": float(s_tone),
                    "tone_anchor_raw": t_center_raw.tolist(),
                    "tone_offset_rel": [float(cx_t_rel), float(cy_t_rel)],
                    "xy_rel": txy_placed_rel,
                    "z_abs": np.asarray(tg["z_abs"], dtype=np.float64),
                    "rpy_deg": np.asarray(tg["rpy_deg"], dtype=np.float64),
                    "t_s": np.asarray(tg["t_s"], dtype=np.float64) * max(float(s_tone), 0.35),
                    "but_xuong": t_pd_mask,
                    "w_mm": tw_s,
                    "h_mm": th_s,
                }

            tokens.append(
                {
                    "kind": "CHAR",
                    "raw_char": raw_ch,
                    "token": pt["token"],
                    "base_tok": pt["base_tok"],
                    "spec": spec,
                    "glyph": glyph,
                    "s_glyph": float(s_glyph),
                    "anchor_raw": [anchor_x0, anchor_y_base],
                    "xy_rel": xy_rel,
                    "z_abs": np.asarray(glyph["z_abs"], dtype=np.float64),
                    "rpy_deg": np.asarray(glyph["rpy_deg"], dtype=np.float64),
                    "t_s": np.asarray(glyph["t_s"], dtype=np.float64) * max(float(s_glyph), 0.35),
                    "but_xuong": pd_rel,
                    "body_mask": body_rel,
                    "body_x0_rel": body_x0_rel,
                    "body_x1_rel": body_x1_rel,
                    "ux0": float(ux0),
                    "ux1": float(ux1),
                    "full_box_rel": [full_x0, full_y0, full_x1, full_y1],
                    "body_y_rel": [body_y0_rel, body_y1_rel],
                    "tone": tone_obj,
                }
            )

    if not any(t["kind"] == "CHAR" for t in tokens):
        raise ValueError("Chuỗi ký tự rỗng")

    words_blk: List[Any] = []
    cur_word: List[Dict[str, Any]] = []
    for t in tokens:
        if t["kind"] == "CHAR":
            cur_word.append(t)
        else:
            if cur_word:
                words_blk.append(cur_word); cur_word = []
            if t["kind"] == "NL":
                words_blk.append("NL")
    if cur_word:
        words_blk.append(cur_word)

    gap_mm = gap_u * u
    req_body_gap_mm = max(gap_mm, 0.30 * u) if khoang_chu_u is None else gap_mm
    space_mm = space_u * u
    line_mm = line_u * u if khoang_dong_u is not None else max(line_u, 5.0) * u
    collide_mm = tone_collide_gap_u * u
    max_line_eff = float(chieu_rong_dong_mm) if (tu_xuong_dong and float(chieu_rong_dong_mm) > 0.0) else math.inf

    def _dat_tu_vao_dong(
        word_list: List[Dict[str, Any]], start_x: float, prev_full_boxes: List[List[float]]
    ) -> Tuple[List[float], float]:
        xs: List[float] = []
        cursor_x = float(start_x)
        prev_boxes = list(prev_full_boxes)
        prev_body_x1: Optional[float] = None
        for ch_obj in word_list:
            bx0 = float(ch_obj["body_x0_rel"])
            bx1 = float(ch_obj["body_x1_rel"])
            if prev_body_x1 is None:
                ox = _snap_luoi(cursor_x - bx0, snap_step_mm)
                while (ox + bx0) < (cursor_x - 1e-9):
                    ox += snap_step_mm
            else:
                ox = _snap_luoi(prev_body_x1 + req_body_gap_mm - bx0, snap_step_mm)
                while (ox + bx0) < (prev_body_x1 + req_body_gap_mm - 1e-9):
                    ox += snap_step_mm
            fb = ch_obj["full_box_rel"]
            while prev_boxes:
                pb = prev_boxes[-1]
                y_overlap = min(fb[3], pb[3]) - max(fb[1], pb[1]) > -1e-6
                if y_overlap and (ox + fb[0]) < (pb[2] + collide_mm - 1e-9):
                    ox += snap_step_mm
                else:
                    break
            xs.append(ox)
            prev_body_x1 = ox + bx1
            prev_boxes.append([ox + fb[0], fb[1], ox + fb[2], fb[3]])
        return xs, float(prev_body_x1 if prev_body_x1 is not None else start_x)

    lines_placed: List[List[Tuple[Dict[str, Any], float]]] = [[]]
    line_ends_x: List[float] = [0.0]
    line_full_boxes: List[List[List[float]]] = [[]]

    for wd in words_blk:
        if wd == "NL":
            lines_placed.append([])
            line_ends_x.append(0.0)
            line_full_boxes.append([])
            continue
        if not lines_placed[-1]:
            start_try = 0.0
            prev_boxes_try: List[List[float]] = []
        else:
            start_try = _snap_luoi(line_ends_x[-1] + space_mm, snap_step_mm)
            prev_boxes_try = line_full_boxes[-1]
        xs_try, end_try = _dat_tu_vao_dong(wd, start_try, prev_boxes_try)
        if lines_placed[-1] and (end_try > max_line_eff + 1e-6):
            lines_placed.append([])
            line_ends_x.append(0.0)
            line_full_boxes.append([])
            xs_try, end_try = _dat_tu_vao_dong(wd, 0.0, [])
        for ch_obj, ox in zip(wd, xs_try):
            fb = ch_obj["full_box_rel"]
            lines_placed[-1].append((ch_obj, ox))
            line_full_boxes[-1].append([ox + fb[0], fb[1], ox + fb[2], fb[3]])
        line_ends_x[-1] = end_try

    placed_items: List[Dict[str, Any]] = []
    lo_all = np.array([math.inf, math.inf], dtype=np.float64)
    hi_all = np.array([-math.inf, -math.inf], dtype=np.float64)
    baselines_raw: List[float] = []
    y_base_cur = 0.0
    for line_idx, line_items in enumerate(lines_placed):
        if not line_items:
            y_base_cur += line_mm
            continue
        baselines_raw.append(y_base_cur)
        for ch_obj, ox in line_items:
            fb = ch_obj["full_box_rel"]
            lo_all[0] = min(lo_all[0], ox + fb[0])
            lo_all[1] = min(lo_all[1], y_base_cur + fb[1])
            hi_all[0] = max(hi_all[0], ox + fb[2])
            hi_all[1] = max(hi_all[1], y_base_cur + fb[3])
            placed_items.append(
                {"line_idx": line_idx, "origin_x": float(ox), "baseline_y": float(y_base_cur), "char": ch_obj}
            )
        y_base_cur += line_mm

    center_shift = -0.5 * (lo_all + hi_all)
    xy_parts: List[np.ndarray] = []
    z_parts: List[np.ndarray] = []
    rpy_parts: List[np.ndarray] = []
    t_parts: List[np.ndarray] = []
    pd_parts: List[bool] = []
    per_char_records: List[Dict[str, Any]] = []

    t_cur = 0.0
    last_end_p: Optional[np.ndarray] = None
    last_end_rpy: Optional[np.ndarray] = None

    for item in placed_items:
        ch_obj = item["char"]
        ox_f = float(item["origin_x"] + center_shift[0])
        oy_f = float(item["baseline_y"] + center_shift[1])
        origin_cell = np.array([ox_f, oy_f], dtype=np.float64)

        xy_ch = ch_obj["xy_rel"] + origin_cell[None, :]
        z_ch = ch_obj["z_abs"].copy()
        rpy_ch = ch_obj["rpy_deg"].copy()
        t_ch = ch_obj["t_s"].copy()
        pd_ch = ch_obj["but_xuong"].copy()

        start_p = np.array([xy_ch[0, 0], xy_ch[0, 1], z_ch[0]], dtype=np.float64)
        if last_end_p is not None and last_end_rpy is not None:
            p_br, rpy_br, dt_br = _cau_noi_nhac_but(last_end_p, last_end_rpy, start_p, rpy_ch[0])
            if len(p_br) > 0:
                xy_parts.append(p_br[:, :2])
                z_parts.append(p_br[:, 2])
                rpy_parts.append(rpy_br)
                t_b = t_cur + np.cumsum(dt_br)
                t_parts.append(t_b)
                pd_parts.extend([False] * len(p_br))
                t_cur = float(t_b[-1]) + 0.03

        idx_start = sum(len(a) for a in xy_parts)
        xy_parts.append(xy_ch)
        z_parts.append(z_ch)
        rpy_parts.append(rpy_ch)
        t_parts.append(t_cur + t_ch)
        pd_parts.extend(bool(b) for b in pd_ch)
        idx_end_base = idx_start + len(xy_ch)
        t_cur = float(t_parts[-1][-1]) + 0.03
        last_end_p = np.array([xy_ch[-1, 0], xy_ch[-1, 1], z_ch[-1]], dtype=np.float64)
        last_end_rpy = rpy_ch[-1].copy()

        tone_idx_range: Optional[List[int]] = None
        if ch_obj["tone"] is not None:
            tn = ch_obj["tone"]
            txy = tn["xy_rel"] + origin_cell[None, :]
            tz = tn["z_abs"].copy()
            trpy = tn["rpy_deg"].copy()
            tt = tn["t_s"].copy()
            tpd = tn["but_xuong"].copy()

            t_start_p = np.array([txy[0, 0], txy[0, 1], tz[0]], dtype=np.float64)
            p_br_t, rpy_br_t, dt_br_t = _cau_noi_nhac_but(last_end_p, last_end_rpy, t_start_p, trpy[0])
            if len(p_br_t) > 0:
                xy_parts.append(p_br_t[:, :2])
                z_parts.append(p_br_t[:, 2])
                rpy_parts.append(rpy_br_t)
                t_bt = t_cur + np.cumsum(dt_br_t)
                t_parts.append(t_bt)
                pd_parts.extend([False] * len(p_br_t))
                t_cur = float(t_bt[-1]) + 0.03

            t_i0 = sum(len(a) for a in xy_parts)
            xy_parts.append(txy)
            z_parts.append(tz)
            rpy_parts.append(trpy)
            t_parts.append(t_cur + tt)
            pd_parts.extend(bool(b) for b in tpd)
            t_i1 = t_i0 + len(txy)
            tone_idx_range = [t_i0, t_i1]
            t_cur = float(t_parts[-1][-1]) + 0.03
            last_end_p = np.array([txy[-1, 0], txy[-1, 1], tz[-1]], dtype=np.float64)
            last_end_rpy = trpy[-1].copy()

        spec = ch_obj["spec"]
        by_top_u = float((oy_f - (oy_f + ch_obj["body_y_rel"][0])) / u)
        by_bot_u = float((oy_f - (oy_f + ch_obj["body_y_rel"][1])) / u)
        per_char_records.append(
            {
                "raw_char": ch_obj["raw_char"],
                "token": ch_obj["token"],
                "base_tok": ch_obj["base_tok"],
                "line_idx": int(item["line_idx"]),
                "origin_x_mm": round(ox_f, 6),
                "baseline_y_mm": round(oy_f, 6),
                "scale_factor": round(float(ch_obj["s_glyph"]), 6),
                "anchor_raw": list(ch_obj["anchor_raw"]),
                "nhom": spec.get("nhom"),
                "muc_tieu_y_bot_u": float(spec["y_bot_u"]),
                "muc_tieu_y_top_u": float(spec["y_top_u"]),
                "muc_tieu_cao_u": float(spec["tong_cao_u"]),
                "thuc_te_y_bot_u": round(by_bot_u, 6),
                "thuc_te_y_top_u": round(by_top_u, 6),
                "thuc_te_cao_mm": round(float(ch_obj["body_y_rel"][1] - ch_obj["body_y_rel"][0]), 4),
                "be_rong_net_chuan_mm": float(ch_obj["glyph"].get("be_rong_net_chuan_mm", 5.6)),
                "ty_le_net_tren_u": round(float(ch_obj["glyph"].get("be_rong_net_chuan_mm", 5.6)) / u, 4),
                "base_idx_range": [idx_start, idx_end_base],
                "tone_idx_range": tone_idx_range,
                "tone_info": None
                if ch_obj["tone"] is None
                else {
                    "tone_key": ch_obj["tone"]["tone_key"],
                    "zone": ch_obj["tone"]["zone"],
                    "s_tone": round(float(ch_obj["tone"]["s_tone"]), 6),
                    "tone_origin_mm": [
                        round(ox_f + float(ch_obj["tone"]["tone_offset_rel"][0]), 6),
                        round(oy_f + float(ch_obj["tone"]["tone_offset_rel"][1]), 6),
                    ],
                    "w_mm": round(float(ch_obj["tone"]["w_mm"]), 3),
                    "h_mm": round(float(ch_obj["tone"]["h_mm"]), 3),
                },
            }
        )

    xy_all = np.vstack(xy_parts)
    z_all = np.concatenate(z_parts)
    rpy_all = np.vstack(rpy_parts)
    t_all = np.concatenate(t_parts)
    pd_all = np.asarray(pd_parts, dtype=bool)
    block_centered = [
        float(lo_all[0] + center_shift[0]),
        float(lo_all[1] + center_shift[1]),
        float(hi_all[0] + center_shift[0]),
        float(hi_all[1] + center_shift[1]),
    ]
    baselines_centered = [float(b + center_shift[1]) for b in baselines_raw]
    avg_stroke_w = float(np.mean([r["be_rong_net_chuan_mm"] for r in per_char_records]))
    if abs(he_so_cao_u - 2.5) <= 1e-6:
        cac_duong_u = list(dv.get("cac_duong_luoi_u", [-1.5, -1.0, 0.0, 1.0, 1.25, 1.5, 2.0, 2.5]))
    else:
        base_u = [x for x in dv.get("cac_duong_luoi_u", [-1.5, -1.0, 0.0, 1.0, 1.25, 1.5, 2.0, 2.5]) if abs(x - 2.5) > 1e-6 and abs(x + 1.5) > 1e-6]
        cac_duong_u = sorted(set(base_u + [round(1.0 - he_so_cao_u, 4), round(he_so_cao_u, 4)]))

    bo_cuc_out = {
        "u_mm": u,
        "he_so_chu_cao_u": float(he_so_cao_u),
        "he_so_rong": float(w_scale),
        "dong_dang": bool(abs(w_scale - 1.0) <= 1e-9),
        "o_li_mm": float(dv.get("o_li_theo_u", 0.5)) * u,
        "buoc_luoi_ngang_mm": snap_step_mm,
        "cac_duong_luoi_u": cac_duong_u,
        "xy_read": xy_all,
        "z_abs": z_all,
        "rpy_deg": rpy_all,
        "t_s": t_all,
        "but_xuong": pd_all,
        "block_box_read_mm": block_centered,
        "baselines_read_y_mm": baselines_centered,
        "center_shift_read_mm": [float(center_shift[0]), float(center_shift[1])],
        "char_records": per_char_records,
        "be_rong_net_tb_mm": round(avg_stroke_w, 3),
        "ty_le_net_tren_u": round(avg_stroke_w / u, 4),
        "canh_bao_net_manh": (avg_stroke_w / u) < 0.02 or (avg_stroke_w / u) > 0.25,
        "de_xuat_chia_dong_hint": _tinh_to_chuoi_dong_de_xuat(tokens, 6.0),
        "tokens": tokens,
    }
    bo_cuc_out["khe_ho_than_chu"] = tinh_khe_ho_than_chu_theo_tieng(bo_cuc_out)
    return bo_cuc_out


def tinh_khe_ho_than_chu_theo_tieng(bo_cuc: Dict[str, Any], nguon_u_toi_thieu: float = 0.30) -> Dict[str, Any]:
    u = float(bo_cuc["u_mm"])
    xy = np.asarray(bo_cuc["xy_read"], dtype=np.float64)
    recs = bo_cuc["char_records"]
    tokens = bo_cuc["tokens"]
    words: List[List[Tuple[Dict[str, Any], Dict[str, Any]]]] = []
    cur: List[Tuple[Dict[str, Any], Dict[str, Any]]] = []
    rec_idx = 0
    for tk in tokens:
        if tk.get("kind") == "CHAR":
            cur.append((recs[rec_idx], tk))
            rec_idx += 1
        elif cur:
            words.append(cur); cur = []
    if cur:
        words.append(cur)

    theo_tieng: List[Dict[str, Any]] = []
    min_all_mm: Optional[float] = None
    min_all_word = ""
    min_all_pair = ""
    for wd in words:
        word_str = "".join(r["raw_char"] for r, _ in wd)
        line_idx = int(wd[0][0]["line_idx"])
        min_w_mm: Optional[float] = None
        min_w_pair = ""
        for (ra, tka), (rb, tkb) in zip(wd, wd[1:]):
            if int(ra["line_idx"]) != int(rb["line_idx"]):
                continue
            ia0, ia1 = ra["base_idx_range"]
            ib0, ib1 = rb["base_idx_range"]
            pts_a = xy[ia0:ia1][np.asarray(tka["body_mask"], dtype=bool)]
            pts_b = xy[ib0:ib1][np.asarray(tkb["body_mask"], dtype=bool)]
            if len(pts_a) == 0 or len(pts_b) == 0:
                continue
            gap_x_mm = float(np.min(pts_b[:, 0]) - np.max(pts_a[:, 0]))
            dmat = np.linalg.norm(pts_a[:, None, :] - pts_b[None, :, :], axis=2)
            gap_mm = min(gap_x_mm, float(np.min(dmat)))
            if min_w_mm is None or gap_mm < min_w_mm:
                min_w_mm = gap_mm
                min_w_pair = f"{ra['raw_char']}-{rb['raw_char']}"
        if min_w_mm is not None:
            min_w_u = min_w_mm / max(u, 1e-9)
            dat_03u = bool(min_w_u >= float(nguon_u_toi_thieu) - 1e-6)
            if min_all_mm is None or min_w_mm < min_all_mm:
                min_all_mm, min_all_word, min_all_pair = min_w_mm, word_str, min_w_pair
            theo_tieng.append(
                {
                    "tieng": word_str,
                    "line_idx": line_idx,
                    "so_ky_tu": len(wd),
                    "khe_ho_nho_nhat_mm": round(float(min_w_mm), 3),
                    "khe_ho_nho_nhat_u": round(float(min_w_u), 4),
                    "cap_nho_nhat": min_w_pair,
                    "dat_03u": dat_03u,
                }
            )
        else:
            theo_tieng.append(
                {
                    "tieng": word_str,
                    "line_idx": line_idx,
                    "so_ky_tu": len(wd),
                    "khe_ho_nho_nhat_mm": None,
                    "khe_ho_nho_nhat_u": None,
                    "cap_nho_nhat": "",
                    "dat_03u": True,
                }
            )
    summary_parts = [
        f"{it['tieng']}:{it['khe_ho_nho_nhat_mm']:.2f}mm({it['khe_ho_nho_nhat_u']:.3f}u)[{it['cap_nho_nhat']}]"
        for it in theo_tieng
        if it["khe_ho_nho_nhat_mm"] is not None
    ]
    return {
        "nguon_toi_thieu_u": float(nguon_u_toi_thieu),
        "theo_tieng": theo_tieng,
        "khe_ho_nho_nhat_mm": None if min_all_mm is None else round(float(min_all_mm), 3),
        "khe_ho_nho_nhat_u": None if min_all_mm is None else round(float(min_all_mm / max(u, 1e-9)), 4),
        "tieng_nho_nhat": min_all_word,
        "cap_nho_nhat": min_all_pair,
        "dat_tat_ca_03u": all(bool(item["dat_03u"]) for item in theo_tieng),
        "khe_ho_theo_tieng_str": "; ".join(summary_parts),
    }


def chuyen_sang_he_robot_cung(
    bo_cuc: Dict[str, Any],
    *,
    letter_center_robot_mm: Sequence[float] = (400.0, 0.0),
    paper_z_robot_mm: float = 0.0,
    paper_yaw_deg: float = 0.0,
    z_offset_mm: float = 0.0,
    cfg_plane: Optional[Dict[str, Any]] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Biến đổi cứng toàn bộ quỹ đạo từ hệ đọc trên giấy (+x phải, +y xuống) sang hệ robot."""
    xy_r = np.asarray(bo_cuc["xy_read"], dtype=np.float64)
    z_abs = np.asarray(bo_cuc["z_abs"], dtype=np.float64)
    rpy_c = np.asarray(bo_cuc["rpy_deg"], dtype=np.float64)

    x0 = -xy_r[:, 1]
    y0 = -xy_r[:, 0]
    cfg = dict(
        cfg_plane or {},
        letter_center_robot_mm=list(letter_center_robot_mm),
        paper_z_robot_mm=float(paper_z_robot_mm),
        paper_yaw_deg=float(paper_yaw_deg),
    )
    R, center = giay_sang_base(cfg)
    if (cfg.get("paper_plane") or {}).get("enabled"):
        xyz_out = np.column_stack([x0, y0, z_abs]) @ R.T + center
        xyz_out[:, 2] += float(z_offset_mm)
        rpy_out = R_sang_rpy_deg_lien_tuc(R @ rpy_deg_sang_R(rpy_c), rpy_c[0] if len(rpy_c) else None)
    else:
        ct, st = float(R[0, 0]), float(R[1, 0])
        xyz_out = np.column_stack(
            [
                center[0] + (ct * x0 - st * y0),
                center[1] + (st * x0 + ct * y0),
                center[2] + float(z_offset_mm) + z_abs,
            ]
        )
        rpy_out = rpy_c.copy()
        rpy_out[:, 2] += float(paper_yaw_deg)
    return xyz_out, rpy_out


def kiem_tra_tam_voi_va_ik_ti_le(
    xyz_mm: np.ndarray,
    rpy_deg: np.ndarray,
    *,
    fast_reject: bool = False,
) -> Dict[str, Any]:
    """Kiểm tra tầm với hình học & giải IK liên tục bằng chính `modules/dh_nghich.py` + `modules/thong_so_robot.py`."""
    from modules import dh_nghich as ik_mod
    from modules import thong_so_robot as ts_mod

    a_mm = tuple(float(v) for v in ts_mod.A_MM)
    d_mm = tuple(float(v) for v in ts_mod.D_MM)
    l3_mm = math.hypot(a_mm[2], d_mm[3])
    tay = a_mm[1] + l3_mm + d_mm[5]
    r_tcp_max = float(getattr(ts_mod, "R_TCP_MAX_MM", a_mm[0] + tay))
    z_tcp_min = float(getattr(ts_mod, "Z_TCP_MIN_MM", d_mm[0] - tay))
    z_tcp_max = float(getattr(ts_mod, "Z_TCP_MAX_MM", d_mm[0] + tay))

    r_xy = np.hypot(xyz_mm[:, 0], xyz_mm[:, 1])
    r_3d = np.linalg.norm(xyz_mm, axis=1)
    tam_voi = {
        "r_xy_max_mm": round(float(r_xy.max()), 3),
        "r_3d_max_mm": round(float(r_3d.max()), 3),
        "r_tcp_max_gioi_han_mm": round(r_tcp_max, 3),
        "z_min_mm": round(float(xyz_mm[:, 2].min()), 3),
        "z_max_mm": round(float(xyz_mm[:, 2].max()), 3),
        "z_gioi_han_mm": [round(z_tcp_min, 3), round(z_tcp_max, 3)],
        "trong_tam_voi_hinh_hoc": bool(
            float(r_3d.max()) <= r_tcp_max + 1e-6
            and float(xyz_mm[:, 2].min()) >= z_tcp_min - 1e-6
            and float(xyz_mm[:, 2].max()) <= z_tcp_max + 1e-6
        ),
    }

    q0_rad = np.radians(np.asarray(ts_mod.Q_HOME_DO, dtype=np.float64))
    Rs = rpy_deg_sang_R(rpy_deg)

    # Kiểm tra nhanh tầm với cổ tay (vector hóa <0.2 ms) để loại tức thì các điểm chắc chắn ngoài tầm với
    # trước khi gọi ik_lien_tuc (tránh kích hoạt DLS 25 bước trên hàng trăm điểm ngoài tầm với).
    wc = xyz_mm - d_mm[5] * Rs[:, :, 2]
    e_vai = float(getattr(ik_mod, "E_VAI", 0.0))
    rho_sq = wc[:, 0] ** 2 + wc[:, 1] ** 2
    h_sq = rho_sq - e_vai * e_vai
    v_wc = wc[:, 2] - d_mm[0]
    h_val = np.sqrt(np.maximum(0.0, h_sq))
    d_pos = np.hypot(h_val - a_mm[0], v_wc)
    d_neg = np.hypot(-h_val - a_mm[0], v_wc)
    r_arm_max = a_mm[1] + l3_mm + 1e-3
    r_arm_min = abs(a_mm[1] - l3_mm) - 1e-3
    reach_pos = (d_pos <= r_arm_max) & (d_pos >= r_arm_min)
    reach_neg = (d_neg <= r_arm_max) & (d_neg >= r_arm_min)
    wc_ok = (h_sq >= -1e-9) & (reach_pos | reach_neg)
    bad_wc = np.flatnonzero(~wc_ok)

    if len(bad_wc) > 0:
        loi_ik = [(int(k), "ngoài tầm với cổ tay") for k in bad_wc]
        nhay_ik: List[Any] = []
        Q_rad = None
    else:
        if fast_reject:
            # Kiểm giải tích nhanh trên mẫu thưa (0 DLS) để loại sớm điểm vượt giới hạn khớp trong tìm kiếm nhị phân
            n_pts = len(xyz_mm)
            step = max(1, n_pts // 180)
            q_ref_l = q0_rad.tolist()
            for idx_s in range(0, n_pts, step):
                sols, reason_s = ik_mod._ik_8(Rs[idx_s], xyz_mm[idx_s], q_ref_l)
                if not sols:
                    return {
                        "tam_voi_robot": tam_voi,
                        "ik_info": {"ok": False, "status": "IK_FAILED", "failed_count": 1, "jump_count": 0},
                        "q_deg": None,
                        "vua_tam_voi_va_ik": False,
                    }
        Q_rad, loi_ik, nhay_ik = ik_mod.ik_lien_tuc(Rs, xyz_mm, q0_rad)

    q_min_margin_deg: Optional[float] = None
    if not loi_ik:
        q_deg: Optional[np.ndarray] = np.degrees(Q_rad)
        q_min = np.asarray(ts_mod.Q_MIN_DO, dtype=np.float64)
        q_max = np.asarray(ts_mod.Q_MAX_DO, dtype=np.float64)
        q_min_margin_deg = round(float(np.min(np.minimum(q_deg - q_min[None, :], q_max[None, :] - q_deg))), 3)
        q_range_deg = [[round(float(q_deg[:, j].min()), 3), round(float(q_deg[:, j].max()), 3)] for j in range(6)]
    else:
        q_deg = None
        q_range_deg = None

    failed_points = [
        {
            "index": int(k),
            "row_excel_1based": int(k) + 2,
            "xyz_mm": [round(float(v), 3) for v in xyz_mm[int(k)]],
            "rpy_deg": [round(float(v), 3) for v in rpy_deg[int(k)]],
            "reason": str(reason),
        }
        for k, reason in loi_ik[:50]
    ]
    branch_jumps = [
        {
            "index": int(k),
            "joint": int(j) + 1,
            "from_deg": round(float(np.degrees(a)), 3),
            "to_deg": round(float(np.degrees(b)), 3),
        }
        for k, j, a, b, *_ in nhay_ik[:50]
    ]
    ik_status = "IK_OK" if (not loi_ik and not nhay_ik) else ("IK_FAILED" if loi_ik else "IK_BRANCH_JUMP")
    ik_info = {
        "ok": len(loi_ik) == 0,
        "status": ik_status,
        "failed_count": int(len(loi_ik)),
        "failed_points": failed_points,
        "jump_count": int(len(nhay_ik)),
        "branch_jumps": branch_jumps,
        "q_range_deg": q_range_deg,
        "q_min_margin_deg": q_min_margin_deg,
        "dh": {
            "source": "modules/thong_so_robot.py",
            "a_mm": list(a_mm),
            "d_mm": list(d_mm),
            "alpha_deg": [float(v) for v in ts_mod.ALPHA_DO],
            "q_min_deg": [float(v) for v in ts_mod.Q_MIN_DO],
            "q_max_deg": [float(v) for v in ts_mod.Q_MAX_DO],
        },
    }
    return {
        "tam_voi_robot": tam_voi,
        "ik_info": ik_info,
        "q_deg": q_deg,
        "vua_tam_voi_va_ik": bool(tam_voi["trong_tam_voi_hinh_hoc"] and len(loi_ik) == 0 and len(nhay_ik) == 0),
    }


def tinh_de_xuat_khi_vuot_tam_voi(
    chuoi: str,
    co_chu_mm: float,
    *,
    he_so_rong: float = 1.0,
    letter_center_robot_mm: Sequence[float] = (400.0, 0.0),
    paper_z_robot_mm: float = 0.0,
    paper_yaw_deg: float = 0.0,
    z_offset_mm: float = 0.0,
    chieu_rong_dong_mm: float = 0.0,
    tu_xuong_dong: bool = False,
    cfg_plane: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Khi chữ vượt tầm với robot: KHÔNG tự thu nhỏ; tính cỡ u lớn nhất vừa và gợi ý chia dòng."""
    def _fits_u(u_test: float, line_w: float) -> bool:
        bc = bo_cuc_va_ghep_ti_le(
            chuoi,
            u_test,
            he_so_rong=he_so_rong,
            chieu_rong_dong_mm=line_w,
            tu_xuong_dong=bool(line_w > 0),
        )
        xyz, rpy = chuyen_sang_he_robot_cung(
            bc,
            letter_center_robot_mm=letter_center_robot_mm,
            paper_z_robot_mm=paper_z_robot_mm,
            paper_yaw_deg=paper_yaw_deg,
            z_offset_mm=z_offset_mm,
            cfg_plane=cfg_plane,
        )
        return bool(kiem_tra_tam_voi_va_ik_ti_le(xyz, rpy, fast_reject=True)["vua_tam_voi_va_ik"])

    de_xuat_dong = None
    words = [w for w in str(chuoi).replace("\n", " ").split(" ") if w]
    if len(words) > 1:
        for lw_cand in (260.0, 200.0, 150.0):
            bc_w = bo_cuc_va_ghep_ti_le(
                chuoi, co_chu_mm, he_so_rong=he_so_rong, chieu_rong_dong_mm=lw_cand, tu_xuong_dong=True
            )
            xyz_w, rpy_w = chuyen_sang_he_robot_cung(
                bc_w,
                letter_center_robot_mm=letter_center_robot_mm,
                paper_z_robot_mm=paper_z_robot_mm,
                paper_yaw_deg=paper_yaw_deg,
                z_offset_mm=z_offset_mm,
                cfg_plane=cfg_plane,
            )
            if kiem_tra_tam_voi_va_ik_ti_le(xyz_w, rpy_w, fast_reject=True)["vua_tam_voi_va_ik"]:
                n_lines = len(bc_w.get("baselines_read_y_mm") or [])
                de_xuat_dong = f"Chia dòng rộng ≤ {lw_cand:.0f} mm ({n_lines} dòng)"
                break
        if de_xuat_dong is None:
            n_lines = max(2, min(len(words), 4))
            de_xuat_dong = f"Chia {n_lines} dòng (~{math.ceil(len(words) / n_lines)} từ/dòng) kết hợp giảm u"
    else:
        de_xuat_dong = "1 từ quá dài — cần giảm chiều cao chữ u"

    lo, hi = 8.0, float(co_chu_mm)
    best_u = 0.0
    lw_ref = chieu_rong_dong_mm if tu_xuong_dong else 260.0
    if _fits_u(lo, lw_ref):
        best_u = lo
        for _ in range(10):
            mid = 0.5 * (lo + hi)
            if _fits_u(mid, lw_ref):
                best_u = mid
                lo = mid
            else:
                hi = mid

    return {
        "vuot_tam_voi": True,
        "tu_thu_nho": False,
        "u_yeu_cau_mm": round(float(co_chu_mm), 2),
        "u_max_vua_tam_voi_mm": round(float(best_u), 1),
        "de_xuat_chia_dong": de_xuat_dong,
        "thong_bao": (
            f"VƯỢT TẦM VỚI / IK ROBOT tại u = {co_chu_mm:g} mm (KHÔNG tự thu nhỏ). "
            f"Cỡ u lớn nhất vừa tầm với: {best_u:.1f} mm; {de_xuat_dong}."
        ),
    }


def kiem_tra_kho_giay_va_de_xuat(
    chuoi: str,
    co_chu_mm: float,
    kho_giay: Optional[str],
    block_box_read_mm: Sequence[float],
    *,
    he_so_rong: float = 1.0,
    vua_tam_voi_va_ik: bool = True,
    letter_center_robot_mm: Sequence[float] = (400.0, 0.0),
    paper_z_robot_mm: float = 0.0,
    paper_yaw_deg: float = 0.0,
    z_offset_mm: float = 0.0,
    cfg_plane: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    kg = str(kho_giay or "FREE").strip().upper()
    if kg not in KHO_GIAY_VUNG_VIET_MM:
        return {
            "kho_giay": "FREE",
            "vua_giay": True,
            "vua_tam_voi_va_ik": bool(vua_tam_voi_va_ik),
            "tu_thu_nho": False,
            "thong_bao": None,
        }
    w_lim, h_lim = KHO_GIAY_VUNG_VIET_MM[kg]
    blk = [float(x) for x in block_box_read_mm]
    w_blk = max(0.0, blk[2] - blk[0])
    h_blk = max(0.0, blk[3] - blk[1])
    vua_giay = bool(w_blk <= w_lim + 1e-6 and h_blk <= h_lim + 1e-6)
    if vua_giay and vua_tam_voi_va_ik:
        return {
            "kho_giay": kg,
            "vung_viet_mm": [w_lim, h_lim],
            "khoi_chu_mm": [round(w_blk, 1), round(h_blk, 1)],
            "vua_giay": True,
            "vua_tam_voi_va_ik": True,
            "tu_thu_nho": False,
            "u_yeu_cau_mm": round(float(co_chu_mm), 2),
            "u_max_mm": round(float(co_chu_mm), 1),
            "thong_bao": None,
        }

    def _eval_u(u_test: float) -> Tuple[bool, int]:
        bc_t = bo_cuc_va_ghep_ti_le(
            chuoi, u_test, he_so_rong=he_so_rong, chieu_rong_dong_mm=w_lim, tu_xuong_dong=True
        )
        bb = bc_t["block_box_read_mm"]
        n_lines = max(1, len(bc_t.get("baselines_read_y_mm") or []))
        if float(bb[2] - bb[0]) > w_lim + 1e-6 or float(bb[3] - bb[1]) > h_lim + 1e-6:
            return False, n_lines
        xyz_t, rpy_t = chuyen_sang_he_robot_cung(
            bc_t,
            letter_center_robot_mm=letter_center_robot_mm,
            paper_z_robot_mm=paper_z_robot_mm,
            paper_yaw_deg=paper_yaw_deg,
            z_offset_mm=z_offset_mm,
            cfg_plane=cfg_plane,
        )
        return bool(kiem_tra_tam_voi_va_ik_ti_le(xyz_t, rpy_t)["vua_tam_voi_va_ik"]), n_lines

    lo, hi, best_u, best_lines = 8.0, float(co_chu_mm), 0.0, 1
    ok_lo, lines_lo = _eval_u(lo)
    if ok_lo:
        best_u, best_lines = lo, lines_lo
        for _ in range(10):
            mid = 0.5 * (lo + hi)
            ok_mid, lines_mid = _eval_u(mid)
            if ok_mid:
                best_u, best_lines, lo = mid, lines_mid, mid
            else:
                hi = mid

    ly_do = []
    if not vua_giay:
        ly_do.append(f"khối chữ {w_blk:.1f}×{h_blk:.1f} mm > vùng viết {kg} ({w_lim:.0f}×{h_lim:.0f} mm)")
    if not vua_tam_voi_va_ik:
        ly_do.append("vượt tầm với / IK robot")
    msg = (
        f"KHÔNG VỪA {kg}: {' và '.join(ly_do)} tại u={co_chu_mm:g} mm. "
        f"u_max vừa {kg} & tầm với: {best_u:.1f} mm ({best_lines} dòng)."
    )
    return {
        "kho_giay": kg,
        "vung_viet_mm": [w_lim, h_lim],
        "khoi_chu_mm": [round(w_blk, 1), round(h_blk, 1)],
        "vua_giay": vua_giay,
        "vua_tam_voi_va_ik": bool(vua_tam_voi_va_ik),
        "tu_thu_nho": False,
        "u_yeu_cau_mm": round(float(co_chu_mm), 2),
        "u_max_mm": round(float(best_u), 1),
        "so_dong_de_xuat": int(best_lines),
        "thong_bao": msg,
    }


def tao_quy_dao_ti_le_chu_viet(
    chuoi: str,
    co_chu_mm: float = 40.0,
    *,
    he_so_rong: float = 1.0,
    khoang_chu_mm: Optional[float] = None,
    khoang_tu_mm: Optional[float] = None,
    khoang_dong_mm: Optional[float] = None,
    vi_tri_giay: Optional[Dict[str, Any]] = None,
    do_dam_net_bat: bool = True,
    chan_goc_but: bool = True,
) -> QuyDao:
    """Tạo `QuyDao` hoàn chỉnh trong RAM theo chuẩn QĐ 31/2002 + kiểm IK/tầm với trực tiếp qua `dh_nghich`."""
    t0 = time.perf_counter()
    ok_str, err_str, _ = kiem_tra_chuoi_ky_tu(chuoi)
    if not ok_str:
        raise ValueError(err_str)

    cfg_tbl = doc_cau_hinh_ti_le_chu_viet()
    bc_def = cfg_tbl["bo_cuc_theo_u"]
    tool_cfg = doc_cau_hinh_tool()

    vt = dict(vi_tri_giay or {})
    center_xy = vt.get("letter_center_robot_mm") or vt.get("tam_xy_mm") or tool_cfg.get("letter_center_robot_mm") or [400.0, 0.0]
    if "x_mm" in vt or "y_mm" in vt:
        center_xy = [float(vt.get("x_mm", center_xy[0])), float(vt.get("y_mm", center_xy[1]))]
    center_robot = [float(center_xy[0]), float(center_xy[1])]
    paper_z = float(vt.get("paper_z_robot_mm", vt.get("z_mm", tool_cfg.get("paper_z_robot_mm", 0.0))))
    paper_yaw = float(vt.get("paper_yaw_deg", vt.get("yaw_deg", tool_cfg.get("paper_yaw_deg", 0.0))))
    z_offset = float(vt.get("z_offset_mm", 0.0))

    raw_kg = str(vt.get("kho_giay", vt.get("sheet", "FREE")) or "FREE").strip().upper()
    if raw_kg in ("TỰ DO", "TU DO", "KHONG", "NONE", "UNLIMITED", ""):
        raw_kg = "FREE"
    kho_giay_chon = raw_kg if raw_kg in KHO_GIAY_VUNG_VIET_MM else "FREE"

    if kho_giay_chon in KHO_GIAY_VUNG_VIET_MM:
        chieu_rong_dong_mm = float(KHO_GIAY_VUNG_VIET_MM[kho_giay_chon][0])
        tu_xuong_dong = bool(vt.get("tu_xuong_dong", True))
    else:
        chieu_rong_dong_mm = 0.0
        tu_xuong_dong = bool(vt.get("tu_xuong_dong", False))

    u_val = float(co_chu_mm)
    k_chu_u = None if khoang_chu_mm is None else float(khoang_chu_mm) / max(u_val, 1e-6)
    k_tu_u = None if khoang_tu_mm is None else float(khoang_tu_mm) / max(u_val, 1e-6)
    k_dong_u = None if khoang_dong_mm is None else float(khoang_dong_mm) / max(u_val, 1e-6)

    bc = bo_cuc_va_ghep_ti_le(
        chuoi,
        co_chu_mm=u_val,
        he_so_rong=float(he_so_rong),
        khoang_chu_u=k_chu_u,
        khoang_tu_u=k_tu_u,
        khoang_dong_u=k_dong_u,
        chieu_rong_dong_mm=chieu_rong_dong_mm,
        tu_xuong_dong=tu_xuong_dong,
    )

    cfg_eff = {
        "letter_center_robot_mm": center_robot,
        "paper_z_robot_mm": paper_z,
        "paper_yaw_deg": paper_yaw,
        "z_offset_mm": z_offset,
        "paper_plane": dict(vt.get("paper_plane") or {}),
    }

    xyz_mm, rpy_deg = chuyen_sang_he_robot_cung(
        bc,
        letter_center_robot_mm=center_robot,
        paper_z_robot_mm=paper_z,
        paper_yaw_deg=paper_yaw,
        z_offset_mm=z_offset,
        cfg_plane=cfg_eff,
    )

    goc_but_info: Dict[str, Any] = {}
    if chan_goc_but:
        xyz_mm, rpy_deg, goc_but_info = goc_but.ap_dung(xyz_mm, rpy_deg, bc["but_xuong"], cfg_eff)

    khoang: List[Tuple[str, int, int]] = []
    for r in bc["char_records"]:
        khoang.append((str(r["base_tok"]), int(r["base_idx_range"][0]), int(r["base_idx_range"][1])))
        if r.get("tone_idx_range"):
            khoang.append(
                (str((r.get("tone_info") or {}).get("tone_key") or "dấu"), int(r["tone_idx_range"][0]), int(r["tone_idx_range"][1]))
            )
    dd_cfg = dict(cfg_tbl.get("do_dam_net") or {})
    dd_cfg["bat"] = bool(do_dam_net_bat)
    xyz_mm, do_dam_info = do_dam_net.ap_dung(xyz_mm, rpy_deg, cfg_eff, float(bc["u_mm"]), khoang, dd_cfg)

    chk = kiem_tra_tam_voi_va_ik_ti_le(xyz_mm, rpy_deg)
    canh_bao_tv = None
    if not chk["vua_tam_voi_va_ik"]:
        canh_bao_tv = tinh_de_xuat_khi_vuot_tam_voi(
            chuoi,
            u_val,
            he_so_rong=float(he_so_rong),
            letter_center_robot_mm=center_robot,
            paper_z_robot_mm=paper_z,
            paper_yaw_deg=paper_yaw,
            z_offset_mm=z_offset,
            chieu_rong_dong_mm=chieu_rong_dong_mm,
            tu_xuong_dong=tu_xuong_dong,
            cfg_plane=cfg_eff,
        )

    canh_bao_giay = kiem_tra_kho_giay_va_de_xuat(
        chuoi,
        u_val,
        kho_giay_chon,
        bc["block_box_read_mm"],
        he_so_rong=float(he_so_rong),
        vua_tam_voi_va_ik=bool(chk["vua_tam_voi_va_ik"]),
        letter_center_robot_mm=center_robot,
        paper_z_robot_mm=paper_z,
        paper_yaw_deg=paper_yaw,
        z_offset_mm=z_offset,
        cfg_plane=cfg_eff,
    )

    placement, origin = giay_sang_base(cfg_eff)
    reading = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64)
    R_rob_paper = (placement @ reading).tolist()
    t_rob_paper = origin.tolist()

    kc_u_eff = float(bc_def["khe_ho_ky_tu_u"]) if k_chu_u is None else float(k_chu_u)
    kt_u_eff = float(bc_def["khoang_cach_tu_u"]) if k_tu_u is None else float(k_tu_u)
    kd_u_eff = float(bc_def["khoang_cach_dong_u"]) if k_dong_u is None else float(k_dong_u)

    # Bề rộng nét mực mô phỏng tại từng điểm để vẽ xem trước
    press_mm = np.maximum(0.0, paper_z + z_offset - xyz_mm[:, 2])
    width_ink_mm = np.where(bc["but_xuong"], do_dam_net.width_from_press(press_mm), 0.0)
    ds_3d = np.linalg.norm(np.diff(xyz_mm, axis=0), axis=1) if len(xyz_mm) >= 2 else np.zeros(0, dtype=np.float64)
    s_arc_mm = np.r_[0.0, np.cumsum(ds_3d)]

    meta: Dict[str, Any] = {
        "chuoi": chuoi,
        "co_chu_mm": u_val,
        "he_so_rong": float(he_so_rong),
        "khoang_chu_mm": round(kc_u_eff * u_val, 4),
        "khoang_tu_mm": round(kt_u_eff * u_val, 4),
        "khoang_dong_mm": round(kd_u_eff * u_val, 4),
        "vi_tri_giay": {
            "letter_center_robot_mm": center_robot,
            "paper_z_robot_mm": paper_z,
            "paper_yaw_deg": paper_yaw,
            "z_offset_mm": z_offset,
            "kho_giay": kho_giay_chon,
            "wrap": tu_xuong_dong,
        },
        "goc_but": goc_but_info,
        "do_dam_net": do_dam_info,
        "ik": chk["ik_info"],
        "tam_voi_robot": chk["tam_voi_robot"],
        "vua_tam_voi_va_ik": bool(chk["vua_tam_voi_va_ik"]),
        "thoi_gian_tao_s": round(time.perf_counter() - t0, 4),
        "width_ink_mm": width_ink_mm,
        "s_arc_mm": s_arc_mm,
        "ti_le_chu_viet": {
            "bat": True,
            "chuan": "QD 31/2002/QD-BGDDT",
            "u_mm": float(bc["u_mm"]),
            "he_so_chu_cao_u": float(bc["he_so_chu_cao_u"]),
            "he_so_rong": float(bc["he_so_rong"]),
            "dong_dang": bool(bc["dong_dang"]),
            "o_li_mm": float(bc["o_li_mm"]),
            "khoang_chu_mm": round(kc_u_eff * u_val, 4),
            "khoang_tu_mm": round(kt_u_eff * u_val, 4),
            "khoang_dong_mm": round(kd_u_eff * u_val, 4),
            "cac_duong_luoi_u": bc["cac_duong_luoi_u"],
            "baselines_read_y_mm": bc["baselines_read_y_mm"],
            "block_box_read_mm": bc["block_box_read_mm"],
            "char_records": bc["char_records"],
            "be_rong_net_tb_mm": bc["be_rong_net_tb_mm"],
            "ty_le_net_tren_u": bc["ty_le_net_tren_u"],
            "canh_bao_net_manh": bc["canh_bao_net_manh"],
            "canh_bao_tam_voi": canh_bao_tv,
            "kho_giay": kho_giay_chon,
            "vung_viet_mm": list(KHO_GIAY_VUNG_VIET_MM[kho_giay_chon]) if kho_giay_chon in KHO_GIAY_VUNG_VIET_MM else None,
            "vua_giay": bool(canh_bao_giay["vua_giay"]),
            "canh_bao_kho_giay": canh_bao_giay if kho_giay_chon in KHO_GIAY_VUNG_VIET_MM else None,
            "T_robot_paper": {"R": R_rob_paper, "t_mm": t_rob_paper},
            "khe_ho_nho_nhat_mm": bc["khe_ho_than_chu"]["khe_ho_nho_nhat_mm"],
            "khe_ho_nho_nhat_u": bc["khe_ho_than_chu"]["khe_ho_nho_nhat_u"],
            "khe_ho_theo_tieng_str": bc["khe_ho_than_chu"]["khe_ho_theo_tieng_str"],
            "dat_khe_ho_03u": bc["khe_ho_than_chu"]["dat_tat_ca_03u"],
        },
    }

    qd = QuyDao(
        t_s=bc["t_s"],
        xyz_mm=xyz_mm,
        rpy_deg=rpy_deg,
        but_xuong=bc["but_xuong"],
        q_deg=chk["q_deg"],
        meta=meta,
    )
    qd.validate(check_consecutive_xyz=True, check_joint_limits=(chk["q_deg"] is not None))
    return qd


__all__ = [
    "KHO_GIAY_VUNG_VIET_MM",
    "doc_cau_hinh_ti_le_chu_viet",
    "doc_cau_hinh_tool",
    "lay_he_so_chu_cao_u",
    "phan_tich_ky_tu_viet",
    "kiem_tra_chuoi_ky_tu",
    "tach_cac_doan_but_xuong",
    "lay_ky_tu_chuan",
    "lay_dau_thanh_chuan",
    "bo_cuc_va_ghep_ti_le",
    "tinh_khe_ho_than_chu_theo_tieng",
    "chuyen_sang_he_robot_cung",
    "kiem_tra_tam_voi_va_ik_ti_le",
    "tinh_de_xuat_khi_vuot_tam_voi",
    "kiem_tra_kho_giay_va_de_xuat",
    "tao_quy_dao_ti_le_chu_viet",
]
