"""Thu vien doc va dung quy dao 29 chu cai & 5 dau thanh tieng Viet tu thu muc JSON+CSV (0_full kí tự).

Doc truc tiep:
- data_XY_ordered_29_chu.json (29 chu cai + _tone_marks + tone_anchors)
- data_Z_8_chu_tinh_chinh/chu_*_Z.csv (du lieu Z video da tinh chinh)

Ho tro 3 che do Z:
- var_z_neg3_to_0_lift15 : Z viet noi suy muot tu video CSV trong [z_write_min, z_write_max] (mac dinh [-3, 0]), nhac 15 mm
- fixed_z0_lift16        : Z viet co dinh 0 mm (hoac custom), nhac 16 mm
- custom_z               : Tuy chinh Z viet min/max & Z_lift tu do
"""

from __future__ import annotations

import copy
import csv
import json
import math
import unicodedata
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

MODE_VAR_Z_NEG3_0 = "var_z_neg3_to_0_lift15"
MODE_FIXED_Z0 = "fixed_z0_lift16"
MODE_CUSTOM = "custom_z"

_TONE_COMBINING = {
    "\u0301": "sac",
    "\u0300": "huyen",
    "\u0309": "hoi",
    "\u0303": "nga",
    "\u0323": "nang",
}
_STRUCTURAL_COMBINING = {"\u0302", "\u0306", "\u031b"}

_JSON_CACHE: Dict[str, dict] = {}
_CSV_CACHE: Dict[str, List[Tuple[int, float, str]]] = {}


def parse_vietnamese_char(ch: str) -> Tuple[str, Optional[str]]:
    """Tach ky tu tieng Viet NFC/NFD thanh (chu_co_so, ten_dau_thanh)."""
    s = unicodedata.normalize("NFD", str(ch))
    tones = [c for c in s if c in _TONE_COMBINING]
    structs = [c for c in s if c in _STRUCTURAL_COMBINING]
    base_raw = "".join(c for c in s if not unicodedata.combining(c))
    base = unicodedata.normalize("NFC", base_raw + "".join(structs)).lower()
    if len(tones) > 1:
        raise ValueError(f"Ký tự không hợp lệ (nhiều dấu thanh): {ch!r}")
    return base, (_TONE_COMBINING[tones[0]] if tones else None)


def load_json_library(folder_path: Path) -> Tuple[Dict[str, dict], Dict[str, dict]]:
    json_path = Path(folder_path) / "data_XY_ordered_29_chu.json"
    if not json_path.is_file():
        raise FileNotFoundError(f"Không tìm thấy tệp dữ liệu 29 chữ: {json_path}")
    key = str(json_path.resolve())
    raw = _JSON_CACHE.get(key)
    if raw is None:
        raw = json.loads(json_path.read_text(encoding="utf-8"))
        _JSON_CACHE[key] = raw
    glyphs = {k: v for k, v in raw.items() if not k.startswith("_")}
    tone_marks = raw.get("_tone_marks", {})
    return glyphs, tone_marks


def _resolve_char_entry(ch: str, glyphs: Dict[str, dict], tone_marks: Dict[str, dict]) -> dict:
    base, tone = parse_vietnamese_char(ch)
    if base not in glyphs:
        avail = ", ".join(glyphs.keys())
        raise ValueError(f"Thư viện 29 chữ chưa hỗ trợ ký tự {ch!r} (gốc {base!r}). Ký tự sẵn có: [{avail}]")
    entry = copy.deepcopy(glyphs[base])
    if tone is None:
        return entry
    anchors = entry.get("tone_anchors") or {}
    if tone not in tone_marks or tone not in anchors:
        raise ValueError(f"Không đặt được dấu '{tone}' lên chữ '{base}'.")
    base_sts = [list(s) for s in entry["strokes"]]
    typ = dict(entry.get("typographic") or {})
    if "video_stroke_indices" in typ:
        vid_count = len(typ["video_stroke_indices"])
    elif entry.get("video"):
        vid_count = len(base_sts)
    else:
        vid_count = 0

    # Chu 'i' mang dau thanh (sac/huyen/hoi/nga) bo cham tron phia tren de dat dau thanh
    if base == "i" and tone != "nang":
        base_sts = [base_sts[0]]
        vid_count = min(vid_count, 1)

    tx, ty = float(anchors[tone][0]), float(anchors[tone][1])
    tone_pts = [[float(p[0]) + tx, float(p[1]) + ty] for p in tone_marks[tone]["stroke"]]
    entry["letter"] = unicodedata.normalize("NFC", str(ch)).lower()
    entry["base_letter"] = base
    entry["tone"] = tone
    entry["strokes"] = base_sts + [tone_pts]
    typ["video_stroke_count"] = vid_count
    entry["typographic"] = typ
    return entry


def _load_video_z_segments(folder_path: Path, csv_name: str) -> List[np.ndarray]:
    """Doc cac doan Z_norm (phase == 'WRITE') tu data_Z_8_chu_tinh_chinh/chu_*_Z.csv."""
    csv_path = Path(folder_path) / "data_Z_8_chu_tinh_chinh" / csv_name
    if not csv_path.is_file():
        return []
    key = str(csv_path.resolve())
    records = _CSV_CACHE.get(key)
    if records is None:
        records = []
        with csv_path.open("r", encoding="utf-8-sig", newline="") as fh:
            for row in csv.DictReader(fh):
                if str(row.get("phase", "")).strip().upper() != "WRITE":
                    continue
                try:
                    frame = int(row["frame"])
                    z_norm_s = str(row.get("Z_norm", "")).strip()
                    z_raw_s = str(row.get("Z_ring_est_mm", "")).strip()
                    val = float(z_norm_s) if z_norm_s else float(z_raw_s)
                    if math.isfinite(val):
                        records.append((frame, val, "norm" if z_norm_s else "raw"))
                except Exception:
                    continue
        _CSV_CACHE[key] = records

    if not records:
        return []

    # Normalize raw if Z_norm wasn't explicitly provided
    vals = np.array([r[1] for r in records], dtype=np.float64)
    if records[0][2] == "raw":
        p_lo, p_hi = float(np.percentile(vals, 2.0)), float(np.percentile(vals, 98.0))
        vals = np.clip((vals - p_lo) / max(p_hi - p_lo, 1e-6), 0.0, 1.0)
    else:
        vals = np.clip(vals, 0.0, 1.0)

    # Split into contiguous WRITE frame runs
    segs: List[np.ndarray] = []
    cur_vals: List[float] = []
    prev_f: Optional[int] = None
    for (f, _, _), v in zip(records, vals):
        if prev_f is not None and f > prev_f + 1:
            if cur_vals:
                segs.append(np.asarray(cur_vals, dtype=np.float64))
            cur_vals = []
        cur_vals.append(float(v))
        prev_f = f
    if cur_vals:
        segs.append(np.asarray(cur_vals, dtype=np.float64))
    return segs


def _smooth_z_profile(arr: np.ndarray, passes: int = 3) -> np.ndarray:
    out = np.asarray(arr, dtype=np.float64).copy()
    if len(out) >= 5:
        for _ in range(passes):
            pad = np.r_[out[0], out[0], out, out[-1], out[-1]]
            out = (pad[:-4] + 4.0 * pad[1:-3] + 6.0 * pad[2:-2] + 4.0 * pad[3:-1] + pad[4:]) / 16.0
    return np.clip(out, 0.0, 1.0)


def _arc_length(pts: np.ndarray) -> np.ndarray:
    if len(pts) < 2:
        return np.zeros(len(pts), dtype=np.float64)
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]


def _resample_polyline_max_step(pts_xy: np.ndarray, z_vals: np.ndarray, max_step_mm: float) -> Tuple[np.ndarray, np.ndarray]:
    """Noi suy deu theo buoc max_step_mm giu nguyen dinh va bien dang Z."""
    if len(pts_xy) < 2:
        return pts_xy, z_vals
    out_xy = [pts_xy[0].tolist()]
    out_z = [float(z_vals[0])]
    for i in range(1, len(pts_xy)):
        dx = float(pts_xy[i, 0] - pts_xy[i - 1, 0])
        dy = float(pts_xy[i, 1] - pts_xy[i - 1, 1])
        dz = float(z_vals[i] - z_vals[i - 1])
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if dist > max_step_mm + 1e-6:
            n_sub = int(math.ceil(dist / max_step_mm))
            for k in range(1, n_sub):
                f = k / n_sub
                out_xy.append([pts_xy[i - 1, 0] + f * dx, pts_xy[i - 1, 1] + f * dy])
                out_z.append(float(z_vals[i - 1] + f * dz))
        out_xy.append(pts_xy[i].tolist())
        out_z.append(float(z_vals[i]))
    return np.asarray(out_xy, dtype=np.float64), np.asarray(out_z, dtype=np.float64)


def _quintic_3d_transfer(
    p_a: np.ndarray,
    z_a: float,
    p_b: np.ndarray,
    z_b: float,
    z_lift: float,
    step_mm: float = 2.0,
) -> Tuple[np.ndarray, List[str]]:
    """Tao chuyen net noi bo muot C2: nhac len z_lift -> ngang toi dau net moi -> ha xuong z_b."""
    pts: List[List[float]] = []
    evs: List[str] = []

    def add_ramp(x: float, y: float, z0: float, z1: float, ev: str, inc_start: bool, inc_end: bool) -> None:
        dz = abs(z1 - z0)
        if dz < 0.02:
            return
        n_seg = max(6, int(math.ceil(dz / 1.6)))
        us = np.linspace(0.0, 1.0, n_seg + 1)
        if not inc_start:
            us = us[1:]
        if not inc_end:
            us = us[:-1]
        for u in us:
            s = float(u * u * u * (10.0 + u * (-15.0 + 6.0 * u)))
            pts.append([x, y, float(z0 + s * (z1 - z0))])
            evs.append(ev)

    add_ramp(float(p_a[0]), float(p_a[1]), float(z_a), float(z_lift), "ROBOT_LIFT", False, True)
    dxy = float(math.hypot(p_b[0] - p_a[0], p_b[1] - p_a[1]))
    if dxy >= 0.02:
        n_tr = max(2, int(math.ceil(dxy / max(step_mm, 0.2))))
        us = np.linspace(0.0, 1.0, n_tr + 1)[1:]
        for u in us:
            s = float(u * u * u * (10.0 + u * (-15.0 + 6.0 * u)))
            pts.append([
                float(p_a[0] + s * (p_b[0] - p_a[0])),
                float(p_a[1] + s * (p_b[1] - p_a[1])),
                float(z_lift),
            ])
            evs.append("ROBOT_TRANSIT")
    add_ramp(float(p_b[0]), float(p_b[1]), float(z_lift), float(z_b), "ROBOT_LOWER", False, False)
    return (np.asarray(pts, dtype=np.float64), evs) if pts else (np.empty((0, 3), dtype=np.float64), [])


def build_placed_items_from_library(
    text: str,
    folder_path: Path,
    *,
    size_mode: str = "target_width",
    char_width_mm: float = 42.0,
    scale_percent: float = 100.0,
    max_char_height_mm: float = 95.0,
    spacing_mm: float = 8.0,
    word_gap_mm: float = 20.0,
    z_lift: float = 15.0,
    align_mode: str = "baseline",
    z_mode: str = MODE_VAR_Z_NEG3_0,
    z_write_min: Optional[float] = None,
    z_write_max: Optional[float] = None,
    step_mm: float = 2.0,
) -> Tuple[List[Dict[str, Any]], float, float, float]:
    """Dung tung ky tu dat san tren mat phang robot (chua can tam) de ghep cau noi chung."""
    glyphs, tone_marks = load_json_library(folder_path)
    is_fixed = (z_mode == MODE_FIXED_Z0)
    zw_lo = float(0.0 if is_fixed and z_write_min is None else (-3.0 if z_write_min is None else z_write_min))
    zw_hi = float(0.0 if (is_fixed and z_write_max is None) or z_write_max is None else z_write_max)
    if zw_lo > zw_hi:
        zw_lo, zw_hi = zw_hi, zw_lo
    z_span = zw_hi - zw_lo
    use_var_z = (not is_fixed) and (z_span > 1e-6)

    if z_lift < zw_hi + 1.0:
        raise ValueError(f"Độ cao nhấc bút Z_lift ({z_lift:g} mm) phải cao hơn Z viết ({zw_hi:g} mm) ít nhất 1 mm.")

    # Tokenize text
    tokens: List[Optional[str]] = []
    for raw_ch in unicodedata.normalize("NFC", text):
        if raw_ch.isspace():
            if tokens and tokens[-1] is not None:
                tokens.append(None)
            continue
        tokens.append(raw_ch)
    while tokens and tokens[-1] is None:
        tokens.pop()
    if not tokens:
        raise ValueError("Chuỗi ký tự rỗng.")

    resolved_entries: Dict[str, dict] = {}
    widths_raw: List[float] = []
    heights_raw: List[float] = []
    for tok in tokens:
        if tok is None or tok in resolved_entries:
            continue
        ent = _resolve_char_entry(tok, glyphs, tone_marks)
        resolved_entries[tok] = ent
        all_uv = np.vstack([np.asarray(s, dtype=np.float64) for s in ent["strokes"]])
        w_u = float(np.ptp(all_uv[:, 0]))
        h_v = float(np.ptp(all_uv[:, 1]))
        if w_u > 8.0:  # exclude narrow i/l from reference median width
            widths_raw.append(w_u)
        heights_raw.append(h_v)

    if size_mode == "scale_percent":
        sc_global = float(scale_percent) / 100.0
    else:
        ref_w = float(np.median(widths_raw)) if widths_raw else max(
            float(np.ptp(np.vstack(resolved_entries[t]["strokes"])[:, 0])) for t in resolved_entries
        )
        sc_global = float(char_width_mm) / max(ref_w, 1e-6)
        max_h_raw = max(heights_raw) if heights_raw else 25.0
        if max_char_height_mm > 5.0 and max_h_raw * sc_global > max_char_height_mm:
            sc_global = float(max_char_height_mm) / max_h_raw

    placed_items: List[Dict[str, Any]] = []
    y_cursor = 0.0
    prev_was_char = False

    for tok in tokens:
        if tok is None:
            if prev_was_char:
                y_cursor -= word_gap_mm
                prev_was_char = False
            continue
        if prev_was_char:
            y_cursor -= spacing_mm

        ent = resolved_entries[tok]
        strokes_uv = [np.asarray(s, dtype=np.float64) for s in ent["strokes"]]
        all_uv = np.vstack(strokes_uv)
        u_min, u_max = float(all_uv[:, 0].min()), float(all_uv[:, 0].max())
        v_min, v_max = float(all_uv[:, 1].min()), float(all_uv[:, 1].max())
        v_mid = 0.5 * (v_min + v_max)
        char_w_s = (u_max - u_min) * sc_global

        # Determine Z curves per stroke
        vid_info = ent.get("video")
        typ = ent.get("typographic") or {}
        if "video_stroke_count" in typ:
            vid_count = int(typ["video_stroke_count"])
        elif "video_stroke_indices" in typ:
            vid_count = len(typ["video_stroke_indices"])
        elif vid_info:
            vid_count = len(strokes_uv)
        else:
            vid_count = 0
        vid_count = max(0, min(vid_count, len(strokes_uv)))

        csv_segs: List[np.ndarray] = []
        if use_var_z and vid_count > 0 and vid_info and vid_info.get("csv"):
            csv_segs = _load_video_z_segments(folder_path, str(vid_info["csv"]))

        # If csv segment count doesn't match vid_count, concatenate and split by stroke arc length
        vid_z_norms: List[np.ndarray] = []
        if use_var_z and vid_count > 0 and csv_segs:
            if len(csv_segs) >= vid_count:
                vid_z_norms = [_smooth_z_profile(csv_segs[idx]) for idx in range(vid_count)]
            else:
                flat = np.concatenate(csv_segs)
                lens = [max(float(_arc_length(strokes_uv[idx])[-1]), 1e-6) for idx in range(vid_count)]
                tot_l = sum(lens)
                c0 = 0
                for idx in range(vid_count):
                    c1 = len(flat) if idx == vid_count - 1 else min(len(flat), c0 + max(2, int(round(len(flat) * lens[idx] / tot_l))))
                    sub = flat[c0:max(c0 + 2, c1)] if c0 < len(flat) else flat[-2:]
                    vid_z_norms.append(_smooth_z_profile(sub))
                    c0 = c1

        # Build XY robot coordinates (Left +Y -> Right -Y, Height +X) + Z + internal transfers
        char_pts_list: List[np.ndarray] = []
        char_evs: List[str] = []
        char_wmask_list: List[np.ndarray] = []

        for sid, st_uv in enumerate(strokes_uv):
            # Map paper (u, v) to robot (X, Y)
            st_x = (st_uv[:, 1] - (v_mid if align_mode == "center" else 0.0)) * sc_global
            st_y = y_cursor - (st_uv[:, 0] - u_min) * sc_global
            st_xy = np.column_stack([st_x, st_y])

            s_arc = _arc_length(st_xy)
            tot_s = max(float(s_arc[-1]), 1e-6)
            p_norm = s_arc / tot_s

            if not use_var_z:
                z_st = np.full(len(st_xy), zw_lo, dtype=np.float64)
            elif sid < len(vid_z_norms) and len(vid_z_norms[sid]) >= 2:
                zn_arr = vid_z_norms[sid]
                zn_samp = np.interp(p_norm, np.linspace(0.0, 1.0, len(zn_arr)), zn_arr)
                # Normalize within stroke/character band [zw_lo, zw_hi]
                lo_r, hi_r = float(zn_samp.min()), float(zn_samp.max())
                if hi_r - lo_r > 0.08:
                    zn_samp = (zn_samp - lo_r) / (hi_r - lo_r)
                z_st = zw_lo + z_span * np.clip(zn_samp, 0.0, 1.0)
            else:
                # Smooth C1 bowl for synthetic strokes / diacritics / tone marks
                in_w = np.where(p_norm < 0.24, 0.5 * (1.0 + np.cos(math.pi * np.minimum(1.0, p_norm / 0.24))), 0.0)
                out_w = np.where(p_norm > 0.74, 0.5 * (1.0 - np.cos(math.pi * np.maximum(0.0, (p_norm - 0.74) / 0.26))), 0.0)
                mod = np.clip(0.24 * in_w + 0.28 * out_w, 0.0, 1.0)
                z_st = zw_lo + z_span * mod

            # Keep corners (> 8 deg) and endpoints while filtering overly dense < 0.45 mm micro-samples
            keep = [0]
            for k in range(1, len(st_xy) - 1):
                p_prev = st_xy[keep[-1]]
                p_cur = st_xy[k]
                p_next = st_xy[k + 1]
                d_prev = float(math.hypot(p_cur[0] - p_prev[0], p_cur[1] - p_prev[1]))
                if d_prev < 0.005:
                    continue
                v1 = p_cur - p_prev
                v2 = p_next - p_cur
                n1 = float(math.hypot(v1[0], v1[1]))
                n2 = float(math.hypot(v2[0], v2[1]))
                is_corner = False
                if n1 > 1e-6 and n2 > 1e-6:
                    cos_ang = max(-1.0, min(1.0, float(v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)))
                    if cos_ang < 0.990:  # > ~8.1 deg turn
                        is_corner = True
                if is_corner or d_prev >= 0.45:
                    keep.append(k)
            if len(st_xy) > 1:
                if math.hypot(st_xy[-1, 0] - st_xy[keep[-1], 0], st_xy[-1, 1] - st_xy[keep[-1], 1]) < 0.005 and len(keep) > 1:
                    keep[-1] = len(st_xy) - 1
                else:
                    keep.append(len(st_xy) - 1)
            if len(keep) >= 2:
                st_xy = st_xy[keep]
                z_st = z_st[keep]
            st_xy_res, z_res = _resample_polyline_max_step(st_xy, z_st, step_mm)
            st_xyz = np.column_stack([st_xy_res, z_res])

            if char_pts_list:
                prev_end = char_pts_list[-1][-1]
                tr_pts, tr_evs = _quintic_3d_transfer(
                    prev_end[:2], prev_end[2], st_xyz[0, :2], st_xyz[0, 2], z_lift=z_lift, step_mm=step_mm
                )
                if len(tr_pts):
                    char_pts_list.append(tr_pts)
                    char_evs.extend(tr_evs)
                    char_wmask_list.append(np.zeros(len(tr_pts), dtype=bool))

            char_pts_list.append(st_xyz)
            char_evs.extend(["WRITE"] * len(st_xyz))
            char_wmask_list.append(np.ones(len(st_xyz), dtype=bool))

        y_cursor = y_cursor - char_w_s
        prev_was_char = True
        placed_items.append(
            {
                "char": unicodedata.normalize("NFC", tok).lower(),
                "pts": np.vstack(char_pts_list),
                "events": char_evs,
                "wmask": np.concatenate(char_wmask_list),
            }
        )

    return placed_items, zw_lo, zw_hi, float(z_lift)
