"""Bo ghep ky tu & kiem chung IK 6-DOF tu thu muc Excel/CSV hoac thu muc 29 chu (0_full kí tự).

Ho tro:
- Quet tu dong tat ca thu muc bo chu trong E:\\DATN\\code\\tool_ghep_ki_tu\\:
  * Thu muc chua data_XY_ordered_29_chu.json (nhu 0_full kí tự)
  * Thu muc chua cac tep .xlsx/.csv tung ky tu (nhu 1_Excel_..., 2_Excel_..., hoac thu muc tuy chon)
- Ghep chuoi ky tu tuan tu tu Trai (+Y) sang Phai (-Y) song song truc Y de robot,
  tu dong tao cau nhac but an toan o Z_lift giua cac chu, can tam (X=400, Y=0),
  bao toan dac tinh Z viet goc, kiem tra 100% IK 6-DOF chuan DK_robot (D6=136 mm),
  va xuat file .xlsx tuong thich 100% voi nut 'Nhap quy dao' cua realtime.py.
"""

from __future__ import annotations

import csv
import itertools
import math
import re
import sys
import unicodedata
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

sys.dont_write_bytecode = True

CODE_DIR = Path(__file__).resolve().parent
if str(CODE_DIR) not in sys.path:
    sys.path.insert(0, str(CODE_DIR))

import full_char_library as fcl  # noqa: E402

TOOL_PACKAGE_DIR = CODE_DIR.parent
TOOL_ROOT_DIR = TOOL_PACKAGE_DIR.parent
DEFAULT_OUTPUT_DIR = TOOL_ROOT_DIR / "quỹ đạo sau khi ghép"
DEFAULT_FULL_CHAR_DIR = TOOL_ROOT_DIR / "0_full kí tự"

# Thong so DH chuan cua robot that (khop 100% E:\DATN\code\DK_robot\python\modules\thong_so_robot.py)
DK_A_MM = (55.0, 320.0, 0.0, 0.0, 0.0, 0.0)
DK_D_MM = (130.0, 0.0, 0.0, 360.0, 0.0, 136.0)
DK_ALPHA_DO = (90.0, 0.0, 90.0, -90.0, 90.0, 0.0)
DK_Q_MIN_DO = (-170.0, 0.0, -60.0, -180.0, -120.0, -360.0)
DK_Q_MAX_DO = (170.0, 150.0, 90.0, 180.0, 120.0, 360.0)
DK_Q_HOME_DO = (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
DK_RPY_DEFAULT_DO = (180.0, 0.0, 0.0)

_TWO_PI = 2.0 * math.pi
_E_VAI = DK_D_MM[1] + DK_D_MM[2]
_L3 = math.hypot(DK_A_MM[2], DK_D_MM[3])
_PHI = math.atan2(DK_D_MM[3], DK_A_MM[2])
_Q_MIN_RAD = [math.radians(x) for x in DK_Q_MIN_DO]
_Q_MAX_RAD = [math.radians(x) for x in DK_Q_MAX_DO]
_JUMP_THRESH_RAD = math.radians(30.0)
_JUMP_PENALTY = 1e6

_COL_RE = {
    "x": re.compile(r"^x(?:\s*\(mm\)|\s*\[mm\]|_mm|_chi_tiet_mm)?$", re.IGNORECASE),
    "y": re.compile(r"^y(?:\s*\(mm\)|\s*\[mm\]|_mm|_chi_tiet_mm)?$", re.IGNORECASE),
    "z": re.compile(r"^z(?:\s*\(mm\)|\s*\[mm\]|_mm|_chi_tiet_mm)?$", re.IGNORECASE),
}


@dataclass
class FontSourceInfo:
    key: str
    label: str
    kind: str  # "folder" or "json_library"
    path: Path
    chars: List[str]
    char_files: Dict[str, Path]
    default_z_lift: float
    z_summary: str


@dataclass
class LoadedGlyph:
    char: str
    source_file: Path
    points: np.ndarray        # (N, 3) float64
    events: List[str]         # (N,) per-point event label
    write_mask: np.ndarray    # (N,) bool
    core_slice: Tuple[int, int]  # [start_idx, end_idx) excluding outer ENTRY_LOWER / EXIT_LIFT
    z_write_min: float
    z_write_max: float
    z_lift_source: float


def safe_excel_stem(text: str) -> str:
    raw = unicodedata.normalize("NFC", str(text)).strip()
    if not raw:
        return "quy_dao_ghep"
    cleaned = re.sub(r'[\\/:*?"<>|\r\n\t]+', "_", raw).strip(". ")
    cleaned = re.sub(r"\s+", "_", cleaned)
    return cleaned or "quy_dao_ghep"


def _normalize_char_token(stem: str) -> str:
    s = unicodedata.normalize("NFC", str(stem)).strip()
    low = s.lower()
    if low.startswith("chu_") and len(low) > 4:
        low = low[4:]
    return low


def _is_blank(v: Any) -> bool:
    return v is None or (isinstance(v, str) and not v.strip())


def _match_xyz_cols(row: Sequence[Any]) -> Optional[Tuple[int, int, int]]:
    names = [str(v).strip() if v is not None else "" for v in row]
    cols = []
    for ax in ("x", "y", "z"):
        pat = _COL_RE[ax]
        matches = [i for i, nm in enumerate(names) if nm and pat.match(nm)]
        if len(matches) != 1:
            return None
        cols.append(matches[0])
    return cols[0], cols[1], cols[2]


def _read_xyz_file_quick(fpath: Path) -> Tuple[np.ndarray, List[str], Optional[np.ndarray]]:
    """Read (N, 3) XYZ points and optional per-row events & timestamps from .xlsx or .csv."""
    suf = fpath.suffix.lower()
    if suf == ".csv":
        with fpath.open("r", encoding="utf-8-sig", newline="") as fh:
            rows = list(csv.reader(fh))
        rows = [r for r in rows if any(not _is_blank(c) for c in r)]
        if not rows:
            raise ValueError(f"Tệp CSV rỗng: {fpath.name}")
        cols = _match_xyz_cols(rows[0])
        start_r = 1 if cols is not None else 0
        if cols is None:
            cols = (0, 1, 2)
        pts_l = []
        for r in rows[start_r:]:
            if len(r) <= max(cols):
                continue
            pts_l.append([float(str(r[c]).strip().replace(",", ".")) for c in cols])
        pts = np.asarray(pts_l, dtype=np.float64)
        return pts, ["WRITE"] * len(pts), None

    from openpyxl import load_workbook

    wb = load_workbook(fpath, read_only=True, data_only=True)
    try:
        target_ws = None
        for prefer in ("XYZ_SPLINE", "POINTS_XYZ_MM"):
            if prefer in wb.sheetnames:
                target_ws = wb[prefer]
                break
        if target_ws is None:
            for sh in wb.worksheets:
                first = next(
                    (r for r in sh.iter_rows(values_only=True) if any(not _is_blank(v) for v in r)),
                    None,
                )
                if first is not None and _match_xyz_cols(first) is not None:
                    target_ws = sh
                    break
        if target_ws is None:
            target_ws = wb.active

        raw_rows = [r for r in target_ws.iter_rows(values_only=True) if any(not _is_blank(v) for v in r)]
        if not raw_rows:
            raise ValueError(f"File Excel '{fpath.name}' không có dữ liệu tọa độ.")
        cols = _match_xyz_cols(raw_rows[0])
        has_hdr = cols is not None
        if cols is None:
            cols = (0, 1, 2)
        pts_l = []
        for r in raw_rows[1 if has_hdr else 0 :]:
            if len(r) <= max(cols) or any(_is_blank(r[c]) for c in cols):
                continue
            pts_l.append([float(str(r[c]).strip().replace(",", ".")) for c in cols])
        pts = np.asarray(pts_l, dtype=np.float64)

        events: Optional[List[str]] = None
        times: Optional[np.ndarray] = None
        if "XYZ_2MM_THOI_GIAN_THUC" in wb.sheetnames:
            ws2 = wb["XYZ_2MM_THOI_GIAN_THUC"]
            r2 = [r for r in ws2.iter_rows(values_only=True) if any(not _is_blank(v) for v in r)]
            if len(r2) >= 2:
                hdr2 = [str(v).strip().lower() if v is not None else "" for v in r2[0]]
                ev_col = hdr2.index("event") if "event" in hdr2 else None
                t_col = hdr2.index("time_s") if "time_s" in hdr2 else None
                data2 = r2[1:]
                if len(data2) == len(pts):
                    if ev_col is not None:
                        events = [str(row[ev_col] or "WRITE") for row in data2]
                    if t_col is not None:
                        try:
                            times = np.array([float(row[t_col]) for row in data2], dtype=np.float64)
                        except Exception:
                            times = None
        if events is None:
            events = _infer_events_from_xyz(pts)
        return pts, events, times
    finally:
        wb.close()


def _infer_events_from_xyz(pts: np.ndarray) -> List[str]:
    """Infer ENTRY_LOWER, WRITE, TRANSFER, and EXIT_LIFT when explicit event column is absent."""
    n = len(pts)
    if n < 3:
        return ["WRITE"] * n
    z = pts[:, 2]
    z_max = float(np.max(z))
    z_min = float(np.min(z))
    z_span = z_max - z_min
    if z_span < 2.0:
        return ["WRITE"] * n

    events = ["WRITE"] * n
    z_lift_thresh = z_max - max(1.0, 0.25 * z_span)

    i_start = 0
    while i_start + 1 < n and np.hypot(pts[i_start + 1, 0] - pts[0, 0], pts[i_start + 1, 1] - pts[0, 1]) < 0.05:
        i_start += 1
    if i_start > 0 and z[0] >= z_lift_thresh and z[i_start] < z[0] - 1.0:
        for k in range(i_start):
            events[k] = "ROBOT_ENTRY_LOWER"

    i_end = n - 1
    while i_end - 1 > i_start and np.hypot(pts[i_end - 1, 0] - pts[-1, 0], pts[i_end - 1, 1] - pts[-1, 1]) < 0.05:
        i_end -= 1
    if i_end < n - 1 and z[-1] >= z_lift_thresh and z[i_end] < z[-1] - 1.0:
        for k in range(i_end + 1, n):
            events[k] = "ROBOT_EXIT_LIFT"

    for k in range(n):
        if events[k] == "WRITE" and z[k] >= z_lift_thresh:
            events[k] = "ROBOT_TRANSIT"
    return events


def load_glyph_from_file(ch: str, fpath: Path) -> LoadedGlyph:
    pts, events, _ = _read_xyz_file_quick(fpath)
    if len(pts) < 2 or not np.all(np.isfinite(pts)):
        raise ValueError(f"Tệp '{fpath.name}' không đủ điểm XYZ hợp lệ.")

    n = len(pts)
    w_mask = np.array([str(ev).upper().startswith("WRITE") for ev in events], dtype=bool)
    if not np.any(w_mask):
        z_max = float(np.max(pts[:, 2]))
        z_min = float(np.min(pts[:, 2]))
        w_mask = pts[:, 2] <= (z_min + max(0.5, 0.4 * (z_max - z_min)))
        if not np.any(w_mask):
            w_mask[:] = True

    w_indices = np.flatnonzero(w_mask)
    first_w = int(w_indices[0])
    last_w = int(w_indices[-1])

    c_start = first_w
    while c_start > 0 and str(events[c_start - 1]).upper() != "ROBOT_ENTRY_LOWER":
        c_start -= 1
    c_end = last_w + 1
    while c_end < n and str(events[c_end]).upper() != "ROBOT_EXIT_LIFT":
        c_end += 1

    z_w = pts[w_mask, 2]
    zw_min = float(np.min(z_w))
    zw_max = float(np.max(z_w))
    z_lift_src = float(np.max(pts[:, 2]))
    if z_lift_src <= zw_max + 0.5:
        z_lift_src = zw_max + 15.0

    return LoadedGlyph(
        char=ch,
        source_file=fpath,
        points=pts,
        events=events,
        write_mask=w_mask,
        core_slice=(c_start, c_end),
        z_write_min=zw_min,
        z_write_max=zw_max,
        z_lift_source=z_lift_src,
    )


def scan_folder_glyphs(folder_path: Path) -> FontSourceInfo:
    """Nhan dien thu muc bo chu: uu tien JSON+CSV (nhu 0_full kí tự) hoac bo file .xlsx/.csv tung ky tu."""
    folder_path = Path(folder_path)
    if not folder_path.is_dir():
        raise FileNotFoundError(f"Không tìm thấy thư mục chữ: {folder_path}")

    json_29 = folder_path / "data_XY_ordered_29_chu.json"
    if json_29.is_file():
        glyphs, _ = fcl.load_json_library(folder_path)
        chars = list(glyphs.keys())
        z_summary = "29 chữ cái + 5 dấu thanh tiếng Việt (Z video [-3..0] hoặc Z=0)"
        label = f"{folder_path.name} [{len(chars)} chữ + 5 dấu tiếng Việt | JSON+CSV]"
        return FontSourceInfo(
            key=str(folder_path.resolve()),
            label=label,
            kind="json_library",
            path=folder_path,
            chars=chars,
            char_files={},
            default_z_lift=15.0,
            z_summary=z_summary,
        )

    char_files: Dict[str, Path] = {}
    for ext in ("*.xlsx", "*.xlsm", "*.csv"):
        for fp in sorted(folder_path.glob(ext)):
            if fp.name.startswith("~$"):
                continue
            tok = _normalize_char_token(fp.stem)
            if tok and tok not in char_files:
                char_files[tok] = fp

    chars = sorted(char_files.keys())
    if not chars:
        raise ValueError(f"Thư mục '{folder_path.name}' không chứa tệp .xlsx/.csv ký tự hay thư viện JSON nào.")

    sample_g = load_glyph_from_file(chars[0], char_files[chars[0]])
    zw_lo = sample_g.z_write_min
    zw_hi = sample_g.z_write_max
    z_lift = round(sample_g.z_lift_source, 2)
    if abs(zw_hi - zw_lo) < 0.05:
        z_summary = f"Z viết cố định {zw_lo:g} mm, nhấc {z_lift:g} mm"
    else:
        z_summary = f"Z viết [{zw_lo:g}..{zw_hi:g}] mm, nhấc {z_lift:g} mm"

    label = f"{folder_path.name} [{len(chars)} chữ | {z_summary}]"
    return FontSourceInfo(
        key=str(folder_path.resolve()),
        label=label,
        kind="folder",
        path=folder_path,
        chars=chars,
        char_files=char_files,
        default_z_lift=z_lift,
        z_summary=z_summary,
    )


def discover_font_sources(root_dir: Path = TOOL_ROOT_DIR) -> List[FontSourceInfo]:
    """Quet tu dong moi thu muc bo chu trong E:\\DATN\\code\\tool_ghep_ki_tu (khong tao muc ao trung lap)."""
    sources: List[FontSourceInfo] = []
    skip_names = {
        TOOL_PACKAGE_DIR.name.lower(),
        DEFAULT_OUTPUT_DIR.name.lower(),
        "quỹ đạo sau khi ghép",
        "__pycache__",
    }
    if root_dir.is_dir():
        for sub in sorted(root_dir.iterdir(), key=lambda p: p.name.lower()):
            if not sub.is_dir() or sub.name.lower() in skip_names:
                continue
            has_json = (sub / "data_XY_ordered_29_chu.json").is_file()
            has_data = has_json or any(sub.glob("*.xlsx")) or any(sub.glob("*.csv"))
            if not has_data:
                continue
            try:
                sources.append(scan_folder_glyphs(sub))
            except Exception:
                continue

    if not sources:
        raise FileNotFoundError(f"Không tìm thấy thư mục bộ chữ nào trong {root_dir}")
    return sources


# ==============================================================================
# Analytical 6-DOF Kinematics matching DK_robot (D6 = 136.0 mm)
# ==============================================================================

def _wrap_rad(x: float) -> float:
    y = x - _TWO_PI * math.floor((x + math.pi) / _TWO_PI)
    return y + _TWO_PI if y <= -math.pi else y


def _rpy_deg_to_R(rx_deg: float, ry_deg: float, rz_deg: float) -> List[List[float]]:
    rx, ry, rz = math.radians(rx_deg), math.radians(ry_deg), math.radians(rz_deg)
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    return [
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
        [-sy, cy * sx, cy * cx],
    ]


def _into_limit(q: float, j: int, q_cur: float) -> Optional[float]:
    best = None
    lo, hi = _Q_MIN_RAD[j], _Q_MAX_RAD[j]
    for k in (-1, 0, 1):
        c = q + k * _TWO_PI
        if lo <= c <= hi and (best is None or abs(c - q_cur) < abs(best - q_cur)):
            best = c
    return best


def _ik_8_dk(R: List[List[float]], p: Sequence[float], q_cur: Sequence[float]) -> Tuple[List[List[float]], str]:
    a1, a2, d1, d6 = DK_A_MM[0], DK_A_MM[1], DK_D_MM[0], DK_D_MM[5]
    xc = p[0] - d6 * R[0][2]
    yc = p[1] - d6 * R[1][2]
    zc = p[2] - d6 * R[2][2]
    rho2 = xc * xc + yc * yc
    h2 = rho2 - _E_VAI * _E_VAI
    if h2 < -1e-12:
        return [], "ngoài tầm với"
    h = math.sqrt(max(h2, 0.0))
    sols: List[List[float]] = []
    limit_hit = False
    for sg in (1.0, -1.0):
        if rho2 < 1e-24:
            th1 = q_cur[0] + (0.0 if sg > 0.0 else math.pi)
            c1, s1 = math.cos(th1), math.sin(th1)
        else:
            c1 = (xc * sg * h - yc * _E_VAI) / rho2
            s1 = (yc * sg * h + xc * _E_VAI) / rho2
            th1 = math.atan2(s1, c1)
        u, v = xc * c1 + yc * s1 - a1, zc - d1
        cb = (u * u + v * v - a2 * a2 - _L3 * _L3) / (2.0 * a2 * _L3)
        if abs(cb) > 1.0 + 1e-12:
            continue
        cb = max(-1.0, min(1.0, cb))
        sb_abs = math.sqrt(max(0.0, 1.0 - cb * cb))
        for sb in (sb_abs, -sb_abs):
            th3 = math.atan2(sb, cb) + _PHI
            K, Ls = a2 + _L3 * cb, _L3 * sb
            th2 = math.atan2(v * K - u * Ls, u * K + v * Ls)
            c23, s23 = math.cos(th2 + th3), math.sin(th2 + th3)
            r11 = c1 * c23 * R[0][0] + s1 * c23 * R[1][0] + s23 * R[2][0]
            r12 = c1 * c23 * R[0][1] + s1 * c23 * R[1][1] + s23 * R[2][1]
            r13 = c1 * c23 * R[0][2] + s1 * c23 * R[1][2] + s23 * R[2][2]
            r21 = s1 * R[0][0] - c1 * R[1][0]
            r22 = s1 * R[0][1] - c1 * R[1][1]
            r23 = s1 * R[0][2] - c1 * R[1][2]
            r33 = c1 * s23 * R[0][2] + s1 * s23 * R[1][2] - c23 * R[2][2]
            s5 = math.hypot(r13, r23)
            for sw in (1.0, -1.0):
                if s5 < 1e-13:
                    th4 = q_cur[3] + (0.0 if sw > 0.0 else math.pi)
                    c4, s4 = math.cos(th4), math.sin(th4)
                else:
                    c4, s4 = sw * r13 / s5, sw * r23 / s5
                    th4 = math.atan2(s4, c4)
                th5 = math.atan2(c4 * r13 + s4 * r23, r33)
                th6 = math.atan2(-s4 * r11 + c4 * r21, -s4 * r12 + c4 * r22)
                q = [_into_limit(_wrap_rad(t), j, q_cur[j]) for j, t in enumerate((th1, th2, th3, th4, th5, th6))]
                if any(val is None for val in q):
                    limit_hit = True
                else:
                    sols.append([float(val) for val in q])  # type: ignore[arg-type]
    if sols:
        return sols, ""
    return [], "vượt giới hạn khớp" if limit_hit else "ngoài tầm với"


def fk_batch_dk(Q_rad: np.ndarray) -> np.ndarray:
    """Fast vectorized TCP XYZ for DK_robot DH parameters (D6=136 mm)."""
    q = np.asarray(Q_rad, dtype=np.float64)
    if q.ndim == 1:
        q = q[None, :]
    c1, s1 = np.cos(q[:, 0]), np.sin(q[:, 0])
    c2, s2 = np.cos(q[:, 1]), np.sin(q[:, 1])
    q23 = q[:, 1] + q[:, 2]
    c23, s23 = np.cos(q23), np.sin(q23)
    c4, s4 = np.cos(q[:, 3]), np.sin(q[:, 3])
    c5, s5 = np.cos(q[:, 4]), np.sin(q[:, 4])

    a1, a2 = DK_A_MM[0], DK_A_MM[1]
    d1, d4, d6 = DK_D_MM[0], DK_D_MM[3], DK_D_MM[5]
    s5c4 = s5 * c4
    w = a1 + a2 * c2 + d4 * s23
    h_mid = c23 * s5c4 + s23 * c5
    s_lat = s5 * s4
    w_h = w + d6 * h_mid
    d6_lat = d6 * s_lat
    out = np.empty((len(q), 3), dtype=np.float64)
    out[:, 0] = c1 * w_h + s1 * d6_lat
    out[:, 1] = s1 * w_h - c1 * d6_lat
    out[:, 2] = d1 + a2 * s2 - d4 * c23 + d6 * (s23 * s5c4 - c23 * c5)
    return out


def verify_ik_6dof_dk(points: np.ndarray) -> Dict[str, Any]:
    """Solve continuous DP 6-DOF IK using DK_robot parameters (D6=136 mm) and return diagnostics."""
    pts = np.asarray(points, dtype=np.float64)
    n = len(pts)
    if n == 0:
        raise ValueError("Chuỗi điểm trống.")
    R = _rpy_deg_to_R(*DK_RPY_DEFAULT_DO)
    q0 = [math.radians(x) for x in DK_Q_HOME_DO]

    cands: List[Optional[np.ndarray]] = []
    errors: List[Tuple[int, str]] = []
    for k in range(n):
        sols, reason = _ik_8_dk(R, pts[k].tolist(), q0)
        if not sols:
            errors.append((k, reason))
            cands.append(None)
            continue
        expanded = []
        for q in sols:
            opts = [
                [v] + [v + m * _TWO_PI for m in (-1, 1) if _Q_MIN_RAD[j] <= v + m * _TWO_PI <= _Q_MAX_RAD[j]]
                for j, v in enumerate(q)
            ]
            expanded.extend(itertools.product(*opts))
        cands.append(np.asarray(expanded, dtype=np.float64))

    if errors:
        idx0, rsn0 = errors[0]
        p0 = pts[idx0]
        raise ValueError(
            f"Lỗi IK 6-DOF tại {len(errors)}/{n} điểm (điểm đầu #{idx0 + 1}: "
            f"X={p0[0]:.1f}, Y={p0[1]:.1f}, Z={p0[2]:.1f} mm -> {rsn0}). "
            "Hãy giảm kích thước chữ hoặc thu gọn chuỗi ghép để nằm trong vùng làm việc robot."
        )

    cost = np.sum((cands[0] - np.asarray(q0)) ** 2, axis=1)  # type: ignore[operator]
    prev_ptr = []
    for k in range(1, n):
        d = cands[k - 1][:, None, :] - cands[k][None, :, :]  # type: ignore[index]
        tot = cost[:, None] + np.sum(d * d, axis=2) + _JUMP_PENALTY * (np.abs(d).max(axis=2) > _JUMP_THRESH_RAD)
        best_prev = np.argmin(tot, axis=0)
        prev_ptr.append(best_prev)
        cost = tot[best_prev, np.arange(len(best_prev))]

    Q = np.zeros((n, 6), dtype=np.float64)
    idx_b = int(np.argmin(cost))
    for k in range(n - 1, -1, -1):
        Q[k] = cands[k][idx_b]  # type: ignore[index]
        if k > 0:
            idx_b = int(prev_ptr[k - 1][idx_b])

    q_cur = q0
    for k in range(n):
        sols, _ = _ik_8_dk(R, pts[k].tolist(), q_cur)
        Q[k] = min(sols, key=lambda q: sum((a - b) ** 2 for a, b in zip(q, Q[k])))
        q_cur = Q[k].tolist()

    jumps = 0
    if n > 1:
        step_max = np.abs(np.diff(Q, axis=0)).max(axis=1)
        thresh = max(_JUMP_THRESH_RAD, 5.0 * float(np.median(step_max)))
        jumps = int(np.count_nonzero(step_max > thresh))

    if jumps > 0:
        raise ValueError(f"Quỹ đạo gây nhảy nhánh IK ({jumps} lần); hãy giảm bề rộng hoặc khoảng cách chữ.")

    q_deg = np.degrees(Q)
    fk_pts = fk_batch_dk(Q)
    fk_err_mm = float(np.max(np.linalg.norm(fk_pts - pts, axis=1)))
    min_sin_q5 = float(np.min(np.abs(np.sin(Q[:, 4]))))
    return {
        "passed": True,
        "status": "PASS_IK_6DOF_DK_ROBOT",
        "q_deg": q_deg,
        "fk_max_err_mm": fk_err_mm,
        "min_abs_sin_q5": min_sin_q5,
        "branch_jumps": jumps,
    }


# ==============================================================================
# C2 Quintic Ramp & Bridge Interpolation
# ==============================================================================

def _quintic_ramp_xyz(
    x: float,
    y: float,
    z_start: float,
    z_end: float,
    include_start: bool,
    include_end: bool,
    step_max_mm: float = 1.6,
) -> np.ndarray:
    dz = abs(float(z_end) - float(z_start))
    if dz < 0.02:
        return np.empty((0, 3), dtype=np.float64)
    n_seg = max(6, int(math.ceil(dz / max(step_max_mm, 0.2))))
    us = np.linspace(0.0, 1.0, n_seg + 1)
    if not include_start:
        us = us[1:]
    if not include_end:
        us = us[:-1]
    if len(us) == 0:
        return np.empty((0, 3), dtype=np.float64)
    s = us * us * us * (10.0 + us * (-15.0 + 6.0 * us))
    zs = float(z_start) + s * (float(z_end) - float(z_start))
    return np.column_stack([np.full_like(zs, x), np.full_like(zs, y), zs])


def _bridge_xy_at_z(
    p_start_xy: Tuple[float, float],
    p_end_xy: Tuple[float, float],
    z_lift: float,
    step_mm: float = 2.0,
) -> np.ndarray:
    dx = float(p_end_xy[0]) - float(p_start_xy[0])
    dy = float(p_end_xy[1]) - float(p_start_xy[1])
    dist = math.hypot(dx, dy)
    if dist < 0.02:
        return np.empty((0, 3), dtype=np.float64)
    n_seg = max(2, int(math.ceil(dist / max(step_mm, 0.2))))
    us = np.linspace(0.0, 1.0, n_seg + 1)
    s = us * us * us * (10.0 + us * (-15.0 + 6.0 * us))
    xs = float(p_start_xy[0]) + s * dx
    ys = float(p_start_xy[1]) + s * dy
    zs = np.full_like(xs, float(z_lift))
    return np.column_stack([xs, ys, zs])


def _append_points_dedup(
    pts_out: List[List[float]],
    meta_out: List[Tuple[str, int, str]],
    new_pts: np.ndarray,
    ch: str,
    char_idx: int,
    event_name: str,
    min_dist_mm: float = 0.005,
) -> None:
    for p in new_pts:
        px, py, pz = float(p[0]), float(p[1]), float(p[2])
        if pts_out:
            lx, ly, lz = pts_out[-1]
            if math.sqrt((px - lx) ** 2 + (py - ly) ** 2 + (pz - lz) ** 2) < min_dist_mm:
                continue
        pts_out.append([px, py, pz])
        meta_out.append((ch, char_idx, event_name))


def _resample_body_max_step(
    pts: np.ndarray, events: List[str], write_mask: np.ndarray, max_step_mm: float
) -> Tuple[np.ndarray, List[str], np.ndarray]:
    """Ensure no step inside a scaled glyph exceeds max_step_mm while preserving all original vertices."""
    if len(pts) < 2:
        return pts, events, write_mask
    out_p = [pts[0].tolist()]
    out_e = [events[0]]
    out_w = [bool(write_mask[0])]
    for i in range(1, len(pts)):
        p0 = pts[i - 1]
        p1 = pts[i]
        dist = float(np.linalg.norm(p1 - p0))
        if dist > max_step_mm + 1e-6:
            n_sub = int(math.ceil(dist / max_step_mm))
            for k in range(1, n_sub):
                f = k / n_sub
                out_p.append((p0 + f * (p1 - p0)).tolist())
                out_e.append(events[i])
                out_w.append(bool(write_mask[i] and write_mask[i - 1]))
        out_p.append(p1.tolist())
        out_e.append(events[i])
        out_w.append(bool(write_mask[i]))
    return np.asarray(out_p, dtype=np.float64), out_e, np.asarray(out_w, dtype=bool)


# ==============================================================================
# Main Stitching Pipeline (Folder Excel/CSV & Folder JSON+CSV 0_full kí tự)
# ==============================================================================

def _build_folder_placed_items(
    text: str,
    src_info: FontSourceInfo,
    *,
    size_mode: str,
    char_width_mm: float,
    scale_percent: float,
    max_char_height_mm: float,
    spacing_mm: float,
    word_gap_mm: float,
    z_lift: Optional[float],
    align_mode: str,
    step_mm: float,
) -> Tuple[List[Dict[str, Any]], float]:
    tokens: List[Optional[str]] = []
    missing: List[str] = []
    for raw_ch in text:
        if raw_ch.isspace():
            if tokens and tokens[-1] is not None:
                tokens.append(None)
            continue
        ch_low = raw_ch.lower()
        if ch_low not in src_info.char_files:
            if ch_low not in missing:
                missing.append(raw_ch)
        tokens.append(ch_low)

    while tokens and tokens[-1] is None:
        tokens.pop()
    if not tokens:
        raise ValueError("Chuỗi ký tự rỗng.")
    if missing:
        avail = ", ".join(src_info.chars)
        raise ValueError(
            f"Thư mục '{src_info.path.name}' chưa có ký tự: {', '.join(missing)}.\n"
            f"Các ký tự hiện có: [{avail}].\n"
            "(Hoặc chọn thư mục '0_full kí tự' để ghép đủ 29 chữ cái & dấu tiếng Việt.)"
        )

    glyph_cache: Dict[str, LoadedGlyph] = {}
    for tok in tokens:
        if tok is not None and tok not in glyph_cache:
            glyph_cache[tok] = load_glyph_from_file(tok, src_info.char_files[tok])

    eff_z_lift = float(src_info.default_z_lift if z_lift is None else z_lift)
    max_zw = max(g.z_write_max for g in glyph_cache.values())
    if eff_z_lift < max_zw + 1.0:
        raise ValueError(
            f"Độ cao nhấc bút Z_lift ({eff_z_lift:g} mm) phải cao hơn Z viết lớn nhất ({max_zw:g} mm) ít nhất 1 mm."
        )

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

        g = glyph_cache[tok]
        c0, c1 = g.core_slice
        core_pts = g.points[c0:c1].copy()
        core_events = list(g.events[c0:c1])
        core_wmask = g.write_mask[c0:c1].copy()

        w_pts = core_pts[core_wmask]
        x_min_raw, x_max_raw = float(w_pts[:, 0].min()), float(w_pts[:, 0].max())
        y_min_raw, y_max_raw = float(w_pts[:, 1].min()), float(w_pts[:, 1].max())
        h_raw = max(x_max_raw - x_min_raw, 1e-6)
        w_raw = max(y_max_raw - y_min_raw, 1e-6)

        if size_mode == "scale_percent":
            sc = float(scale_percent) / 100.0
        else:
            sc = float(char_width_mm) / w_raw
            if max_char_height_mm > 5.0 and h_raw * sc > max_char_height_mm:
                sc = float(max_char_height_mm) / h_raw

        cx_raw = 0.5 * (x_min_raw + x_max_raw)
        cy_raw = 0.5 * (y_min_raw + y_max_raw)
        scaled_pts = core_pts.copy()
        scaled_pts[:, 0] = (core_pts[:, 0] - cx_raw) * sc
        scaled_pts[:, 1] = (core_pts[:, 1] - cy_raw) * sc

        if abs(eff_z_lift - g.z_lift_source) > 0.05:
            non_w = ~core_wmask
            if np.any(non_w):
                src_span = max(g.z_lift_source - g.z_write_max, 0.5)
                dst_span = max(eff_z_lift - g.z_write_max, 0.5)
                ratio_z = dst_span / src_span
                scaled_pts[non_w, 2] = g.z_write_max + (core_pts[non_w, 2] - g.z_write_max) * ratio_z
                scaled_pts[non_w, 2] = np.minimum(scaled_pts[non_w, 2], eff_z_lift)

        scaled_pts, core_events, core_wmask = _resample_body_max_step(scaled_pts, core_events, core_wmask, step_mm)

        w_scaled = scaled_pts[core_wmask]
        x_lo_s = float(w_scaled[:, 0].min())
        y_hi_s = float(w_scaled[:, 1].max())
        y_lo_s = float(w_scaled[:, 1].min())
        char_w_s = y_hi_s - y_lo_s

        dy_shift = y_cursor - y_hi_s
        dx_shift = 0.0 if align_mode == "center" else -x_lo_s

        scaled_pts[:, 0] += dx_shift
        scaled_pts[:, 1] += dy_shift
        y_cursor = y_cursor - char_w_s
        prev_was_char = True

        placed_items.append(
            {
                "char": tok,
                "pts": scaled_pts,
                "events": core_events,
                "wmask": core_wmask,
            }
        )

    return placed_items, eff_z_lift


def stitch_text_from_source(
    text: str,
    source: FontSourceInfo | Path | str,
    *,
    size_mode: str = "target_width",  # "target_width" | "scale_percent"
    char_width_mm: float = 42.0,
    scale_percent: float = 100.0,
    max_char_height_mm: float = 95.0,
    spacing_mm: float = 8.0,
    word_gap_mm: Optional[float] = None,
    z_lift: Optional[float] = None,
    align_mode: str = "baseline",     # "baseline" | "center"
    center_x: float = 400.0,
    center_y: float = 0.0,
    step_mm: float = 2.0,
    # Options specific to json_library (0_full kí tự)
    builtin_mode: str = fcl.MODE_VAR_Z_NEG3_0,
    z_write_min: Optional[float] = None,
    z_write_max: Optional[float] = None,
) -> Dict[str, Any]:
    """Stitch multiple characters from selected folder into a 6-DOF IK-verified trajectory."""
    txt_norm = unicodedata.normalize("NFC", str(text)).strip()
    if not txt_norm:
        raise ValueError("Hãy nhập ký tự hoặc chuỗi chữ cần ghép (ví dụ: xin chào, anh, bich, xinh, lan).")

    if isinstance(source, FontSourceInfo):
        src_info = source
    else:
        src_info = scan_folder_glyphs(Path(source))

    if spacing_mm < 0.0:
        raise ValueError("Khoảng cách giữa các chữ (spacing_mm) phải >= 0 mm.")
    if size_mode == "target_width" and not (5.0 <= char_width_mm <= 200.0):
        raise ValueError("Bề rộng chuẩn chữ phải trong [5, 200] mm.")
    if size_mode == "scale_percent" and not (10.0 <= scale_percent <= 300.0):
        raise ValueError("Tỷ lệ scale (%) phải trong [10, 300]%.")

    w_gap = max(14.0, spacing_mm * 2.4) if word_gap_mm is None else float(word_gap_mm)

    if src_info.kind == "json_library":
        default_lift = 16.0 if builtin_mode == fcl.MODE_FIXED_Z0 else 15.0
        eff_z_lift = float(default_lift if z_lift is None else z_lift)
        placed_items, _, _, eff_z_lift = fcl.build_placed_items_from_library(
            txt_norm,
            src_info.path,
            size_mode=size_mode,
            char_width_mm=char_width_mm,
            scale_percent=scale_percent,
            max_char_height_mm=max_char_height_mm,
            spacing_mm=spacing_mm,
            word_gap_mm=w_gap,
            z_lift=eff_z_lift,
            align_mode=align_mode,
            z_mode=builtin_mode,
            z_write_min=z_write_min,
            z_write_max=z_write_max,
            step_mm=step_mm,
        )
    else:
        placed_items, eff_z_lift = _build_folder_placed_items(
            txt_norm,
            src_info,
            size_mode=size_mode,
            char_width_mm=char_width_mm,
            scale_percent=scale_percent,
            max_char_height_mm=max_char_height_mm,
            spacing_mm=spacing_mm,
            word_gap_mm=w_gap,
            z_lift=z_lift,
            align_mode=align_mode,
            step_mm=step_mm,
        )

    # Center entire phrase write bounding box at (center_x=400.0, center_y=0.0)
    all_w_pts = np.vstack([it["pts"][it["wmask"]] for it in placed_items])
    wx_min, wx_max = float(all_w_pts[:, 0].min()), float(all_w_pts[:, 0].max())
    wy_min, wy_max = float(all_w_pts[:, 1].min()), float(all_w_pts[:, 1].max())
    gx_shift = float(center_x) - 0.5 * (wx_min + wx_max)
    gy_shift = float(center_y) - 0.5 * (wy_min + wy_max)

    for it in placed_items:
        it["pts"][:, 0] += gx_shift
        it["pts"][:, 1] += gy_shift

    # Stitch continuous 3D path with C2 entry lower, inter-character lift bridges, and exit lift
    pts_list: List[List[float]] = []
    meta_list: List[Tuple[str, int, str]] = []

    for idx_c, it in enumerate(placed_items, 1):
        ch = it["char"]
        c_pts = it["pts"]
        c_evs = it["events"]
        p_first = c_pts[0]

        if idx_c == 1:
            ramp_in = _quintic_ramp_xyz(
                p_first[0], p_first[1], eff_z_lift, p_first[2],
                include_start=True, include_end=False, step_max_mm=1.6,
            )
            if len(ramp_in):
                _append_points_dedup(pts_list, meta_list, ramp_in, ch, idx_c, "ROBOT_ENTRY_LOWER")
        else:
            prev_ch = placed_items[idx_c - 2]["char"]
            prev_end = placed_items[idx_c - 2]["pts"][-1]
            ramp_up = _quintic_ramp_xyz(
                prev_end[0], prev_end[1], prev_end[2], eff_z_lift,
                include_start=False, include_end=True, step_max_mm=1.6,
            )
            if len(ramp_up):
                _append_points_dedup(pts_list, meta_list, ramp_up, prev_ch, idx_c - 1, "ROBOT_EXIT_LIFT")
            bridge = _bridge_xy_at_z(
                (prev_end[0], prev_end[1]), (p_first[0], p_first[1]), eff_z_lift, step_mm=step_mm
            )
            if len(bridge):
                _append_points_dedup(pts_list, meta_list, bridge, f"{prev_ch}->{ch}", idx_c, "INTER_CHARACTER_BRIDGE")
            ramp_dn = _quintic_ramp_xyz(
                p_first[0], p_first[1], eff_z_lift, p_first[2],
                include_start=False, include_end=False, step_max_mm=1.6,
            )
            if len(ramp_dn):
                _append_points_dedup(pts_list, meta_list, ramp_dn, ch, idx_c, "ROBOT_ENTRY_LOWER")

        for p_row, ev_row in zip(c_pts, c_evs):
            _append_points_dedup(pts_list, meta_list, p_row[None, :], ch, idx_c, str(ev_row))

    last_it = placed_items[-1]
    p_final = last_it["pts"][-1]
    ramp_out = _quintic_ramp_xyz(
        p_final[0], p_final[1], p_final[2], eff_z_lift,
        include_start=False, include_end=True, step_max_mm=1.6,
    )
    if len(ramp_out):
        _append_points_dedup(pts_list, meta_list, ramp_out, last_it["char"], len(placed_items), "ROBOT_EXIT_LIFT")

    pts_arr = np.asarray(pts_list, dtype=np.float64)
    if len(pts_arr) < 3:
        raise ValueError("Chuỗi tọa độ ghép có quá ít điểm (< 3).")

    ik_res = verify_ik_6dof_dk(pts_arr)

    dists = np.r_[0.0, np.linalg.norm(np.diff(pts_arr, axis=0), axis=1)]
    dt_steps = np.where(dists > 1e-6, np.maximum(0.03, dists / 28.0), 0.03)
    dt_steps[0] = 0.0
    times = np.cumsum(dt_steps)

    w_pts_final = np.vstack([it["pts"][it["wmask"]] for it in placed_items])
    width_total = float(np.ptp(w_pts_final[:, 1]))
    height_total = float(np.ptp(w_pts_final[:, 0]))
    x_mid = 0.5 * float(w_pts_final[:, 0].min() + w_pts_final[:, 0].max())
    y_mid = 0.5 * float(w_pts_final[:, 1].min() + w_pts_final[:, 1].max())

    detail_rows = []
    q_deg = ik_res["q_deg"]
    for i in range(len(pts_arr)):
        ch_m, cid_m, ev_m = meta_list[i]
        detail_rows.append(
            {
                "point_index": i + 1,
                "X_mm": float(pts_arr[i, 0]),
                "Y_mm": float(pts_arr[i, 1]),
                "Z_mm": float(pts_arr[i, 2]),
                "time_s": float(times[i]),
                "step_distance_mm": float(dists[i]),
                "Z_video_realtime_mm": float(pts_arr[i, 2]),
                "q1_deg": float(q_deg[i, 0]),
                "q2_deg": float(q_deg[i, 1]),
                "q3_deg": float(q_deg[i, 2]),
                "q4_deg": float(q_deg[i, 3]),
                "q5_deg": float(q_deg[i, 4]),
                "q6_deg": float(q_deg[i, 5]),
                "character": ch_m,
                "character_index": cid_m,
                "stroke_id": 0 if not ev_m.startswith("WRITE") else 1,
                "event": ev_m,
            }
        )

    return {
        "text": txt_norm,
        "source_label": src_info.label,
        "source_kind": src_info.kind,
        "source_path": str(src_info.path),
        "points": pts_arr,
        "rows": detail_rows,
        "char_count": len(placed_items),
        "point_count": len(pts_arr),
        "width_mm": round(width_total, 2),
        "height_mm": round(height_total, 2),
        "x_mid_mm": round(x_mid, 3),
        "y_mid_mm": round(y_mid, 3),
        "write_z_min": round(float(w_pts_final[:, 2].min()), 4),
        "write_z_max": round(float(w_pts_final[:, 2].max()), 4),
        "z_min": round(float(pts_arr[:, 2].min()), 4),
        "z_max": round(float(pts_arr[:, 2].max()), 4),
        "z_lift": round(eff_z_lift, 3),
        "ik_status": ik_res["status"],
        "fk_max_err_mm": ik_res["fk_max_err_mm"],
        "min_abs_sin_q5": ik_res["min_abs_sin_q5"],
        "a4_inside": bool(width_total <= 267.0 + 1e-6 and height_total <= 180.0 + 1e-6),
    }


def export_stitched_xlsx(stitched: Dict[str, Any], out_path: Path | str) -> Path:
    """Export stitched trajectory to .xlsx fully compatible with DK_robot/python/realtime.py."""
    from openpyxl import Workbook
    from openpyxl.styles import Font, PatternFill

    out_p = Path(out_path)
    if out_p.suffix.lower() != ".xlsx":
        out_p = out_p.with_suffix(".xlsx")
    out_p.parent.mkdir(parents=True, exist_ok=True)

    pts = np.asarray(stitched["points"], dtype=np.float64)
    rows = stitched["rows"]

    wb = Workbook()
    ws = wb.active
    ws.title = "XYZ_SPLINE"
    ws.append(["X_mm", "Y_mm", "Z_mm"])
    for p in pts:
        ws.append([float(p[0]), float(p[1]), float(p[2])])
    ws.freeze_panes = "A2"
    for col in ("A", "B", "C"):
        ws.column_dimensions[col].width = 20
    for cell in ws[1]:
        cell.font = Font(bold=True, color="FFFFFF")
        cell.fill = PatternFill("solid", fgColor="24485D")
    for row_cells in ws.iter_rows(min_row=2):
        for cell in row_cells:
            cell.number_format = "0.000000"

    ws_readme = wb.create_sheet("READ_ME")
    readme_lines = [
        "File quỹ đạo ghép ký tự chuẩn tương thích 100% với nút 'Nhập quỹ đạo' của realtime.py (DK_robot).",
        f"Chuỗi ký tự: {stitched['text']} ({stitched['char_count']} ký tự, {stitched['point_count']} điểm).",
        f"Nguồn dữ liệu chữ: {stitched['source_label']}",
        f"Kích thước vùng viết: Rộng Y = {stitched['width_mm']:.2f} mm | Cao X = {stitched['height_mm']:.2f} mm | Tâm = (X={stitched['x_mid_mm']:.2f}, Y={stitched['y_mid_mm']:.2f}) mm.",
        f"Cao độ Z viết: [{stitched['write_z_min']:.3f}, {stitched['write_z_max']:.3f}] mm | Z nhấc chuyển chữ: {stitched['z_lift']:.2f} mm.",
        f"Kiểm chứng IK 6-DOF chuẩn DK_robot (D6=136 mm, RPY=180,0,0): {stitched['ik_status']} | FK max error = {stitched['fk_max_err_mm']:.6e} mm | min|sin(q5)| = {stitched['min_abs_sin_q5']:.4f}.",
        "Lưu ý kỹ thuật: Sheet XYZ_SPLINE giữ đúng 3 cột chuẩn X_mm, Y_mm, Z_mm; sheet XYZ_2MM_THOI_GIAN_THUC dùng tên cột X_chi_tiet_mm, Y_chi_tiet_mm, Z_chi_tiet_mm để realtime.py nhận diện duy nhất sheet XYZ_SPLINE không gây mơ hồ.",
    ]
    for line in readme_lines:
        ws_readme.append([line])
    ws_readme.column_dimensions["A"].width = 120

    ws_det = wb.create_sheet("XYZ_2MM_THOI_GIAN_THUC")
    ws_det.append([
        "point_index", "X_chi_tiet_mm", "Y_chi_tiet_mm", "Z_chi_tiet_mm",
        "time_s", "khoang_cach_buoc_mm", "Z_video_thoi_gian_thuc_mm",
        "q1_deg", "q2_deg", "q3_deg", "q4_deg", "q5_deg", "q6_deg",
        "character", "stroke_id", "event",
    ])
    for r in rows:
        ws_det.append([
            int(r["point_index"]),
            float(r["X_mm"]), float(r["Y_mm"]), float(r["Z_mm"]),
            float(r["time_s"]), float(r["step_distance_mm"]), float(r["Z_video_realtime_mm"]),
            float(r["q1_deg"]), float(r["q2_deg"]), float(r["q3_deg"]),
            float(r["q4_deg"]), float(r["q5_deg"]), float(r["q6_deg"]),
            str(r["character"]), int(r["stroke_id"]), str(r["event"]),
        ])
    ws_det.freeze_panes = "A2"
    for col in ("B", "C", "D", "E", "F", "G"):
        ws_det.column_dimensions[col].width = 18

    wb.save(out_p)
    return out_p
