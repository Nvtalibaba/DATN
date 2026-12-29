# -*- coding: utf-8 -*-
"""Xuất quỹ đạo đã ghép ra file Excel (.xlsx) đúng chuẩn QUY_DAO 7 cột (x, y, z, rx, ry, rz, t)
kèm kiểm đọc ngược toàn bộ dữ liệu (ngưỡng <= 1e-6). Lazy-import openpyxl."""
from __future__ import annotations

from pathlib import Path
from typing import Any, Dict

import numpy as np

from .quy_dao import EXCEL_HEADER, QuyDao


def _spec_excel_mac_dinh() -> Dict[str, Any]:
    return {
        "sheet_name": "QUY_DAO",
        "header": list(EXCEL_HEADER),
        "number_format": "0.000000",
        "col_widths": {c: 16.0 for c in "ABCDEFG"},
    }


def ghi_xlsx_quydao(qd: QuyDao, dest: str | Path) -> Dict[str, Any]:
    """Ghi QuyDao ra .xlsx chuẩn QUY_DAO 7 cột và kiểm đọc ngược ngay lập tức."""
    import openpyxl
    from openpyxl.styles import Font, PatternFill

    spec = _spec_excel_mac_dinh()
    out_path = Path(dest)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    wb = openpyxl.Workbook()
    ws = wb.active
    ws.title = spec["sheet_name"]
    ws.freeze_panes = "A2"

    hdr_font = Font(name="Segoe UI", size=10, bold=True)
    hdr_fill = PatternFill(fill_type="solid", fgColor="FFF2F2F2")
    body_font = Font(name="Consolas", size=10, bold=False)
    num_fmt = spec["number_format"]

    for c_idx, title in enumerate(spec["header"], start=1):
        cell = ws.cell(row=1, column=c_idx, value=title)
        cell.font = hdr_font
        cell.fill = hdr_fill

    rows = qd.to_excel_rows(include_header=False)
    for r_idx, row_vals in enumerate(rows, start=2):
        for c_idx, val in enumerate(row_vals, start=1):
            cell = ws.cell(row=r_idx, column=c_idx, value=float(val))
            cell.font = body_font
            cell.number_format = num_fmt

    for col_letter, width in spec["col_widths"].items():
        ws.column_dimensions[col_letter].width = float(width)

    wb.save(out_path)
    wb.close()

    chk = kiem_tra_doc_nguoc_xlsx(qd, out_path, spec)
    if not chk["ok"]:
        raise RuntimeError(f"Kiểm đọc ngược file Excel thất bại: {chk['reason']}")
    return {"path": str(out_path), **chk}


def kiem_tra_doc_nguoc_xlsx(qd: QuyDao, xlsx_path: str | Path, spec: Dict[str, Any] | None = None) -> Dict[str, Any]:
    """Đọc ngược file .xlsx vừa ghi và đối chiếu tuyệt đối với QuyDao trong RAM (ngưỡng <= 1e-6)."""
    import openpyxl

    sp = spec or _spec_excel_mac_dinh()
    wb = openpyxl.load_workbook(xlsx_path, data_only=True)
    try:
        if sp["sheet_name"] not in wb.sheetnames:
            return {"ok": False, "reason": f"Thiếu sheet {sp['sheet_name']!r}"}
        ws = wb[sp["sheet_name"]]
        hdr = [ws.cell(1, c).value for c in range(1, 8)]
        if hdr != sp["header"]:
            return {"ok": False, "reason": f"Tiêu đề cột không khớp: {hdr}"}
        rows = []
        for r in range(2, ws.max_row + 1):
            v0 = ws.cell(r, 1).value
            if v0 is None:
                continue
            rows.append([float(ws.cell(r, c).value) for c in range(1, 8)])
        arr = np.asarray(rows, dtype=np.float64)
    finally:
        wb.close()

    if len(arr) != len(qd):
        return {"ok": False, "reason": f"Số dòng đọc ngược {len(arr)} != {len(qd)}"}
    max_xyz = float(np.max(np.abs(arr[:, :3] - qd.xyz_mm)))
    max_rpy = float(np.max(np.abs(arr[:, 3:6] - qd.rpy_deg)))
    max_t = float(np.max(np.abs(arr[:, 6] - qd.t_s)))
    ok = (max_xyz <= 1e-6) and (max_rpy <= 1e-6) and (max_t <= 1e-6)
    return {
        "ok": ok,
        "rows": int(len(arr)),
        "max_xyz_mm": max_xyz,
        "max_rpy_deg": max_rpy,
        "max_t_s": max_t,
        "reason": "" if ok else f"Lệch đọc ngược xyz={max_xyz:.2e}, rpy={max_rpy:.2e}, t={max_t:.2e}",
    }


__all__ = ["ghi_xlsx_quydao", "kiem_tra_doc_nguoc_xlsx"]
