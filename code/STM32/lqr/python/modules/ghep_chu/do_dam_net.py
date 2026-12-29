# -*- coding: utf-8 -*-
"""Chuẩn hóa độ đậm nét thư pháp (C55) tự chứa 100% — đồng đều nét theo bề rộng mục tiêu 0,14u."""
from __future__ import annotations

from typing import Any, Dict, List, Sequence, Tuple

import numpy as np

from .goc_but import _tach
from .he_truc import giay_sang_base, rpy_deg_sang_R

BE_RONG_U = 0.14
AN_NHE_MM = 1.0
AN_MAX_MM = 7.95

# Bảng hiệu chuẩn độ ấn ngòi (mm) -> bề rộng vết mực (mm) từ 27 video thực nghiệm (8158 khung)
PRESS_WIDTH_MODEL: Dict[str, Any] = {
    "press_mm": [1.0, 7.1, 11.0, 13.1, 15.0, 17.0, 19.9, 22.9, 25.1, 28.0, 32.0],
    "width_mm": [3.0, 9.6, 11.2, 13.2, 17.2, 19.8, 20.7, 21.2, 22.0, 30.0, 36.0],
}


def width_from_press(press_mm: np.ndarray) -> np.ndarray:
    """Đổi độ ấn ngòi (>0 mm) sang bề rộng nét mực ước lượng (mm)."""
    z = np.asarray(press_mm, dtype=np.float64)
    return np.where(z > 0.0, np.interp(z, PRESS_WIDTH_MODEL["press_mm"], PRESS_WIDTH_MODEL["width_mm"]), 0.0)


def _bang_ngoi() -> Tuple[np.ndarray, np.ndarray]:
    an = np.linspace(AN_NHE_MM, AN_MAX_MM, 141, dtype=np.float64)
    rong = np.maximum.accumulate(width_from_press(an) + 1e-9 * np.arange(len(an)))
    return an, rong


def _doi_an(p: np.ndarray, k: float, an: np.ndarray, rong: np.ndarray) -> np.ndarray:
    """Độ ấn p (mm) -> độ ấn mới để bề rộng nét gấp k lần (liên tục, tăng dần, 0 -> 0)."""
    def _f(x: np.ndarray) -> np.ndarray:
        return np.interp(np.interp(x, an, rong) * k, rong, an)

    nhe = float(_f(np.array([AN_NHE_MM], dtype=np.float64))[0])
    return np.where(p < AN_NHE_MM, p * nhe / AN_NHE_MM, _f(np.maximum(p, AN_NHE_MM)))


def ap_dung(
    xyz_mm: np.ndarray,
    rpy_deg: np.ndarray,
    cfg: Dict[str, Any],
    u_mm: float,
    khoang: Sequence[Tuple[str, int, int]],
    tuy_chon: Dict[str, Any] | None = None,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    """Chuẩn hóa độ ấn Z của từng chữ và từng dấu về cùng độ đậm nét theo `u_mm`."""
    tc = tuy_chon or {}
    if not tc.get("bat", True):
        return np.asarray(xyz_mm, dtype=np.float64), {"bat": False}
    dich = float(tc.get("be_rong_u", BE_RONG_U)) * float(u_mm)
    Rg, goc = giay_sang_base(cfg)
    goc = np.asarray(goc, dtype=np.float64) + np.array([0.0, 0.0, float(cfg.get("z_offset_mm", 0.0) or 0.0)])
    p = (np.asarray(xyz_mm, dtype=np.float64) - goc) @ Rg
    muc, a = _tach(p, np.einsum("ji,njk->nik", Rg, rpy_deg_sang_R(np.asarray(rpy_deg, dtype=np.float64))))
    an, rong = _bang_ngoi()
    z, moi = p[:, 2].copy(), p[:, 2].copy()
    ds: List[Dict[str, Any]] = []
    for ten, i0, i1 in khoang:
        i = np.arange(int(i0), min(int(i1), len(z)))
        i = i[z[i] < 0.0]
        if len(i) < 2:
            continue
        w = np.interp(-z[i], an, rong)
        dai = np.r_[np.where(np.diff(i) == 1, np.linalg.norm(np.diff(muc[i], axis=0), axis=1), 0.0), 0.0] + 1e-6
        tv = float((w * dai).sum() / dai.sum())
        k = float(np.clip(dich, rong[0], rong[-1])) / max(tv, 1e-6)
        moi[i] = -_doi_an(-z[i], k, an, rong)
        ds.append({"ten": ten, "truoc_mm": round(tv, 2), "he_so": round(k, 3), "an_max_mm": round(float(-moi[i].min()), 2)})
    p2 = np.column_stack([muc, np.zeros(len(muc))]) + a * (moi / a[:, 2])[:, None]
    p2[:, 2] = moi
    doi = moi != z
    ra = np.asarray(xyz_mm, dtype=np.float64).copy()
    ra[doi] = p2[doi] @ Rg.T + goc
    return ra, {"bat": True, "be_rong_dich_mm": round(dich, 2), "chu": ds}


__all__ = ["BE_RONG_U", "AN_NHE_MM", "AN_MAX_MM", "PRESS_WIDTH_MODEL", "width_from_press", "ap_dung"]
