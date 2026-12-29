# -*- coding: utf-8 -*-
"""Nạp dữ liệu 34 chữ cái & 5 dấu thanh ĐÃ HOÀN THIỆN tự chứa từ `modules/ghep_chu_data/chu_hoan_thien.{npz,json}`."""
from __future__ import annotations

import copy
import hashlib
import json
import threading
from typing import Any, Callable, Dict, Optional, Tuple

import numpy as np

from . import DATA_DIR, goc_but

THU_MUC = DATA_DIR
FILE_NPZ = THU_MUC / "chu_hoan_thien.npz"
FILE_JSON = THU_MUC / "chu_hoan_thien.json"
CO_CHU_MM = 40.0
CHU = list("ABCDEGHIKLMNOPQRSTUVXY") + list("ĂÂĐÊÔƠƯ")
DAU = ["DAU_SAC", "DAU_HUYEN", "DAU_HOI", "DAU_NGA", "DAU_NANG"]
MANG = ("xy_read", "z_abs", "rpy_deg", "t_s", "but_xuong", "body_mask", "diac_mask")
_KHOA = threading.RLock()
_NHO: Dict[str, Dict[str, Any]] = {}
_GOI: Dict[str, Any] = {}


def ma_nguon() -> str:
    """Băm kiểm tra tính đồng bộ của `net_tay_video.json` và hằng số góc bút."""
    net_p = THU_MUC / "net_tay_video.json"
    if not net_p.is_file():
        return ""
    net = net_p.read_bytes().replace(b"\r\n", b"\n")
    s = (
        f"TL31_V4|{hashlib.sha256(net).hexdigest()}|C47|"
        f"{goc_but.K_GIAY}|{goc_but.K_KHONG}|{goc_but.SIGMA_MM}|{goc_but.NGHIENG_MAX}|{CO_CHU_MM}"
    )
    return hashlib.sha256(s.encode("utf-8")).hexdigest()[:16]


def _nap_goi() -> Dict[str, Any]:
    with _KHOA:
        if "chu" not in _GOI:
            _GOI["chu"] = {}
            if not FILE_JSON.is_file() or not FILE_NPZ.is_file():
                raise FileNotFoundError(f"Thiếu dữ liệu chữ tại {THU_MUC}")
            meta = json.loads(FILE_JSON.read_text(encoding="utf-8"))
            expected = ma_nguon()
            if expected and meta.get("ma_nguon") and meta.get("ma_nguon") != expected:
                raise RuntimeError(
                    f"Dữ liệu chu_hoan_thien không khớp ma_nguon ({meta.get('ma_nguon')} != {expected})"
                )
            with np.load(FILE_NPZ, allow_pickle=False) as z:
                for i, ten in enumerate(meta["thu_tu"]):
                    entry = dict(meta["chu"][ten])
                    for k in MANG:
                        key_arr = f"{i:02d}_{k}"
                        if key_arr in z.files:
                            entry[k] = np.asarray(z[key_arr])
                    _GOI["chu"][ten] = entry
        return _GOI["chu"]


def goc_sua(ten: str) -> Optional[Tuple[float, float]]:
    """(TB, lớn nhất) độ góc bút của chữ đã chỉnh so với góc đo trong video."""
    g = (_nap_goi().get(ten.strip().upper()) or {}).get("goc_sua_do")
    return (float(g[0]), float(g[1])) if g else None


def danh_sach_ho_tro() -> Tuple[str, ...]:
    """Trả về toàn bộ danh sách 34 token (29 chữ cái + 5 dấu thanh) có sẵn trong gói."""
    return tuple(_nap_goi().keys())


def lay(
    ten: str,
    ver: str = "V42.5",
    la_dau: bool = False,
    tao_quy_dao_fn: Optional[Callable[..., Any]] = None,
) -> Dict[str, Any]:
    del ver, tao_quy_dao_fn
    key = str(ten).strip().upper()
    with _KHOA:
        if key not in _NHO:
            e = _nap_goi().get(key)
            if e is None:
                loai = "dấu thanh" if la_dau else "chữ cái"
                raise ValueError(
                    f"Ký tự {loai} {ten!r} chưa có trong bộ 34 mẫu QĐ 31/2002 "
                    "(hỗ trợ: A..Y trừ F/J/W/Z, Ă Â Đ Ê Ô Ơ Ư và 5 dấu thanh sắc/huyền/hỏi/ngã/nặng)."
                )
            _NHO[key] = e
        return copy.deepcopy(_NHO[key])


__all__ = ["THU_MUC", "FILE_NPZ", "FILE_JSON", "CO_CHU_MM", "CHU", "DAU", "ma_nguon", "goc_sua", "danh_sach_ho_tro", "lay"]
