# -*- coding: utf-8 -*-
"""Hợp đồng dữ liệu QuyDao trong RAM (đấu nối trực tiếp với `modules/thong_so_robot.py` & `modules/trajectory.py`)."""
from __future__ import annotations

from dataclasses import dataclass, field
import json
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

EXCEL_HEADER: List[str] = [
    "x (mm)",
    "y (mm)",
    "z (mm)",
    "rx (độ)",
    "ry (độ)",
    "rz (độ)",
    "t (s)",
]


def _get_joint_limits_deg() -> Tuple[np.ndarray, np.ndarray]:
    """Đọc giới hạn khớp [Q_MIN_DO, Q_MAX_DO] trực tiếp từ `modules/thong_so_robot.py` của dự án."""
    from modules import thong_so_robot as _tsr

    return (
        np.asarray(_tsr.Q_MIN_DO, dtype=np.float64),
        np.asarray(_tsr.Q_MAX_DO, dtype=np.float64),
    )


def _json_default(obj: Any) -> Any:
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, (np.floating,)):
        return float(obj)
    if isinstance(obj, (np.integer,)):
        return int(obj)
    if isinstance(obj, (np.bool_,)):
        return bool(obj)
    if isinstance(obj, Path):
        return str(obj)
    return str(obj)


@dataclass
class QuyDao:
    """Quỹ đạo đầu bút và góc khớp trong bộ nhớ RAM (mm, độ, s)."""

    t_s: np.ndarray
    xyz_mm: np.ndarray
    rpy_deg: np.ndarray
    but_xuong: np.ndarray
    q_deg: Optional[np.ndarray] = None
    meta: Dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.t_s = np.ascontiguousarray(self.t_s, dtype=np.float64)
        self.xyz_mm = np.ascontiguousarray(self.xyz_mm, dtype=np.float64)
        self.rpy_deg = np.ascontiguousarray(self.rpy_deg, dtype=np.float64)
        self.but_xuong = np.ascontiguousarray(self.but_xuong, dtype=bool)
        if self.q_deg is not None:
            self.q_deg = np.ascontiguousarray(self.q_deg, dtype=np.float64)
        if self.meta is None:
            self.meta = {}
        elif not isinstance(self.meta, dict):
            self.meta = dict(self.meta)

    def __len__(self) -> int:
        return int(self.t_s.shape[0])

    def validate(
        self,
        *,
        check_consecutive_xyz: bool = False,
        check_joint_limits: bool = True,
    ) -> None:
        """Kiểm tra toàn vẹn hình dạng, kiểu dữ liệu, thời gian tăng nghiêm ngặt và giới hạn khớp."""
        if self.t_s.ndim != 1:
            raise ValueError(f"t_s phải là mảng 1 chiều (N,), nhận shape {self.t_s.shape}")
        n = int(self.t_s.shape[0])
        if n < 2:
            raise ValueError(f"QuyDao cần ít nhất 2 điểm, nhận {n}")
        if not np.all(np.isfinite(self.t_s)):
            raise ValueError("t_s chứa giá trị NaN hoặc Inf")
        dt = np.diff(self.t_s)
        bad_dt = np.flatnonzero(dt <= 0.0)
        if len(bad_dt):
            i0 = int(bad_dt[0])
            raise ValueError(
                f"t_s không tăng nghiêm ngặt tại chỉ số {i0}->{i0 + 1}: "
                f"{self.t_s[i0]:.6f} -> {self.t_s[i0 + 1]:.6f}"
            )
        if self.xyz_mm.shape != (n, 3) or not np.all(np.isfinite(self.xyz_mm)):
            raise ValueError(f"xyz_mm không hợp lệ: shape={self.xyz_mm.shape}")
        if self.rpy_deg.shape != (n, 3) or not np.all(np.isfinite(self.rpy_deg)):
            raise ValueError(f"rpy_deg không hợp lệ: shape={self.rpy_deg.shape}")
        if self.but_xuong.shape != (n,) or self.but_xuong.dtype != np.bool_:
            raise ValueError(f"but_xuong không hợp lệ: shape={self.but_xuong.shape}, dtype={self.but_xuong.dtype}")

        if check_consecutive_xyz:
            step_norms = np.linalg.norm(np.diff(self.xyz_mm, axis=0), axis=1)
            bad_step = np.flatnonzero(step_norms <= 1e-9)
            if len(bad_step):
                i0 = int(bad_step[0])
                raise ValueError(
                    f"Hai điểm liên tiếp trùng tọa độ XYZ tại chỉ số {i0}->{i0 + 1} "
                    f"(bước {step_norms[i0]:.3e} mm)"
                )

        if self.q_deg is not None:
            if self.q_deg.shape != (n, 6) or not np.all(np.isfinite(self.q_deg)):
                raise ValueError(f"q_deg không hợp lệ: shape={self.q_deg.shape}")
            if check_joint_limits:
                q_min, q_max = _get_joint_limits_deg()
                tol = 1e-6
                lo_viol = self.q_deg < (q_min[None, :] - tol)
                hi_viol = self.q_deg > (q_max[None, :] + tol)
                if np.any(lo_viol) or np.any(hi_viol):
                    bad = np.argwhere(lo_viol | hi_viol)[0]
                    r_i, j_i = int(bad[0]), int(bad[1])
                    raise ValueError(
                        f"q_deg[{r_i}, K{j_i + 1}] = {self.q_deg[r_i, j_i]:.4f}° "
                        f"vượt giới hạn [{q_min[j_i]:.1f}, {q_max[j_i]:.1f}]°"
                    )

    def to_array_7col(self) -> np.ndarray:
        """Trả mảng (N, 7) float64: [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg, t_s]."""
        return np.column_stack([self.xyz_mm, self.rpy_deg, self.t_s]).astype(np.float64, copy=False)

    def to_excel_rows(self, include_header: bool = False) -> List[List[Any]]:
        """Trả danh sách dòng [x, y, z, rx, ry, rz, t] chuẩn QUY_DAO 7 cột."""
        rows: List[List[Any]] = [
            [float(x), float(y), float(z), float(rx), float(ry), float(rz), float(t)]
            for (x, y, z), (rx, ry, rz), t in zip(self.xyz_mm, self.rpy_deg, self.t_s)
        ]
        if include_header:
            return [list(EXCEL_HEADER), *rows]
        return rows

    def to_raw_d2(self) -> Dict[str, Any]:
        """Chuyển trực tiếp sang dict raw_d2 trong RAM để nạp thẳng vào Tab 1 & `modules/trajectory.py`."""
        n_pts = int(len(self.t_s))
        total_len = (
            float(np.sum(np.linalg.norm(np.diff(self.xyz_mm, axis=0), axis=1)))
            if n_pts >= 2
            else 0.0
        )
        p_copy = self.xyz_mm.copy()
        rpy_copy = self.rpy_deg.copy()
        rows_idx = list(range(2, n_pts + 2))
        return {
            "P": p_copy,
            "RPY": rpy_copy,
            "input_P": p_copy,
            "input_RPY": rpy_copy,
            "input_rows": rows_idx,
            "worksheet": "RAM_GHEP_CHU",
            "xyz_columns": (0, 1, 2),
            "removed_duplicate_rows": [],
            "so_diem": n_pts,
            "chieu_dai_mm": total_len,
            "but_xuong": self.but_xuong.copy(),
            "t_s": self.t_s.copy(),
            "meta": dict(self.meta),
        }

    def save_npz(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        q_arr = self.q_deg if self.q_deg is not None else np.zeros((0, 6), dtype=np.float64)
        meta_json = json.dumps(self.meta, ensure_ascii=False, default=_json_default)
        np.savez_compressed(
            p,
            t_s=self.t_s,
            xyz_mm=self.xyz_mm,
            rpy_deg=self.rpy_deg,
            but_xuong=self.but_xuong,
            has_q_deg=np.array(self.q_deg is not None, dtype=np.bool_),
            q_deg=q_arr,
            meta_json=np.array(meta_json),
        )
        return p


__all__ = ["EXCEL_HEADER", "QuyDao"]
