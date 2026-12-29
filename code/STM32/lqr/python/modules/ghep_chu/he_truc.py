# -*- coding: utf-8 -*-
"""Quy đổi hệ quy chiếu đầu bút {B} = khung DH6 (+Z6 hướng tới ngòi), góc XYZ ngoại tại (độ).

Đồng bộ trực tiếp với `modules/dh_nghich.py` và `modules/thong_so_robot.py`:
R_base_6 = Rz(yaw) * Ry(pitch) * Rx(roll).
"""
from __future__ import annotations

import math

import numpy as np

T_6_BUT = np.eye(4, dtype=np.float64)


def rpy_deg_sang_R(rpy_deg):
    """(..., 3) -> (..., 3, 3), R_base_6 = Rz(yaw) Ry(pitch) Rx(roll)."""
    a = np.asarray(rpy_deg, dtype=np.float64)
    if a.shape[-1:] != (3,):
        raise ValueError("Cần bộ ba roll, pitch, yaw")
    x, y, z = np.radians(a.reshape(-1, 3)).T
    cx, sx = np.cos(x), np.sin(x)
    cy, sy = np.cos(y), np.sin(y)
    cz, sz = np.cos(z), np.sin(z)
    R = np.empty((len(x), 3, 3), dtype=np.float64)
    R[:, 0, 0] = cz * cy
    R[:, 0, 1] = cz * sy * sx - sz * cx
    R[:, 0, 2] = cz * sy * cx + sz * sx
    R[:, 1, 0] = sz * cy
    R[:, 1, 1] = sz * sy * sx + cz * cx
    R[:, 1, 2] = sz * sy * cx - cz * sx
    R[:, 2, 0] = -sy
    R[:, 2, 1] = cy * sx
    R[:, 2, 2] = cy * cx
    return R.reshape(a.shape[:-1] + (3, 3))


def R_sang_rpy_deg_lien_tuc(R, truoc=None):
    """Chọn nhánh gần mẫu trước. Tại cực giữ roll, giải yaw từ yaw +/- roll."""
    a = np.asarray(R, dtype=np.float64)
    if a.ndim not in (2, 3) or a.shape[-2:] != (3, 3):
        raise ValueError("Cần ma trận 3×3 hoặc chuỗi ma trận")
    out = np.empty((a.size // 9, 3), dtype=np.float64)
    prev = None if truoc is None else np.radians(truoc)
    for i, r in enumerate(a.reshape(-1, 3, 3)):
        h = math.hypot(r[0, 0], r[1, 0])
        y = math.atan2(-r[2, 0], h)
        if h < 1e-12:
            x = 0.0 if prev is None else prev[0]
            z = math.atan2(-r[0, 1], r[1, 1]) + (x if y > 0 else -x)
        else:
            x = math.atan2(r[2, 1], r[2, 2])
            z = math.atan2(r[1, 0], r[0, 0])
        cur = np.array([x, y, z], dtype=np.float64)
        if prev is None:
            cur[cur == -math.pi] = math.pi
        else:
            choices = np.array([cur, [x + math.pi, math.pi - y, z + math.pi]], dtype=np.float64)
            choices += math.tau * np.rint((prev - choices) / math.tau)
            cur = choices[int(np.argmin(np.sum((choices - prev) ** 2, axis=1)))]
        out[i] = prev = cur
    if a.ndim == 2:
        return np.array([math.degrees(v) for v in out[0]], dtype=np.float64)
    return np.degrees(out)


def goc_lech_do(Ra, Rb):
    """Góc lệch tương đối (độ) giữa hai ma trận quay SO(3)."""
    f = np.linalg.norm(np.asarray(Ra, dtype=np.float64) - np.asarray(Rb, dtype=np.float64), axis=(-2, -1))
    return np.degrees(2.0 * np.arcsin(np.clip(f / (2.0 * math.sqrt(2.0)), 0.0, 1.0)))


def giay_sang_base(cfg):
    """Trả (R, tâm giấy) từ cấu hình giấy phẳng (hoặc nghiêng nếu paper_plane.enabled)."""
    x, y = cfg["letter_center_robot_mm"]
    z = float(cfg["paper_z_robot_mm"])
    plane = cfg.get("paper_plane") or {}
    R = rpy_deg_sang_R([0.0, 0.0, float(cfg.get("paper_yaw_deg", 0.0) or 0.0)])
    if plane.get("enabled"):
        a, b, c = (float(plane.get(k, 0.0)) for k in "abc")
        z = a * x + b * y + c
        n = np.array([-a, -b, 1.0], dtype=np.float64) / math.hypot(a, b, 1.0)
        K = np.array([[0.0, 0.0, n[0]], [0.0, 0.0, n[1]], [-n[0], -n[1], 0.0]], dtype=np.float64)
        R = (np.eye(3) + K + (K @ K) / (1.0 + n[2])) @ R
    return R, np.array([float(x), float(y), float(z)], dtype=np.float64)


__all__ = ["T_6_BUT", "rpy_deg_sang_R", "R_sang_rpy_deg_lien_tuc", "goc_lech_do", "giay_sang_base"]
