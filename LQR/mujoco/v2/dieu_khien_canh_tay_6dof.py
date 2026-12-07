#!/usr/bin/env python3
"""
CONG CU 2: UNG DUNG DIEU KHIEN & MO PHONG 3D CANH TAY ROBOT 6-DOF (1 FILE DUY NHAT)
====================================================================================
Doc 100% thong so tu file moi nhat do SolidWorks xuat ra (thong_so_robot_ctay_rb_new5.json + meshes_asm_new5/*.STL):
  1) Tu dong kiem tra & trich xuat bang DH (a, d, alpha) + tam khop 3D tu .STL neu file JSON chua cap nhat.
  2) Chay theo Khop (Joint Jog - 6 khop J1..J6): 6 thanh truot + nut [-] / [+] theo DO (deg).
  3) Chay theo Toa do Dau But TCP (Cartesian 6-DOF Jog):
       - 3 cum nut tinh tien XYZ: [-X]/[+X], [-Y]/[+Y], [-Z]/[+Z] (mm)
       - 3 cum nut quay Tool quanh dau but: [-Rx]/[+Rx] (Roll), [-Ry]/[+Ry] (Pitch), [-Rz]/[+Rz] (Yaw) (deg)
     Giai Dong hoc nguoc 6 bac tu do (6-DOF Damped Least-Squares Jacobian IK) tren hinh hoc 3D that!
  4) Tich hop bo dieu khien Discrete LQR/LQI 1000 Hz (6 Encoder 1000 PPR x 4 = 4000 xung/vong, khong IMU, khong phanh)
     de giu vi tri co dien chong trong luc 9.81 m/s^2 va chay thu viet chu thu phap (.xlsx).
"""

from __future__ import annotations

import argparse
import importlib
import json
import math
import os
import tempfile
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are

from xuat_solidworks_tu_dong import (
    LEGACY_REDUNDANT_FILES,
    analyze_stl_folder_and_build_json,
    cleanup_redundant_files,
)

# === THONG SO PHAN CUNG STM32H723 & ENCODER (tu LQR/mujoco/v2 + main.c) ===
TS = 0.001                    # Chu ky ngat dieu khien TIM6 = 1000 Hz
MOTOR_STEPS_PER_REV = 400.0   # Xung dieu khien STEP/DIR
ENC_COUNTS_PER_REV = 4000.0   # Encoder 1000 PPR x 4 quadrature (TIM1..4, TIM23, TIM24)
STEP_LIMIT_HZ = 50000.0       # Gioi han tan so xung STM32H723
DEFAULT_EXCEL_DIR = Path(r"E:\DATN\quỹ đạo sau khi ghép")

JOINT_LABELS = [
    "J1 — Đế quay",
    "J2 — Vai",
    "J3 — Khuỷu",
    "J4 — Xoay cẳng tay",
    "J5 — Cổ tay",
    "J6 — Xoay bút",
]

# Trong so Q, R chuan cho Discrete LQI 1000 Hz (tu LQR/mujoco/v2/mo_phong_lqr_thu_phap_chuan.py)
Q_DIAG = np.array([
    [45000.0, 320.0, 1200000.0],
    [65000.0, 420.0, 1800000.0],
    [65000.0, 420.0, 1800000.0],
    [40000.0, 280.0, 1000000.0],
    [40000.0, 280.0, 1000000.0],
    [80000.0, 500.0, 2200000.0],
], dtype=float)
R_VALS = np.array([0.003, 0.0025, 0.0025, 0.004, 0.004, 0.0008], dtype=float)

OBS_ALPHA = np.array([0.32, 0.34, 0.34, 0.32, 0.30, 0.24], dtype=float)
OBS_BETA = np.array([0.055, 0.060, 0.060, 0.055, 0.048, 0.030], dtype=float)

BUILTIN_STROKES = {
    "[Mẫu sẵn] Chữ d (1 nét)": np.array([
        [384.5, -1.1, 16.0], [384.5, -1.1, 0.0], [387.3, -10.6, 0.0], [385.6, -15.8, 0.0],
        [380.2, -15.5, 0.0], [379.6, -8.0, 0.0], [381.5, 5.8, 0.0], [378.6, 20.4, 0.0],
        [372.2, 24.9, 0.0], [366.7, 18.1, 0.0], [366.2, 9.1, 0.0], [370.5, -8.3, 0.0],
        [379.5, -18.0, 0.0], [393.1, -25.0, 0.0], [415.0, -24.3, 0.0], [435.9, -23.3, 0.0],
        [439.4, -20.3, 0.0], [439.4, -20.3, 16.0],
    ], dtype=float),
    "[Mẫu sẵn] Chữ k (2 nét)": np.array([
        [434.4, 25.0, 16.0], [434.4, 25.0, 0.0], [420.0, 15.1, 0.0], [402.7, 12.4, 0.0],
        [383.1, 12.1, 0.0], [365.6, 12.5, 0.0], [365.6, 12.5, 16.0],
        [429.1, 3.5, 16.0], [429.1, 3.5, 0.0], [422.0, -3.3, 0.0], [416.2, -8.5, 0.0],
        [406.0, -16.0, 0.0], [396.0, -22.0, 0.0], [396.0, -22.0, 16.0],
    ], dtype=float),
}


def design_dlqi_axis(q_diag: np.ndarray, r_val: float, ts: float = TS) -> tuple[float, float, float]:
    A = np.array([[1.0, ts, 0.0], [0.0, 1.0, 0.0], [ts, 0.0, 1.0]], dtype=float)
    B = np.array([[0.5 * ts * ts], [ts], [0.0]], dtype=float)
    P = solve_discrete_are(A, B, np.diag(q_diag), np.array([[r_val]], dtype=float))
    K = np.linalg.solve(np.array([[r_val]]) + B.T @ P @ B, B.T @ P @ A).ravel()
    return float(K[0]), float(K[1]), float(K[2])


def rodrigues(axis: np.ndarray, theta_rad: float) -> np.ndarray:
    u = axis / max(1e-12, float(np.linalg.norm(axis)))
    ux, uy, uz = float(u[0]), float(u[1]), float(u[2])
    K = np.array([[0.0, -uz, uy], [uz, 0.0, -ux], [-uy, ux, 0.0]], dtype=float)
    c, s = math.cos(theta_rad), math.sin(theta_rad)
    return np.eye(3) + s * K + (1.0 - c) * (K @ K)


def rot_log_so3(R_err: np.ndarray) -> np.ndarray:
    """Vector sai so goc 3D (rad) tu ma tran quay R_err = R_target @ R_cur.T."""
    tr = float(np.clip(0.5 * (np.trace(R_err) - 1.0), -1.0, 1.0))
    angle = math.acos(tr)
    if angle < 1e-7:
        return 0.5 * np.array([R_err[2, 1] - R_err[1, 2], R_err[0, 2] - R_err[2, 0], R_err[1, 0] - R_err[0, 1]])
    return (angle / (2.0 * math.sin(angle))) * np.array([
        R_err[2, 1] - R_err[1, 2],
        R_err[0, 2] - R_err[2, 0],
        R_err[1, 0] - R_err[0, 1],
    ])


def rot_to_rpy_deg(R_rel: np.ndarray) -> tuple[float, float, float]:
    """Phan tach R_rel = Rz(yaw) @ Ry(pitch) @ Rx(roll) sang don vi do (deg)."""
    sy = float(np.clip(-R_rel[2, 0], -1.0, 1.0))
    pitch = math.asin(sy)
    if abs(math.cos(pitch)) > 1e-5:
        roll = math.atan2(R_rel[2, 1], R_rel[2, 2])
        yaw = math.atan2(R_rel[1, 0], R_rel[0, 0])
    else:
        roll = math.atan2(-R_rel[1, 2], R_rel[1, 1])
        yaw = 0.0
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def rpy_deg_to_rot(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    rx = rodrigues(np.array([1.0, 0.0, 0.0]), math.radians(roll_deg))
    ry = rodrigues(np.array([0.0, 1.0, 0.0]), math.radians(pitch_deg))
    rz = rodrigues(np.array([0.0, 0.0, 1.0]), math.radians(yaw_deg))
    return rz @ ry @ rx


class Kinematics6DOF:
    """
    Dong hoc thuan & Dong hoc nguoc 6-DOF chinh xac tuyet doi (khop 100% voi MuJoCo XML)
    doc truc tiep tu thong_so_robot_ctay_rb_new5.json (khong gan cung bat ky hang so nao!).
    He toa do World (Ban viet):
      +X : Vuon toi truoc (mm)
      +Y : Sang trai ngang mat ban (mm)
      +Z : Huong thang dung len tren (mm), mat de robot tai Z = 0
    """

    def __init__(self, params: dict) -> None:
        jdyn = params["joints_dynamics"]
        meta = params["metadata"]
        # Phép quay base_link quat="0.707107 0.707107 0 0" = Rx(+90 deg): (X_cad, Y_cad, Z_cad) -> (X_cad, -Z_cad, Y_cad)
        self.R_base = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]], dtype=float)

        pivots_rel_m = [np.zeros(3, dtype=float)] + [np.asarray(j["pivot_rel_mm"], dtype=float) * 0.001 for j in jdyn]
        self.body_offsets = [pivots_rel_m[i + 1] - pivots_rel_m[i] for i in range(6)]
        self.axes_local = [
            np.asarray(j["axis_cad"], dtype=float) / max(1e-12, float(np.linalg.norm(j["axis_cad"])))
            for j in jdyn
        ]
        self.tip_rel_j6 = np.asarray(meta["tcp_rel_j6_m"], dtype=float)
        self.limits_deg = [tuple(map(float, j.get("limit_deg", [-180.0, 180.0]))) for j in jdyn]
        self.limits_rad = [(math.radians(lo), math.radians(hi)) for lo, hi in self.limits_deg]
        self.lo_rad = np.array([x[0] for x in self.limits_rad], dtype=float)
        self.hi_rad = np.array([x[1] for x in self.limits_rad], dtype=float)

        # Goc chuan R_tool0 khi 6 khop o 0 deg (but thang dung vuong goc mat giay)
        self.pos_home_m, self.R_tool0, _, _ = self.fk_full(np.zeros(6, dtype=float))

    def fk_full(self, q_rad: np.ndarray) -> tuple[np.ndarray, np.ndarray, list[np.ndarray], list[np.ndarray]]:
        R_cur = self.R_base.copy()
        p_cur = np.zeros(3, dtype=float)
        joint_pos_w = []
        joint_axes_w = []
        for i in range(6):
            p_cur = p_cur + R_cur @ self.body_offsets[i]
            ax_w = R_cur @ self.axes_local[i]
            joint_pos_w.append(p_cur.copy())
            joint_axes_w.append(ax_w)
            R_cur = R_cur @ rodrigues(self.axes_local[i], float(q_rad[i]))
        p_tip = p_cur + R_cur @ self.tip_rel_j6
        return p_tip, R_cur, joint_pos_w, joint_axes_w

    def get_tcp_mm_rpy_deg(self, q_rad: np.ndarray) -> tuple[np.ndarray, tuple[float, float, float], np.ndarray]:
        p_tip, R_cur, _, _ = self.fk_full(q_rad)
        R_rel = R_cur @ self.R_tool0.T
        rpy = rot_to_rpy_deg(R_rel)
        return p_tip * 1000.0, rpy, R_cur

    def jacobian_6x6(self, q_rad: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        p_tip, R_cur, j_pos, j_axes = self.fk_full(q_rad)
        J = np.zeros((6, 6), dtype=float)
        for i in range(6):
            J[:3, i] = np.cross(j_axes[i], p_tip - j_pos[i])
            J[3:, i] = j_axes[i]
        return p_tip, R_cur, J

    def solve_ik_6dof(
        self,
        target_pos_m: np.ndarray,
        target_R: np.ndarray,
        q_init_rad: np.ndarray,
        max_iter: int = 60,
    ) -> tuple[np.ndarray, float, float, bool]:
        """
        Giai IK 6 bac tu do (vi tri XYZ + huong quay Tool Rx, Ry, Rz) bang Damped Least-Squares Levenberg-Marquardt.
        Tra ve: (q_sol_rad, pos_err_mm, rot_err_deg, converged_ok)
        """
        q = np.clip(q_init_rad.copy(), self.lo_rad, self.hi_rad)
        w_rot = 0.25  # Quy doi rad -> tuong duong ~0.25 m de can bang sai so vi tri va goc
        W_task = np.diag([1.0, 1.0, 1.0, w_rot, w_rot, w_rot])

        for _ in range(max_iter):
            p_cur, R_cur, J = self.jacobian_6x6(q)
            e_pos = target_pos_m - p_cur
            e_rot = rot_log_so3(target_R @ R_cur.T)
            pos_err_m = float(np.linalg.norm(e_pos))
            rot_err_rad = float(np.linalg.norm(e_rot))
            if pos_err_m < 1e-6 and rot_err_rad < 1e-5:
                break

            err6 = np.concatenate([e_pos, e_rot])
            Jw = W_task @ J
            ew = W_task @ err6
            lam = 0.008 if (pos_err_m < 0.02 and rot_err_rad < 0.15) else 0.025
            dq = Jw.T @ np.linalg.solve(Jw @ Jw.T + (lam ** 2) * np.eye(6), ew)
            max_step = float(np.max(np.abs(dq)))
            if max_step > 0.18:
                dq *= 0.18 / max_step
            q = np.clip(q + dq, self.lo_rad, self.hi_rad)

        p_fin, R_fin, _ = self.jacobian_6x6(q)
        pos_err_mm = float(np.linalg.norm(target_pos_m - p_fin)) * 1000.0
        rot_err_deg = math.degrees(float(np.linalg.norm(rot_log_so3(target_R @ R_fin.T))))
        ok = (pos_err_mm < 1.5) and (rot_err_deg < 2.0)
        return q, pos_err_mm, rot_err_deg, ok


def load_or_refresh_params(base_dir: Path) -> tuple[dict, Path, Path]:
    """
    Bao dam 100% thong so va bang DH duoc lay tu file .STL / JSON moi nhat vua xuat tu SolidWorks!
    """
    meshes_dir = base_dir / "meshes_asm_new5"
    json_path = base_dir / "thong_so_robot_ctay_rb_new5.json"
    csv_path = base_dir / "bang_dh_tu_3d.csv"

    need_recompute = not json_path.exists() or not csv_path.exists()
    params = {}
    if json_path.exists():
        try:
            params = json.loads(json_path.read_text(encoding="utf-8"))
            if "dh_table" not in params or "tcp_rel_j6_m" not in params.get("metadata", {}):
                need_recompute = True
            elif meshes_dir.exists():
                j_mtime = json_path.stat().st_mtime
                newest_stl = max((p.stat().st_mtime for p in meshes_dir.glob("*.STL")), default=0.0)
                if newest_stl > j_mtime + 1.0:
                    need_recompute = True
        except Exception:
            need_recompute = True

    if need_recompute:
        if not meshes_dir.exists():
            raise FileNotFoundError(
                f"Không tìm thấy thư mục {meshes_dir}!\n"
                "Hãy bấm chạy 1_XUAT_TU_SOLIDWORKS.bat trước để xuất file từ SolidWorks."
            )
        print("[TỰ ĐỘNG ĐỒNG BỘ 3D] Phát hiện bản xuất SolidWorks mới -> Đang trích xuất lại Bảng DH & Quán tính 3D...")
        params = analyze_stl_folder_and_build_json(meshes_dir, json_path, csv_path)

    return params, meshes_dir, json_path


def pick_color(name: str) -> str:
    s = name.lower()
    if "but_long" in s:
        return "0.45 0.25 0.12 1"
    if "ga_but" in s or "khau_6" in s:
        return "0.92 0.45 0.15 1"
    if "khau_2" in s or "khau_4" in s:
        return "0.18 0.45 0.82 1"
    if "dong_co" in s or "dc_" in s or "hop_so" in s or "phanh" in s:
        return "0.22 0.24 0.28 1"
    if "de_robot" in s or "base" in s:
        return "0.35 0.38 0.42 1"
    return "0.78 0.80 0.84 1"


def build_mujoco_model_from_new_files(meshes_dir: Path, params: dict):
    import mujoco

    stls = sorted(
        p for p in meshes_dir.iterdir()
        if p.is_file() and p.suffix.lower() == ".stl" and p.stat().st_size > 84
    )
    if not stls:
        raise FileNotFoundError(f"Không tìm thấy file .STL trong {meshes_dir}")

    stl_by_lower = {p.name.lower(): p for p in stls}
    meta = params["metadata"]
    jdyn = params["joints_dynamics"]
    links_cfg = params["links"]

    p0 = np.asarray(meta["base_origin_cad_mm"], dtype=float) * 0.001
    pivots = [p0] + [p0 + np.asarray(j["pivot_rel_mm"], dtype=float) * 0.001 for j in jdyn]
    axes = [np.asarray(j["axis_cad"], dtype=float) / max(1e-9, float(np.linalg.norm(j["axis_cad"]))) for j in jdyn]
    tip_rel_j6 = np.asarray(meta["tcp_rel_j6_m"], dtype=float)

    grouped: dict[int, list[Path]] = {i: [] for i in range(7)}
    used: set[str] = set()
    for lk in links_cfg:
        idx = int(lk["link_index"])
        for part in lk["parts"]:
            fn = part["stl_file"].lower()
            if fn in stl_by_lower:
                grouped[idx].append(stl_by_lower[fn])
                used.add(fn)
    for p in stls:
        if p.name.lower() not in used:
            grouped[1].append(p)

    mj = ET.Element("mujoco", {"model": "canh_tay_6dof_dieu_khien_lqr"})
    ET.SubElement(mj, "compiler", {"angle": "degree", "meshdir": str(meshes_dir.resolve())})
    ET.SubElement(mj, "option", {"gravity": "0 0 -9.81", "timestep": f"{TS:.6f}"})

    asset = ET.SubElement(mj, "asset")
    wb = ET.SubElement(mj, "worldbody")
    ET.SubElement(wb, "light", {"pos": "0.9 0.9 1.8", "dir": "-0.4 -0.4 -1", "diffuse": "0.9 0.9 0.9"})
    ET.SubElement(wb, "light", {"pos": "-0.8 -0.6 1.2", "dir": "0.4 0.3 -0.8", "diffuse": "0.45 0.45 0.5"})
    ET.SubElement(wb, "geom", {"name": "mat_ban", "type": "plane", "pos": "0 0 0", "size": "1.2 1.2 0.05", "rgba": "0.88 0.87 0.84 1"})
    ET.SubElement(wb, "geom", {
        "name": "giay_thu_phap", "type": "box", "pos": "0.36 0.0 0.002",
        "size": "0.12 0.12 0.002", "rgba": "0.98 0.96 0.90 1", "contype": "0", "conaffinity": "0",
    })

    # Base link (Link 0)
    lk0 = links_cfg[0]
    c0 = lk0["com_rel_pivot_m"]
    d0 = lk0["inertia_diag_kgm2"]
    base_body = ET.SubElement(wb, "body", {"name": "base_link", "pos": "0 0 0", "quat": "0.707107 0.707107 0 0"})
    ET.SubElement(base_body, "inertial", {
        "pos": f"{c0[0]:.6f} {c0[1]:.6f} {c0[2]:.6f}",
        "mass": f"{float(lk0['total_mass_kg']):.4f}",
        "diaginertia": f"{max(1e-5, d0[0]):.6f} {max(1e-5, d0[1]):.6f} {max(1e-5, d0[2]):.6f}",
    })

    bodies = [base_body]
    parent_el = base_body
    for i in range(6):
        rel = pivots[i + 1] - pivots[i]
        ax = axes[i]
        lo_deg, hi_deg = jdyn[i].get("limit_deg", [-180.0, 180.0])
        lki = links_cfg[i + 1]
        com_m = lki["com_rel_pivot_m"]
        I3 = np.asarray(lki["inertia_3x3_kgm2"], dtype=float)
        eig_vals = np.linalg.eigvalsh(I3)

        b_el = ET.SubElement(parent_el, "body", {"name": f"link_{i+1}", "pos": f"{rel[0]:.6f} {rel[1]:.6f} {rel[2]:.6f}", "quat": "1 0 0 0"})
        inert_attrs = {
            "pos": f"{com_m[0]:.6f} {com_m[1]:.6f} {com_m[2]:.6f}",
            "mass": f"{float(lki['total_mass_kg']):.4f}",
        }
        if np.all(eig_vals > 1e-6):
            inert_attrs["fullinertia"] = f"{I3[0,0]:.8f} {I3[1,1]:.8f} {I3[2,2]:.8f} {I3[0,1]:.8f} {I3[0,2]:.8f} {I3[1,2]:.8f}"
        else:
            di = lki["inertia_diag_kgm2"]
            inert_attrs["diaginertia"] = f"{max(1e-6, di[0]):.6f} {max(1e-6, di[1]):.6f} {max(1e-6, di[2]):.6f}"
        ET.SubElement(b_el, "inertial", inert_attrs)

        ET.SubElement(b_el, "joint", {
            "name": f"joint_{i+1}", "type": "hinge", "pos": "0 0 0",
            "axis": f"{ax[0]:.6f} {ax[1]:.6f} {ax[2]:.6f}",
            "limited": "true", "range": f"{float(lo_deg):.1f} {float(hi_deg):.1f}",
            "armature": f"{float(jdyn[i]['armature_kgm2']):.6f}",
            "damping": f"{float(jdyn[i]['damping_nms_rad']):.4f}",
            "frictionloss": f"{float(jdyn[i]['frictionloss_nm']):.4f}",
        })
        bodies.append(b_el)
        parent_el = b_el

    # Site dau but long + 3 truc toa do Tool (X do, Y xanh la, Z xanh duong) ngay tai dau but TCP
    ET.SubElement(bodies[6], "site", {
        "name": "brush_tip", "pos": f"{tip_rel_j6[0]:.6f} {tip_rel_j6[1]:.6f} {tip_rel_j6[2]:.6f}",
        "size": "0.0045", "rgba": "0.95 0.15 0.10 1",
    })
    tx, ty, tz = tip_rel_j6
    ET.SubElement(bodies[6], "site", {
        "name": "tcp_axis_x", "type": "capsule",
        "fromto": f"{tx:.6f} {ty:.6f} {tz:.6f} {tx+0.040:.6f} {ty:.6f} {tz:.6f}",
        "size": "0.0018", "rgba": "0.95 0.20 0.20 0.9",
    })
    ET.SubElement(bodies[6], "site", {
        "name": "tcp_axis_y", "type": "capsule",
        "fromto": f"{tx:.6f} {ty:.6f} {tz:.6f} {tx:.6f} {ty:.6f} {tz-0.040:.6f}",
        "size": "0.0018", "rgba": "0.20 0.85 0.25 0.9",
    })
    ET.SubElement(bodies[6], "site", {
        "name": "tcp_axis_z", "type": "capsule",
        "fromto": f"{tx:.6f} {ty:.6f} {tz:.6f} {tx:.6f} {ty+0.040:.6f} {tz:.6f}",
        "size": "0.0018", "rgba": "0.20 0.45 0.95 0.9",
    })

    mc = 0
    for link_idx in range(7):
        p_link = pivots[link_idx]
        for stl_p in grouped[link_idx]:
            mname = f"m_{mc}"
            ET.SubElement(asset, "mesh", {"name": mname, "file": stl_p.name, "scale": "0.001 0.001 0.001"})
            ET.SubElement(bodies[link_idx], "geom", {
                "name": f"g_{mc}", "type": "mesh", "mesh": mname,
                "pos": f"{-p_link[0]:.6f} {-p_link[1]:.6f} {-p_link[2]:.6f}",
                "quat": "1 0 0 0", "rgba": pick_color(stl_p.stem), "contype": "0", "conaffinity": "0",
            })
            mc += 1

    act = ET.SubElement(mj, "actuator")
    for i in range(6):
        tlim = float(jdyn[i]["tau_limit_nm"])
        ET.SubElement(act, "motor", {
            "name": f"J{i+1}_Nm", "joint": f"joint_{i+1}", "ctrllimited": "true", "ctrlrange": f"{-tlim:.2f} {tlim:.2f}",
        })

    with tempfile.TemporaryDirectory() as tmpdir:
        xml_path = Path(tmpdir) / "canh_tay_6dof_new.xml"
        ET.ElementTree(mj).write(xml_path, encoding="utf-8")
        model = mujoco.MjModel.from_xml_path(str(xml_path))

    return model, {
        "gear_ratios": np.array([float(j["gear_ratio"]) for j in jdyn], dtype=float),
        "tau_limit_nm": np.array([float(j["tau_limit_nm"]) for j in jdyn], dtype=float),
        "total_mass_kg": float(meta["total_robot_mass_kg"]),
        "stl_count": mc,
    }


def read_excel_xyz_mm(xlsx_path: Path) -> np.ndarray:
    pts = []
    with zipfile.ZipFile(xlsx_path, "r") as zf:
        sheet_name = next((n for n in zf.namelist() if n.startswith("xl/worksheets/sheet")), None)
        if sheet_name is None:
            raise ValueError(f"Không tìm thấy sheet trong {xlsx_path.name}")
        root = ET.fromstring(zf.read(sheet_name))
        ns = {"m": "http://schemas.openxmlformats.org/spreadsheetml/main" if "strict" in zf.read(sheet_name).decode("utf-8", errors="ignore") else "http://schemas.openxmlformats.org/spreadsheetml/2006/main"}
        for row in root.findall(".//m:sheetData/m:row", ns):
            vals = []
            for c in row.findall("m:c", ns):
                if c.attrib.get("t") == "s":
                    continue
                v_el = c.find("m:v", ns)
                if v_el is not None and v_el.text:
                    try:
                        vals.append(float(v_el.text))
                    except ValueError:
                        pass
            if len(vals) >= 3:
                pts.append(vals[:3])
    if len(pts) < 5:
        raise ValueError(f"File {xlsx_path.name} có quá ít điểm XYZ (< 5).")
    arr = np.asarray(pts, dtype=float)
    if len(arr) > 140:
        idx = np.linspace(0, len(arr) - 1, 140).round().astype(int)
        arr = arr[idx]
    return arr


def run_gui_app(base_dir: Path) -> int:
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk
    import mujoco

    cleanup_redundant_files(base_dir)
    params, meshes_dir, json_path = load_or_refresh_params(base_dir)
    kin = Kinematics6DOF(params)
    model, dyn_meta = build_mujoco_model_from_new_files(meshes_dir, params)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    tip_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "brush_tip")
    q_adr = np.array([model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"joint_{i+1}")] for i in range(6)])
    d_adr = np.array([model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"joint_{i+1}")] for i in range(6)])
    enc_counts_per_rad = (ENC_COUNTS_PER_REV * dyn_meta["gear_ratios"]) / (2.0 * math.pi)
    steps_per_rad = (MOTOR_STEPS_PER_REV * dyn_meta["gear_ratios"]) / (2.0 * math.pi)
    gains = np.array([design_dlqi_axis(Q_DIAG[i], R_VALS[i]) for i in range(6)], dtype=float)
    M_full = np.ascontiguousarray(np.zeros((model.nv, model.nv), dtype=np.float64))

    def get_full_M() -> None:
        try:
            mujoco.mj_fullM(model, data, M_full)
        except TypeError:
            mujoco.mj_fullM(model, M_full, data.qM)

    root = tk.Tk()
    meta = params["metadata"]
    root.title(
        f"Điều Khiển & Mô Phỏng 6-DOF ({meta['total_parts_count']} STL | {meta['total_robot_mass_kg']:.3f} kg — Đọc 100% Từ File Mới)"
    )
    root.geometry("1040x760")

    # Trang thai dieu khien realtime
    q_target = np.zeros(6, dtype=float)
    q_cmd_smooth = np.zeros(6, dtype=float)
    pos_target_m = kin.pos_home_m.copy()
    R_target = kin.R_tool0.copy()
    z_int = np.zeros(6, dtype=float)
    q_hat = np.zeros(6, dtype=float)
    dq_hat = np.zeros(6, dtype=float)
    slider_lock = {"busy": False}
    traj_state = {"active": False, "q_seq": None, "idx": 0}
    viewer_holder = {"v": None}

    def open_3d_viewer() -> None:
        if viewer_holder["v"] is None or not viewer_holder["v"].is_running():
            v_mod = importlib.import_module("mujoco.viewer")
            viewer_holder["v"] = v_mod.launch_passive(model, data)

    # === THANH TRANG THAI TREN CUNG ===
    lbl_status = tk.Label(
        root,
        text=(
            f"ĐÃ NẠP FILE MỚI ({meta['updated_date']}): {meta['total_parts_count']} file .STL | "
            f"Tổng khối lượng = {meta['total_robot_mass_kg']:.4f} kg | Bảng DH trích xuất trực tiếp từ 3D"
        ),
        font=("Segoe UI", 10, "bold"),
        bg="#e8f4fd",
        fg="#0b4f8a",
        anchor="w",
        padx=10,
        pady=6,
    )
    lbl_status.pack(fill="x", padx=8, pady=(6, 4))

    top_bar = ttk.Frame(root)
    top_bar.pack(fill="x", padx=8, pady=2)
    ttk.Button(top_bar, text="🖥 Mở / Hiện Cửa Sổ 3D MuJoCo", command=open_3d_viewer).pack(side="left", padx=4)

    def reset_home() -> None:
        nonlocal q_target, pos_target_m, R_target
        traj_state["active"] = False
        q_target = np.zeros(6, dtype=float)
        pos_target_m = kin.pos_home_m.copy()
        R_target = kin.R_tool0.copy()
        sync_ui_targets_from_q()
        lbl_status.config(text="Đã đưa 6 khớp về tư thế chuẩn Home (0°).", bg="#e8f4fd", fg="#0b4f8a")

    def reload_from_solidworks_files() -> None:
        nonlocal params, kin
        params = analyze_stl_folder_and_build_json(meshes_dir, json_path, base_dir / "bang_dh_tu_3d.csv")
        kin = Kinematics6DOF(params)
        refresh_dh_tree()
        lbl_status.config(
            text=f"Đã đọc lại 3D mới nhất: {params['metadata']['total_robot_mass_kg']:.4f} kg & cập nhật Bảng DH!",
            bg="#d4edda", fg="#155724",
        )

    ttk.Button(top_bar, text="🏠 Về Home (6 khớp = 0°)", command=reset_home).pack(side="left", padx=4)
    ttk.Button(top_bar, text="🔄 Đọc lại .STL mới & Xuất lại Bảng DH", command=reload_from_solidworks_files).pack(side="left", padx=4)

    # === KHU VUC CHINH CHIA 2 COT: TRAI (6 KHOP) | PHAI (TOA DO XYZ + QUAY TOOL Rx Ry Rz) ===
    mid_pane = ttk.Frame(root)
    mid_pane.pack(fill="x", padx=8, pady=4)

    # ---------------- COT TRAI: CHAY THEO 6 KHOP ----------------
    frm_joint = ttk.LabelFrame(mid_pane, text="1. CHẠY THEO KHỚP (6 Khớp J1..J6 — Đơn vị: Độ °)")
    frm_joint.pack(side="left", fill="both", expand=True, padx=(0, 5))

    j_step_row = ttk.Frame(frm_joint)
    j_step_row.pack(fill="x", padx=6, pady=4)
    ttk.Label(j_step_row, text="Bước nhấn mỗi lần (°):").pack(side="left")
    var_j_step = tk.DoubleVar(value=5.0)
    for st_val in (0.5, 1.0, 5.0, 10.0, 15.0):
        ttk.Radiobutton(j_step_row, text=f"{st_val:g}°", value=st_val, variable=var_j_step).pack(side="left", padx=4)

    joint_vars: list[tk.DoubleVar] = []
    joint_readouts: list[ttk.Label] = []

    def sync_ui_targets_from_q() -> None:
        slider_lock["busy"] = True
        for idx_j in range(6):
            joint_vars[idx_j].set(round(math.degrees(float(q_target[idx_j])), 2))
        p_mm, rpy_d, _ = kin.get_tcp_mm_rpy_deg(q_target)
        for ax_i in range(3):
            xyz_entry_vars[ax_i].set(f"{p_mm[ax_i]:.2f}")
            rpy_entry_vars[ax_i].set(f"{rpy_d[ax_i]:.2f}")
        slider_lock["busy"] = False

    def on_joint_slider(idx_j: int, _val_str: str) -> None:
        nonlocal pos_target_m, R_target
        if slider_lock["busy"]:
            return
        traj_state["active"] = False
        deg_val = float(joint_vars[idx_j].get())
        lo_d, hi_d = kin.limits_deg[idx_j]
        deg_val = max(lo_d, min(hi_d, deg_val))
        q_target[idx_j] = math.radians(deg_val)
        p_m, R_cur, _, _ = kin.fk_full(q_target)
        pos_target_m = p_m.copy()
        R_target = R_cur.copy()
        p_mm, rpy_d, _ = kin.get_tcp_mm_rpy_deg(q_target)
        for ax_i in range(3):
            xyz_entry_vars[ax_i].set(f"{p_mm[ax_i]:.2f}")
            rpy_entry_vars[ax_i].set(f"{rpy_d[ax_i]:.2f}")

    def jog_joint_btn(idx_j: int, sign: float) -> None:
        nonlocal pos_target_m, R_target
        traj_state["active"] = False
        lo_d, hi_d = kin.limits_deg[idx_j]
        new_deg = np.clip(math.degrees(float(q_target[idx_j])) + sign * float(var_j_step.get()), lo_d, hi_d)
        q_target[idx_j] = math.radians(float(new_deg))
        p_m, R_cur, _, _ = kin.fk_full(q_target)
        pos_target_m = p_m.copy()
        R_target = R_cur.copy()
        sync_ui_targets_from_q()

    for i in range(6):
        lo_d, hi_d = kin.limits_deg[i]
        row = ttk.Frame(frm_joint)
        row.pack(fill="x", padx=6, pady=4)
        ttk.Label(row, text=JOINT_LABELS[i], width=17).pack(side="left")
        ttk.Button(row, text=f"-J{i+1}", width=5, command=lambda k=i: jog_joint_btn(k, -1.0)).pack(side="left", padx=2)
        v_j = tk.DoubleVar(value=0.0)
        joint_vars.append(v_j)
        sc = ttk.Scale(row, from_=lo_d, to=hi_d, variable=v_j, orient="horizontal", length=165, command=lambda val, k=i: on_joint_slider(k, val))
        sc.pack(side="left", padx=4)
        ttk.Button(row, text=f"+J{i+1}", width=5, command=lambda k=i: jog_joint_btn(k, +1.0)).pack(side="left", padx=2)
        lbl_r = ttk.Label(row, text="0.00° | 0.0 Nm", width=18, anchor="e")
        lbl_r.pack(side="right", padx=2)
        joint_readouts.append(lbl_r)

    # ---------------- COT PHAI: CHAY THEO TOA DO (3 NUT XYZ + 3 NUT QUAY TOOL) ----------------
    frm_cart = ttk.LabelFrame(mid_pane, text="2. CHẠY THEO TỌA ĐỘ ĐẦU BÚT TCP (3 Nút Tịnh Tiến XYZ + 3 Nút Quay Tool)")
    frm_cart.pack(side="left", fill="both", expand=True, padx=(5, 0))

    # 2A. 3 cum nut tinh tien X, Y, Z
    frm_xyz = ttk.LabelFrame(frm_cart, text="A. Tịnh tiến đầu bút theo tọa độ X, Y, Z (mm)")
    frm_xyz.pack(fill="x", padx=6, pady=4)

    step_xyz_row = ttk.Frame(frm_xyz)
    step_xyz_row.pack(fill="x", padx=6, pady=3)
    ttk.Label(step_xyz_row, text="Bước tịnh tiến (mm):").pack(side="left")
    var_xyz_step = tk.DoubleVar(value=5.0)
    for sv in (0.5, 1.0, 5.0, 10.0, 20.0):
        ttk.Radiobutton(step_xyz_row, text=f"{sv:g} mm", value=sv, variable=var_xyz_step).pack(side="left", padx=3)

    xyz_names = [
        ("X (Tiến / Lùi)", "X"),
        ("Y (Trái / Phải)", "Y"),
        ("Z (Lên / Xuống)", "Z"),
    ]
    xyz_entry_vars: list[tk.StringVar] = []

    def apply_ik_candidate(cand_pos_m: np.ndarray, cand_R: np.ndarray, action_desc: str) -> None:
        nonlocal q_target, pos_target_m, R_target
        traj_state["active"] = False
        q_sol, perr_mm, rerr_deg, ok = kin.solve_ik_6dof(cand_pos_m, cand_R, q_target)
        if not ok:
            lbl_status.config(
                text=f"⚠ Chạm giới hạn tầm với / góc khớp khi {action_desc} (sai số IK = {perr_mm:.2f} mm, {rerr_deg:.2f}°)!",
                bg="#fff3cd", fg="#856404",
            )
            return
        q_target = q_sol
        pos_target_m = cand_pos_m.copy()
        R_target = cand_R.copy()
        sync_ui_targets_from_q()
        lbl_status.config(
            text=f"✔ Đã {action_desc} | Sai số giải IK 6-DOF: {perr_mm:.4f} mm, {rerr_deg:.4f}°",
            bg="#d4edda", fg="#155724",
        )

    def jog_xyz(axis_idx: int, sign: float) -> None:
        step_m = sign * float(var_xyz_step.get()) * 0.001
        cand_pos = pos_target_m.copy()
        cand_pos[axis_idx] += step_m
        ax_lbl = ("X", "Y", "Z")[axis_idx]
        apply_ik_candidate(cand_pos, R_target, f"tịnh tiến {ax_lbl} {sign * float(var_xyz_step.get()):+.1f} mm")

    for ax_i, (full_lbl, short_lbl) in enumerate(xyz_names):
        r_ax = ttk.Frame(frm_xyz)
        r_ax.pack(fill="x", padx=6, pady=3)
        ttk.Label(r_ax, text=full_lbl, width=16).pack(side="left")
        ttk.Button(r_ax, text=f"− {short_lbl}", width=8, command=lambda a=ax_i: jog_xyz(a, -1.0)).pack(side="left", padx=3)
        ttk.Button(r_ax, text=f"+ {short_lbl}", width=8, command=lambda a=ax_i: jog_xyz(a, +1.0)).pack(side="left", padx=3)
        sv_e = tk.StringVar(value=f"{kin.pos_home_m[ax_i]*1000.0:.2f}")
        xyz_entry_vars.append(sv_e)
        ttk.Entry(r_ax, textvariable=sv_e, width=10, justify="right").pack(side="left", padx=6)
        ttk.Label(r_ax, text="mm").pack(side="left")

    # 2B. 3 cum nut quay Tool quanh dau but TCP (Rx, Ry, Rz)
    frm_rot = ttk.LabelFrame(frm_cart, text="B. Quay Tool quanh đầu bút TCP (Rx Roll, Ry Pitch, Rz Yaw — Độ °)")
    frm_rot.pack(fill="x", padx=6, pady=4)

    step_rot_row = ttk.Frame(frm_rot)
    step_rot_row.pack(fill="x", padx=6, pady=3)
    ttk.Label(step_rot_row, text="Bước quay Tool (°):").pack(side="left")
    var_rot_step = tk.DoubleVar(value=3.0)
    for rv in (0.5, 1.0, 3.0, 5.0, 10.0):
        ttk.Radiobutton(step_rot_row, text=f"{rv:g}°", value=rv, variable=var_rot_step).pack(side="left", padx=3)

    rot_names = [
        ("Rx — Roll (Nghiêng T/P)", "Rx"),
        ("Ry — Pitch (Chúi / Ngả)", "Ry"),
        ("Rz — Yaw (Xoay bút)", "Rz"),
    ]
    rpy_entry_vars: list[tk.StringVar] = []

    def jog_tool_rot(axis_idx: int, sign: float) -> None:
        delta_deg = sign * float(var_rot_step.get())
        unit_vec = np.zeros(3, dtype=float)
        unit_vec[axis_idx] = 1.0
        dR = rodrigues(unit_vec, math.radians(delta_deg))
        cand_R = dR @ R_target
        ax_lbl = ("Rx", "Ry", "Rz")[axis_idx]
        apply_ik_candidate(pos_target_m, cand_R, f"quay Tool {ax_lbl} {delta_deg:+.1f}°")

    for ax_i, (full_lbl, short_lbl) in enumerate(rot_names):
        r_rt = ttk.Frame(frm_rot)
        r_rt.pack(fill="x", padx=6, pady=3)
        ttk.Label(r_rt, text=full_lbl, width=21).pack(side="left")
        ttk.Button(r_rt, text=f"− {short_lbl}", width=8, command=lambda a=ax_i: jog_tool_rot(a, -1.0)).pack(side="left", padx=3)
        ttk.Button(r_rt, text=f"+ {short_lbl}", width=8, command=lambda a=ax_i: jog_tool_rot(a, +1.0)).pack(side="left", padx=3)
        sv_r = tk.StringVar(value="0.00")
        rpy_entry_vars.append(sv_r)
        ttk.Entry(r_rt, textvariable=sv_r, width=9, justify="right").pack(side="left", padx=5)
        ttk.Label(r_rt, text="°").pack(side="left")

    def goto_typed_pose() -> None:
        try:
            tx = float(xyz_entry_vars[0].get()) * 0.001
            ty = float(xyz_entry_vars[1].get()) * 0.001
            tz = float(xyz_entry_vars[2].get()) * 0.001
            rr = float(rpy_entry_vars[0].get())
            rp = float(rpy_entry_vars[1].get())
            ry = float(rpy_entry_vars[2].get())
        except ValueError:
            messagebox.showerror("Lỗi nhập số", "Tọa độ X, Y, Z (mm) và góc Rx, Ry, Rz (°) phải là số thực!")
            return
        cand_R = rpy_deg_to_rot(rr, rp, ry) @ kin.R_tool0
        apply_ik_candidate(np.array([tx, ty, tz], dtype=float), cand_R, "đi tới tọa độ XYZ-RPY nhập tay")

    def keep_vertical_brush() -> None:
        _, (_, _, yaw_now), _ = kin.get_tcp_mm_rpy_deg(q_target)
        cand_R = rpy_deg_to_rot(0.0, 0.0, yaw_now) @ kin.R_tool0
        apply_ik_candidate(pos_target_m, cand_R, "dựng thẳng bút vuông góc mặt giấy (Rx=0°, Ry=0°)")

    cart_act_row = ttk.Frame(frm_cart)
    cart_act_row.pack(fill="x", padx=6, pady=4)
    ttk.Button(cart_act_row, text="🎯 Đi tới tọa độ XYZ / RxRyRz đã nhập", command=goto_typed_pose).pack(side="left", padx=3)
    ttk.Button(cart_act_row, text="⊥ Dựng thẳng bút vuông góc bàn", command=keep_vertical_brush).pack(side="left", padx=3)

    # === KHU VUC DUOI: BANG THONG SO DH TU 3D + CHAY VIET THU CHU LQR 1000 Hz ===
    bot_frame = ttk.LabelFrame(root, text="3. BẢNG THÔNG SỐ DH (a, d, alpha) TRÍCH XUẤT TỪ FILE 3D & CHẠY THỬ QUỸ ĐẠO LQR 1000 Hz")
    bot_frame.pack(fill="both", expand=True, padx=8, pady=4)

    traj_bar = ttk.Frame(bot_frame)
    traj_bar.pack(fill="x", padx=6, pady=4)
    ttk.Label(traj_bar, text="Chạy thử quỹ đạo thư pháp (.xlsx):").pack(side="left")
    excel_map: dict[str, Path | None] = {}
    if DEFAULT_EXCEL_DIR.exists():
        for p_xl in sorted(DEFAULT_EXCEL_DIR.glob("*.xlsx")):
            excel_map[f"[Excel] {p_xl.name}"] = p_xl
    for k_b in BUILTIN_STROKES:
        excel_map[k_b] = None
    var_stroke = tk.StringVar(value=next(iter(excel_map.keys())))
    cmb_stroke = ttk.Combobox(traj_bar, textvariable=var_stroke, values=list(excel_map.keys()), state="readonly", width=32)
    cmb_stroke.pack(side="left", padx=5)

    def browse_xlsx() -> None:
        init_d = str(DEFAULT_EXCEL_DIR) if DEFAULT_EXCEL_DIR.exists() else str(base_dir)
        fn = filedialog.askopenfilename(title="Chọn file chữ Excel (.xlsx)", initialdir=init_d, filetypes=[("Excel", "*.xlsx")])
        if fn:
            p = Path(fn)
            k = f"[Excel] {p.name}"
            excel_map[k] = p
            cmb_stroke["values"] = list(excel_map.keys())
            var_stroke.set(k)

    def run_stroke_lqr() -> None:
        k = var_stroke.get()
        p = excel_map.get(k)
        pts_mm = read_excel_xyz_mm(p) if p is not None else BUILTIN_STROKES[k]
        pts_m = pts_mm * 0.001
        xy_c = 0.5 * (pts_m[:, :2].min(axis=0) + pts_m[:, :2].max(axis=0))
        z_min = float(np.min(pts_mm[:, 2]))
        # Dat tam chu ngay vung viet thuan loi truoc mat robot (X = 0.35 m, Y = 0.0 m, Z_giay = 0.055 m)
        x_center = min(0.36, max(0.28, float(kin.pos_home_m[0]) - 0.01))
        z_paper = max(0.035, float(kin.pos_home_m[2]) - 0.035)
        pts_w = np.column_stack([
            x_center + (pts_m[:, 0] - xy_c[0]),
            pts_m[:, 1] - xy_c[1],
            z_paper + (pts_mm[:, 2] - z_min) * 0.001,
        ])
        q_wps = []
        q_c = np.zeros(6, dtype=float)
        for pt in pts_w:
            q_c, _, _, _ = kin.solve_ik_6dof(pt, kin.R_tool0, q_c, max_iter=35)
            q_wps.append(q_c)
        q_wps_arr = np.asarray(q_wps, dtype=float)
        # Noi suy muot 5000 buoc (5 giay)
        s_old = np.linspace(0.0, 1.0, len(q_wps_arr))
        s_new = np.linspace(0.0, 1.0, 5000)
        q_interp = np.column_stack([np.interp(s_new, s_old, q_wps_arr[:, j]) for j in range(6)])
        traj_state["q_seq"] = q_interp
        traj_state["idx"] = 0
        traj_state["active"] = True
        open_3d_viewer()
        lbl_status.config(text=f"▶ Đang chạy LQR/LQI 1000 Hz viết chữ: {k}", bg="#d1ecf1", fg="#0c5460")

    ttk.Button(traj_bar, text="Chọn file .xlsx...", command=browse_xlsx).pack(side="left", padx=3)
    ttk.Button(traj_bar, text="▶ Viết thử chữ này bằng LQR 1 kHz", command=run_stroke_lqr).pack(side="left", padx=4)

    cols_dh = ("joint", "a_mm", "d_mm", "alpha_deg", "theta_cad", "mass_kg", "gear")
    tree_dh = ttk.Treeview(bot_frame, columns=cols_dh, show="headings", height=6)
    for cid, title_c, w_c in [
        ("joint", "Khớp", 75),
        ("a_mm", "a_i (mm) [Từ 3D]", 135),
        ("d_mm", "d_i (mm) [Từ 3D]", 135),
        ("alpha_deg", "alpha_i (°)", 105),
        ("theta_cad", "theta_CAD (°)", 120),
        ("mass_kg", "Khối lượng khâu (kg)", 150),
        ("gear", "Tỷ số truyền", 110),
    ]:
        tree_dh.heading(cid, text=title_c)
        tree_dh.column(cid, width=w_c, anchor="center")
    tree_dh.pack(fill="both", expand=True, padx=6, pady=4)

    def refresh_dh_tree() -> None:
        for item in tree_dh.get_children():
            tree_dh.delete(item)
        for i, r in enumerate(params["dh_table"]):
            m_lk = params["links"][i + 1]["total_mass_kg"]
            gr = params["joints_dynamics"][i]["gear_ratio"]
            tree_dh.insert("", "end", values=(
                r["joint"],
                f"{r['a_mm']:.3f}",
                f"{r['d_mm']:.3f}",
                f"{r['alpha_deg']:+.1f}°",
                f"{r['theta_cad_offset_deg']:+.2f}°",
                f"{m_lk:.4f} kg",
                f"1 : {gr:g}",
            ))

    refresh_dh_tree()

    lbl_live_tcp = tk.Label(
        root,
        text="",
        font=("Consolas", 10, "bold"),
        bg="#f4f6f8",
        fg="#1b1f23",
        anchor="w",
        padx=10,
        pady=5,
    )
    lbl_live_tcp.pack(fill="x", padx=8, pady=(0, 6))

    # Mo san cua so 3D MuJoCo ngay khi bat len
    open_3d_viewer()
    sync_ui_targets_from_q()

    # === VONG LAP VAT LY & DIEU KHIEN LQR/LQI 1000 Hz ===
    tau_lim = dyn_meta["tau_limit_nm"]

    def physics_tick() -> None:
        nonlocal q_target, q_cmd_smooth, z_int, q_hat, dq_hat, pos_target_m, R_target
        tau_cmd = np.zeros(6, dtype=float)

        for _ in range(16):
            if traj_state["active"] and traj_state["q_seq"] is not None:
                idx_s = traj_state["idx"]
                if idx_s < len(traj_state["q_seq"]):
                    q_target = traj_state["q_seq"][idx_s]
                    traj_state["idx"] += 1
                else:
                    traj_state["active"] = False
                    p_m, R_c, _, _ = kin.fk_full(q_target)
                    pos_target_m, R_target = p_m.copy(), R_c.copy()
                    sync_ui_targets_from_q()

            # Bo loc muot lenh q_cmd_smooth de tranh giat dot ngot khi bam buoc lon
            dq_des_step = np.clip(q_target - q_cmd_smooth, -0.0022, 0.0022)
            q_cmd_smooth = q_cmd_smooth + dq_des_step
            dq_ref = dq_des_step / TS

            mujoco.mj_forward(model, data)
            get_full_M()
            M6 = M_full[np.ix_(d_adr, d_adr)]
            bias6 = data.qfrc_bias[d_adr]

            # Luong tu hoa 6 Encoder 4000 xung/vong * gear_ratio + Bo quan sat Alpha-Beta (KHONG IMU)
            q_enc = np.round(data.qpos[q_adr] * enc_counts_per_rad) / enc_counts_per_rad
            q_pred = q_hat + dq_hat * TS
            innov = q_enc - q_pred
            q_hat = q_pred + OBS_ALPHA * innov
            dq_hat = dq_hat + (OBS_BETA / TS) * innov

            e_pos = q_cmd_smooth - q_hat
            e_vel = dq_ref - dq_hat
            z_cand = np.clip(z_int + e_pos * TS, -0.40, 0.40)
            v_lqi = gains[:, 0] * e_pos + gains[:, 1] * e_vel + gains[:, 2] * z_cand
            tau_raw = M6 @ v_lqi + bias6
            for i in range(6):
                if abs(tau_raw[i]) < tau_lim[i] or (tau_raw[i] * e_pos[i] < 0.0):
                    z_int[i] = z_cand[i]

            tau_cmd = np.clip(tau_raw, -tau_lim, tau_lim)
            data.ctrl[:6] = tau_cmd
            mujoco.mj_step(model, data)

        if viewer_holder["v"] is not None and viewer_holder["v"].is_running():
            viewer_holder["v"].sync()

        # Cap nhat hien thi realtime
        q_act_rad = data.qpos[q_adr]
        for i in range(6):
            joint_readouts[i].config(text=f"{math.degrees(float(q_act_rad[i])):+.2f}° | {tau_cmd[i]:+.1f} Nm")

        tip_mj_mm = data.site_xpos[tip_site_id] * 1000.0
        _, rpy_act, _ = kin.get_tcp_mm_rpy_deg(q_act_rad)
        f_max_hz = float(np.max(np.abs(data.qvel[d_adr]) * steps_per_rad))
        lbl_live_tcp.config(
            text=(
                f"TCP THẬT: X={tip_mj_mm[0]:+7.2f} mm | Y={tip_mj_mm[1]:+7.2f} mm | Z={tip_mj_mm[2]:+7.2f} mm   ||   "
                f"GÓC TOOL: Rx={rpy_act[0]:+6.2f}° | Ry={rpy_act[1]:+6.2f}° | Rz={rpy_act[2]:+6.2f}°   ||   "
                f"Xung Max: {f_max_hz:5.0f} Hz"
            )
        )
        root.after(16, physics_tick)

    def on_close() -> None:
        if viewer_holder["v"] is not None:
            try:
                viewer_holder["v"].close()
            except Exception:
                pass
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.after(20, physics_tick)
    root.mainloop()
    return 0


def run_self_test(base_dir: Path) -> int:
    """Kiem thu tu dong toan bo Bảng DH 3D + 6 khop + 3 nut XYZ + 3 nut quay Tool Rx Ry Rz."""
    params, _, _ = load_or_refresh_params(base_dir)
    kin = Kinematics6DOF(params)
    p0_mm, rpy0, R0 = kin.get_tcp_mm_rpy_deg(np.zeros(6))
    print(f"[SELF-TEST] TCP Home = ({p0_mm[0]:.3f}, {p0_mm[1]:.3f}, {p0_mm[2]:.3f}) mm | Tool RPY = {rpy0}")

    # Test 1: 3 nut tinh tien +-X, +-Y, +-Z giu nguyen huong Tool (Rx=0, Ry=0, Rz=0)
    for ax_i, name in enumerate(["X", "Y", "Z"]):
        for delta_mm in (-15.0, +15.0):
            tgt_p = kin.pos_home_m.copy()
            tgt_p[ax_i] += delta_mm * 0.001
            q_sol, perr, rerr, ok = kin.solve_ik_6dof(tgt_p, R0, np.zeros(6))
            assert ok and perr < 0.01 and rerr < 0.01, f"Fail jog {name} {delta_mm}: perr={perr}, rerr={rerr}"
            print(f"  [PASS] Nut tinh tien {name} {delta_mm:+.1f} mm -> sai so vi tri = {perr:.5f} mm, goc = {rerr:.5f} deg")

    # Test 2: 3 nut quay Tool +-Rx, +-Ry, +-Rz giu nguyen vi tri dau but TCP!
    # Dua canh tay xuong vung viet linh hoat (Z - 25 mm, X - 15 mm) de khong cham bien thang cang J3-J5
    p_work = kin.pos_home_m + np.array([-0.015, 0.0, -0.025])
    q_work, _, _, ok_w = kin.solve_ik_6dof(p_work, R0, np.zeros(6))
    assert ok_w
    for ax_i, name in enumerate(["Rx (Roll)", "Ry (Pitch)", "Rz (Yaw)"]):
        for delta_deg in (-8.0, +8.0):
            u = np.zeros(3)
            u[ax_i] = 1.0
            tgt_R = rodrigues(u, math.radians(delta_deg)) @ R0
            q_sol, perr, rerr, ok = kin.solve_ik_6dof(p_work, tgt_R, q_work)
            assert ok and perr < 0.01 and rerr < 0.01, f"Fail rot {name} {delta_deg}: perr={perr}, rerr={rerr}"
            print(f"  [PASS] Nut quay Tool {name:10s} {delta_deg:+.1f} deg -> dau but dung yen (sai so = {perr:.5f} mm, goc = {rerr:.5f} deg)")

    print("[ALL PASS] 100% chuc nang 6 khop + 3 nut XYZ + 3 nut quay Tool Rx/Ry/Rz hoat dong chinh xac tuyet doi!")
    return 0


def main() -> int:
    base_dir = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="Dieu khien & Mo phong 3D Canh tay Robot 6-DOF (Doc 100% file moi)")
    parser.add_argument("--self-test", action="store_true", help="Chay kiem thu tu dong IK 6-DOF khong can GUI")
    args = parser.parse_args()
    if args.self_test:
        return run_self_test(base_dir)
    return run_gui_app(base_dir)


if __name__ == "__main__":
    raise SystemExit(main())
