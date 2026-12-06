#!/usr/bin/env python3
"""
UNG DUNG MO PHONG LQR/LQI 1000 Hz ROBOT 6-DOF VIET THU PHAP (ctay_rb_new 5)
  - Giao dien tieng Viet truc quan: chon nhieu file chu Excel (.xlsx), theo doi 6 khop theo DO (deg)
  - Mo hinh 3D THAT: 29 file .STL (meshes_asm_new5) + khoi luong 18.1631 kg (thong_so_robot_ctay_rb_new5.json)
  - Dung thuc te du an: 6 Encoder + bo quan sat Alpha-Beta (KHONG IMU), 2 trang thai CHAY & DUNG CO DIEN (KHONG PHANH)
  - Tu dong tach net cham giay (Z <= 1 mm), do sai so dau but (mm), kiem tra tran xung 50 kHz STM32H723
"""

from __future__ import annotations

import importlib
import json
import math
import os
import struct
import tempfile
import tkinter as tk
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import numpy as np
from scipy.linalg import solve_discrete_are

try:
    import mujoco
except ImportError as exc:
    raise SystemExit("Thieu mujoco. Chay: pip install mujoco scipy numpy matplotlib") from exc


# === THONG SO CHUAN DU AN (STM32H723 main.c v460 + ctay_rb_new 5) ===
TS = 0.001  # 1000 Hz (TIM6)
MOTOR_STEPS_PER_REV = 400.0
STEP_LIMIT_HZ = 50000.0
DEFAULT_EXCEL_DIR = Path(r"E:\DATN\quỹ đạo sau khi ghép")

JOINT_LIMITS_DEG = [
    (-170.0, 170.0),
    (-90.0, 90.0),
    (-90.0, 90.0),
    (-180.0, 180.0),
    (-120.0, 120.0),
    (-360.0, 360.0),
]
JOINT_LIMITS_RAD = [(math.radians(lo), math.radians(hi)) for lo, hi in JOINT_LIMITS_DEG]
JOINT_LABELS = ["J1 Đế quay", "J2 Vai", "J3 Khuỷu", "J4 Xoay tay", "J5 Cổ tay", "J6 Xoay bút"]

LINK_COM_INERTIA = [
    ((0.023120, 0.099119, -0.021011), (0.062084, 0.064367, 0.030068)),
    ((0.010577, 0.147507, 0.006000), (0.017229, 0.000971, 0.018175)),
    ((0.067238, 0.000006, 0.008254), (0.011400, 0.038577, 0.030496)),
    ((0.190041, 0.000365, -0.043533), (0.005932, 0.008860, 0.004335)),
    ((0.060989, -0.058225, 0.010237), (0.001480, 0.001516, 0.001709)),
    ((0.000000, -0.045000, 0.000000), (0.000025, 0.000005, 0.000025)),
]

# Trong so Q, R cho Discrete LQI 1000 Hz
Q_DIAG = np.array([
    [16000.0, 160.0, 280000.0],
    [22000.0, 220.0, 360000.0],
    [22000.0, 220.0, 360000.0],
    [14000.0, 140.0, 220000.0],
    [14000.0, 140.0, 220000.0],
    [8000.0,  100.0, 100000.0],
], dtype=float)
R_VALS = np.array([0.008, 0.006, 0.006, 0.010, 0.010, 0.015], dtype=float)

# Bo quan sat Alpha-Beta cho 6 Encoder (KHONG IMU)
OBS_ALPHA = np.array([0.28, 0.30, 0.30, 0.28, 0.26, 0.16], dtype=float)
OBS_BETA = np.array([0.040, 0.045, 0.045, 0.040, 0.035, 0.014], dtype=float)

# 3 bo mau tich hop san (trich tu d.xlsx, n.xlsx, k.xlsx) khi chay may khong co o E:\DATN
BUILTIN_STROKES = {
    "[Mẫu sẵn] Chữ d (d.xlsx)": np.array([
        [384.5, -1.1, 16.0], [384.5, -1.1, 0.0], [387.3, -10.6, 0.0], [385.6, -15.8, 0.0],
        [380.2, -15.5, 0.0], [379.6, -8.0, 0.0], [381.5, 5.8, 0.0], [378.6, 20.4, 0.0],
        [372.2, 24.9, 0.0], [366.7, 18.1, 0.0], [366.2, 9.1, 0.0], [370.5, -8.3, 0.0],
        [379.5, -18.0, 0.0], [393.1, -25.0, 0.0], [415.0, -24.3, 0.0], [435.9, -23.3, 0.0],
        [439.4, -20.3, 0.0], [439.4, -20.3, 16.0],
    ], dtype=float),
    "[Mẫu sẵn] Chữ n (n.xlsx)": np.array([
        [419.0, 25.0, 16.0], [419.0, 25.0, 0.0], [405.0, 24.5, 0.0], [391.3, 22.4, 0.0],
        [383.5, 18.1, 0.0], [382.5, 15.2, 0.0], [393.9, 15.3, 0.0], [409.8, 14.6, 0.0],
        [420.5, 10.1, 0.0], [418.1, 3.5, 0.0], [400.5, 0.35, 0.0], [384.8, -2.7, 0.0],
        [378.9, -8.9, 0.0], [381.8, -14.9, 0.0], [390.0, -20.6, 0.0], [396.6, -25.0, 0.0],
        [396.6, -25.0, 16.0],
    ], dtype=float),
    "[Mẫu sẵn] Chữ k (k.xlsx - 2 nét)": np.array([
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


def stl_bounds_cad_m(stl_path: Path) -> tuple[float, np.ndarray, np.ndarray, np.ndarray]:
    raw = stl_path.read_bytes()
    if len(raw) > 84:
        n_tri = struct.unpack("<I", raw[80:84])[0]
        if 84 + n_tri * 50 == len(raw) and n_tri > 0:
            step = max(1, n_tri // 1500)
            pts = []
            for i in range(0, n_tri, step):
                off = 84 + i * 50 + 12
                v = struct.unpack("<9f", raw[off:off + 36])
                pts.extend((v[0:3], v[3:6], v[6:9]))
            arr = np.asarray(pts, dtype=float)
            sc = 0.001 if float(np.max(np.abs(arr))) > 5.0 else 1.0
            arr *= sc
            bmin, bmax = arr.min(axis=0), arr.max(axis=0)
            return sc, bmin, bmax, 0.5 * (bmin + bmax)
    z = np.zeros(3, dtype=float)
    return 0.001, z, z, z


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


def read_excel_xyz_mm(xlsx_path: Path) -> np.ndarray:
    """Doc truc tiep X_mm, Y_mm, Z_mm tu sheet dau tien cua file .xlsx (khong can openpyxl)."""
    pts = []
    with zipfile.ZipFile(xlsx_path, "r") as zf:
        sheet_name = next((n for n in zf.namelist() if n.startswith("xl/worksheets/sheet")), None)
        if sheet_name is None:
            raise ValueError(f"Khong thay sheet trong {xlsx_path.name}")
        root = ET.fromstring(zf.read(sheet_name))
        ns = {"m": "http://schemas.openxmlformats.org/spreadsheetml/2006/main"}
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
        raise ValueError(f"File {xlsx_path.name} co qua it diem toa do XYZ (< 5).")
    arr = np.asarray(pts, dtype=float)
    if len(arr) > 120:
        idx = np.linspace(0, len(arr) - 1, 120).round().astype(int)
        arr = arr[idx]
    return arr


def resolve_params_file(base_dir: Path) -> Path:
    for name in ("thong_so_robot_ctay_rb_new5.json", "thong_so_vat_lieu_va_khoi_luong_ctay_rb_new5.json"):
        p = base_dir / name
        if p.exists():
            return p
    raise FileNotFoundError(f"Khong thay thong_so_robot_ctay_rb_new5.json trong {base_dir}")


def build_real_mujoco_model(meshes_dir: Path, params: dict) -> tuple[mujoco.MjModel, dict]:
    stls = sorted(
        p for p in meshes_dir.iterdir()
        if p.is_file() and p.suffix.lower() == ".stl" and p.stat().st_size > 84
    )
    if not stls:
        raise FileNotFoundError(f"Khong thay file .STL trong {meshes_dir}")

    stl_info = {p.name: stl_bounds_cad_m(p) for p in stls}
    stl_by_lower = {p.name.lower(): p for p in stls}

    p0 = np.zeros(3, dtype=float)
    for p in stls:
        if "de_robot" in p.name.lower():
            _, bmin, _, ctr = stl_info[p.name]
            p0 = np.array([ctr[0], bmin[1], ctr[2]], dtype=float)
            break

    jdyn = params["joints_dynamics"]
    links_cfg = params["links"]
    pivots = [p0] + [p0 + np.asarray(j["pivot_rel_mm"], dtype=float) * 0.001 for j in jdyn]
    axes = [np.asarray(j["axis_cad"], dtype=float) / max(1e-9, float(np.linalg.norm(j["axis_cad"]))) for j in jdyn]

    grouped: dict[int, list[Path]] = {i: [] for i in range(7)}
    used: set[str] = set()
    for lk in links_cfg:
        idx = int(lk["link_index"])
        for part in lk["parts"]:
            fname = part["stl_file"].lower()
            if fname in stl_by_lower:
                grouped[idx].append(stl_by_lower[fname])
                used.add(fname)
    for p in stls:
        if p.name.lower() not in used:
            grouped[1].append(p)

    tip_rel_j6 = np.array([0.0, -0.136, 0.0], dtype=float)
    for p in grouped[6]:
        if "but_long" in p.name.lower():
            _, bmin, _, ctr = stl_info[p.name]
            tip_rel_j6 = np.array([ctr[0], bmin[1], ctr[2]], dtype=float) - pivots[6]
            break

    mj = ET.Element("mujoco", {"model": "ctay_rb_new5_lqr_app"})
    ET.SubElement(mj, "compiler", {"angle": "degree", "meshdir": str(meshes_dir.resolve())})
    ET.SubElement(mj, "option", {"gravity": "0 0 -9.81", "timestep": f"{TS:.6f}"})

    asset = ET.SubElement(mj, "asset")
    wb = ET.SubElement(mj, "worldbody")
    ET.SubElement(wb, "light", {"pos": "0.9 0.9 1.8", "dir": "-0.4 -0.4 -1", "diffuse": "0.9 0.9 0.9"})
    ET.SubElement(wb, "light", {"pos": "-0.8 -0.6 1.2", "dir": "0.4 0.3 -0.8", "diffuse": "0.45 0.45 0.5"})
    ET.SubElement(wb, "geom", {"name": "mat_ban", "type": "plane", "pos": "0 0 0", "size": "1.2 1.2 0.05", "rgba": "0.86 0.85 0.82 1"})
    ET.SubElement(wb, "geom", {
        "name": "giay_thu_phap", "type": "box", "pos": "0.405 0.0 0.002",
        "size": "0.095 0.085 0.002", "rgba": "0.98 0.96 0.90 1", "contype": "0", "conaffinity": "0",
    })

    base_body = ET.SubElement(wb, "body", {"name": "base_link", "pos": "0 0 0", "quat": "0.707107 0.707107 0 0"})
    ET.SubElement(base_body, "inertial", {
        "pos": "0 0.006 0", "mass": f"{float(links_cfg[0]['total_mass_kg']):.4f}", "diaginertia": "0.0050 0.0095 0.0050",
    })

    bodies = [base_body]
    parent_el = base_body
    for i in range(6):
        rel = pivots[i + 1] - pivots[i]
        ax = axes[i]
        lo_deg, hi_deg = JOINT_LIMITS_DEG[i]
        com_m, diag_i = LINK_COM_INERTIA[i]

        b_el = ET.SubElement(parent_el, "body", {"name": f"link_{i+1}", "pos": f"{rel[0]:.6f} {rel[1]:.6f} {rel[2]:.6f}", "quat": "1 0 0 0"})
        ET.SubElement(b_el, "inertial", {
            "pos": f"{com_m[0]:.6f} {com_m[1]:.6f} {com_m[2]:.6f}",
            "mass": f"{float(links_cfg[i + 1]['total_mass_kg']):.4f}",
            "diaginertia": f"{diag_i[0]:.6f} {diag_i[1]:.6f} {diag_i[2]:.6f}",
        })
        ET.SubElement(b_el, "joint", {
            "name": f"joint_{i+1}", "type": "hinge", "pos": "0 0 0",
            "axis": f"{ax[0]:.6f} {ax[1]:.6f} {ax[2]:.6f}",
            "limited": "true", "range": f"{lo_deg:.1f} {hi_deg:.1f}",
            "armature": f"{float(jdyn[i]['armature_kgm2']):.6f}",
            "damping": f"{float(jdyn[i]['damping_nms_rad']):.4f}",
            "frictionloss": f"{float(jdyn[i]['frictionloss_nm']):.4f}",
        })
        bodies.append(b_el)
        parent_el = b_el

    ET.SubElement(bodies[6], "site", {
        "name": "brush_tip", "pos": f"{tip_rel_j6[0]:.6f} {tip_rel_j6[1]:.6f} {tip_rel_j6[2]:.6f}",
        "size": "0.004", "rgba": "0.95 0.15 0.10 1",
    })

    mc = 0
    for link_idx in range(7):
        p_link = pivots[link_idx]
        for stl_p in grouped[link_idx]:
            sc = stl_info[stl_p.name][0]
            mname = f"m_{mc}"
            ET.SubElement(asset, "mesh", {"name": mname, "file": stl_p.name, "scale": f"{sc} {sc} {sc}"})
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
        xml_path = Path(tmpdir) / "ctay_rb_new5_lqr_app.xml"
        ET.ElementTree(mj).write(xml_path, encoding="utf-8")
        model = mujoco.MjModel.from_xml_path(str(xml_path))

    return model, {
        "gear_ratios": np.array([float(j["gear_ratio"]) for j in jdyn], dtype=float),
        "tau_limit_nm": np.array([float(j["tau_limit_nm"]) for j in jdyn], dtype=float),
        "total_mass_kg": float(params["metadata"]["total_robot_mass_kg"]),
        "stl_count": mc,
    }


def solve_ik_point(model: mujoco.MjModel, data_ik: mujoco.MjData, tip_site_id: int, target_xyz: np.ndarray, q_init: np.ndarray) -> np.ndarray:
    q = q_init.copy()
    lo = np.array([x[0] for x in JOINT_LIMITS_RAD], dtype=float)
    hi = np.array([x[1] for x in JOINT_LIMITS_RAD], dtype=float)
    jacp = np.zeros((3, model.nv), dtype=float)
    jacr = np.zeros((3, model.nv), dtype=float)
    lam2 = 0.015 ** 2
    for _ in range(30):
        data_ik.qpos[:6] = q
        mujoco.mj_forward(model, data_ik)
        err = target_xyz - data_ik.site_xpos[tip_site_id]
        if float(np.linalg.norm(err)) < 1e-4:
            break
        mujoco.mj_jacSite(model, data_ik, jacp, jacr, tip_site_id)
        J = jacp[:, :6]
        q = np.clip(q + 0.65 * (J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(3), err)), lo, hi)
    return q


def quintic_blend(q0: np.ndarray, q1: np.ndarray, n_steps: int) -> np.ndarray:
    s = np.linspace(0.0, 1.0, n_steps)[:, None]
    p = 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5
    return q0[None, :] + (q1 - q0)[None, :] * p


def build_trajectory(model: mujoco.MjModel, tip_site_id: int, stroke_mm: np.ndarray, write_sec: float = 6.0) -> dict:
    data_ik = mujoco.MjData(model)
    data_ik.qpos[:6] = 0.0
    mujoco.mj_forward(model, data_ik)
    tip0 = data_ik.site_xpos[tip_site_id].copy()

    z_paper = max(0.015, float(tip0[2]) - 0.035)
    pts_m = stroke_mm * 0.001
    xy_center = 0.5 * (pts_m[:, :2].min(axis=0) + pts_m[:, :2].max(axis=0))
    z_min_mm = float(np.min(stroke_mm[:, 2]))
    pts_world = np.column_stack([
        tip0[0] - 0.02 + (pts_m[:, 0] - xy_center[0]),
        pts_m[:, 1] - xy_center[1],
        z_paper + (stroke_mm[:, 2] - z_min_mm) * 0.001,
    ])

    q_waypoints = np.zeros((len(pts_world), 6), dtype=float)
    q_curr = np.zeros(6, dtype=float)
    for idx, pt in enumerate(pts_world):
        q_curr = solve_ik_point(model, data_ik, tip_site_id, pt, q_curr)
        q_waypoints[idx] = q_curr

    n_hold0 = 1200
    n_down = 1000
    n_write = max(2000, int(round(write_sec / TS)))
    n_hold1 = 2200
    n_home = 1600
    n_total = n_hold0 + n_down + n_write + n_hold1 + n_home
    q_home = np.zeros(6, dtype=float)

    # Noi suy theo do dai cung de toc do viet deu tren cac net chu khac nhau
    seg_len = np.linalg.norm(np.diff(pts_world, axis=0), axis=1)
    arc = np.concatenate([[0.0], np.cumsum(np.maximum(seg_len, 1e-4))])
    arc /= arc[-1]
    s_u = np.linspace(0.0, 1.0, n_write)
    s_smooth = 10.0 * s_u**3 - 15.0 * s_u**4 + 6.0 * s_u**5
    q_write = np.column_stack([np.interp(s_smooth, arc, q_waypoints[:, j]) for j in range(6)])
    z_write_mm = np.interp(s_smooth, arc, stroke_mm[:, 2] - z_min_mm)

    q_ref = np.vstack([
        np.repeat(q_home[None, :], n_hold0, axis=0),
        quintic_blend(q_home, q_waypoints[0], n_down),
        q_write,
        np.repeat(q_waypoints[-1][None, :], n_hold1, axis=0),
        quintic_blend(q_waypoints[-1], q_home, n_home),
    ])
    dq_ref = np.gradient(q_ref, TS, axis=0)
    ddq_ref = np.gradient(dq_ref, TS, axis=0)

    i_write0 = n_hold0 + n_down
    i_h1 = i_write0 + n_write
    dq_ref[:n_hold0] = ddq_ref[:n_hold0] = 0.0
    dq_ref[i_h1:i_h1 + n_hold1] = ddq_ref[i_h1:i_h1 + n_hold1] = 0.0

    mode_hold = np.zeros(n_total, dtype=bool)
    mode_hold[:n_hold0] = True
    mode_hold[i_h1:i_h1 + n_hold1] = True

    pen_down = np.zeros(n_total, dtype=bool)
    pen_down[i_write0:i_h1] = z_write_mm <= 1.0

    disturb_start = i_h1 + 600
    disturb_end = i_h1 + 1100

    return {
        "q_ref": q_ref, "dq_ref": dq_ref, "ddq_ref": ddq_ref,
        "mode_hold": mode_hold, "pen_down": pen_down,
        "disturb_span": (disturb_start, disturb_end),
        "hold1_span": (i_h1, i_h1 + n_hold1),
        "n_total": n_total,
    }


def get_full_M(model: mujoco.MjModel, data: mujoco.MjData, M_full: np.ndarray) -> None:
    try:
        mujoco.mj_fullM(model, data, M_full)
    except TypeError:
        mujoco.mj_fullM(model, M_full, data.qM)


def export_stm32_header(gains: np.ndarray, dyn_meta: dict, out_h: Path) -> None:
    lines = [
        "#ifndef STM32_LQR_CTAY_RB_NEW5_H",
        "#define STM32_LQR_CTAY_RB_NEW5_H",
        "/* He so Discrete LQI 1000 Hz (TIM6 STM32H723) - 6 Encoder, KHONG IMU, KHONG PHANH */",
        "#define LQR_TS_S          (0.001f)",
        "#define LQR_Z_INT_LIMIT   (0.40f)",
        "static const float LQR_KP[6] = {" + ", ".join(f"{gains[i, 0]:.3f}f" for i in range(6)) + "};",
        "static const float LQR_KD[6] = {" + ", ".join(f"{gains[i, 1]:.3f}f" for i in range(6)) + "};",
        "static const float LQR_KI[6] = {" + ", ".join(f"{gains[i, 2]:.3f}f" for i in range(6)) + "};",
        "static const float LQR_TAU_LIMIT_NM[6] = {" + ", ".join(f"{dyn_meta['tau_limit_nm'][i]:.2f}f" for i in range(6)) + "};",
        "static const float LQR_OBS_ALPHA[6] = {" + ", ".join(f"{OBS_ALPHA[i]:.3f}f" for i in range(6)) + "};",
        "static const float LQR_OBS_BETA[6] = {" + ", ".join(f"{OBS_BETA[i]:.4f}f" for i in range(6)) + "};",
        "#endif",
        "",
    ]
    out_h.write_text("\n".join(lines), encoding="utf-8")


def run_headless(model: mujoco.MjModel, dyn_meta: dict, traj: dict, gains: np.ndarray, tip_site_id: int, use_lqr: bool, disturb_on: bool) -> dict:
    data = mujoco.MjData(model)
    data_ref = mujoco.MjData(model)
    q_adr = np.array([model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"joint_{i+1}")] for i in range(6)])
    d_adr = np.array([model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"joint_{i+1}")] for i in range(6)])
    steps_per_rad = (MOTOR_STEPS_PER_REV * dyn_meta["gear_ratios"]) / (2.0 * math.pi)
    tau_lim = dyn_meta["tau_limit_nm"]
    n_total = traj["n_total"]
    d0, d1 = traj["disturb_span"]

    z_int = np.zeros(6)
    q_hat = np.zeros(6)
    dq_hat = np.zeros(6)
    M_full = np.ascontiguousarray(np.zeros((model.nv, model.nv), dtype=np.float64))

    t_hist = np.arange(n_total) * TS
    q_ref_deg = np.zeros((n_total, 6))
    q_act_deg = np.zeros((n_total, 6))
    tau_hist = np.zeros((n_total, 6))
    fstep_max = np.zeros(6)
    tip_ref_mm = np.zeros((n_total, 3))
    tip_act_mm = np.zeros((n_total, 3))

    for k in range(n_total):
        q_d, dq_d, ddq_d = traj["q_ref"][k], traj["dq_ref"][k], traj["ddq_ref"][k]
        data.qfrc_applied[:] = 0.0
        if disturb_on and (d0 <= k <= d1):
            data.qfrc_applied[d_adr] = np.array([3.5, 11.0, 9.0, 2.0, 1.4, 0.12])

        mujoco.mj_forward(model, data)
        get_full_M(model, data, M_full)
        M6 = M_full[np.ix_(d_adr, d_adr)]
        bias6 = data.qfrc_bias[d_adr]

        q_enc = np.round(data.qpos[q_adr] * steps_per_rad) / steps_per_rad
        q_pred = q_hat + dq_hat * TS
        innov = q_enc - q_pred
        q_hat = q_pred + OBS_ALPHA * innov
        dq_hat = dq_hat + (OBS_BETA / TS) * innov

        if use_lqr:
            e_pos, e_vel = q_d - q_hat, dq_d - dq_hat
            z_cand = np.clip(z_int + e_pos * TS, -0.40, 0.40)
            v_lqi = ddq_d + gains[:, 0] * e_pos + gains[:, 1] * e_vel + gains[:, 2] * z_cand
            tau_raw = M6 @ v_lqi + bias6
            for i in range(6):
                if abs(tau_raw[i]) < tau_lim[i] or (tau_raw[i] * e_pos[i] < 0.0):
                    z_int[i] = z_cand[i]
        else:
            tau_raw = np.array([120.0, 260.0, 220.0, 70.0, 50.0, 1.5]) * (q_d - q_hat) + \
                      np.array([12.0, 25.0, 20.0, 6.0, 4.0, 0.05]) * (dq_d - dq_hat)

        tau_cmd = np.clip(tau_raw, -tau_lim, tau_lim)
        data.ctrl[:6] = tau_cmd
        mujoco.mj_step(model, data)

        q_ref_deg[k] = np.rad2deg(q_d)
        q_act_deg[k] = np.rad2deg(data.qpos[q_adr])
        tau_hist[k] = tau_cmd
        fstep_max = np.maximum(fstep_max, np.abs(data.qvel[d_adr]) * steps_per_rad)
        tip_act_mm[k] = data.site_xpos[tip_site_id] * 1000.0
        data_ref.qpos[:6] = q_d
        mujoco.mj_forward(model, data_ref)
        tip_ref_mm[k] = data_ref.site_xpos[tip_site_id] * 1000.0

    err_deg = q_ref_deg - q_act_deg
    tip_err_mm = np.linalg.norm(tip_ref_mm - tip_act_mm, axis=1)
    m_hold, m_pen = traj["mode_hold"], traj["pen_down"]
    m_move = ~m_hold
    return {
        "t": t_hist, "q_ref_deg": q_ref_deg, "q_act_deg": q_act_deg,
        "tip_ref_mm": tip_ref_mm, "tip_act_mm": tip_act_mm,
        "pen_down": m_pen, "hold1_span": traj["hold1_span"], "disturb_span": traj["disturb_span"],
        "rmse_move_deg": np.sqrt(np.mean(err_deg[m_move] ** 2, axis=0)),
        "rmse_hold_deg": np.sqrt(np.mean(err_deg[m_hold] ** 2, axis=0)),
        "tip_rmse_pen_mm": float(np.sqrt(np.mean(tip_err_mm[m_pen] ** 2))) if np.any(m_pen) else 0.0,
        "tip_max_pen_mm": float(np.max(tip_err_mm[m_pen])) if np.any(m_pen) else 0.0,
        "tip_rmse_hold_mm": float(np.sqrt(np.mean(tip_err_mm[m_hold] ** 2))),
        "tau_max": np.max(np.abs(tau_hist), axis=0),
        "tau_lim": tau_lim,
        "fstep_max": fstep_max,
    }


def save_comparison_plot(res_lqr: dict, res_pd: dict, letter_name: str, out_png: Path) -> None:
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(14.5, 9.2))
    gs = fig.add_gridspec(3, 3, width_ratios=[1.1, 1.1, 1.05])
    fig.suptitle(
        f"So sánh LQR/LQI 1 kHz vs PD thường — {letter_name} (ctay_rb_new 5, 18.16 kg, KHÔNG IMU, KHÔNG PHANH)\n"
        f"Sai số đầu bút chạm giấy: LQR = {res_lqr['tip_rmse_pen_mm']:.3f} mm (Max {res_lqr['tip_max_pen_mm']:.3f} mm) "
        f"vs PD = {res_pd['tip_rmse_pen_mm']:.3f} mm  |  "
        f"Đứng giữ điện: LQR = {res_lqr['tip_rmse_hold_mm']:.3f} mm vs PD = {res_pd['tip_rmse_hold_mm']:.3f} mm",
        fontsize=10.0,
    )
    h1_0, h1_1 = res_lqr["hold1_span"]
    d0, d1 = res_lqr["disturb_span"]

    for i in range(6):
        ax = fig.add_subplot(gs[i // 2, i % 2])
        t = res_lqr["t"]
        ax.plot(t, res_lqr["q_ref_deg"][:, i], "k--", lw=1.1, label="Đặt (°)")
        ax.plot(t, res_pd["q_act_deg"][:, i], color="#d9534f", lw=1.0, alpha=0.85, label="PD thường")
        ax.plot(t, res_lqr["q_act_deg"][:, i], color="#0275d8", lw=1.5, label="LQR/LQI")
        ax.axvspan(0.0, 1.2, color="#5cb85c", alpha=0.10)
        ax.axvspan(h1_0 * TS, h1_1 * TS, color="#5cb85c", alpha=0.10)
        ax.axvspan(d0 * TS, d1 * TS, color="#f0ad4e", alpha=0.30)
        pct = 100.0 * res_lqr["tau_max"][i] / res_lqr["tau_lim"][i]
        ax.set_ylabel("Góc (°)", fontsize=8.0)
        ax.set_title(
            f"{JOINT_LABELS[i]} | Chạy:{res_lqr['rmse_move_deg'][i]:.3f}° Đứng:{res_lqr['rmse_hold_deg'][i]:.3f}° | Tải:{pct:.0f}%",
            fontsize=8.2,
        )
        ax.grid(True, alpha=0.3)
        if i == 0:
            ax.legend(fontsize=7.5, loc="upper left")
        if i >= 4:
            ax.set_xlabel("Thời gian (s) [Xanh: Đứng có điện | Vàng: Nhiễu ngoài]")

    # Tách nét chạm giấy (Z <= 1 mm) bằng NaN khi nhấc bút để không vẽ vệt gạch chéo
    ax_xy = fig.add_subplot(gs[:, 2])
    pen = res_lqr["pen_down"]
    for arr, style, color, lw, lbl in [
        (res_lqr["tip_ref_mm"], "--", "black", 1.5, "Nét chữ đặt (Excel)"),
        (res_pd["tip_act_mm"], "-", "#d9534f", 1.3, "PD thường (lệch)"),
        (res_lqr["tip_act_mm"], "-", "#0275d8", 2.0, "LQR/LQI 1 kHz"),
    ]:
        xy = arr[:, :2].copy()
        xy[~pen] = np.nan
        ax_xy.plot(xy[:, 0], xy[:, 1], style, color=color, lw=lw, label=lbl)

    ax_xy.set_title("Nét chữ chạm giấy của đầu bút (XY, mm)", fontsize=9.5)
    ax_xy.set_xlabel("X (mm)")
    ax_xy.set_ylabel("Y (mm)")
    ax_xy.axis("equal")
    ax_xy.grid(True, alpha=0.35)
    ax_xy.legend(fontsize=8.0)

    plt.tight_layout()
    plt.savefig(out_png, dpi=180)
    plt.close(fig)
    try:
        os.startfile(str(out_png))
    except Exception:
        pass


class RobotLQRApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.base_dir = Path(__file__).resolve().parent
        self.root.title("Mô Phỏng LQR/LQI Robot 6-DOF Viết Thư Pháp (ctay_rb_new 5 — Đơn vị: Độ)")
        self.root.geometry("860x600")
        self.root.resizable(True, True)

        params = json.loads(resolve_params_file(self.base_dir).read_text(encoding="utf-8"))
        self.model, self.dyn_meta = build_real_mujoco_model(self.base_dir / "meshes_asm_new5", params)
        self.tip_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "brush_tip")
        self.q_adr = np.array([self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"joint_{i+1}")] for i in range(6)])
        self.d_adr = np.array([self.model.jnt_dofadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"joint_{i+1}")] for i in range(6)])
        self.steps_per_rad = (MOTOR_STEPS_PER_REV * self.dyn_meta["gear_ratios"]) / (2.0 * math.pi)
        self.gains = np.array([design_dlqi_axis(Q_DIAG[i], R_VALS[i]) for i in range(6)], dtype=float)

        self.traj_cache: dict[tuple[str, float], dict] = {}
        self.excel_map: dict[str, Path | None] = {}
        self.viewer = None
        self.data = mujoco.MjData(self.model)
        self.data_ref = mujoco.MjData(self.model)
        self.M_full = np.ascontiguousarray(np.zeros((self.model.nv, self.model.nv), dtype=np.float64))

        self.running = False
        self.manual_hold = False
        self.q_hold = np.zeros(6)
        self.pulse_disturb = 0
        self.k_step = 0
        self.cur_traj: dict | None = None
        self.z_int = np.zeros(6)
        self.q_hat = np.zeros(6)
        self.dq_hat = np.zeros(6)

        self._build_ui()
        self._scan_letters()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self) -> None:
        pad = {"padx": 8, "pady": 5}

        # 1. Khu chon chu & che do
        frm_top = ttk.LabelFrame(self.root, text="1. Chọn nét chữ & Chế độ mô phỏng (100% đơn vị ĐỘ / mm / Nm)")
        frm_top.pack(fill="x", **pad)

        r0 = ttk.Frame(frm_top)
        r0.pack(fill="x", padx=6, pady=4)
        ttk.Label(r0, text="File chữ (.xlsx):").pack(side="left")
        self.var_letter = tk.StringVar()
        self.cmb_letter = ttk.Combobox(r0, textvariable=self.var_letter, state="readonly", width=44)
        self.cmb_letter.pack(side="left", padx=6)
        ttk.Button(r0, text="Chọn file Excel khác...", command=self._browse_excel).pack(side="left", padx=4)
        ttk.Button(r0, text="Quét lại thư mục", command=self._scan_letters).pack(side="left", padx=4)

        r1 = ttk.Frame(frm_top)
        r1.pack(fill="x", padx=6, pady=4)
        ttk.Label(r1, text="Bộ điều khiển:").pack(side="left")
        self.var_mode = tk.StringVar(value="LQR/LQI 1 kHz (6 Encoder, không IMU)")
        ttk.Combobox(
            r1, textvariable=self.var_mode, state="readonly", width=34,
            values=["LQR/LQI 1 kHz (6 Encoder, không IMU)", "PD thường (Không LQR - đối chứng)"],
        ).pack(side="left", padx=6)

        ttk.Label(r1, text="Thời gian viết (s):").pack(side="left", padx=(10, 4))
        self.var_sec = tk.DoubleVar(value=6.0)
        ttk.Spinbox(r1, from_=2.0, to=20.0, increment=1.0, textvariable=self.var_sec, width=6).pack(side="left")

        self.var_disturb = tk.BooleanVar(value=True)
        ttk.Checkbutton(r1, text="Đẩy lực nhiễu khi đứng giữ điện", variable=self.var_disturb).pack(side="left", padx=12)

        # 2. Cac nut dieu khien chinh
        frm_btn = ttk.Frame(self.root)
        frm_btn.pack(fill="x", **pad)
        ttk.Button(frm_btn, text="▶ Mở MuJoCo 3D & Chạy", command=self._start_3d).pack(side="left", padx=4)
        self.btn_hold = ttk.Button(frm_btn, text="⏸ Đứng giữ điện (HOLD)", command=self._toggle_hold)
        self.btn_hold.pack(side="left", padx=4)
        ttk.Button(frm_btn, text="⚡ Đẩy nhiễu thử (0.5s)", command=self._trigger_disturb).pack(side="left", padx=4)
        ttk.Button(frm_btn, text="📊 So sánh LQR vs PD & Vẽ đồ thị", command=self._run_compare).pack(side="left", padx=4)
        ttk.Button(frm_btn, text="💾 Xuất .h cho STM32", command=self._export_h).pack(side="left", padx=4)
        ttk.Button(frm_btn, text="⏹ Dừng", command=self._stop_3d).pack(side="right", padx=4)

        # 3. Trang thai realtime
        self.lbl_status = tk.Label(
            self.root, text="Sẵn sàng — Chọn chữ rồi bấm [Mở MuJoCo 3D & Chạy] hoặc [So sánh LQR vs PD]",
            font=("Segoe UI", 10, "bold"), bg="#e9f2fb", fg="#0b4f8a", anchor="w", padx=10, pady=6,
        )
        self.lbl_status.pack(fill="x", padx=8, pady=4)

        # 4. Bang 6 khop (100% DO, Nm, % tai, Hz)
        frm_tbl = ttk.LabelFrame(self.root, text="2. Giám sát 6 khớp trực tiếp (Đơn vị: ĐỘ ° | Mô-men: Nm | Xung STM32: Hz)")
        frm_tbl.pack(fill="both", expand=True, **pad)

        cols = ("khop", "q_ref", "q_act", "err", "tau", "pct", "fstep")
        self.tree = ttk.Treeview(frm_tbl, columns=cols, show="headings", height=7)
        headers = [
            ("khop", "Khớp", 130),
            ("q_ref", "Góc đặt (°)", 105),
            ("q_act", "Góc thật (°)", 105),
            ("err", "Sai số (°)", 100),
            ("tau", "Mô-men (Nm)", 110),
            ("pct", "% Tải Max", 95),
            ("fstep", "Xung (STEP/s)", 120),
        ]
        for cid, txt, w in headers:
            self.tree.heading(cid, text=txt)
            self.tree.column(cid, width=w, anchor="center")
        self.tree.pack(fill="both", expand=True, padx=6, pady=6)
        self.row_ids = [self.tree.insert("", "end", values=(JOINT_LABELS[i], "0.00°", "0.00°", "0.000°", "0.00", "0.0%", "0")) for i in range(6)]

        # 5. Thong so dau ngoi but long
        self.lbl_tip = tk.Label(
            self.root, text="Đầu bút lông: X = 0.0 mm | Y = 0.0 mm | Z = 0.0 mm  —  Sai số đầu bút: 0.000 mm  (Trọng lượng robot: 18.16 kg | Phanh từ: TẮT)",
            font=("Segoe UI", 9.5), anchor="w", padx=10, pady=6, bg="#f6f6f6",
        )
        self.lbl_tip.pack(fill="x", padx=8, pady=(0, 8))

    def _scan_letters(self) -> None:
        self.excel_map.clear()
        if DEFAULT_EXCEL_DIR.exists():
            for p in sorted(DEFAULT_EXCEL_DIR.glob("*.xlsx")):
                self.excel_map[f"[Excel] {p.name}"] = p
        for k in BUILTIN_STROKES:
            self.excel_map[k] = None
        names = list(self.excel_map.keys())
        self.cmb_letter["values"] = names
        if names and self.var_letter.get() not in self.excel_map:
            self.var_letter.set(names[0])

    def _browse_excel(self) -> None:
        init_dir = str(DEFAULT_EXCEL_DIR) if DEFAULT_EXCEL_DIR.exists() else str(self.base_dir)
        path = filedialog.askopenfilename(title="Chọn file quỹ đạo chữ Excel (.xlsx)", initialdir=init_dir, filetypes=[("Excel files", "*.xlsx")])
        if not path:
            return
        p = Path(path)
        key = f"[Excel] {p.name}"
        self.excel_map[key] = p
        self.cmb_letter["values"] = list(self.excel_map.keys())
        self.var_letter.set(key)

    def _get_current_trajectory(self) -> tuple[dict, str]:
        key = self.var_letter.get()
        sec = float(self.var_sec.get())
        cache_key = (key, sec)
        if cache_key not in self.traj_cache:
            path = self.excel_map.get(key)
            stroke_mm = read_excel_xyz_mm(path) if path is not None else BUILTIN_STROKES[key]
            self.lbl_status.config(text=f"Đang giải động học ngược cho {key}...", bg="#fff3cd", fg="#856404")
            self.root.update_idletasks()
            self.traj_cache[cache_key] = build_trajectory(self.model, self.tip_site_id, stroke_mm, write_sec=sec)
        return self.traj_cache[cache_key], key

    def _reset_sim_state(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self.z_int[:] = 0.0
        self.q_hat[:] = 0.0
        self.dq_hat[:] = 0.0
        self.k_step = 0
        self.manual_hold = False
        self.pulse_disturb = 0

    def _start_3d(self) -> None:
        try:
            self.cur_traj, key = self._get_current_trajectory()
        except Exception as exc:
            messagebox.showerror("Lỗi đọc file chữ", str(exc))
            return

        self._reset_sim_state()
        if self.viewer is None or not self.viewer.is_running():
            viewer_mod = importlib.import_module("mujoco.viewer")
            self.viewer = viewer_mod.launch_passive(self.model, self.data)

        self.running = True
        self.lbl_status.config(text=f"Đang chạy 3D: {key} | {self.var_mode.get()}", bg="#d4edda", fg="#155724")
        self._tick_3d()

    def _toggle_hold(self) -> None:
        if not self.running:
            return
        self.manual_hold = not self.manual_hold
        if self.manual_hold:
            self.q_hold = self.data.qpos[self.q_adr].copy()
            self.btn_hold.config(text="▶ Tiếp tục viết chữ")
        else:
            self.btn_hold.config(text="⏸ Đứng giữ điện (HOLD)")

    def _trigger_disturb(self) -> None:
        if self.running:
            self.pulse_disturb = 500

    def _stop_3d(self) -> None:
        self.running = False
        self.manual_hold = False
        self.btn_hold.config(text="⏸ Đứng giữ điện (HOLD)")
        if self.viewer is not None:
            try:
                self.viewer.close()
            except Exception:
                pass
            self.viewer = None
        self.lbl_status.config(text="Đã dừng mô phỏng 3D.", bg="#e9f2fb", fg="#0b4f8a")

    def _tick_3d(self) -> None:
        if not self.running or self.cur_traj is None or self.viewer is None or not self.viewer.is_running():
            self.running = False
            return

        use_lqr = self.var_mode.get().startswith("LQR")
        disturb_on = self.var_disturb.get()
        tau_lim = self.dyn_meta["tau_limit_nm"]
        n_total = self.cur_traj["n_total"]
        d0, d1 = self.cur_traj["disturb_span"]

        tau_cmd = np.zeros(6)
        q_d = np.zeros(6)
        in_disturb = False

        for _ in range(16):
            idx = self.k_step % n_total
            if self.manual_hold:
                q_d, dq_d, ddq_d = self.q_hold, np.zeros(6), np.zeros(6)
            else:
                q_d = self.cur_traj["q_ref"][idx]
                dq_d = self.cur_traj["dq_ref"][idx]
                ddq_d = self.cur_traj["ddq_ref"][idx]

            self.data.qfrc_applied[:] = 0.0
            in_disturb = (disturb_on and (d0 <= idx <= d1)) or (self.pulse_disturb > 0)
            if in_disturb:
                self.data.qfrc_applied[self.d_adr] = np.array([3.5, 11.0, 9.0, 2.0, 1.4, 0.12])
                if self.pulse_disturb > 0:
                    self.pulse_disturb -= 1

            mujoco.mj_forward(self.model, self.data)
            get_full_M(self.model, self.data, self.M_full)
            M6 = self.M_full[np.ix_(self.d_adr, self.d_adr)]
            bias6 = self.data.qfrc_bias[self.d_adr]

            q_enc = np.round(self.data.qpos[self.q_adr] * self.steps_per_rad) / self.steps_per_rad
            q_pred = self.q_hat + self.dq_hat * TS
            innov = q_enc - q_pred
            self.q_hat = q_pred + OBS_ALPHA * innov
            self.dq_hat = self.dq_hat + (OBS_BETA / TS) * innov

            if use_lqr:
                e_pos, e_vel = q_d - self.q_hat, dq_d - self.dq_hat
                z_cand = np.clip(self.z_int + e_pos * TS, -0.40, 0.40)
                v_lqi = ddq_d + self.gains[:, 0] * e_pos + self.gains[:, 1] * e_vel + self.gains[:, 2] * z_cand
                tau_raw = M6 @ v_lqi + bias6
                for i in range(6):
                    if abs(tau_raw[i]) < tau_lim[i] or (tau_raw[i] * e_pos[i] < 0.0):
                        self.z_int[i] = z_cand[i]
            else:
                tau_raw = np.array([120.0, 260.0, 220.0, 70.0, 50.0, 1.5]) * (q_d - self.q_hat) + \
                          np.array([12.0, 25.0, 20.0, 6.0, 4.0, 0.05]) * (dq_d - self.dq_hat)

            tau_cmd = np.clip(tau_raw, -tau_lim, tau_lim)
            self.data.ctrl[:6] = tau_cmd
            mujoco.mj_step(self.model, self.data)
            self.k_step += 1

        self.viewer.sync()

        # Cap nhat bang 6 khop (100% DO) & dau but (mm)
        idx_now = (self.k_step - 1) % n_total
        is_hold = self.manual_hold or bool(self.cur_traj["mode_hold"][idx_now])
        if in_disturb:
            self.lbl_status.config(text="⚡ ĐANG CHỊU LỰC NHIỄU NGOÀI (Động cơ giữ điện — KHÔNG PHANH)", bg="#fff3cd", fg="#856404")
        elif is_hold:
            self.lbl_status.config(text="🟢 ĐỘNG CƠ ĐỨNG YÊN CÓ ĐIỆN (HOLD — 100% giữ bằng điện, 0 phanh)", bg="#d4edda", fg="#155724")
        else:
            self.lbl_status.config(text=f"🔵 ĐỘNG CƠ ĐANG CHẠY VIẾT CHỮ ({self.var_letter.get()})", bg="#d1ecf1", fg="#0c5460")

        q_ref_d = np.rad2deg(q_d)
        q_act_d = np.rad2deg(self.data.qpos[self.q_adr])
        f_step = np.abs(self.data.qvel[self.d_adr]) * self.steps_per_rad
        for i in range(6):
            pct = 100.0 * abs(tau_cmd[i]) / tau_lim[i]
            self.tree.item(
                self.row_ids[i],
                values=(
                    JOINT_LABELS[i],
                    f"{q_ref_d[i]:+.2f}°",
                    f"{q_act_d[i]:+.2f}°",
                    f"{(q_ref_d[i] - q_act_d[i]):+.3f}°",
                    f"{tau_cmd[i]:+.2f}",
                    f"{pct:.1f}%",
                    f"{f_step[i]:.0f}",
                ),
            )

        tip_act = self.data.site_xpos[self.tip_site_id] * 1000.0
        self.data_ref.qpos[:6] = q_d
        mujoco.mj_forward(self.model, self.data_ref)
        tip_err = float(np.linalg.norm(tip_act - self.data_ref.site_xpos[self.tip_site_id] * 1000.0))
        self.lbl_tip.config(
            text=f"Đầu bút lông: X = {tip_act[0]:.1f} mm | Y = {tip_act[1]:.1f} mm | Z = {tip_act[2]:.1f} mm  —  "
                 f"Sai số đầu bút: {tip_err:.3f} mm  |  Trần STM32: 50,000 STEP/s"
        )
        self.root.after(16, self._tick_3d)

    def _run_compare(self) -> None:
        try:
            traj, key = self._get_current_trajectory()
        except Exception as exc:
            messagebox.showerror("Lỗi đọc file chữ", str(exc))
            return

        self.lbl_status.config(text=f"Đang chạy so sánh LQR vs PD cho {key}...", bg="#fff3cd", fg="#856404")
        self.root.update_idletasks()
        disturb_on = self.var_disturb.get()
        res_pd = run_headless(self.model, self.dyn_meta, traj, self.gains, self.tip_site_id, use_lqr=False, disturb_on=disturb_on)
        res_lqr = run_headless(self.model, self.dyn_meta, traj, self.gains, self.tip_site_id, use_lqr=True, disturb_on=disturb_on)

        safe_name = "".join(ch if ch.isalnum() else "_" for ch in key).strip("_")[:36]
        out_png = self.base_dir / f"ket_qua_so_sanh_{safe_name}.png"
        save_comparison_plot(res_lqr, res_pd, key, out_png)

        fmax = float(np.max(res_lqr["fstep_max"]))
        self.lbl_status.config(
            text=f"✅ Đã so sánh xong {key}: Đầu bút LQR = {res_lqr['tip_rmse_pen_mm']:.3f} mm vs PD = {res_pd['tip_rmse_pen_mm']:.3f} mm | Xung Max = {fmax:.0f} Hz",
            bg="#d4edda", fg="#155724",
        )

    def _export_h(self) -> None:
        out_h = self.base_dir / "stm32_lqr_ctay_rb_new5.h"
        export_stm32_header(self.gains, self.dyn_meta, out_h)
        messagebox.showinfo("Xuất thành công", f"Đã xuất file hệ số LQR/LQI cho STM32H723:\n{out_h}")

    def _on_close(self) -> None:
        self._stop_3d()
        self.root.destroy()


def main() -> int:
    root = tk.Tk()
    RobotLQRApp(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
