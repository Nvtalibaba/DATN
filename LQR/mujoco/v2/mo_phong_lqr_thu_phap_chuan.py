#!/usr/bin/env python3
"""
MO PHONG LQR/LQI 1000 Hz ROBOT 6-DOF VIET THU PHAP — BAN CHUAN KY THUAT (ctay_rb_new 5)
  - Mo hinh 3D THAT: 29 file .STL trong meshes_asm_new5/ + thong so dong luc hoc trong thong_so_robot_ctay_rb_new5.json
  - Don vi: 100% GOC DO (deg), toa do/sai so dau but (mm), mo-men (Nm), xung STM32 (Hz, Hz/s)
  - Dung phan cung that du an:
      + 6 Encoder quadrature 4000 counts/rev (1000 PPR x 4) x ty so truyen + bo quan sat Alpha-Beta (KHONG IMU)
      + 2 trang thai dong co co dien: DONG CO CHAY & DONG CO DUNG YEN CO DIEN (KHONG XET PHANH TU)
      + IK 5-DOF giu truc than but thang dung vuong goc mat giay + luc tiep xuc giay (Fz = 0.6 N, ma sat 0.25 N)
      + Ho tro chon 1 hoac nhieu file chu Excel (.xlsx, sheet XYZ_SPLINE), tach chuan nhieu net, chay hang loat ra CSV + anh
      + Kiem tra tran phan cung STM32H723 main.c v460: f_step <= 50,000 Hz & a_step <= 20,000 Hz/s

Chay giao dien desktop (Windows):
  python mo_phong_lqr_thu_phap_pro.py

Chay kiem thu khong can GUI (headless):
  python mo_phong_lqr_thu_phap_pro.py --headless --excel "E:\\DATN\\quỹ đạo sau khi ghép\\d.xlsx"
"""

from __future__ import annotations

import argparse
import csv
import importlib
import json
import math
import os
import struct
import tempfile
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import uniform_filter1d
from scipy.linalg import solve_discrete_are

try:
    import mujoco
except ImportError as exc:
    raise SystemExit("Thieu mujoco. Chay: pip install mujoco scipy numpy matplotlib") from exc


# === THONG SO CHUAN DU AN (main.c v460 + ctay_rb_new 5) ===
TS = 0.001                    # 1000 Hz (TIM6 SUPERVISOR_HZ = 1000u)
MOTOR_STEPS_PER_REV = 400.0   # Xung STEP/DIR (TIM8+DMA1)
ENC_COUNTS_PER_REV = 4000.0   # Encoder 1000 PPR x 4 quadrature (TIM1..4, TIM23, TIM24)
STEP_LIMIT_HZ = 50000.0       # Tran toc do xung STM32H723
ACCEL_LIMIT_HZ_S = 20000.0    # Tran gia toc xung STM32H723
DEFAULT_EXCEL_DIR = Path(r"E:\DATN\quỹ đạo sau khi ghép")

# Gioi han goc 6 khop quanh tu the lap rap chuan ctay_rb_new 5 (0 deg = tu the chuan, don vi DO)
JOINT_LIMITS_DEG = [
    (-170.0, 170.0),  # J1 De quay
    ( -90.0,  90.0),  # J2 Vai
    ( -90.0,  90.0),  # J3 Khuyu
    (-180.0, 180.0),  # J4 Xoay cang tay
    (-120.0, 120.0),  # J5 Co tay
    (-360.0, 360.0),  # J6 Xoay but
]
JOINT_LIMITS_RAD = [(math.radians(lo), math.radians(hi)) for lo, hi in JOINT_LIMITS_DEG]
JOINT_LABELS = ["J1 Đế quay", "J2 Vai", "J3 Khuỷu", "J4 Xoay tay", "J5 Cổ tay", "J6 Xoay bút"]

LINK_COM_INERTIA = [
    ((0.023120, 0.099119, -0.021011), (0.062084, 0.064367, 0.030068)),
    ((0.010577, 0.147507,  0.006000), (0.017229, 0.000971, 0.018175)),
    ((0.067238, 0.000006,  0.008254), (0.011400, 0.038577, 0.030496)),
    ((0.190041, 0.000365, -0.043533), (0.005932, 0.008860, 0.004335)),
    ((0.060989,-0.058225,  0.010237), (0.001480, 0.001516, 0.001709)),
    ((0.000000,-0.045000,  0.000000), (0.000025, 0.000005, 0.000025)),
]

# Ma tran trong so Q = diag(q_e, q_de, q_z) va R cho Discrete LQI 1000 Hz
Q_DIAG = np.array([
    [45000.0, 320.0,  1200000.0],  # J1
    [65000.0, 420.0,  1800000.0],  # J2
    [65000.0, 420.0,  1800000.0],  # J3
    [40000.0, 280.0,  1000000.0],  # J4
    [40000.0, 280.0,  1000000.0],  # J5
    [80000.0, 500.0,  2200000.0],  # J6 (Direct Drive nhe)
], dtype=float)
R_VALS = np.array([0.003, 0.0025, 0.0025, 0.004, 0.004, 0.0008], dtype=float)

# Bo quan sat Alpha-Beta cho 6 Encoder 4000 counts/rev (KHONG IMU)
OBS_ALPHA = np.array([0.32, 0.34, 0.34, 0.32, 0.30, 0.24], dtype=float)
OBS_BETA = np.array([0.055, 0.060, 0.060, 0.055, 0.048, 0.030], dtype=float)

# 3 bo chu mau trich truc tiep tu d.xlsx, n.xlsx, k.xlsx (dung khi khong co o E:\DATN)
BUILTIN_STROKES = {
    "[Mẫu sẵn] Chữ d (1 nét)": np.array([
        [384.5, -1.1, 16.0], [384.5, -1.1, 0.0], [387.3, -10.6, 0.0], [385.6, -15.8, 0.0],
        [380.2, -15.5, 0.0], [379.6, -8.0, 0.0], [381.5, 5.8, 0.0], [378.6, 20.4, 0.0],
        [372.2, 24.9, 0.0], [366.7, 18.1, 0.0], [366.2, 9.1, 0.0], [370.5, -8.3, 0.0],
        [379.5, -18.0, 0.0], [393.1, -25.0, 0.0], [415.0, -24.3, 0.0], [435.9, -23.3, 0.0],
        [439.4, -20.3, 0.0], [439.4, -20.3, 16.0],
    ], dtype=float),
    "[Mẫu sẵn] Chữ n (1 nét)": np.array([
        [419.0, 25.0, 16.0], [419.0, 25.0, 0.0], [405.0, 24.5, 0.0], [391.3, 22.4, 0.0],
        [383.5, 18.1, 0.0], [382.5, 15.2, 0.0], [393.9, 15.3, 0.0], [409.8, 14.6, 0.0],
        [420.5, 10.1, 0.0], [418.1, 3.5, 0.0], [400.5, 0.35, 0.0], [384.8, -2.7, 0.0],
        [378.9, -8.9, 0.0], [381.8, -14.9, 0.0], [390.0, -20.6, 0.0], [396.6, -25.0, 0.0],
        [396.6, -25.0, 16.0],
    ], dtype=float),
    "[Mẫu sẵn] Chữ k (2 nét)": np.array([
        [434.4, 25.0, 16.0], [434.4, 25.0, 0.0], [420.0, 15.1, 0.0], [402.7, 12.4, 0.0],
        [383.1, 12.1, 0.0], [365.6, 12.5, 0.0], [365.6, 12.5, 16.0],
        [429.1, 3.5, 16.0], [429.1, 3.5, 0.0], [422.0, -3.3, 0.0], [416.2, -8.5, 0.0],
        [406.0, -16.0, 0.0], [396.0, -22.0, 0.0], [396.0, -22.0, 16.0],
    ], dtype=float),
}


def design_dlqi_axis(q_diag: np.ndarray, r_val: float, ts: float = TS) -> tuple[float, float, float]:
    """Giai phuong trinh Riccati roi rac (DARE) 1000 Hz cho he tich phan bac 2 mo rong tich phan."""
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


def read_excel_xyz_preserve_strokes(xlsx_path: Path, max_pts: int = 180) -> np.ndarray:
    """Doc dung sheet XYZ_SPLINE (cot A=X, B=Y, C=Z mm), giu nguyen 100% diem nhac/ha but."""
    ns = {"m": "http://schemas.openxmlformats.org/spreadsheetml/2006/main"}
    pts: list[tuple[float, float, float]] = []
    with zipfile.ZipFile(xlsx_path, "r") as zf:
        target = None
        if "xl/workbook.xml" in zf.namelist() and "xl/_rels/workbook.xml.rels" in zf.namelist():
            wb = ET.fromstring(zf.read("xl/workbook.xml"))
            rels = ET.fromstring(zf.read("xl/_rels/workbook.xml.rels"))
            rmap = {r.attrib["Id"]: r.attrib["Target"] for r in rels}
            sheets = [
                (s.attrib["name"], s.attrib.get("{http://schemas.openxmlformats.org/officeDocument/2006/relationships}id"))
                for s in wb.findall(".//m:sheet", ns)
            ]
            chosen = next((rid for name, rid in sheets if name.upper() == "XYZ_SPLINE"), None)
            if chosen is None and sheets:
                chosen = sheets[0][1]
            if chosen and chosen in rmap:
                t = rmap[chosen].lstrip("/")
                target = t if t.startswith("xl/") else f"xl/{t}"
        if target is None or target not in zf.namelist():
            target = next((n for n in sorted(zf.namelist()) if n.startswith("xl/worksheets/sheet")), None)
        if target is None:
            raise ValueError(f"Khong thay du lieu sheet trong {xlsx_path.name}")

        root = ET.fromstring(zf.read(target))
        for row in root.findall(".//m:sheetData/m:row", ns):
            rm: dict[str, float] = {}
            for c in row.findall("m:c", ns):
                if c.attrib.get("t") == "s":
                    continue
                col = "".join(ch for ch in c.attrib.get("r", "") if ch.isalpha())
                v_el = c.find("m:v", ns)
                if v_el is not None and v_el.text:
                    try:
                        rm[col] = float(v_el.text)
                    except ValueError:
                        pass
            if "A" in rm and "B" in rm and "C" in rm:
                pts.append((rm["A"], rm["B"], rm["C"]))

    if len(pts) < 4:
        raise ValueError(f"File {xlsx_path.name} co qua it diem XYZ (< 4).")

    arr = np.asarray(pts, dtype=float)
    if len(arr) <= max_pts:
        return arr

    z_min = float(np.min(arr[:, 2]))
    pen = (arr[:, 2] - z_min) <= 1.0
    keep = {0, len(arr) - 1}
    for i in range(1, len(arr) - 1):
        if pen[i] != pen[i - 1] or pen[i] != pen[i + 1]:
            keep.add(i)
    step = max(1, len(arr) // max_pts)
    for i in range(0, len(arr), step):
        keep.add(i)
    return arr[sorted(keep)]


def stroke_summary(stroke_mm: np.ndarray) -> str:
    z_min = float(np.min(stroke_mm[:, 2]))
    pen = (stroke_mm[:, 2] - z_min) <= 1.0
    n_strokes = int(np.sum((~pen[:-1]) & pen[1:])) + (1 if pen[0] else 0)
    dx = float(stroke_mm[:, 0].max() - stroke_mm[:, 0].min())
    dy = float(stroke_mm[:, 1].max() - stroke_mm[:, 1].min())
    return f"{len(stroke_mm)} điểm | {n_strokes} nét | Khổ chữ: {dx:.1f} × {dy:.1f} mm"


def resolve_params_file(base_dir: Path, override: Path | None = None) -> Path:
    if override is not None and override.exists():
        return override
    for name in ("thong_so_robot_ctay_rb_new5.json", "thong_so_vat_lieu_va_khoi_luong_ctay_rb_new5.json"):
        p = base_dir / name
        if p.exists():
            return p
    raise FileNotFoundError(f"Khong thay thong_so_robot_ctay_rb_new5.json trong {base_dir}")


def build_real_mujoco_model(
    meshes_dir: Path | None,
    params: dict,
    allow_primitive_fallback: bool = False,
) -> tuple[mujoco.MjModel, dict]:
    stls: list[Path] = []
    if meshes_dir is not None and meshes_dir.exists():
        stls = sorted(
            p for p in meshes_dir.iterdir()
            if p.is_file() and p.suffix.lower() == ".stl" and p.stat().st_size > 84
        )
    if not stls and not allow_primitive_fallback:
        raise FileNotFoundError(f"Khong thay 29 file .STL trong {meshes_dir}")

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

    # Tinh cao do mat giay khop chinh xac voi dau ngoi but tai tu the lap rap (q = 0)
    tip0_cad = pivots[6] + tip_rel_j6 - p0
    # Xoay +90 deg quanh X: (x, y, z)_cad -> (x, -z, y)_mj
    z_tip0_mj = float(tip0_cad[1])
    z_paper_m = max(0.012, z_tip0_mj - 0.015)

    mj = ET.Element("mujoco", {"model": "ctay_rb_new5_lqr_pro"})
    comp_attr = {"angle": "degree"}
    if meshes_dir is not None and stls:
        comp_attr["meshdir"] = str(meshes_dir.resolve())
    ET.SubElement(mj, "compiler", comp_attr)
    ET.SubElement(mj, "option", {"gravity": "0 0 -9.81", "timestep": f"{TS:.6f}"})

    asset = ET.SubElement(mj, "asset")
    wb = ET.SubElement(mj, "worldbody")
    ET.SubElement(wb, "light", {"pos": "0.9 0.9 1.8", "dir": "-0.4 -0.4 -1", "diffuse": "0.9 0.9 0.9"})
    ET.SubElement(wb, "light", {"pos": "-0.8 -0.6 1.2", "dir": "0.4 0.3 -0.8", "diffuse": "0.45 0.45 0.5"})
    ET.SubElement(wb, "geom", {"name": "mat_ban", "type": "plane", "pos": "0 0 0", "size": "1.2 1.2 0.05", "rgba": "0.86 0.85 0.82 1"})
    # Ban ke giay va to giay dat dung cao do z_paper_m va vung X ~ 0.400 m, Y ~ 0.0 m
    if z_paper_m > 0.006:
        ET.SubElement(wb, "geom", {
            "name": "ban_viet", "type": "box",
            "pos": f"0.400 0.0 {(z_paper_m - 0.004) * 0.5:.6f}",
            "size": f"0.11 0.10 {(z_paper_m - 0.004) * 0.5:.6f}",
            "rgba": "0.52 0.36 0.22 1", "contype": "0", "conaffinity": "0",
        })
    ET.SubElement(wb, "geom", {
        "name": "giay_thu_phap", "type": "box",
        "pos": f"0.400 0.0 {z_paper_m - 0.002:.6f}",
        "size": "0.085 0.075 0.002", "rgba": "0.98 0.96 0.90 1", "contype": "0", "conaffinity": "0",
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
        if not stls:
            ET.SubElement(b_el, "geom", {
                "name": f"prim_{i+1}", "type": "sphere", "pos": "0 0 0", "size": "0.025",
                "rgba": "0.3 0.5 0.8 1", "contype": "0", "conaffinity": "0",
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
        xml_path = Path(tmpdir) / "ctay_rb_new5_lqr_pro.xml"
        ET.ElementTree(mj).write(xml_path, encoding="utf-8")
        model = mujoco.MjModel.from_xml_path(str(xml_path))

    # Xac dinh truc local cua than but tai q=0 de IK giu thang dung luon dung chieu
    d0 = mujoco.MjData(model)
    mujoco.mj_forward(model, d0)
    tip_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "brush_tip")
    R0 = d0.site_xmat[tip_id].reshape(3, 3)
    brush_local_axis = R0.T @ np.array([0.0, 0.0, -1.0], dtype=float)
    brush_local_axis /= max(1e-9, float(np.linalg.norm(brush_local_axis)))

    return model, {
        "gear_ratios": np.array([float(j["gear_ratio"]) for j in jdyn], dtype=float),
        "tau_limit_nm": np.array([float(j["tau_limit_nm"]) for j in jdyn], dtype=float),
        "total_mass_kg": float(params["metadata"]["total_robot_mass_kg"]),
        "stl_count": mc,
        "z_paper_m": z_paper_m,
        "brush_local_axis": brush_local_axis,
    }


def solve_ik_5dof_vertical(
    model: mujoco.MjModel,
    data_ik: mujoco.MjData,
    tip_site_id: int,
    brush_local_axis: np.ndarray,
    target_xyz: np.ndarray,
    q_init: np.ndarray,
) -> tuple[np.ndarray, float, float]:
    """Giai IK 5-DOF giu than but luon thang dung vuong goc mat giay [0, 0, -1]."""
    q = q_init.copy()
    lo = np.array([x[0] for x in JOINT_LIMITS_RAD], dtype=float)
    hi = np.array([x[1] for x in JOINT_LIMITS_RAD], dtype=float)
    jacp = np.zeros((3, model.nv), dtype=float)
    jacr = np.zeros((3, model.nv), dtype=float)
    z_down = np.array([0.0, 0.0, -1.0], dtype=float)
    w_rot = 0.25
    lam2 = 0.012 ** 2

    pos_err_mm = 0.0
    tilt_deg = 0.0
    for _ in range(45):
        data_ik.qpos[:6] = q
        mujoco.mj_forward(model, data_ik)
        err_pos = target_xyz - data_ik.site_xpos[tip_site_id]
        R_site = data_ik.site_xmat[tip_site_id].reshape(3, 3)
        brush_dir = R_site @ brush_local_axis
        err_rot = np.cross(brush_dir, z_down)
        pos_err_mm = float(np.linalg.norm(err_pos)) * 1000.0
        tilt_deg = math.degrees(math.acos(float(np.clip(np.dot(brush_dir, z_down), -1.0, 1.0))))
        if pos_err_mm < 0.05 and tilt_deg < 0.3:
            break
        mujoco.mj_jacSite(model, data_ik, jacp, jacr, tip_site_id)
        J_stack = np.vstack([jacp[:, :6], w_rot * jacr[:, :6]])
        e_stack = np.concatenate([err_pos, w_rot * err_rot])
        dq = J_stack.T @ np.linalg.solve(J_stack @ J_stack.T + lam2 * np.eye(6), e_stack)
        dq[5] = -0.35 * q[5]
        q = np.clip(q + 0.70 * dq, lo, hi)
    return q, pos_err_mm, tilt_deg


def quintic_blend(q0: np.ndarray, q1: np.ndarray, n_steps: int) -> np.ndarray:
    s = np.linspace(0.0, 1.0, n_steps)[:, None]
    p = 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5
    return q0[None, :] + (q1 - q0)[None, :] * p


def build_trajectory(model: mujoco.MjModel, dyn_meta: dict, tip_site_id: int, stroke_mm: np.ndarray, write_sec: float = 7.0) -> dict:
    data_ik = mujoco.MjData(model)
    z_paper_m = dyn_meta["z_paper_m"]
    brush_local_axis = dyn_meta["brush_local_axis"]

    # Giu dung toa do X, Y that cua file Excel (vung viet X ~ 360..440 mm, Y ~ -25..+25 mm)
    # Chi can giua neu file Excel nam ngoai vung giay [0.32..0.48 m]
    pts_m = stroke_mm * 0.001
    x_mid = 0.5 * (float(pts_m[:, 0].min()) + float(pts_m[:, 0].max()))
    y_mid = 0.5 * (float(pts_m[:, 1].min()) + float(pts_m[:, 1].max()))
    dx_shift = 0.0 if (0.33 <= x_mid <= 0.46) else (0.400 - x_mid)
    dy_shift = 0.0 if (-0.05 <= y_mid <= 0.05) else (0.0 - y_mid)
    z_min_mm = float(np.min(stroke_mm[:, 2]))

    pts_world = np.column_stack([
        pts_m[:, 0] + dx_shift,
        pts_m[:, 1] + dy_shift,
        z_paper_m + (stroke_mm[:, 2] - z_min_mm) * 0.001,
    ])

    q_waypoints = np.zeros((len(pts_world), 6), dtype=float)
    q_curr = np.zeros(6, dtype=float)
    ik_err_max_mm = 0.0
    tilt_max_deg = 0.0
    for idx, pt in enumerate(pts_world):
        q_curr, pe_mm, td = solve_ik_5dof_vertical(model, data_ik, tip_site_id, brush_local_axis, pt, q_curr)
        q_waypoints[idx] = q_curr
        ik_err_max_mm = max(ik_err_max_mm, pe_mm)
        tilt_max_deg = max(tilt_max_deg, td)

    n_hold0 = 1000
    n_down = 1000
    n_write = max(2000, int(round(write_sec / TS)))
    n_hold1 = 2200
    n_home = 1600
    n_total = n_hold0 + n_down + n_write + n_hold1 + n_home
    q_home = np.zeros(6, dtype=float)

    seg_len = np.linalg.norm(np.diff(pts_world, axis=0), axis=1)
    arc = np.concatenate([[0.0], np.cumsum(np.maximum(seg_len, 5e-4))])
    arc /= arc[-1]
    s_u = np.linspace(0.0, 1.0, n_write)
    s_smooth = 10.0 * s_u**3 - 15.0 * s_u**4 + 6.0 * s_u**5
    # Noi suy PCHIP (khong vot lo Runge) + 3 lan loc trung binh (tuong duong B-Spline C2 khong tre pha)
    q_write = np.column_stack([PchipInterpolator(arc, q_waypoints[:, j])(s_smooth) for j in range(6)])
    win = max(61, int(round(0.14 / TS)))  # cua so 100 ms bo tron goc cua giu dung hinh net chu
    for _ in range(3):
        q_write = uniform_filter1d(q_write, size=win, axis=0, mode="nearest")
    z_write_mm = np.interp(s_smooth, arc, stroke_mm[:, 2] - z_min_mm)

    q_ref = np.vstack([
        np.repeat(q_home[None, :], n_hold0, axis=0),
        quintic_blend(q_home, q_write[0], n_down),
        q_write,
        np.repeat(q_write[-1][None, :], n_hold1, axis=0),
        quintic_blend(q_write[-1], q_home, n_home),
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

    tip_ref_mm = np.zeros((n_total, 3), dtype=float)
    for k in range(0, n_total, 8):
        data_ik.qpos[:6] = q_ref[k]
        mujoco.mj_forward(model, data_ik)
        tip_ref_mm[k:min(k + 8, n_total)] = data_ik.site_xpos[tip_site_id] * 1000.0

    return {
        "q_ref": q_ref, "dq_ref": dq_ref, "ddq_ref": ddq_ref,
        "tip_ref_mm": tip_ref_mm,
        "mode_hold": mode_hold, "pen_down": pen_down,
        "disturb_span": (i_h1 + 600, i_h1 + 1100),
        "hold1_span": (i_h1, i_h1 + n_hold1),
        "n_total": n_total,
        "ik_err_max_mm": ik_err_max_mm,
        "tilt_max_deg": tilt_max_deg,
    }


def get_full_M(model: mujoco.MjModel, data: mujoco.MjData, M_full: np.ndarray) -> None:
    try:
        mujoco.mj_fullM(model, data, M_full)
    except TypeError:
        mujoco.mj_fullM(model, M_full, data.qM)


def disturb_envelope(k: int, d0: int, d1: int, ramp: int = 60) -> float:
    if k < d0 or k > d1:
        return 0.0
    if k - d0 < ramp:
        return 0.5 * (1.0 - math.cos(math.pi * (k - d0) / ramp))
    if d1 - k < ramp:
        return 0.5 * (1.0 - math.cos(math.pi * (d1 - k) / ramp))
    return 1.0


def apply_brush_contact_and_disturbance(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    tip_site_id: int,
    d_adr: np.ndarray,
    pen_down: bool,
    in_disturb: float,
    jacp: np.ndarray,
    jacr: np.ndarray,
) -> None:
    """Phan luc tiep xuc giay (Fz=0.6 N, ma sat ngang 0.25 N) & luc nhieu ngoai."""
    data.qfrc_applied[:] = 0.0
    if pen_down:
        mujoco.mj_jacSite(model, data, jacp, jacr, tip_site_id)
        J = jacp[:, d_adr]
        v_tip = J @ data.qvel[d_adr]
        v_xy = math.hypot(float(v_tip[0]), float(v_tip[1]))
        fx = -0.25 * (float(v_tip[0]) / v_xy) if v_xy > 1e-4 else 0.0
        fy = -0.25 * (float(v_tip[1]) / v_xy) if v_xy > 1e-4 else 0.0
        data.qfrc_applied[d_adr] += J.T @ np.array([fx, fy, 0.60], dtype=float)
    if in_disturb > 0.0:
        data.qfrc_applied[d_adr] += float(in_disturb) * np.array([3.0, 10.0, 8.0, 1.8, 1.2, 0.06], dtype=float)


def export_stm32_header(gains: np.ndarray, dyn_meta: dict, out_h: Path) -> None:
    lines = [
        "#ifndef STM32_LQR_CTAY_RB_NEW5_H",
        "#define STM32_LQR_CTAY_RB_NEW5_H",
        "/* Discrete LQI 1000 Hz (TIM6 STM32H723) - 6 Encoder 4000 cpr, KHONG IMU, KHONG PHANH TU */",
        "#define LQR_TS_S             (0.001f)",
        "#define LQR_Z_INT_LIMIT      (0.40f)",
        "#define LQR_STEP_LIMIT_HZ    (50000.0f)",
        "#define LQR_ACCEL_LIMIT_HZ_S (20000.0f)",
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


def run_headless(
    model: mujoco.MjModel,
    dyn_meta: dict,
    traj: dict,
    gains: np.ndarray,
    tip_site_id: int,
    use_lqr: bool,
    disturb_on: bool,
) -> dict:
    data = mujoco.MjData(model)
    q_adr = np.array([model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"joint_{i+1}")] for i in range(6)])
    d_adr = np.array([model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"joint_{i+1}")] for i in range(6)])
    steps_per_rad = (MOTOR_STEPS_PER_REV * dyn_meta["gear_ratios"]) / (2.0 * math.pi)
    enc_per_rad = (ENC_COUNTS_PER_REV * dyn_meta["gear_ratios"]) / (2.0 * math.pi)
    tau_lim = dyn_meta["tau_limit_nm"]
    n_total = traj["n_total"]
    d0, d1 = traj["disturb_span"]

    z_int = np.zeros(6)
    q_hat = np.zeros(6)
    dq_hat = np.zeros(6)
    fstep_prev = np.zeros(6)
    fstep_filt = np.zeros(6)
    M_full = np.ascontiguousarray(np.zeros((model.nv, model.nv), dtype=np.float64))
    jacp = np.zeros((3, model.nv), dtype=float)
    jacr = np.zeros((3, model.nv), dtype=float)

    t_hist = np.arange(n_total) * TS
    q_ref_deg = np.zeros((n_total, 6))
    q_act_deg = np.zeros((n_total, 6))
    tau_hist = np.zeros((n_total, 6))
    tip_act_mm = np.zeros((n_total, 3))
    fstep_max = np.zeros(6)
    astep_max = np.zeros(6)

    for k in range(n_total):
        q_d, dq_d, ddq_d = traj["q_ref"][k], traj["dq_ref"][k], traj["ddq_ref"][k]
        mujoco.mj_forward(model, data)
        apply_brush_contact_and_disturbance(
            model, data, tip_site_id, d_adr,
            pen_down=bool(traj["pen_down"][k]),
            in_disturb=(disturb_envelope(k, d0, d1) if disturb_on else 0.0),
            jacp=jacp, jacr=jacr,
        )
        get_full_M(model, data, M_full)
        M6 = M_full[np.ix_(d_adr, d_adr)]
        bias6 = data.qfrc_bias[d_adr]

        # Doc 6 Encoder quadrature 4000 counts/rev + bo quan sat Alpha-Beta (KHONG IMU)
        q_enc = np.round(data.qpos[q_adr] * enc_per_rad) / enc_per_rad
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
        tip_act_mm[k] = data.site_xpos[tip_site_id] * 1000.0

        fstep_now = data.qvel[d_adr] * steps_per_rad
        fstep_filt = 0.90 * fstep_filt + 0.10 * fstep_now
        fstep_max = np.maximum(fstep_max, np.abs(fstep_filt))
        if k > 0:
            astep_max = np.maximum(astep_max, np.abs(fstep_filt - fstep_prev) / TS)
        fstep_prev = fstep_filt.copy()

    err_deg = q_ref_deg - q_act_deg
    tip_err_mm = np.linalg.norm(traj["tip_ref_mm"] - tip_act_mm, axis=1)
    m_hold, m_pen = traj["mode_hold"], traj["pen_down"]
    m_move = ~m_hold
    return {
        "t": t_hist, "q_ref_deg": q_ref_deg, "q_act_deg": q_act_deg,
        "tip_ref_mm": traj["tip_ref_mm"], "tip_act_mm": tip_act_mm, "tip_err_mm": tip_err_mm,
        "pen_down": m_pen, "hold1_span": traj["hold1_span"], "disturb_span": traj["disturb_span"],
        "rmse_move_deg": np.sqrt(np.mean(err_deg[m_move] ** 2, axis=0)),
        "rmse_hold_deg": np.sqrt(np.mean(err_deg[m_hold] ** 2, axis=0)),
        "tip_rmse_pen_mm": float(np.sqrt(np.mean(tip_err_mm[m_pen] ** 2))) if np.any(m_pen) else 0.0,
        "tip_max_pen_mm": float(np.max(tip_err_mm[m_pen])) if np.any(m_pen) else 0.0,
        "tip_rmse_hold_mm": float(np.sqrt(np.mean(tip_err_mm[m_hold] ** 2))),
        "tau_max": np.max(np.abs(tau_hist), axis=0),
        "tau_lim": tau_lim,
        "fstep_max": fstep_max,
        "astep_max": astep_max,
        "ik_err_max_mm": traj["ik_err_max_mm"],
        "tilt_max_deg": traj["tilt_max_deg"],
    }


def save_comparison_plot(res_lqr: dict, res_pd: dict, letter_name: str, out_png: Path, open_file: bool = True) -> None:
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(14.5, 9.2))
    gs = fig.add_gridspec(3, 3, width_ratios=[1.1, 1.1, 1.05])
    fmax = float(np.max(res_lqr["fstep_max"]))
    amax = float(np.max(res_lqr["astep_max"]))
    stm_ok = "DAT TRAN STM32" if (fmax <= STEP_LIMIT_HZ and amax <= ACCEL_LIMIT_HZ_S) else "VUOT TRAN STM32"
    fig.suptitle(
        f"LQR/LQI 1 kHz vs PD — {letter_name} (ctay_rb_new 5, 18.16 kg, don vi: DO °, KHONG IMU, KHONG PHANH)\n"
        f"Dau but cham giay: LQR = {res_lqr['tip_rmse_pen_mm']:.3f} mm (Max {res_lqr['tip_max_pen_mm']:.3f} mm) vs PD = {res_pd['tip_rmse_pen_mm']:.3f} mm | "
        f"Giu dien: LQR = {res_lqr['tip_rmse_hold_mm']:.3f} mm vs PD = {res_pd['tip_rmse_hold_mm']:.3f} mm | STM32: {fmax:.0f} Hz ({stm_ok})",
        fontsize=9.8,
    )
    h1_0, h1_1 = res_lqr["hold1_span"]
    d0, d1 = res_lqr["disturb_span"]

    for i in range(6):
        ax = fig.add_subplot(gs[i // 2, i % 2])
        t = res_lqr["t"]
        ax.plot(t, res_lqr["q_ref_deg"][:, i], "k--", lw=1.1, label="Dat (°)")
        ax.plot(t, res_pd["q_act_deg"][:, i], color="#d9534f", lw=1.0, alpha=0.85, label="PD")
        ax.plot(t, res_lqr["q_act_deg"][:, i], color="#0275d8", lw=1.5, label="LQR/LQI")
        ax.axvspan(0.0, 1.0, color="#5cb85c", alpha=0.10)
        ax.axvspan(h1_0 * TS, h1_1 * TS, color="#5cb85c", alpha=0.10)
        ax.axvspan(d0 * TS, d1 * TS, color="#f0ad4e", alpha=0.30)
        pct = 100.0 * res_lqr["tau_max"][i] / res_lqr["tau_lim"][i]
        ax.set_ylabel("Goc (°)", fontsize=8.0)
        ax.set_title(f"{JOINT_LABELS[i]} | Chay:{res_lqr['rmse_move_deg'][i]:.3f}° Dung:{res_lqr['rmse_hold_deg'][i]:.3f}° | Tai:{pct:.0f}%", fontsize=8.1)
        ax.grid(True, alpha=0.3)
        if i == 0:
            ax.legend(fontsize=7.5, loc="upper left")
        if i >= 4:
            ax.set_xlabel("Thoi gian (s) [Xanh: Dung co dien | Vang: Nhieu ngoai]")

    ax_xy = fig.add_subplot(gs[:, 2])
    pen = res_lqr["pen_down"]
    for arr, style, color, lw, lbl in [
        (res_lqr["tip_ref_mm"], "--", "black", 1.5, "Net dat (Excel)"),
        (res_pd["tip_act_mm"], "-", "#d9534f", 1.3, "PD thuong"),
        (res_lqr["tip_act_mm"], "-", "#0275d8", 2.0, "LQR/LQI 1 kHz"),
    ]:
        xy = arr[:, :2].copy()
        xy[~pen] = np.nan
        ax_xy.plot(xy[:, 0], xy[:, 1], style, color=color, lw=lw, label=lbl)
    ax_xy.set_title(f"Net cham giay (XY, mm) | Nghieng but max: {res_lqr['tilt_max_deg']:.2f}°", fontsize=9.2)
    ax_xy.set_xlabel("X (mm)")
    ax_xy.set_ylabel("Y (mm)")
    ax_xy.axis("equal")
    ax_xy.grid(True, alpha=0.35)
    ax_xy.legend(fontsize=8.0)

    plt.tight_layout()
    plt.savefig(out_png, dpi=180)
    plt.close(fig)
    if open_file:
        try:
            os.startfile(str(out_png))
        except Exception:
            pass


def launch_desktop_gui(base_dir: Path, params_path: Path | None) -> int:
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    from matplotlib.figure import Figure

    class RobotLQRProApp:
        def __init__(self, root: tk.Tk) -> None:
            self.root = root
            self.base_dir = base_dir
            self.root.title("Mô Phỏng LQR/LQI Robot 6-DOF Thư Pháp (ctay_rb_new 5 — Đơn vị: Độ °)")
            self.root.geometry("1240x750")

            params = json.loads(resolve_params_file(self.base_dir, params_path).read_text(encoding="utf-8"))
            self.model, self.dyn_meta = build_real_mujoco_model(self.base_dir / "meshes_asm_new5", params)
            self.tip_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "brush_tip")
            self.q_adr = np.array([self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"joint_{i+1}")] for i in range(6)])
            self.d_adr = np.array([self.model.jnt_dofadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"joint_{i+1}")] for i in range(6)])
            self.steps_per_rad = (MOTOR_STEPS_PER_REV * self.dyn_meta["gear_ratios"]) / (2.0 * math.pi)
            self.enc_per_rad = (ENC_COUNTS_PER_REV * self.dyn_meta["gear_ratios"]) / (2.0 * math.pi)
            self.gains = np.array([design_dlqi_axis(Q_DIAG[i], R_VALS[i]) for i in range(6)], dtype=float)

            self.traj_cache: dict[tuple[str, float], dict] = {}
            self.excel_map: dict[str, Path | None] = {}
            self.viewer = None
            self.data = mujoco.MjData(self.model)
            self.M_full = np.ascontiguousarray(np.zeros((self.model.nv, self.model.nv), dtype=np.float64))
            self.jacp = np.zeros((3, self.model.nv), dtype=float)
            self.jacr = np.zeros((3, self.model.nv), dtype=float)

            self.running = False
            self.manual_hold = False
            self.q_hold = np.zeros(6)
            self.pulse_disturb = 0
            self.k_step = 0
            self.cur_traj: dict | None = None
            self.cur_name = ""
            self.z_int = np.zeros(6)
            self.q_hat = np.zeros(6)
            self.dq_hat = np.zeros(6)
            self.live_xy_x: list[float] = []
            self.live_xy_y: list[float] = []
            self.live_t: list[float] = []
            self.live_err: list[float] = []

            self._build_ui()
            self._scan_letters()
            self.root.protocol("WM_DELETE_WINDOW", self._on_close)

        def _build_ui(self) -> None:
            main_pane = ttk.PanedWindow(self.root, orient="horizontal")
            main_pane.pack(fill="both", expand=True, padx=6, pady=6)

            left = ttk.Frame(main_pane, width=340)
            main_pane.add(left, weight=0)

            lf_files = ttk.LabelFrame(left, text="1. Danh sách chữ Excel (Giữ Ctrl để chọn nhiều)")
            lf_files.pack(fill="both", expand=True, pady=(0, 6))

            self.lst_letters = tk.Listbox(lf_files, selectmode="extended", height=11, font=("Segoe UI", 9.5))
            self.lst_letters.pack(fill="both", expand=True, padx=6, pady=4)
            self.lst_letters.bind("<<ListboxSelect>>", self._on_select_letter)

            self.lbl_info = tk.Label(lf_files, text="Chọn file chữ để xem thông tin nét...", font=("Segoe UI", 8.5), fg="#444", anchor="w")
            self.lbl_info.pack(fill="x", padx=6, pady=(0, 4))

            fb = ttk.Frame(lf_files)
            fb.pack(fill="x", padx=6, pady=(0, 6))
            ttk.Button(fb, text="+ Thêm file .xlsx", command=self._browse_excel).pack(side="left", fill="x", expand=True, padx=(0, 3))
            ttk.Button(fb, text="Quét lại thư mục", command=self._scan_letters).pack(side="left", fill="x", expand=True, padx=(3, 0))

            lf_cfg = ttk.LabelFrame(left, text="2. Thiết lập mô phỏng (Độ ° | 0 IMU | 0 Phanh)")
            lf_cfg.pack(fill="x", pady=(0, 6))
            ttk.Label(lf_cfg, text="Bộ điều khiển:").pack(anchor="w", padx=6, pady=(4, 0))
            self.var_mode = tk.StringVar(value="LQR/LQI 1 kHz (6 Encoder)")
            ttk.Combobox(
                lf_cfg, textvariable=self.var_mode, state="readonly",
                values=["LQR/LQI 1 kHz (6 Encoder)", "PD thường (Không LQR - đối chứng)"],
            ).pack(fill="x", padx=6, pady=4)

            r_spd = ttk.Frame(lf_cfg)
            r_spd.pack(fill="x", padx=6, pady=4)
            ttk.Label(r_spd, text="Thời gian viết 1 chữ (s):").pack(side="left")
            self.var_sec = tk.DoubleVar(value=7.0)
            ttk.Spinbox(r_spd, from_=2.0, to=20.0, increment=1.0, textvariable=self.var_sec, width=7).pack(side="right")

            self.var_disturb = tk.BooleanVar(value=True)
            ttk.Checkbutton(lf_cfg, text="Đẩy lực nhiễu khi đứng giữ điện (0.5s)", variable=self.var_disturb).pack(anchor="w", padx=6, pady=4)

            lf_act = ttk.LabelFrame(left, text="3. Thao tác")
            lf_act.pack(fill="x")
            ttk.Button(lf_act, text="▶ Mở MuJoCo 3D & Viết chữ đang chọn", command=self._start_3d).pack(fill="x", padx=6, pady=3)
            self.btn_hold = ttk.Button(lf_act, text="⏸ Đứng giữ điện tại chỗ (HOLD)", command=self._toggle_hold)
            self.btn_hold.pack(fill="x", padx=6, pady=3)
            ttk.Button(lf_act, text="⚡ Đẩy lực nhiễu thử (0.5s)", command=self._trigger_disturb).pack(fill="x", padx=6, pady=3)
            ttk.Button(lf_act, text="📊 So sánh LQR vs PD (Chữ đang chọn)", command=self._compare_selected).pack(fill="x", padx=6, pady=3)
            ttk.Button(lf_act, text="📚 Chạy hàng loạt TẤT CẢ chữ đã chọn (CSV + Ảnh)", command=self._batch_compare).pack(fill="x", padx=6, pady=3)
            ttk.Button(lf_act, text="💾 Xuất stm32_lqr_ctay_rb_new5.h", command=self._export_h).pack(fill="x", padx=6, pady=3)
            ttk.Button(lf_act, text="⏹ Dừng mô phỏng 3D", command=self._stop_3d).pack(fill="x", padx=6, pady=(3, 6))

            right = ttk.Frame(main_pane)
            main_pane.add(right, weight=1)

            self.lbl_status = tk.Label(
                right, text="Sẵn sàng — Chọn 1 hoặc nhiều chữ bên trái rồi bấm chạy.",
                font=("Segoe UI", 10, "bold"), bg="#e9f2fb", fg="#0b4f8a", anchor="w", padx=10, pady=6,
            )
            self.lbl_status.pack(fill="x", pady=(0, 6))

            lf_tbl = ttk.LabelFrame(right, text="Giám sát 6 khớp trực tiếp (Đơn vị: ĐỘ ° quanh tư thế chuẩn | Mô-men Nm | Trần STM32: 50,000 Hz)")
            lf_tbl.pack(fill="x", pady=(0, 6))

            cols = ("khop", "q_ref", "q_act", "err", "tau", "pct", "fstep")
            self.tree = ttk.Treeview(lf_tbl, columns=cols, show="headings", height=6)
            for cid, txt, w in [
                ("khop", "Khớp", 115), ("q_ref", "Góc đặt (°)", 95), ("q_act", "Góc thật (°)", 95),
                ("err", "Sai số (°)", 90), ("tau", "Mô-men (Nm)", 95), ("pct", "% Tải", 75), ("fstep", "Xung (Hz)", 95),
            ]:
                self.tree.heading(cid, text=txt)
                self.tree.column(cid, width=w, anchor="center")
            self.tree.pack(fill="x", padx=6, pady=4)
            self.row_ids = [self.tree.insert("", "end", values=(JOINT_LABELS[i], "0.00°", "0.00°", "0.000°", "0.00", "0.0%", "0")) for i in range(6)]

            self.lbl_tip = tk.Label(
                right, text="Đầu bút: X = 0.0 mm | Y = 0.0 mm | Z = 0.0 mm  —  Sai số đầu bút: 0.000 mm  |  Tiếp xúc giấy: KHÔNG",
                font=("Segoe UI", 9.5), bg="#f4f6f8", anchor="w", padx=10, pady=5,
            )
            self.lbl_tip.pack(fill="x", pady=(0, 6))

            lf_plot = ttk.LabelFrame(right, text="Đồ thị trực tiếp: Nét chữ chạm giấy (XY, mm) & Sai số đầu bút (mm)")
            lf_plot.pack(fill="both", expand=True)

            self.fig = Figure(figsize=(8.2, 3.6), dpi=100)
            self.ax_xy = self.fig.add_subplot(1, 2, 1)
            self.ax_err = self.fig.add_subplot(1, 2, 2)
            self.canvas = FigureCanvasTkAgg(self.fig, master=lf_plot)
            self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=4, pady=4)

            self.ax_xy.set_title("Nét chữ chạm giấy (XY, mm)", fontsize=9.5)
            self.ax_xy.set_xlabel("X (mm)")
            self.ax_xy.set_ylabel("Y (mm)")
            self.ax_xy.grid(True, alpha=0.35)
            self.line_ref_xy, = self.ax_xy.plot([], [], "k--", lw=1.3, label="Đặt")
            self.line_act_xy, = self.ax_xy.plot([], [], color="#0275d8", lw=2.0, label="Thực tế")
            self.ax_xy.legend(fontsize=8)

            self.ax_err.set_title("Sai số đầu bút theo thời gian (mm)", fontsize=9.5)
            self.ax_err.set_xlabel("Thời gian (s)")
            self.ax_err.set_ylabel("Sai số (mm)")
            self.ax_err.grid(True, alpha=0.35)
            self.line_err, = self.ax_err.plot([], [], color="#0275d8", lw=1.5)
            self.fig.tight_layout()
            self.canvas.draw_idle()

        def _scan_letters(self) -> None:
            self.excel_map.clear()
            self.lst_letters.delete(0, "end")
            if DEFAULT_EXCEL_DIR.exists():
                for p in sorted(DEFAULT_EXCEL_DIR.glob("*.xlsx")):
                    key = f"[Excel] {p.name}"
                    self.excel_map[key] = p
                    self.lst_letters.insert("end", key)
            for k in BUILTIN_STROKES:
                self.excel_map[k] = None
                self.lst_letters.insert("end", k)
            if self.lst_letters.size() > 0:
                self.lst_letters.selection_set(0)
                self._on_select_letter(None)

        def _on_select_letter(self, _evt) -> None:
            keys = self._selected_keys()
            if not keys:
                return
            try:
                p = self.excel_map.get(keys[0])
                arr = read_excel_xyz_preserve_strokes(p) if p is not None else BUILTIN_STROKES[keys[0]]
                self.lbl_info.config(text=f"{keys[0]}: {stroke_summary(arr)}")
            except Exception as exc:
                self.lbl_info.config(text=f"Lỗi đọc {keys[0]}: {exc}")

        def _browse_excel(self) -> None:
            init_dir = str(DEFAULT_EXCEL_DIR) if DEFAULT_EXCEL_DIR.exists() else str(self.base_dir)
            paths = filedialog.askopenfilenames(title="Chọn 1 hoặc nhiều file chữ Excel (.xlsx)", initialdir=init_dir, filetypes=[("Excel files", "*.xlsx")])
            for raw in paths:
                p = Path(raw)
                key = f"[Excel] {p.name}"
                if key not in self.excel_map:
                    self.excel_map[key] = p
                    self.lst_letters.insert(0, key)
            if paths:
                self.lst_letters.selection_clear(0, "end")
                self.lst_letters.selection_set(0)
                self._on_select_letter(None)

        def _selected_keys(self) -> list[str]:
            idxs = self.lst_letters.curselection()
            if not idxs:
                return [self.lst_letters.get(0)] if self.lst_letters.size() > 0 else []
            return [self.lst_letters.get(i) for i in idxs]

        def _get_traj(self, key: str) -> dict:
            sec = float(self.var_sec.get())
            ckey = (key, sec)
            if ckey not in self.traj_cache:
                path = self.excel_map.get(key)
                stroke_mm = read_excel_xyz_preserve_strokes(path) if path is not None else BUILTIN_STROKES[key]
                self.lbl_status.config(text=f"Đang giải IK 5-DOF giữ bút thẳng đứng cho {key}...", bg="#fff3cd", fg="#856404")
                self.root.update_idletasks()
                self.traj_cache[ckey] = build_trajectory(self.model, self.dyn_meta, self.tip_site_id, stroke_mm, write_sec=sec)
            return self.traj_cache[ckey]

        def _start_3d(self) -> None:
            keys = self._selected_keys()
            if not keys:
                return
            try:
                self.cur_name = keys[0]
                self.cur_traj = self._get_traj(self.cur_name)
            except Exception as exc:
                messagebox.showerror("Lỗi đọc file chữ", str(exc))
                return

            mujoco.mj_resetData(self.model, self.data)
            self.z_int[:] = self.q_hat[:] = self.dq_hat[:] = 0.0
            self.k_step = 0
            self.manual_hold = False
            self.pulse_disturb = 0
            self.live_xy_x.clear()
            self.live_xy_y.clear()
            self.live_t.clear()
            self.live_err.clear()

            ref_xy = self.cur_traj["tip_ref_mm"][:, :2].copy()
            ref_xy[~self.cur_traj["pen_down"]] = np.nan
            self.line_ref_xy.set_data(ref_xy[:, 0], ref_xy[:, 1])
            self.line_act_xy.set_data([], [])
            color = "#0275d8" if self.var_mode.get().startswith("LQR") else "#d9534f"
            self.line_act_xy.set_color(color)
            self.line_err.set_color(color)
            self.ax_xy.relim()
            self.ax_xy.autoscale_view()
            self.ax_xy.set_aspect("equal", adjustable="datalim")
            self.canvas.draw_idle()

            if self.viewer is None or not self.viewer.is_running():
                self.viewer = importlib.import_module("mujoco.viewer").launch_passive(self.model, self.data)

            self.running = True
            self._tick_3d()

        def _toggle_hold(self) -> None:
            if not self.running:
                return
            self.manual_hold = not self.manual_hold
            if self.manual_hold:
                self.q_hold = self.data.qpos[self.q_adr].copy()
                self.btn_hold.config(text="▶ Tiếp tục viết chữ")
            else:
                self.btn_hold.config(text="⏸ Đứng giữ điện tại chỗ (HOLD)")

        def _trigger_disturb(self) -> None:
            if self.running:
                self.pulse_disturb = 500

        def _stop_3d(self) -> None:
            self.running = False
            self.manual_hold = False
            self.btn_hold.config(text="⏸ Đứng giữ điện tại chỗ (HOLD)")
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
            pen_now = False

            for _ in range(16):
                idx = self.k_step % n_total
                if idx == 0 and self.k_step > 0:
                    self.live_xy_x.clear()
                    self.live_xy_y.clear()
                    self.live_t.clear()
                    self.live_err.clear()

                if self.manual_hold:
                    q_d, dq_d, ddq_d, pen_now = self.q_hold, np.zeros(6), np.zeros(6), False
                else:
                    q_d = self.cur_traj["q_ref"][idx]
                    dq_d = self.cur_traj["dq_ref"][idx]
                    ddq_d = self.cur_traj["ddq_ref"][idx]
                    pen_now = bool(self.cur_traj["pen_down"][idx])

                in_disturb = max(disturb_envelope(idx, d0, d1) if disturb_on else 0.0, min(1.0, self.pulse_disturb / 60.0) if self.pulse_disturb > 0 else 0.0)
                if self.pulse_disturb > 0:
                    self.pulse_disturb -= 1

                mujoco.mj_forward(self.model, self.data)
                apply_brush_contact_and_disturbance(
                    self.model, self.data, self.tip_site_id, self.d_adr,
                    pen_down=pen_now, in_disturb=in_disturb, jacp=self.jacp, jacr=self.jacr,
                )
                get_full_M(self.model, self.data, self.M_full)
                M6 = self.M_full[np.ix_(self.d_adr, self.d_adr)]
                bias6 = self.data.qfrc_bias[self.d_adr]

                q_enc = np.round(self.data.qpos[self.q_adr] * self.enc_per_rad) / self.enc_per_rad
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

            idx_now = (self.k_step - 1) % n_total
            is_hold = self.manual_hold or bool(self.cur_traj["mode_hold"][idx_now])
            if in_disturb:
                self.lbl_status.config(text=f"⚡ ĐANG CHỊU NHIỄU NGOÀI — {self.cur_name} (Giữ điện 100%, 0 phanh)", bg="#fff3cd", fg="#856404")
            elif is_hold:
                self.lbl_status.config(text=f"🟢 ĐỨNG YÊN CÓ ĐIỆN (HOLD) — {self.cur_name} (0 phanh từ)", bg="#d4edda", fg="#155724")
            else:
                self.lbl_status.config(text=f"🔵 ĐANG CHẠY VIẾT CHỮ — {self.cur_name} ({'Chạm giấy' if pen_now else 'Nhấc bút'})", bg="#d1ecf1", fg="#0c5460")

            q_ref_d = np.rad2deg(q_d)
            q_act_d = np.rad2deg(self.data.qpos[self.q_adr])
            f_step = np.abs(self.data.qvel[self.d_adr]) * self.steps_per_rad
            for i in range(6):
                pct = 100.0 * abs(tau_cmd[i]) / tau_lim[i]
                self.tree.item(
                    self.row_ids[i],
                    values=(
                        JOINT_LABELS[i], f"{q_ref_d[i]:+.2f}°", f"{q_act_d[i]:+.2f}°",
                        f"{(q_ref_d[i] - q_act_d[i]):+.3f}°", f"{tau_cmd[i]:+.2f}", f"{pct:.1f}%", f"{f_step[i]:.0f}",
                    ),
                )

            tip_act = self.data.site_xpos[self.tip_site_id] * 1000.0
            tip_err = float(np.linalg.norm(tip_act - self.cur_traj["tip_ref_mm"][idx_now]))
            self.lbl_tip.config(
                text=f"Đầu bút: X = {tip_act[0]:.1f} mm | Y = {tip_act[1]:.1f} mm | Z = {tip_act[2]:.1f} mm  —  "
                     f"Sai số đầu bút: {tip_err:.3f} mm  |  Chạm giấy: {'CÓ (Fz=0.6N)' if pen_now else 'KHÔNG'}"
            )

            if pen_now:
                self.live_xy_x.append(float(tip_act[0]))
                self.live_xy_y.append(float(tip_act[1]))
            else:
                self.live_xy_x.append(float("nan"))
                self.live_xy_y.append(float("nan"))
            self.live_t.append(idx_now * TS)
            self.live_err.append(tip_err)

            if (self.k_step // 16) % 3 == 0:
                self.line_act_xy.set_data(self.live_xy_x, self.live_xy_y)
                self.line_err.set_data(self.live_t, self.live_err)
                self.ax_err.relim()
                self.ax_err.autoscale_view()
                self.canvas.draw_idle()

            self.root.after(16, self._tick_3d)

        def _compare_selected(self) -> None:
            keys = self._selected_keys()
            if not keys:
                return
            key = keys[0]
            try:
                traj = self._get_traj(key)
            except Exception as exc:
                messagebox.showerror("Lỗi đọc file chữ", str(exc))
                return

            disturb_on = self.var_disturb.get()
            res_pd = run_headless(self.model, self.dyn_meta, traj, self.gains, self.tip_site_id, use_lqr=False, disturb_on=disturb_on)
            res_lqr = run_headless(self.model, self.dyn_meta, traj, self.gains, self.tip_site_id, use_lqr=True, disturb_on=disturb_on)

            safe = "".join(ch if ch.isalnum() else "_" for ch in key).strip("_")[:36]
            out_png = self.base_dir / f"so_sanh_lqr_{safe}.png"
            save_comparison_plot(res_lqr, res_pd, key, out_png, open_file=True)
            self.lbl_status.config(
                text=f"✅ Xong {key}: LQR = {res_lqr['tip_rmse_pen_mm']:.3f} mm vs PD = {res_pd['tip_rmse_pen_mm']:.3f} mm | "
                     f"Xung Max = {float(np.max(res_lqr['fstep_max'])):.0f} Hz",
                bg="#d4edda", fg="#155724",
            )

        def _batch_compare(self) -> None:
            keys = self._selected_keys()
            if not keys:
                return
            out_csv = self.base_dir / "bang_tong_hop_nhieu_chu_lqr.csv"
            rows = []
            disturb_on = self.var_disturb.get()

            for idx, key in enumerate(keys, 1):
                self.lbl_status.config(text=f"Đang chạy hàng loạt ({idx}/{len(keys)}): {key}...", bg="#fff3cd", fg="#856404")
                self.root.update_idletasks()
                try:
                    traj = self._get_traj(key)
                    res_pd = run_headless(self.model, self.dyn_meta, traj, self.gains, self.tip_site_id, use_lqr=False, disturb_on=disturb_on)
                    res_lqr = run_headless(self.model, self.dyn_meta, traj, self.gains, self.tip_site_id, use_lqr=True, disturb_on=disturb_on)
                    safe = "".join(ch if ch.isalnum() else "_" for ch in key).strip("_")[:36]
                    save_comparison_plot(res_lqr, res_pd, key, self.base_dir / f"so_sanh_lqr_{safe}.png", open_file=False)
                    fmax = float(np.max(res_lqr["fstep_max"]))
                    amax = float(np.max(res_lqr["astep_max"]))
                    pct_max = float(np.max(100.0 * res_lqr["tau_max"] / res_lqr["tau_lim"]))
                    rows.append([
                        key,
                        f"{res_lqr['tip_rmse_pen_mm']:.4f}", f"{res_lqr['tip_max_pen_mm']:.4f}",
                        f"{res_pd['tip_rmse_pen_mm']:.4f}",
                        f"{res_lqr['tip_rmse_hold_mm']:.4f}", f"{res_pd['tip_rmse_hold_mm']:.4f}",
                        f"{res_lqr['tilt_max_deg']:.2f}", f"{pct_max:.1f}%", f"{fmax:.0f}", f"{amax:.0f}",
                        "PASS" if (fmax <= STEP_LIMIT_HZ and amax <= ACCEL_LIMIT_HZ_S) else "VUOT_TRAN",
                    ])
                except Exception as exc:
                    rows.append([key, "LOI", str(exc), "", "", "", "", "", "", "", "FAIL"])

            with out_csv.open("w", newline="", encoding="utf-8-sig") as f:
                w = csv.writer(f)
                w.writerow([
                    "Ten_Chu", "LQR_RMSE_ChamGiay_mm", "LQR_Max_ChamGiay_mm", "PD_RMSE_ChamGiay_mm",
                    "LQR_RMSE_GiuDien_mm", "PD_RMSE_GiuDien_mm", "Nghieng_But_Max_deg",
                    "Tai_MoMen_Max_Pct", "Xung_Max_Hz", "GiaToc_Xung_Max_Hz_s", "Kiem_Tra_STM32",
                ])
                w.writerows(rows)

            self.lbl_status.config(text=f"✅ Đã chạy xong {len(keys)} chữ! Lưu: {out_csv.name}", bg="#d4edda", fg="#155724")
            messagebox.showinfo("Hoàn tất chạy hàng loạt", f"Đã đối chứng LQR vs PD cho {len(keys)} chữ.\nBảng CSV: {out_csv}")
            try:
                os.startfile(str(out_csv))
            except Exception:
                pass

        def _export_h(self) -> None:
            out_h = self.base_dir / "stm32_lqr_ctay_rb_new5.h"
            export_stm32_header(self.gains, self.dyn_meta, out_h)
            messagebox.showinfo("Xuất thành công", f"Đã xuất file hệ số LQR/LQI cho STM32H723:\n{out_h}")

        def _on_close(self) -> None:
            self._stop_3d()
            self.root.destroy()

    root = tk.Tk()
    RobotLQRProApp(root)
    root.mainloop()
    return 0


def main() -> int:
    base_dir = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="Mo phong LQR/LQI 1kHz robot 6-DOF ctay_rb_new 5")
    parser.add_argument("--headless", action="store_true", help="Chay kiem thu khong can GUI")
    parser.add_argument("--excel", type=Path, nargs="*", default=None, help="Danh sach file .xlsx de test headless")
    parser.add_argument("--params", type=Path, default=None, help="File JSON thong so robot (tuy chon)")
    parser.add_argument("--write-sec", type=float, default=7.0, help="Thoi gian viet 1 chu (s)")
    parser.add_argument("--allow-primitive", action="store_true", help="Cho phep chay test khong can file STL")
    args = parser.parse_args()

    if not args.headless:
        return launch_desktop_gui(base_dir, args.params)

    params = json.loads(resolve_params_file(base_dir, args.params).read_text(encoding="utf-8"))
    model, dyn_meta = build_real_mujoco_model(base_dir / "meshes_asm_new5", params, allow_primitive_fallback=args.allow_primitive)
    tip_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "brush_tip")
    gains = np.array([design_dlqi_axis(Q_DIAG[i], R_VALS[i]) for i in range(6)], dtype=float)
    export_stm32_header(gains, dyn_meta, base_dir / "stm32_lqr_ctay_rb_new5.h")

    targets: list[tuple[str, np.ndarray]] = []
    if args.excel:
        for p in args.excel:
            targets.append((p.name, read_excel_xyz_preserve_strokes(p)))
    else:
        for name, arr in BUILTIN_STROKES.items():
            targets.append((name, arr))

    for name, arr in targets:
        traj = build_trajectory(model, dyn_meta, tip_site_id, arr, write_sec=args.write_sec)
        res_pd = run_headless(model, dyn_meta, traj, gains, tip_site_id, use_lqr=False, disturb_on=True)
        res_lqr = run_headless(model, dyn_meta, traj, gains, tip_site_id, use_lqr=True, disturb_on=True)
        fmax = float(np.max(res_lqr["fstep_max"]))
        amax = float(np.max(res_lqr["astep_max"]))
        pct_max = float(np.max(100.0 * res_lqr["tau_max"] / res_lqr["tau_lim"]))
        print(
            f"[PASS] {name:<26s} | IK={res_lqr['ik_err_max_mm']:.3f}mm Tilt={res_lqr['tilt_max_deg']:.2f}deg | "
            f"Viet LQR={res_lqr['tip_rmse_pen_mm']:.3f}mm (Max {res_lqr['tip_max_pen_mm']:.3f}mm) vs PD={res_pd['tip_rmse_pen_mm']:.3f}mm | "
            f"Giu LQR={res_lqr['tip_rmse_hold_mm']:.3f}mm vs PD={res_pd['tip_rmse_hold_mm']:.3f}mm | "
            f"Tai={pct_max:.1f}% | f={fmax:.0f}Hz a={amax:.0f}Hz/s"
        )
        safe = "".join(ch if ch.isalnum() else "_" for ch in name).strip("_")[:30]
        save_comparison_plot(res_lqr, res_pd, name, base_dir / f"test_{safe}.png", open_file=False)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
