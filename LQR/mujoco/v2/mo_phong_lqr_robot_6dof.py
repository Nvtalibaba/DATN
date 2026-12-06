#!/usr/bin/env python3
"""
MO PHONG LQR/LQI 1000 Hz CHO ROBOT 6-DOF VIET THU PHAP (ctay_rb_new 5) TREN MUJOCO
  - 29 file .STL that (meshes_asm_new5) + thong so khoi luong & dong luc hoc (thong_so_robot_ctay_rb_new5.json)
  - Don vi goc: 100% DO (deg) tren cau hinh, bang ket qua va do thi
  - Chi dung 6 Encoder phan cung + Bo quan sat Alpha-Beta (KHONG IMU)
  - Chi xet 2 trang thai co dien: DONG CO CHAY (viet chu) & DONG CO DUNG YEN CO DIEN (KHONG PHANH TU)

Chay:
  python mo_phong_lqr_robot_6dof.py --view
  python mo_phong_lqr_robot_6dof.py --view --excel "E:\\DATN\\quỹ đạo sau khi ghép\\d.xlsx"
"""

from __future__ import annotations

import argparse
import importlib
import json
import math
import os
import struct
import tempfile
import time
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are

try:
    import mujoco
except ImportError as exc:
    raise SystemExit("Thieu mujoco. Chay: pip install mujoco scipy numpy matplotlib") from exc


TS = 0.001  # 1000 Hz (TIM6 STM32H723)
MOTOR_STEPS_PER_REV = 400.0

# Gioi han goc 6 khop theo DON VI DO (deg)
JOINT_LIMITS_DEG = [
    (-170.0, 170.0),
    (-90.0, 90.0),
    (-90.0, 90.0),
    (-180.0, 180.0),
    (-120.0, 120.0),
    (-360.0, 360.0),
]
JOINT_LIMITS_RAD = [(math.radians(lo), math.radians(hi)) for lo, hi in JOINT_LIMITS_DEG]

LINK_COM_INERTIA = [
    ((0.023120, 0.099119, -0.021011), (0.062084, 0.064367, 0.030068)),
    ((0.010577, 0.147507, 0.006000), (0.017229, 0.000971, 0.018175)),
    ((0.067238, 0.000006, 0.008254), (0.011400, 0.038577, 0.030496)),
    ((0.190041, 0.000365, -0.043533), (0.005932, 0.008860, 0.004335)),
    ((0.060989, -0.058225, 0.010237), (0.001480, 0.001516, 0.001709)),
    ((0.000000, -0.045000, 0.000000), (0.000025, 0.000005, 0.000025)),
]

# Trong so Q, R cho Discrete LQI 1000 Hz (6 khop)
Q_DIAG = np.array([
    [16000.0, 160.0, 280000.0],
    [22000.0, 220.0, 360000.0],
    [22000.0, 220.0, 360000.0],
    [14000.0, 140.0, 220000.0],
    [14000.0, 140.0, 220000.0],
    [8000.0,  100.0, 100000.0],
], dtype=float)
R_VALS = np.array([0.008, 0.006, 0.006, 0.010, 0.010, 0.015], dtype=float)

# Bo quan sat Alpha-Beta cho 6 Encoder (khong IMU)
OBS_ALPHA = np.array([0.28, 0.30, 0.30, 0.28, 0.26, 0.16], dtype=float)
OBS_BETA = np.array([0.040, 0.045, 0.045, 0.040, 0.035, 0.014], dtype=float)

# Net chu mau trich tu d.xlsx (X_mm, Y_mm, Z_mm) dung khi khong co file Excel ngoai
FALLBACK_STROKE_MM = np.array([
    [384.5, -1.1, 16.0], [384.5, -1.1, 8.0], [384.5, -1.1, 0.0],
    [385.9, -4.8, 0.0], [387.3, -10.6, 0.0], [387.5, -13.6, 0.0],
    [385.6, -15.8, 0.0], [382.8, -16.7, 0.0], [380.2, -15.5, 0.0],
    [378.8, -12.5, 0.0], [379.6, -8.0, 0.0], [380.9, -2.1, 0.0],
    [381.5, 5.8, 0.0], [380.8, 13.7, 0.0], [378.6, 20.4, 0.0],
    [375.5, 24.2, 0.0], [372.2, 24.9, 0.0], [368.5, 22.6, 0.0],
    [366.7, 18.1, 0.0], [366.2, 9.1, 0.0], [367.9, -0.7, 0.0],
    [370.5, -8.3, 0.0], [374.3, -15.2, 0.0], [379.5, -18.0, 0.0],
    [385.5, -23.2, 0.0], [393.1, -25.0, 0.0], [403.1, -24.0, 0.0],
    [415.0, -24.3, 0.0], [426.9, -24.1, 0.0], [435.9, -23.3, 0.0],
    [439.4, -20.3, 0.0], [439.4, -20.3, 16.0],
], dtype=float)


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


def load_excel_stroke_mm(excel_path: Path | None) -> tuple[np.ndarray, str]:
    candidates: list[Path] = []
    if excel_path is not None:
        candidates.append(excel_path)
    candidates.extend([
        Path(r"E:\DATN\quỹ đạo sau khi ghép\d.xlsx"),
        Path(r"E:\DATN\quỹ đạo sau khi ghép\n.xlsx"),
        Path(r"E:\DATN\quỹ đạo sau khi ghép\k.xlsx"),
    ])
    for cand in candidates:
        if not cand.exists():
            continue
        try:
            pts = []
            with zipfile.ZipFile(cand, "r") as zf:
                sheet_name = next((n for n in zf.namelist() if n.startswith("xl/worksheets/sheet")), None)
                if sheet_name is None:
                    continue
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
            if len(pts) >= 10:
                arr = np.asarray(pts, dtype=float)
                if len(arr) > 90:
                    arr = arr[np.linspace(0, len(arr) - 1, 90).round().astype(int)]
                return arr, f"{cand.name} ({len(pts)} diem)"
        except Exception:
            continue
    return FALLBACK_STROKE_MM.copy(), "mau_d.xlsx (san)"


def resolve_params_file(base_dir: Path) -> Path:
    for name in ("thong_so_robot_ctay_rb_new5.json", "thong_so_vat_lieu_va_khoi_luong_ctay_rb_new5.json"):
        p = base_dir / name
        if p.exists():
            return p
    raise FileNotFoundError(f"Khong thay file thong_so_robot_ctay_rb_new5.json trong {base_dir}")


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

    mj = ET.Element("mujoco", {"model": "ctay_rb_new5_lqr_deg"})
    ET.SubElement(mj, "compiler", {"angle": "degree", "meshdir": str(meshes_dir.resolve())})
    ET.SubElement(mj, "option", {"gravity": "0 0 -9.81", "timestep": f"{TS:.6f}"})

    asset = ET.SubElement(mj, "asset")
    wb = ET.SubElement(mj, "worldbody")
    ET.SubElement(wb, "light", {"pos": "0.9 0.9 1.8", "dir": "-0.4 -0.4 -1", "diffuse": "0.9 0.9 0.9"})
    ET.SubElement(wb, "light", {"pos": "-0.8 -0.6 1.2", "dir": "0.4 0.3 -0.8", "diffuse": "0.45 0.45 0.5"})
    ET.SubElement(wb, "geom", {"name": "mat_ban", "type": "plane", "pos": "0 0 0", "size": "1.2 1.2 0.05", "rgba": "0.86 0.85 0.82 1"})
    ET.SubElement(wb, "geom", {
        "name": "giay_thu_phap", "type": "box", "pos": "0.405 0.0 0.002",
        "size": "0.09 0.08 0.002", "rgba": "0.98 0.96 0.90 1", "contype": "0", "conaffinity": "0",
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
        xml_path = Path(tmpdir) / "ctay_rb_new5_lqr_deg.xml"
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
    for _ in range(35):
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


def build_calligraphy_trajectory(model: mujoco.MjModel, tip_site_id: int, stroke_mm: np.ndarray) -> dict:
    data_ik = mujoco.MjData(model)
    data_ik.qpos[:6] = 0.0
    mujoco.mj_forward(model, data_ik)
    tip0 = data_ik.site_xpos[tip_site_id].copy()

    z_paper = max(0.015, float(tip0[2]) - 0.035)
    pts_m = stroke_mm * 0.001
    xy_center = 0.5 * (pts_m[:, :2].min(axis=0) + pts_m[:, :2].max(axis=0))
    pts_world = np.column_stack([
        tip0[0] - 0.02 + (pts_m[:, 0] - xy_center[0]),
        pts_m[:, 1] - xy_center[1],
        z_paper + pts_m[:, 2],
    ])

    q_waypoints = np.zeros((len(pts_world), 6), dtype=float)
    q_curr = np.zeros(6, dtype=float)
    for idx, pt in enumerate(pts_world):
        q_curr = solve_ik_point(model, data_ik, tip_site_id, pt, q_curr)
        q_waypoints[idx] = q_curr

    n_hold0, n_down, n_write, n_hold1, n_home = 1500, 1000, 5000, 2500, 2000
    n_total = n_hold0 + n_down + n_write + n_hold1 + n_home
    q_home = np.zeros(6, dtype=float)

    s_u = np.linspace(0.0, 1.0, n_write)
    s_smooth = 10.0 * s_u**3 - 15.0 * s_u**4 + 6.0 * s_u**5
    wp_idx = np.linspace(0.0, 1.0, len(q_waypoints))
    q_write = np.column_stack([np.interp(s_smooth, wp_idx, q_waypoints[:, j]) for j in range(6)])

    q_ref = np.vstack([
        np.repeat(q_home[None, :], n_hold0, axis=0),
        quintic_blend(q_home, q_waypoints[0], n_down),
        q_write,
        np.repeat(q_waypoints[-1][None, :], n_hold1, axis=0),
        quintic_blend(q_waypoints[-1], q_home, n_home),
    ])
    dq_ref = np.gradient(q_ref, TS, axis=0)
    ddq_ref = np.gradient(dq_ref, TS, axis=0)

    i_h1 = n_hold0 + n_down + n_write
    dq_ref[:n_hold0] = ddq_ref[:n_hold0] = 0.0
    dq_ref[i_h1:i_h1 + n_hold1] = ddq_ref[i_h1:i_h1 + n_hold1] = 0.0

    mode_hold = np.zeros(n_total, dtype=bool)
    mode_hold[:n_hold0] = True
    mode_hold[i_h1:i_h1 + n_hold1] = True
    mode_write = np.zeros(n_total, dtype=bool)
    mode_write[n_hold0 + n_down:i_h1] = True

    return {"q_ref": q_ref, "dq_ref": dq_ref, "ddq_ref": ddq_ref, "mode_hold": mode_hold, "mode_write": mode_write, "n_total": n_total}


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


def run_simulation(model: mujoco.MjModel, dyn_meta: dict, traj: dict, gains: np.ndarray, tip_site_id: int, use_lqr: bool, show_viewer: bool = False) -> dict:
    data = mujoco.MjData(model)
    data_ref = mujoco.MjData(model)
    joint_names = [f"joint_{i+1}" for i in range(6)]
    q_adr = np.array([model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in joint_names])
    d_adr = np.array([model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in joint_names])

    steps_per_rad = (MOTOR_STEPS_PER_REV * dyn_meta["gear_ratios"]) / (2.0 * math.pi)
    tau_lim = dyn_meta["tau_limit_nm"]
    n_total = traj["n_total"]

    z_int = np.zeros(6, dtype=float)
    q_hat = np.zeros(6, dtype=float)
    dq_hat = np.zeros(6, dtype=float)
    M_full = np.ascontiguousarray(np.zeros((model.nv, model.nv), dtype=np.float64))

    t_hist = np.zeros(n_total)
    q_ref_deg = np.zeros((n_total, 6))
    q_act_deg = np.zeros((n_total, 6))
    tau_hist = np.zeros((n_total, 6))
    tip_ref_mm = np.zeros((n_total, 3))
    tip_act_mm = np.zeros((n_total, 3))

    ui = {"manual_hold": False, "q_hold": np.zeros(6), "pulse_disturb": 0, "restart": False}

    def on_key(keycode: int) -> None:
        if keycode == ord(" "):
            ui["manual_hold"] = not ui["manual_hold"]
            ui["q_hold"] = data.qpos[q_adr].copy()
            g_str = ", ".join(f"J{i+1}={math.degrees(ui['q_hold'][i]):+.1f} deg" for i in range(6))
            print(f"[CHE DO] {'DUNG GIU DIEN (' + g_str + ')' if ui['manual_hold'] else 'TIEP TUC CHAY VIET CHU'}")
        elif keycode in (ord("D"), ord("d")):
            ui["pulse_disturb"] = 500
            print("[NHIEU] Day thu luc nhieu ngoai 0.5s...")
        elif keycode in (ord("R"), ord("r")):
            ui["restart"] = True

    viewer_ctx = None
    if show_viewer:
        print("-> Mo cua so 3D MuJoCo ([Space]: Dung giu dien | [D]: Day nhieu | [R]: Chay lai | Dong cua so de xem do thi)...")
        viewer_ctx = importlib.import_module("mujoco.viewer").launch_passive(model, data, key_callback=on_key)

    t0 = time.perf_counter()
    k = 0
    try:
        while True:
            if not show_viewer and k >= n_total:
                break
            if viewer_ctx is not None and not viewer_ctx.is_running():
                break
            if ui["restart"]:
                ui["restart"] = False
                k = 0
                t0 = time.perf_counter()

            idx = k % n_total
            t = k * TS
            if ui["manual_hold"]:
                q_d, dq_d, ddq_d = ui["q_hold"], np.zeros(6), np.zeros(6)
            else:
                q_d, dq_d, ddq_d = traj["q_ref"][idx], traj["dq_ref"][idx], traj["ddq_ref"][idx]

            data.qfrc_applied[:] = 0.0
            t_cyc = idx * TS
            if (8.2 <= t_cyc <= 8.7) or ui["pulse_disturb"] > 0:
                data.qfrc_applied[d_adr] = np.array([3.5, 11.0, 9.0, 2.0, 1.4, 0.12])
                if ui["pulse_disturb"] > 0:
                    ui["pulse_disturb"] -= 1

            mujoco.mj_forward(model, data)
            get_full_M(model, data, M_full)
            M6 = M_full[np.ix_(d_adr, d_adr)]
            bias6 = data.qfrc_bias[d_adr]

            # Doc 6 Encoder + bo quan sat Alpha-Beta (KHONG IMU)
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

            if k < n_total:
                t_hist[k] = t
                q_ref_deg[k] = np.rad2deg(q_d)
                q_act_deg[k] = np.rad2deg(data.qpos[q_adr])
                tau_hist[k] = tau_cmd
                tip_act_mm[k] = data.site_xpos[tip_site_id] * 1000.0
                data_ref.qpos[:6] = q_d
                mujoco.mj_forward(model, data_ref)
                tip_ref_mm[k] = data_ref.site_xpos[tip_site_id] * 1000.0

            if viewer_ctx is not None and (k % 16 == 0):
                viewer_ctx.sync()
                target_real = t0 + t
                now = time.perf_counter()
                if target_real > now:
                    time.sleep(target_real - now)
            k += 1
    finally:
        if viewer_ctx is not None:
            viewer_ctx.close()

    n = min(k, n_total)
    err_deg = q_ref_deg[:n] - q_act_deg[:n]
    tip_err_mm = np.linalg.norm(tip_ref_mm[:n] - tip_act_mm[:n], axis=1)
    m_hold, m_write = traj["mode_hold"][:n], traj["mode_write"][:n]
    m_move = ~m_hold
    return {
        "t": t_hist[:n], "q_ref_deg": q_ref_deg[:n], "q_act_deg": q_act_deg[:n],
        "tip_ref_mm": tip_ref_mm[:n], "tip_act_mm": tip_act_mm[:n], "mode_write": m_write,
        "rmse_move_deg": np.sqrt(np.mean(err_deg[m_move] ** 2, axis=0)) if np.any(m_move) else np.zeros(6),
        "rmse_hold_deg": np.sqrt(np.mean(err_deg[m_hold] ** 2, axis=0)) if np.any(m_hold) else np.zeros(6),
        "tip_rmse_write_mm": float(np.sqrt(np.mean(tip_err_mm[m_write] ** 2))) if np.any(m_write) else 0.0,
        "tip_max_write_mm": float(np.max(tip_err_mm[m_write])) if np.any(m_write) else 0.0,
        "tip_rmse_hold_mm": float(np.sqrt(np.mean(tip_err_mm[m_hold] ** 2))) if np.any(m_hold) else 0.0,
        "tau_max": np.max(np.abs(tau_hist[:n]), axis=0) if n > 0 else np.zeros(6),
        "tau_lim": tau_lim,
    }


def save_report_plot(res_lqr: dict, res_pd: dict, stroke_src: str, out_png: Path) -> None:
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        return

    fig = plt.figure(figsize=(14, 9.2))
    gs = fig.add_gridspec(3, 3, width_ratios=[1.1, 1.1, 1.0])
    fig.suptitle(
        f"ctay_rb_new 5 (18.16 kg, don vi: DO / mm, 6 Encoder, KHONG IMU, KHONG PHANH) | Net chu: {stroke_src}\n"
        f"Sai so dau but khi viet: LQR = {res_lqr['tip_rmse_write_mm']:.3f} mm vs PD = {res_pd['tip_rmse_write_mm']:.3f} mm | "
        f"Dung giu dien (nhieu 8.2-8.7s): LQR = {res_lqr['tip_rmse_hold_mm']:.3f} mm vs PD = {res_pd['tip_rmse_hold_mm']:.3f} mm",
        fontsize=10.0,
    )
    for i in range(6):
        ax = fig.add_subplot(gs[i // 2, i % 2])
        t = res_lqr["t"]
        ax.plot(t, res_lqr["q_ref_deg"][:, i], "k--", lw=1.1, label="Dat (deg)")
        ax.plot(t, res_pd["q_act_deg"][:, i], color="#d9534f", lw=1.0, alpha=0.85, label="PD thuong")
        ax.plot(t, res_lqr["q_act_deg"][:, i], color="#0275d8", lw=1.5, label="LQR/LQI 1kHz")
        ax.axvspan(0.0, 1.5, color="#5cb85c", alpha=0.10)
        ax.axvspan(7.5, 10.0, color="#5cb85c", alpha=0.10)
        ax.axvspan(8.2, 8.7, color="#f0ad4e", alpha=0.30)
        pct = 100.0 * res_lqr["tau_max"][i] / res_lqr["tau_lim"][i]
        ax.set_ylabel("Goc (deg)", fontsize=8.0)
        ax.set_title(f"J{i+1} | Chay:{res_lqr['rmse_move_deg'][i]:.3f} deg | Dung:{res_lqr['rmse_hold_deg'][i]:.3f} deg | Tai:{pct:.0f}%", fontsize=8.3)
        ax.grid(True, alpha=0.3)
        if i == 0:
            ax.legend(fontsize=7.5, loc="upper left")
        if i >= 4:
            ax.set_xlabel("Thoi gian (s) [Xanh: Dung co dien | Vang: Nhieu ngoai]")

    ax_xy = fig.add_subplot(gs[:, 2])
    mw = res_lqr["mode_write"]
    ax_xy.plot(res_lqr["tip_ref_mm"][mw, 0], res_lqr["tip_ref_mm"][mw, 1], "k--", lw=1.5, label="Net chu dat (Excel)")
    ax_xy.plot(res_pd["tip_act_mm"][mw, 0], res_pd["tip_act_mm"][mw, 1], color="#d9534f", lw=1.3, alpha=0.8, label="PD thuong")
    ax_xy.plot(res_lqr["tip_act_mm"][mw, 0], res_lqr["tip_act_mm"][mw, 1], color="#0275d8", lw=2.0, label="LQR/LQI 1kHz")
    ax_xy.set_title("Net chu dau but long (XY, mm)", fontsize=9.5)
    ax_xy.set_xlabel("X (mm)")
    ax_xy.set_ylabel("Y (mm)")
    ax_xy.axis("equal")
    ax_xy.grid(True, alpha=0.35)
    ax_xy.legend(fontsize=8.0)

    plt.tight_layout()
    plt.savefig(out_png, dpi=180)
    plt.close(fig)
    print(f"[DO THI] Da luu: {out_png}")
    try:
        os.startfile(str(out_png))
    except Exception:
        pass


def main() -> int:
    base_dir = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="Mo phong LQR/LQI 1kHz robot 6-DOF ctay_rb_new 5 (don vi: do)")
    parser.add_argument("--excel", type=Path, default=None, help="File .xlsx net chu thu phap (tuy chon)")
    parser.add_argument("--view", action="store_true", help="Mo cua so 3D MuJoCo")
    args = parser.parse_args()

    params = json.loads(resolve_params_file(base_dir).read_text(encoding="utf-8"))
    model, dyn_meta = build_real_mujoco_model(base_dir / "meshes_asm_new5", params)
    tip_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "brush_tip")

    stroke_mm, stroke_src = load_excel_stroke_mm(args.excel)
    traj = build_calligraphy_trajectory(model, tip_site_id, stroke_mm)
    gains = np.array([design_dlqi_axis(Q_DIAG[i], R_VALS[i]) for i in range(6)], dtype=float)

    out_h = base_dir / "stm32_lqr_ctay_rb_new5.h"
    export_stm32_header(gains, dyn_meta, out_h)

    print(f"[OK] Nap {dyn_meta['stl_count']} STL | {dyn_meta['total_mass_kg']:.4f} kg | Net chu: {stroke_src} | Don vi: DO (deg)")
    print(f"[STM32] Da xuat: {out_h.name}")

    res_pd = run_simulation(model, dyn_meta, traj, gains, tip_site_id, use_lqr=False, show_viewer=False)
    res_lqr = run_simulation(model, dyn_meta, traj, gains, tip_site_id, use_lqr=True, show_viewer=args.view)

    print("\n=== KET QUA LQR/LQI 1 kHz (DON VI: DO & mm | KHONG IMU, KHONG PHANH) ===")
    print(f"Dau but (Viet chu): LQR RMSE = {res_lqr['tip_rmse_write_mm']:.3f} mm (Max {res_lqr['tip_max_write_mm']:.3f} mm) | PD = {res_pd['tip_rmse_write_mm']:.3f} mm")
    print(f"Dau but (Dung giu dien + nhieu): LQR RMSE = {res_lqr['tip_rmse_hold_mm']:.3f} mm | PD = {res_pd['tip_rmse_hold_mm']:.3f} mm\n")
    print(f"{'Khop':<5} | {'LQR Chay':>11} | {'LQR Dung':>11} | {'PD Dung':>11} | {'Tau Max':>10} | {'% Tai':>7}")
    print("-" * 70)
    for i in range(6):
        pct = 100.0 * res_lqr["tau_max"][i] / dyn_meta["tau_limit_nm"][i]
        print(
            f"J{i+1:<4} | {res_lqr['rmse_move_deg'][i]:7.4f} deg | {res_lqr['rmse_hold_deg'][i]:7.4f} deg "
            f"| {res_pd['rmse_hold_deg'][i]:7.3f} deg | {res_lqr['tau_max'][i]:7.2f} Nm | {pct:6.1f}%"
        )

    save_report_plot(res_lqr, res_pd, stroke_src, base_dir / "ket_qua_mo_phong_lqr.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
