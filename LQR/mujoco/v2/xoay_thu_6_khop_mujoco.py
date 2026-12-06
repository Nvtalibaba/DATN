#!/usr/bin/env python3
"""
XOAY THU 6 KHOP ROBOT ctay_rb_new 5 TREN MUJOCO - 100% DON VI DO (deg)
  - 6 thanh truot Control trong MuJoCo hien thi truc tiep GOC THEO DO (deg)
  - Dong bo 29 file .STL that (meshes_asm_new5) & khoi luong 18.1631 kg (thong_so_robot_ctay_rb_new5.json)

Phim tat:
  [1..6] : Chon khop J1..J6
  [Q/E]  : Xoay khop dang chon -5 deg / +5 deg
  [[/]]  : Xoay tinh -1 deg / +1 deg
  [R/0]  : Dua ca 6 khop ve 0 deg
"""

from __future__ import annotations

import argparse
import importlib
import json
import math
import struct
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

try:
    import mujoco
except ImportError as exc:
    raise SystemExit("Thieu mujoco. Chay: pip install mujoco numpy") from exc


RAD_TO_DEG = 180.0 / math.pi  # gear = 57.2957795 -> thanh truot MuJoCo tinh bang DO (deg)

# (ten_khop, ten_thanh_truot, min_deg, max_deg, kp_eff_nm_rad, com_m, diaginertia)
JOINT_SPECS = [
    ("joint_1", "J1_De_Quay_deg", -170.0, 170.0, 150.0, (0.023120, 0.099119, -0.021011), (0.062084, 0.064367, 0.030068)),
    ("joint_2", "J2_Vai_deg",      -90.0,  90.0, 280.0, (0.010577, 0.147507,  0.006000), (0.017229, 0.000971, 0.018175)),
    ("joint_3", "J3_Khuyu_deg",    -90.0,  90.0, 220.0, (0.067238, 0.000006,  0.008254), (0.011400, 0.038577, 0.030496)),
    ("joint_4", "J4_Xoay_Tay_deg",-180.0, 180.0,  90.0, (0.190041, 0.000365, -0.043533), (0.005932, 0.008860, 0.004335)),
    ("joint_5", "J5_Co_Tay_deg",  -120.0, 120.0,  70.0, (0.060989,-0.058225,  0.010237), (0.001480, 0.001516, 0.001709)),
    ("joint_6", "J6_Xoay_But_deg",-360.0, 360.0,  15.0, (0.000000,-0.045000,  0.000000), (0.000025, 0.000005, 0.000025)),
]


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


def resolve_params_file(base_dir: Path) -> Path:
    for name in ("thong_so_robot_ctay_rb_new5.json", "thong_so_vat_lieu_va_khoi_luong_ctay_rb_new5.json"):
        p = base_dir / name
        if p.exists():
            return p
    raise FileNotFoundError(f"Khong thay file thong_so_robot_ctay_rb_new5.json trong {base_dir}")


def build_mjcf(meshes_dir: Path, params: dict, gravity_on: bool) -> tuple[ET.Element, int, float]:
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

    mj = ET.Element("mujoco", {"model": "ctay_rb_new5_xoay_6_khop_deg"})
    ET.SubElement(mj, "compiler", {"angle": "degree", "meshdir": str(meshes_dir.resolve())})
    ET.SubElement(mj, "option", {"gravity": "0 0 -9.81" if gravity_on else "0 0 0", "timestep": "0.002"})

    asset = ET.SubElement(mj, "asset")
    wb = ET.SubElement(mj, "worldbody")
    ET.SubElement(wb, "light", {"pos": "0.9 0.9 1.8", "dir": "-0.4 -0.4 -1", "diffuse": "0.9 0.9 0.9"})
    ET.SubElement(wb, "light", {"pos": "-0.8 -0.6 1.2", "dir": "0.4 0.3 -0.8", "diffuse": "0.45 0.45 0.5"})
    ET.SubElement(wb, "geom", {"name": "mat_ban", "type": "plane", "pos": "0 0 0", "size": "1.2 1.2 0.05", "rgba": "0.90 0.90 0.88 1"})

    base_body = ET.SubElement(wb, "body", {"name": "base_link", "pos": "0 0 0", "quat": "0.707107 0.707107 0 0"})
    ET.SubElement(base_body, "inertial", {
        "pos": "0 0.006 0", "mass": f"{float(links_cfg[0]['total_mass_kg']):.4f}", "diaginertia": "0.0050 0.0095 0.0050",
    })

    bodies = [base_body]
    parent_el = base_body
    for i, (jname, _, lo_deg, hi_deg, _, com_m, diag_i) in enumerate(JOINT_SPECS):
        rel = pivots[i + 1] - pivots[i]
        ax = axes[i]
        b_el = ET.SubElement(parent_el, "body", {"name": f"link_{i+1}", "pos": f"{rel[0]:.6f} {rel[1]:.6f} {rel[2]:.6f}", "quat": "1 0 0 0"})
        ET.SubElement(b_el, "inertial", {
            "pos": f"{com_m[0]:.6f} {com_m[1]:.6f} {com_m[2]:.6f}",
            "mass": f"{float(links_cfg[i + 1]['total_mass_kg']):.4f}",
            "diaginertia": f"{diag_i[0]:.6f} {diag_i[1]:.6f} {diag_i[2]:.6f}",
        })
        ET.SubElement(b_el, "joint", {
            "name": jname, "type": "hinge", "pos": "0 0 0",
            "axis": f"{ax[0]:.6f} {ax[1]:.6f} {ax[2]:.6f}",
            "limited": "true", "range": f"{lo_deg:.1f} {hi_deg:.1f}",
            "damping": f"{max(2.0, float(jdyn[i]['damping_nms_rad'])):.2f}",
            "armature": f"{max(0.02, float(jdyn[i]['armature_kgm2'])):.4f}",
        })
        p_neg, p_pos = -0.055 * ax, 0.055 * ax
        ET.SubElement(b_el, "site", {
            "name": f"axis_{i+1}", "type": "capsule",
            "fromto": f"{p_neg[0]:.6f} {p_neg[1]:.6f} {p_neg[2]:.6f} {p_pos[0]:.6f} {p_pos[1]:.6f} {p_pos[2]:.6f}",
            "size": "0.003", "rgba": "1.0 0.82 0.10 0.85",
        })
        bodies.append(b_el)
        parent_el = b_el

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

    # Actuator vi tri dung gear = 180/pi de 6 thanh truot Control hien thi truc tiep bang DO (deg)
    act = ET.SubElement(mj, "actuator")
    for jname, act_name, lo_deg, hi_deg, kp_eff, _, _ in JOINT_SPECS:
        kp_scaled = (kp_eff * (2.5 if gravity_on else 1.0)) / (RAD_TO_DEG * RAD_TO_DEG)
        ET.SubElement(act, "position", {
            "name": act_name, "joint": jname,
            "gear": f"{RAD_TO_DEG:.10f}",
            "kp": f"{kp_scaled:.6f}",
            "ctrllimited": "true", "ctrlrange": f"{lo_deg:.1f} {hi_deg:.1f}",
        })

    return mj, mc, float(params["metadata"]["total_robot_mass_kg"])


def main() -> int:
    base_dir = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="Xoay thu 6 khop robot ctay_rb_new 5 tren MuJoCo (don vi: do)")
    parser.add_argument("--gravity", action="store_true", help="Bat trong luc that 9.81 m/s^2")
    args = parser.parse_args()

    params = json.loads(resolve_params_file(base_dir).read_text(encoding="utf-8"))
    mj, mc, total_mass = build_mjcf(base_dir / "meshes_asm_new5", params, gravity_on=args.gravity)
    print(f"[OK] Nap {mc} STL | {total_mass:.4f} kg | Don vi thanh truot: DO (deg) | Trong luc: {'BAT' if args.gravity else 'TAT'}")
    print("Phim tat: [1..6] chon khop | [Q/E] +-5 deg | [[/]] +-1 deg | [R/0] ve 0 deg")

    with tempfile.TemporaryDirectory() as tmpdir:
        xml_path = Path(tmpdir) / "ctay_rb_new5_xoay_deg.xml"
        ET.ElementTree(mj).write(xml_path, encoding="utf-8")
        model = mujoco.MjModel.from_xml_path(str(xml_path))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)

        state = {"selected": 0}

        def step_joint(delta_deg: float) -> None:
            j = state["selected"]
            _, name, lo_deg, hi_deg, _, _, _ = JOINT_SPECS[j]
            data.ctrl[j] = float(np.clip(data.ctrl[j] + delta_deg, lo_deg, hi_deg))
            print(f"[XOAY] {name} = {data.ctrl[j]:+.1f} deg")

        def on_key(keycode: int) -> None:
            if 49 <= keycode <= 54:
                state["selected"] = keycode - 49
                j = state["selected"]
                print(f"[CHON] {JOINT_SPECS[j][1]} = {data.ctrl[j]:+.1f} deg")
            elif keycode in (ord("Q"), ord("q")):
                step_joint(-5.0)
            elif keycode in (ord("E"), ord("e")):
                step_joint(+5.0)
            elif keycode == ord("["):
                step_joint(-1.0)
            elif keycode == ord("]"):
                step_joint(+1.0)
            elif keycode in (ord("R"), ord("r"), ord("0")):
                data.ctrl[:6] = 0.0
                print("[RESET] Ca 6 khop ve 0.0 deg")

        with importlib.import_module("mujoco.viewer").launch_passive(model, data, key_callback=on_key) as viewer:
            dt = model.opt.timestep
            while viewer.is_running():
                t_start = time.perf_counter()
                for _ in range(8):
                    mujoco.mj_step(model, data)
                viewer.sync()
                sleep_s = 8 * dt - (time.perf_counter() - t_start)
                if sleep_s > 0:
                    time.sleep(sleep_s)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
