#!/usr/bin/env python3
"""
Hien thi va THAO TAC XOAY 6 KHOP TRUC TIEP con robot 6-DOF (mac dinh: ctay_rb_new 5)
tren MuJoCo tu cac file .STL xuat truc tiep tu Assembly (giu nguyen 100% toa do lap rap!).

Da dong bo 100% khoi luong, trong tam (COM) va mo-men quan tinh that cua 7 khau
(bao gom hop so, dong co, phanh tu va but long thu phap) tu SSOT CAD 3D.

Cach thao tac xoay khop trong cua so 3D MuJoCo:
  1. Keo 6 thanh truot (J1..J6) o bang ben phai -> muc "Control" (bam Shift+Tab neu bang dang an).
  2. Hoac dung ban phim:
       - Phim 1..6       : chon khop J1..J6
       - Phim Q / E      : xoay khop dang chon (-5 deg / +5 deg)
       - Phim [ / ]      : xoay tinh (-1 deg / +1 deg)
       - Phim R hoac 0   : dua tat ca 6 khop ve vi tri goc (0 deg)
       - Phim Space      : bat/tat che do tu dong xoay thu 6 khop

Chay voi mo hinh cua rieng ban:
  python dieu_khien_xoay_6_khop_mujoco.py --meshes <thu_muc_STL_cua_ban> [--config <cau_hinh.json>] [--gravity]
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


# Thong so vat ly 100% dong bo SSOT CAD 3D (thong_so_vat_ly_robot_3d_that_ssot.json):
# Base_Link: de_robot = 2.1282 kg | Tong toan robot + but long = 19.0394 kg
BASE_INERTIAL = {
    "mass_kg": 2.1282,
    "com_rel_m": (0.0, 0.009888, 0.0),
    "diaginertia": (0.007264, 0.014388, 0.007264),
}

# (joint_name, actuator_name, lo_rad, hi_rad, kp, damping, mass_kg, com_rel_m, diaginertia)
# Khoi luong da bao gom toan bo hop so (GT85C, SD64, CSF17, HS4, HS5), dong co va phanh tu tren tung khau.
# Link 6 = ga but (0.0083 kg) + but long thu phap (0.0220 kg) = 0.0303 kg.
JOINT_SPECS = [
    ("joint_1", "J1_De_Quay",  -2.967060, 2.967060, 120.0, 6.0, 7.6753, (0.023120,  0.099119, -0.021011), (0.062084, 0.064367, 0.030068)),
    ("joint_2", "J2_Vai",      -1.570796, 1.570796, 180.0, 8.0, 1.0473, (0.010577,  0.147507,  0.006000), (0.017229, 0.000971, 0.018175)),
    ("joint_3", "J3_Khuyu",    -1.570796, 1.570796, 150.0, 7.0, 4.7744, (0.067238,  0.000006,  0.008254), (0.011400, 0.038577, 0.030496)),
    ("joint_4", "J4_Xoay_Tay", -3.141593, 3.141593,  80.0, 4.0, 2.3153, (0.190041,  0.000365, -0.043533), (0.005932, 0.008860, 0.004335)),
    ("joint_5", "J5_Co_Tay",   -2.094395, 2.094395,  60.0, 3.0, 1.0686, (0.060989, -0.058225,  0.010237), (0.001480, 0.001516, 0.001709)),
    ("joint_6", "J6_Xoay_But", -6.283185, 6.283185,  30.0, 1.5, 0.0303, (0.000000, -0.045000,  0.000000), (0.000025, 0.000005, 0.000025)),
]


def stl_bounds_cad_m(stl_path: Path) -> tuple[float, np.ndarray, np.ndarray, np.ndarray]:
    """Tra ve (scale, min_m, max_m, center_m) trong he toa do CAD (Y-up, don vi met)."""
    raw = stl_path.read_bytes()
    if len(raw) > 84:
        n_tri = struct.unpack("<I", raw[80:84])[0]
        if 84 + n_tri * 50 == len(raw) and n_tri > 0:
            step = max(1, n_tri // 2000)
            pts = []
            for i in range(0, n_tri, step):
                off = 84 + i * 50 + 12
                v = struct.unpack("<9f", raw[off:off + 36])
                pts.append(v[0:3])
                pts.append(v[3:6])
                pts.append(v[6:9])
            arr = np.asarray(pts, dtype=float)
            max_abs = float(np.max(np.abs(arr)))
            sc = 0.001 if max_abs > 5.0 else 1.0
            arr = arr * sc
            bmin = arr.min(axis=0)
            bmax = arr.max(axis=0)
            return sc, bmin, bmax, 0.5 * (bmin + bmax)
    z = np.zeros(3, dtype=float)
    return 0.001, z, z, z


def pick_color(name: str) -> str:
    s = name.lower()
    if "but_long" in s:
        return "0.45 0.25 0.12 1"
    if "ga_but" in s or "khau_6" in s or "link_6" in s:
        return "0.92 0.45 0.15 1"
    if "khau_2" in s or "khau_4" in s or "link_2" in s or "link_4" in s:
        return "0.18 0.45 0.82 1"
    if "dong_co" in s or "dc_" in s or "hop_so" in s or "phanh" in s or "nema" in s:
        return "0.22 0.24 0.28 1"
    if "de" in s or "base" in s or "tam_duoi" in s:
        return "0.35 0.38 0.42 1"
    return "0.78 0.80 0.84 1"


def find_mesh_center(stl_info: dict[Path, tuple[float, np.ndarray, np.ndarray, np.ndarray]], keyword: str) -> np.ndarray | None:
    kw = keyword.lower()
    for p, (_, _, _, ctr) in stl_info.items():
        if kw in p.name.lower():
            return ctr.copy()
    return None


def detect_joint_pivots_and_axes(
    stl_info: dict[Path, tuple[float, np.ndarray, np.ndarray, np.ndarray]]
) -> tuple[list[np.ndarray], list[np.ndarray]]:
    """
    Tu dong xac dinh toa do tam 6 khop (P0..P6, don vi met, he CAD Y-up)
    va vector truc xoay (axis1..axis6) tu cac file STL thuc te trong thu muc meshes.
    """
    p0 = np.zeros(3, dtype=float)
    for p, (_, bmin, _, ctr) in stl_info.items():
        if "de_robot" in p.name.lower() or "base" in p.name.lower():
            p0 = np.array([ctr[0], bmin[1], ctr[2]], dtype=float)
            break

    p1 = p0 + np.array([0.0, 0.020, 0.0], dtype=float)

    c2 = find_mesh_center(stl_info, "khau_1_mat_bich_dc_60-2")
    if c2 is None:
        c2 = find_mesh_center(stl_info, "hop_so_khau_2")
    p2 = np.array([c2[0], c2[1], p0[2]], dtype=float) if c2 is not None else p0 + np.array([0.055, 0.131, 0.0])

    c3 = find_mesh_center(stl_info, "khau_3_mat_bich_dc_60")
    if c3 is None:
        c3 = find_mesh_center(stl_info, "hop_so_khau_3")
    p3 = np.array([c3[0], c3[1], p0[2]], dtype=float) if c3 is not None else p2 + np.array([0.032934, 0.328352, 0.0])

    c5 = find_mesh_center(stl_info, "hop_so_khau_5")
    p5 = np.array([c5[0], c5[1], p0[2]], dtype=float) if c5 is not None else p3 + np.array([0.347135, -0.112791, 0.0])

    v35 = np.array([p5[0] - p3[0], p5[1] - p3[1], 0.0], dtype=float)
    n35 = float(np.linalg.norm(v35))
    ax4 = v35 / n35 if n35 > 1e-4 else np.array([1.0, 0.0, 0.0], dtype=float)

    # P4: Chieu vuong goc tam hop so khop 4 len dung truc P3 -> P5 (sai so lech truc = 0.000 mm)
    c4 = find_mesh_center(stl_info, "hop_so_khau_4")
    if c4 is not None:
        p4_proj = p3 + float(np.dot(c4 - p3, ax4)) * ax4
        p4 = np.array([p4_proj[0], p4_proj[1], p0[2]], dtype=float)
    else:
        p4 = p3 + 0.52 * (p5 - p3)

    # P6: Lay theo tam than but long (sai so lech truc = 0.000 mm)
    c_but = find_mesh_center(stl_info, "but_long")
    c6 = find_mesh_center(stl_info, "khau_6_tool_ga_but")
    if c_but is not None:
        y6 = c6[1] if c6 is not None else c_but[1]
        p6 = np.array([c_but[0], y6, p0[2]], dtype=float)
    elif c6 is not None:
        p6 = np.array([p5[0], c6[1], p0[2]], dtype=float)
    else:
        p6 = p5 + np.array([0.0, -0.1456, 0.0])

    # Truc xoay 6 khop trong he CAD (Y-up -> khi xoay +90 deg X thanh MuJoCo Z-up)
    # J2, J3, J5 = [0, 0, +1] dong bo dung chieu duong quy uoc DH
    ax1 = np.array([0.0, 1.0, 0.0], dtype=float)
    ax2 = np.array([0.0, 0.0, 1.0], dtype=float)
    ax3 = np.array([0.0, 0.0, 1.0], dtype=float)
    ax5 = np.array([0.0, 0.0, 1.0], dtype=float)

    v56 = np.array([p6[0] - p5[0], p6[1] - p5[1], 0.0], dtype=float)
    n56 = float(np.linalg.norm(v56))
    if n56 > 1e-4:
        ax6_raw = v56 / n56
        ax6 = np.array([0.0, -1.0, 0.0], dtype=float) if abs(ax6_raw[1]) > 0.998 else ax6_raw
    else:
        ax6 = np.array([0.0, -1.0, 0.0], dtype=float)

    return [p0, p1, p2, p3, p4, p5, p6], [ax1, ax2, ax3, ax4, ax5, ax6]


def assign_stl_to_link(stl_path: Path, ctr: np.ndarray, pivots: list[np.ndarray]) -> int:
    """
    Gan tung chi tiet .STL vao dung khau 0..6 (0=base, 1..6=link_1..link_6).
    Ho tro ca bo ten ctay_rb_new 5 lan quy uoc ten chung (base, link_1..link_6, khau_1..khau_6).
    """
    s = stl_path.name.lower()
    p2, p3, p5 = pivots[2], pivots[3], pivots[5]

    if "de_robot" in s or "base" in s or "link_0" in s or "khau_0" in s:
        return 0
    if "but_long" in s or "ga_but" in s or "khau_6_tool" in s or "link_6" in s or "link6" in s:
        return 6
    if ("khau_5" in s and "hop_so_khau_5" not in s) or "link_5" in s or "link5" in s or "dc_khau_6" in s:
        return 5
    if "hop_so_khau_5" in s:
        return 4
    if ("khau_4" in s and "hop_so_khau_4" not in s and "khau_3" not in s) or "link_4" in s or "link4" in s:
        return 4
    if "dc_khau_3_4_5" in s:
        d_to_p5 = float(np.linalg.norm(ctr[:2] - p5[:2]))
        d_to_p3 = float(np.linalg.norm(ctr[:2] - p3[:2]))
        return 4 if d_to_p5 < 0.09 and d_to_p5 < d_to_p3 else 3
    if "phanh_tu_khau_3" in s:
        d_to_p2 = float(np.linalg.norm(ctr[:2] - p2[:2]))
        d_to_p3 = float(np.linalg.norm(ctr[:2] - p3[:2]))
        return 1 if d_to_p2 < d_to_p3 else 3
    if "hop_so_khau_4" in s or "hop_so_khau_3" in s or "khau_3" in s or "link_3" in s or "link3" in s:
        return 3
    if "khau_2_canh_tay_duoi" in s or "link_2" in s or "link2" in s:
        return 2
    if "khau_1" in s or "dc_khau_1" in s or "hop_so_khau_1" in s or "dc_khau_2" in s or "hop_so_khau_2" in s or "link_1" in s or "link1" in s:
        return 1
    return 1


def load_custom_config(config_path: Path | None) -> dict:
    if config_path is None or not config_path.exists():
        return {}
    return json.loads(config_path.read_text(encoding="utf-8"))


def build_interactive_mjcf(
    meshes_dir: Path,
    zup: bool = False,
    gravity_on: bool = False,
    custom_cfg: dict | None = None,
) -> tuple[ET.Element, dict[int, list[str]], list[np.ndarray], list[tuple]]:
    stls = sorted(
        p for p in meshes_dir.iterdir()
        if p.is_file() and p.suffix.lower() == ".stl" and p.stat().st_size > 84
    )
    if not stls:
        raise FileNotFoundError(f"Khong thay file .stl nao trong {meshes_dir}. Hay chay xuat_solidworks_tu_dong.py truoc.")

    cfg = custom_cfg or {}
    stl_info = {p: stl_bounds_cad_m(p) for p in stls}
    pivots, axes = detect_joint_pivots_and_axes(stl_info)

    # Cho phep nguoi dung ghi de tam khop (mm tuong doi so voi P0) va truc xoay bang file JSON
    if "pivots_rel_mm" in cfg and len(cfg["pivots_rel_mm"]) == 6:
        p0 = pivots[0]
        pivots = [p0] + [p0 + np.asarray(pt, dtype=float) * 0.001 for pt in cfg["pivots_rel_mm"]]
    if "axes_cad" in cfg and len(cfg["axes_cad"]) == 6:
        new_axes = []
        for ax in cfg["axes_cad"]:
            v = np.asarray(ax, dtype=float)
            n = float(np.linalg.norm(v))
            new_axes.append(v / n if n > 1e-6 else np.array([0.0, 0.0, 1.0]))
        axes = new_axes

    specs = [list(s) for s in JOINT_SPECS]
    if "masses_kg" in cfg and len(cfg["masses_kg"]) == 6:
        for i in range(6):
            specs[i][6] = max(0.005, float(cfg["masses_kg"][i]))

    grouped: dict[int, list[Path]] = {i: [] for i in range(7)}
    file_map_cfg = {k.lower(): int(v) for k, v in cfg.get("stl_to_link", {}).items()}
    for p in stls:
        if p.name.lower() in file_map_cfg:
            link_idx = max(0, min(6, file_map_cfg[p.name.lower()]))
        else:
            link_idx = assign_stl_to_link(p, stl_info[p][3], pivots)
        grouped[link_idx].append(p)

    root_quat = "1 0 0 0" if zup else "0.707107 0.707107 0 0"
    grav_str = "0 0 -9.81" if gravity_on else "0 0 0"

    mj = ET.Element("mujoco", {"model": "robot_6dof_interactive"})
    ET.SubElement(mj, "compiler", {"angle": "radian", "meshdir": str(meshes_dir.resolve())})
    ET.SubElement(mj, "option", {"gravity": grav_str, "timestep": "0.002"})

    asset = ET.SubElement(mj, "asset")
    wb = ET.SubElement(mj, "worldbody")
    ET.SubElement(wb, "light", {"pos": "0.9 0.9 1.8", "dir": "-0.4 -0.4 -1", "diffuse": "0.9 0.9 0.9"})
    ET.SubElement(wb, "light", {"pos": "-0.8 -0.6 1.2", "dir": "0.4 0.3 -0.8", "diffuse": "0.45 0.45 0.5"})
    ET.SubElement(wb, "geom", {
        "name": "mat_ban",
        "type": "plane",
        "pos": "0 0 0",
        "size": "1.2 1.2 0.05",
        "rgba": "0.90 0.90 0.88 1",
    })

    base_body = ET.SubElement(wb, "body", {
        "name": "base_link",
        "pos": "0 0 0",
        "quat": root_quat,
    })
    b_com = BASE_INERTIAL["com_rel_m"]
    b_diag = BASE_INERTIAL["diaginertia"]
    ET.SubElement(base_body, "inertial", {
        "pos": f"{b_com[0]:.6f} {b_com[1]:.6f} {b_com[2]:.6f}",
        "mass": f"{BASE_INERTIAL['mass_kg']:.4f}",
        "diaginertia": f"{b_diag[0]:.6f} {b_diag[1]:.6f} {b_diag[2]:.6f}",
    })

    bodies: list[ET.Element] = [base_body]
    parent_el = base_body
    for idx in range(6):
        jname, _, lo, hi, _, damp, mass_kg, com_m, diag_i = specs[idx]
        rel = pivots[idx + 1] - pivots[idx]
        ax = axes[idx]
        body_el = ET.SubElement(parent_el, "body", {
            "name": f"link_{idx + 1}",
            "pos": f"{rel[0]:.6f} {rel[1]:.6f} {rel[2]:.6f}",
            "quat": "1 0 0 0",
        })
        ET.SubElement(body_el, "inertial", {
            "pos": f"{com_m[0]:.6f} {com_m[1]:.6f} {com_m[2]:.6f}",
            "mass": f"{mass_kg:.4f}",
            "diaginertia": f"{diag_i[0]:.6f} {diag_i[1]:.6f} {diag_i[2]:.6f}",
        })
        ET.SubElement(body_el, "joint", {
            "name": jname,
            "type": "hinge",
            "pos": "0 0 0",
            "axis": f"{ax[0]:.6f} {ax[1]:.6f} {ax[2]:.6f}",
            "limited": "true",
            "range": f"{lo:.6f} {hi:.6f}",
            "damping": f"{damp:.2f}",
            "armature": "0.05",
        })
        ET.SubElement(body_el, "site", {
            "name": f"pivot_{idx + 1}",
            "pos": "0 0 0",
            "size": "0.007",
            "rgba": "0.95 0.25 0.20 0.85",
        })
        p_neg = -0.055 * ax
        p_pos = 0.055 * ax
        ET.SubElement(body_el, "site", {
            "name": f"axis_{idx + 1}",
            "type": "capsule",
            "fromto": f"{p_neg[0]:.6f} {p_neg[1]:.6f} {p_neg[2]:.6f} {p_pos[0]:.6f} {p_pos[1]:.6f} {p_pos[2]:.6f}",
            "size": "0.003",
            "rgba": "1.0 0.82 0.10 0.85",
        })
        bodies.append(body_el)
        parent_el = body_el

    mesh_counter = 0
    for link_idx in range(7):
        p_link = pivots[link_idx]
        body_el = bodies[link_idx]
        for stl_path in grouped[link_idx]:
            sc = stl_info[stl_path][0]
            mname = f"m_{mesh_counter}"
            ET.SubElement(asset, "mesh", {
                "name": mname,
                "file": stl_path.name,
                "scale": f"{sc} {sc} {sc}",
            })
            ET.SubElement(body_el, "geom", {
                "name": f"g_{mesh_counter}",
                "type": "mesh",
                "mesh": mname,
                "pos": f"{-p_link[0]:.6f} {-p_link[1]:.6f} {-p_link[2]:.6f}",
                "quat": "1 0 0 0",
                "rgba": pick_color(stl_path.stem),
                "contype": "0",
                "conaffinity": "0",
            })
            mesh_counter += 1

    act = ET.SubElement(mj, "actuator")
    for jname, act_name, lo, hi, kp, _, _, _, _ in specs:
        kp_eff = kp * 2.5 if gravity_on else kp
        ET.SubElement(act, "position", {
            "name": act_name,
            "joint": jname,
            "kp": f"{kp_eff:.1f}",
            "ctrllimited": "true",
            "ctrlrange": f"{lo:.6f} {hi:.6f}",
        })

    grouped_names = {k: [p.name for p in v] for k, v in grouped.items()}
    return mj, grouped_names, pivots, [tuple(s) for s in specs]


def main() -> int:
    parser = argparse.ArgumentParser(description="Mo phong va thao tac xoay 6 khop robot 6-DOF tren MuJoCo")
    parser.add_argument("--meshes", type=Path, default=Path(__file__).with_name("meshes_asm_new5"), help="Thu muc chua cac file .STL")
    parser.add_argument("--config", type=Path, default=None, help="File JSON cau hinh rieng cho mo hinh khac (tuy chon)")
    parser.add_argument("--zup", action="store_true", help="Giu nguyen Z-up (khong xoay +90 deg quanh X)")
    parser.add_argument("--gravity", action="store_true", help="Bat trong luc that 9.81 m/s^2 de kiem thu tai")
    args = parser.parse_args()

    custom_cfg = load_custom_config(args.config)
    try:
        mj, grouped_names, pivots, specs = build_interactive_mjcf(
            args.meshes, zup=args.zup, gravity_on=args.gravity, custom_cfg=custom_cfg
        )
    except FileNotFoundError as exc:
        print(f"[LOI] {exc}")
        return 1

    total_parts = sum(len(v) for v in grouped_names.values())
    total_mass = BASE_INERTIAL["mass_kg"] + sum(s[6] for s in specs)
    print(f"[OK] Da nap {total_parts} chi tiet .STL | Tong khoi luong = {total_mass:.4f} kg | Trong luc: {'BAT' if args.gravity else 'TAT'}")
    print(f"  - {'Base (co dinh)':22s}: {len(grouped_names[0]):2d} chi tiet | {BASE_INERTIAL['mass_kg']:.4f} kg")
    for idx in range(6):
        label = f"Link {idx + 1} ({specs[idx][1]})"
        print(f"  - {label:22s}: {len(grouped_names[idx + 1]):2d} chi tiet | {specs[idx][6]:.4f} kg")

    print("\n=== HUONG DAN THAO TAC XOAY 6 KHOP ===")
    print("  1. Keo 6 thanh truot J1..J6 trong bang ben phai -> muc 'Control' (bam Shift+Tab neu bang an).")
    print("  2. Ban phim: [1..6] chon khop | [Q/E] xoay +-5 deg | [[/]] xoay +-1 deg | [R/0] ve goc | [Space] tu dong xoay thu.")

    with tempfile.TemporaryDirectory() as tmpdir:
        xml_path = Path(tmpdir) / "robot_6dof_interactive.xml"
        ET.ElementTree(mj).write(xml_path, encoding="utf-8")
        model = mujoco.MjModel.from_xml_path(str(xml_path))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)

        state = {"selected": 0, "demo": False, "t_demo": 0.0}

        def on_key(keycode: int) -> None:
            if 49 <= keycode <= 54:
                state["selected"] = keycode - 49
                j = state["selected"]
                print(f"[CHON KHOP] J{j + 1} ({specs[j][1]}) | goc hien tai = {math.degrees(data.ctrl[j]):+.1f} deg")
            elif keycode in (ord("Q"), ord("q")):
                j = state["selected"]
                state["demo"] = False
                lo, hi = specs[j][2], specs[j][3]
                data.ctrl[j] = float(np.clip(data.ctrl[j] - math.radians(5.0), lo, hi))
                print(f"[XOAY] J{j + 1} -> {math.degrees(data.ctrl[j]):+.1f} deg")
            elif keycode in (ord("E"), ord("e")):
                j = state["selected"]
                state["demo"] = False
                lo, hi = specs[j][2], specs[j][3]
                data.ctrl[j] = float(np.clip(data.ctrl[j] + math.radians(5.0), lo, hi))
                print(f"[XOAY] J{j + 1} -> {math.degrees(data.ctrl[j]):+.1f} deg")
            elif keycode == ord("["):
                j = state["selected"]
                state["demo"] = False
                lo, hi = specs[j][2], specs[j][3]
                data.ctrl[j] = float(np.clip(data.ctrl[j] - math.radians(1.0), lo, hi))
            elif keycode == ord("]"):
                j = state["selected"]
                state["demo"] = False
                lo, hi = specs[j][2], specs[j][3]
                data.ctrl[j] = float(np.clip(data.ctrl[j] + math.radians(1.0), lo, hi))
            elif keycode in (ord("R"), ord("r"), ord("0")):
                state["demo"] = False
                data.ctrl[:6] = 0.0
                print("[RESET] Da dua ca 6 khop ve vi tri goc (0 deg).")
            elif keycode == ord(" "):
                state["demo"] = not state["demo"]
                print(f"[DEMO] Che do tu dong xoay thu: {'BAT' if state['demo'] else 'TAT'}")

        viewer_mod = importlib.import_module("mujoco.viewer")
        with viewer_mod.launch_passive(model, data, key_callback=on_key) as viewer:
            dt_step = model.opt.timestep
            while viewer.is_running():
                t_start = time.perf_counter()
                if state["demo"]:
                    state["t_demo"] += 0.016
                    t = state["t_demo"]
                    amps = [0.6, 0.35, 0.35, 0.7, 0.5, 1.2]
                    freqs = [0.35, 0.25, 0.30, 0.45, 0.40, 0.60]
                    for j in range(6):
                        lo, hi = specs[j][2], specs[j][3]
                        data.ctrl[j] = float(np.clip(amps[j] * math.sin(2.0 * math.pi * freqs[j] * t), lo, hi))

                for _ in range(8):
                    mujoco.mj_step(model, data)

                viewer.sync()
                elapsed = time.perf_counter() - t_start
                sleep_s = 8 * dt_step - elapsed
                if sleep_s > 0:
                    time.sleep(sleep_s)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
