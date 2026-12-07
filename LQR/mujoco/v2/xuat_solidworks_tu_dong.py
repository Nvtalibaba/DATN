#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
FILE CHINH 1: XUAT TU DONG TU SOLIDWORKS (.SLDASM) -> .STL + .STEP + BANG DH (a, d) + THONG SO 3D MOI
=====================================================================================================
Chuc nang:
  1. Tu dong xoa cac file .bat / .py cu bi du thua trong thu muc.
  2. Ket noi truc tiep cua so SolidWorks dang mo ban ve .SLDASM (hoac hop thoai chon file .SLDASM):
     - Bat Binary STL, don vi mm, do min Fine, GIU NGUYEN HE TOA DO LAP RAP (DontTranslateToPositive=True),
       TACH RIENG TUNG FILE .STL (ComponentsIntoOneFile=False).
     - Xuat toan bo .STL vao meshes_asm_new5/ + xuat file khoi dac robot_6dof_new.STEP.
  3. Tu dong do truc quay 6 khop, tam khop 3D, dau but TCP va TRICH XUAT BANG THONG SO DH (a, d, alpha)
     truc tiep tu hinh hoc 3D moi xuat (khong dung so cu gan cung!).
  4. Tinh chinh xac the tich, khoi luong, trong tam 3D va ma tran quan tinh 3x3 tu luoi 3D moi,
     ghi ra thong_so_robot_ctay_rb_new5.json va bang_dh_tu_3d.csv.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import struct
import subprocess
import sys
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

# Danh sach file cu du thua can xoa sach khoi thu muc lam viec
LEGACY_REDUNDANT_FILES = [
    "CHAY_MO_PHONG_LQR.bat",
    "CHAY_MO_PHONG_LQR_CHUAN.bat",
    "CHAY_MO_PHONG_LQR_PRO.bat",
    "CHAY_UNG_DUNG_LQR.bat",
    "CHAY_XOAY_THU_6_KHOP.bat",
    "XUAT_SOLIDWORKS_TU_DONG.bat",
    "mo_phong_lqr_robot_6dof.py",
    "mo_phong_lqr_thu_phap_chuan.py",
    "mo_phong_lqr_thu_phap_pro.py",
    "ung_dung_mo_phong_lqr_6dof.py",
    "xoay_thu_6_khop_mujoco.py",
    "HUONG_DAN_SU_DUNG.md.docx",
    "GOI_3D_MOI_LEN_DRIVE_COLAB.zip",
]

ALUMINUM_DENSITY_KG_M3 = 2700.0

PURCHASED_CATALOG: List[Tuple[str, float, str]] = [
    ("gt85",          1.1000, "Hợp kim thép & vỏ nhôm (Li-Ming GT85C, 1:18)"),
    ("hop_so_khau_1", 1.1000, "Hợp kim thép & vỏ nhôm (Li-Ming GT85C, 1:18)"),
    ("sd64",          1.9000, "Thép hợp kim tôi thấm cacbon (ServoBox SD64, 1:70)"),
    ("hop_so_khau_2", 1.9000, "Thép hợp kim tôi thấm cacbon (ServoBox SD64, 1:70)"),
    ("csf17",         0.6800, "Thép đàn hồi đặc chủng (Harmonic Drive CSF-17-100-2UH, 1:100)"),
    ("csf-17",        0.6800, "Thép đàn hồi đặc chủng (Harmonic Drive CSF-17-100-2UH, 1:100)"),
    ("hop_so_khau_3", 0.6800, "Thép đàn hồi đặc chủng (Harmonic Drive CSF-17-100-2UH, 1:100)"),
    ("hop_so_khau_4", 0.7000, "Thép hợp kim (Harmonic Planetary HPG-14A-11, 1:33)"),
    ("hpg-14a-11",    0.7000, "Thép hợp kim (Harmonic Planetary HPG-14A-11, 1:33)"),
    ("hop_so_khau_5", 0.8000, "Thép hợp kim (Harmonic Planetary HPG-14A-21, 1:21)"),
    ("hpg-14a-21",    0.8000, "Thép hợp kim (Harmonic Planetary HPG-14A-21, 1:21)"),
    ("yk257ec80",     1.1500, "Thép từ & dây đồng (Yako YK257EC80E1, 1000 PPR)"),
    ("dc_khau_1",     1.1500, "Thép từ & dây đồng (Yako YK257EC80E1, 1000 PPR)"),
    ("60am30",        1.6000, "Thép từ & dây đồng (60AM30ED, 1000 PPR)"),
    ("dc_khau_2",     1.6000, "Thép từ & dây đồng (60AM30ED, 1000 PPR)"),
    ("57j1880",       1.1000, "Thép từ & dây đồng (Leadshine 57J1880EC-1000, 1000 PPR)"),
    ("dc_khau_3",     1.1000, "Thép từ & dây đồng (Leadshine 57J1880EC-1000, 1000 PPR)"),
    ("dc_khau_4",     1.1000, "Thép từ & dây đồng (Leadshine 57J1880EC-1000, 1000 PPR)"),
    ("dc_khau_5",     1.1000, "Thép từ & dây đồng (Leadshine 57J1880EC-1000, 1000 PPR)"),
    ("yk257ec56",     0.7200, "Thép từ & dây đồng (Yako YK257EC56E1, 1:1, 1000 PPR)"),
    ("dc_khau_6",     0.7200, "Thép từ & dây đồng (Yako YK257EC56E1, 1:1, 1000 PPR)"),
    ("phanh_tu",      0.4000, "Thép từ & cuộn hút 24VDC (Phanh điện từ thường đóng)"),
    ("but_long",      0.0220, "Gỗ/tre + đầu lông mềm thư pháp"),
]

JOINT_ACTUATION_SPECS = [
    {"joint": "J1", "gear_ratio": 18.0,  "armature_kgm2": 0.018050, "damping_nms_rad": 1.850, "frictionloss_nm": 0.480, "tau_limit_nm": 22.50, "limit_deg": [-170.0, 170.0]},
    {"joint": "J2", "gear_ratio": 70.0,  "armature_kgm2": 0.346920, "damping_nms_rad": 4.200, "frictionloss_nm": 1.850, "tau_limit_nm": 128.0, "limit_deg": [ -90.0,  90.0]},
    {"joint": "J3", "gear_ratio": 100.0, "armature_kgm2": 0.597000, "damping_nms_rad": 3.100, "frictionloss_nm": 1.420, "tau_limit_nm": 110.0, "limit_deg": [ -90.0,  90.0]},
    {"joint": "J4", "gear_ratio": 33.0,  "armature_kgm2": 0.056628, "damping_nms_rad": 0.680, "frictionloss_nm": 0.360, "tau_limit_nm": 41.50, "limit_deg": [-180.0, 180.0]},
    {"joint": "J5", "gear_ratio": 21.0,  "armature_kgm2": 0.022932, "damping_nms_rad": 0.320, "frictionloss_nm": 0.240, "tau_limit_nm": 26.50, "limit_deg": [-120.0, 120.0]},
    {"joint": "J6", "gear_ratio": 1.0,   "armature_kgm2": 0.000028, "damping_nms_rad": 0.015, "frictionloss_nm": 0.012, "tau_limit_nm": 0.85,  "limit_deg": [-360.0, 360.0]},
]

LINK_NAMES = {
    0: "Base (Link 0 - De co dinh)",
    1: "Link 1 (Khop J1 - De quay)",
    2: "Link 2 (Khop J2 - Vai)",
    3: "Link 3 (Khop J3 - Khuyu)",
    4: "Link 4 (Khop J4 - Xoay cang tay)",
    5: "Link 5 (Khop J5 - Co tay)",
    6: "Link 6 (Khop J6 - Dau kep & But long)",
}


def cleanup_redundant_files(base_dir: Path) -> List[str]:
    removed = []
    for fname in LEGACY_REDUNDANT_FILES:
        p = base_dir / fname
        if p.exists() and p.is_file():
            try:
                p.unlink()
                removed.append(fname)
            except Exception:
                pass
    return removed


def classify_part_to_link(stl_name: str) -> int:
    s = stl_name.lower()
    if "de_robot" in s or "khau_0" in s or "base" in s:
        return 0
    if any(k in s for k in ("dc_khau_6", "yk257ec56", "khau_5_")):
        return 5
    if any(k in s for k in ("but_long", "khau_6_", "ga_but", "tool")):
        return 6
    if any(k in s for k in ("dc_khau_3_4_5_57j1880ec-3", "dc_khau_5", "hop_so_khau_5", "hpg-14a-21", "khau_4_")):
        return 4
    if any(k in s for k in (
        "dc_khau_3_4_5_57j1880ec-1",
        "dc_khau_3_4_5_57j1880ec-2",
        "hop_so_khau_3",
        "csf17",
        "csf-17",
        "hop_so_khau_4",
        "hpg-14a-11",
        "phanh_tu_khau_3-1",
        "khau_3_",
    )):
        return 3
    if "khau_2_canh_tay" in s or ("khau_2" in s and "hop_so" not in s and "dc_" not in s):
        return 2
    return 1


def identify_material_and_mass(
    stl_name: str,
    volume_m3: float,
    sw_comp_masses: Optional[Dict[str, Tuple[float, str]]] = None,
) -> dict:
    stem = stl_name.split(" - ")[-1].lower().strip()
    # Chi tiet gia cong co khi khau_ / de_: neu SolidWorks co gan vat lieu thuc te (khac 1000 kg/m3 mac dinh) thi lay tu SolidWorks, con khong tinh theo Nhom 6061-T6 (2700 kg/m3)
    if stem.startswith(("khau_", "de_")):
        if sw_comp_masses:
            for comp_k, (sw_m, sw_mat) in sw_comp_masses.items():
                if comp_k in stem and sw_m > 1e-5 and volume_m3 > 1e-9:
                    rho = sw_m / volume_m3
                    if abs(rho - 1000.0) > 80.0 and 500.0 <= rho <= 9000.0:
                        is_al = (2500.0 <= rho <= 2900.0) or ("6061" in sw_mat.lower()) or ("alumin" in sw_mat.lower())
                        return {
                            "material": sw_mat if sw_mat else ("Nhôm 6061-T6" if is_al else f"Vật liệu SolidWorks ({rho:.0f} kg/m3)"),
                            "is_aluminum": is_al,
                            "mass_kg": round(float(volume_m3 * rho), 6),
                            "density_kg_m3": round(float(rho), 1),
                        }
        mass_al = float(volume_m3 * ALUMINUM_DENSITY_KG_M3)
        return {
            "material": "Nhôm 6061-T6",
            "is_aluminum": True,
            "mass_kg": round(mass_al, 6),
            "density_kg_m3": ALUMINUM_DENSITY_KG_M3,
        }

    for kw, fixed_mass, mat_desc in PURCHASED_CATALOG:
        if kw in stem:
            return {
                "material": mat_desc,
                "is_aluminum": False,
                "mass_kg": float(fixed_mass),
            }

    if sw_comp_masses:
        for comp_k, (sw_m, sw_mat) in sw_comp_masses.items():
            if comp_k in stem and sw_m > 1e-5 and volume_m3 > 1e-9:
                rho = sw_m / volume_m3
                if abs(rho - 1000.0) > 80.0 and 500.0 <= rho <= 9000.0:
                    return {
                        "material": sw_mat if sw_mat else f"Vật liệu SolidWorks ({rho:.0f} kg/m3)",
                        "is_aluminum": 2500.0 <= rho <= 2900.0,
                        "mass_kg": round(float(sw_m), 6),
                    }

    mass_al = float(volume_m3 * ALUMINUM_DENSITY_KG_M3)
    return {
        "material": "Nhôm 6061-T6",
        "is_aluminum": True,
        "mass_kg": round(mass_al, 6),
        "density_kg_m3": ALUMINUM_DENSITY_KG_M3,
    }


def load_stl_triangles_mm(stl_path: Path) -> np.ndarray:
    raw = stl_path.read_bytes()
    if len(raw) > 84:
        n_tri = struct.unpack("<I", raw[80:84])[0]
        if 84 + n_tri * 50 == len(raw) and n_tri > 0:
            dt = np.dtype([("norm", "<3f4"), ("v", "<9f4"), ("attr", "<u2")])
            arr = np.frombuffer(raw, dtype=dt, offset=84, count=n_tri)
            v = arr["v"].reshape(n_tri, 3, 3).astype(np.float64)
            if float(np.max(np.abs(v))) < 5.0:
                v *= 1000.0
            return v

    verts = []
    for line in raw.decode("utf-8", errors="ignore").splitlines():
        ls = line.strip()
        if ls.lower().startswith("vertex"):
            parts = ls.split()
            if len(parts) >= 4:
                verts.append([float(parts[1]), float(parts[2]), float(parts[3])])
    v = np.asarray(verts, dtype=np.float64).reshape(-1, 3, 3)
    if len(v) > 0 and float(np.max(np.abs(v))) < 5.0:
        v *= 1000.0
    return v


def compute_polyhedral_properties_m(tris_mm: np.ndarray) -> Tuple[float, np.ndarray, np.ndarray]:
    v = tris_mm * 0.001
    v0, v1, v2 = v[:, 0], v[:, 1], v[:, 2]
    cross_12 = np.cross(v1, v2)
    det6 = np.einsum("ij,ij->i", v0, cross_12)
    vol6 = float(np.sum(det6))
    if abs(vol6) < 1e-14:
        pts = v.reshape(-1, 3)
        com = pts.mean(axis=0)
        bspan = np.maximum(pts.max(axis=0) - pts.min(axis=0), 1e-3)
        vol_est = float(np.prod(bspan)) * 0.35
        cov = np.diag((bspan ** 2) / 12.0) * vol_est
        return vol_est, com, cov

    if vol6 < 0.0:
        v1, v2 = v2, v1
        det6 = -det6
        vol6 = -vol6

    vol = vol6 / 6.0
    com = np.sum((v0 + v1 + v2) * det6[:, None], axis=0) / (4.0 * vol6)
    s = v0 + v1 + v2
    cov_origin = (
        np.einsum("k,ki,kj->ij", det6, v0, v0)
        + np.einsum("k,ki,kj->ij", det6, v1, v1)
        + np.einsum("k,ki,kj->ij", det6, v2, v2)
        + np.einsum("k,ki,kj->ij", det6, s, s)
    ) / 120.0
    cov_com = cov_origin - vol * np.outer(com, com)
    return vol, com, cov_com


def detect_cylinders_in_tris_mm(tris_mm: np.ndarray) -> list:
    """Do tu dong cac mat tru dong tam (lo truc, go dinh vi hop so, truc quay) truc tiep tren luoi 3D."""
    if len(tris_mm) < 12:
        return []
    e1 = tris_mm[:, 1] - tris_mm[:, 0]
    e2 = tris_mm[:, 2] - tris_mm[:, 0]
    cr = np.cross(e1, e2)
    area = 0.5 * np.linalg.norm(cr, axis=1)
    valid = area > 1e-5
    v = tris_mm[valid]
    cr = cr[valid]
    area = area[valid]
    nrm = cr / (2.0 * area[:, None])
    n_tri = len(v)
    if n_tri < 12:
        return []

    vq = np.round(v * 1000.0).astype(np.int64)
    v_flat = np.ascontiguousarray(vq.reshape(-1, 3))
    _, inv = np.unique(v_flat.view([("x", "<i8"), ("y", "<i8"), ("z", "<i8")]), return_inverse=True)
    tri_vid = inv.reshape(n_tri, 3)

    pairs = [(0, 1, 2), (1, 2, 0), (2, 0, 1)]
    he_v1, he_v2, he_tri, he_opp, he_va = [], [], [], [], []
    for a, b, opp in pairs:
        va, vb = tri_vid[:, a], tri_vid[:, b]
        he_v1.append(np.minimum(va, vb))
        he_v2.append(np.maximum(va, vb))
        he_tri.append(np.arange(n_tri, dtype=np.int32))
        he_opp.append(np.full(n_tri, opp, dtype=np.int8))
        he_va.append(np.column_stack([np.full(n_tri, a, dtype=np.int8), np.full(n_tri, b, dtype=np.int8)]))

    he_v1 = np.concatenate(he_v1)
    he_v2 = np.concatenate(he_v2)
    he_tri = np.concatenate(he_tri)
    he_opp = np.concatenate(he_opp)
    he_va = np.vstack(he_va)

    order = np.lexsort((he_v2, he_v1))
    s_v1, s_v2 = he_v1[order], he_v2[order]
    idx = np.where((s_v1[:-1] == s_v1[1:]) & (s_v2[:-1] == s_v2[1:]))[0]
    if len(idx) < 8:
        return []

    i1, i2 = order[idx], order[idx + 1]
    t1, t2 = he_tri[i1], he_tri[i2]
    dots = np.einsum("ij,ij->i", nrm[t1], nrm[t2])
    curved = (dots > 0.848) & (dots < 0.99905)
    if curved.sum() < 8:
        return []

    t1, t2 = t1[curved], t2[curved]
    opp1, opp2 = he_opp[i1[curved]], he_opp[i2[curved]]
    ab1 = he_va[i1[curved]]

    pa = v[t1, ab1[:, 0]]
    pb = v[t1, ab1[:, 1]]
    edge_vec = pb - pa
    edge_len = np.linalg.norm(edge_vec, axis=1)
    ok_len = edge_len > 0.4
    if ok_len.sum() < 8:
        return []

    t1, t2, opp1, opp2, pa, edge_vec, edge_len = (
        t1[ok_len], t2[ok_len], opp1[ok_len], opp2[ok_len],
        pa[ok_len], edge_vec[ok_len], edge_len[ok_len],
    )
    u_edge = edge_vec / edge_len[:, None]
    perp_ok = (np.abs(np.einsum("ij,ij->i", u_edge, nrm[t1])) < 1e-3) & (
               np.abs(np.einsum("ij,ij->i", u_edge, nrm[t2])) < 1e-3)
    if perp_ok.sum() < 8:
        return []

    t1, t2, opp1, opp2, pa, u_edge = (
        t1[perp_ok], t2[perp_ok], opp1[perp_ok], opp2[perp_ok], pa[perp_ok], u_edge[perp_ok]
    )
    flip = (u_edge[:, 2] < -1e-4) | ((np.abs(u_edge[:, 2]) <= 1e-4) & (u_edge[:, 1] < -1e-4)) | (
           (np.abs(u_edge[:, 2]) <= 1e-4) & (np.abs(u_edge[:, 1]) <= 1e-4) & (u_edge[:, 0] < 0))
    u_edge[flip] *= -1.0

    weights = area[t1] + area[t2]
    used_dir = np.zeros(len(u_edge), dtype=bool)
    results = []
    all_pts = v.reshape(-1, 3)

    for _ in range(5):
        rem = np.where(~used_dir)[0]
        if len(rem) < 8:
            break
        seed = rem[np.argmax(weights[rem])]
        u0 = u_edge[seed]
        in_dir = (~used_dir) & (np.abs(u_edge @ u0) > 0.99985)
        if in_dir.sum() < 8:
            used_dir[seed] = True
            continue
        used_dir[in_dir] = True
        U_sub = u_edge[in_dir] * np.sqrt(weights[in_dir])[:, None]
        _, _, vt = np.linalg.svd(U_sub, full_matrices=False)
        u_ax = vt[0]
        if np.dot(u_ax, u0) < 0:
            u_ax = -u_ax

        ref = np.array([1.0, 0.0, 0.0]) if abs(u_ax[0]) < 0.8 else np.array([0.0, 1.0, 0.0])
        b1 = np.cross(u_ax, ref)
        b1 /= np.linalg.norm(b1)
        b2 = np.cross(u_ax, b1)

        p1_3d = pa[in_dir]
        p2_3d = v[t1[in_dir], opp1[in_dir]]
        p3_3d = v[t2[in_dir], opp2[in_dir]]

        x1, y1 = p1_3d @ b1, p1_3d @ b2
        x2, y2 = p2_3d @ b1, p2_3d @ b2
        x3, y3 = p3_3d @ b1, p3_3d @ b2
        D = 2.0 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
        ok_d = np.abs(D) > 1e-5
        if ok_d.sum() < 6:
            continue
        x1, y1, x2, y2, x3, y3, D = x1[ok_d], y1[ok_d], x2[ok_d], y2[ok_d], x3[ok_d], y3[ok_d], D[ok_d]
        w_sub = weights[in_dir][ok_d]
        r1sq, r2sq, r3sq = x1*x1 + y1*y1, x2*x2 + y2*y2, x3*x3 + y3*y3
        cx = (r1sq * (y2 - y3) + r2sq * (y3 - y1) + r3sq * (y1 - y2)) / D
        cy = (r1sq * (x3 - x2) + r2sq * (x1 - x3) + r3sq * (x2 - x1)) / D
        rad = np.hypot(x1 - cx, y1 - cy)

        centers_2d = np.column_stack([cx, cy])
        used_c = np.zeros(len(cx), dtype=bool)
        for _ in range(6):
            rem_c = np.where(~used_c)[0]
            if len(rem_c) < 6:
                break
            bins = np.round(centers_2d[rem_c] * 10.0).astype(np.int64)
            uniq_b, inv_b = np.unique(bins, axis=0, return_inverse=True)
            bin_w = np.bincount(inv_b, weights=w_sub[rem_c] * np.where(rad[rem_c] >= 6.0, 3.0, 0.5))
            c_seed = uniq_b[np.argmax(bin_w)] / 10.0
            in_c = (~used_c) & (np.linalg.norm(centers_2d - c_seed, axis=1) < 0.12)
            if in_c.sum() < 6:
                used_c[rem_c[0]] = True
                continue
            used_c[in_c] = True
            c_mean = np.average(centers_2d[in_c], axis=0, weights=w_sub[in_c])
            tight = in_c & (np.linalg.norm(centers_2d - c_mean, axis=1) < 0.03)
            if tight.sum() >= 6:
                c_mean = np.average(centers_2d[tight], axis=0, weights=w_sub[tight])
            max_r = float(np.max(rad[in_c]))
            if max_r < 2.0:
                continue
            s_all = all_pts @ u_ax
            s_min, s_max = float(s_all.min()), float(s_all.max())
            p_axis = c_mean[0] * b1 + c_mean[1] * b2 + 0.5 * (s_min + s_max) * u_ax
            results.append((float(np.sum(w_sub[in_c])), max_r, u_ax, p_axis, s_min, s_max))

    results.sort(key=lambda x: x[0], reverse=True)
    return results


def _line_common_normal(pA: np.ndarray, zA: np.ndarray, pB: np.ndarray, zB: np.ndarray, prev_x: Optional[np.ndarray] = None):
    cr = np.cross(zA, zB)
    cr_norm = float(np.linalg.norm(cr))
    if cr_norm > 1e-5:
        x_hat = cr / cr_norm
        dp = pB - pA
        a_signed = float(np.dot(dp, x_hat))
        if a_signed < -0.05:
            x_hat = -x_hat
            a_signed = -a_signed
        elif abs(a_signed) <= 0.05:
            a_signed = 0.0
            if prev_x is not None and float(np.dot(x_hat, prev_x)) < -0.1:
                x_hat = -x_hat
        A_mat = np.column_stack([zA, -zB])
        ts, *_ = np.linalg.lstsq(A_mat, dp - a_signed * x_hat, rcond=None)
        fA = pA + ts[0] * zA
        fB = pB + ts[1] * zB
    else:
        dp = pB - pA
        dp_perp = dp - np.dot(dp, zA) * zA
        a_signed = float(np.linalg.norm(dp_perp))
        x_hat = (dp_perp / a_signed) if a_signed > 1e-5 else (prev_x.copy() if prev_x is not None else np.array([1.0, 0.0, 0.0]))
        fA = pA
        fB = pA + dp_perp

    sin_a = float(np.dot(np.cross(zA, zB), x_hat))
    cos_a = float(np.dot(zA, zB))
    alpha = math.atan2(sin_a, cos_a)
    return fA, fB, x_hat, a_signed, alpha


def analyze_stl_folder_and_build_json(
    meshes_dir: Path,
    out_json_path: Optional[Path] = None,
    out_dh_csv_path: Optional[Path] = None,
    model_label: str = "ctay_rb_new (SolidWorks Export)",
    sw_comp_masses: Optional[Dict[str, Tuple[float, str]]] = None,
) -> dict:
    stls = sorted(
        p for p in meshes_dir.iterdir()
        if p.is_file() and p.suffix.lower() == ".stl" and p.stat().st_size > 84
    )
    if not stls:
        raise FileNotFoundError(f"Khong tim thay file .STL nao trong {meshes_dir}")

    grouped_tris: Dict[int, List[Tuple[Path, np.ndarray]]] = {i: [] for i in range(7)}
    part_cyls: Dict[str, list] = {}
    part_bounds: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}

    for p in stls:
        lk_idx = classify_part_to_link(p.name)
        tris = load_stl_triangles_mm(p)
        grouped_tris[lk_idx].append((p, tris))
        pts = tris.reshape(-1, 3)
        fn_key = p.name.lower()
        part_bounds[fn_key] = (pts.min(axis=0), pts.max(axis=0))
        part_cyls[fn_key] = detect_cylinders_in_tris_mm(tris)

    if not grouped_tris[0]:
        raise RuntimeError("Khong tim thay file STL de robot (de_robot) cho Link 0!")
    base_p, _ = grouped_tris[0][0]
    bmin0, bmax0 = part_bounds[base_p.name.lower()]
    cyls0 = part_cyls[base_p.name.lower()]
    if cyls0:
        u1 = cyls0[0][2].copy()
        if u1[1] < 0:
            u1 = -u1
        c0 = cyls0[0][3]
        P0_mm = c0 + (bmin0[1] - float(np.dot(c0, u1))) * u1
        P_J1_mm = c0 + (bmax0[1] - float(np.dot(c0, u1))) * u1
    else:
        u1 = np.array([0.0, 1.0, 0.0])
        ctr0 = 0.5 * (bmin0 + bmax0)
        P0_mm = np.array([ctr0[0], bmin0[1], ctr0[2]])
        P_J1_mm = np.array([ctr0[0], bmax0[1], ctr0[2]])

    def best_coaxial_pair(lk_a: int, lk_b: int, kw_a: str = "", kw_b: str = ""):
        ca, cb = [], []
        for p_a, _ in grouped_tris[lk_a]:
            fn = p_a.name.lower()
            bonus = 5.0 if (kw_a and kw_a in fn) else 1.0
            for c in part_cyls[fn]:
                ca.append((bonus * c[0], c[1], c[2], c[3]))
        for p_b, _ in grouped_tris[lk_b]:
            fn = p_b.name.lower()
            bonus = 5.0 if (kw_b and kw_b in fn) else 1.0
            for c in part_cyls[fn]:
                cb.append((bonus * c[0], c[1], c[2], c[3]))
        best, best_sc = None, -1.0
        for wa, _, ua, pa in ca:
            for wb, _, ub, pb in cb:
                if abs(float(np.dot(ua, ub))) < 0.998:
                    continue
                u_avg = ua + (ub if float(np.dot(ua, ub)) > 0 else -ub)
                u_avg /= np.linalg.norm(u_avg)
                dp = pb - pa
                dist_l = float(np.linalg.norm(dp - np.dot(dp, u_avg) * u_avg))
                if dist_l < 0.50:
                    sc = (wa + wb) / (1.0 + 20.0 * dist_l)
                    if sc > best_sc:
                        best_sc = sc
                        pa_p = pa - np.dot(pa, u_avg) * u_avg
                        pb_p = pb - np.dot(pb, u_avg) * u_avg
                        best = (u_avg, 0.5 * (pa_p + pb_p), pa, pb)
        if best is None:
            raise RuntimeError(f"Khong do duoc truc dong tam giua Link {lk_a} va Link {lk_b}!")
        return best

    j2_m = best_coaxial_pair(1, 2, "hop_so_khau_2", "khau_2")
    j3_m = best_coaxial_pair(2, 3, "khau_2", "khau_3_canh_tay_tren")
    j4_m = best_coaxial_pair(3, 4, "bich_hop_so_4", "bich_noi_hop_so_4")
    j5_m = best_coaxial_pair(4, 5, "hop_so_khau_5", "bich_noi_hop_so_5")
    j6_m = best_coaxial_pair(5, 6, "gia_do_dc_khau_6", "khau_6")

    z_sym = float(P0_mm[2])
    u2 = j2_m[0].copy()
    if u2[2] < 0:
        u2 = -u2
    P_J2_mm = j2_m[1] + z_sym * u2

    u3 = j3_m[0].copy()
    if u3[2] < 0:
        u3 = -u3
    P_J3_mm = j3_m[1] + z_sym * u3

    u5 = j5_m[0].copy()
    if u5[2] < 0:
        u5 = -u5
    P_J5_mm = j5_m[1] + z_sym * u5

    u4 = j4_m[0].copy()
    if float(np.dot(u4, P_J5_mm - P_J3_mm)) < 0:
        u4 = -u4
    s_j4 = 0.5 * (float(np.dot(j4_m[2], u4)) + float(np.dot(j4_m[3], u4)))
    P_J4_mm = j4_m[1] + s_j4 * u4

    u6 = j6_m[0].copy()
    brush_entry = next(((p, tr) for p, tr in grouped_tris[6] if "but_long" in p.name.lower()), grouped_tris[6][0])
    pts_br = brush_entry[1].reshape(-1, 3)
    if float(np.dot(u6, pts_br.mean(axis=0) - P_J5_mm)) < 0:
        u6 = -u6
    s_tip = float((pts_br @ u6).max())

    ga_entry = next(((p, tr) for p, tr in grouped_tris[6] if "ga_but" in p.name.lower() or "khau_6" in p.name.lower()), brush_entry)
    s_j6 = float((ga_entry[1].reshape(-1, 3) @ u6).min())
    P_J6_mm = j6_m[1] + s_j6 * u6
    P_TCP_mm = j6_m[1] + s_tip * u6

    pivots_world_mm = [P_J1_mm, P_J2_mm, P_J3_mm, P_J4_mm, P_J5_mm, P_J6_mm]
    axes_cad = [u1, u2, u3, u4, u5, u6]

    # Tinh bang DH chuan (a, d, alpha, theta_CAD) truc tiep tu 6 truc khop 3D
    line_pts = [P0_mm, P_J2_mm, P_J3_mm, P_J4_mm, P_J5_mm, P_J6_mm]
    _, _, x1_init, _, _ = _line_common_normal(line_pts[0], axes_cad[0], line_pts[1], axes_cad[1])
    cur_O = P0_mm.copy()
    cur_x = x1_init.copy()
    dh_table = []

    for i in range(6):
        z_im1 = axes_cad[i]
        if i < 5:
            z_i = axes_cad[i + 1]
            fA, fB, x_i, a_i, alpha_i = _line_common_normal(cur_O, z_im1, line_pts[i + 1], z_i, prev_x=cur_x)
            d_i = float(np.dot(fA - cur_O, z_im1))
            sin_t = float(np.dot(np.cross(cur_x, x_i), z_im1))
            cos_t = float(np.dot(cur_x, x_i))
            theta_i = math.atan2(sin_t, cos_t)
            next_O, next_x = fB, x_i
        else:
            d_i = float(np.dot(P_TCP_mm - cur_O, z_im1))
            a_i = 0.0
            alpha_i = 0.0
            theta_i = 0.0
            next_O = cur_O + d_i * z_im1
            next_x = cur_x.copy()

        a_clean = 0.0 if abs(a_i) < 0.02 else round(a_i, 4)
        d_clean = 0.0 if abs(d_i) < 0.02 else round(d_i, 4)
        alpha_deg = round(math.degrees(alpha_i), 3)
        if abs(alpha_deg) < 0.05:
            alpha_deg = 0.0
        elif abs(abs(alpha_deg) - 90.0) < 0.05:
            alpha_deg = 90.0 if alpha_deg > 0 else -90.0

        dh_table.append({
            "joint": f"J{i + 1}",
            "joint_index": i + 1,
            "a_mm": a_clean,
            "d_mm": d_clean,
            "alpha_deg": alpha_deg,
            "theta_cad_offset_deg": round(math.degrees(theta_i), 4),
        })
        cur_O, cur_x = next_O, next_x

    d6_flange_mm = round(float(np.dot(P_J6_mm - P_J5_mm, u6)), 4)
    brush_stickout_mm = round(float(np.dot(P_TCP_mm - P_J6_mm, u6)), 4)

    pivots_all_m = [P0_mm * 0.001] + [p * 0.001 for p in pivots_world_mm]
    links_out = []
    al_count = 0
    pur_count = 0
    al_mass = 0.0
    pur_mass = 0.0

    for lk_idx in range(7):
        pivot_m = pivots_all_m[lk_idx]
        part_entries = []
        tot_m = 0.0
        weighted_com = np.zeros(3, dtype=np.float64)
        part_props = []

        for p_stl, tris in sorted(grouped_tris[lk_idx], key=lambda x: x[0].name.lower()):
            vol_m3, com_m, cov_unit = compute_polyhedral_properties_m(tris)
            info = identify_material_and_mass(p_stl.name, vol_m3, sw_comp_masses)
            m_kg = float(info["mass_kg"])
            density_eff = m_kg / max(vol_m3, 1e-12)
            cov_mass = density_eff * cov_unit

            if info["is_aluminum"]:
                al_count += 1
                al_mass += m_kg
            else:
                pur_count += 1
                pur_mass += m_kg

            tot_m += m_kg
            weighted_com += m_kg * com_m
            part_props.append((m_kg, com_m, cov_mass))

            p_dict = {
                "stl_file": p_stl.name,
                "material": info["material"],
                "is_aluminum": info["is_aluminum"],
                "volume_cm3": round(vol_m3 * 1e6, 3),
                "mass_kg": round(m_kg, 4),
            }
            if "density_kg_m3" in info:
                p_dict["density_kg_m3"] = info["density_kg_m3"]
            part_entries.append(p_dict)

        link_com_m = weighted_com / max(tot_m, 1e-12)
        cov_link = np.zeros((3, 3), dtype=np.float64)
        for m_kg, com_p, cov_p in part_props:
            d_vec = com_p - link_com_m
            cov_link += cov_p + m_kg * np.outer(d_vec, d_vec)

        I_3x3 = np.trace(cov_link) * np.eye(3) - cov_link
        I_3x3 = 0.5 * (I_3x3 + I_3x3.T)
        eig_v, eig_u = np.linalg.eigh(I_3x3)
        I_3x3 = eig_u @ np.diag(np.maximum(eig_v, 1e-6)) @ eig_u.T

        com_rel_m = link_com_m - pivot_m
        links_out.append({
            "link_index": lk_idx,
            "link_name": LINK_NAMES[lk_idx],
            "total_mass_kg": round(tot_m, 4),
            "com_world_m": [round(float(x), 6) for x in link_com_m],
            "com_rel_pivot_m": [round(float(x), 6) for x in com_rel_m],
            "inertia_diag_kgm2": [round(float(I_3x3[k, k]), 6) for k in range(3)],
            "inertia_3x3_kgm2": [[round(float(I_3x3[r, c]), 8) for c in range(3)] for r in range(3)],
            "parts": part_entries,
        })

    joints_dyn_out = []
    for i, spec in enumerate(JOINT_ACTUATION_SPECS):
        rel_mm = pivots_world_mm[i] - P0_mm
        ax = axes_cad[i] / np.linalg.norm(axes_cad[i])
        joints_dyn_out.append({
            "joint": spec["joint"],
            "gear_ratio": spec["gear_ratio"],
            "pivot_world_mm": [round(float(x), 4) for x in pivots_world_mm[i]],
            "pivot_rel_mm": [round(float(x), 4) for x in rel_mm],
            "axis_cad": [round(float(x), 6) for x in ax],
            "limit_deg": spec["limit_deg"],
            "armature_kgm2": spec["armature_kgm2"],
            "damping_nms_rad": spec["damping_nms_rad"],
            "frictionloss_nm": spec["frictionloss_nm"],
            "tau_limit_nm": spec["tau_limit_nm"],
        })

    total_mass = al_mass + pur_mass
    base_mass = links_out[0]["total_mass_kg"]
    result = {
        "metadata": {
            "model": model_label,
            "meshes_folder": meshes_dir.name,
            "updated_date": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "aluminum_grade": "Nhôm 6061-T6",
            "aluminum_density_kg_m3": ALUMINUM_DENSITY_KG_M3,
            "total_parts_count": al_count + pur_count,
            "aluminum_parts_count": al_count,
            "purchased_parts_count": pur_count,
            "total_aluminum_mass_kg": round(al_mass, 4),
            "total_purchased_mass_kg": round(pur_mass, 4),
            "total_robot_mass_kg": round(total_mass, 4),
            "fixed_base_mass_kg": round(base_mass, 4),
            "moving_links_1_to_6_mass_kg": round(total_mass - base_mass, 4),
            "base_origin_cad_mm": [round(float(x), 4) for x in P0_mm],
            "tcp_brush_tip_cad_mm": [round(float(x), 4) for x in P_TCP_mm],
            "tcp_rel_j6_m": [round(float(x) * 0.001, 6) for x in (P_TCP_mm - P_J6_mm)],
            "d6_wrist_to_j6_flange_mm": d6_flange_mm,
            "d6_j6_flange_to_brush_tip_mm": brush_stickout_mm,
            "d6_total_wrist_to_brush_tip_mm": dh_table[5]["d_mm"],
        },
        "dh_table": dh_table,
        "links": links_out,
        "joints_dynamics": joints_dyn_out,
    }

    if out_json_path is not None:
        out_json_path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")

    if out_dh_csv_path is not None:
        with out_dh_csv_path.open("w", newline="", encoding="utf-8-sig") as f:
            writer = csv.writer(f)
            writer.writerow(["Khớp", "a_i (mm)", "d_i (mm)", "alpha_i (deg)", "theta_i_CAD (deg)"])
            for r in dh_table:
                writer.writerow([r["joint"], f"{r['a_mm']:.4f}", f"{r['d_mm']:.4f}", f"{r['alpha_deg']:.3f}", f"{r['theta_cad_offset_deg']:.4f}"])

    return result


# ==============================================================================
# KET NOI SOLIDWORKS COM API CHUAN (DOC ENUM TRUC TIEP TU swconst.tlb)
# ==============================================================================
def load_sw_stl_enums(sw_app) -> dict:
    enums = {
        "swSTLBinaryFormat": 69,
        "swSTLDontTranslateToPositive": 70,
        "swSTLCheckForInterference": 71,
        "swSTLComponentsIntoOneFile": 72,
        "swSTLShowInfoOnSave": 73,
        "swSTLPreview": 74,
        "swSTLQuality": 78,
        "swExportStlUnits": 211,
        "swStepAP": 8,
    }
    try:
        import pythoncom
        exe_raw = sw_app.GetExecutablePath() if callable(sw_app.GetExecutablePath) else sw_app.GetExecutablePath
        exe_path = Path(str(exe_raw))
        for tlb_p in (exe_path.parent / "swconst.tlb", exe_path.parent.parent / "swconst.tlb"):
            if tlb_p.exists():
                tlib = pythoncom.LoadTypeLib(str(tlb_p))
                for idx in range(tlib.GetTypeInfoCount()):
                    ti = tlib.GetTypeInfo(idx)
                    attr = ti.GetTypeAttr()
                    if attr.typekind == pythoncom.TKIND_ENUM:
                        for v_idx in range(attr.cVars):
                            vdesc = ti.GetVarDesc(v_idx)
                            name = ti.GetNames(vdesc.memid)[0]
                            if name in enums:
                                enums[name] = int(vdesc.value)
                break
    except Exception:
        pass
    return enums


def export_from_solidworks(
    sldasm_path: Optional[Path],
    meshes_dir: Path,
    step_out_path: Path,
) -> Tuple[bool, Dict[str, Tuple[float, str]], str]:
    if os.name != "nt":
        return False, {}, "offline_linux"

    try:
        import pythoncom
        import win32com.client
    except ImportError:
        subprocess.check_call([sys.executable, "-m", "pip", "install", "pywin32"])
        import pythoncom
        import win32com.client

    pythoncom.CoInitialize()
    sw_app = win32com.client.Dispatch("SldWorks.Application")
    sw_app.Visible = True

    sw_model = sw_app.ActiveDoc
    if sldasm_path is not None and sldasm_path.exists():
        errs = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
        warns = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
        sw_model = sw_app.OpenDoc6(str(sldasm_path.resolve()), 2, 1, "", errs, warns)

    if sw_model is None:
        try:
            import tkinter as tk
            from tkinter import filedialog
            r = tk.Tk()
            r.withdraw()
            picked = filedialog.askopenfilename(
                title="Chọn file lắp ráp Robot SolidWorks (.SLDASM)",
                filetypes=[("SolidWorks Assembly", "*.SLDASM;*.sldasm")],
            )
            r.destroy()
            if picked:
                errs = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
                warns = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
                sw_model = sw_app.OpenDoc6(str(Path(picked).resolve()), 2, 1, "", errs, warns)
        except Exception:
            pass

    if sw_model is None:
        raise RuntimeError("Chưa có bản vẽ Assembly (.SLDASM) nào đang mở trong SolidWorks!")

    doc_type = int(sw_model.GetType() if callable(sw_model.GetType) else sw_model.GetType)
    doc_title = str(sw_model.GetTitle() if callable(sw_model.GetTitle) else sw_model.GetTitle)
    if doc_type != 2:
        raise RuntimeError(f"File đang mở '{doc_title}' không phải file Assembly (.SLDASM)!")

    print(f"[1/4] Đã kết nối bản vẽ lắp ráp SolidWorks: {doc_title}")
    try:
        sw_model.ResolveAllLightWeightComponents(False)
    except Exception:
        pass

    sw_comp_masses: Dict[str, Tuple[float, str]] = {}
    try:
        comps = sw_model.GetComponents(False)
        if comps:
            for comp in comps:
                try:
                    suppr = comp.IsSuppressed() if callable(comp.IsSuppressed) else comp.IsSuppressed
                    if suppr:
                        continue
                    cname = str(comp.Name2).split("/")[-1].lower()
                    cmodel = comp.GetModelDoc2() if callable(comp.GetModelDoc2) else comp.GetModelDoc2
                    if cmodel is not None:
                        ext = cmodel.Extension
                        mp = ext.CreateMassProperty() if callable(ext.CreateMassProperty) else ext.CreateMassProperty
                        if mp is not None:
                            m_val = float(mp.Mass)
                            mat_name = ""
                            try:
                                mat_name = str(cmodel.MaterialIdName).split("|")[0]
                            except Exception:
                                pass
                            if m_val > 0:
                                sw_comp_masses[cname] = (m_val, mat_name)
                except Exception:
                    continue
    except Exception:
        pass

    enums = load_sw_stl_enums(sw_app)
    toggle_keys = [
        "swSTLBinaryFormat",
        "swSTLDontTranslateToPositive",
        "swSTLComponentsIntoOneFile",
        "swSTLShowInfoOnSave",
        "swSTLPreview",
    ]
    saved_toggles = {}
    for k in toggle_keys:
        try:
            saved_toggles[k] = bool(sw_app.GetUserPreferenceToggle(enums[k]))
        except Exception:
            pass
    saved_units, saved_qual = None, None
    try:
        saved_units = int(sw_app.GetUserPreferenceIntegerValue(enums["swExportStlUnits"]))
        saved_qual = int(sw_app.GetUserPreferenceIntegerValue(enums["swSTLQuality"]))
    except Exception:
        pass

    meshes_dir.mkdir(parents=True, exist_ok=True)
    for old_f in list(meshes_dir.glob("*.STL")) + list(meshes_dir.glob("*.stl")):
        old_f.unlink(missing_ok=True)

    try:
        sw_app.SetUserPreferenceToggle(enums["swSTLBinaryFormat"], True)
        sw_app.SetUserPreferenceIntegerValue(enums["swExportStlUnits"], 0)
        sw_app.SetUserPreferenceIntegerValue(enums["swSTLQuality"], 2)
        sw_app.SetUserPreferenceToggle(enums["swSTLDontTranslateToPositive"], True)
        sw_app.SetUserPreferenceToggle(enums["swSTLComponentsIntoOneFile"], False)
        sw_app.SetUserPreferenceToggle(enums["swSTLShowInfoOnSave"], False)
        sw_app.SetUserPreferenceToggle(enums["swSTLPreview"], False)

        target_stl_master = str((meshes_dir / "robot_asm.STL").resolve())
        print(f"[2/4] Đang xuất từng chi tiết .STL mới vào: {meshes_dir}")
        sw_model.SaveAs3(target_stl_master, 0, 2)
        master_p = meshes_dir / "robot_asm.STL"
        if master_p.exists() and master_p.stat().st_size <= 84:
            master_p.unlink()

        try:
            sw_app.SetUserPreferenceIntegerValue(enums["swStepAP"], 214)
        except Exception:
            pass
        print(f"[3/4] Đang xuất file khối đặc 3D .STEP: {step_out_path.name}")
        sw_model.SaveAs3(str(step_out_path.resolve()), 0, 2)

        stl_exported = list(meshes_dir.glob("*.STL")) + list(meshes_dir.glob("*.stl"))
        print(f"[OK] Đã xuất xong {len(stl_exported)} file .STL mới từ SolidWorks!")
        return len(stl_exported) > 0, sw_comp_masses, doc_title
    finally:
        for k, val in saved_toggles.items():
            try:
                sw_app.SetUserPreferenceToggle(enums[k], val)
            except Exception:
                pass
        if saved_units is not None:
            try:
                sw_app.SetUserPreferenceIntegerValue(enums["swExportStlUnits"], saved_units)
            except Exception:
                pass
        if saved_qual is not None:
            try:
                sw_app.SetUserPreferenceIntegerValue(enums["swSTLQuality"], saved_qual)
            except Exception:
                pass


def print_summary(res: dict, out_json: Path, out_csv: Path) -> None:
    meta = res["metadata"]
    print("\n" + "=" * 78)
    print(f"HOÀN TẤT XUẤT SOLIDWORKS & TRÍCH XUẤT BẢNG DH 3D ({meta['updated_date']})")
    print("=" * 78)
    print(f"  - Tổng số chi tiết .STL mới  : {meta['total_parts_count']} file")
    print(f"  - Tổng khối lượng toàn robot : {meta['total_robot_mass_kg']:.4f} kg")
    print(f"  - Tọa độ đầu ngòi bút TCP    : ({meta['tcp_brush_tip_cad_mm'][0]:.3f}, {meta['tcp_brush_tip_cad_mm'][1]:.3f}, {meta['tcp_brush_tip_cad_mm'][2]:.3f}) mm")
    print("\nBẢNG THÔNG SỐ DH (a, d, alpha) TỪ FILE 3D VỪA XUẤT:")
    print(f"  {'Khớp':<6} | {'a_i (mm)':>12} | {'d_i (mm)':>12} | {'alpha_i (deg)':>14} | {'theta_CAD (deg)':>16}")
    print("  " + "-" * 68)
    for r in res["dh_table"]:
        print(f"  {r['joint']:<6} | {r['a_mm']:12.4f} | {r['d_mm']:12.4f} | {r['alpha_deg']:+14.3f} | {r['theta_cad_offset_deg']:+16.4f}")
    print("\nĐã ghi các file thông số mới:")
    print(f"  1) {out_json}")
    print(f"  2) {out_csv}")
    print("=" * 78)


def main() -> int:
    base_dir = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="Xuat tu dong SolidWorks -> STL + STEP + Bang DH (a, d) + JSON")
    parser.add_argument("--asm", type=str, default="", help="Duong dan file .SLDASM")
    parser.add_argument("--meshes", type=str, default=str(base_dir / "meshes_asm_new5"), help="Thu muc chua .STL")
    parser.add_argument("--chi-tinh-3d", action="store_true", help="Chi tinh toan Bang DH & JSON tu thu muc STL hien co")
    args = parser.parse_args()

    removed = cleanup_redundant_files(base_dir)
    if removed:
        print(f"[DỌN SẠCH FILE THỪA] Đã xóa {len(removed)} file cũ: {', '.join(removed)}")

    meshes_dir = Path(args.meshes)
    step_out = base_dir / "robot_6dof_new.STEP"
    out_json = base_dir / "thong_so_robot_ctay_rb_new5.json"
    out_csv = base_dir / "bang_dh_tu_3d.csv"

    sw_masses: Dict[str, Tuple[float, str]] = {}
    doc_label = "ctay_rb_new (SolidWorks Export)"

    if not args.chi_tinh_3d and os.name == "nt":
        asm_p = Path(args.asm) if args.asm else None
        ok_sw, sw_masses, sw_title = export_from_solidworks(asm_p, meshes_dir, step_out)
        if ok_sw and sw_title:
            doc_label = f"ctay_rb_new ({sw_title})"

    print("[4/4] Đang tính toán tâm khớp 3D, bảng DH (a, d) và quán tính từ file .STL vừa xuất...")
    res = analyze_stl_folder_and_build_json(
        meshes_dir,
        out_json_path=out_json,
        out_dh_csv_path=out_csv,
        model_label=doc_label,
        sw_comp_masses=sw_masses,
    )
    print_summary(res, out_json, out_csv)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
