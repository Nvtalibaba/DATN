# -*- coding: utf-8 -*-
r"""
MỤC 02: PHÂN TÍCH MODAL 6-DOF, BẢN ĐỒ TẦN SỐ RIÊNG & KIỂM CHỨNG DẦM EULER-BERNOULLI
Dự án: Robot 6-DOF STM32H723ZGT6 (E:\DATN)

Xuất:
  - ket_qua_modal_6dof.json
  - ban_do_tan_so_rieng.csv
  - fig02_tan_so_rieng_6_mode_va_mode_shape.png (300 DPI)
  - fig03_ban_do_tan_so_rieng_khong_gian_lam_viec.png (300 DPI)
"""

from __future__ import annotations

import sys
sys.dont_write_bytecode = True

import csv
import json
import math
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
import openpyxl
from scipy.linalg import eigh
from scipy.optimize import brentq

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

THIS_DIR = Path(__file__).resolve().parent
ROOT_SIM_DIR = THIS_DIR.parent
MOD01_DIR = ROOT_SIM_DIR / "01_Thong_So_Vat_Ly_Va_Mo_Hinh_Dong_Luc_Hoc"
PY_MODULES_DIR = Path(r"E:\DATN\code\STM32\ko_encoder\python")
CHAR_DIR = Path(r"E:\DATN\code\tool_ghep_ki_tu\new")

for p in (str(MOD01_DIR), str(PY_MODULES_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from run_01_thong_so_va_mo_hinh import (  # noqa: E402
    PALETTE,
    build_spong_12dof_matrices,
    compute_dynamics_6dof,
    configure_matplotlib_style,
    load_robot_physical_params,
    style_axis,
)
from modules import dh_nghich  # noqa: E402


def solve_modal_at_pose(
    q_deg: List[float],
    params: Dict,
    payload_kg: float = 0.0,
    k_override: np.ndarray | None = None,
) -> Dict:
    q_rad = np.radians(np.asarray(q_deg, dtype=np.float64))
    M, g_vec, J_tcp, p_tcp = compute_dynamics_6dof(q_rad, params, payload_kg=payload_kg)
    K_vec = (
        np.array([j["k_eff_total_nm_rad"] for j in params["joints"]], dtype=np.float64)
        if k_override is None
        else np.asarray(k_override, dtype=np.float64)
    )
    K_mat = np.diag(K_vec)

    eigvals, eigvecs = eigh(K_mat, M)
    eigvals = np.maximum(eigvals, 1e-9)
    freqs_hz = np.sqrt(eigvals) / (2.0 * np.pi)

    # Phân bố động năng modal (Modal Kinetic Energy %) và vector riêng chuẩn hóa
    norm_vecs = []
    energy_pct = []
    dominant_joints = []
    for m in range(6):
        phi = eigvecs[:, m]
        # Chuẩn hóa theo phần tử lớn nhất dương
        idx_max = int(np.argmax(np.abs(phi)))
        if phi[idx_max] < 0.0:
            phi = -phi
        phi_n = phi / max(abs(phi[idx_max]), 1e-12)
        norm_vecs.append([round(float(x), 4) for x in phi_n])

        ke_contrib = phi * (M @ phi)
        ke_sum = max(float(np.sum(np.abs(ke_contrib))), 1e-15)
        ke_p = np.abs(ke_contrib) / ke_sum * 100.0
        energy_pct.append([round(float(x), 2) for x in ke_p])
        dominant_joints.append(f"J{int(np.argmax(ke_p)) + 1}")

    # Đối chiếu hệ 12-DOF đầy đủ (6 khâu + 6 rotor có lò xo điện từ)
    M12, K12 = build_spong_12dof_matrices(q_rad, params, payload_kg=payload_kg)
    ev12, _ = eigh(K12, M12)
    f12 = np.sqrt(np.maximum(ev12, 1e-9)) / (2.0 * np.pi)

    return {
        "q_deg": [round(float(x), 2) for x in q_deg],
        "tcp_mm": [round(float(x * 1e3), 2) for x in p_tcp],
        "freqs_6dof_hz": [round(float(x), 3) for x in freqs_hz],
        "freqs_12dof_low6_hz": [round(float(x), 3) for x in f12[:6]],
        "freqs_12dof_rotor6_hz": [round(float(x), 2) for x in f12[6:]],
        "dominant_joint_per_mode": dominant_joints,
        "mode_shapes_normalized": norm_vecs,
        "modal_kinetic_energy_pct": energy_pct,
        "M_diag_kgm2": [round(float(x), 5) for x in np.diag(M)],
    }


def solve_euler_bernoulli_cantilever_tip_mass(
    E_pa: float,
    rho: float,
    area_m2: float,
    I_area_m4: float,
    L_m: float,
    M_tip_kg: float,
    n_modes: int = 3,
) -> Dict:
    """
    Giải phương trình đặc trưng chính xác dầm Euler-Bernoulli ngàm-tự do mang khối lượng
    tập trung M_tip tại đầu tự do:
      f(lam) = 1 + cos(lam)*cosh(lam) + mu * lam * (cos(lam)*sinh(lam) - sin(lam)*cosh(lam)) = 0
    với mu = M_tip / (rho * A * L), và f_k = (lam_k^2 / (2*pi*L^2)) * sqrt(E*I / (rho*A)).
    """
    m_beam = rho * area_m2 * L_m
    mu = M_tip_kg / max(m_beam, 1e-12)

    def char_eq(lam: float) -> float:
        c = math.cos(lam)
        s = math.sin(lam)
        # Tránh tràn cosh(lam) khi lam > 20 bằng chia cho exp(lam)
        if lam > 15.0:
            return (c - s) * mu * lam + c
        ch = math.cosh(lam)
        sh = math.sinh(lam)
        return 1.0 + c * ch + mu * lam * (c * sh - s * ch)

    roots = []
    lam_grid = np.linspace(0.05, 14.0, 2800)
    vals = [char_eq(float(x)) for x in lam_grid]
    for i in range(len(lam_grid) - 1):
        if vals[i] * vals[i + 1] < 0.0:
            r = brentq(char_eq, float(lam_grid[i]), float(lam_grid[i + 1]), xtol=1e-12)
            roots.append(float(r))
            if len(roots) >= n_modes:
                break

    coeff = math.sqrt((E_pa * I_area_m4) / (rho * area_m2)) / (2.0 * math.pi * (L_m ** 2))
    freqs = [coeff * (r ** 2) for r in roots]

    # Độ cứng uốn tĩnh đầu mút tương đương k_tip_lin = 3*E*I/L^3 (N/m) -> độ cứng góc tương đương k_bend_rot = 3*E*I/L (Nm/rad)
    k_bend_rot = 3.0 * E_pa * I_area_m4 / L_m
    return {
        "length_m": round(L_m, 4),
        "beam_mass_kg": round(m_beam, 4),
        "tip_mass_kg": round(M_tip_kg, 4),
        "mass_ratio_mu": round(mu, 4),
        "area_cm2": round(area_m2 * 1e4, 3),
        "I_area_cm4": round(I_area_m4 * 1e8, 3),
        "lambda_roots": [round(r, 5) for r in roots],
        "bending_freqs_hz": [round(f, 2) for f in freqs],
        "equivalent_rotational_stiffness_nm_rad": round(k_bend_rot, 1),
    }


def load_char_xy_mm(filename: str) -> np.ndarray:
    wb = openpyxl.load_workbook(CHAR_DIR / filename, data_only=True)
    ws = wb.active
    pts = [r[:3] for r in ws.iter_rows(min_row=2, values_only=True) if r[0] is not None]
    return np.asarray(pts, dtype=np.float64)


def run_modal_analysis() -> Dict:
    params = load_robot_physical_params()
    K_eff = np.array([j["k_eff_total_nm_rad"] for j in params["joints"]], dtype=np.float64)

    # 1. Giải Modal tại 4 tư thế chuẩn
    ref_poses = {
        "home": [0.0, 90.0, 0.0, 0.0, -90.0, 0.0],
        "writing_center": [0.0, 70.0, -12.0, 0.0, -75.0, 0.0],
        "max_reach": [0.0, 30.0, 60.0, 0.0, -90.0, 0.0],
        "retracted": [0.0, 125.0, -55.0, 0.0, -70.0, 0.0],
    }
    poses_modal = {name: solve_modal_at_pose(qd, params) for name, qd in ref_poses.items()}

    # 2. Kiểm chứng độ nhạy theo 3 miền phi tuyến K1/K2/K3 của CSF-17-100 & tải trọng đầu mút
    csf_sensitivity = {}
    for k_lbl, k3_gear in [("K1_low_10000", 10000.0), ("K2_mid_14000", 14000.0), ("K3_high_16000", 16000.0)]:
        k_vec = K_eff.copy()
        j3 = params["joints"][2]
        k3_eff = 1.0 / (1.0 / k3_gear + 1.0 / j3["k_flange_mount_nm_rad"] + 1.0 / j3["k_em_output_nm_rad"])
        k_vec[2] = k3_eff
        res_k = solve_modal_at_pose(ref_poses["writing_center"], params, k_override=k_vec)
        csf_sensitivity[k_lbl] = {
            "k3_gear_nm_rad": k3_gear,
            "k3_eff_nm_rad": round(k3_eff, 1),
            "freqs_writing_hz": res_k["freqs_6dof_hz"],
        }

    payload_sensitivity = {}
    for mp in (0.0, 0.5, 1.5):
        res_p = solve_modal_at_pose(ref_poses["writing_center"], params, payload_kg=mp)
        payload_sensitivity[f"payload_{mp:.1f}kg"] = res_p["freqs_6dof_hz"]

    # 3. Kiểm chứng Dầm Euler-Bernoulli cho Khâu 2 & Khâu 3 Nhôm 6061-T6
    al = params["material_al6061_t6"]
    E_al = float(al["young_modulus_pa"])
    rho_al = float(al["density_kg_m3"])

    # Khâu 2: từ STL `khau_2_canh_tay_duoi-1.STL` (m=1.047 kg, V=387.785 cm^3, L=0.330 m, I_long=0.001328 kg.m^2)
    L2 = 0.330
    m2_al = 1.0470
    A2 = (m2_al / rho_al) / L2  # 11.751 cm^2
    rg2_sq = 0.001328 / m2_al   # Bán kính quán tính cực bình phương r_p^2 = I_long / m
    I_area_2 = 0.5 * A2 * rg2_sq
    M_tip_2 = sum(float(l["mass_kg"]) for l in params["moving_links_1_to_6"][2:])  # Links 3..6 = 8.1780 kg
    eb_link2 = solve_euler_bernoulli_cantilever_tip_mass(E_al, rho_al, A2, I_area_2, L2, M_tip_2)

    # Khâu 3 (cẳng tay trên + cụm nhôm nối J3-J5): L3 = 0.373 m, phần kết cấu nhôm chịu uốn ~0.766 kg + ống cẳng tay L4 0.414 kg
    L3 = 0.373
    m3_al_beam = 0.7663 + 0.4141  # Phần thân nhôm Link 3 + Link 4 theo CAD new5
    A3 = (m3_al_beam / rho_al) / L3
    # Tiết diện trụ/hộp nhôm đặc trưng cẳng tay đường kính ngoài ~58 mm, dày 4 mm -> bán kính quán tính uốn r_b ~ 19.5 mm
    I_area_3 = A3 * (0.0195 ** 2)
    M_tip_3 = sum(float(l["mass_kg"]) for l in params["moving_links_1_to_6"][3:])  # Links 4..6 = 3.4317 kg
    eb_link3 = solve_euler_bernoulli_cantilever_tip_mass(E_al, rho_al, A3, I_area_3, L3, M_tip_3)

    # Tỷ lệ độ mềm đàn hồi của thân dầm nhôm so với khớp hộp số (Compliance ratio)
    comp_joint_2 = 1.0 / params["joints"][1]["k_eff_total_nm_rad"]
    comp_beam_2 = 1.0 / eb_link2["equivalent_rotational_stiffness_nm_rad"]
    beam_compliance_share_link2_pct = comp_beam_2 / (comp_joint_2 + comp_beam_2) * 100.0

    comp_joint_3 = 1.0 / params["joints"][2]["k_eff_total_nm_rad"]
    comp_beam_3 = 1.0 / eb_link3["equivalent_rotational_stiffness_nm_rad"]
    beam_compliance_share_link3_pct = comp_beam_3 / (comp_joint_3 + comp_beam_3) * 100.0

    # 4. Quét lưới 2D trên toàn không gian tầm với (q2, q3)
    q2_vals = np.linspace(30.0, 130.0, 21)
    q3_vals = np.linspace(-60.0, 90.0, 25)
    grid_ws_rows = []
    F1_ws = np.full((len(q2_vals), len(q3_vals)), np.nan)
    F2_ws = np.full((len(q2_vals), len(q3_vals)), np.nan)
    F3_ws = np.full((len(q2_vals), len(q3_vals)), np.nan)
    R_ws = np.full((len(q2_vals), len(q3_vals)), np.nan)
    Z_ws = np.full((len(q2_vals), len(q3_vals)), np.nan)

    surrogate_X = []
    surrogate_y1 = []
    surrogate_y2 = []

    for i2, q2d in enumerate(q2_vals):
        for i3, q3d in enumerate(q3_vals):
            # Giữ đầu bút hướng thẳng xuống (q2 + q3 + q5 = 0 -> q5 = -(q2+q3) kẹp trong [-120, 120])
            q5d = float(np.clip(-(q2d + q3d), -120.0, 120.0))
            qd = [0.0, float(q2d), float(q3d), 0.0, q5d, 0.0]
            q_rad = np.radians(np.array(qd))
            M, _, _, p_tcp = compute_dynamics_6dof(q_rad, params)
            ev, _ = eigh(np.diag(K_eff), M)
            fs = np.sqrt(np.maximum(ev, 1e-9)) / (2.0 * np.pi)
            F1_ws[i2, i3] = fs[0]
            F2_ws[i2, i3] = fs[1]
            F3_ws[i2, i3] = fs[2]
            R_ws[i2, i3] = p_tcp[0] * 1e3
            Z_ws[i2, i3] = p_tcp[2] * 1e3

            c2, s2 = math.cos(q_rad[1]), math.sin(q_rad[1])
            c3, s3 = math.cos(q_rad[2]), math.sin(q_rad[2])
            c23, s23 = math.cos(q_rad[1] + q_rad[2]), math.sin(q_rad[1] + q_rad[2])
            surrogate_X.append([1.0, c2, s2, c3, s3, c23, s23, c2 * c2, c3 * c3, c2 * c3])
            surrogate_y1.append(float(fs[0]))
            surrogate_y2.append(float(fs[1]))

            grid_ws_rows.append({
                "grid_type": "workspace_q2_q3",
                "x_mm": round(float(p_tcp[0] * 1e3), 2),
                "y_mm": round(float(p_tcp[1] * 1e3), 2),
                "z_mm": round(float(p_tcp[2] * 1e3), 2),
                "q1_deg": 0.0, "q2_deg": round(float(q2d), 2), "q3_deg": round(float(q3d), 2),
                "q4_deg": 0.0, "q5_deg": round(q5d, 2), "q6_deg": 0.0,
                "f1_hz": round(float(fs[0]), 3), "f2_hz": round(float(fs[1]), 3),
                "f3_hz": round(float(fs[2]), 3), "f4_hz": round(float(fs[3]), 3),
                "f5_hz": round(float(fs[4]), 3), "f6_hz": round(float(fs[5]), 3),
            })

    # Khớp đa thức dự báo nhanh f1, f2 cho STM32H723
    X_mat = np.asarray(surrogate_X, dtype=np.float64)
    y1_vec = np.asarray(surrogate_y1, dtype=np.float64)
    y2_vec = np.asarray(surrogate_y2, dtype=np.float64)
    c_f1, _, _, _ = np.linalg.lstsq(X_mat, y1_vec, rcond=None)
    c_f2, _, _, _ = np.linalg.lstsq(X_mat, y2_vec, rcond=None)
    rmse_f1 = float(np.sqrt(np.mean((X_mat @ c_f1 - y1_vec) ** 2)))
    rmse_f2 = float(np.sqrt(np.mean((X_mat @ c_f2 - y2_vec) ** 2)))

    # 5. Quét lưới 2D trên mặt phẳng viết thư pháp (x in [320, 480], y in [-100, 100], z = 0 mm)
    x_grid = np.linspace(320.0, 480.0, 17)
    y_grid = np.linspace(-100.0, 100.0, 17)
    R_write = dh_nghich.rpy_sang_R(math.radians(-170.0), math.radians(12.0), 0.0)
    q_seed = np.radians(np.array(ref_poses["writing_center"], dtype=np.float64))

    F1_wp = np.full((len(y_grid), len(x_grid)), np.nan)
    F2_wp = np.full((len(y_grid), len(x_grid)), np.nan)
    F3_wp = np.full((len(y_grid), len(x_grid)), np.nan)
    wp_rows = []

    for iy, yv in enumerate(y_grid):
        q_prev = q_seed.copy()
        for ix, xv in enumerate(x_grid):
            Ps = np.array([[xv, yv, 0.0]], dtype=np.float64)
            Rs = np.array([R_write], dtype=np.float64)
            res_ik = dh_nghich.ik_lien_tuc(Rs, Ps, q_prev)
            Q_sol = res_ik[0] if isinstance(res_ik, tuple) else res_ik
            if Q_sol is None or len(Q_sol) == 0:
                continue
            q_rad = np.asarray(Q_sol[0], dtype=np.float64)
            q_prev = q_rad
            M, _, _, _ = compute_dynamics_6dof(q_rad, params)
            ev, _ = eigh(np.diag(K_eff), M)
            fs = np.sqrt(np.maximum(ev, 1e-9)) / (2.0 * np.pi)
            F1_wp[iy, ix] = fs[0]
            F2_wp[iy, ix] = fs[1]
            F3_wp[iy, ix] = fs[2]
            qd = np.degrees(q_rad)
            wp_rows.append({
                "grid_type": "calligraphy_plane_z0",
                "x_mm": round(float(xv), 2), "y_mm": round(float(yv), 2), "z_mm": 0.0,
                "q1_deg": round(float(qd[0]), 2), "q2_deg": round(float(qd[1]), 2),
                "q3_deg": round(float(qd[2]), 2), "q4_deg": round(float(qd[3]), 2),
                "q5_deg": round(float(qd[4]), 2), "q6_deg": round(float(qd[5]), 2),
                "f1_hz": round(float(fs[0]), 3), "f2_hz": round(float(fs[1]), 3),
                "f3_hz": round(float(fs[2]), 3), "f4_hz": round(float(fs[3]), 3),
                "f5_hz": round(float(fs[4]), 3), "f6_hz": round(float(fs[5]), 3),
            })

    def stats_band(arr: np.ndarray) -> Dict:
        v = arr[np.isfinite(arr)]
        fmin, fmax, fmean = float(np.min(v)), float(np.max(v)), float(np.mean(v))
        half_span_pct = (fmax - fmin) / (2.0 * fmean) * 100.0
        return {
            "min_hz": round(fmin, 3),
            "max_hz": round(fmax, 3),
            "mean_hz": round(fmean, 3),
            "delta_f_over_fn_pm_pct": round(half_span_pct, 2),
            "valid_points": int(len(v)),
        }

    # Tính thống kê trên vùng viết thực tế của 3 chữ A, Đ, X (x in [365, 440], y in [-40, 40])
    mask_x_ch = (x_grid >= 365.0) & (x_grid <= 440.0)
    mask_y_ch = (y_grid >= -40.0) & (y_grid <= 40.0)
    F1_ch = F1_wp[np.ix_(mask_y_ch, mask_x_ch)]
    F2_ch = F2_wp[np.ix_(mask_y_ch, mask_x_ch)]

    result = {
        "reference_poses_modal": poses_modal,
        "csf17_nonlinear_stiffness_sensitivity": csf_sensitivity,
        "payload_sensitivity_writing_hz": payload_sensitivity,
        "euler_bernoulli_beams_al6061": {
            "link2_upper_arm": eb_link2,
            "link3_forearm": eb_link3,
            "ratio_f_beam2_over_f_joint1_home": round(eb_link2["bending_freqs_hz"][0] / poses_modal["home"]["freqs_6dof_hz"][0], 2),
            "ratio_f_beam3_over_f_joint3_home": round(eb_link3["bending_freqs_hz"][0] / poses_modal["home"]["freqs_6dof_hz"][2], 2),
            "beam_compliance_share_link2_pct": round(beam_compliance_share_link2_pct, 2),
            "beam_compliance_share_link3_pct": round(beam_compliance_share_link3_pct, 2),
            "conclusion": "Tần số uốn riêng thân nhôm Al 6061-T6 cao hơn 7–16 lần tần số khớp; >97% biến dạng đàn hồi tập trung tại hộp số & cụm khớp -> mô hình Spong khớp đàn hồi tập trung hoàn toàn hợp lý.",
        },
        "frequency_variation_statistics": {
            "full_workspace_q2_q3": {
                "mode1": stats_band(F1_ws),
                "mode2": stats_band(F2_ws),
                "mode3": stats_band(F3_ws),
            },
            "calligraphy_plane_320_480_x_m100_100": {
                "mode1": stats_band(F1_wp),
                "mode2": stats_band(F2_wp),
                "mode3": stats_band(F3_wp),
            },
            "active_letters_ADX_zone": {
                "mode1": stats_band(F1_ch),
                "mode2": stats_band(F2_ch),
            },
        },
        "stm32_modal_surrogate_basis": "[1, cos(q2), sin(q2), cos(q3), sin(q3), cos(q2+q3), sin(q2+q3), cos^2(q2), cos^2(q3), cos(q2)*cos(q3)]",
        "stm32_modal_surrogate_c_f1": [round(float(x), 6) for x in c_f1],
        "stm32_modal_surrogate_c_f2": [round(float(x), 6) for x in c_f2],
        "stm32_modal_surrogate_rmse_hz": {"f1": round(rmse_f1, 4), "f2": round(rmse_f2, 4)},
    }

    # Xuất JSON & CSV
    json_out = THIS_DIR / "ket_qua_modal_6dof.json"
    csv_out = THIS_DIR / "ban_do_tan_so_rieng.csv"
    with open(json_out, "w", encoding="utf-8") as f:
        json.dump(result, f, ensure_ascii=False, indent=2)

    all_rows = grid_ws_rows + wp_rows
    with open(csv_out, "w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=list(all_rows[0].keys()))
        writer.writeheader()
        writer.writerows(all_rows)

    # Vẽ Fig02 & Fig03
    plot_fig02(result, THIS_DIR / "fig02_tan_so_rieng_6_mode_va_mode_shape.png")
    plot_fig03(
        result, q2_vals, q3_vals, F1_ws, F2_ws,
        x_grid, y_grid, F1_wp, F2_wp,
        THIS_DIR / "fig03_ban_do_tan_so_rieng_khong_gian_lam_viec.png",
    )

    print("[MỤC 02 OK] Đã xuất:")
    print(f"  - {json_out}")
    print(f"  - {csv_out} ({len(all_rows)} điểm lưới)")
    for k, v in poses_modal.items():
        print(f"  - {k:15s}: f1..f6 = {v['freqs_6dof_hz']} Hz | dom = {v['dominant_joint_per_mode']}")
    print(f"  - Dầm Euler-Bernoulli Al6061: Link2 f1={eb_link2['bending_freqs_hz'][0]} Hz, Link3 f1={eb_link3['bending_freqs_hz'][0]} Hz")
    print(f"  - Độ lệch tần số df/fn: Full WS M1 = ±{result['frequency_variation_statistics']['full_workspace_q2_q3']['mode1']['delta_f_over_fn_pm_pct']}%, Mặt phẳng viết M1 = ±{result['frequency_variation_statistics']['calligraphy_plane_320_480_x_m100_100']['mode1']['delta_f_over_fn_pm_pct']}%")
    return result


def plot_fig02(res: Dict, save_path: Path) -> None:
    configure_matplotlib_style()
    fig, axes = plt.subplots(1, 2, figsize=(14.2, 5.8), dpi=300, gridspec_kw={"width_ratios": [1.18, 1.0]})

    # Panel (a): 6 tần số riêng tại 4 tư thế chuẩn + so sánh dầm Euler-Bernoulli
    ax = axes[0]
    style_axis(ax)
    poses_order = [
        ("home", "Home (0,90,0,0,-90,0)", PALETTE["navy"]),
        ("writing_center", "Viết chuẩn (0,70,-12,0,-75,0)", PALETTE["blue"]),
        ("max_reach", "Vươn tối đa (0,30,60,0,-90,0)", PALETTE["crimson"]),
        ("retracted", "Thu gọn (0,125,-55,0,-70,0)", PALETTE["teal"]),
    ]
    xm = np.arange(6)
    w = 0.19
    for idx, (pkey, plbl, col) in enumerate(poses_order):
        fs = res["reference_poses_modal"][pkey]["freqs_6dof_hz"]
        bars = ax.bar(xm + (idx - 1.5) * w, fs, width=w, color=col, alpha=0.9, label=plbl)
        for m_i in range(3):
            ax.text(xm[m_i] + (idx - 1.5) * w, fs[m_i] * 1.06, f"{fs[m_i]:.1f}",
                    ha="center", va="bottom", fontsize=6.6, rotation=90, color=col, fontweight="bold")

    f_b2 = res["euler_bernoulli_beams_al6061"]["link2_upper_arm"]["bending_freqs_hz"][0]
    f_b3 = res["euler_bernoulli_beams_al6061"]["link3_forearm"]["bending_freqs_hz"][0]
    ax.axhline(f_b2, color=PALETTE["amber"], linestyle="--", linewidth=1.6,
               label=f"Dầm uốn Al 6061-T6 Khâu 2 (Euler-Bernoulli): {f_b2:.1f} Hz")
    ax.axhline(f_b3, color=PALETTE["purple"], linestyle=":", linewidth=1.7,
               label=f"Dầm uốn Al 6061-T6 Khâu 3 (Euler-Bernoulli): {f_b3:.1f} Hz")

    ax.set_yscale("log")
    ax.set_ylim(5.0, 520.0)
    ax.set_xticks(xm)
    ax.set_xticklabels(["Mode 1\n(J1 Lắc)", "Mode 2\n(J2+J3)", "Mode 3\n(J3 Khuỷu)", "Mode 4\n(J4 Xoay)", "Mode 5\n(J5 Cổ tay)", "Mode 6\n(J6 1:1)"])
    ax.set_ylabel("Tần số dao động riêng (Hz, thang log)")
    ax.set_title("(a) Phổ 6 tần số riêng theo tư thế & đối chiếu dầm Al 6061-T6", loc="left", color=PALETTE["navy"])
    ax.legend(loc="upper left", fontsize=7.6, frameon=True, framealpha=0.92, ncol=1)

    # Panel (b): Heatmap phân bố năng lượng Mode Shape tại tư thế viết chuẩn
    ax2 = axes[1]
    ke_mat = np.array(res["reference_poses_modal"]["writing_center"]["modal_kinetic_energy_pct"], dtype=np.float64)  # (6 mode x 6 joint)
    f_wr = res["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"]
    im = ax2.imshow(ke_mat, cmap="YlGnBu", vmin=0.0, vmax=100.0, aspect="auto")
    for r in range(6):
        for c in range(6):
            val = ke_mat[r, c]
            txt_col = "white" if val > 52.0 else "#0F172A"
            if val >= 0.5:
                ax2.text(c, r, f"{val:.1f}%", ha="center", va="center", fontsize=8.2, fontweight="bold", color=txt_col)
            else:
                ax2.text(c, r, "0.0%", ha="center", va="center", fontsize=7.4, color="#94A3B8")
    ax2.set_xticks(range(6))
    ax2.set_xticklabels([f"J{i+1}" for i in range(6)], fontweight="bold")
    ax2.set_yticks(range(6))
    ax2.set_yticklabels([f"Mode {i+1}\n({f_wr[i]:.2f} Hz)" for i in range(6)], fontweight="bold")
    ax2.set_xlabel("Đóng góp động năng theo từng khớp (%)")
    ax2.set_title("(b) Phân bố động năng Mode Shape tại tư thế viết chuẩn", loc="left", color=PALETTE["navy"])
    cbar = fig.colorbar(im, ax=ax2, fraction=0.046, pad=0.04)
    cbar.set_label("Tỷ lệ động năng modal (%)", fontsize=8.8)

    fig.suptitle(
        "MỤC 02: PHÂN TÍCH MODAL 6-DOF & CHỨNG MINH ĐÀN HỒI TẬP TRUNG TẠI KHỚP HỘP SỐ",
        fontsize=12.0, fontweight="bold", color=PALETTE["navy"], y=1.01
    )
    fig.tight_layout()
    fig.savefig(save_path, dpi=300, bbox_inches="tight")
    plt.close(fig)


def plot_fig03(
    res: Dict,
    q2_vals: np.ndarray,
    q3_vals: np.ndarray,
    F1_ws: np.ndarray,
    F2_ws: np.ndarray,
    x_grid: np.ndarray,
    y_grid: np.ndarray,
    F1_wp: np.ndarray,
    F2_wp: np.ndarray,
    save_path: Path,
) -> None:
    configure_matplotlib_style()
    fig, axes = plt.subplots(2, 2, figsize=(13.8, 10.2), dpi=300)

    Q3_m, Q2_m = np.meshgrid(q3_vals, q2_vals)
    # Panel (a): Mode 1 trên toàn không gian khớp (q2, q3)
    ax = axes[0, 0]
    cf1 = ax.contourf(Q2_m, Q3_m, F1_ws, levels=18, cmap="viridis")
    cs1 = ax.contour(Q2_m, Q3_m, F1_ws, levels=9, colors="white", linewidths=0.7, alpha=0.8)
    ax.clabel(cs1, inline=True, fontsize=7.5, fmt="%.1f Hz")
    ax.scatter([90, 70, 30, 125], [0, -12, 60, -55], c=["#FACC15", "#EF4444", "#F97316", "#22D3EE"],
               s=65, edgecolors="black", linewidths=1.0, zorder=5)
    for lbl, x0, y0, dx, dy in [("Home", 90, 0, 4, 6), ("Viết", 70, -12, -14, -14), ("Vươn xa", 30, 60, 4, -10), ("Thu gọn", 125, -55, -24, 8)]:
        ax.annotate(lbl, (x0, y0), xytext=(x0 + dx, y0 + dy), fontsize=8.0, fontweight="bold",
                    color="white", bbox=dict(boxstyle="round,pad=0.2", fc="#0F172A", alpha=0.75, ec="none"))
    st1 = res["frequency_variation_statistics"]["full_workspace_q2_q3"]["mode1"]
    ax.set_xlabel("Góc khớp vai q2 (độ)")
    ax.set_ylabel("Góc khớp khuỷu q3 (độ)")
    ax.set_title(f"(a) Bản đồ Mode 1 toàn không gian: {st1['min_hz']:.1f}–{st1['max_hz']:.1f} Hz (±{st1['delta_f_over_fn_pm_pct']:.1f}%)",
                 loc="left", color=PALETTE["navy"])
    fig.colorbar(cf1, ax=ax, label="f1 (Hz)")

    # Panel (b): Mode 2 trên toàn không gian khớp (q2, q3)
    ax = axes[0, 1]
    cf2 = ax.contourf(Q2_m, Q3_m, F2_ws, levels=18, cmap="plasma")
    cs2 = ax.contour(Q2_m, Q3_m, F2_ws, levels=9, colors="white", linewidths=0.7, alpha=0.8)
    ax.clabel(cs2, inline=True, fontsize=7.5, fmt="%.1f Hz")
    ax.scatter([90, 70, 30, 125], [0, -12, 60, -55], c=["#FACC15", "#EF4444", "#F97316", "#22D3EE"],
               s=65, edgecolors="black", linewidths=1.0, zorder=5)
    st2 = res["frequency_variation_statistics"]["full_workspace_q2_q3"]["mode2"]
    ax.set_xlabel("Góc khớp vai q2 (độ)")
    ax.set_ylabel("Góc khớp khuỷu q3 (độ)")
    ax.set_title(f"(b) Bản đồ Mode 2 toàn không gian: {st2['min_hz']:.1f}–{st2['max_hz']:.1f} Hz (±{st2['delta_f_over_fn_pm_pct']:.1f}%)",
                 loc="left", color=PALETTE["navy"])
    fig.colorbar(cf2, ax=ax, label="f2 (Hz)")

    # Nạp tọa độ thực tế 3 chữ A, Đ, X để chồng lên bản đồ mặt phẳng giấy viết
    chars_pts = {
        "Chữ A": (load_char_xy_mm("A.xlsx"), "#FFFFFF"),
        "Chữ Đ": (load_char_xy_mm("Đ.xlsx"), "#FDE047"),
        "Chữ X": (load_char_xy_mm("X.xlsx"), "#38BDF8"),
    }
    X_m, Y_m = np.meshgrid(x_grid, y_grid)

    # Panel (c): Mode 1 trên mặt phẳng giấy viết thư pháp (z=0 mm)
    ax = axes[1, 0]
    cf3 = ax.contourf(X_m, Y_m, F1_wp, levels=16, cmap="viridis")
    cs3 = ax.contour(X_m, Y_m, F1_wp, levels=8, colors="white", linewidths=0.65, alpha=0.75)
    ax.clabel(cs3, inline=True, fontsize=7.4, fmt="%.2f")
    for clbl, (pts, ccol) in chars_pts.items():
        ax.plot(pts[:, 0], pts[:, 1], color=ccol, linewidth=1.35, alpha=0.92, label=clbl)
    st3 = res["frequency_variation_statistics"]["calligraphy_plane_320_480_x_m100_100"]["mode1"]
    ax.set_xlabel("Tọa độ X trên bàn viết (mm)")
    ax.set_ylabel("Tọa độ Y trên bàn viết (mm)")
    ax.set_title(f"(c) Mode 1 trên mặt phẳng viết (z=0): {st3['min_hz']:.2f}–{st3['max_hz']:.2f} Hz (±{st3['delta_f_over_fn_pm_pct']:.1f}%)",
                 loc="left", color=PALETTE["navy"])
    ax.legend(loc="upper right", fontsize=8.0, frameon=True, facecolor="#0F172A", labelcolor="white", framealpha=0.8)
    fig.colorbar(cf3, ax=ax, label="f1 (Hz)")

    # Panel (d): Mode 2 trên mặt phẳng giấy viết thư pháp (z=0 mm)
    ax = axes[1, 1]
    cf4 = ax.contourf(X_m, Y_m, F2_wp, levels=16, cmap="plasma")
    cs4 = ax.contour(X_m, Y_m, F2_wp, levels=8, colors="white", linewidths=0.65, alpha=0.75)
    ax.clabel(cs4, inline=True, fontsize=7.4, fmt="%.2f")
    for clbl, (pts, ccol) in chars_pts.items():
        ax.plot(pts[:, 0], pts[:, 1], color=ccol, linewidth=1.35, alpha=0.92, label=clbl)
    st4 = res["frequency_variation_statistics"]["calligraphy_plane_320_480_x_m100_100"]["mode2"]
    ax.set_xlabel("Tọa độ X trên bàn viết (mm)")
    ax.set_ylabel("Tọa độ Y trên bàn viết (mm)")
    ax.set_title(f"(d) Mode 2 trên mặt phẳng viết (z=0): {st4['min_hz']:.2f}–{st4['max_hz']:.2f} Hz (±{st4['delta_f_over_fn_pm_pct']:.1f}%)",
                 loc="left", color=PALETTE["navy"])
    ax.legend(loc="upper right", fontsize=8.0, frameon=True, facecolor="#0F172A", labelcolor="white", framealpha=0.8)
    fig.colorbar(cf4, ax=ax, label="f2 (Hz)")

    fig.suptitle(
        "MỤC 02: BẢN ĐỒ TẦN SỐ RIÊNG TRONG KHÔNG GIAN LÀM VIỆC & MẶT PHẲNG VIẾT THƯ PHÁP (CHỮ A, Đ, X)",
        fontsize=12.0, fontweight="bold", color=PALETTE["navy"], y=0.995
    )
    fig.tight_layout()
    fig.savefig(save_path, dpi=300, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    run_modal_analysis()
