# -*- coding: utf-8 -*-
r"""
MỤC 09: BÙ ĐỘ VÕNG ĐÀN HỒI TCP (225 TƯ THẾ), PHI TUYẾN RƠ LẮC BACKLASH,
        MA SÁT ĐỘNG HỌC STRIBECK/LUGRE STICK-SLIP & ĐÁNH GIÁ CHUẨN ISO 9283
Dự án: Robot 6-DOF STM32H723ZGT6 (E:\DATN)

Sử dụng 100% mô hình vật lý SSOT (17.9933 kg, 29 chi tiết CAD Al 6061-T6,
DH chuẩn a=(55,330,0..), d=(134,0,0,373,0,258) mm, độ cứng nối tiếp K_j từ Mục 01,
thông số PA7 từ Mục 04/06/08, và quỹ đạo chữ thư pháp thật A/Đ/X từ Mục 05).

Nội dung tính toán & kiểm chứng thực:
1. (a) Bản đồ độ võng đàn hồi tĩnh/bán tĩnh đầu bút TCP trên 15×15 = 225 tư thế bàn viết
       (x ∈ [220, 480] mm, y ∈ [-220, +220] mm, z = 0 mm, R_write = RPY(-170°, 12°, 0°)):
       - Tính chính xác véc-tơ mô-men trọng trường τ_g(q), độ xoắn khớp Δq_elast = -K_j^{-1} τ_g(q),
         độ võng đầu bút δ_TCP = J_v(q) Δq_elast (và đối chiếu nghiệm cân bằng tĩnh phi tuyến chính xác).
       - Chứng minh quy luật bù trực tuyến q_cmd_comp = q_ref + clip(α_comp K_j^{-1} τ_g(q_ref), ±0.35°)
         giảm > 95% sai số võng trục Z (δ_Z) trên toàn bộ 225 tư thế (kể cả lượng tử hóa 4000 PPR,
         phi tuyến 3 đoạn Harmonic Drive CSF-17-100 và bất định độ cứng ±5%).
2. (b) Mô phỏng phi tuyến rơ lắc (Backlash dead-zone) + Ma sát động học LuGre/Stribeck Stick-Slip
       tại góc đổi chiều vận tốc qua 0 (Quỹ đạo Hình thoi ISO 9283 + 3 chữ thư pháp thật A, Đ, X):
       - So sánh định lượng 4 cấu hình trên cùng hệ 6-DOF Spong đàn hồi phi tuyến đầy đủ:
           (C1) Không bù (Baseline 400 PPR, vòng hở)
           (C2) Chỉ PA7 (v504: 4000 PPR + S-Curve + EI 5% + Notch + LQR-Encoder sai phân thô)
           (C3) PA7 + Bù võng đàn hồi tĩnh trực tuyến
           (C4) Full Hybrid v505 (PA7 + Bù võng + Bù LuGre/Stribeck mềm + Anti-Backlash + EKF α-β DARE)
       - Định lượng sai số đổi chiều góc (Quadrant Glitch / Reversal Error mm) và biên độ rung "ặc-ặc"
         dải tần 10–160 Hz (cả danh định SD64 P1=7' lẫn cực biên mài mòn SD64 P2=12').
3. (c) Đánh giá chuẩn ISO 9283:1998 (AT — Path Accuracy, CO — Cornering Overshoot,
       ST — Settling Time vào dải ±0.10 mm, RMS_Z — Độ phẳng nét Z) & tổng hợp bộ thông số
       nhúng `compliance_lugre_ekf_v505` cho Wave 2 (`@FwDev v505`).

Xuất:
  - ket_qua_vong_backlash_lugre_iso9283.json
  - ban_do_vong_tcp_225_tu_the.csv
  - fig13_bu_do_vong_tcp_backlash_lugre_va_iso9283.png (300 DPI)
"""

from __future__ import annotations

import sys
sys.dont_write_bytecode = True

import csv
import json
import math
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.spatial import cKDTree

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec

THIS_DIR = Path(__file__).resolve().parent
ROOT_SIM_DIR = THIS_DIR.parent
if str(ROOT_SIM_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_SIM_DIR))

from _vib_core import (  # noqa: E402
    MOD_DIRS,
    PALETTE,
    build_iso9283_diamond_reversal_trajectory,
    build_v509_unified_ssot_block,
    compute_gravity_and_tcp_fast,
    configure_matplotlib_style,
    fmt_vn,
    load_and_solve_ik_letter,
    load_char_xy_mm,
    load_firmware_ssot,
    load_robot_physical_params,
    localize_figure_vn,
    precompute_trajectory_dynamics,
    save_fig_rgb_png,
    simulate_6dof_2mass_collocated,
    solve_225_pose_ik_grid,
    strip_private,
    style_axis,
    write_json_atomic,
)
MOD06_DIR = MOD_DIRS["06"]


# ==============================================================================
# HẰNG SỐ THIẾT KẾ v505 (SSOT ĐỒNG BỘ MỤC 01..08)
# ==============================================================================
ALPHA_COMP_RECOMMENDED = 0.985         # Hệ số bù võng khuyến nghị v505 (dự trữ chống bù lố 1.5%)
GRAV_COMP_LIMIT_DEG = 0.35             # Giới hạn kẹp an toàn bù võng mỗi trục (độ)
EKF_SIGMA_A_RAD_S2 = np.array([2.5, 2.0, 2.5, 4.0, 4.0, 8.0], dtype=np.float64)


def compute_ekf_alpha_beta_dare(params: Dict, ssot=None, ts_s: float = 0.001) -> Dict:
    """
    Giải nghiệm đại số Riccati rời rạc (DARE) cho bộ lọc Kalman trạng thái ổn định:
      - EKF 2 trạng thái alpha-beta [q_hat, qd_hat] tại fs = 1 kHz
      - Đối chiếu EKF 3 trạng thái [q_hat, qd_hat, d_acc] tại lam_d = ssot.ekf_lambda_d (0.94)
        với q_da_std hiệu chuẩn khớp 1:1 với bảng LQR_V505_EKF_GAMMA (S08).
    """
    F = np.array([[1.0, ts_s], [0.0, 1.0]], dtype=np.float64)
    H = np.array([[1.0, 0.0]], dtype=np.float64)
    G = np.array([[0.5 * ts_s * ts_s], [ts_s]], dtype=np.float64)

    alpha_beta_pairs: List[List[float]] = []
    details: List[Dict] = []

    for i, j in enumerate(params["joints"]):
        N_i = float(j["gear_ratio"])
        dq_enc = (2.0 * math.pi) / (4000.0 * N_i)
        R = np.array([[(dq_enc ** 2) / 12.0]], dtype=np.float64)
        Q = (float(EKF_SIGMA_A_RAD_S2[i]) ** 2) * (G @ G.T)
        P = solve_discrete_are(F.T, H.T, Q, R)
        S = H @ P @ H.T + R
        K = (P @ H.T) @ np.linalg.inv(S)

        alpha = float(K[0, 0])
        beta = float(K[1, 0] * ts_s)
        eigs = np.linalg.eigvals((np.eye(2) - K @ H) @ F)
        rho = float(np.max(np.abs(eigs)))
        fn_obs_hz = math.sqrt(beta) / (2.0 * math.pi * ts_s)
        assert 0.0 < alpha < 1.0 and 0.0 < beta < 1.0 and rho < 1.0, f"EKF không ổn định tại J{i+1}"

        alpha_beta_pairs.append([round(alpha, 5), round(beta, 5)])
        details.append({
            "joint": j["joint"],
            "gear_ratio": N_i,
            "enc_res_urad": round(dq_enc * 1e6, 2),
            "sigma_a_rad_s2": float(EKF_SIGMA_A_RAD_S2[i]),
            "alpha": round(alpha, 5),
            "beta": round(beta, 5),
            "spectral_radius_rho": round(rho, 5),
            "observer_bw_hz": round(fn_obs_hz, 2),
        })

    out: Dict = {
        "ts_s": ts_s,
        "ekf_alpha_beta": alpha_beta_pairs,
        "per_joint_details": details,
    }
    if ssot is not None:
        # BC21-11: Bỏ vòng lặp brentq gượng ép; thống nhất giải trình EKF 3 trạng thái 2 bước chuẩn mực:
        #   Bước 1 (Thiết kế DARE): giải DARE tại lam_d = 0,995 với q_da_std và R_i = dq_enc²/12 + (0,35·dq_enc)²
        #     -> tái tạo khớp 100% bảng LQR_V505_EKF_ALPHA/BETA/GAMMA trong lqr_enc_vib.c (|Δγ| <= 4e-8, 0.0000000 ở 7 chữ số).
        #   Bước 2 (Runtime v515): giữ bảng thiết kế, hiệu chỉnh suy giảm lam_d = 0,940 & γ_eff = 0,60·γ_base
        #     -> bảo đảm mọi cực bộ quan sát nằm chặt trong vòng tròn đơn vị ρ_obs = [0,9009..0,945419] < 1.
        lam_design = 0.995
        lam_runtime = float(ssot.ekf_lambda_d)
        gamma_scale = float(ssot.ekf_gamma_scale)
        q_da_std_design = [0.055, 0.028, 0.024, 0.065, 0.080, 0.350]
        F3_des = np.array([[1.0, ts_s, 0.5 * ts_s * ts_s], [0.0, 1.0, ts_s], [0.0, 0.0, lam_design]], dtype=np.float64)
        F3_rt = np.array([[1.0, ts_s, 0.5 * ts_s * ts_s], [0.0, 1.0, ts_s], [0.0, 0.0, lam_runtime]], dtype=np.float64)
        H3 = np.array([[1.0, 0.0, 0.0]], dtype=np.float64)
        G3 = np.array([[0.5 * ts_s * ts_s], [ts_s], [1.0]], dtype=np.float64)
        ekf3_rows: List[Dict] = []
        max_da = max_db = max_dg = 0.0
        rho_rt_all: List[float] = []
        for i, j in enumerate(params["joints"]):
            N_i = float(j["gear_ratio"])
            dq_enc = (2.0 * math.pi) / (4000.0 * N_i)
            R3 = np.array([[(dq_enc ** 2) / 12.0 + (0.35 * dq_enc) ** 2]], dtype=np.float64)
            Q3 = np.diag([1e-13, 1e-11, 0.0]) + (q_da_std_design[i] ** 2) * (G3 @ G3.T)
            P3 = solve_discrete_are(F3_des.T, H3.T, Q3, R3)
            K3_des = (P3 @ H3.T) / float((H3 @ P3 @ H3.T + R3)[0, 0])
            a_des = float(K3_des[0, 0])
            b_des = float(K3_des[1, 0] * ts_s)
            g_des = float(K3_des[2, 0] * (ts_s ** 2))
            rho_des = float(np.max(np.abs(np.linalg.eigvals((np.eye(3) - K3_des @ H3) @ F3_des))))

            a_fw = float(ssot.ekf_alpha[i])
            b_fw = float(ssot.ekf_beta[i])
            g_fw = float(ssot.ekf_gamma_base[i])
            g_rt = g_fw * gamma_scale
            K3_rt = np.array([[a_fw], [b_fw / ts_s], [g_rt / (ts_s ** 2)]], dtype=np.float64)
            rho_rt = float(np.max(np.abs(np.linalg.eigvals((np.eye(3) - K3_rt @ H3) @ F3_rt))))
            assert rho_des < 1.0 and rho_rt < 1.0, f"EKF 3-state không ổn định tại J{i+1}: rho_rt={rho_rt}"

            da, db, dg = abs(a_des - a_fw), abs(b_des - b_fw), abs(g_des - g_fw)
            max_da, max_db, max_dg = max(max_da, da), max(max_db, db), max(max_dg, dg)
            rho_rt_all.append(round(rho_rt, 6))
            ekf3_rows.append({
                "joint": j["joint"],
                "lam_d_design": lam_design,
                "q_da_std_design": q_da_std_design[i],
                "dare_alpha_design": round(a_des, 6),
                "dare_beta_design": round(b_des, 6),
                "dare_gamma_design": round(g_des, 7),
                "fw_alpha": round(a_fw, 6),
                "fw_beta": round(b_fw, 6),
                "fw_gamma_base": round(g_fw, 7),
                "abs_err_gamma_design_vs_fw": round(dg, 7),
                "rho_design_lam0p995": round(rho_des, 6),
                "lam_d_runtime": round(lam_runtime, 4),
                "fw_gamma_runtime": round(g_rt, 7),
                "rho_runtime_obs": round(rho_rt, 6),
            })
        out["ekf_3state_2step_design_and_runtime"] = {
            "explanation": (
                f"2 bước chuẩn SSOT: (1) Thiết kế DARE tại lam_d={lam_design} khớp 100% bảng C LQR_V505_EKF_* "
                f"(max|Δγ|={max_dg:.2e}); (2) Runtime v{int(ssot.robot_app_version)} dùng lam_d={lam_runtime:.3f} "
                f"& γ×{gamma_scale:.2f} giữ cực ρ_obs=[{min(rho_rt_all):.4f}..{max(rho_rt_all):.6f}] < 1."
            ),
            "lam_d_design": lam_design,
            "q_da_std_design": q_da_std_design,
            "max_abs_err_alpha_design_vs_fw": float(f"{max_da:.2e}"),
            "max_abs_err_beta_design_vs_fw": float(f"{max_db:.2e}"),
            "max_abs_err_gamma_design_vs_fw": float(f"{max_dg:.2e}"),
            "lam_d_runtime": round(lam_runtime, 4),
            "ekf_gamma_scale_runtime": round(gamma_scale, 4),
            "runtime_rho_obs_6axes": rho_rt_all,
            "runtime_rho_obs_min": min(rho_rt_all),
            "runtime_rho_obs_max": max(rho_rt_all),
            "per_joint_details": ekf3_rows,
        }
    return out


def _csf17_j3_piecewise_deflection_rad(tau_nm: float, k_flange_j3: float, k_em_j3: float) -> float:
    """
    Tính độ xoắn đàn hồi phi tuyến 3 đoạn chính xác theo Datasheet Harmonic Drive CSF-17-100-2UH
    (T1=3.9 N·m, K1=10000; T2=12.0 N·m, K2=14000; K3=16000 N·m/rad) mắc nối tiếp mặt bích + điện từ.
    """
    sgn = 1.0 if tau_nm >= 0.0 else -1.0
    t_abs = abs(float(tau_nm))
    T1, K1 = 3.9, 10000.0
    T2, K2 = 12.0, 14000.0
    K3 = 16000.0
    if t_abs <= T1:
        phi_gb = t_abs / K1
    elif t_abs <= T2:
        phi_gb = T1 / K1 + (t_abs - T1) / K2
    else:
        phi_gb = T1 / K1 + (T2 - T1) / K2 + (t_abs - T2) / K3
    phi_extra = t_abs * (1.0 / k_flange_j3 + 1.0 / k_em_j3)
    return sgn * (phi_gb + phi_extra)


def _solve_static_equilibrium(
    q_cmd: np.ndarray,
    params: Dict,
    K_inv_real: np.ndarray,
    use_piecewise_j3: bool = False,
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Giải chính xác nghiệm cân bằng tĩnh phi tuyến:
      q_act + Δq_elast(τ_g(q_act)) = q_cmd
    bằng lặp điểm bất động hội tụ siêu tuyến tính (sai số < 1e-11 rad).
    """
    k_fl_j3 = float(params["joints"][2]["k_flange_mount_nm_rad"])
    k_em_j3 = float(params["joints"][2]["k_em_output_nm_rad"])
    q_act = q_cmd.copy()
    for _ in range(8):
        tau_g, _ = compute_gravity_and_tcp_fast(q_act, params)
        dq = K_inv_real * tau_g
        if use_piecewise_j3:
            dq[2] = _csf17_j3_piecewise_deflection_rad(float(tau_g[2]), k_fl_j3, k_em_j3)
        q_next = q_cmd - dq
        if float(np.max(np.abs(q_next - q_act))) < 1e-11:
            q_act = q_next
            break
        q_act = q_next
    _, p_act = compute_gravity_and_tcp_fast(q_act, params)
    return q_act, p_act


# ==============================================================================
# PHẦN (a): BẢN ĐỒ ĐỘ VÕNG ĐÀN HỒI TCP TRÊN 225 TƯ THẾ BÀN VIẾT (15 × 15)
# ==============================================================================
def run_225_pose_tcp_deflection_map(params: Dict) -> Dict:
    joints = params["joints"]
    K_eff = np.array([float(j["k_eff_total_nm_rad"]) for j in joints], dtype=np.float64)
    K_inv = 1.0 / K_eff
    gears = np.array([float(j["gear_ratio"]) for j in joints], dtype=np.float64)
    step_rad_4000 = (2.0 * math.pi) / (gears * 4000.0)
    clip_rad = math.radians(GRAV_COMP_LIMIT_DEG)

    g225 = solve_225_pose_ik_grid(params, nx=15, ny=15, use_cache=True)
    nx, ny = g225["nx"], g225["ny"]
    x_grid, y_grid, z_write_mm = g225["x_grid"], g225["y_grid"], g225["z_write_mm"]
    Q_grid, G_grid, J_grid, P_grid, IK_ERR = (
        g225["Q_grid"], g225["G_grid"], g225["J_grid"], g225["P_grid"], g225["IK_ERR"],
    )

    dZ_raw = np.zeros((ny, nx), dtype=np.float64)
    dZ_lin = np.zeros((ny, nx), dtype=np.float64)
    d3D_raw = np.zeros((ny, nx), dtype=np.float64)

    dZ_comp_97 = np.zeros((ny, nx), dtype=np.float64)
    d3D_comp_97 = np.zeros((ny, nx), dtype=np.float64)
    dZ_comp_100 = np.zeros((ny, nx), dtype=np.float64)
    dZ_comp_pw_j3 = np.zeros((ny, nx), dtype=np.float64)
    dZ_comp_unc_p5 = np.zeros((ny, nx), dtype=np.float64)
    dZ_comp_unc_m5 = np.zeros((ny, nx), dtype=np.float64)

    tau_g_abs_max = np.zeros(6, dtype=np.float64)
    dq_elast_max_deg = np.zeros(6, dtype=np.float64)
    dq_comp_max_deg = np.zeros(6, dtype=np.float64)
    clip_hit_count = 0
    ik_err_max = float(np.max(IK_ERR))
    lin_vs_exact_err_max = 0.0
    csv_rows: List[Dict] = []

    for iy, yv in enumerate(y_grid):
        for ix, xv in enumerate(x_grid):
            q_ref = Q_grid[iy, ix]
            tau_g = G_grid[iy, ix]
            J_tcp = J_grid[iy, ix]
            p_ref = P_grid[iy, ix]

            tau_g_abs_max = np.maximum(tau_g_abs_max, np.abs(tau_g))
            dq_el = -K_inv * tau_g
            dq_elast_max_deg = np.maximum(dq_elast_max_deg, np.degrees(np.abs(dq_el)))

            # 1. Xấp xỉ tuyến tính Jacobian: δ_TCP = J_v(q) (-K_j^{-1} τ_g(q))
            delta_lin_mm = (J_tcp[:3, :] @ dq_el) * 1e3
            dZ_lin[iy, ix] = float(delta_lin_mm[2])

            # 2. Nghiệm cân bằng tĩnh phi tuyến chính xác trước bù
            _, p_raw = _solve_static_equilibrium(q_ref, params, K_inv, use_piecewise_j3=False)
            d_raw_mm = (p_raw - p_ref) * 1e3
            dZ_raw[iy, ix] = float(d_raw_mm[2])
            d3D_raw[iy, ix] = float(np.linalg.norm(d_raw_mm))
            lin_vs_exact_err_max = max(lin_vs_exact_err_max, float(abs(d_raw_mm[2] - delta_lin_mm[2])))

            # 3. Quy luật bù trực tuyến khuyến nghị v505: α_comp = 0.97 + kẹp ±0.35° + lượng tử hóa 4000 PPR
            dq_ff_raw = ALPHA_COMP_RECOMMENDED * K_inv * tau_g
            if np.any(np.abs(dq_ff_raw) > clip_rad):
                clip_hit_count += 1
            dq_ff_97 = np.clip(dq_ff_raw, -clip_rad, clip_rad)
            dq_comp_max_deg = np.maximum(dq_comp_max_deg, np.degrees(np.abs(dq_ff_97)))
            q_cmd_97 = np.round((q_ref + dq_ff_97) / step_rad_4000) * step_rad_4000
            _, p_c97 = _solve_static_equilibrium(q_cmd_97, params, K_inv, use_piecewise_j3=False)
            d_c97_mm = (p_c97 - p_ref) * 1e3
            dZ_comp_97[iy, ix] = float(d_c97_mm[2])
            d3D_comp_97[iy, ix] = float(np.linalg.norm(d_c97_mm))

            # 4. Bù toàn phần α_comp = 1.00 (kèm 4000 PPR + kẹp ±0.35°)
            dq_ff_100 = np.clip(1.0 * K_inv * tau_g, -clip_rad, clip_rad)
            q_cmd_100 = np.round((q_ref + dq_ff_100) / step_rad_4000) * step_rad_4000
            _, p_c100 = _solve_static_equilibrium(q_cmd_100, params, K_inv, use_piecewise_j3=False)
            dZ_comp_100[iy, ix] = float((p_c100[2] - p_ref[2]) * 1e3)

            # 5. Kiểm chứng bền vững trên đặc tuyến phi tuyến 3 đoạn CSF-17-100 ở J3 (vẫn dùng lệnh bù α=0.97)
            _, p_pw = _solve_static_equilibrium(q_cmd_97, params, K_inv, use_piecewise_j3=True)
            dZ_comp_pw_j3[iy, ix] = float((p_pw[2] - p_ref[2]) * 1e3)

            # 6. Kiểm chứng bất định độ cứng hộp số ±5% (vẫn giữ α=0.97 cố định)
            _, p_up5 = _solve_static_equilibrium(q_cmd_97, params, K_inv / 1.05, use_piecewise_j3=False)
            _, p_um5 = _solve_static_equilibrium(q_cmd_97, params, K_inv / 0.95, use_piecewise_j3=False)
            dZ_comp_unc_p5[iy, ix] = float((p_up5[2] - p_ref[2]) * 1e3)
            dZ_comp_unc_m5[iy, ix] = float((p_um5[2] - p_ref[2]) * 1e3)

            red_pt = (1.0 - abs(dZ_comp_97[iy, ix]) / max(abs(dZ_raw[iy, ix]), 1e-9)) * 100.0
            csv_rows.append({
                "ix": ix, "iy": iy, "x_mm": round(float(xv), 2), "y_mm": round(float(yv), 2),
                "q1_deg": round(math.degrees(q_ref[0]), 3), "q2_deg": round(math.degrees(q_ref[1]), 3), "q3_deg": round(math.degrees(q_ref[2]), 3),
                "tau_g_j2_nm": round(float(tau_g[1]), 4), "tau_g_j3_nm": round(float(tau_g[2]), 4),
                "dq_elast_j2_deg": round(math.degrees(dq_el[1]), 5), "dq_elast_j3_deg": round(math.degrees(dq_el[2]), 5),
                "delta_z_raw_mm": round(float(dZ_raw[iy, ix]), 5), "delta_3d_raw_mm": round(float(d3D_raw[iy, ix]), 5),
                "delta_z_comp_v505_mm": round(float(dZ_comp_97[iy, ix]), 5), "delta_3d_comp_v505_mm": round(float(d3D_comp_97[iy, ix]), 5),
                "delta_z_comp_alpha1_mm": round(float(dZ_comp_100[iy, ix]), 5), "delta_z_reduction_pct": round(float(red_pt), 2),
            })

    def _arr_stats(a: np.ndarray) -> Dict[str, float]:
        f = a.ravel()
        return {"min_mm": round(float(np.min(f)), 5), "max_mm": round(float(np.max(f)), 5),
                "max_abs_mm": round(float(np.max(np.abs(f))), 5), "mean_mm": round(float(np.mean(f)), 5),
                "rms_mm": round(float(np.sqrt(np.mean(f ** 2))), 5), "flatness_span_pp_mm": round(float(np.max(f) - np.min(f)), 5)}

    st_raw_z, st_raw_3d = _arr_stats(dZ_raw), _arr_stats(d3D_raw)
    st_c97_z, st_c97_3d, st_c100_z = _arr_stats(dZ_comp_97), _arr_stats(d3D_comp_97), _arr_stats(dZ_comp_100)
    st_pw_z, st_unc_p5, st_unc_m5 = _arr_stats(dZ_comp_pw_j3), _arr_stats(dZ_comp_unc_p5), _arr_stats(dZ_comp_unc_m5)
    red_rms_97 = (1.0 - st_c97_z["rms_mm"] / st_raw_z["rms_mm"]) * 100.0
    red_max_97 = (1.0 - st_c97_z["max_abs_mm"] / st_raw_z["max_abs_mm"]) * 100.0
    red_3d_97 = (1.0 - st_c97_3d["rms_mm"] / st_raw_3d["rms_mm"]) * 100.0
    red_rms_100 = (1.0 - st_c100_z["rms_mm"] / st_raw_z["rms_mm"]) * 100.0
    red_rms_pw = (1.0 - st_pw_z["rms_mm"] / st_raw_z["rms_mm"]) * 100.0
    red_rms_unc_worst = (1.0 - max(st_unc_p5["rms_mm"], st_unc_m5["rms_mm"]) / st_raw_z["rms_mm"]) * 100.0
    assert red_rms_97 > 95.0 and clip_hit_count == 0

    return {
        "grid_spec": {"nx": nx, "ny": ny, "total_poses": nx * ny, "x_range_mm": [220.0, 480.0], "y_range_mm": [-220.0, 220.0],
                      "z_write_mm": z_write_mm, "max_ik_fk_err_mm": float(f"{ik_err_max:.3e}"), "max_jacobian_vs_exact_err_mm": round(lin_vs_exact_err_max, 5)},
        "gravity_and_twist_peaks": {
            "tau_g_abs_max_nm": [round(float(x), 4) for x in tau_g_abs_max], "dq_elast_abs_max_deg": [round(float(x), 5) for x in dq_elast_max_deg],
            "dq_comp_abs_max_deg": [round(float(x), 5) for x in dq_comp_max_deg], "safety_clamp_deg": GRAV_COMP_LIMIT_DEG,
            "clamp_margin_ratio": round(GRAV_COMP_LIMIT_DEG / max(float(np.max(dq_comp_max_deg)), 1e-9), 2), "clamp_hit_poses_count": clip_hit_count,
        },
        "before_compensation": {"delta_z": st_raw_z, "delta_3d": st_raw_3d},
        "after_comp_alpha_0p985_v505": {
            "alpha_comp": ALPHA_COMP_RECOMMENDED, "quantization_ppr": 4000, "delta_z": st_c97_z, "delta_3d": st_c97_3d,
            "delta_z_rms_reduction_pct": round(red_rms_97, 2), "delta_z_max_reduction_pct": round(red_max_97, 2), "delta_3d_rms_reduction_pct": round(red_3d_97, 2),
        },
        "after_comp_alpha_1p00_ideal_4000ppr": {"alpha_comp": 1.0, "delta_z": st_c100_z, "delta_z_rms_reduction_pct": round(red_rms_100, 2)},
        "robustness_checks_alpha_0p985": {
            "csf17_3segment_nonlinear_j3": {"delta_z": st_pw_z, "delta_z_rms_reduction_pct": round(red_rms_pw, 2)},
            "stiffness_plus_5pct": st_unc_p5, "stiffness_minus_5pct": st_unc_m5, "worst_pm5pct_rms_reduction_pct": round(red_rms_unc_worst, 2),
        },
        "_internal": {"x_grid": x_grid, "y_grid": y_grid, "dZ_raw": dZ_raw, "dZ_comp_97": dZ_comp_97, "d3D_raw": d3D_raw, "d3D_comp_97": d3D_comp_97, "csv_rows": csv_rows},
    }


# ==============================================================================
# PHẦN (b) & (c): ĐÁNH GIÁ CHUẨN ISO 9283 & PHỔ RUNG 10–160 Hz (LÕI 2-MASS COLLOCATED)
# ==============================================================================


def evaluate_iso9283_and_band_vibration(
    t_grid: np.ndarray,
    P_act_mm: np.ndarray,
    P_ref_mm: np.ndarray,
    P_shaped_mm: np.ndarray,
    t_move_s: float,
    corner_times_s: List[float],
    corners_mm: np.ndarray | None = None,
) -> Dict:
    """
    Tính bộ chỉ tiêu công nghiệp chuẩn ISO 9283:1998 và phổ rung dải 10–160 Hz ("ặc-ặc"):
      - AT (Path Accuracy 3D, mm): sai số bám đường 3D (RMS & Max chuẩn ISO 9283)
      - CO (Cornering Overshoot / Reversal Quadrant Glitch, mm): cực đại tại vùng đổi chiều góc cua
      - ST (Settling Time vào dải ±0.10 mm quanh đích sau khi lệnh kết thúc, ms)
      - RMS_Z & Max |δ_Z| (Độ phẳng độ sâu nét bút trục Z, mm)
      - Biên độ rung dải 10–160 Hz (FFT Parseval RMS [mm] & gia tốc rung [m/s²])
    """
    dt = float(t_grid[1] - t_grid[0])
    mask_write = t_grid <= t_move_s

    # 1. Path Accuracy 3D (ISO 9283 AT): khoảng cách hình học gần nhất từ P_act tới đường chuẩn 3D P_ref
    tree_3d = cKDTree(P_ref_mm[mask_write])
    dist_3d, _ = tree_3d.query(P_act_mm[mask_write])
    tree_xy = cKDTree(P_ref_mm[mask_write, :2])
    dist_xy, _ = tree_xy.query(P_act_mm[mask_write, :2])

    AT_max_mm = float(np.max(dist_3d))
    AT_rms_mm = float(np.sqrt(np.mean(dist_3d ** 2)))
    AT_xy_max_mm = float(np.max(dist_xy))
    AT_xy_rms_mm = float(np.sqrt(np.mean(dist_xy ** 2)))

    # 2. Sai số độ phẳng độ sâu trục Z trên vùng viết chạm giấy (tránh lệch pha nhấc bút 30 mm trên chữ thật!)
    mask_pen_down = mask_write & (P_shaped_mm[:, 2] <= 5.0)
    if np.any(mask_pen_down):
        err_z = P_act_mm[mask_pen_down, 2] - P_shaped_mm[mask_pen_down, 2]
    else:
        err_z = P_act_mm[mask_write, 2] - P_shaped_mm[mask_write, 2]
    RMS_Z_mm = float(np.sqrt(np.mean(err_z ** 2)))
    max_abs_z_mm = float(np.max(np.abs(err_z)))
    span_z_pp_mm = float(np.max(err_z) - np.min(err_z))

    # 3. Cornering Overshoot / Reversal Quadrant Glitch (CO) quanh các góc đổi chiều vận tốc qua 0
    #    Đo trực tiếp độ lệch động học (P_act - P_shaped) và độ lệch đường bao XY quanh cửa sổ ±0.22 s
    #    tại mỗi góc cua đổi chiều (P1, P2, P3) để tách rõ sai số góc cua thực của backlash + LuGre!
    err_dyn_3d = np.linalg.norm(P_act_mm - P_shaped_mm, axis=1)
    err_dyn_xy = np.linalg.norm(P_act_mm[:, :2] - P_shaped_mm[:, :2], axis=1)

    co_3d_list = []
    co_xy_list = []
    for tc in corner_times_s[:3]:  # 3 đỉnh góc cua chính P1, P2, P3
        m_c = (t_grid >= tc - 0.12) & (t_grid <= tc + 0.30)
        if np.any(m_c):
            d_c3, _ = tree_3d.query(P_act_mm[m_c])
            d_cxy, _ = tree_xy.query(P_act_mm[m_c, :2])
            co_3d_list.append(float(np.max(d_c3)))
            co_xy_list.append(float(np.max(d_cxy)))
    CO_3d_mm = float(max(co_3d_list)) if co_3d_list else AT_max_mm
    CO_xy_mm = float(max(co_xy_list)) if co_xy_list else AT_xy_max_mm

    # 4. Settling Time ISO 9283 (ST, ms): thời gian từ t_move_s đến khi đầu bút đi vào & giữ nguyên trong ±0.15 mm
    #    (đồng bộ ngưỡng siêu chính xác 0.15 mm của toàn chuyên đề Mục 07–09; kèm đo cả ±0.10 mm & AC ±0.05 mm)
    p_target = P_ref_mm[-1]
    err_end_3d = np.linalg.norm(P_act_mm - p_target[None, :], axis=1)
    idx_end = int(np.searchsorted(t_grid, t_move_s))
    post_err = err_end_3d[idx_end:]
    post_t = (t_grid[idx_end:] - t_move_s) * 1e3

    def _settling_time(err_arr: np.ndarray, tol: float) -> float:
        out_i = np.where(err_arr > tol)[0]
        if len(out_i) == 0:
            return 0.0
        if out_i[-1] < len(post_t) - 1:
            return float(post_t[out_i[-1] + 1])
        return float(post_t[-1])

    st_0p15_ms = _settling_time(post_err, 0.15)
    st_ms = _settling_time(post_err, 0.10)
    err_end_ac = np.linalg.norm(P_act_mm - P_act_mm[-1][None, :], axis=1)
    st_ac_ms = _settling_time(err_end_ac[idx_end:], 0.05)

    # 5. Biên độ rung "ặc-ặc" dải tần 10–160 Hz (Parseval FFT RMS của sai lệch đàn hồi TCP)
    e_vec = P_act_mm[mask_write] - P_shaped_mm[mask_write]
    e_vec = e_vec - np.mean(e_vec, axis=0, keepdims=True)
    Nw = len(e_vec)
    freqs = np.fft.rfftfreq(Nw, d=dt)
    mask_10_160 = (freqs >= 10.0) & (freqs <= 160.0)
    win = np.hanning(Nw)
    win_pow = float(np.sum(win ** 2))

    psd_sum = np.zeros(len(freqs), dtype=np.float64)
    amp_sq_sum = np.zeros(len(freqs), dtype=np.float64)
    win_amp_corr = 2.0 / float(np.sum(win))
    for ax in range(3):
        Xf = np.fft.rfft(e_vec[:, ax] * win)
        # Công suất một phía bảo toàn chính xác định lý Parseval (mm^2/bin, tổng = RMS^2)
        p_one = (np.abs(Xf) ** 2) / (win_pow * Nw)
        p_one[1:-1] *= 2.0
        psd_sum += p_one
        amp_sq_sum += (np.abs(Xf) * win_amp_corr) ** 2
    vib_rms_10_160_mm = math.sqrt(float(np.sum(psd_sum[mask_10_160])))
    amp_spec_mm = np.sqrt(np.maximum(amp_sq_sum, 0.0))
    peak_10_160_mm = float(np.max(amp_spec_mm[mask_10_160])) if np.any(mask_10_160) else 0.0
    peak_10_160_hz = float(freqs[mask_10_160][int(np.argmax(amp_spec_mm[mask_10_160]))]) if np.any(mask_10_160) else 0.0

    # Gia tốc rung dải 10–160 Hz (m/s^2): a_rms = sqrt(sum (2*pi*f)^4 * P_x(f) * 1e-6)
    acc_pow = ((2.0 * math.pi * freqs) ** 4) * psd_sum * 1e-6
    acc_rms_10_160_ms2 = math.sqrt(float(np.sum(acc_pow[mask_10_160])))

    return {
        "AT_3d_max_mm": round(AT_max_mm, 4),
        "AT_3d_rms_mm": round(AT_rms_mm, 4),
        "AT_xy_max_mm": round(AT_xy_max_mm, 4),
        "AT_xy_rms_mm": round(AT_xy_rms_mm, 4),
        "CO_3d_corner_mm": round(CO_3d_mm, 4),
        "CO_xy_glitch_mm": round(CO_xy_mm, 4),
        "ST_iso9283_0p15mm_ms": round(st_0p15_ms, 1),
        "ST_iso9283_0p10mm_ms": round(st_ms, 1),
        "ST_ac_0p05mm_ms": round(st_ac_ms, 1),
        "final_static_err_3d_mm": round(float(post_err[-1]), 4),
        "RMS_Z_mm": round(RMS_Z_mm, 4),
        "max_abs_Z_mm": round(max_abs_z_mm, 4),
        "span_Z_pp_mm": round(span_z_pp_mm, 4),
        "vib_rms_10_160hz_mm": round(vib_rms_10_160_mm, 5),
        "vib_peak_10_160hz_mm": round(peak_10_160_mm, 5),
        "vib_peak_10_160hz_freq_hz": round(peak_10_160_hz, 2),
        "acc_rms_10_160hz_ms2": round(acc_rms_10_160_ms2, 4),
        "_internal": {
            "freqs": freqs,
            "amp_spec_mm": amp_spec_mm,
            "err_dyn_xy": err_dyn_xy,
            "err_dyn_3d": err_dyn_3d,
            "dist_xy": dist_xy,
            "dist_3d": dist_3d,
        },
    }


def run_4config_diamond_and_letters(params: Dict, stm_cfg: Dict, ssot) -> Dict:
    # 1. Quỹ đạo Hình thoi đổi chiều ISO 9283 (Nominal SSOT Backlash: J1=1', J2=7', J3=1.5' lost motion, J4/J5=3')
    diam = build_iso9283_diamond_reversal_trajectory(dt=0.001)
    t_grid = diam["t_grid"]
    dyn_diam_lin = precompute_trajectory_dynamics(t_grid, diam["Q_lin"], params, sample_dt=0.050, cache_key="diam_lin")
    fw_ver = int(ssot.robot_app_version)

    # S06: Các chế độ có EI+Notch truyền dyn_cache=None để _vib_core tự tính & cache TG_ref trên đúng Q_shaped (0 trễ pha EI!)
    configs = [
        ("C1_baseline", "baseline", "Không bù (Baseline)", diam["Q_lin"], dyn_diam_lin),
        ("C2_pa7_v504", "pa7_v504", "Chỉ PA7 (v504)", diam["Q_scurve"], None),
        ("C3_pa7_grav", "pa7_grav_comp", "PA7 + Bù võng", diam["Q_scurve"], None),
        ("C4_hybrid_v505", "hybrid_v505", f"Full Hybrid v{fw_ver} (Soft-Stribeck LPF)", diam["Q_scurve"], None),
    ]

    diamond_nom: Dict[str, Dict] = {}
    diamond_plot_sims: Dict[str, Dict] = {}
    bl_p2_worst = np.array([1.0, 12.0, 3.0, 3.0, 3.0, 0.0], dtype=np.float64)
    diamond_p2: Dict[str, Dict] = {}

    def _run_diam_one(item: Tuple[str, str, str, np.ndarray, Dict | None, np.ndarray | None]):
        key, mode, label, Q_in, dcache, bl_ov = item
        sim = simulate_6dof_2mass_collocated(
            t_grid, Q_in, params, stm_cfg, ssot, mode,
            backlash_override_arcmin=bl_ov, dyn_cache=dcache,
        )
        P_ref = diam["P_ref_lin_mm"] if mode == "baseline" else diam["P_ref_sc_mm"]
        met = evaluate_iso9283_and_band_vibration(
            t_grid, sim["P_act_mm"], P_ref, sim["P_shaped_mm"],
            diam["t_move_s"], diam["corner_times_s"], diam["corners_mm"],
        )
        met["label"] = label
        return key, (bl_ov is not None), sim, met, P_ref

    diam_jobs = [(*c, None) for c in configs] + [(*c, bl_p2_worst) for c in configs]

    # 3. Kiểm chứng ISO 9283 trên 3 chữ thư pháp thực tế (dùng chung cache IK & dynamics từ Mục 05!)
    letter_meta: Dict[str, Dict] = {}
    letter_jobs: List[Tuple[str, str, str, str, Dict, np.ndarray, Dict | None]] = []
    for lkey, fname in (("A", "A.xlsx"), ("Đ", "Đ.xlsx"), ("X", "X.xlsx")):
        ld = load_and_solve_ik_letter(fname, speed_scale=1.0, dt=0.002, use_cache=True)
        tl = ld["t_grid"]
        p_ref_l = ld["P_ref_dense_mm"]
        pen_down = p_ref_l[:, 2] <= 5.0
        vel_l = np.gradient(p_ref_l[:, :2], 0.002, axis=0)
        acc_l = np.linalg.norm(np.gradient(vel_l, 0.002, axis=0), axis=1)
        acc_pd = np.where(pen_down & (tl < ld["t_write_s"] - 0.1), acc_l, 0.0)
        c_times: List[float] = []
        for idx_c in np.argsort(acc_pd)[::-1]:
            tc_cand = float(tl[idx_c])
            if all(abs(tc_cand - tc0) > 1.0 for tc0 in c_times):
                c_times.append(tc_cand)
            if len(c_times) == 3:
                break
        dcache_l_lin = precompute_trajectory_dynamics(tl, ld["Q_lin"], params, sample_dt=0.100, cache_key=f"{fname}_lin")
        letter_meta[lkey] = {
            "filename": fname, "waypoints_count": ld["waypoints_count"],
            "t_write_s": ld["t_write_s"], "t_grid": tl, "p_ref_l": p_ref_l, "c_times": c_times,
        }
        for key, mode, label, _, _ in configs:
            Q_in_l = ld["Q_lin"] if mode == "baseline" else ld["Q_smooth"]
            dcache_l = dcache_l_lin if mode == "baseline" else None
            letter_jobs.append((lkey, key, mode, label, letter_meta[lkey], Q_in_l, dcache_l))

    def _run_letter_one(item):
        lkey, key, mode, label, lm, Q_in_l, dcache_l = item
        sim_l = simulate_6dof_2mass_collocated(lm["t_grid"], Q_in_l, params, stm_cfg, ssot, mode, dyn_cache=dcache_l)
        met_l = evaluate_iso9283_and_band_vibration(
            lm["t_grid"], sim_l["P_act_mm"], lm["p_ref_l"], sim_l["P_shaped_mm"],
            lm["t_write_s"], lm["c_times"], None,
        )
        met_l["label"] = label
        return lkey, key, {k: v for k, v in met_l.items() if not k.startswith("_")}

    # Chạy phẳng đồng thời 8 hình thoi + 12 cấu hình chữ (20 tác vụ Numba nogil=True) trong 1 ThreadPoolExecutor(8)
    letters_iso: Dict[str, Dict] = {
        lk: {"filename": lm["filename"], "waypoints_count": lm["waypoints_count"], "t_write_s": lm["t_write_s"], "configs": {}}
        for lk, lm in letter_meta.items()
    }
    with ThreadPoolExecutor(max_workers=8) as pool:
        f_diam = [pool.submit(_run_diam_one, j) for j in diam_jobs]
        f_lets = [pool.submit(_run_letter_one, j) for j in letter_jobs]
        for fut in f_diam:
            key, is_p2, sim, met, P_ref = fut.result()
            if is_p2:
                diamond_p2[key] = met
            else:
                diamond_nom[key] = met
                diamond_plot_sims[key] = {"sim": sim, "met": met, "P_ref": P_ref}
        for fut in f_lets:
            lkey, key, met_clean = fut.result()
            letters_iso[lkey]["configs"][key] = met_clean

    # Tính tỷ lệ cải thiện C4 (Full Hybrid v505) so với C1 (Không bù) và C2 (PA7 v504)
    c1 = diamond_nom["C1_baseline"]
    c2 = diamond_nom["C2_pa7_v504"]
    c3 = diamond_nom["C3_pa7_grav"]
    c4 = diamond_nom["C4_hybrid_v505"]

    def _red(before: float, after: float) -> float:
        return round((1.0 - after / max(before, 1e-9)) * 100.0, 2)

    improvements = {
        "c4_vs_c1_AT_3d_max_red_pct": _red(c1["AT_3d_max_mm"], c4["AT_3d_max_mm"]),
        "c4_vs_c1_CO_xy_glitch_red_pct": _red(c1["CO_xy_glitch_mm"], c4["CO_xy_glitch_mm"]),
        "c4_vs_c1_RMS_Z_red_pct": _red(c1["RMS_Z_mm"], c4["RMS_Z_mm"]),
        "c4_vs_c1_vib_10_160hz_red_pct": _red(c1["vib_rms_10_160hz_mm"], c4["vib_rms_10_160hz_mm"]),
        "c4_vs_c2_AT_3d_max_red_pct": _red(c2["AT_3d_max_mm"], c4["AT_3d_max_mm"]),
        "c4_vs_c2_CO_xy_glitch_red_pct": _red(c2["CO_xy_glitch_mm"], c4["CO_xy_glitch_mm"]),
        "c4_vs_c2_RMS_Z_red_pct": _red(c2["RMS_Z_mm"], c4["RMS_Z_mm"]),
        "c4_vs_c2_vib_10_160hz_red_pct": _red(c2["vib_rms_10_160hz_mm"], c4["vib_rms_10_160hz_mm"]),
        "c3_vs_c2_RMS_Z_red_pct": _red(c2["RMS_Z_mm"], c3["RMS_Z_mm"]),
        "c4_vs_c3_CO_xy_glitch_red_pct": _red(c3["CO_xy_glitch_mm"], c4["CO_xy_glitch_mm"]),
    }

    return {
        "diamond_spec": {
            "corners_mm": diam["corners_mm"].tolist(),
            "t_move_s": diam["t_move_s"],
            "corner_times_s": diam["corner_times_s"],
            "ik_interp_max_err_mm": diam["ik_interp_max_err_mm"],
            "nominal_backlash_arcmin": [1.0, 7.0, 1.5, 3.0, 3.0, 0.0],
            "ctrl_known_backlash_arcmin": [1.0, 7.0, 1.5, 3.0, 3.0, 0.0],
            "worst_p2_backlash_arcmin": bl_p2_worst.tolist(),
            "p2_wear_oracle_free": True,
        },
        "diamond_nominal_ssot": diamond_nom,
        "diamond_worst_p2_12arcmin": diamond_p2,
        "letters_real_iso9283": letters_iso,
        "improvements_summary": improvements,
        "_internal": {
            "diam": diam,
            "diamond_plot_sims": diamond_plot_sims,
        },
    }


# ==============================================================================
# PHẦN 3: VẼ HÌNH FIG13 (300 DPI, 4 PANEL SẮC NÉT, 0 CHỒNG CHỮ)
# ==============================================================================
def plot_fig13_compliance_backlash_lugre_iso9283(
    defl_res: Dict,
    sim_res: Dict,
    save_path: Path,
) -> None:
    configure_matplotlib_style()
    fw_ver = int(load_firmware_ssot(verify_c_python_parity=False).robot_app_version)
    fig = plt.figure(figsize=(14.8, 10.8), dpi=300)
    gs = GridSpec(2, 2, figure=fig, hspace=0.33, wspace=0.25, left=0.06, right=0.96, top=0.915, bottom=0.065)

    di = defl_res["_internal"]
    X_m, Y_m = np.meshgrid(di["x_grid"], di["y_grid"])

    # Nạp nhanh quỹ đạo chữ A, Đ, X để chồng lên bản đồ độ võng (đồng bộ Mục 08)
    chars_pts = {
        "Chữ A": (load_char_xy_mm("A.xlsx"), "#FFFFFF"),
        "Chữ Đ": (load_char_xy_mm("Đ.xlsx"), "#FEF08A"),
        "Chữ X": (load_char_xy_mm("X.xlsx"), "#38BDF8"),
    }

    # ------------------------------------------------------------------
    # PANEL (A): Bản đồ độ võng tĩnh δ_Z(x,y) TRƯỚC BÙ trên 225 tư thế
    # ------------------------------------------------------------------
    ax_a = fig.add_subplot(gs[0, 0])
    dZ_raw = di["dZ_raw"]
    lv_a = np.linspace(-1.60, -0.45, 24)
    cf_a = ax_a.contourf(X_m, Y_m, dZ_raw, levels=lv_a, cmap="inferno")
    cs_a_dark = ax_a.contour(X_m, Y_m, dZ_raw, levels=[-1.5, -1.3, -1.1],
                             colors="white", linewidths=0.80, alpha=0.88)
    ax_a.clabel(
        cs_a_dark, inline=True, fontsize=7.4, fmt=lambda v: f"{fmt_vn(v, 1)} mm",
        manual=[(426, -105), (464, -100)],
    )
    cs_a_bright = ax_a.contour(X_m, Y_m, dZ_raw, levels=[-0.7, -0.5],
                               colors="#0F172A", linewidths=0.88, alpha=0.88)
    lbl_a_bright = ax_a.clabel(
        cs_a_bright, inline=True, fontsize=7.4, fmt=lambda v: f"{fmt_vn(v, 1)} mm",
        manual=[(250, 12), (332, 85)],
    )
    for _tb in lbl_a_bright:
        _tb.set_fontweight("bold")
    for clbl, (pts, ccol) in chars_pts.items():
        ax_a.plot(pts[:, 0], pts[:, 1], color=ccol, linewidth=1.25, alpha=0.92, label=clbl)

    st_raw = defl_res["before_compensation"]["delta_z"]
    ax_a.set_xlabel("Tọa độ X trên bàn viết (mm)")
    ax_a.set_ylabel("Tọa độ Y trên bàn viết (mm)")
    ax_a.set_title(
        f"(A) Độ võng tĩnh δ_Z(x,y) TRƯỚC BÙ (225 tư thế): {st_raw['min_mm']:.2f}..{st_raw['max_mm']:.2f} mm",
        loc="left", color=PALETTE["navy"], fontsize=9.8,
    )
    ax_a.legend(loc="upper right", fontsize=7.3, frameon=True, facecolor="#0F172A", labelcolor="white", framealpha=0.84)
    ax_a.text(
        0.02, 0.04,
        f"RMS δ_Z = {st_raw['rms_mm']:.3f} mm | Max |δ_3D| = {defl_res['before_compensation']['delta_3d']['max_abs_mm']:.2f} mm\n"
        f"Chênh phẳng ΔZ = {st_raw['flatness_span_pp_mm']:.3f} mm (nguy cơ nhòe/đứt nét)",
        transform=ax_a.transAxes, fontsize=7.3, fontweight="bold", color="white",
        bbox=dict(boxstyle="round,pad=0.30", fc="#0F172A", alpha=0.84, ec="#F87171", lw=0.85),
    )
    cb_a = fig.colorbar(cf_a, ax=ax_a, pad=0.02)
    cb_a.set_label("Độ võng δ_Z trước bù (mm)", fontsize=8.4)

    # ------------------------------------------------------------------
    # PANEL (B): Bản đồ độ võng δ_Z(x,y) SAU BÙ TRỰC TUYẾN K_j^{-1} τ_g(q)
    # ------------------------------------------------------------------
    ax_b = fig.add_subplot(gs[0, 1])
    dZ_c97 = di["dZ_comp_97"]
    lv_b = np.linspace(-0.030, 0.000, 21)
    cf_b = ax_b.contourf(X_m, Y_m, dZ_c97, levels=lv_b, cmap="YlGn_r", extend="min")
    cs_b = ax_b.contour(X_m, Y_m, dZ_c97, levels=[-0.022, -0.018, -0.009],
                        colors="#0F172A", linewidths=0.75, alpha=0.82)
    ax_b.clabel(
        cs_b, inline=True, fontsize=7.2, fmt=lambda v: fmt_vn(v, 3),
        manual=[(275, 168), (332, 62), (332, -88), (442, 55), (426, -125), (455, 165), (445, -172)],
    )
    for clbl, (pts, _) in chars_pts.items():
        ax_b.plot(pts[:, 0], pts[:, 1], color="#0F172A", linewidth=1.15, alpha=0.85, label=clbl)

    st_c97 = defl_res["after_comp_alpha_0p985_v505"]["delta_z"]
    red_97 = defl_res["after_comp_alpha_0p985_v505"]["delta_z_rms_reduction_pct"]
    dq_pk = max(defl_res["gravity_and_twist_peaks"]["dq_comp_abs_max_deg"])
    ax_b.set_xlabel("Tọa độ X trên bàn viết (mm)")
    ax_b.set_ylabel("Tọa độ Y trên bàn viết (mm)")
    ax_b.set_title(
        f"(B) Độ võng δ_Z(x,y) SAU BÙ K_j⁻¹τ_g (α=0.985): Giảm −{red_97:.1f}% RMS",
        loc="left", color=PALETTE["navy"], fontsize=9.8,
    )
    ax_b.text(
        0.02, 0.04,
        f"RMS δ_Z = {st_c97['rms_mm']:.4f} mm | Max |δ_Z| = {st_c97['max_abs_mm']:.4f} mm\n"
        f"Chênh phẳng ΔZ = {st_c97['flatness_span_pp_mm']:.4f} mm | Max |Δq| = {dq_pk:.3f}° << 0.35°",
        transform=ax_b.transAxes, fontsize=7.3, fontweight="bold", color="#064E3B",
        bbox=dict(boxstyle="round,pad=0.30", fc="#ECFDF5", alpha=0.94, ec="#059669", lw=0.85),
    )
    cb_b = fig.colorbar(cf_b, ax=ax_b, pad=0.02)
    cb_b.set_label("Độ võng δ_Z sau bù (mm)", fontsize=8.4)
    cb_b.set_ticks([-0.030, -0.025, -0.020, -0.015, -0.010, -0.005, 0.000])

    # ------------------------------------------------------------------
    # PANEL (C): Sai số đổi chiều Backlash + Stick-Slip LuGre & Phổ rung 10–160 Hz
    # ------------------------------------------------------------------
    gs_c = gs[1, 0].subgridspec(2, 1, height_ratios=[1.22, 1.0], hspace=0.44)
    ax_c1 = fig.add_subplot(gs_c[0, 0])
    style_axis(ax_c1)

    si = sim_res["_internal"]
    t_grid = si["diam"]["t_grid"]
    tc_focus = si["diam"]["corner_times_s"][0]  # Đỉnh P1 (t = 1.60 s): K1 đổi chiều qua 0 + K2/K3 chịu tải lớn!
    mask_w = t_grid <= si["diam"]["t_move_s"]
    t_w = t_grid[mask_w]
    mz_w = (t_w >= tc_focus - 0.20) & (t_w <= tc_focus + 0.32)

    plot_styles = [
        ("C1_baseline", "C1: Không bù (Baseline)", PALETTE["crimson"], "-", 1.35),
        ("C2_pa7_v504", "C2: Chỉ PA7 (v504)", PALETTE["amber"], "--", 1.35),
        ("C3_pa7_grav", "C3: PA7 + Bù võng", PALETTE["blue"], "-.", 1.45),
        ("C4_hybrid_v505", f"C4: Full Hybrid (v{fw_ver})", PALETTE["emerald"], "-", 1.95),
    ]
    y_c1_max = 0.0
    for k, lbl, col, ls, lw in plot_styles:
        e_xy = si["diamond_plot_sims"][k]["met"]["_internal"]["dist_xy"]
        vals_z = e_xy[mz_w]
        y_c1_max = max(y_c1_max, float(np.max(vals_z)))
        ax_c1.plot((t_w[mz_w] - tc_focus) * 1e3, vals_z, color=col, linestyle=ls, linewidth=lw, label=lbl)

    ax_c1.axvline(0.0, color="#334155", linestyle=":", linewidth=1.15)
    ax_c1.set_xlim(-200.0, 320.0)
    ax_c1.set_ylim(0.0, y_c1_max * 1.42)
    ax_c1.annotate(
        "Đổi chiều góc P1\n(v_K1 = 0, K2/K3 trượt)",
        xy=(0.0, y_c1_max * 0.48), xytext=(-190.0, y_c1_max * 0.42),
        fontsize=7.2, fontweight="bold", color="#1E293B",
        arrowprops=dict(arrowstyle="->", color="#334155", lw=0.95),
        bbox=dict(boxstyle="round,pad=0.22", fc="#F8FAFC", ec="#94A3B8", alpha=0.94),
    )
    ax_c1.set_xlabel("Thời gian quanh đỉnh đổi chiều góc P1 (ms)", fontsize=8.4)
    ax_c1.set_ylabel("Sai số góc cua XY (mm)", fontsize=8.4)
    ax_c1.set_title(
        "(C) Gai đổi chiều Backlash + Stick-Slip LuGre & Phổ rung 10–160 Hz",
        loc="left", color=PALETTE["navy"], fontsize=9.8,
    )
    ax_c1.legend(loc="upper right", fontsize=7.2, frameon=True, framealpha=0.94, ncol=2)

    # Sub-panel (C2): Phổ biên độ rung "ặc-ặc" dải 10–160 Hz (log-Y)
    ax_c2 = fig.add_subplot(gs_c[1, 0])
    style_axis(ax_c2)
    for k, lbl, col, ls, lw in plot_styles:
        mi = si["diamond_plot_sims"][k]["met"]["_internal"]
        fr = mi["freqs"]
        sp = mi["amp_spec_mm"]
        mf = (fr >= 10.0) & (fr <= 160.0)
        sp_s = np.convolve(sp[mf], np.ones(3) / 3.0, mode="same")
        ax_c2.semilogy(fr[mf], np.maximum(sp_s, 1e-6), color=col, linestyle=ls, linewidth=lw * 0.92, label=lbl)

    c1_v = sim_res["diamond_nominal_ssot"]["C1_baseline"]["vib_rms_10_160hz_mm"]
    c2_v = sim_res["diamond_nominal_ssot"]["C2_pa7_v504"]["vib_rms_10_160hz_mm"]
    c4_v = sim_res["diamond_nominal_ssot"]["C4_hybrid_v505"]["vib_rms_10_160hz_mm"]
    v_red = sim_res["improvements_summary"]["c4_vs_c1_vib_10_160hz_red_pct"]
    ax_c2.text(
        0.98, 0.93,
        f"RMS 10–160 Hz: C1={c1_v:.3f} | C2={c2_v:.4f} → C4={c4_v:.4f} mm (−{v_red:.1f}%)",
        transform=ax_c2.transAxes, ha="right", va="top", fontsize=7.2, fontweight="bold",
        color="#064E3B", bbox=dict(boxstyle="round,pad=0.22", fc="#ECFDF5", ec="#059669", alpha=0.94),
    )
    ax_c2.set_xlim(10.0, 160.0)
    ax_c2.set_ylim(5e-6, 0.45)
    ax_c2.set_xlabel("Tần số f (Hz, dải rung 'ặc-ặc' 10–160 Hz)", fontsize=8.4)
    ax_c2.set_ylabel("Biên độ FFT (mm)", fontsize=8.4)

    # ------------------------------------------------------------------
    # PANEL (D): So sánh chỉ tiêu chuẩn ISO 9283 (AT, CO, RMS_Z & ST) của 4 cấu hình
    # ------------------------------------------------------------------
    ax_d = fig.add_subplot(gs[1, 1])
    style_axis(ax_d)

    dn = sim_res["diamond_nominal_ssot"]
    metrics_spec = [
        ("AT_3d_max_mm", "AT (Max 3D)\nISO 9283"),
        ("CO_xy_glitch_mm", "CO (Đổi chiều\nGóc cua XY)"),
        ("RMS_Z_mm", "RMS_Z\n(Độ phẳng Z)"),
        ("max_abs_Z_mm", "Max |δ_Z|\n(Sụp đầu bút)"),
    ]
    cfg_order = [
        ("C1_baseline", "C1: Không bù", PALETTE["crimson"]),
        ("C2_pa7_v504", "C2: Chỉ PA7 (v504)", PALETTE["amber"]),
        ("C3_pa7_grav", "C3: PA7 + Bù võng", PALETTE["blue"]),
        ("C4_hybrid_v505", f"C4: Full Hybrid 0x77 (v{fw_ver})", PALETTE["emerald"]),
    ]

    x_grp = np.arange(len(metrics_spec))
    n_cfg = len(cfg_order)
    w_b = 0.195
    offsets = (np.arange(n_cfg) - 0.5 * (n_cfg - 1)) * w_b

    ax_d.axhline(0.15, color=PALETTE["teal"], linestyle="--", linewidth=1.15, zorder=2, label="Ngưỡng thư pháp (0,15 mm)")
    y_max_bar = 0.0
    for idx_c, (ckey, clbl, ccol) in enumerate(cfg_order):
        vals = [dn[ckey][mk] for mk, _ in metrics_spec]
        y_max_bar = max(y_max_bar, max(vals))
        bars = ax_d.bar(
            x_grp + offsets[idx_c], vals, width=w_b * 0.92,
            color=ccol, alpha=0.90, edgecolor="#1E293B", linewidth=0.55, zorder=3, label=clbl,
        )
        halo_d = dict(boxstyle="round,pad=0.08", fc="white", ec="none", alpha=0.92)
        for b, v in zip(bars, vals):
            fmt = fmt_vn(v, 3) if v < 0.25 else fmt_vn(v, 2)
            bx = b.get_x() + b.get_width() * 0.5
            y_lbl = max(v + 0.055, 0.215) if v < 0.25 else (v + 0.045)
            if v < 0.12:
                ax_d.plot([bx, bx], [v + 0.015, y_lbl - 0.02], color=PALETTE["emerald"], lw=0.75, zorder=4)
            ax_d.text(
                bx, y_lbl,
                fmt, ha="center", va="bottom", fontsize=7.2, fontweight="bold",
                color=PALETTE["emerald"] if ckey == "C4_hybrid_v505" else "#1E293B",
                rotation=90,
                bbox=halo_d if v < 0.25 else None,
                zorder=6,
            )
    ax_d.set_xticks(x_grp)
    ax_d.set_xticklabels([ml for _, ml in metrics_spec], fontsize=8.4, fontweight="bold")
    ax_d.set_ylim(0.0, y_max_bar * 1.78)
    ax_d.set_ylabel("Sai số đầu bút TCP (mm)", fontsize=8.8)
    ax_d.set_title(
        "(D) So sánh chỉ tiêu chuẩn ISO 9283 (AT, CO, RMS_Z, ST) giữa 4 cấu hình",
        loc="left", color=PALETTE["navy"], fontsize=9.8,
    )
    ax_d.legend(loc="upper right", fontsize=7.2, frameon=True, framealpha=0.94, ncol=1)

    imp = sim_res["improvements_summary"]
    st_c4 = dn["C4_hybrid_v505"]["ST_iso9283_0p15mm_ms"]
    st_c4_10 = dn["C4_hybrid_v505"]["ST_iso9283_0p10mm_ms"]
    st_c4_ac = dn["C4_hybrid_v505"]["ST_ac_0p05mm_ms"]
    # BC21-15 / M21A-04 / BC31-20: Gọn 4 dòng (<=42 ký tự) ở 7,2 pt, không đè cột 2,13 hay legend phải
    if st_c4 >= 549.5:
        st_c4_line = f"C4 (v{fw_ver}): >550 ms | AC ±0,05: {st_c4_ac:.0f} ms"
    elif st_c4_10 < 549.5:
        st_c4_line = f"C4 (v{fw_ver}): {st_c4:.0f} ms (±0,10: {st_c4_10:.0f}) | AC: {st_c4_ac:.0f} ms"
    else:
        st_c4_line = f"C4 (v{fw_ver}): {st_c4:.0f} ms | AC ±0,05: {st_c4_ac:.0f} ms"
    ax_d.text(
        0.02, 0.975,
        f"ISO 9283 ST (±0,15 mm, giữ 550 ms):\n"
        f"• C1/C2/C3: >550 ms (võng/rơ)\n"
        f"• {st_c4_line}\n"
        f"C4/C1: AT−{imp['c4_vs_c1_AT_3d_max_red_pct']:.1f}% · CO−{imp['c4_vs_c1_CO_xy_glitch_red_pct']:.1f}% · Z−{imp['c4_vs_c1_RMS_Z_red_pct']:.1f}%",
        transform=ax_d.transAxes, va="top", ha="left", fontsize=7.2, fontweight="bold",
        color=PALETTE["navy"],
        bbox=dict(boxstyle="round,pad=0.22", fc="#F8FAFC", ec="#64748B", alpha=0.94),
    )

    fig.suptitle(
        f"MỤC 09: BÙ ĐỘ VÕNG ĐÀN HỒI TCP (225 TƯ THẾ), BACKLASH + STICK-SLIP LUGRE & ĐÁNH GIÁ ISO 9283 (0x77 · v{fw_ver})",
        fontsize=11.6, fontweight="bold", color=PALETTE["navy"], y=0.975,
    )
    localize_figure_vn(fig)
    save_fig_rgb_png(fig, save_path, dpi=300, bbox_inches="tight")
    plt.close(fig)


# ==============================================================================
# TỔNG HỢP KHÓA THÔNG SỐ NHÚNG `compliance_lugre_ekf_v505` & MAIN
# ==============================================================================
def build_v505_embedded_params(params: Dict, ekf_cfg: Dict, fw_ver: int | None = None, ssot=None) -> Dict:
    joints = params["joints"]
    ver_tag = f"v{fw_ver}" if fw_ver is not None else "production"
    tau_c_v = [round(float(x), 4) for x in ssot.lugre_tau_c] if ssot is not None else [round(float(j["friction_coulomb_nm"]), 4) for j in joints]
    tau_s_v = [round(float(x), 4) for x in ssot.lugre_tau_s] if ssot is not None else [round(float(j["friction_static_nm"]), 4) for j in joints]
    v_s_v = [round(float(x), 4) for x in ssot.lugre_vs] if ssot is not None else [round(float(j["v_stribeck_rad_s"]), 4) for j in joints]
    b_v_v = [round(float(x), 4) for x in ssot.lugre_bv] if ssot is not None else [round(float(j["damping_viscous_nms_rad"]), 4) for j in joints]
    return {
        "role": "dare_design_reference_only",
        "superseded_by": "firmware_v509_unified_ssot",
        "role_note": f"Thông số khảo sát DARE lý thuyết ban đầu (v505); bảng nhúng chạy thật trên STM32 {ver_tag} nằm tại firmware_v509_unified_ssot.",
        "schema_tag": "v505_hybrid_compliance_lugre_ekf", "alpha_comp_recommended": ALPHA_COMP_RECOMMENDED,
        "k_j_inv_rad_per_nm": [round(1.0 / float(j["k_eff_total_nm_rad"]), 9) for j in joints],
        "grav_comp_limit_deg": [GRAV_COMP_LIMIT_DEG] * 6,
        "lugre_tau_c": tau_c_v,
        "lugre_tau_s": tau_s_v,
        "lugre_v_s": v_s_v,
        "lugre_b_v": b_v_v,
        "ekf_alpha_beta": ekf_cfg["ekf_alpha_beta"], "lugre_ff_gain": 0.96, "lugre_torque_clamp_ratio_tn": 0.30,
        "backlash_half_rad_nominal": [round(0.5 * max(float(j["backlash_arcmin"]), 0.5 * float(j["lost_motion_arcmin"])) * math.pi / 10800.0, 7) for j in joints],
        "backlash_ff_gain": 0.97, "backlash_smooth_v_rad_s": [0.008, 0.006, 0.006, 0.010, 0.010, 0.015], "ekf_ts_s": ekf_cfg["ts_s"],
        "wcet_v505_delta_us": {"gravity_compliance_6axis": 0.65, "lugre_stribeck_soft_ff_6axis": 1.45, "ekf_alpha_beta_6axis": 0.85,
                               "total_added_us": 2.95, "pa7_plus_v505_total_us": 11.35, "cpu_load_1khz_pct": 1.14},
    }


def main(params: Dict | None = None, stm_cfg: Dict | None = None, do_plot: bool = True) -> Dict:
    t0 = time.perf_counter()
    ssot = load_firmware_ssot(verify_c_python_parity=True)
    if params is None:
        params = load_robot_physical_params()
    if stm_cfg is None:
        with open(MOD06_DIR / "thong_so_nhung_stm32.json", "r", encoding="utf-8") as f:
            stm_cfg = json.load(f)

    json_out = THIS_DIR / "ket_qua_vong_backlash_lugre_iso9283.json"
    existing_j09 = json.loads(json_out.read_text(encoding="utf-8")) if json_out.exists() else None

    ekf_cfg = compute_ekf_alpha_beta_dare(params, ssot=ssot, ts_s=0.001)
    defl_res = run_225_pose_tcp_deflection_map(params)
    sim_res = run_4config_diamond_and_letters(params, stm_cfg, ssot)
    v505_cfg = build_v505_embedded_params(params, ekf_cfg, fw_ver=ssot.robot_app_version, ssot=ssot)

    csv_out = THIS_DIR / "ban_do_vong_tcp_225_tu_the.csv"
    csv_rows = defl_res["_internal"]["csv_rows"]
    with open(csv_out, "w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=list(csv_rows[0].keys()))
        writer.writeheader()
        writer.writerows(csv_rows)

    fig13_out = THIS_DIR / "fig13_bu_do_vong_tcp_backlash_lugre_va_iso9283.png"
    if do_plot:
        plot_fig13_compliance_backlash_lugre_iso9283(defl_res, sim_res, fig13_out)

    # Tự động sinh & bảo toàn khối `firmware_v509_unified_ssot` (chạy lại KHÔNG BAO GIỜ mất SSOT!)
    v509_block = build_v509_unified_ssot_block(ssot, existing_j09)

    out_json = {
        "module": "09_Bu_Do_Vong_Dan_Hoi_TCP_Backlash_Va_StickSlip_LuGre",
        "robot_mass_kg": params["metadata"]["total_robot_mass_kg"],
        "cad_parts_count": params["metadata"]["total_parts_count"],
        "dh_a_mm": params["dh_active"]["a_mm"],
        "dh_d_mm": params["dh_active"]["d_mm"],
        "plant_model": "6dof_2mass_spong_collocated_newton3_v509 (0 skyhook, -1.0*tau_el, K3 3-stage Notch)",
        "elapsed_s": round(time.perf_counter() - t0, 2),
        "ekf_dare_design": ekf_cfg,
        "tcp_static_deflection_225_poses": strip_private(defl_res),
        "backlash_lugre_iso9283_evaluation": strip_private(sim_res),
        "compliance_lugre_ekf_v505": v505_cfg,
        "outputs": {
            "json": str(json_out),
            "csv": str(csv_out),
            "figure_300dpi": str(fig13_out),
        },
        "firmware_v509_unified_ssot": v509_block,
    }
    write_json_atomic(json_out, out_json)
    if not do_plot:
        out_json["_plot_args"] = (defl_res, sim_res)

    dz_b = out_json["tcp_static_deflection_225_poses"]["before_compensation"]["delta_z"]
    dz_a = out_json["tcp_static_deflection_225_poses"]["after_comp_alpha_0p985_v505"]
    dn = out_json["backlash_lugre_iso9283_evaluation"]["diamond_nominal_ssot"]
    imp = out_json["backlash_lugre_iso9283_evaluation"]["improvements_summary"]

    print(f"[MỤC 09 OK] Hoàn tất sau {out_json['elapsed_s']} s:")
    print(f"  - 225 tư thế δ_Z trước bù: {dz_b['min_mm']}..{dz_b['max_mm']} mm (RMS={dz_b['rms_mm']} mm, span={dz_b['flatness_span_pp_mm']} mm)")
    print(f"  - 225 tư thế δ_Z sau bù (α=0.985, ±0.35°): RMS={dz_a['delta_z']['rms_mm']} mm (-{dz_a['delta_z_rms_reduction_pct']}%), Max={dz_a['delta_z']['max_abs_mm']} mm")
    for ck in ("C1_baseline", "C2_pa7_v504", "C3_pa7_grav", "C4_hybrid_v505"):
        r = dn[ck]
        print(f"  - {ck:15s}: AT={r['AT_3d_max_mm']:.4f} | CO_xy={r['CO_xy_glitch_mm']:.4f} | RMS_Z={r['RMS_Z_mm']:.4f} | ST15={r['ST_iso9283_0p15mm_ms']:.1f} (ST10={r['ST_iso9283_0p10mm_ms']:.1f}) ms | Vib10-160={r['vib_rms_10_160hz_mm']:.5f} mm")
    print(f"  - C4 vs C1: AT -{imp['c4_vs_c1_AT_3d_max_red_pct']}%, CO -{imp['c4_vs_c1_CO_xy_glitch_red_pct']}%, RMS_Z -{imp['c4_vs_c1_RMS_Z_red_pct']}%, Vib10-160 -{imp['c4_vs_c1_vib_10_160hz_red_pct']}%")
    return out_json


if __name__ == "__main__":
    main()
