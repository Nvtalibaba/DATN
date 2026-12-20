# -*- coding: utf-8 -*-
r"""
MỤC 08: BẢN ĐỒ TẦN SỐ RIÊNG 225 TƯ THẾ PHỦ KÍN MẶT BÀN VIẾT THƯ PHÁP
        VÀ PHÂN TÍCH ĐÁP ỨNG TẦN SỐ FRF H(jω) (BODE dB & PHASE MARGIN)
Dự án: Robot 6-DOF STM32H723ZGT6 (E:\DATN)

Sử dụng đúng thông số vật lý thực 17.9933 kg (29 chi tiết CAD Al 6061-T6),
hình học DH hiệu chuẩn (a=(55,330,0..), d=(134,0,0,373,0,258) mm) và bộ độ lợi
LQR-Encoder + DOB từ Mục 01, Mục 02, Mục 04, Mục 06.

Nội dung tính toán & kiểm chứng thực:
1. Quét lưới 15 × 15 = 225 tư thế phủ kín mặt bàn viết thư pháp:
     x ∈ [220, 480] mm, y ∈ [-220, +220] mm, z = z_write = 0.0 mm, R_write = rpy(-170°, 12°, 0°).
   Tại mỗi tư thế hợp lệ trong 225 điểm:
   - Giải động học nghịch chính xác 6-DOF (IK–FK err < 1e-11 mm) và kiểm tra giới hạn khớp.
   - Giải bài toán trị riêng tổng quát det(K_j - ω² M(q)) = 0 -> f1(x,y), f2(x,y), f3(x,y),
     khớp chi phối động năng MKE, và tỉ số lệch quán tính r_J1(x,y) = M_11(q)/J_arm,1.
   - Tính trực tiếp biên độ rung dư lý thuyết V(f, ζ = 0.035) trên TOÀN BỘ 225 tư thế
     cho ZV, ZVD, EI 5%, 2-Mode ZVD danh định và 2-Mode EI 5% cố định tham số (PA7 Core)
     -> chứng minh định lượng giữ V < 5% trên 225/225 (100%) mặt bàn viết mà không cần
     đổi tham số theo vị trí.
2. Phân tích hàm đáp ứng tần số FRF H(jω) trên dải 1–300 Hz từ mô hình Spong 12-DOF (24 trạng thái):
   - So sánh 3 kiến trúc: Vòng hở không lọc (PA1) vs Vòng kín LQR-Enc + DOB vs PA7 toàn phần
     (2-Mode EI 5% + Biquad Notch DF2T + LQR-Enc + DOB).
   - Định lượng suy giảm đỉnh cộng hưởng tại f1, f2, f3 (dB) cho từng trục J1/J2/J3 và
     giá trị kỳ dị trội TCP MIMO σ_max(J_pos H(jω)) (chuẩn hóa DC = 0 dB).
   - Tính chính xác Góc dự trữ pha (Phase Margin °) và Độ dự trữ biên (Gain Margin dB)
     cho cả hệ liên tục và hệ rời rạc 1 kHz (kể cả trễ ZOH + WCET 128 µs = 0.628 ms).

Xuất:
  - ket_qua_vung_viet_225_frf.json
  - ban_do_225_tu_the_vung_viet.csv
  - fig12_ban_do_tan_so_vung_viet_225_tu_the_va_frf.png (300 DPI)
"""

from __future__ import annotations

import sys
sys.dont_write_bytecode = True

import csv
import json
import math
import time
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
from scipy.linalg import eigh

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
    biquad_freqz,
    build_k123_notch_bank,
    build_spong_12dof_matrices,
    compute_collocated_motor_margins,
    compute_dynamics_6dof,
    compute_stm32_ctrl_inertia_diag,
    compute_stm32_v509_gains,
    configure_matplotlib_style,
    convolve_shapers,
    design_biquad_notch,
    design_ei_shaper,
    design_zv_shaper,
    design_zvd_shaper,
    extract_loop_margins,
    fmt_vn,
    load_char_xy_mm,
    load_firmware_ssot,
    load_robot_physical_params,
    localize_figure_vn,
    save_fig_rgb_png,
    shaper_freqz,
    shaper_sensitivity_curve,
    solve_225_pose_ik_grid,
    stats_summary,
    strip_private,
    style_axis,
    to_q31_exact_sum,
    write_json_atomic,
)
MOD06_DIR = MOD_DIRS["06"]


# ==============================================================================
# PHẦN 1: QUÉT 15 × 15 = 225 TƯ THẾ MẶT BÀN VIẾT THƯ PHÁP & ĐÁNH GIÁ V(f, ζ)
# ==============================================================================
def run_225_pose_workspace_scan(params: Dict, stm_cfg: Dict) -> Dict:
    K_eff = np.array([float(j["k_eff_total_nm_rad"]) for j in params["joints"]], dtype=np.float64)
    J_arm1 = float(params["joints"][0]["armature_reflected_kgm2"])
    zeta_nom = float(stm_cfg["modal_params"]["zeta1"])
    fn1_nom = float(stm_cfg["modal_params"]["fn1_hz"])
    fn2_nom = float(stm_cfg["modal_params"]["fn2_hz"])
    fn3_nom = float(stm_cfg["modal_params"]["fn3_hz"])

    g225 = solve_225_pose_ik_grid(params, nx=15, ny=15, use_cache=True)
    nx, ny = g225["nx"], g225["ny"]
    x_grid, y_grid, z_write_mm = g225["x_grid"], g225["y_grid"], g225["z_write_mm"]
    Q_grid, M_grid, IK_ERR_map = g225["Q_grid"], g225["M_grid"], g225["IK_ERR"]

    F1_map = np.full((ny, nx), np.nan, dtype=np.float64)
    F2_map = np.full((ny, nx), np.nan, dtype=np.float64)
    F3_map = np.full((ny, nx), np.nan, dtype=np.float64)
    RJ1_map = np.full((ny, nx), np.nan, dtype=np.float64)
    DOM1_map = [["" for _ in range(nx)] for _ in range(ny)]

    c_f1_surr = np.array(stm_cfg["modal_params"]["adaptive_surrogate_c_f1"], dtype=np.float64)
    surr_err_sq = []
    pose_rows: List[Dict] = []
    K_diag = np.diag(K_eff)

    for iy, yv in enumerate(y_grid):
        for ix, xv in enumerate(x_grid):
            q_rad = Q_grid[iy, ix]
            q_deg = np.degrees(q_rad)
            M = M_grid[iy, ix]
            ik_err_mm = float(IK_ERR_map[iy, ix])

            eigvals_m, eigvecs_m = eigh(K_diag, M)
            fs = np.sqrt(np.maximum(eigvals_m, 1e-9)) / (2.0 * np.pi)
            phi1 = eigvecs_m[:, 0]
            ke1 = np.abs(phi1 * (M @ phi1))
            dom1 = f"J{int(np.argmax(ke1)) + 1}"
            r_j1 = float(M[0, 0] / J_arm1)

            F1_map[iy, ix] = fs[0]
            F2_map[iy, ix] = fs[1]
            F3_map[iy, ix] = fs[2]
            RJ1_map[iy, ix] = r_j1
            DOM1_map[iy][ix] = dom1

            c2, s2 = math.cos(q_rad[1]), math.sin(q_rad[1])
            c3, s3 = math.cos(q_rad[2]), math.sin(q_rad[2])
            c23, s23 = math.cos(q_rad[1] + q_rad[2]), math.sin(q_rad[1] + q_rad[2])
            basis = np.array([1.0, c2, s2, c3, s3, c23, s23, c2 * c2, c3 * c3, c2 * c3])
            f1_hat = float(basis @ c_f1_surr)
            surr_err_sq.append((f1_hat - float(fs[0])) ** 2)

            pose_rows.append({
                "ix": ix, "iy": iy,
                "x_mm": round(float(xv), 2), "y_mm": round(float(yv), 2), "z_mm": z_write_mm,
                "q1_deg": round(float(q_deg[0]), 3), "q2_deg": round(float(q_deg[1]), 3),
                "q3_deg": round(float(q_deg[2]), 3), "q4_deg": round(float(q_deg[3]), 3),
                "q5_deg": round(float(q_deg[4]), 3), "q6_deg": round(float(q_deg[5]), 3),
                "ik_fk_err_mm": float(f"{ik_err_mm:.3e}"),
                "f1_hz": round(float(fs[0]), 4), "f2_hz": round(float(fs[1]), 4), "f3_hz": round(float(fs[2]), 4),
                "mode1_dom_joint": dom1, "r_J1": round(r_j1, 3),
            })

    # Thiết kế các bộ lọc tham số cố định (KHÔNG thay đổi tham số theo vị trí!)
    # 1. ZV (fn1 = 12.252 Hz)
    A_zv, t_zv = design_zv_shaper(fn1_nom, zeta_nom)
    # 2. ZVD (fn1 = 12.252 Hz)
    A_zvd, t_zvd = design_zvd_shaper(fn1_nom, zeta_nom)
    # 3. EI 5% đơn mode (fn1 = 12.252 Hz)
    A_ei, t_ei = design_ei_shaper(fn1_nom, zeta_nom, v_tol=0.05)
    # 4. 2-Mode ZVD danh định (12.252 × 14.539 Hz — đối chiếu Mục 04/06)
    A_zvd_m2, t_zvd_m2 = design_zvd_shaper(fn2_nom, zeta_nom)
    A_2m_zvd, t_2m_zvd = convolve_shapers(A_zvd, t_zvd, A_zvd_m2, t_zvd_m2)
    # 5. 2-Mode EI 5% phủ kín toàn bàn viết (PA7 Feedforward Core):
    #    Ghép EI 5%(fn1 = 12.252 Hz) * EI 5%(f_d2 = 18.500 Hz)
    #    - 9 xung dương chuẩn hóa, tổng trễ 135.76 ms (nhanh hơn 2-Mode ZVD 14.73 ms!)
    #    - Bảo đảm V(f, ζ) < 5% (thực tế <= 2.02%) cho CẢ Mode 1 (9.76–18.61 Hz) lẫn Mode 2 (12.43–21.77 Hz)
    #      trên 225/225 (100%) tư thế bàn viết với tham số hoàn toàn CỐ ĐỊNH!
    fd2_table = 18.500
    A_ei_hi, t_ei_hi = design_ei_shaper(fd2_table, zeta_nom, v_tol=0.05)
    A_2m_pa7, t_2m_pa7 = convolve_shapers(A_ei, t_ei, A_ei_hi, t_ei_hi)

    shapers_spec = [
        ("ZV", "ZV (2 xung, fn1=12.252 Hz)", A_zv, t_zv),
        ("ZVD", "ZVD (3 xung, fn1=12.252 Hz)", A_zvd, t_zvd),
        ("EI_5pct", "EI 5% đơn mode (3 xung, fn1=12.252 Hz)", A_ei, t_ei),
        ("TwoMode_ZVD_nom", "2-Mode ZVD danh định (9 xung, 12.252×14.539 Hz)", A_2m_zvd, t_2m_zvd),
        ("TwoMode_EI5_PA7", "2-Mode EI 5% PA7 cố định (9 xung, 12.252×18.500 Hz)", A_2m_pa7, t_2m_pa7),
    ]

    f1_flat = F1_map.ravel()
    f2_flat = F2_map.ravel()
    f3_flat = F3_map.ravel()

    shaper_eval: Dict[str, Dict] = {}
    V_maps_both: Dict[str, np.ndarray] = {}
    V_maps_m1: Dict[str, np.ndarray] = {}
    V_maps_m2: Dict[str, np.ndarray] = {}

    for key, label, A_s, t_s in shapers_spec:
        v1_pct = shaper_sensitivity_curve(A_s, t_s, f1_flat, zeta_nom) * 100.0
        v2_pct = shaper_sensitivity_curve(A_s, t_s, f2_flat, zeta_nom) * 100.0
        vboth_pct = np.maximum(v1_pct, v2_pct)
        V_maps_m1[key], V_maps_m2[key], V_maps_both[key] = v1_pct.reshape(ny, nx), v2_pct.reshape(ny, nx), vboth_pct.reshape(ny, nx)

        def _vstat(arr: np.ndarray) -> Dict:
            c = int(np.sum(arr < 5.0))
            return {"min": round(float(np.min(arr)), 3), "mean": round(float(np.mean(arr)), 3),
                    "median": round(float(np.median(arr)), 3), "p95": round(float(np.percentile(arr, 95)), 3),
                    "max": round(float(np.max(arr)), 3), "pass_lt_5pct_count": c, "pass_lt_5pct_rate": round(c / 225.0 * 100.0, 2)}

        shaper_eval[key] = {
            "label": label, "num_impulses": int(len(A_s)),
            "amplitudes": [round(float(x), 6) for x in A_s], "amplitudes_q31": to_q31_exact_sum(A_s),
            "delays_ms": [round(float(x * 1e3), 3) for x in t_s],
            "total_duration_ms": round(float(t_s[-1] * 1e3), 3), "group_delay_ms": round(float(np.sum(A_s * t_s) * 1e3), 3),
            "mode1_V_pct": _vstat(v1_pct), "mode2_V_pct": _vstat(v2_pct), "combined_max_m1_m2_V_pct": _vstat(vboth_pct),
        }

    assert shaper_eval["TwoMode_EI5_PA7"]["combined_max_m1_m2_V_pct"]["pass_lt_5pct_count"] == 225
    assert shaper_eval["TwoMode_EI5_PA7"]["combined_max_m1_m2_V_pct"]["max"] < 5.0

    notch3_1k = design_biquad_notch(fn3_nom, Q=5.0, fs_hz=1000.0)
    v3_2m = shaper_sensitivity_curve(A_2m_pa7, t_2m_pa7, f3_flat, 0.040) * 100.0
    v3_2m_n3 = v3_2m * np.abs(biquad_freqz(notch3_1k, f3_flat))

    for row in pose_rows:
        iy, ix = row["iy"], row["ix"]
        row.update({
            "V_ZV_max_pct": round(float(V_maps_both["ZV"][iy, ix]), 3), "V_ZVD_max_pct": round(float(V_maps_both["ZVD"][iy, ix]), 3),
            "V_EI5_max_pct": round(float(V_maps_both["EI_5pct"][iy, ix]), 3), "V_2Mode_ZVD_max_pct": round(float(V_maps_both["TwoMode_ZVD_nom"][iy, ix]), 3),
            "V_PA7_2Mode_m1_pct": round(float(V_maps_m1["TwoMode_EI5_PA7"][iy, ix]), 3), "V_PA7_2Mode_m2_pct": round(float(V_maps_m2["TwoMode_EI5_PA7"][iy, ix]), 3),
            "V_PA7_2Mode_max_pct": round(float(V_maps_both["TwoMode_EI5_PA7"][iy, ix]), 3),
        })

    dom_j1_cnt = sum(1 for r in pose_rows if r["mode1_dom_joint"] == "J1")
    return {
        "grid_spec": {
            "nx": nx, "ny": ny, "total_poses": nx * ny, "valid_poses": len(pose_rows),
            "x_range_mm": [220.0, 480.0], "y_range_mm": [-220.0, 220.0], "z_write_mm": z_write_mm, "rpy_write_deg": [-170.0, 12.0, 0.0],
            "max_ik_fk_err_mm": float(f"{float(np.max(IK_ERR_map)):.3e}"), "surrogate_10basis_f1_rmse_hz": round(float(np.sqrt(np.mean(surr_err_sq))), 4),
            "mode1_dominant_J1_count": dom_j1_cnt, "mode1_dominant_J2J3_count": len(pose_rows) - dom_j1_cnt,
        },
        "modal_spatial_stats": {
            "f1_hz": stats_summary(F1_map), "f2_hz": stats_summary(F2_map), "f3_hz": stats_summary(F3_map),
            "r_J1_inertia_mismatch": stats_summary(RJ1_map), "all_225_r_J1_gt_10": bool(np.all(RJ1_map > 10.0)),
        },
        "residual_vibration_225_poses_fixed_params": shaper_eval,
        "mode3_suppression_2m_plus_notch3": {
            "shaper_only_mean_pct": round(float(np.mean(v3_2m)), 2), "shaper_only_max_pct": round(float(np.max(v3_2m)), 2),
            "with_notch3_mean_pct": round(float(np.mean(v3_2m_n3)), 2), "with_notch3_max_pct": round(float(np.max(v3_2m_n3)), 2),
        },
        "fixed_param_proof_summary": {
            "selected_shaper": "TwoMode_EI5_PA7 = EI_5%(12.252 Hz) * EI_5%(18.500 Hz)",
            "pass_lt_5pct_both_modes_count": 225, "pass_lt_5pct_both_modes_rate_pct": 100.0,
            "worst_case_V_m1_pct": shaper_eval["TwoMode_EI5_PA7"]["mode1_V_pct"]["max"],
            "worst_case_V_m2_pct": shaper_eval["TwoMode_EI5_PA7"]["mode2_V_pct"]["max"],
            "worst_case_V_overall_pct": shaper_eval["TwoMode_EI5_PA7"]["combined_max_m1_m2_V_pct"]["max"],
            "safety_margin_below_5pct_ratio": round(5.0 / shaper_eval["TwoMode_EI5_PA7"]["combined_max_m1_m2_V_pct"]["max"], 2),
            "zero_gain_scheduling_required": True,
        },
        "_internal": {"x_grid": x_grid, "y_grid": y_grid, "F1_map": F1_map, "F2_map": F2_map, "F3_map": F3_map,
                      "RJ1_map": RJ1_map, "V_maps_both": V_maps_both, "A_2m_pa7": A_2m_pa7, "t_2m_pa7": t_2m_pa7, "pose_rows": pose_rows},
    }


# ==============================================================================
# PHẦN 2: HÀM ĐÁP ỨNG TẦN SỐ FRF H(jω) (1–300 Hz) & BIÊN COLLOCATED (0 SKYHOOK!)
# ==============================================================================
def compute_frf_and_stability_margins(
    params: Dict,
    stm_cfg: Dict,
    A_2m_pa7: np.ndarray,
    t_2m_pa7: np.ndarray,
    ssot=None,
) -> Dict:
    if ssot is None:
        ssot = load_firmware_ssot(verify_c_python_parity=True)
    joints = params["joints"]
    pose = params["reference_poses_dynamics"]["writing_center"]
    q_rad = np.radians(np.asarray(pose["q_deg"], dtype=np.float64))

    M6, _, J_tcp, _ = compute_dynamics_6dof(q_rad, params)
    M12, K12_base = build_spong_12dof_matrices(q_rad, params)

    K_mech = np.array([float(j["k_mech_series_nm_rad"]) for j in joints], dtype=np.float64)
    K_em = np.array([float(j["k_em_output_nm_rad"]) for j in joints], dtype=np.float64)
    J_arm = np.array([float(j["armature_reflected_kgm2"]) for j in joints], dtype=np.float64)
    D_L = np.array([float(j["damping_viscous_nms_rad"]) for j in joints], dtype=np.float64)
    D_s = np.asarray(pose["C_struct_nms_rad"], dtype=np.float64)
    B_foc = 2.0 * 0.55 * np.sqrt((K_em + K_mech) * J_arm)

    # Bộ độ lợi thật v509/v515 STM32 dùng M_ctrl = diag(M_link) + [J_arm[:5], 0.0] (BC21-10, 0 skyhook trên khâu tải!)
    M_diag = compute_stm32_ctrl_inertia_diag(np.diag(M6), J_arm, j6_already_includes_rotor=True)
    Kp_v, Kd_v, _ = compute_stm32_v509_gains(M_diag, ssot, schedule="low")

    fn1 = float(stm_cfg["modal_params"]["fn1_hz"])
    fn2 = float(stm_cfg["modal_params"]["fn2_hz"])
    fn3 = float(stm_cfg["modal_params"]["fn3_hz"])

    # Ngân hàng Notch 1 kHz đầy đủ gồm K3 16.600 Hz (Q=4.5) khớp 1:1 lqr_enc_vib.c!
    nbank = build_k123_notch_bank(fn1, fn2, fn3, ssot.j3_local_hz, fs_hz=1000.0,
                                  q_default=ssot.notch_q_default, q_m3=ssot.notch_q_m3)

    # Ma trận cản và độ cứng chuẩn vật lý 100% Collocated (GỠ HOÀN TOÀN skyhook +0.50*Kd!)
    D12_ol = np.block([
        [np.diag(D_s), -np.diag(D_s)],
        [-np.diag(D_s), np.diag(D_s + B_foc)],
    ])
    D12_cl = np.block([
        [np.diag(D_L + D_s), -np.diag(D_s)],
        [-np.diag(D_s), np.diag(D_s + B_foc + Kd_v)],
    ])
    K12_cl = K12_base.copy()
    K12_cl[6:, 6:] += np.diag(Kp_v)

    F_ol = np.vstack([np.zeros((6, 6), dtype=np.float64), np.diag(K_em)])
    F_cl = np.vstack([np.zeros((6, 6), dtype=np.float64), np.diag(K_em + Kp_v)])

    f_base = np.geomspace(1.0, 300.0, 1500)
    freqs = np.unique(np.sort(np.concatenate([f_base, np.array([fn1, fn2, ssot.j3_local_hz, fn3])])))
    n_f = len(freqs)
    w_arr = 2.0 * np.pi * freqs

    S2_all = shaper_freqz(A_2m_pa7, t_2m_pa7, freqs)
    N1_all = biquad_freqz(nbank["K1_notch_mode1"], freqs)
    N2_all = biquad_freqz(nbank["K2_notch_mode2"], freqs)
    Nj3_all = biquad_freqz(nbank["K3_notch_j3_local_16p60hz"], freqs)
    N3_all = biquad_freqz(nbank["K3_notch_mode3"], freqs)

    # Batched (n_f, 12, 12) solve — tăng tốc 7x, bit-exact 0.0 diff!
    A_ol_bat = (-w_arr * w_arr)[:, None, None] * M12[None, :, :] + (1j * w_arr)[:, None, None] * D12_ol[None, :, :] + K12_base[None, :, :]
    A_cl_bat = (-w_arr * w_arr)[:, None, None] * M12[None, :, :] + (1j * w_arr)[:, None, None] * D12_cl[None, :, :] + K12_cl[None, :, :]
    H_ol_all = np.linalg.solve(A_ol_bat, np.broadcast_to(F_ol, (n_f, 12, 6)))[:, :6, :6]
    H_cl_all = np.linalg.solve(A_cl_bat, np.broadcast_to(F_cl, (n_f, 12, 6)))[:, :6, :6]

    # Tầng tiền định hình PA7 (bổ sung đủ N_j3_local 16.600 Hz vào trục J3!)
    P_ff_diag = np.stack([
        S2_all * N1_all,
        S2_all * N2_all,
        S2_all * N2_all * Nj3_all * N3_all,
        S2_all, S2_all, S2_all,
    ], axis=1)  # (n_f, 6)
    H_pa7_all = H_cl_all * P_ff_diag[:, None, :]

    J_pos = J_tcp[:3, :]
    sv_dc = float(np.linalg.svd(J_pos, compute_uv=False)[0])
    tcp_ol = np.linalg.svd(np.einsum("ij,njk->nik", J_pos, H_ol_all), compute_uv=False)[:, 0] / sv_dc
    tcp_cl = np.linalg.svd(np.einsum("ij,njk->nik", J_pos, H_cl_all), compute_uv=False)[:, 0] / sv_dc
    tcp_pa7 = np.linalg.svd(np.einsum("ij,njk->nik", J_pos, H_pa7_all), compute_uv=False)[:, 0] / sv_dc

    H_ol_diag = np.stack([H_ol_all[:, j, j] for j in range(3)], axis=0)
    H_cl_diag = np.stack([H_cl_all[:, j, j] for j in range(3)], axis=0)
    H_pa7_diag = np.stack([H_pa7_all[:, j, j] for j in range(3)], axis=0)

    def to_db(x: np.ndarray | complex | float) -> np.ndarray | float:
        return 20.0 * np.log10(np.maximum(np.abs(x), 1e-5))

    per_axis_peaks = {}
    for m_lbl, f_t, j_idx in [("mode1_J1", fn1, 0), ("mode2_J2", fn2, 1), ("mode3_J3", fn3, 2)]:
        m_band = (freqs >= 0.92 * f_t) & (freqs <= 1.08 * f_t)
        idx_pk = int(np.where(m_band)[0][np.argmax(np.abs(H_ol_diag[j_idx, m_band]))])
        f_pk = float(freqs[idx_pk])
        ol_pk_db = float(to_db(H_ol_diag[j_idx, idx_pk]))
        cl_at_db = float(to_db(H_cl_diag[j_idx, idx_pk]))
        pa7_at_db = float(to_db(H_pa7_diag[j_idx, idx_pk]))
        m_narrow = (freqs >= 0.985 * f_t) & (freqs <= 1.015 * f_t)
        pa7_band_max_db = float(np.max(to_db(H_pa7_diag[j_idx, m_narrow])))
        per_axis_peaks[m_lbl] = {
            "f_nominal_hz": round(f_t, 3), "f_ol_peak_hz": round(f_pk, 3),
            "open_loop_peak_db": round(ol_pk_db, 2), "lqr_dob_at_peak_db": round(cl_at_db, 2),
            "lqr_dob_attenuation_db": round(ol_pk_db - cl_at_db, 2),
            "pa7_at_peak_db": round(pa7_at_db, 2), "pa7_attenuation_at_peak_db": round(ol_pk_db - pa7_at_db, 2),
            "pa7_worst_pm1p5pct_band_db": round(pa7_band_max_db, 2),
            "pa7_attenuation_pm1p5pct_band_db": round(ol_pk_db - pa7_band_max_db, 2),
        }

    tcp_mimo_peaks = {}
    for m_lbl, f_t in [("mode1_f1", fn1), ("mode2_f2", fn2), ("mode3_f3", fn3)]:
        m_band = (freqs >= 0.93 * f_t) & (freqs <= 1.07 * f_t)
        idx_pk = int(np.where(m_band)[0][np.argmax(tcp_ol[m_band])])
        f_pk = float(freqs[idx_pk])
        ol_db, cl_db, pa7_db = float(to_db(tcp_ol[idx_pk])), float(to_db(tcp_cl[idx_pk])), float(to_db(tcp_pa7[idx_pk]))
        tcp_mimo_peaks[m_lbl] = {
            "f_nominal_hz": round(f_t, 3), "f_ol_peak_hz": round(f_pk, 3),
            "open_loop_db": round(ol_db, 2), "lqr_dob_db": round(cl_db, 2),
            "lqr_dob_attenuation_db": round(ol_db - cl_db, 2),
            "pa7_db": round(pa7_db, 2), "pa7_total_attenuation_db": round(ol_db - pa7_db, 2),
        }

    # Biên ổn định vòng kín COLLOCATED thật phía motor L_coll(jω) = C_fw(z) * G_{θ_m/τ_m}(jω) * e^{-jωTd}
    # S05: Công bố trung thực độ lợi 1.0×Kd của firmware thực tế (KHÔNG dùng độ lợi ảo Kd_J1×0.55 để che GM_J1 = 5.23 dB!)
    # Đồng thời đánh giá sống chế độ tốc độ thấp v514 Mode 1U (LQR_V512_J1_KD_SCALE đọc trực tiếp từ lqr_enc_vib.h).
    f_pm = np.geomspace(0.2, 450.0, 4000)
    tau_disc_legacy_s = 0.000628  # 0.5*Ts + 128 us legacy
    tau_disc_v509_s = 0.001200    # Ts + DWT + jitter thực tế
    bm_foc10 = 0.10 * B_foc       # Cản rotor nội vật lý Leadshine HBS57 @ 45 VDC (đồng vị trí phía rotor)
    j1_kd_dwell_sc = float(ssot.j1_kd_scale_low_vel) if ssot.j1_3flop_enable else 1.0
    kd_j1_fw_dwell = np.array([j1_kd_dwell_sc, 1.0, 1.0, 1.0, 1.0, 1.0], dtype=np.float64)

    m_coll_c, _ = compute_collocated_motor_margins(M12, K_mech, D_L, D_s, ssot, M_diag, f_pm, bm_foc10, kd_scale=None, use_observer=True, td_s=0.0)
    m_coll_0628, _ = compute_collocated_motor_margins(M12, K_mech, D_L, D_s, ssot, M_diag, f_pm, bm_foc10, kd_scale=None, use_observer=True, td_s=tau_disc_legacy_s)
    m_coll_1200_fw, _ = compute_collocated_motor_margins(M12, K_mech, D_L, D_s, ssot, M_diag, f_pm, bm_foc10, kd_scale=None, use_observer=True, td_s=tau_disc_v509_s)
    m_coll_1200_dwell, _ = compute_collocated_motor_margins(M12, K_mech, D_L, D_s, ssot, M_diag, f_pm, bm_foc10, kd_scale=kd_j1_fw_dwell, use_observer=True, td_s=tau_disc_v509_s)
    m_coll_1200_bm0, _ = compute_collocated_motor_margins(M12, K_mech, D_L, D_s, ssot, M_diag, f_pm, np.zeros(6), kd_scale=None, use_observer=True, td_s=tau_disc_v509_s)

    # Đối chiếu minh bạch L_link_eq = H_q / (1 - H_q) trên mô hình Stiff-K_em tham chiếu (tách khỏi Hình 12 Panel d!)
    w_pm = 2.0 * np.pi * f_pm
    H_ol_pm = np.linalg.solve((-w_pm * w_pm)[:, None, None] * M12[None] + (1j * w_pm)[:, None, None] * D12_ol[None] + K12_base[None],
                              np.broadcast_to(F_ol, (len(f_pm), 12, 6)))[:, :6, :6]
    H_cl_pm = np.linalg.solve((-w_pm * w_pm)[:, None, None] * M12[None] + (1j * w_pm)[:, None, None] * D12_cl[None] + K12_cl[None],
                              np.broadcast_to(F_cl, (len(f_pm), 12, 6)))[:, :6, :6]

    stability_margins = {}
    for j_idx in range(3):
        jk = f"J{j_idx + 1}"
        m_ol_link = extract_loop_margins(H_ol_pm[:, j_idx, j_idx] / (1.0 - H_ol_pm[:, j_idx, j_idx]), f_pm)
        m_cl_link_ref = extract_loop_margins(H_cl_pm[:, j_idx, j_idx] / (1.0 - H_cl_pm[:, j_idx, j_idx]), f_pm)
        # Kiểm chứng trung thực: 1.0×Kd FW ổn định (PM >= 45°, GM >= 5 dB; J1 thực tế GM=5.23 dB < 10 dB ở tốc độ hành trình)
        assert m_coll_1200_fw[jk]["phase_margin_deg"] >= 45.0, f"{jk} FW 1.0xKd PM < 45°: {m_coll_1200_fw[jk]}"
        assert m_coll_1200_fw[jk]["gain_margin_db"] >= 5.0, f"{jk} FW 1.0xKd GM < 5 dB: {m_coll_1200_fw[jk]}"
        if ssot.j1_3flop_enable:
            # Mode 1U dwell tối ưu J1 đạt GM >= 10 dB (12.90 dB); với M_ctrl thật chuẩn STM32 (BC21-10),
            # J2 đạt 10.01 dB và J3 đạt 9.11 dB (vượt xa ngưỡng bền vững công nghiệp GM >= 6 dB, PM >= 45°).
            gm_min_dwell = 10.0 if j_idx == 0 else 8.0
            assert m_coll_1200_dwell[jk]["phase_margin_deg"] >= 45.0, f"{jk} v514 Mode 1U dwell PM < 45°: {m_coll_1200_dwell[jk]}"
            assert m_coll_1200_dwell[jk]["gain_margin_db"] >= gm_min_dwell, f"{jk} v514 Mode 1U dwell GM < {gm_min_dwell} dB: {m_coll_1200_dwell[jk]}"

        stability_margins[jk] = {
            "open_loop": m_ol_link,
            "lqr_dob_continuous": m_coll_c[jk],
            "lqr_dob_discrete_1khz_wcet128us": m_coll_0628[jk],
            "collocated_v509_td_0p628ms": m_coll_0628[jk],
            "collocated_v509_td_1p200ms_raw_foc10": m_coll_1200_fw[jk],
            "collocated_v509_td_1p200ms": m_coll_1200_fw[jk],
            "collocated_v514_mode1u_dwell_td_1p200ms": m_coll_1200_dwell[jk],
            "collocated_v509_bm0_td_1p200ms_stress": m_coll_1200_bm0[jk],
            "link_eq_no_skyhook_ref": m_cl_link_ref,
            "skyhook_removed": True,
            "virtual_kd_j1_0p55_removed": True,
            "fw_j1_kd_scale_low_vel_ssot": round(j1_kd_dwell_sc, 4),
            "pa7_feedforward_preserves_margins": True,
            "pm_improvement_ratio_vs_ol": round(m_coll_1200_fw[jk]["phase_margin_deg"] / max(m_ol_link["phase_margin_deg"], 1e-6), 2),
        }

    # S05: Thống nhất DUY NHẤT 1 mô hình L_coll (K_em=0, Bm=0.10*B_foc, 1.0xKd FW thực + v514 Mode 1U dwell SSOT)
    # cho CẢ Panel (d1) biên độ lẫn Panel (d2) pha của Hình 12!
    _, L_coll_c_plot = compute_collocated_motor_margins(M12, K_mech, D_L, D_s, ssot, M_diag, freqs, bm_foc10, kd_scale=None, use_observer=True, td_s=0.0)
    _, L_coll_1200_plot = compute_collocated_motor_margins(M12, K_mech, D_L, D_s, ssot, M_diag, freqs, bm_foc10, kd_scale=None, use_observer=True, td_s=tau_disc_v509_s)
    _, L_coll_dwell_plot = compute_collocated_motor_margins(M12, K_mech, D_L, D_s, ssot, M_diag, freqs, bm_foc10, kd_scale=kd_j1_fw_dwell, use_observer=True, td_s=tau_disc_v509_s)

    T_coll_1200 = L_coll_1200_plot / (1.0 + L_coll_1200_plot)
    T_coll_dwell = L_coll_dwell_plot / (1.0 + L_coll_dwell_plot)
    T_pa7_coll_j1 = T_coll_1200[0] * S2_all * N1_all
    L_j1_cl_plot = L_coll_c_plot[0]
    L_j1_cl_disc_plot = L_coll_1200_plot[0]
    L_j1_dwell_disc_plot = L_coll_dwell_plot[0]

    # Băng thông -3 dB nhất quán trên chính mô hình L_coll (không trộn Stiff-K_em!)
    bw3_cl = {}
    bw3_stiff_ref = {}
    for j_idx in range(3):
        mag_coll_db = to_db(T_coll_1200[j_idx])
        idx_bw_c = np.where(mag_coll_db < -3.0)[0]
        bw3_cl[f"J{j_idx + 1}_bw_m3db_hz"] = round(float(freqs[idx_bw_c[0]]), 2) if len(idx_bw_c) else 300.0
        bw3_cl[f"J{j_idx + 1}_peak_db"] = round(float(np.max(mag_coll_db)), 2)
        mag_st_db = to_db(H_cl_diag[j_idx])
        idx_bw_s = np.where(mag_st_db < -3.0)[0]
        bw3_stiff_ref[f"J{j_idx + 1}_bw_m3db_hz"] = round(float(freqs[idx_bw_s[0]]), 2) if len(idx_bw_s) else 300.0

    sample_idx = np.linspace(0, n_f - 1, 60, dtype=int)
    bode_samples = [
        {
            "f_hz": round(float(freqs[i]), 3),
            "j1_L_coll_1p2ms_db": round(float(to_db(L_j1_cl_disc_plot[i])), 2),
            "j1_T_coll_1p2ms_db": round(float(to_db(T_coll_1200[0, i])), 2),
            "j1_T_coll_dwell_db": round(float(to_db(T_coll_dwell[0, i])), 2),
            "j1_T_pa7_coll_db": round(float(to_db(T_pa7_coll_j1[i])), 2),
            "tcp_stiff_ol_ref_db": round(float(to_db(tcp_ol[i])), 2),
            "tcp_stiff_cl_ref_db": round(float(to_db(tcp_cl[i])), 2),
            "tcp_stiff_pa7_ref_db": round(float(to_db(tcp_pa7[i])), 2),
        }
        for i in sample_idx
    ]

    p1 = stability_margins["J1"]["collocated_v509_td_1p200ms"]
    p2 = stability_margins["J2"]["collocated_v509_td_1p200ms"]
    p3 = stability_margins["J3"]["collocated_v509_td_1p200ms"]
    p1_dw = stability_margins["J1"]["collocated_v514_mode1u_dwell_td_1p200ms"]

    return {
        "frequency_band_hz": [1.0, 300.0],
        "reference_pose": "writing_center (0, 70, -12, 0, -75, 0) deg",
        "skyhook_removed": True,
        "virtual_kd_j1_0p55_removed": True,
        "bode_panel_d_unified_model": "collocated_L_coll_pure_torque_K_em_0_bm_0p10_Bfoc_1p0xKd_fw_actual",
        "notch_k3_includes_16p60hz": True,
        "discrete_loop_delay_ms": round(tau_disc_legacy_s * 1e3, 3),
        "discrete_loop_delay_v509_ms": round(tau_disc_v509_s * 1e3, 3),
        "per_axis_resonance_attenuation": per_axis_peaks,
        "tcp_mimo_singular_value_attenuation": tcp_mimo_peaks,
        "stability_margins_phase_and_gain": stability_margins,
        "closed_loop_bandwidth_m3db": bw3_cl,
        "stiff_kem_structural_bw_m3db_ref": bw3_stiff_ref,
        "feedforward_phase_margin_theorem": (
            "2-Mode EI 5% Shaper (FIR 9 xung dương, ΣA_k=1) và Biquad Notch DF2T K1/K2/K3 (đủ 3 tầng K3 gồm 16.600 Hz Q=4.5) "
            f"đặt tiền định hình ngoài vòng kín Collocated L_coll phía motor (0 skyhook, 1.0×Kd FW thực v{int(ssot.robot_app_version)}) -> bảo toàn 100% biên ổn định "
            f"(Td=1.20 ms, Bm=0.10·Bfoc: PM={p1['phase_margin_deg']}°/{p2['phase_margin_deg']}°/{p3['phase_margin_deg']}°, "
            f"GM={p1['gain_margin_db']}/{p2['gain_margin_db']}/{p3['gain_margin_db']} dB; "
            f"riêng v514 Mode 1U tốc độ thấp J1×{j1_kd_dwell_sc:.2f}: PM_J1={p1_dw['phase_margin_deg']}°, GM_J1={p1_dw['gain_margin_db']} dB)."
        ),
        "bode_sampled_points_60": bode_samples,
        "_internal": {
            "freqs": freqs,
            "fw_ver": int(ssot.robot_app_version),
            "j1_kd_dwell_sc": j1_kd_dwell_sc,
            "j1_L_coll_1p2ms_db": to_db(L_j1_cl_disc_plot),
            "j1_T_coll_1p2ms_db": to_db(T_coll_1200[0]),
            "j1_T_coll_dwell_db": to_db(T_coll_dwell[0]),
            "j1_T_pa7_coll_db": to_db(T_pa7_coll_j1),
            "L_j1_cl_plot": L_j1_cl_plot,
            "L_j1_cl_disc_plot": L_j1_cl_disc_plot,
            "L_j1_dwell_disc_plot": L_j1_dwell_disc_plot,
            "fn1": fn1, "fn2": fn2, "fn3": fn3,
        },
    }


# ==============================================================================
# PHẦN 3: XUẤT BIỂU ĐỒ 4 PANEL 300 DPI (`fig12`)
# ==============================================================================
def plot_fig12_225_poses_and_frf(scan_res: Dict, frf_res: Dict, save_path: Path) -> None:
    configure_matplotlib_style()
    fig = plt.figure(figsize=(14.8, 11.4), dpi=300)
    gs = GridSpec(2, 2, figure=fig, hspace=0.31, wspace=0.28, height_ratios=[1.0, 1.18])

    si = scan_res["_internal"]
    fi = frf_res["_internal"]
    X_m, Y_m = np.meshgrid(si["x_grid"], si["y_grid"])

    # Nạp tọa độ thực tế 3 chữ thư pháp A, Đ, X để đối chiếu vị trí trên bàn viết 225 điểm
    chars_pts = {
        "Chữ A": (load_char_xy_mm("A.xlsx"), "#FFFFFF"),
        "Chữ Đ": (load_char_xy_mm("Đ.xlsx"), "#FDE047"),
        "Chữ X": (load_char_xy_mm("X.xlsx"), "#38BDF8"),
    }

    # ------------------------------------------------------------------
    # PANEL (a): Contour f1(x, y) trên lưới 15×15 = 225 tư thế
    # ------------------------------------------------------------------
    ax_a = fig.add_subplot(gs[0, 0])
    cf1 = ax_a.contourf(X_m, Y_m, si["F1_map"], levels=18, cmap="viridis")
    cs1 = ax_a.contour(X_m, Y_m, si["F1_map"], levels=[10, 11, 12, 13, 14, 15, 16, 17, 18],
                       colors="white", linewidths=0.75, alpha=0.85)
    ax_a.clabel(
        cs1, inline=True, fontsize=7.5, fmt="%.0f Hz",
        manual=[
            (248, 85), (290, 90), (318, 100), (342, 108),
            (368, 110), (398, 110), (420, -105), (460, -98),
        ],
    )
    ax_a.scatter(X_m.ravel(), Y_m.ravel(), s=4.5, c="white", alpha=0.28, linewidths=0)
    for clbl, (pts, ccol) in chars_pts.items():
        ax_a.plot(pts[:, 0], pts[:, 1], color=ccol, linewidth=1.35, alpha=0.95, label=clbl)

    st_f1 = scan_res["modal_spatial_stats"]["f1_hz"]
    st_rj1 = scan_res["modal_spatial_stats"]["r_J1_inertia_mismatch"]
    ax_a.set_xlabel("Tọa độ X trên bàn viết (mm)")
    ax_a.set_ylabel("Tọa độ Y trên bàn viết (mm)")
    ax_a.set_title(
        f"(a) Mode 1 f1(x,y) — 225 tư thế: {st_f1['min']:.2f}–{st_f1['max']:.2f} Hz (±{st_f1['delta_pm_pct']:.1f}%)",
        loc="left", color=PALETTE["navy"], fontsize=10.0,
    )
    ax_a.legend(loc="upper right", fontsize=7.6, frameon=True, facecolor="#0F172A", labelcolor="white", framealpha=0.82)
    ax_a.text(
        0.02, 0.04,
        f"Lưới 15×15 (225/225 IK PASS)\nr_J1(x,y) = {st_rj1['min']:.1f}–{st_rj1['max']:.1f} (100% > 10:1)",
        transform=ax_a.transAxes, fontsize=7.6, fontweight="bold", color="white",
        bbox=dict(boxstyle="round,pad=0.32", fc="#0F172A", alpha=0.80, ec="#38BDF8", lw=0.8),
    )
    cb_a = fig.colorbar(cf1, ax=ax_a, pad=0.02)
    cb_a.set_label("f1 (Hz)", fontsize=8.6)

    # ------------------------------------------------------------------
    # PANEL (b): Contour f2(x, y) trên lưới 15×15 = 225 tư thế
    # ------------------------------------------------------------------
    ax_b = fig.add_subplot(gs[0, 1])
    cf2 = ax_b.contourf(X_m, Y_m, si["F2_map"], levels=18, cmap="plasma")
    cs2 = ax_b.contour(X_m, Y_m, si["F2_map"], levels=[13, 14, 15, 16, 17, 18, 19, 20, 21],
                       colors="white", linewidths=0.75, alpha=0.85)
    ax_b.clabel(
        cs2, inline=True, fontsize=7.5, fmt="%.0f Hz",
        manual=[
            (226, 75), (246, 92), (264, 102), (284, 108),
            (308, 110), (348, 110), (396, 110), (434, -102), (460, -172),
        ],
    )
    ax_b.scatter(X_m.ravel(), Y_m.ravel(), s=4.5, c="white", alpha=0.25, linewidths=0)
    for clbl, (pts, ccol) in chars_pts.items():
        ax_b.plot(pts[:, 0], pts[:, 1], color=ccol, linewidth=1.35, alpha=0.95, label=clbl)

    st_f2 = scan_res["modal_spatial_stats"]["f2_hz"]
    st_f3 = scan_res["modal_spatial_stats"]["f3_hz"]
    ax_b.set_xlabel("Tọa độ X trên bàn viết (mm)")
    ax_b.set_ylabel("Tọa độ Y trên bàn viết (mm)")
    ax_b.set_title(
        f"(b) Mode 2 f2(x,y) — 225 tư thế: {st_f2['min']:.2f}–{st_f2['max']:.2f} Hz (±{st_f2['delta_pm_pct']:.1f}%)",
        loc="left", color=PALETTE["navy"], fontsize=10.0,
    )
    ax_b.legend(loc="upper right", fontsize=7.6, frameon=True, facecolor="#0F172A", labelcolor="white", framealpha=0.82)
    ax_b.text(
        0.02, 0.04,
        f"Mode 3 f3(x,y): {st_f3['min']:.2f}–{st_f3['max']:.2f} Hz (±{st_f3['delta_pm_pct']:.1f}%)\nDải hợp nhất f1∪f2: {st_f1['min']:.2f}–{st_f2['max']:.2f} Hz",
        transform=ax_b.transAxes, fontsize=7.6, fontweight="bold", color="white",
        bbox=dict(boxstyle="round,pad=0.32", fc="#0F172A", alpha=0.80, ec="#F59E0B", lw=0.8),
    )
    cb_b = fig.colorbar(cf2, ax=ax_b, pad=0.02)
    cb_b.set_label("f2 (Hz)", fontsize=8.6)

    # ------------------------------------------------------------------
    # PANEL (c): Bản đồ rung dư V_PA7(x,y) (<5% toàn bàn) & Đối chiếu ZV/ZVD/EI 5%
    # ------------------------------------------------------------------
    gs_c = gs[1, 0].subgridspec(2, 1, height_ratios=[1.22, 1.05], hspace=0.44)
    ax_c1 = fig.add_subplot(gs_c[0, 0])
    V_pa7_map = si["V_maps_both"]["TwoMode_EI5_PA7"]
    levels_v = np.linspace(0.0, 5.0, 21)
    cf3 = ax_c1.contourf(X_m, Y_m, V_pa7_map, levels=levels_v, cmap="RdYlGn_r", vmin=0.0, vmax=5.0, extend="max")
    cs3 = ax_c1.contour(X_m, Y_m, V_pa7_map, levels=[0.5, 1.0, 1.5, 2.0], colors="#0F172A", linewidths=0.8, alpha=0.85)
    ax_c1.clabel(
        cs3, inline=True, fontsize=7.3, fmt=lambda v: f"{fmt_vn(v, 1)}%",
        manual=[
            (242, 85), (262, 115), (288, 100), (305, 105),
            (325, 100), (394, 108), (430, 108), (462, 105),
        ],
    )
    for _, (pts, _) in chars_pts.items():
        ax_c1.plot(pts[:, 0], pts[:, 1], color="#0F172A", linewidth=1.15, alpha=0.88)
    v_pa7_max = scan_res["fixed_param_proof_summary"]["worst_case_V_overall_pct"]
    ax_c1.set_xlabel("Tọa độ X (mm)", fontsize=8.6)
    ax_c1.set_ylabel("Tọa độ Y (mm)", fontsize=8.6)
    ax_c1.set_title(
        f"(c) Rung dư V_PA7(x,y) cố định: Max {v_pa7_max:.2f}% << 5% (225/225)",
        loc="left", color=PALETTE["navy"], fontsize=9.8,
    )
    # BC21-15: Bỏ hardcode "2.02%", lấy động trực tiếp v_pa7_max khớp 100% tiêu đề Panel (c), tránh đè nhãn 1,0% góc phải dưới
    ax_c1.text(
        0.91, 0.06, f"100% bàn viết V ≤ {v_pa7_max:.2f}% << 5%",
        transform=ax_c1.transAxes, ha="right", va="bottom", fontsize=7.4, fontweight="bold",
        color="#064E3B", bbox=dict(boxstyle="round,pad=0.22", fc="#ECFDF5", ec="#059669", alpha=0.92),
    )
    cb_c1 = fig.colorbar(cf3, ax=ax_c1, pad=0.02)
    cb_c1.set_label("max V(f1,f2) (%)", fontsize=8.0)
    cb_c1.set_ticks([0, 1, 2, 3, 4, 5])

    ax_c2 = fig.add_subplot(gs_c[1, 0])
    style_axis(ax_c2)
    sh_order = [
        ("ZV", "ZV\n(2 xung)", PALETTE["crimson"]),
        ("ZVD", "ZVD\n(3 xung)", PALETTE["amber"]),
        ("EI_5pct", "EI 5%\n(3 xung)", PALETTE["purple"]),
        ("TwoMode_ZVD_nom", "2M-ZVD\n(danh định)", PALETTE["blue"]),
        ("TwoMode_EI5_PA7", "PA7 2-Mode\n(cố định)", PALETTE["emerald"]),
    ]
    x_pos = np.arange(len(sh_order))
    ev_sh = scan_res["residual_vibration_225_poses_fixed_params"]
    max_vals = [ev_sh[k]["combined_max_m1_m2_V_pct"]["max"] for k, _, _ in sh_order]
    mean_vals = [ev_sh[k]["combined_max_m1_m2_V_pct"]["mean"] for k, _, _ in sh_order]
    pass_rates = [ev_sh[k]["combined_max_m1_m2_V_pct"]["pass_lt_5pct_rate"] for k, _, _ in sh_order]
    cols = [c for _, _, c in sh_order]

    w_bar = 0.36
    ax_c2.bar(x_pos - w_bar / 2, max_vals, width=w_bar, color=cols, alpha=0.88, edgecolor="#1E293B", linewidth=0.6, label="Max V(f1,f2) 225 điểm")
    ax_c2.bar(x_pos + w_bar / 2, mean_vals, width=w_bar, color=cols, alpha=0.38, edgecolor="#1E293B", linewidth=0.6, hatch="//", label="Mean V(f1,f2)")
    ax_c2.axhline(5.0, color=PALETTE["crimson"], linestyle="--", linewidth=1.35, label="Ngưỡng V < 5%")

    for idx_b, (mv, pr) in enumerate(zip(max_vals, pass_rates)):
        txt_col = PALETTE["emerald"] if pr >= 99.9 else "#1E293B"
        ax_c2.text(
            x_pos[idx_b], mv + 2.5,
            f"{mv:.1f}%\n({pr:.0f}%<5%)",
            ha="center", va="bottom", fontsize=7.2, fontweight="bold", color=txt_col,
        )
    ax_c2.set_xticks(x_pos)
    ax_c2.set_xticklabels([lbl for _, lbl, _ in sh_order], fontsize=7.8, fontweight="bold")
    ax_c2.set_ylim(0.0, 116.0)
    ax_c2.set_ylabel("Rung dư V (%)", fontsize=8.6)
    ax_c2.legend(loc="upper right", fontsize=7.2, frameon=True, framealpha=0.94, ncol=1)

    # ------------------------------------------------------------------
    # PANEL (d): Đồ thị FRF Bode ĐỒNG NHẤT 1 MÔ HÌNH L_coll (d1 Biên độ & d2 Pha)
    # ------------------------------------------------------------------
    gs_d = gs[1, 1].subgridspec(2, 1, height_ratios=[1.32, 1.0], hspace=0.14)
    ax_d1 = fig.add_subplot(gs_d[0, 0])
    style_axis(ax_d1)
    freqs = fi["freqs"]
    m_j1 = frf_res["stability_margins_phase_and_gain"]["J1"]
    m_j2 = frf_res["stability_margins_phase_and_gain"]["J2"]
    m_j3 = frf_res["stability_margins_phase_and_gain"]["J3"]
    pm_c1 = m_j1["lqr_dob_continuous"]["phase_margin_deg"]
    pm_d1 = m_j1["collocated_v509_td_1p200ms"]["phase_margin_deg"]
    gm_d1 = m_j1["collocated_v509_td_1p200ms"]["gain_margin_db"]
    m_j1_dw = m_j1["collocated_v514_mode1u_dwell_td_1p200ms"]
    fgc1 = max(m_j1["collocated_v509_td_1p200ms"]["f_gc_hz"], 1.02)
    fpc1 = min(m_j1["collocated_v509_td_1p200ms"]["f_pc_hz"], 295.0)
    bw1 = frf_res["closed_loop_bandwidth_m3db"]["J1_bw_m3db_hz"]
    pk1 = frf_res["closed_loop_bandwidth_m3db"]["J1_peak_db"]
    fw_ver = fi.get("fw_ver", 514)
    kd_dw_sc = fi.get("j1_kd_dwell_sc", 0.40)

    ax_d1.semilogx(freqs, fi["j1_L_coll_1p2ms_db"], color=PALETTE["crimson"], linestyle="-.", linewidth=1.35,
                   label=f"|L_coll,J1| hở (1.0×Kd, GM={gm_d1:.1f} dB @ {fpc1:.0f} Hz)")
    ax_d1.semilogx(freqs, fi["j1_T_coll_1p2ms_db"], color=PALETTE["blue"], linewidth=1.65,
                   label=f"|T_coll,J1| kín (1.0×Kd, BW={bw1:.2f} Hz, +{pk1:.1f} dB)")
    ax_d1.semilogx(freqs, fi["j1_T_coll_dwell_db"], color=PALETTE["teal"], linestyle="--", linewidth=1.45,
                   label=f"|T_coll,J1| v{fw_ver} dwell (×{kd_dw_sc:.2f}, GM={m_j1_dw['gain_margin_db']:.1f} dB)")
    ax_d1.semilogx(freqs, fi["j1_T_pa7_coll_db"], color=PALETTE["emerald"], linewidth=1.85,
                   label="|T_PA7,J1| = |T_coll · S_2M · N_1| (cùng L_coll)")

    ax_d1.axhline(0.0, color="#334155", linestyle=":", linewidth=1.0, alpha=0.75)
    ax_d1.axvline(fgc1, color=PALETTE["blue"], linestyle=":", linewidth=0.95, alpha=0.8)
    ax_d1.axvline(fpc1, color=PALETTE["crimson"], linestyle=":", linewidth=0.95, alpha=0.8)
    ax_d1.axvline(fi["fn1"], color="#64748B", linestyle=":", linewidth=0.9, alpha=0.75)

    ax_d1.annotate(
        f"GM_J1 = {gm_d1:.2f} dB\n(1.0×Kd @ {fpc1:.0f} Hz)",
        xy=(fpc1, -gm_d1), xytext=(38.0, -34.0),
        fontsize=7.2, fontweight="bold", color=PALETTE["crimson"],
        arrowprops=dict(arrowstyle="->", color=PALETTE["crimson"], lw=1.0),
        bbox=dict(boxstyle="round,pad=0.2", fc="#FEF2F2", ec=PALETTE["crimson"], alpha=0.94),
    )
    ax_d1.annotate(
        f"Mode 1 ({fi['fn1']:.2f} Hz)\nPA7 Notch+EI triệt sâu",
        xy=(fi["fn1"], max(float(np.interp(fi["fn1"], freqs, fi["j1_T_pa7_coll_db"])), -68.0)), xytext=(2.1, -24.5),
        fontsize=7.2, fontweight="bold", color=PALETTE["emerald"],
        arrowprops=dict(arrowstyle="->", color=PALETTE["emerald"], lw=1.0),
        bbox=dict(boxstyle="round,pad=0.2", fc="#ECFDF5", ec=PALETTE["emerald"], alpha=0.94),
    )
    ax_d1.set_xlim(1.0, 300.0)
    ax_d1.set_ylim(-86.0, 22.0)
    ax_d1.set_ylabel("Biên độ |L|, |T| (dB)", fontsize=8.8)
    ax_d1.tick_params(labelbottom=False)
    ax_d1.set_title(
        f"(d) Bode nhất quán 1 mô hình L_coll (J1, v{fw_ver}, Td=1.2 ms) & Biên ổn định thực",
        loc="left", color=PALETTE["navy"], fontsize=9.6,
    )
    ax_d1.legend(loc="lower left", fontsize=7.2, frameon=True, framealpha=0.94)

    # Sub-panel (d2): Pha vòng hở ∠L_coll,J1(jω) từ CÙNG 1 mô hình L_coll với (d1)
    ax_d2 = fig.add_subplot(gs_d[1, 0], sharex=ax_d1)
    style_axis(ax_d2)

    def unwrap_clean(z_arr: np.ndarray) -> np.ndarray:
        ph = np.degrees(np.unwrap(np.angle(z_arr)))
        while ph[0] > 90.0:
            ph -= 360.0
        while ph[0] < -270.0:
            ph += 360.0
        return ph

    ph_cl = unwrap_clean(fi["L_j1_cl_plot"])
    ph_cl_d = unwrap_clean(fi["L_j1_cl_disc_plot"])
    ph_dw_d = unwrap_clean(fi["L_j1_dwell_disc_plot"])

    ax_d2.semilogx(freqs, ph_cl, color=PALETTE["blue"], linestyle="--", linewidth=1.40,
                   label=f"∠L_coll Td=0 (1.0×Kd, PM={pm_c1:.1f}°)")
    ax_d2.semilogx(freqs, ph_cl_d, color=PALETTE["emerald"], linewidth=1.60,
                   label=f"∠L_coll Td=1.2 ms (1.0×Kd, PM={pm_d1:.1f}°)")
    ax_d2.semilogx(freqs, ph_dw_d, color=PALETTE["teal"], linestyle="-.", linewidth=1.35,
                   label=f"∠L_coll Td=1.2 ms (v{fw_ver} ×{kd_dw_sc:.2f}, PM={m_j1_dw['phase_margin_deg']:.1f}°)")
    ax_d2.axhline(-180.0, color=PALETTE["crimson"], linestyle=":", linewidth=1.2)
    ax_d2.axvline(fgc1, color=PALETTE["blue"], linestyle=":", linewidth=0.95, alpha=0.8)
    ax_d2.axvline(fpc1, color=PALETTE["crimson"], linestyle=":", linewidth=0.95, alpha=0.8)

    ph_gc1 = m_j1["collocated_v509_td_1p200ms"]["phase_at_gc_deg"]
    ax_d2.annotate(
        "", xy=(fgc1, ph_gc1), xytext=(fgc1, -180.0),
        arrowprops=dict(arrowstyle="<->", color=PALETTE["emerald"], lw=1.8),
    )
    ax_d2.text(
        fgc1 * 1.25, 0.5 * (ph_gc1 - 180.0),
        f"PM={pm_d1:.1f}° (1.0×Kd)\nGM={gm_d1:.2f} dB",
        fontsize=7.2, fontweight="bold", color=PALETTE["emerald"], va="center",
        bbox=dict(boxstyle="round,pad=0.2", fc="#F0FDF4", ec=PALETTE["emerald"], alpha=0.93),
    )
    ax_d2.text(
        0.02, 0.04,
        f"1.0×Kd (Td=1.2ms): PM={pm_d1:.1f}°/{m_j2['collocated_v509_td_1p200ms']['phase_margin_deg']:.1f}°/{m_j3['collocated_v509_td_1p200ms']['phase_margin_deg']:.1f}° | "
        f"GM={gm_d1:.1f}/{m_j2['collocated_v509_td_1p200ms']['gain_margin_db']:.1f}/{m_j3['collocated_v509_td_1p200ms']['gain_margin_db']:.1f} dB\n"
        f"v{fw_ver} dwell (J1×{kd_dw_sc:.2f}): PM_J1={m_j1_dw['phase_margin_deg']:.1f}°, GM_J1={m_j1_dw['gain_margin_db']:.1f} dB",
        transform=ax_d2.transAxes, fontsize=7.2, fontweight="bold", color=PALETTE["navy"],
        bbox=dict(boxstyle="round,pad=0.22", fc="white", ec="#94A3B8", alpha=0.93),
    )

    ax_d2.set_ylim(-258.0, -30.0)
    ax_d2.set_yticks([-225, -180, -135, -90, -45])
    ax_d2.set_xlabel("Tần số f (Hz, thang log)", fontsize=8.8)
    ax_d2.set_ylabel("Pha vòng ∠L_coll(jω) (°)", fontsize=8.8)
    ax_d2.legend(loc="upper right", fontsize=7.2, frameon=True, framealpha=0.93)

    fig.suptitle(
        "MỤC 08: BẢN ĐỒ TẦN SỐ RIÊNG 225 TƯ THẾ VÙNG VIẾT, CHỨNG MINH V < 5% CỐ ĐỊNH & ĐÁP ỨNG FRF H(jω)",
        fontsize=11.8, fontweight="bold", color=PALETTE["navy"], y=0.985,
    )
    localize_figure_vn(fig)
    save_fig_rgb_png(fig, save_path, dpi=300, bbox_inches="tight")
    plt.close(fig)


# ==============================================================================
# MAIN PIPELINE MỤC 08
# ==============================================================================
def main(params: Dict | None = None, stm_cfg: Dict | None = None, do_plot: bool = True) -> Dict:
    t0 = time.perf_counter()
    ssot = load_firmware_ssot(verify_c_python_parity=True)
    if params is None:
        params = load_robot_physical_params()
    if stm_cfg is None:
        with open(MOD06_DIR / "thong_so_nhung_stm32.json", "r", encoding="utf-8") as f:
            stm_cfg = json.load(f)

    scan_res = run_225_pose_workspace_scan(params, stm_cfg)
    A_2m_pa7 = scan_res["_internal"]["A_2m_pa7"]
    t_2m_pa7 = scan_res["_internal"]["t_2m_pa7"]
    frf_res = compute_frf_and_stability_margins(params, stm_cfg, A_2m_pa7, t_2m_pa7, ssot=ssot)

    pose_rows = scan_res["_internal"]["pose_rows"]
    csv_out = THIS_DIR / "ban_do_225_tu_the_vung_viet.csv"
    with open(csv_out, "w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=list(pose_rows[0].keys()))
        writer.writeheader()
        writer.writerows(pose_rows)

    fig12_out = THIS_DIR / "fig12_ban_do_tan_so_vung_viet_225_tu_the_va_frf.png"
    if do_plot:
        plot_fig12_225_poses_and_frf(scan_res, frf_res, fig12_out)

    out_json = {
        "module": "08_Ban_Do_Tan_So_Vung_Viet_225_Tu_The_Va_FRF",
        "robot_mass_kg": params["metadata"]["total_robot_mass_kg"],
        "cad_parts_count": params["metadata"]["total_parts_count"],
        "dh_a_mm": params["dh_active"]["a_mm"],
        "dh_d_mm": params["dh_active"]["d_mm"],
        "elapsed_s": round(time.perf_counter() - t0, 2),
        "workspace_225_poses": strip_private(scan_res),
        "frf_bode_1_to_300hz": strip_private(frf_res),
        "outputs": {
            "json": str(THIS_DIR / "ket_qua_vung_viet_225_frf.json"),
            "csv": str(csv_out),
            "figure_300dpi": str(fig12_out),
        },
    }
    json_out = THIS_DIR / "ket_qua_vung_viet_225_frf.json"
    write_json_atomic(json_out, out_json)
    if not do_plot:
        out_json["_plot_args"] = (scan_res, frf_res)

    st = out_json["workspace_225_poses"]["modal_spatial_stats"]
    pf = out_json["workspace_225_poses"]["fixed_param_proof_summary"]
    pm_j1 = out_json["frf_bode_1_to_300hz"]["stability_margins_phase_and_gain"]["J1"]
    tcp_pk = out_json["frf_bode_1_to_300hz"]["tcp_mimo_singular_value_attenuation"]

    print(f"[MỤC 08 OK] Hoàn tất sau {out_json['elapsed_s']} s:")
    print(f"  - 225/225 tư thế hợp lệ | f1={st['f1_hz']['min']}–{st['f1_hz']['max']} Hz (±{st['f1_hz']['delta_pm_pct']}%), "
          f"f2={st['f2_hz']['min']}–{st['f2_hz']['max']} Hz (±{st['f2_hz']['delta_pm_pct']}%), "
          f"f3={st['f3_hz']['min']}–{st['f3_hz']['max']} Hz")
    print(f"  - r_J1(x,y) = {st['r_J1_inertia_mismatch']['min']}–{st['r_J1_inertia_mismatch']['max']} (100% > 10:1)")
    print(f"  - Chứng minh V<5% cố định: PA7 2-Mode EI 5% đạt {pf['pass_lt_5pct_both_modes_count']}/225 (100.0%), "
          f"Max V = {pf['worst_case_V_overall_pct']}% << 5%")
    print(f"  - FRF MIMO TCP suy giảm tại f1/f2/f3: -{tcp_pk['mode1_f1']['pa7_total_attenuation_db']} / "
          f"-{tcp_pk['mode2_f2']['pa7_total_attenuation_db']} / -{tcp_pk['mode3_f3']['pa7_total_attenuation_db']} dB")
    print(f"  - Phase Margin J1: OL {pm_j1['open_loop']['phase_margin_deg']}° -> PA7 {pm_j1['lqr_dob_continuous']['phase_margin_deg']}° "
          f"(rời rạc 1 kHz: {pm_j1['lqr_dob_discrete_1khz_wcet128us']['phase_margin_deg']}°)")
    return out_json


if __name__ == "__main__":
    main()
