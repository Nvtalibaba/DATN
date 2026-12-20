# -*- coding: utf-8 -*-
r"""
MỤC 03: PHÂN TÍCH CỘNG HƯỞNG ĐỘNG CƠ BƯỚC - HỘP SỐ (K1, K2, K3) & ẢNH HƯỞNG VI BƯỚC
Dự án: Robot 6-DOF STM32H723ZGT6 (E:\DATN)

Giải thích định lượng 2 hiện tượng thực tế trên robot:
  (a) Khớp 1 (YK257EC80E1 + GT85C 1:18): Rung lắc ngang khi khởi động & dừng.
  (b) Khớp 2 (60AM30ED + SD64 1:70) & Khớp 3 (57J1880EC + CSF-17-100 1:100):
      Tiếng kêu "ặc ặc" ở vùng tốc độ thấp/trung (cộng hưởng bước f0, phân hài f0/2,
      sóng hài KTE 2x/4x, ma sát bám-trượt Stribeck & va đập khe hở backlash SD64).

Xuất:
  - ket_qua_cong_huong_k1_k2_k3.json
  - fig04_bieu_do_campbell_cong_huong_buoc_va_vi_buoc.png (300 DPI)
  - fig05_giai_thich_lac_k1_va_ac_ac_k2_k3.png (300 DPI)
"""

from __future__ import annotations

import sys
sys.dont_write_bytecode = True

import json
import math
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

THIS_DIR = Path(__file__).resolve().parent
ROOT_SIM_DIR = THIS_DIR.parent
if str(ROOT_SIM_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_SIM_DIR))

from _vib_core import (  # noqa: E402
    LUGRE_SIGMA0_SSOT,
    LUGRE_SIGMA1_SSOT,
    MOD_DIRS,
    PALETTE,
    biquad_freqz,
    build_k123_notch_bank,
    compute_stm32_ctrl_inertia_diag,
    compute_stm32_v509_gains,
    configure_matplotlib_style,
    gen_trapezoidal_cmd,
    load_firmware_ssot,
    load_robot_physical_params,
    localize_figure_vn,
    style_axis,
    write_json_atomic,
)
MOD02_DIR = MOD_DIRS["02"]


def compute_stepper_resonance_k123(params: Dict, modal: Dict) -> Dict:
    """Tính tần số cộng hưởng tự nhiên động cơ bước lai và biểu đồ Campbell cho K1, K2, K3."""
    f_write = modal["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"]
    f_maxr = modal["reference_poses_modal"]["max_reach"]["freqs_6dof_hz"]
    fn_struct = {"mode1_J1": f_write[0], "mode2_J2J3": f_write[1], "mode3_J3": f_write[2]}

    k123 = {}
    for idx in range(3):
        j = params["joints"][idx]
        jname = j["joint"]
        N = float(j["gear_ratio"])
        Nr = float(j["rotor_teeth_Nr"])
        Th = float(j["motor_holding_torque_nm"])
        J_arm = float(j["armature_reflected_kgm2"])
        J_in_motor = J_arm / (N ** 2)  # Quán tính đầu vào tại trục motor (rotor + khớp nối/wave gen)

        M_wr = float(j["M_diag_writing_kgm2"])
        M_mr = float(j["M_diag_max_reach_kgm2"])
        J_eq_wr = J_in_motor + M_wr / (N ** 2)
        J_eq_mr = J_in_motor + M_mr / (N ** 2)

        # Tần số cộng hưởng tự nhiên động cơ bước lai f0 = (1/2pi) * sqrt(Nr*Th / J_eq)
        f0_noload = math.sqrt(Nr * Th / J_in_motor) / (2.0 * math.pi)
        f0_write_full = math.sqrt(Nr * Th / J_eq_wr) / (2.0 * math.pi)
        f0_write_run70 = math.sqrt(Nr * (0.70 * Th) / J_eq_wr) / (2.0 * math.pi)
        f0_maxreach = math.sqrt(Nr * Th / J_eq_mr) / (2.0 * math.pi)

        # Quy đổi ra tốc độ động cơ (RPS) và tốc độ khớp (deg/s) ứng với 200 full-steps/rev
        def fstep_to_rps_deg(f_hz: float) -> Tuple[float, float]:
            rps = f_hz / 200.0
            deg_s = rps * 360.0 / N
            return rps, deg_s

        rps_f0, deg_f0 = fstep_to_rps_deg(f0_write_full)
        rps_f0_half, deg_f0_half = fstep_to_rps_deg(0.5 * f0_write_full)
        rps_f0_run, deg_f0_run = fstep_to_rps_deg(f0_write_run70)

        intersections = []
        target_modes = [("Mode 1 (J1)", f_write[0])] if idx == 0 else [("Mode 2 (J2+J3)", f_write[1]), ("Mode 3 (J3)", f_write[2])]
        for m_lbl, fm in target_modes:
            for order_lbl, order_val in (("KTE 2x", 2.0), ("KTE 4x", 4.0), ("Điện 50x", 50.0)):
                rps_c = fm / order_val
                if 0.05 <= rps_c <= 15.0:
                    intersections.append({"excitation": order_lbl, "target_mode": m_lbl, "freq_hz": round(fm, 2),
                                          "motor_rps": round(rps_c, 3), "motor_rpm": round(rps_c * 60.0, 1), "joint_deg_s": round(rps_c * 360.0 / N, 2)})
        for exc_lbl, ord_v, tgt_f in (("Full-Step 200x -> f0", 200.0, f0_write_full),
                                      ("Half-Step 100x -> f0 (hoặc 200x -> f0/2)", 200.0, 0.5 * f0_write_full),
                                      ("Full-Step 200x -> f0 (70% I)", 200.0, f0_write_run70)):
            rps_c = tgt_f / ord_v
            intersections.append({"excitation": exc_lbl, "target_mode": "Cộng hưởng bước nội tại", "freq_hz": round(tgt_f, 2),
                                  "motor_rps": round(rps_c, 3), "motor_rpm": round(rps_c * 60.0, 1), "joint_deg_s": round(rps_c * 360.0 / N, 2)})

        if idx == 0:
            avoid_bands = [
                {"band_name": "Cộng hưởng bước f0_J1 (200x)", "joint_deg_s": [round(deg_f0 * 0.72, 2), round(deg_f0 * 1.25, 2)], "motor_rps": [round(rps_f0 * 0.72, 3), round(rps_f0 * 1.25, 3)]},
                {"band_name": "KTE 4x kích Mode 1", "joint_deg_s": [round((f_write[0] / 4.0) * 360.0 / N * 0.85, 2), round((f_write[0] / 4.0) * 360.0 / N * 1.15, 2)], "motor_rps": [round(f_write[0] / 4.0 * 0.85, 2), round(f_write[0] / 4.0 * 1.15, 2)]},
            ]
            rec_band = {"joint_deg_s": [6.0, 42.0], "motor_rps": [0.30, 2.10], "note": "Kết hợp bắt buộc S-Curve + ZVD/EI Mode 1 + LQR giảm chấn khi khởi động/dừng (tránh giật J1)"}
        elif idx == 1:
            avoid_bands = [
                {"band_name": "Stick-Slip & cộng hưởng bước f0/2..f0 (kêu 'ặc ặc')", "joint_deg_s": [round(deg_f0_half * 0.75, 2), round(deg_f0 * 1.20, 2)], "motor_rps": [round(rps_f0_half * 0.75, 3), round(rps_f0 * 1.20, 3)]},
                {"band_name": "KTE 4x SD64 kích Mode 2 (14.54 Hz)", "joint_deg_s": [round((f_write[1] / 4.0) * 360.0 / N * 0.85, 2), round((f_write[1] / 4.0) * 360.0 / N * 1.15, 2)], "motor_rps": [round(f_write[1] / 4.0 * 0.85, 2), round(f_write[1] / 4.0 * 1.15, 2)]},
                {"band_name": "KTE 2x SD64 kích Mode 2 (14.54 Hz)", "joint_deg_s": [round((f_write[1] / 2.0) * 360.0 / N * 0.85, 2), round((f_write[1] / 2.0) * 360.0 / N * 1.15, 2)], "motor_rps": [round(f_write[1] / 2.0 * 0.85, 2), round(f_write[1] / 2.0 * 1.15, 2)]},
            ]
            rec_band = {"joint_deg_s": [4.5, 15.0], "motor_rps": [0.88, 2.92], "note": "Bắt buộc 4000 PPR để giảm -20 dB gợn bước; tránh dừng/bò kéo dài trong [1.0, 3.5] deg/s"}
        else:
            avoid_bands = [
                {"band_name": "Stick-Slip & cộng hưởng bước f0/2..f0 (kêu 'ặc ặc')", "joint_deg_s": [round(deg_f0_half * 0.75, 2), round(deg_f0 * 1.20, 2)], "motor_rps": [round(rps_f0_half * 0.75, 3), round(rps_f0 * 1.20, 3)]},
                {"band_name": "KTE 4x Harmonic kích Mode 2 (14.54 Hz)", "joint_deg_s": [round((f_write[1] / 4.0) * 360.0 / N * 0.85, 2), round((f_write[1] / 4.0) * 360.0 / N * 1.15, 2)], "motor_rps": [round(f_write[1] / 4.0 * 0.85, 2), round(f_write[1] / 4.0 * 1.15, 2)]},
                {"band_name": "KTE 2x Harmonic kích Mode 2 & 4x kích Mode 3", "joint_deg_s": [round((f_write[2] / 4.0) * 360.0 / N * 0.85, 2), round((f_write[1] / 2.0) * 360.0 / N * 1.15, 2)], "motor_rps": [round(f_write[2] / 4.0 * 0.85, 2), round(f_write[1] / 2.0 * 1.15, 2)]},
            ]
            rec_band = {"joint_deg_s": [4.0, 11.0], "motor_rps": [1.11, 3.06], "note": "Dùng 4000 PPR + 3 tầng Notch K3 tại 16.60/25.79/14.54 Hz; kẹp tốc độ tối đa DDA 50 kHz ở 12.5 RPS (45 deg/s)"}

        k123[jname] = {
            "motor_model": j["motor_model"], "gearbox_model": j["gearbox_model"], "gear_ratio": N,
            "J_in_motor_kgm2": round(J_in_motor, 8), "J_eq_motor_writing_kgm2": round(J_eq_wr, 8),
            "J_eq_motor_maxreach_kgm2": round(J_eq_mr, 8), "inertia_mismatch_writing": j["inertia_mismatch_writing"],
            "inertia_mismatch_maxreach": j["inertia_mismatch_max_reach"], "f0_stepper_noload_hz": round(f0_noload, 2),
            "f0_stepper_writing_hz": round(f0_write_full, 2), "f0_stepper_writing_70pct_I_hz": round(f0_write_run70, 2),
            "f0_stepper_maxreach_hz": round(f0_maxreach, 2), "f0_half_subharmonic_hz": round(0.5 * f0_write_full, 2),
            "f0_speed_motor_rps": round(rps_f0, 3), "f0_speed_joint_deg_s": round(deg_f0, 2),
            "f0_half_speed_joint_deg_s": round(deg_f0_half, 2), "campbell_intersections": intersections,
            "avoid_speed_bands": avoid_bands, "recommended_speed_band": rec_band,
        }

    return {"structural_modes_writing_hz": fn_struct, "joints_k1_k2_k3": k123}


def analyze_microstepping_levels(params: Dict) -> List[Dict]:
    """Đánh giá định lượng 5 mức vi bước: 400, 800, 1600, 4000, 6400 PPR."""
    ppr_list = [400, 800, 1600, 4000, 6400]
    Nr = 50.0
    R_arm_mm = 410.0
    N1, N2, N3 = 18.0, 70.0, 100.0
    dda_max_hz = float(params["metadata"]["firmware_max_step_hz"])  # 50 kHz
    pvt_max_hz = float(params["metadata"]["pvt_max_step_hz"])       # 200 kHz
    enc_cpr = float(params["metadata"]["encoder_quadrature_cpr"])   # 4000

    base_ripple = math.sin(math.pi * Nr / 400.0)
    rows = []
    for ppr in ppr_list:
        step_deg_motor = 360.0 / ppr
        step_deg_j1 = step_deg_motor / N1
        step_deg_j2 = step_deg_motor / N2
        step_deg_j3 = step_deg_motor / N3
        tcp_quant_j1_um = math.radians(step_deg_j1) * R_arm_mm * 1000.0

        # Biên độ gợn mô-men lượng tử hóa bước góc: Delta_T / T_h ~ sin(Nr * Delta_theta_m / 2) = sin(pi * Nr / PPR)
        torque_ripple_frac = math.sin(math.pi * Nr / ppr)
        ripple_reduction_db = 20.0 * math.log10(torque_ripple_frac / base_ripple)

        v_max_dda_rps = dda_max_hz / ppr
        v_max_pvt_rps = pvt_max_hz / ppr
        # Kiểm tra trần vật lý motor ~16.67 RPS (1000 RPM) có tải trên 45V
        v_eff_dda_j3_deg_s = min(v_max_dda_rps, 13.9) * 360.0 / N3
        v_eff_dda_j2_deg_s = min(v_max_dda_rps, 11.7) * 360.0 / N2

        rows.append({
            "ppr": ppr,
            "microstep_div_vs_200": round(ppr / 200.0, 1),
            "motor_step_deg": round(step_deg_motor, 4),
            "j1_res_deg": round(step_deg_j1, 5),
            "j2_res_deg": round(step_deg_j2, 5),
            "j3_res_deg": round(step_deg_j3, 5),
            "j1_tcp_quant_um_at_410mm": round(tcp_quant_j1_um, 2),
            "step_torque_ripple_pct_Th": round(torque_ripple_frac * 100.0, 2),
            "ripple_vs_400ppr_db": round(ripple_reduction_db, 2),
            "max_motor_rps_at_50khz_dda": round(v_max_dda_rps, 2),
            "max_motor_rps_at_200khz_pvt": round(v_max_pvt_rps, 2),
            "max_j2_deg_s_dda": round(v_eff_dda_j2_deg_s, 2),
            "max_j3_deg_s_dda": round(v_eff_dda_j3_deg_s, 2),
            "ratio_to_4000cpr_encoder": f"{ppr / enc_cpr:.2f}:1",
            "assessment": (
                "KHÔNG KHUYẾN NGHỊ: Bước thô 0.9°, kích mạnh cộng hưởng f0 & tiếng 'ặc ặc'" if ppr == 400 else
                "Tạm ổn tốc độ cao, vẫn còn gợn bước lớn ở tốc độ viết chậm" if ppr == 800 else
                f"Tốt cho vòng hở, giảm {ripple_reduction_db:.2f} dB gợn bước, nhưng lệch tỉ lệ 0.4:1 với Encoder" if ppr == 1600 else
                f"TỐI ƯU KHUYẾN NGHỊ: Giảm {ripple_reduction_db:.2f} dB gợn bước, khớp 1:1 Encoder 4000 CPR, DDA đạt {v_max_dda_rps:.1f} RPS ({int(round(v_max_dda_rps * 60.0))} RPM)" if ppr == 4000 else
                "Dư độ phân giải: DDA 50 kHz bị kẹp tốc độ xuống 7.81 RPS (469 RPM), lệch tỉ lệ 1.6:1 với Encoder"
            ),
        })
    return rows


# ==============================================================================
# MÔ PHỎNG HIỆN TƯỢNG (a): KHỚP 1 LẮC KHI KHỞI ĐỘNG & DỪNG
# ==============================================================================
def simulate_j1_start_stop_oscillation(params: Dict) -> Dict:
    """Mô phỏng 2-mass Spong cho Khớp 1 (GT85C 1:18) khi khởi động & dừng đột ngột."""
    j1 = params["joints"][0]
    K_mech = float(j1["k_mech_series_nm_rad"])
    K_em = float(j1["k_em_output_nm_rad"])
    K_eff = float(j1["k_eff_total_nm_rad"])
    J_arm = float(j1["armature_reflected_kgm2"])
    fc = float(j1["friction_coulomb_nm"])
    zeta = float(j1["zeta_structural_nominal"])

    dt = 0.00025  # 4 kHz RK4 đảm bảo ổn định tuyệt đối cho mode rotor ~225 Hz
    t_total = 1.60
    dist_rad = math.radians(25.0)
    v_max = math.radians(75.0)
    a_max = math.radians(600.0)
    t_vec, th_cmd, thd_cmd = gen_trapezoidal_cmd(dist_rad, v_max, a_max, dt, t_total, return_vel=True)

    # Tìm thời điểm lệnh kết thúc di chuyển
    idx_move_end = int(np.argmax(np.abs(th_cmd - dist_rad) < 1e-9))
    t_move_end = float(t_vec[idx_move_end])

    scenarios = {
        "writing_pose": {"M11": float(j1["M_diag_writing_kgm2"]), "R_arm_mm": 409.0, "label": "Tư thế viết (R=409 mm, M11=1.124 kg·m²)"},
        "max_reach_pose": {"M11": float(j1["M_diag_max_reach_kgm2"]), "R_arm_mm": 714.0, "label": "Tư thế vươn xa (R=714 mm, M11=2.664 kg·m²)"},
    }

    sim_out = {"t_move_end_s": round(t_move_end, 4), "dist_deg": 25.0}
    traces = {"t": t_vec[::4]}  # Lưu mẫu 1 kHz để vẽ biểu đồ

    for key, sc in scenarios.items():
        M11 = sc["M11"]
        R_mm = sc["R_arm_mm"]
        D_struct = 2.0 * zeta * math.sqrt(K_eff * M11)
        D_rot = 2.0 * 0.12 * math.sqrt(K_em * J_arm)  # Cản điện từ cuộn dây / driver

        q, qd, th, thd = 0.0, 0.0, 0.0, 0.0
        q_hist = np.zeros_like(t_vec)

        def deriv(q_, qd_, th_, thd_, thc, thdc):
            tau_el = K_mech * (th_ - q_) + D_struct * (thd_ - qd_)
            tau_f = 0.25 * fc * math.tanh(qd_ / 0.015)  # Ma sát ổ bi nhỏ trong vùng dao động tự do
            qdd = (tau_el - tau_f) / M11
            tau_em = K_em * (thc - th_) + D_rot * (thdc - thd_)
            thdd = (tau_em - tau_el) / J_arm
            return qd_, qdd, thd_, thdd

        for i in range(len(t_vec)):
            q_hist[i] = q
            if i == len(t_vec) - 1:
                break
            thc0, thdc0 = th_cmd[i], thd_cmd[i]
            thc1, thdc1 = th_cmd[i + 1], thd_cmd[i + 1]
            thch, thdch = 0.5 * (thc0 + thc1), 0.5 * (thdc0 + thdc1)

            k1 = deriv(q, qd, th, thd, thc0, thdc0)
            k2 = deriv(q + 0.5 * dt * k1[0], qd + 0.5 * dt * k1[1], th + 0.5 * dt * k1[2], thd + 0.5 * dt * k1[3], thch, thdch)
            k3 = deriv(q + 0.5 * dt * k2[0], qd + 0.5 * dt * k2[1], th + 0.5 * dt * k2[2], thd + 0.5 * dt * k2[3], thch, thdch)
            k4 = deriv(q + dt * k3[0], qd + dt * k3[1], th + dt * k3[2], thd + dt * k3[3], thc1, thdc1)

            q += (dt / 6.0) * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
            qd += (dt / 6.0) * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
            th += (dt / 6.0) * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2])
            thd += (dt / 6.0) * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3])

        err_rad = q_hist - th_cmd
        tcp_err_mm = err_rad * R_mm
        post_err_mm = tcp_err_mm[idx_move_end:]
        peak_res_mm = float(np.max(np.abs(post_err_mm)))
        peak_res_deg = float(np.max(np.abs(np.degrees(err_rad[idx_move_end:]))))
        # Thời gian tắt dần sau khi lệnh dừng về băng +-0.05 mm (chuẩn nét thư pháp)
        above = np.where(np.abs(post_err_mm) > 0.05)[0]
        ring_time_s = float((above[-1] * dt) if len(above) else 0.0)
        fn1 = math.sqrt(K_eff / M11) / (2.0 * math.pi)

        sim_out[key] = {
            "fn1_hz": round(fn1, 2),
            "M11_kgm2": M11,
            "R_arm_mm": R_mm,
            "peak_during_move_tcp_mm": round(float(np.max(np.abs(tcp_err_mm[:idx_move_end]))), 3),
            "post_stop_peak_deg": round(peak_res_deg, 4),
            "post_stop_peak_tcp_mm": round(peak_res_mm, 3),
            "ringing_decay_time_to_0p05mm_s": round(ring_time_s, 3),
        }
        traces[f"{key}_tcp_mm"] = tcp_err_mm[::4]
        traces[f"{key}_q_deg"] = np.degrees(q_hist[::4])

    traces["cmd_deg"] = np.degrees(th_cmd[::4])
    return {"summary": sim_out, "traces": traces}


# ==============================================================================
# MÔ PHỎNG HIỆN TƯỢNG (b): J2 STICK-SLIP + BACKLASH & J3 KTE HARMONIC "ẶC ẶC"
# ==============================================================================
def simulate_j2_stick_slip_and_backlash(params: Dict) -> Dict:
    """
    Mô phỏng minh họa 2-mass collocated 1-DOF cho J2 (SD64 1:70, backlash 7', LuGre SSOT
    sigma0=4200 / sigma1=38, 0 skyhook trên link, đầy đủ -1.0*tau_el trên rotor, độ lợi v509)
    khi chạy tốc độ thấp v2 = 2.6 deg/s (~0.506 RPS motor, ngay vùng f0_J2 = 110 Hz & Stribeck).
    """
    ssot = load_firmware_ssot(verify_c_python_parity=True)
    j2 = params["joints"][1]
    K_mech = float(j2["k_mech_series_nm_rad"])
    K_em = float(j2["k_em_output_nm_rad"])
    K_eff = float(j2["k_eff_total_nm_rad"])
    J_arm = float(j2["armature_reflected_kgm2"])
    M22 = float(j2["M_diag_writing_kgm2"])
    N2 = float(j2["gear_ratio"])
    bl_half = 0.5 * float(j2["backlash_rad"])  # +-3.5 arcmin (7.0' đầy đủ)
    # S08: Đồng bộ thống nhất ma sát Stribeck/LuGre J2 theo SSOT firmware v509+ (tau_c=1.85, tau_s=2.30 Nm)
    fc = float(ssot.lugre_tau_c[1])
    fs = float(ssot.lugre_tau_s[1])
    vs = float(ssot.lugre_vs[1])
    d_visc = float(j2["damping_viscous_nms_rad"])
    zeta = float(j2["zeta_structural_nominal"])
    D_j = 2.0 * zeta * math.sqrt(K_eff * M22)
    B_foc = 2.0 * 0.55 * math.sqrt((K_em + K_mech) * J_arm)

    M_diag_wr = np.array([float(j["M_diag_writing_kgm2"]) for j in params["joints"]], dtype=np.float64)
    M_ctrl_wr = compute_stm32_ctrl_inertia_diag(M_diag_wr, params, j6_already_includes_rotor=True)
    Kp_v, Kd_v, _ = compute_stm32_v509_gains(M_ctrl_wr, ssot, schedule="low")
    Kp2, Kd2 = float(Kp_v[1]), float(Kd_v[1])
    sigma0 = float(LUGRE_SIGMA0_SSOT[1])  # 4200.0 Nm/rad (SSOT)
    sigma1 = float(LUGRE_SIGMA1_SSOT[1])  # 38.0 Nms/rad (SSOT)

    dt = 0.0005  # 2 kHz
    t = np.arange(0.0, 1.2 + 0.5 * dt, dt)
    v_ref_deg_s = 2.6
    v_ref_rad_s = math.radians(v_ref_deg_s)
    th_ideal = v_ref_rad_s * t

    def run_case(ppr: int, enable_lugre_comp: bool) -> Dict:
        step_rad_joint = (2.0 * math.pi) / (N2 * ppr)
        th_cmd = np.round(th_ideal / step_rad_joint) * step_rad_joint
        k_em_e = K_em if enable_lugre_comp else 0.70 * K_em
        b_rot_e = B_foc if enable_lugre_comp else 0.50 * B_foc
        rot_den = 1.0 + dt * (b_rot_e / J_arm) + (dt * dt) * (k_em_e / J_arm)

        gv_ref = fc + (fs - fc) * math.exp(-((v_ref_rad_s / vs) ** 2))
        u_off_ss = bl_half + (0.95 * gv_ref + 0.35 * d_visc * v_ref_rad_s) / K_eff
        q, qd, th, thd, z_bristle = 0.0, (v_ref_rad_s if enable_lugre_comp else 0.0), (u_off_ss if enable_lugre_comp else 0.0), (v_ref_rad_s if enable_lugre_comp else 0.0), ((gv_ref / sigma0) if enable_lugre_comp else 0.0)
        tau_hist = np.zeros_like(t)
        qd_hist = np.zeros_like(t)
        err_mrad = np.zeros_like(t)

        rip_amp = 2.8 * (400.0 / ppr)
        f_step = (v_ref_rad_s * N2 / (2.0 * math.pi)) * 200.0

        for i in range(len(t)):
            delta = th - q
            if abs(delta) <= bl_half:
                delta_eff = 0.0
                c_act = 0.08 * D_j
            else:
                delta_eff = delta - math.copysign(bl_half, delta)
                c_act = D_j
            tau_el = K_mech * delta_eff + c_act * (thd - qd)
            tau_ripple = rip_amp * math.sin(2.0 * math.pi * f_step * t[i]) + 0.45 * rip_amp * math.sin(math.pi * f_step * t[i])

            # LuGre giải tích mũ SSOT (sigma0=4200, sigma1=38) trên khâu tải
            gv = fc + (fs - fc) * math.exp(-((qd / vs) ** 2))
            denom = 1.0 + dt * (sigma0 * abs(qd) / max(gv, 1e-9))
            z_next = (z_bristle + dt * qd) / denom
            dz = (z_next - z_bristle) / dt
            z_bristle = z_next
            tau_fric = sigma0 * z_bristle + sigma1 * dz + 0.35 * d_visc * qd

            # 0 skyhook trên khâu tải! Chỉ nhận +tau_el - tau_fric
            qdd = (tau_el - tau_fric) / M22
            qd += qdd * dt
            q += qd * dt

            # Phía rotor: LQR v509 + LuGre FF đồng vị trí + ĐẦY ĐỦ -1.0 * tau_el ĐL III Newton!
            tau_ctrl = 0.0
            th_ref_eff = th_cmd[i]
            if enable_lugre_comp:
                u_ff = th_ideal[i] + u_off_ss
                th_ref_eff = round(u_ff / step_rad_joint) * step_rad_joint
                tau_ctrl = Kp2 * (u_ff - th) + Kd2 * (v_ref_rad_s - thd) + 0.90 * gv_ref
            tau_m = k_em_e * (th_ref_eff - th) + b_rot_e * v_ref_rad_s + tau_ctrl + tau_ripple - tau_el
            thd = (thd + dt * (tau_m / J_arm)) / rot_den
            th += thd * dt

            tau_hist[i] = tau_el + tau_ripple
            qd_hist[i] = qd
            err_mrad[i] = (q - th_ideal[i]) * 1000.0

        sl = slice(int(0.25 / dt), None)
        vel_ripple_pct = float(np.std(qd_hist[sl]) / max(v_ref_rad_s, 1e-9) * 100.0)
        torque_chatter_nm = float(np.max(tau_hist[sl]) - np.min(tau_hist[sl]))
        return {
            "t": t[::2],
            "qd_deg_s": np.degrees(qd_hist[::2]),
            "tau_nm": tau_hist[::2],
            "vel_ripple_std_pct": round(vel_ripple_pct, 2),
            "torque_chatter_p2p_nm": round(torque_chatter_nm, 2),
            "tracking_rms_mrad": round(float(np.sqrt(np.mean(err_mrad[sl] ** 2))), 3),
        }

    c_400 = run_case(400, False)
    c_4000_comp = run_case(4000, True)
    return {
        "v_ref_deg_s": v_ref_deg_s,
        "stribeck_curve": {
            "v_deg_s": np.linspace(0.0, 5.0, 120),
            "tau_nm": fc + (fs - fc) * np.exp(-((np.radians(np.linspace(0.0, 5.0, 120)) / vs) ** 2)) + 0.35 * d_visc * np.radians(np.linspace(0.0, 5.0, 120)),
            "fc_nm": round(fc, 4),
            "fs_nm": round(fs, 4),
        },
        "case_400ppr_open": c_400,
        "case_4000ppr_lqr": c_4000_comp,
    }


def simulate_j3_speed_sweep_kte(params: Dict, modal: Dict) -> Dict:
    """
    Quét vận tốc khớp J3 (CSF-17-100 1:100) từ 0.8 đến 38 deg/s để tính đáp ứng biên độ
    cộng hưởng do đồng thời: KTE 2x/4x Harmonic Drive + gợn bước 200x (400 PPR vs 4000 PPR).
    """
    ssot = load_firmware_ssot(verify_c_python_parity=True)
    j3 = params["joints"][2]
    N3 = float(j3["gear_ratio"])
    f1 = float(modal["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"][0])
    f2 = float(modal["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"][1])  # 14.54 Hz (J3 đóng góp 32.7% động năng)
    f3 = float(modal["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"][2])  # 25.79 Hz (J3 đóng góp 65.4% động năng)
    zeta2 = 0.040
    zeta3 = 0.045

    kte2_rad = float(j3["kte_2x_arcsec"]) * math.pi / (180.0 * 3600.0)
    kte4_rad = float(j3["kte_4x_arcsec"]) * math.pi / (180.0 * 3600.0)
    R_forearm_mm = 373.0 + 130.0  # Cánh tay đòn quy đổi đến TCP từ trục J3

    # Tính f0 động cơ bước J3
    J_in3 = float(j3["armature_reflected_kgm2"]) / (N3 ** 2)
    J_eq3 = J_in3 + float(j3["M_diag_writing_kgm2"]) / (N3 ** 2)
    f0_j3 = math.sqrt(50.0 * float(j3["motor_holding_torque_nm"]) / J_eq3) / (2.0 * math.pi)
    zeta_step = 0.065

    v_deg_s = np.linspace(0.8, 38.0, 420)
    rps = v_deg_s * N3 / 360.0

    def frf_mag(f_exc: np.ndarray, fn: float, z: float) -> np.ndarray:
        r = f_exc / fn
        return 1.0 / np.sqrt((1.0 - r * r) ** 2 + (2.0 * z * r) ** 2)

    # Đáp ứng do KTE 2x và 4x kích vào Mode 2 (trọng số 0.65) và Mode 3 (trọng số 1.0)
    f_2x = 2.0 * rps
    f_4x = 4.0 * rps
    amp_kte_mm = R_forearm_mm * (
        kte2_rad * (0.65 * frf_mag(f_2x, f2, zeta2) + 1.0 * frf_mag(f_2x, f3, zeta3))
        + kte4_rad * (0.65 * frf_mag(f_4x, f2, zeta2) + 1.0 * frf_mag(f_4x, f3, zeta3))
    )

    # Đáp ứng do cộng hưởng bước động cơ (200x & 100x đánh vào f0_j3)
    f_200x = 200.0 * rps
    f_100x = 100.0 * rps
    # Biên độ lượng tử hóa bước góc tại trục J3
    q_step_400 = (2.0 * math.pi / (N3 * 400.0)) * 0.85
    q_step_4000 = (2.0 * math.pi / (N3 * 4000.0)) * 0.85

    amp_step_400_mm = R_forearm_mm * q_step_400 * (
        frf_mag(f_200x, f0_j3, zeta_step) + 0.45 * frf_mag(f_100x, f0_j3, zeta_step)
    )
    amp_step_4000_mm = R_forearm_mm * q_step_4000 * (
        frf_mag(f_200x, f0_j3, zeta_step) + 0.45 * frf_mag(f_100x, f0_j3, zeta_step)
    )

    tot_400 = amp_kte_mm + amp_step_400_mm
    tot_4000 = amp_kte_mm + amp_step_4000_mm
    # S06: Thay hệ số phẳng *0.25 phi vật lý tại DC bằng đáp ứng thực |H_notch(j2πf)| của 3 tầng Biquad Notch K3!
    nbk_k3 = build_k123_notch_bank(
        f1, f2, f3, ssot.j3_local_hz, fs_hz=1000.0,
        q_default=ssot.notch_q_default, q_m3=ssot.notch_q_m3,
    )

    def _k3_notch_mag(f_exc: np.ndarray) -> np.ndarray:
        h_tot = (
            biquad_freqz(nbk_k3["K3_notch_j3_local_16p60hz"], f_exc)
            * biquad_freqz(nbk_k3["K3_notch_mode2"], f_exc)
            * biquad_freqz(nbk_k3["K3_notch_mode3"], f_exc)
        )
        return np.abs(h_tot)

    h_n_2x = _k3_notch_mag(f_2x)
    h_n_4x = _k3_notch_mag(f_4x)
    amp_kte_damped = R_forearm_mm * (
        kte2_rad * (0.65 * frf_mag(f_2x, f2, 0.38) + 1.0 * frf_mag(f_2x, f3, 0.38)) * h_n_2x
        + kte4_rad * (0.65 * frf_mag(f_4x, f2, 0.38) + 1.0 * frf_mag(f_4x, f3, 0.38)) * h_n_4x
    )
    tot_4000_opt = amp_kte_damped + 0.35 * amp_step_4000_mm

    return {
        "v_deg_s": v_deg_s,
        "rps": rps,
        "tot_400_mm": tot_400,
        "tot_4000_mm": tot_4000,
        "tot_4000_opt_mm": tot_4000_opt,
        "peaks_summary": {
            "peak_400ppr_mm": round(float(np.max(tot_400)), 3),
            "peak_400ppr_at_deg_s": round(float(v_deg_s[int(np.argmax(tot_400))]), 2),
            "peak_4000ppr_open_mm": round(float(np.max(tot_4000)), 3),
            "peak_4000ppr_open_at_deg_s": round(float(v_deg_s[int(np.argmax(tot_4000))]), 2),
            "peak_4000ppr_opt_mm": round(float(np.max(tot_4000_opt)), 3),
            "notch_dc_gain_at_v0p8_2x": round(float(h_n_2x[0]), 5),
            "notch_dc_gain_at_v0p8_4x": round(float(h_n_4x[0]), 5),
            "reduction_opt_vs_400_pct": round((1.0 - float(np.max(tot_4000_opt)) / float(np.max(tot_400))) * 100.0, 2),
        },
    }


# ==============================================================================
# VẼ BIỂU ĐỒ FIG04 & FIG05 (300 DPI)
# ==============================================================================
def plot_fig04(campbell: Dict, micro_rows: List[Dict], save_path: Path) -> None:
    configure_matplotlib_style()
    fig, axes = plt.subplots(2, 2, figsize=(14.4, 9.8), dpi=300)

    fn = campbell["structural_modes_writing_hz"]
    k123 = campbell["joints_k1_k2_k3"]

    # Panels (a), (b), (c): Biểu đồ Campbell cho K1, K2, K3
    panel_cfg = [
        (axes[0, 0], "J1", "(a) Biểu đồ Campbell K1 (YK257EC80E1 + GT85C 1:18)", 6.0, 60.0, [("Mode 1 (12.25 Hz)", fn["mode1_J1"], PALETTE["crimson"])]),
        (axes[0, 1], "J2", "(b) Biểu đồ Campbell K2 (60AM30ED + SD64 1:70)", 10.0, 180.0, [("Mode 2 (14.54 Hz)", fn["mode2_J2J3"], PALETTE["crimson"]), ("Mode 3 (25.79 Hz)", fn["mode3_J3"], PALETTE["purple"])]),
        (axes[1, 0], "J3", "(c) Biểu đồ Campbell K3 (57J1880EC + CSF-17-100 1:100)", 10.0, 200.0, [("Mode 2 (14.54 Hz)", fn["mode2_J2J3"], PALETTE["crimson"]), ("Mode 3 (25.79 Hz)", fn["mode3_J3"], PALETTE["purple"])]),
    ]

    for ax, jkey, title, rps_max, f_max, struct_lines in panel_cfg:
        style_axis(ax)
        jd = k123[jkey]
        N = jd["gear_ratio"]
        rps = np.linspace(0.0, rps_max, 300)
        deg_s = rps * 360.0 / N

        # Vùng cộng hưởng trung tần bước HBS57 (80-200 Hz) cho K2/K3
        if f_max >= 120.0:
            ax.axhspan(80.0, min(200.0, f_max), color="#FEE2E2", alpha=0.35, label="Vùng cộng hưởng trung tần bước (80–200 Hz)")

        # Các đường Order
        ax.plot(deg_s, 2.0 * rps, color=PALETTE["blue"], lw=1.6, label="Order 2× (KTE Harmonic / Hành tinh)")
        ax.plot(deg_s, 4.0 * rps, color=PALETTE["teal"], lw=1.4, linestyle="-.", label="Order 4× (KTE bậc 2 / Vi bước)")
        ax.plot(deg_s, 50.0 * rps, color=PALETTE["slate"], lw=1.2, linestyle=":", label="Order 50× (Chu kỳ điện động cơ)")
        ax.plot(deg_s, 200.0 * rps, color=PALETTE["amber"], lw=1.8, label="Order 200× (Tần số Full-Step / Răng)")

        # Các đường tần số riêng ngang
        for mlbl, mf, mcol in struct_lines:
            ax.axhline(mf, color=mcol, lw=1.7, linestyle="--", label=mlbl)
        ax.axhline(jd["f0_stepper_writing_hz"], color="#111827", lw=1.6, linestyle="-",
                   label=f"f0 động cơ bước mang tải ({jd['f0_stepper_writing_hz']:.1f} Hz)")
        ax.axhline(jd["f0_half_subharmonic_hz"], color="#6B7280", lw=1.2, linestyle="--",
                   label=f"Phân hài f0/2 ({jd['f0_half_subharmonic_hz']:.1f} Hz)")

        # Vùng tốc độ cấm (tô nền đỏ đứng)
        for idx_b, band in enumerate(jd["avoid_speed_bands"]):
            lo, hi = band["joint_deg_s"]
            ax.axvspan(lo, hi, color=PALETTE["crimson"], alpha=0.14,
                       label="Vùng tốc độ tránh cộng hưởng" if idx_b == 0 else None)

        # Đánh dấu các điểm giao cộng hưởng
        for inter in jd["campbell_intersections"]:
            vx = inter["joint_deg_s"]
            fy = inter["freq_hz"]
            if vx <= deg_s[-1] and fy <= f_max:
                ax.scatter([vx], [fy], color=PALETTE["crimson"], s=36, zorder=6, edgecolors="white", lw=0.7)

        ax.set_xlim(0.0, deg_s[-1])
        ax.set_ylim(0.0, f_max)
        ax.set_xlabel(f"Tốc độ khớp {jkey} (độ/s)  [1 RPS = {360.0/N:.1f}°/s]")
        ax.set_ylabel("Tần số kích thích / tần số riêng (Hz)")
        ax.set_title(title, loc="left", color=PALETTE["navy"])
        ax.legend(loc="upper right", fontsize=7.2, frameon=True, framealpha=0.92)

    # Panel (d): So sánh 5 mức vi bước (400 / 800 / 1600 / 4000 / 6400 PPR)
    ax_d = axes[1, 1]
    style_axis(ax_d)
    pprs = [r["ppr"] for r in micro_rows]
    ripples = [r["step_torque_ripple_pct_Th"] for r in micro_rows]
    max_rps_dda = [r["max_motor_rps_at_50khz_dda"] for r in micro_rows]
    x = np.arange(len(pprs))

    colors_bar = [PALETTE["crimson"], PALETTE["amber"], PALETTE["blue"], PALETTE["emerald"], PALETTE["slate"]]
    bars = ax_d.bar(x - 0.18, ripples, width=0.36, color=colors_bar, alpha=0.88, label="Gợn mô-men lượng tử hóa bước (% T_h)")
    for i, rv in enumerate(ripples):
        ax_d.text(i - 0.18, rv + 1.0, f"{rv:.1f}%", ha="center", va="bottom", fontsize=7.8, fontweight="bold", color=colors_bar[i])

    ax_d.set_xticks(x)
    ax_d.set_xticklabels([f"{p}\nPPR" for p in pprs], fontweight="bold")
    ax_d.set_ylabel("Gợn mô-men bước góc (% T_h)", color=PALETTE["navy"])
    ax_d.set_ylim(0, 56)
    r4000 = next(r for r in micro_rows if int(r["ppr"]) == 4000)
    db4000 = float(r4000["ripple_vs_400ppr_db"])
    ax_d.set_title(f"(d) So sánh 5 mức vi bước: Chọn 4000 PPR ({db4000:.2f} dB, 1:1 Encoder)", loc="left", color=PALETTE["navy"])

    ax_d2 = ax_d.twinx()
    ax_d2.spines["top"].set_visible(False)
    ax_d2.plot(x + 0.16, np.minimum(max_rps_dda, 35.0), color=PALETTE["navy"], marker="o", lw=2.0, markersize=6,
               label="Trần tốc độ DDA 50 kHz (RPS, cắt tại 35)")
    ax_d2.axhline(12.5, color=PALETTE["teal"], linestyle="--", lw=1.4, label="Giới hạn DDA tại 4000 PPR (12.5 RPS = 750 RPM)")
    for i, vr in enumerate(max_rps_dda):
        y_txt = min(vr, 35.0)
        lbl = f"{vr:.1f}" if vr <= 35.0 else f"{vr:.0f}*"
        ax_d2.text(i + 0.18, y_txt + 1.2, lbl, ha="center", va="bottom", fontsize=7.6, fontweight="bold", color=PALETTE["navy"])
    ax_d2.set_ylabel("Tốc độ motor tối đa trên trần DDA 50 kHz (RPS)", color=PALETTE["navy"])
    ax_d2.set_ylim(0, 52)

    # Nhãn nổi bật cho cột 4000 PPR (đặt vùng trống góc phải trên)
    ax_d.annotate(f"CHỌN 4000 PPR\n• {db4000:.2f} dB gợn bước\n• Khớp 1:1 Encoder\n• Đủ tốc độ {r4000['max_motor_rps_at_50khz_dda']:.1f} RPS",
                  xy=(3 - 0.18, ripples[3] + 1.2), xytext=(3.15, 29.0),
                  arrowprops=dict(arrowstyle="->", color=PALETTE["emerald"], lw=1.5),
                  fontsize=7.6, fontweight="bold", color="#065F46", ha="center",
                  bbox=dict(boxstyle="round,pad=0.35", fc="#ECFDF5", ec=PALETTE["emerald"], lw=1.1))

    h1, l1 = ax_d.get_legend_handles_labels()
    h2, l2 = ax_d2.get_legend_handles_labels()
    ax_d.legend(h1 + h2, l1 + l2, loc="upper left", fontsize=7.2, frameon=True, framealpha=0.92)

    fig.suptitle(
        "MỤC 03: BIỂU ĐỒ CAMPBELL CỘNG HƯỞNG K1–K2–K3 & TỐI ƯU VI BƯỚC DRIVER HBS57",
        fontsize=12.2, fontweight="bold", color=PALETTE["navy"], y=0.995
    )
    fig.tight_layout()
    localize_figure_vn(fig)
    fig.savefig(save_path, dpi=300, bbox_inches="tight")
    plt.close(fig)


def plot_fig05(j1_sim: Dict, j2_sim: Dict, j3_sim: Dict, save_path: Path) -> None:
    configure_matplotlib_style()
    fig, axes = plt.subplots(2, 2, figsize=(14.4, 9.6), dpi=300)

    # Panel (a): Lắc ngang TCP khi khởi động & dừng Khớp 1 (Tư thế viết vs Vươn xa)
    ax = axes[0, 0]
    style_axis(ax)
    tr = j1_sim["traces"]
    sm = j1_sim["summary"]
    t_end = sm["t_move_end_s"]
    ax.plot(tr["t"], tr["writing_pose_tcp_mm"], color=PALETTE["blue"], lw=1.4,
            label=f"Tư thế viết (f1={sm['writing_pose']['fn1_hz']} Hz): Dư={sm['writing_pose']['post_stop_peak_tcp_mm']:.2f} mm, T_s={sm['writing_pose']['ringing_decay_time_to_0p05mm_s']:.2f} s")
    ax.plot(tr["t"], tr["max_reach_pose_tcp_mm"], color=PALETTE["crimson"], lw=1.4, alpha=0.88,
            label=f"Vươn tối đa (f1={sm['max_reach_pose']['fn1_hz']} Hz): Dư={sm['max_reach_pose']['post_stop_peak_tcp_mm']:.2f} mm, T_s={sm['max_reach_pose']['ringing_decay_time_to_0p05mm_s']:.2f} s")
    ax.axvline(t_end, color="#111827", linestyle="--", lw=1.3, label=f"Thời điểm dừng lệnh hình thang (t={t_end:.2f} s)")
    ax.axhspan(-0.05, 0.05, color=PALETTE["emerald"], alpha=0.18, label="Băng xác lập ±0.05 mm")
    ax.set_xlabel("Thời gian (s)")
    ax.set_ylabel("Độ lệch lắc ngang đầu bút TCP (mm)")
    ax.set_title("(a) Hiện tượng K1 rung lắc khi khởi động & dừng (lệch quán tính 62–148:1)", loc="left", color=PALETTE["navy"])
    ax.legend(loc="upper right", fontsize=7.3, frameon=True, framealpha=0.92)

    # Panel (b): Đường cong ma sát Stribeck J2 & vùng điện trở cản âm gây Stick-Slip
    ax = axes[0, 1]
    style_axis(ax)
    sc = j2_sim["stribeck_curve"]
    ax.plot(sc["v_deg_s"], sc["tau_nm"], color=PALETTE["crimson"], lw=2.2, label="Đường cong ma sát thực Stribeck (SD64)")
    ax.axvspan(0.0, 1.4, color="#FEE2E2", alpha=0.45, label=r"Vùng dốc âm $d\tau_f/dv < 0$ (tự kích Stick-Slip)")
    fc_j2 = float(sc.get("fc_nm", 1.85))
    fs_j2 = float(sc.get("fs_nm", float(sc["tau_nm"][0])))
    ax.axhline(fc_j2, color=PALETTE["slate"], linestyle="--", lw=1.2, label=f"Ma sát Coulomb F_c = {fc_j2:.2f} N·m")
    ax.scatter([0.0], [sc["tau_nm"][0]], color=PALETTE["crimson"], s=45, zorder=5)
    ax.annotate(f"Ma sát nghỉ F_s = {fs_j2:.2f} N·m (SSOT)\n(nhảy đột ngột khi bắt đầu trượt)", xy=(0.05, sc["tau_nm"][0]),
                xytext=(1.55, fs_j2 - 0.12), arrowprops=dict(arrowstyle="->", color=PALETTE["crimson"], lw=1.3),
                fontsize=7.8, fontweight="bold", color=PALETTE["crimson"],
                bbox=dict(boxstyle="round,pad=0.25", fc="#FEF2F2", ec=PALETTE["crimson"], lw=0.8))
    ax.set_xlabel("Vận tốc khớp J2 (độ/s)")
    ax.set_ylabel("Mô-men ma sát khớp J2 (N·m)")
    ax.set_title("(b) Cơ chế điện trở cản âm Stribeck & khe hở Backlash 7' ở SD64", loc="left", color=PALETTE["navy"])
    ax.legend(loc="lower right", fontsize=7.6, frameon=True, framealpha=0.92)

    # Panel (c): Mô phỏng nhịp "ặc ặc" J2 ở 2.6 deg/s (400 PPR vòng hở vs 4000 PPR + LQR)
    ax = axes[1, 0]
    style_axis(ax)
    c400 = j2_sim["case_400ppr_open"]
    c4k = j2_sim["case_4000ppr_lqr"]
    sl = (c400["t"] >= 0.30) & (c400["t"] <= 0.90)
    ax.plot(c400["t"][sl], c400["qd_deg_s"][sl], color=PALETTE["crimson"], lw=1.3,
            label=f"400 PPR vòng hở: dao động tốc độ σ={c400['vel_ripple_std_pct']:.1f}%, va đập Δτ={c400['torque_chatter_p2p_nm']:.1f} N·m")
    ax.plot(c4k["t"][sl], c4k["qd_deg_s"][sl], color=PALETTE["emerald"], lw=1.6,
            label=f"4000 PPR + Bù LuGre/LQR: σ={c4k['vel_ripple_std_pct']:.1f}%, Δτ={c4k['torque_chatter_p2p_nm']:.1f} N·m")
    ax.axhline(j2_sim["v_ref_deg_s"], color="#111827", linestyle="--", lw=1.1, label=f"Tốc độ đặt v_ref = {j2_sim['v_ref_deg_s']:.1f}°/s")
    ax.set_xlabel("Thời gian (s)")
    ax.set_ylabel("Vận tốc thực tế khớp J2 (độ/s)")
    ax.set_title("(c) Giải thích tiếng kêu 'ặc ặc' K2 ở tốc độ thấp (Stick-Slip + Rattle)", loc="left", color=PALETTE["navy"])
    ax.legend(loc="upper right", fontsize=7.3, frameon=True, framealpha=0.92)

    # Panel (d): Quét tốc độ J3 (Harmonic CSF-17-100) qua cộng hưởng bước & KTE 2x/4x
    ax = axes[1, 1]
    style_axis(ax)
    v3 = j3_sim["v_deg_s"]
    pk = j3_sim["peaks_summary"]
    ax.plot(v3, j3_sim["tot_400_mm"], color=PALETTE["crimson"], lw=1.6,
            label=f"400 PPR vòng hở (Peak = {pk['peak_400ppr_mm']:.2f} mm @ {pk['peak_400ppr_at_deg_s']:.1f}°/s)")
    ax.plot(v3, j3_sim["tot_4000_mm"], color=PALETTE["amber"], lw=1.5, linestyle="--",
            label=f"4000 PPR vòng hở (chỉ còn đỉnh KTE = {pk['peak_4000ppr_open_mm']:.2f} mm)")
    ax.plot(v3, j3_sim["tot_4000_opt_mm"], color=PALETTE["emerald"], lw=1.8,
            label=f"4000 PPR + Notch + LQR (Peak = {pk['peak_4000ppr_opt_mm']:.2f} mm, giảm {pk['reduction_opt_vs_400_pct']:.1f}%)")

    # Chú thích 3 đỉnh cộng hưởng đặc trưng của K3 (tránh vùng legend trên phải)
    for xv, txt, tx, ty in [
        (2.7, "f0 bước\n(2.7°/s)", 4.6, 0.98),
        (13.1, "KTE 4× → M2\n(13.1°/s)", 11.2, 0.80),
        (26.1, "KTE 2× → M2\n& 4× → M3 (26.1°/s)", 20.5, 1.00),
    ]:
        idx_v = int(np.argmin(np.abs(v3 - xv)))
        yv = float(j3_sim["tot_400_mm"][idx_v])
        ax.annotate(txt, xy=(xv, yv), xytext=(tx, ty),
                    arrowprops=dict(arrowstyle="->", color=PALETTE["navy"], lw=1.0),
                    fontsize=7.3, fontweight="bold", color=PALETTE["navy"], ha="center")

    ax.set_xlabel("Tốc độ khớp khuỷu J3 (độ/s)")
    ax.set_ylabel("Biên độ rung cộng hưởng quy về TCP (mm)")
    ax.set_ylim(0, max(float(np.max(j3_sim["tot_400_mm"])) * 1.85, 1.55))
    ax.set_title("(d) Quét tốc độ K3 (CSF-17-100): Cộng hưởng bước f0 & sóng hài KTE 2×/4×", loc="left", color=PALETTE["navy"])
    ax.legend(loc="upper right", fontsize=7.3, frameon=True, framealpha=0.92)

    fig.suptitle(
        "MỤC 03: GIẢI THÍCH ĐỊNH LƯỢNG HIỆN TƯỢNG LẮC K1 & KÊU 'ẶC ẶC' K2–K3 TRÊN ROBOT THẬT",
        fontsize=12.0, fontweight="bold", color=PALETTE["navy"], y=0.995
    )
    fig.tight_layout()
    localize_figure_vn(fig)
    fig.savefig(save_path, dpi=300, bbox_inches="tight")
    plt.close(fig)


def main(params: Dict | None = None, modal: Dict | None = None, do_plot: bool = True) -> Dict:
    if params is None:
        params = load_robot_physical_params()
    if modal is None:
        with open(MOD02_DIR / "ket_qua_modal_6dof.json", "r", encoding="utf-8") as f:
            modal = json.load(f)

    campbell = compute_stepper_resonance_k123(params, modal)
    micro_rows = analyze_microstepping_levels(params)
    j1_sim = simulate_j1_start_stop_oscillation(params)
    j2_sim = simulate_j2_stick_slip_and_backlash(params)
    j3_sim = simulate_j3_speed_sweep_kte(params, modal)

    out_data = {
        "campbell_and_stepper_resonance": campbell,
        "microstepping_comparison": micro_rows,
        "recommended_microstep_ppr": 4000,
        "j1_start_stop_oscillation": j1_sim["summary"],
        "j2_stick_slip_backlash_chatter": {
            "model_note": "Mô hình minh họa 2-mass collocated 1-DOF J2 đồng bộ SSOT sigma0=4200/sigma1=38 & v509 (0 skyhook, đủ -tau_el)",
            "v_ref_deg_s": j2_sim["v_ref_deg_s"],
            "case_400ppr_open": {k: v for k, v in j2_sim["case_400ppr_open"].items() if k not in ("t", "qd_deg_s", "tau_nm")},
            "case_4000ppr_lqr": {k: v for k, v in j2_sim["case_4000ppr_lqr"].items() if k not in ("t", "qd_deg_s", "tau_nm")},
        },
        "j3_harmonic_kte_speed_sweep": j3_sim["peaks_summary"],
    }

    json_out = THIS_DIR / "ket_qua_cong_huong_k1_k2_k3.json"
    write_json_atomic(json_out, out_data)

    if do_plot:
        plot_fig04(campbell, micro_rows, THIS_DIR / "fig04_bieu_do_campbell_cong_huong_buoc_va_vi_buoc.png")
        plot_fig05(j1_sim, j2_sim, j3_sim, THIS_DIR / "fig05_giai_thich_lac_k1_va_ac_ac_k2_k3.png")
    else:
        out_data["_plot_args"] = (campbell, micro_rows, j1_sim, j2_sim, j3_sim)

    print("[MỤC 03 OK] Đã xuất:")
    print(f"  - {json_out}")
    for jk in ("J1", "J2", "J3"):
        d = campbell["joints_k1_k2_k3"][jk]
        print(f"  - {jk}: f0={d['f0_stepper_writing_hz']} Hz (@ {d['f0_speed_joint_deg_s']} deg/s), f0/2={d['f0_half_subharmonic_hz']} Hz (@ {d['f0_half_speed_joint_deg_s']} deg/s)")
    print(f"  - J1 lắc sau dừng (hình thang 25°): Viết={j1_sim['summary']['writing_pose']['post_stop_peak_tcp_mm']} mm (T_s={j1_sim['summary']['writing_pose']['ringing_decay_time_to_0p05mm_s']} s), Vươn xa={j1_sim['summary']['max_reach_pose']['post_stop_peak_tcp_mm']} mm (T_s={j1_sim['summary']['max_reach_pose']['ringing_decay_time_to_0p05mm_s']} s)")
    print(f"  - J2 Stick-Slip (2.6°/s): 400 PPR σ_v={j2_sim['case_400ppr_open']['vel_ripple_std_pct']}% -> 4000 PPR+LQR σ_v={j2_sim['case_4000ppr_lqr']['vel_ripple_std_pct']}%")
    print(f"  - J3 Sweep KTE+Step: 400 PPR Peak={j3_sim['peaks_summary']['peak_400ppr_mm']} mm -> 4000 PPR+Notch+LQR Peak={j3_sim['peaks_summary']['peak_4000ppr_opt_mm']} mm (giảm {j3_sim['peaks_summary']['reduction_opt_vs_400_pct']}%)")
    return out_data


if __name__ == "__main__":
    main()
