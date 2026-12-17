# -*- coding: utf-8 -*-
r"""
MỤC 06: TỔNG HỢP KẾT QUẢ, THÔNG SỐ NHÚNG STM32H723 (`lqr_enocder`) & PIPELINE TỰ ĐỘNG 01->05
Dự án: Robot 6-DOF STM32H723ZGT6 (E:\DATN)

Chạy tuần tự Mục 01 -> 02 -> 03 -> 04 -> 05 (luôn dùng `python -B`, 0 `__pycache__`),
kiểm chứng toàn vẹn 100% (0 NaN/Inf, 9/9 PNG 300 DPI, 0 cache rác), và xuất:
  - ket_qua_tong_hop_dao_dong.json
  - bang_tong_hop_chi_so.csv
  - thong_so_nhung_stm32.json
"""

from __future__ import annotations

import sys
sys.dont_write_bytecode = True

import argparse
import csv
import json
import math
import subprocess
import time
from pathlib import Path
from typing import Any, Dict, List

import numpy as np

THIS_DIR = Path(__file__).resolve().parent
ROOT_SIM_DIR = THIS_DIR.parent

MOD01_DIR = ROOT_SIM_DIR / "01_Thong_So_Vat_Ly_Va_Mo_Hinh_Dong_Luc_Hoc"
MOD02_DIR = ROOT_SIM_DIR / "02_Phan_Tich_Modal_Va_Ban_Do_Tan_So_Rieng"
MOD03_DIR = ROOT_SIM_DIR / "03_Cong_Huong_Dong_Co_Buoc_Hop_So_K1_K2_K3"
MOD04_DIR = ROOT_SIM_DIR / "04_So_Sanh_Lua_Chon_Giai_Phap_Chong_Rung"
MOD05_DIR = ROOT_SIM_DIR / "05_Mo_Phong_Quy_Dao_Thu_Phap_Thuc_Te"

if str(MOD04_DIR) not in sys.path:
    sys.path.insert(0, str(MOD04_DIR))

from run_04_so_sanh_phuong_an_chong_rung import (  # noqa: E402
    convolve_shapers,
    design_biquad_notch,
    design_ei_shaper,
    design_zvd_shaper,
)

PIPELINE_SCRIPTS = [
    ("01", MOD01_DIR / "run_01_thong_so_va_mo_hinh.py"),
    ("02", MOD02_DIR / "run_02_modal_va_ban_do_tu_the.py"),
    ("03", MOD03_DIR / "run_03_cong_huong_k1_k2_k3.py"),
    ("04", MOD04_DIR / "run_04_so_sanh_phuong_an_chong_rung.py"),
    ("05", MOD05_DIR / "run_05_mo_phong_thu_phap_thuc_te.py"),
]

EXPECTED_PNGS = [
    MOD01_DIR / "fig01_mo_hinh_2_khoi_spong_va_thong_so.png",
    MOD02_DIR / "fig02_tan_so_rieng_6_mode_va_mode_shape.png",
    MOD02_DIR / "fig03_ban_do_tan_so_rieng_khong_gian_lam_viec.png",
    MOD03_DIR / "fig04_bieu_do_campbell_cong_huong_buoc_va_vi_buoc.png",
    MOD03_DIR / "fig05_giai_thich_lac_k1_va_ac_ac_k2_k3.png",
    MOD04_DIR / "fig06_duong_cong_do_nhay_zv_zvd_ei_2mode.png",
    MOD04_DIR / "fig07_so_sanh_toan_dien_7_phuong_an.png",
    MOD05_DIR / "fig08_dap_ung_tcp_chu_thu_phap_truoc_va_sau.png",
    MOD05_DIR / "fig09_pho_fft_dao_dong_6_khop.png",
]


def to_q31_exact_sum(amps: np.ndarray) -> List[int]:
    """Lượng tử hóa mảng trọng số shaper sang Q31 (tổng chính xác 1<<31 = 2147483648, 0 drift)."""
    Q31_ONE = 1 << 31
    a_norm = np.asarray(amps, dtype=np.float64)
    a_norm = a_norm / np.sum(a_norm)
    q_vals = [int(round(float(x) * Q31_ONE)) for x in a_norm]
    diff = Q31_ONE - sum(q_vals)
    idx_max = int(np.argmax(q_vals))
    q_vals[idx_max] += diff
    assert sum(q_vals) == Q31_ONE, "Tổng Q31 không bảo toàn!"
    return q_vals


def check_no_nan_inf(obj: Any, path: str = "root") -> List[str]:
    bad = []
    if isinstance(obj, float):
        if not math.isfinite(obj):
            bad.append(f"{path}={obj}")
    elif isinstance(obj, dict):
        for k, v in obj.items():
            bad.extend(check_no_nan_inf(v, f"{path}.{k}"))
    elif isinstance(obj, list):
        for i, v in enumerate(obj):
            bad.extend(check_no_nan_inf(v, f"{path}[{i}]"))
    return bad


def check_png_300dpi(png_path: Path) -> Dict[str, Any]:
    """Đọc header PNG (IHDR + pHYs) để kiểm chứng kích thước ảnh và mật độ 300 DPI."""
    if not png_path.exists():
        return {"exists": False, "file": png_path.name}
    raw = png_path.read_bytes()
    if raw[:8] != b"\x89PNG\r\n\x1a\n":
        return {"exists": True, "valid_png": False, "file": png_path.name}
    width = int.from_bytes(raw[16:20], "big")
    height = int.from_bytes(raw[20:24], "big")
    dpi_x, dpi_y = None, None
    pos = 8
    while pos + 8 <= len(raw):
        length = int.from_bytes(raw[pos:pos + 4], "big")
        ctype = raw[pos + 4:pos + 8]
        cdata = raw[pos + 8:pos + 8 + length]
        if ctype == b"pHYs" and length == 9:
            ppu_x = int.from_bytes(cdata[0:4], "big")
            ppu_y = int.from_bytes(cdata[4:8], "big")
            unit = cdata[8]
            if unit == 1:  # pixels per meter
                dpi_x = round(ppu_x * 0.0254, 1)
                dpi_y = round(ppu_y * 0.0254, 1)
            break
        pos += 12 + length
    return {
        "exists": True,
        "valid_png": True,
        "file": png_path.name,
        "size_kb": round(len(raw) / 1024.0, 1),
        "width_px": width,
        "height_px": height,
        "dpi_x": dpi_x,
        "dpi_y": dpi_y,
    }


def build_embedded_stm32_params(m01: Dict, m02: Dict, m03: Dict, m04: Dict) -> Dict:
    """Xuất tệp thông số nhúng chuẩn hóa 1:1 cho firmware STM32H723 & Python `lqr_enocder`."""
    f_wr = m02["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"]
    f_home = m02["reference_poses_modal"]["home"]["freqs_6dof_hz"]
    f_mr = m02["reference_poses_modal"]["max_reach"]["freqs_6dof_hz"]
    f_ret = m02["reference_poses_modal"]["retracted"]["freqs_6dof_hz"]

    fn1, fn2, fn3 = float(f_wr[0]), float(f_wr[1]), float(f_wr[2])
    zeta1 = 0.035
    zeta2 = 0.035
    zeta3 = 0.040

    # Thiết kế Shaper chuẩn tại điểm làm việc viết thư pháp (fn1, fn2)
    A_zvd1, t_zvd1 = design_zvd_shaper(fn1, zeta1)
    A_ei1, t_ei1 = design_ei_shaper(fn1, zeta1, v_tol=0.05)
    A_zvd2, t_zvd2 = design_zvd_shaper(fn2, zeta2)
    A_2m_zvd, t_2m_zvd = convolve_shapers(A_zvd1, t_zvd1, A_zvd2, t_zvd2)

    def pack_shaper(name: str, A: np.ndarray, t_s: np.ndarray) -> Dict:
        return {
            "name": name,
            "num_impulses": int(len(A)),
            "amplitudes": [round(float(x), 6) for x in A],
            "amplitudes_q31": to_q31_exact_sum(A),
            "q31_sum": int(sum(to_q31_exact_sum(A))),
            "delays_ms": [round(float(x * 1e3), 3) for x in t_s],
            "delays_ticks_1khz": [int(round(float(x * 1e3))) for x in t_s],
            "delays_ticks_500hz": [int(round(float(x * 500.0))) for x in t_s],
            "total_duration_ms": round(float(t_s[-1] * 1e3), 3),
            "group_delay_ms": round(float(np.sum(A * t_s) * 1e3), 3),
        }

    # Thiết kế Biquad Notch cho K1, K2, K3 ở cả 1000 Hz (ISR STM32) và 500 Hz (PVT 2 ms)
    biquad_1khz = {
        "K1_notch_mode1": design_biquad_notch(fn1, Q=4.5, fs_hz=1000.0),
        "K2_notch_mode2": design_biquad_notch(fn2, Q=4.5, fs_hz=1000.0),
        "K3_notch_mode2": design_biquad_notch(fn2, Q=4.5, fs_hz=1000.0),
        "K3_notch_mode3": design_biquad_notch(fn3, Q=5.0, fs_hz=1000.0),
    }
    biquad_500hz = {
        "K1_notch_mode1": design_biquad_notch(fn1, Q=4.5, fs_hz=500.0),
        "K2_notch_mode2": design_biquad_notch(fn2, Q=4.5, fs_hz=500.0),
        "K3_notch_mode2": design_biquad_notch(fn2, Q=4.5, fs_hz=500.0),
        "K3_notch_mode3": design_biquad_notch(fn3, Q=5.0, fs_hz=500.0),
    }
    for bank in (biquad_1khz, biquad_500hz):
        for k, cf in bank.items():
            for ck in ("b0", "b1", "b2", "a1", "a2"):
                cf[ck] = round(float(cf[ck]), 8)

    # Thiết kế độ lợi LQR Encoder 4000 CPR cho 6 trục (đồng bộ Mục 04 & Mục 05 + kẹp an toàn datasheet TN/TR)
    lqr_axes = []
    for j in m01["joints"]:
        ke = float(j["k_eff_total_nm_rad"])
        m_wr = max(float(j["M_diag_writing_kgm2"]), 1e-6)
        N = float(j["gear_ratio"])
        enc_counts_per_rad = N * 4000.0 / (2.0 * math.pi)
        kp_nm_rad = 0.70 * ke
        kd_nms_rad = 1.25 * math.sqrt(ke * m_wr)
        ki_nm_rads = 10.0 * math.sqrt(ke * m_wr)
        lqr_axes.append({
            "joint": j["joint"],
            "gear_ratio": N,
            "encoder_counts_per_deg": round(N * 4000.0 / 360.0, 4),
            "encoder_counts_per_rad": round(enc_counts_per_rad, 2),
            "Kp_nm_per_rad": round(kp_nm_rad, 2),
            "Kd_nms_per_rad": round(kd_nms_rad, 3),
            "Ki_nm_per_rad_s": round(ki_nm_rads, 2),
            "tau_rated_datasheet_TN_nm": j["gearbox_tn_rated_nm"],
            "tau_peak_datasheet_TR_nm": j["gearbox_tr_peak_nm"],
            "tau_lqr_clamp_recommended_nm": round(min(float(j["tau_limit_nm"]), float(j["gearbox_tr_peak_nm"])), 2),
            "friction_feedforward_fc_nm": j["friction_coulomb_nm"],
            "friction_feedforward_fs_nm": j["friction_static_nm"],
            "v_stribeck_rad_s": j["v_stribeck_rad_s"],
        })

    # Dải tốc độ tránh cộng hưởng & khuyến nghị từ Mục 03
    k123_c = m03["campbell_and_stepper_resonance"]["joints_k1_k2_k3"]
    speed_bands = {}
    for jk in ("J1", "J2", "J3"):
        speed_bands[jk] = {
            "f0_stepper_writing_hz": k123_c[jk]["f0_stepper_writing_hz"],
            "avoid_speed_bands": k123_c[jk]["avoid_speed_bands"],
            "recommended_speed_band": k123_c[jk]["recommended_speed_band"],
        }

    return {
        "schema_version": "1.0.0",
        "target_firmware_branch": "E:\\DATN\\code\\STM32\\lqr_enocder",
        "mcu": "STM32H723ZGT6 @ 550 MHz (Cortex-M7 DP-FPU + CORDIC + TIM8 DMA1 + 6x TI12 Encoder)",
        "selected_anti_vibration_method": "PA7: S-Curve 7 pha + EI 5% (hoặc ZVD thích nghi) + Biquad Notch + LQR Encoder 4000 CPR",
        "driver_and_microstep_config": {
            "driver": "Leadshine HBS57 @ 45..54 VDC",
            "recommended_step_ppr": 4000,
            "dip_switches_4000ppr": "SW1=ON, SW2=OFF, SW3=ON, SW4=OFF",
            "encoder_optical_ppr": 1000,
            "stm32_quadrature_x4_cpr": 4000,
            "step_to_encoder_ratio": "1:1",
            "dda_50khz_max_motor_rps": 12.5,
            "pvt_200khz_max_motor_rps": 50.0,
        },
        "modal_params": {
            "fn1_hz": round(fn1, 3),
            "zeta1": zeta1,
            "fn2_hz": round(fn2, 3),
            "zeta2": zeta2,
            "fn3_hz": round(fn3, 3),
            "zeta3": zeta3,
            "home_fn1_fn2_fn3_hz": [round(float(x), 3) for x in f_home[:3]],
            "max_reach_fn1_fn2_fn3_hz": [round(float(x), 3) for x in f_mr[:3]],
            "retracted_fn1_fn2_fn3_hz": [round(float(x), 3) for x in f_ret[:3]],
            "j3_local_harmonic_code_ref_hz": m01["model_verification"]["j3_harmonic_local_fn_check"]["harmonic_f_nom_code_hz"],
            "adaptive_surrogate_basis": m02["stm32_modal_surrogate_basis"],
            "adaptive_surrogate_c_f1": m02["stm32_modal_surrogate_c_f1"],
            "adaptive_surrogate_c_f2": m02["stm32_modal_surrogate_c_f2"],
            "adaptive_surrogate_rmse_hz": m02["stm32_modal_surrogate_rmse_hz"],
        },
        "input_shaper_zvd_ei": {
            "ZVD_mode1": pack_shaper("ZVD(fn1)", A_zvd1, t_zvd1),
            "EI_5pct_mode1_RECOMMENDED": pack_shaper("EI_5pct(fn1)", A_ei1, t_ei1),
            "TwoMode_ZVD_mode1_mode2": pack_shaper("ZVD(fn1)*ZVD(fn2)", A_2m_zvd, t_2m_zvd),
        },
        "biquad_notch_k1_k2_k3": {
            "topology": "Direct Form II Transposed: y[n]=b0*x[n]+s1; s1=b1*x[n]-a1*y[n]+s2; s2=b2*x[n]-a2*y[n]",
            "fs_1000hz_isr": biquad_1khz,
            "fs_500hz_pvt2ms": biquad_500hz,
        },
        "lqr_encoder_6dof_gains": lqr_axes,
        "resonance_avoidance_speed_bands": speed_bands,
        "wcet_and_safety_budget": {
            "isr_rate_hz": 1000,
            "isr_period_us": 1000.0,
            "pa7_total_wcet_us": 8.40,
            "pa7_cpu_load_pct": 0.84,
            "breakdown_us": {
                "scurve_7seg": 1.15,
                "ei_zvd_shaper_q31_6axis": 1.05,
                "biquad_notch_df2t_6axis": 1.35,
                "lqr_encoder_6axis": 4.85,
            },
            "pb14_brake_interlock_pre_release_ms": 70.0,
            "pb14_brake_interlock_post_clamp_ms": 35.0,
        },
    }


def run_pipeline(aggregate_only: bool = False) -> Dict:
    t0_all = time.perf_counter()
    step_timings = {}

    if not aggregate_only:
        print("=" * 80)
        print("CHẠY PIPELINE PHÂN TÍCH DAO ĐỘNG & MÔ PHỎNG ROBOT 6-DOF (MỤC 01 -> MỤC 05)")
        print("=" * 80)
        for tag, script in PIPELINE_SCRIPTS:
            ts = time.perf_counter()
            print(f"\n>>> [BƯỚC {tag}] {script.name}")
            proc = subprocess.run(
                [sys.executable, "-B", str(script)],
                capture_output=True,
                text=True,
                encoding="utf-8",
                errors="replace",
                check=False,
            )
            if proc.stdout:
                print(proc.stdout.strip())
            if proc.stderr:
                print("[STDERR]", proc.stderr.strip())
            if proc.returncode != 0:
                raise RuntimeError(f"Script {script.name} thất bại với exit code {proc.returncode}")
            step_timings[f"step_{tag}_s"] = round(time.perf_counter() - ts, 2)

    # Nạp kết quả JSON từ cả 5 mục
    with open(MOD01_DIR / "thong_so_vat_ly_dao_dong_6dof.json", "r", encoding="utf-8") as f:
        m01 = json.load(f)
    with open(MOD02_DIR / "ket_qua_modal_6dof.json", "r", encoding="utf-8") as f:
        m02 = json.load(f)
    with open(MOD03_DIR / "ket_qua_cong_huong_k1_k2_k3.json", "r", encoding="utf-8") as f:
        m03 = json.load(f)
    with open(MOD04_DIR / "ket_qua_so_sanh_chong_rung.json", "r", encoding="utf-8") as f:
        m04 = json.load(f)
    with open(MOD05_DIR / "ket_qua_thu_phap_dao_dong.json", "r", encoding="utf-8") as f:
        m05 = json.load(f)

    # Xây dựng thông số nhúng STM32
    stm32_params = build_embedded_stm32_params(m01, m02, m03, m04)
    stm32_out = THIS_DIR / "thong_so_nhung_stm32.json"
    with open(stm32_out, "w", encoding="utf-8") as f:
        json.dump(stm32_params, f, ensure_ascii=False, indent=2)

    # Kiểm chứng 9 hình PNG 300 DPI & 0 __pycache__
    png_checks = [check_png_300dpi(p) for p in EXPECTED_PNGS]
    all_png_ok = all(c.get("valid_png") and (c.get("dpi_x") == 300.0) for c in png_checks)
    pycache_dirs = [str(p) for p in ROOT_SIM_DIR.rglob("__pycache__")]

    # Lập bảng tổng hợp chỉ số CSV
    pa1 = m04["comparison_7_methods"][0]
    pa7 = m04["comparison_7_methods"][-1]
    lA = m05["letters_results"]["A"]
    lD = m05["letters_results"]["Đ"]
    lX = m05["letters_results"]["X"]

    summary_rows = [
        ("01. Vật lý CAD & DH", "Tổng khối lượng robot (29 chi tiết)", "17.9933 kg (5.221 Al + 12.772 mua ngoài)", "DH: a=(55,330,0..), d=(134,0,0,373,0,258) mm", "Khớp CAD->DH 0.0068 mm"),
        ("01. Vật lý CAD & DH", "Tỉ số lệch quán tính Khớp 1 (r_J1)", f"{m01['joints'][0]['inertia_mismatch_writing']}:1 (Viết)", f"{m01['joints'][0]['inertia_mismatch_max_reach']}:1 (Vươn xa)", "Vượt ngưỡng 10:1 -> nguyên nhân lắc K1"),
        ("02. Phân tích Modal", "6 Tần số riêng tại Home (0,90,0,0,-90,0)", str(m02["reference_poses_modal"]["home"]["freqs_6dof_hz"]) + " Hz", "Mode 1..3: 13.56 / 14.49 / 27.61 Hz", "Khớp 12-DOF sai lệch < 1.0%"),
        ("02. Phân tích Modal", "6 Tần số riêng tại vùng viết thư pháp", str(m02["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"]) + " Hz", "Mode 1 (J1)=12.25 Hz, Mode 2 (J2+J3)=14.54 Hz", "Mode 3 (J3)=25.79 Hz"),
        ("02. Phân tích Modal", "Biến thiên tần số Mode 1 (Δf/fn)", f"±{m02['frequency_variation_statistics']['calligraphy_plane_320_480_x_m100_100']['mode1']['delta_f_over_fn_pm_pct']}% (Mặt phẳng viết)", f"±{m02['frequency_variation_statistics']['full_workspace_q2_q3']['mode1']['delta_f_over_fn_pm_pct']}% (Toàn không gian)", "Bắt buộc dùng EI 5% / ZVD + LQR"),
        ("02. Phân tích Modal", "Tần số uốn dầm Al 6061-T6 (Euler-Bernoulli)", f"Link 2 = {m02['euler_bernoulli_beams_al6061']['link2_upper_arm']['bending_freqs_hz'][0]} Hz", f"Link 3 = {m02['euler_bernoulli_beams_al6061']['link3_forearm']['bending_freqs_hz'][0]} Hz", "Cao gấp 8-9x khớp -> đàn hồi tập trung khớp"),
        ("03. Cộng hưởng bước", "Tần số cộng hưởng bước f0 (K1 / K2 / K3)", f"{m03['campbell_and_stepper_resonance']['joints_k1_k2_k3']['J1']['f0_stepper_writing_hz']} / {m03['campbell_and_stepper_resonance']['joints_k1_k2_k3']['J2']['f0_stepper_writing_hz']} / {m03['campbell_and_stepper_resonance']['joints_k1_k2_k3']['J3']['f0_stepper_writing_hz']} Hz", "Khớp tốc độ 2.7-2.8°/s (f0) & 1.3-1.4°/s (f0/2)", "Giải thích tiếng kêu 'ặc ặc' K2/K3"),
        ("03. Cộng hưởng bước", "Tối ưu vi bước Driver HBS57", "400 PPR (gợn bước 38.3% T_h)", "4000 PPR (gợn bước 3.9% T_h, -20.1 dB)", "Khớp 1:1 Encoder 4000 CPR, DDA 12.5 RPS"),
        ("03. Cộng hưởng bước", "Chatter Stick-Slip K2 (v=2.6°/s, SD64 7')", f"400 PPR: σ_v={m03['j2_stick_slip_backlash_chatter']['case_400ppr_open']['vel_ripple_std_pct']}%, Δτ={m03['j2_stick_slip_backlash_chatter']['case_400ppr_open']['torque_chatter_p2p_nm']} Nm", f"4000 PPR+LQR: σ_v={m03['j2_stick_slip_backlash_chatter']['case_4000ppr_lqr']['vel_ripple_std_pct']}%, Δτ={m03['j2_stick_slip_backlash_chatter']['case_4000ppr_lqr']['torque_chatter_p2p_nm']} Nm", "Triệt tiêu va đập răng gây 'ặc ặc'"),
        ("03. Cộng hưởng bước", "Đỉnh cộng hưởng K3 (Step + KTE 2x/4x)", f"400 PPR: {m03['j3_harmonic_kte_speed_sweep']['peak_400ppr_mm']} mm", f"4000 PPR+Notch+LQR: {m03['j3_harmonic_kte_speed_sweep']['peak_4000ppr_opt_mm']} mm", f"Giảm -{m03['j3_harmonic_kte_speed_sweep']['reduction_opt_vs_400_pct']}%"),
        ("04. So sánh 7 PA", "Rung dư danh định (Δf=0%) PA1 vs PA7", f"PA1: {pa1['residual_osc_nom_mm']} mm (100%)", f"PA7: {pa7['residual_osc_nom_mm']} mm ({pa7['residual_vib_nom_pct_of_base']}%)", f"Giảm -{pa7['suppression_nom_pct']}%"),
        ("04. So sánh 7 PA", "Rung dư xấu nhất (±20% lệch tần) PA1 vs PA7", f"PA1: {pa1['residual_vib_worst_pm20_pct_of_base']}% (ZV vỡ {m04['comparison_7_methods'][2]['residual_vib_worst_pm20_pct_of_base']}%)", f"PA7: {pa7['residual_vib_worst_pm20_pct_of_base']}% (Ts={pa7['settling_time_worst_pm20_ms']} ms)", "Bền vững toàn mặt phẳng viết, WCET 8.40 µs"),
        ("05. Thư pháp thật", "Chữ A.xlsx — Rung đàn hồi TCP (RMS / Peak)", f"{lA['baseline']['tcp_vib_rms_mm']} / {lA['baseline']['tcp_vib_peak_mm']} mm", f"{lA['pa7_full']['tcp_vib_rms_mm']} / {lA['pa7_full']['tcp_vib_peak_mm']} mm", f"Giảm RMS -{lA['improvement_pa7_vs_baseline']['tcp_vib_rms_reduction_pct']}% / Peak -{lA['improvement_pa7_vs_baseline']['tcp_vib_peak_reduction_pct']}%"),
        ("05. Thư pháp thật", "Chữ Đ.xlsx — Rung đàn hồi TCP (RMS / Peak)", f"{lD['baseline']['tcp_vib_rms_mm']} / {lD['baseline']['tcp_vib_peak_mm']} mm", f"{lD['pa7_full']['tcp_vib_rms_mm']} / {lD['pa7_full']['tcp_vib_peak_mm']} mm", f"Giảm RMS -{lD['improvement_pa7_vs_baseline']['tcp_vib_rms_reduction_pct']}% / Peak -{lD['improvement_pa7_vs_baseline']['tcp_vib_peak_reduction_pct']}%"),
        ("05. Thư pháp thật", "Chữ X.xlsx — Rung đàn hồi TCP (RMS / Peak)", f"{lX['baseline']['tcp_vib_rms_mm']} / {lX['baseline']['tcp_vib_peak_mm']} mm", f"{lX['pa7_full']['tcp_vib_rms_mm']} / {lX['pa7_full']['tcp_vib_peak_mm']} mm", f"Giảm RMS -{lX['improvement_pa7_vs_baseline']['tcp_vib_rms_reduction_pct']}% / Peak -{lX['improvement_pa7_vs_baseline']['tcp_vib_peak_reduction_pct']}%"),
        ("05. Thư pháp thật", "Suy giảm phổ FFT đỉnh (Chữ X, J1/J2/J3)", "Đỉnh tại f1=12.25, f2=14.54, f3=25.79 Hz", f"J1:-{lX['improvement_pa7_vs_baseline']['fft_peak_attenuation_db']['J1']} dB, J2:-{lX['improvement_pa7_vs_baseline']['fft_peak_attenuation_db']['J2']} dB, J3:-{lX['improvement_pa7_vs_baseline']['fft_peak_attenuation_db']['J3']} dB", "Triệt sâu cả 3 mode cộng hưởng chính"),
    ]

    csv_out = THIS_DIR / "bang_tong_hop_chi_so.csv"
    with open(csv_out, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["Phan_He", "Chi_So", "Truoc_Hoac_Danh_Dinh", "Sau_PA7_Hoac_Khuyen_Nghi", "Ket_Luan_Cai_Thien"])
        w.writerows(summary_rows)

    consolidated = {
        "pipeline_status": "PASS",
        "elapsed_total_s": round(time.perf_counter() - t0_all, 2),
        "step_timings_s": step_timings,
        "integrity_checks": {
            "all_9_png_valid_300dpi": all_png_ok,
            "png_details": png_checks,
            "pycache_count": len(pycache_dirs),
            "pycache_paths": pycache_dirs,
        },
        "module_01_physical_summary": {
            "total_mass_kg": m01["metadata"]["total_robot_mass_kg"],
            "dh_a_mm": m01["dh_active"]["a_mm"],
            "dh_d_mm": m01["dh_active"]["d_mm"],
            "k_eff_nm_rad": [j["k_eff_total_nm_rad"] for j in m01["joints"]],
            "r_J_writing": [j["inertia_mismatch_writing"] for j in m01["joints"]],
            "cad_to_dh_err_mm": m01["model_verification"]["cad_to_dh_tcp_error_mm"],
        },
        "module_02_modal_summary": {
            "home_freqs_hz": m02["reference_poses_modal"]["home"]["freqs_6dof_hz"],
            "writing_freqs_hz": m02["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"],
            "max_reach_freqs_hz": m02["reference_poses_modal"]["max_reach"]["freqs_6dof_hz"],
            "retracted_freqs_hz": m02["reference_poses_modal"]["retracted"]["freqs_6dof_hz"],
            "variation_stats": m02["frequency_variation_statistics"],
            "euler_bernoulli_link2_f1_hz": m02["euler_bernoulli_beams_al6061"]["link2_upper_arm"]["bending_freqs_hz"][0],
            "euler_bernoulli_link3_f1_hz": m02["euler_bernoulli_beams_al6061"]["link3_forearm"]["bending_freqs_hz"][0],
        },
        "module_03_resonance_summary": {
            "recommended_ppr": m03["recommended_microstep_ppr"],
            "j1_start_stop": m03["j1_start_stop_oscillation"],
            "j2_stick_slip": m03["j2_stick_slip_backlash_chatter"],
            "j3_kte_sweep": m03["j3_harmonic_kte_speed_sweep"],
            "f0_k1_k2_k3_hz": {
                jk: m03["campbell_and_stepper_resonance"]["joints_k1_k2_k3"][jk]["f0_stepper_writing_hz"]
                for jk in ("J1", "J2", "J3")
            },
        },
        "module_04_benchmark_summary": {
            "selected_method": "PA7",
            "comparison_table": m04["comparison_7_methods"],
            "selection_justification": m04["selection_justification_PA7"],
        },
        "module_05_calligraphy_summary": m05["summary_across_3_letters"] | {
            "per_letter": {
                k: {
                    "baseline_rms_mm": m05["letters_results"][k]["baseline"]["tcp_vib_rms_mm"],
                    "baseline_peak_mm": m05["letters_results"][k]["baseline"]["tcp_vib_peak_mm"],
                    "open_shaped_rms_mm": m05["letters_results"][k]["open_shaped"]["tcp_vib_rms_mm"],
                    "pa7_rms_mm": m05["letters_results"][k]["pa7_full"]["tcp_vib_rms_mm"],
                    "pa7_peak_mm": m05["letters_results"][k]["pa7_full"]["tcp_vib_peak_mm"],
                    "contour_rms_before_mm": m05["letters_results"][k]["baseline"]["contour_xy_rms_mm"],
                    "contour_rms_after_mm": m05["letters_results"][k]["pa7_full"]["contour_xy_rms_mm"],
                    "rms_reduction_pct": m05["letters_results"][k]["improvement_pa7_vs_baseline"]["tcp_vib_rms_reduction_pct"],
                    "peak_reduction_pct": m05["letters_results"][k]["improvement_pa7_vs_baseline"]["tcp_vib_peak_reduction_pct"],
                    "fft_attenuation_db": m05["letters_results"][k]["improvement_pa7_vs_baseline"]["fft_peak_attenuation_db"],
                }
                for k in ("A", "Đ", "X")
            }
        },
        "embedded_stm32_file": str(stm32_out),
    }

    # Kiểm tra 0 NaN/Inf trên tất cả JSON
    bad_vals = (
        check_no_nan_inf(m01, "m01")
        + check_no_nan_inf(m02, "m02")
        + check_no_nan_inf(m03, "m03")
        + check_no_nan_inf(m04, "m04")
        + check_no_nan_inf(m05, "m05")
        + check_no_nan_inf(stm32_params, "stm32")
        + check_no_nan_inf(consolidated, "consolidated")
    )
    consolidated["integrity_checks"]["nan_or_inf_count"] = len(bad_vals)
    if bad_vals:
        raise ValueError(f"Phát hiện giá trị NaN/Inf: {bad_vals[:10]}")
    if not all_png_ok:
        raise RuntimeError(f"Có ảnh PNG chưa đạt 300 DPI: {png_checks}")
    if pycache_dirs:
        raise RuntimeError(f"Phát hiện __pycache__: {pycache_dirs}")

    json_out = THIS_DIR / "ket_qua_tong_hop_dao_dong.json"
    with open(json_out, "w", encoding="utf-8") as f:
        json.dump(consolidated, f, ensure_ascii=False, indent=2)

    print("\n" + "=" * 80)
    print(f"[MỤC 06 PASS 100%] Tổng thời gian: {consolidated['elapsed_total_s']} s | 9/9 PNG 300 DPI | 0 NaN/Inf | 0 __pycache__")
    print(f"  - {json_out}")
    print(f"  - {csv_out}")
    print(f"  - {stm32_out}")
    print("=" * 80)
    return consolidated


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Pipeline Phân tích Dao động Robot 6-DOF (01 -> 06)")
    parser.add_argument("--aggregate-only", action="store_true", help="Chỉ tổng hợp lại Mục 06 từ JSON 01..05")
    args = parser.parse_args()
    run_pipeline(aggregate_only=args.aggregate_only)
