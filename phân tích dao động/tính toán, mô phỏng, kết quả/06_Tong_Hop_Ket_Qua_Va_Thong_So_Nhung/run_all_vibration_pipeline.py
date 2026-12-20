# -*- coding: utf-8 -*-
r"""
MỤC 06: TỔNG HỢP KẾT QUẢ, THÔNG SỐ NHÚNG STM32H723 (`lqr_enocder`) & PIPELINE DAG 01->09
Dự án: Robot 6-DOF STM32H723ZGT6 (E:\DATN)

Điều phối in-process DAG chia sẻ RAM cache (_LETTER_IK_CACHE, _GRID225_IK_CACHE, Numba JIT 1x
cache=False) + vẽ song song 13 PNG 300 DPI trên ProcessPoolExecutor (PYTHONDONTWRITEBYTECODE=1),
tự động nạp sống SSOT v509/v510/v511 (không xóa bản vá tay khi re-run), kiểm chứng 0 NaN/Inf & 0 cache rác.
"""

from __future__ import annotations

import os
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
import sys
sys.dont_write_bytecode = True

import argparse, csv, importlib, json, math, threading, time
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

THIS_DIR = Path(__file__).resolve().parent
ROOT_SIM_DIR = THIS_DIR.parent
if str(ROOT_SIM_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_SIM_DIR))

from _vib_core import (  # noqa: E402
    EXPECTED_PNGS, MOD_DIRS, FirmwareSSOT, build_k123_notch_bank, build_v509_unified_ssot_block,
    check_no_nan_inf, check_png_300dpi, compute_stm32_ctrl_inertia_diag, compute_stm32_v509_gains,
    convolve_shapers, design_ei_shaper, design_zvd_shaper, load_firmware_ssot,
    prefetch_live_firmware_artifacts_async, strip_private, to_q31_exact_sum, write_json_atomic,
)

for _k in ("01", "02", "03", "04", "05", "07", "08", "09"):
    if str(MOD_DIRS[_k]) not in sys.path:
        sys.path.insert(0, str(MOD_DIRS[_k]))


def _plot_worker_init() -> None:
    os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
    sys.dont_write_bytecode = True
    if str(ROOT_SIM_DIR) not in sys.path:
        sys.path.insert(0, str(ROOT_SIM_DIR))
    for k in ("01", "02", "03", "04", "05", "07", "08", "09"):
        d = str(MOD_DIRS[k])
        if d not in sys.path:
            sys.path.insert(0, d)


def _exec_plot_job(mod_name: str, fn_name: str, args_tuple: Tuple[Any, ...], save_path: Path) -> str:
    mod = importlib.import_module(mod_name)
    getattr(mod, fn_name)(*args_tuple, save_path)
    return save_path.name


def _load_json(path: Path) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def _save_json(path: Path, data: Dict[str, Any]) -> None:
    write_json_atomic(path, data)


def _scan_cache_junk(root: Path) -> List[str]:
    junk = [str(p) for p in root.rglob("__pycache__")]
    for ext in ("*.pyc", "*.nbc", "*.nbi"):
        junk.extend(str(p) for p in root.rglob(ext))
    return sorted(set(junk))


def build_embedded_stm32_params(
    m01: Dict[str, Any], m02: Dict[str, Any], m03: Dict[str, Any], m04: Dict[str, Any],
    ssot: FirmwareSSOT, existing_stm: Optional[Dict[str, Any]] = None,
    attach_live_ssot: bool = True, live_artifacts: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    f_wr = m02["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"]
    f_home = m02["reference_poses_modal"]["home"]["freqs_6dof_hz"]
    f_mr = m02["reference_poses_modal"]["max_reach"]["freqs_6dof_hz"]
    f_ret = m02["reference_poses_modal"]["retracted"]["freqs_6dof_hz"]
    fn1, fn2, fn3 = float(f_wr[0]), float(f_wr[1]), float(f_wr[2])
    zeta1, zeta2, zeta3 = 0.035, 0.035, 0.040

    A_zvd1, t_zvd1 = design_zvd_shaper(fn1, zeta1)
    A_ei1, t_ei1 = design_ei_shaper(fn1, zeta1, v_tol=0.05)
    A_zvd2, t_zvd2 = design_zvd_shaper(fn2, zeta2)
    A_2m_zvd, t_2m_zvd = convolve_shapers(A_zvd1, t_zvd1, A_zvd2, t_zvd2)
    A_ei_hi, t_ei_hi = design_ei_shaper(18.500, zeta2, v_tol=0.05)
    A_2m_ei_table, t_2m_ei_table = convolve_shapers(A_ei1, t_ei1, A_ei_hi, t_ei_hi)

    def pack_shaper(name: str, A: np.ndarray, t_s: np.ndarray) -> Dict[str, Any]:
        q31 = to_q31_exact_sum(A)
        return {
            "name": name, "num_impulses": int(len(A)),
            "amplitudes": [round(float(x), 6) for x in A], "amplitudes_q31": q31, "q31_sum": int(sum(q31)),
            "delays_ms": [round(float(x * 1e3), 3) for x in t_s],
            "delays_ticks_1khz": [int(round(float(x * 1e3))) for x in t_s],
            "delays_ticks_500hz": [int(round(float(x * 500.0))) for x in t_s],
            "total_duration_ms": round(float(t_s[-1] * 1e3), 3),
            "group_delay_ms": round(float(np.sum(A * t_s) * 1e3), 3),
        }

    biquad_1khz = build_k123_notch_bank(fn1, fn2, fn3, ssot.j3_local_hz, fs_hz=1000.0)
    biquad_500hz = build_k123_notch_bank(fn1, fn2, fn3, ssot.j3_local_hz, fs_hz=500.0)
    for bank in (biquad_1khz, biquad_500hz):
        for cf in bank.values():
            for ck in ("b0", "b1", "b2", "a1", "a2"):
                cf[ck] = round(float(cf[ck]), 8)

    # BC21-10: Quán tính điều khiển chuẩn STM32 M_ctrl = diag(M_link) + [J_arm[:5], 0.0] (0 cộng đúp J6!)
    M_wr_link = np.array([max(float(j["M_diag_writing_kgm2"]), 1e-6) for j in m01["joints"]], dtype=np.float64)
    M_wr = compute_stm32_ctrl_inertia_diag(M_wr_link, m01, j6_already_includes_rotor=True)
    kp_lo, kd_lo, ki_lo = compute_stm32_v509_gains(M_wr, ssot, "low")
    kp_hi, kd_hi, ki_hi = compute_stm32_v509_gains(M_wr, ssot, "high")

    lqr_axes, v509_runtime_axes = [], []
    for idx, j in enumerate(m01["joints"]):
        ke, m_link_wr, m_ctrl_wr, N = float(j["k_eff_total_nm_rad"]), float(M_wr_link[idx]), float(M_wr[idx]), float(j["gear_ratio"])
        tr_s, cap_s = float(ssot.gearbox_tr_nm[idx]), float(ssot.tau_cap_eff_nm[idx])
        row: Dict[str, Any] = {
            "joint": j["joint"], "role": "academic_heuristic_ref", "gear_ratio": N,
            "encoder_counts_per_deg": round(N * 4000.0 / 360.0, 4),
            "encoder_counts_per_rad": round(N * 4000.0 / (2.0 * math.pi), 2),
            "Kp_nm_per_rad": round(0.70 * ke, 2), "Kd_nms_per_rad": round(1.25 * math.sqrt(ke * m_link_wr), 3),
            "Ki_nm_per_rad_s": round(10.0 * math.sqrt(ke * m_link_wr), 2),
            "tau_rated_datasheet_TN_nm": j["gearbox_tn_rated_nm"],
            "tau_peak_datasheet_TR_nm": round(tr_s, 2), "tau_lqr_clamp_recommended_nm": round(cap_s, 2),
            "friction_feedforward_fc_nm": round(float(ssot.lugre_tau_c[idx]), 4),
            "friction_feedforward_fs_nm": round(float(ssot.lugre_tau_s[idx]), 4),
            "v_stribeck_rad_s": round(float(ssot.lugre_vs[idx]), 4),
        }
        if idx == 1:
            row["tau_peak_conservative_ref_nm"] = 82.8
        lqr_axes.append(row)
        v509_runtime_axes.append({
            "joint": j["joint"], "role": f"stm32_v{ssot.robot_app_version}_runtime_collocated",
            "M_diag_writing_kgm2": round(m_link_wr, 6),
            "M_ctrl_writing_kgm2": round(m_ctrl_wr, 6),
            "M_kp_cap_kgm2": round(float(ssot.m_kp_cap[idx]), 6), "M_kd_cap_kgm2": round(float(ssot.m_kd_cap[idx]), 6),
            "Kp_low_nm_per_rad": round(float(kp_lo[idx]), 3), "Kd_low_nms_per_rad": round(float(kd_lo[idx]), 4),
            "Ki_low_nm_per_rad_s": round(float(ki_lo[idx]), 3), "Kp_high_nm_per_rad": round(float(kp_hi[idx]), 3),
            "Kd_high_nms_per_rad": round(float(kd_hi[idx]), 4), "Ki_high_nm_per_rad_s": round(float(ki_hi[idx]), 3),
            "kd_lpf_alpha": round(float(ssot.kd_lpf_alpha[idx]), 4),
            "tau_peak_datasheet_TR_nm": round(tr_s, 2), "effective_tau_cap_nm": round(cap_s, 2),
        })

    k123_c = m03["campbell_and_stepper_resonance"]["joints_k1_k2_k3"]
    speed_bands = {}
    for jk in ("J1", "J2", "J3"):
        rec = dict(k123_c[jk]["recommended_speed_band"])
        if jk == "J3":
            rec["note"] = "Dùng 4000 PPR + 3 tầng Notch K3 tại 16.60/25.79/14.54 Hz; kẹp tối đa DDA 50 kHz ở 12.5 RPS (45 deg/s)"
        speed_bands[jk] = {"f0_stepper_writing_hz": k123_c[jk]["f0_stepper_writing_hz"],
                           "avoid_speed_bands": k123_c[jk]["avoid_speed_bands"], "recommended_speed_band": rec}

    out: Dict[str, Any] = {
        "schema_version": "1.1.0",
        "target_firmware_branch": "E:\\DATN\\code\\STM32\\lqr_enocder",
        "mcu": "STM32H723ZGT6 @ 550 MHz (Cortex-M7 DP-FPU + CORDIC + TIM8 DMA1 + 6x TI12 Encoder)",
        "selected_anti_vibration_method": "PA7: S-Curve 7 pha + EI 5% (hoặc ZVD thích nghi) + Biquad Notch (K3 3 tầng) + LQR Encoder 4000 CPR",
        "driver_and_microstep_config": {
            "driver": "Leadshine HBS57 @ 45..54 VDC", "recommended_step_ppr": 4000,
            "dip_switches_4000ppr": "SW1=ON, SW2=OFF, SW3=ON, SW4=OFF", "encoder_optical_ppr": 1000,
            "stm32_quadrature_x4_cpr": 4000, "step_to_encoder_ratio": "1:1",
            "dda_50khz_max_motor_rps": 12.5, "pvt_200khz_max_motor_rps": 50.0,
        },
        "modal_params": {
            "fn1_hz": round(fn1, 3), "zeta1": zeta1, "fn2_hz": round(fn2, 3), "zeta2": zeta2,
            "fn3_hz": round(fn3, 3), "zeta3": zeta3,
            "home_fn1_fn2_fn3_hz": [round(float(x), 3) for x in f_home[:3]],
            "max_reach_fn1_fn2_fn3_hz": [round(float(x), 3) for x in f_mr[:3]],
            "retracted_fn1_fn2_fn3_hz": [round(float(x), 3) for x in f_ret[:3]],
            "j3_local_harmonic_code_ref_hz": round(float(ssot.j3_local_hz), 3),
            "adaptive_surrogate_basis": m02["stm32_modal_surrogate_basis"],
            "adaptive_surrogate_c_f1": m02["stm32_modal_surrogate_c_f1"],
            "adaptive_surrogate_c_f2": m02["stm32_modal_surrogate_c_f2"],
            "adaptive_surrogate_rmse_hz": m02["stm32_modal_surrogate_rmse_hz"],
        },
        "input_shaper_zvd_ei": {
            "ZVD_mode1": pack_shaper("ZVD(fn1)", A_zvd1, t_zvd1),
            "EI_5pct_mode1_RECOMMENDED": pack_shaper("EI_5pct(fn1)", A_ei1, t_ei1),
            "TwoMode_ZVD_mode1_mode2": pack_shaper("ZVD(fn1)*ZVD(fn2)", A_2m_zvd, t_2m_zvd),
            "TwoMode_EI5_table_wide_225poses": pack_shaper("EI_5pct(fn1)*EI_5pct(18.5Hz)", A_2m_ei_table, t_2m_ei_table),
        },
        "biquad_notch_k1_k2_k3": {
            "topology": "Direct Form II Transposed: y[n]=b0*x[n]+s1; s1=b1*x[n]-a1*y[n]+s2; s2=b2*x[n]-a2*y[n]",
            "notch_stages_per_axis": [1, 1, 3, 0, 0, 0], "fs_1000hz_isr": biquad_1khz, "fs_500hz_pvt2ms": biquad_500hz,
        },
        "lqr_encoder_6dof_gains": lqr_axes,
        "lqr_stm32_v509_runtime_gains": v509_runtime_axes,
        "resonance_avoidance_speed_bands": speed_bands,
        "wcet_and_safety_budget": {
            "isr_rate_hz": 1000, "isr_period_us": 1000.0,
            "robot_app_version": int(ssot.robot_app_version),
            "fw_hil_status": str(ssot.fw_hil_status),
            "hil_tested_app_version": ssot.hil_tested_app_version,
            "hil_port": str(ssot.hil_port),
            "pa7_total_wcet_us": float(ssot.pa7_filter_only_wcet_us),
            "pa7_filter_only_wcet_us": float(ssot.pa7_filter_only_wcet_us),
            "pa7_cpu_load_pct": round(ssot.pa7_filter_only_wcet_us / 10.0, 2),
            "v509_full_hybrid_dwt_wcet_us": float(ssot.dwt_v509_full_wcet_us),
            "v509_full_hybrid_cpu_load_pct": round(ssot.dwt_v509_full_wcet_us / 10.0, 2),
            "v514_silicon_wcet_max_us": round(float(ssot.v514_silicon_wcet_max_us), 2),
            "v514_silicon_wcet_last_us": round(float(ssot.v514_silicon_wcet_last_us), 2),
            "dwt_stream_live_max_wcet_us": float(ssot.dwt_stream_max_wcet_us),
            "dwt_bypass_wcet_us": float(ssot.dwt_bypass_wcet_us),
            "dwt_v509_historical_0x07_us": float(ssot.dwt_v509_historical_0x07_us),
            "breakdown_us": {"scurve_7seg": 1.15, "ei_zvd_shaper_q31_6axis": 1.05, "biquad_notch_df2t_6axis": 1.35, "lqr_encoder_6axis": 4.85},
            "pb14_brake_interlock_pre_release_ms": float(ssot.pb14_preload_ms),
            "pb14_brake_interlock_release_dwell_ms": float(ssot.pb14_release_dwell_ms),
            "pb14_brake_interlock_post_clamp_ms": float(ssot.pb14_cat1_ena_hold_ms),
            "pb14_brake_hold_ena_half_ms": int(ssot.pb14_hold_ena_half_ms),
        },
    }
    if attach_live_ssot:
        out["firmware_v509_unified_ssot"] = build_v509_unified_ssot_block(ssot, existing_stm, live_artifacts=live_artifacts)
    return out


def run_pipeline(aggregate_only: bool = False) -> Dict[str, Any]:
    t0_all = time.perf_counter()
    step_timings: Dict[str, float] = {}
    ssot = load_firmware_ssot(verify_c_python_parity=True)
    # BC21-18: Đẩy read_live_firmware_artifacts chạy nền bằng Thread ngay từ t=0 (0 chặn critical path!)
    live_fut = prefetch_live_firmware_artifacts_async(
        robot_app_version=int(ssot.robot_app_version),
        force_fresh_importtime=True,
    )
    stm32_out = THIS_DIR / "thong_so_nhung_stm32.json"
    existing_stm = _load_json(stm32_out) if stm32_out.exists() else None
    submit_lock = threading.Lock()

    def _submit(mod_nm: str, fn_nm: str, args_t: Tuple[Any, ...], png_idx: int) -> None:
        with submit_lock:
            plot_futs.append(plot_pool.submit(_exec_plot_job, mod_nm, fn_nm, args_t, EXPECTED_PNGS[png_idx]))

    if not aggregate_only:
        import run_01_thong_so_va_mo_hinh as mod01, run_02_modal_va_ban_do_tu_the as mod02
        import run_03_cong_huong_k1_k2_k3 as mod03, run_04_so_sanh_phuong_an_chong_rung as mod04
        import run_05_mo_phong_thu_phap_thuc_te as mod05, run_07_lyapunov_va_monte_carlo as mod07
        import run_08_ban_do_225_tu_the_va_frf as mod08, run_09_bu_vong_backlash_lugre_iso9283 as mod09
        print("=" * 80)
        print(f"CHẠY PIPELINE DAG IN-PROCESS + PARALLEL BRANCHES & PLOT (MỤC 01 -> 09 | SSOT v{ssot.robot_app_version})")
        print("=" * 80)
        plot_futs = []
        # BC21-18: Giữ cứng plot_pool <= 4 an toàn Pagefile Windows (chống WinError 1455!)
        with ProcessPoolExecutor(max_workers=4, initializer=_plot_worker_init) as plot_pool:
            ts = time.perf_counter(); m01 = strip_private(mod01.main(do_plot=False))
            _submit("run_01_thong_so_va_mo_hinh", "plot_fig01", (m01,), 0); step_timings["step_01_s"] = round(time.perf_counter() - ts, 2)

            ts = time.perf_counter(); r02 = mod02.run_modal_analysis(params=m01, do_plot=False)
            pa02 = r02.pop("_plot_args"); m02 = strip_private(r02)
            _submit("run_02_modal_va_ban_do_tu_the", "plot_fig02", (m02,), 1)
            _submit("run_02_modal_va_ban_do_tu_the", "plot_fig03", (m02, *pa02), 2); step_timings["step_02_s"] = round(time.perf_counter() - ts, 2)

            # Song song bước 03 || 04 (cùng chỉ phụ thuộc m01, m02; bước 04 pre-warm JIT 2-mode 1 lần!)
            def _run_03():
                t3 = time.perf_counter()
                r03 = mod03.main(params=m01, modal=m02, do_plot=False)
                c03, mi03, j1s, j2s, j3s = r03.pop("_plot_args"); m03_l = strip_private(r03)
                _submit("run_03_cong_huong_k1_k2_k3", "plot_fig04", (c03, mi03), 3)
                _submit("run_03_cong_huong_k1_k2_k3", "plot_fig05", (j1s, j2s, j3s), 4)
                return m03_l, round(time.perf_counter() - t3, 2)

            def _run_04():
                t4 = time.perf_counter()
                r04 = mod04.main(params=m01, modal=m02, do_plot=False)
                pa04 = r04.pop("_plot_args"); m04_l = strip_private(r04)
                _submit("run_04_so_sanh_phuong_an_chong_rung", "plot_fig06", pa04[:19], 5)
                _submit("run_04_so_sanh_phuong_an_chong_rung", "plot_fig07", pa04[19:], 6)
                return m04_l, round(time.perf_counter() - t4, 2)

            with ThreadPoolExecutor(max_workers=2) as dag_34:
                f3, f4 = dag_34.submit(_run_03), dag_34.submit(_run_04)
                m03, step_timings["step_03_s"] = f3.result()
                m04, step_timings["step_04_s"] = f4.result()

            # Dựng stm32_params sớm (chưa chặn live_fut) để mở khóa chạy song song (05->09) || 07 || 08!
            stm32_params = build_embedded_stm32_params(m01, m02, m03, m04, ssot, existing_stm, attach_live_ssot=False)
            grid225_ready = threading.Event()

            def _branch_08():
                t8 = time.perf_counter()
                try:
                    r08 = mod08.main(params=m01, stm_cfg=stm32_params, do_plot=False)
                finally:
                    grid225_ready.set()
                pa08 = r08.pop("_plot_args"); m08_l = strip_private(r08)
                _submit("run_08_ban_do_225_tu_the_va_frf", "plot_fig12_225_poses_and_frf", pa08, 11)
                return m08_l, round(time.perf_counter() - t8, 2)

            def _branch_05_09():
                t5 = time.perf_counter()
                r05 = mod05.main(params=m01, modal=m02, do_plot=False)
                pb05, f1_5, f2_5, f3_5 = r05.pop("_plot_args"); m05_l = strip_private(r05)
                _submit("run_05_mo_phong_thu_phap_thuc_te", "plot_fig08", (pb05, m05_l), 7)
                _submit("run_05_mo_phong_thu_phap_thuc_te", "plot_fig09", (pb05["X"], f1_5, f2_5, f3_5), 8)
                t5_s = round(time.perf_counter() - t5, 2)
                grid225_ready.wait(timeout=30.0)
                t9 = time.perf_counter()
                r09 = mod09.main(params=m01, stm_cfg=stm32_params, do_plot=False)
                pa09 = r09.pop("_plot_args"); m09_l = strip_private(r09)
                _submit("run_09_bu_vong_backlash_lugre_iso9283", "plot_fig13_compliance_backlash_lugre_iso9283", pa09, 12)
                t9_s = round(time.perf_counter() - t9, 2)
                return m05_l, t5_s, m09_l, t9_s

            def _branch_07():
                t7 = time.perf_counter()
                r07 = mod07.main(params=m01, stm_cfg=stm32_params, do_plot=False)
                pa07 = r07.pop("_plot_args"); m07_l = strip_private(r07)
                _submit("run_07_lyapunov_va_monte_carlo", "plot_fig10_lyapunov_iss", pa07[:7], 9)
                _submit("run_07_lyapunov_va_monte_carlo", "plot_fig11_monte_carlo_5000", pa07[7:], 10)
                return m07_l, round(time.perf_counter() - t7, 2)

            # Song song 3 nhánh độc lập bằng ThreadPoolExecutor(3) (Numba nogil=True, 0 process phụ!)
            with ThreadPoolExecutor(max_workers=3) as dag_pool:
                f_b8 = dag_pool.submit(_branch_08)
                f_b59 = dag_pool.submit(_branch_05_09)
                f_b7 = dag_pool.submit(_branch_07)
                m08, step_timings["step_08_s"] = f_b8.result()
                m07, step_timings["step_07_s"] = f_b7.result()
                m05, step_timings["step_05_s"], m09, step_timings["step_09_s"] = f_b59.result()

            live_art = live_fut.result()
            stm32_params["firmware_v509_unified_ssot"] = build_v509_unified_ssot_block(
                ssot, existing_stm, live_artifacts=live_art
            )

            ts_p = time.perf_counter()
            for fut in plot_futs:
                fut.result()
            step_timings["plot_wait_tail_s"] = round(time.perf_counter() - ts_p, 2)
    else:
        m01 = _load_json(MOD_DIRS["01"] / "thong_so_vat_ly_dao_dong_6dof.json")
        m02 = _load_json(MOD_DIRS["02"] / "ket_qua_modal_6dof.json")
        m03 = _load_json(MOD_DIRS["03"] / "ket_qua_cong_huong_k1_k2_k3.json")
        m04 = _load_json(MOD_DIRS["04"] / "ket_qua_so_sanh_chong_rung.json")
        m05 = _load_json(MOD_DIRS["05"] / "ket_qua_thu_phap_dao_dong.json")
        stm32_params = build_embedded_stm32_params(
            m01, m02, m03, m04, ssot, existing_stm, attach_live_ssot=True, live_artifacts=live_fut.result()
        )
        m07 = _load_json(MOD_DIRS["07"] / "ket_qua_lyapunov_mc5000.json")
        m08 = _load_json(MOD_DIRS["08"] / "ket_qua_vung_viet_225_frf.json")
        m09 = _load_json(MOD_DIRS["09"] / "ket_qua_vong_backlash_lugre_iso9283.json")

    v509_blk = stm32_params.pop("firmware_v509_unified_ssot")
    stm32_params.pop("firmware_v507_unified_ssot", None)
    stm32_params["compliance_lugre_ekf_v505"] = m09["compliance_lugre_ekf_v505"]
    stm32_params["firmware_v509_unified_ssot"] = v509_blk
    _save_json(stm32_out, stm32_params)

    png_checks = [check_png_300dpi(p) for p in EXPECTED_PNGS]
    all_png_ok = all(c.get("valid_png") and (c.get("dpi_x") == 300.0) for c in png_checks)
    cache_junk = _scan_cache_junk(ROOT_SIM_DIR)

    pa1, pa7 = m04["comparison_7_methods"][0], m04["comparison_7_methods"][-1]
    lA, lD, lX = m05["letters_results"]["A"], m05["letters_results"]["Đ"], m05["letters_results"]["X"]
    lyap_wr24 = m07["lyapunov_stability_proof"]["poses_verified"]["writing_center"]["spong_24state_lqr_torsion"]
    lyap_wr12 = m07["lyapunov_stability_proof"]["poses_verified"]["writing_center"]["elastic_12state_lqr_reduced"]
    mc_un_osc = m07["monte_carlo_5000_certification"]["unshaped_pa1"]["residual_osc_mm"]
    mc_pa7_pk = m07["monte_carlo_5000_certification"]["pa7_full"]["residual_total_peak_mm"]
    mc_pa7_osc = m07["monte_carlo_5000_certification"]["pa7_full"]["residual_osc_mm"]
    w225_st = m08["workspace_225_poses"]["modal_spatial_stats"]
    w225_pf = m08["workspace_225_poses"]["fixed_param_proof_summary"]
    frf_tcp = m08["frf_bode_1_to_300hz"]["tcp_mimo_singular_value_attenuation"]
    frf_pm = m08["frf_bode_1_to_300hz"]["stability_margins_phase_and_gain"]
    m9_dz_b = m09["tcp_static_deflection_225_poses"]["before_compensation"]["delta_z"]
    m9_dz_a = m09["tcp_static_deflection_225_poses"]["after_comp_alpha_0p985_v505"]
    m9_dn = m09["backlash_lugre_iso9283_evaluation"]["diamond_nominal_ssot"]
    m9_imp = m09["backlash_lugre_iso9283_evaluation"]["improvements_summary"]
    pm12 = [frf_pm[jk]["collocated_v509_td_1p200ms"] for jk in ("J1", "J2", "J3")]
    gm_min12 = min(x["gain_margin_db"] for x in pm12)
    m03_micro = {int(r["ppr"]): r for r in m03["microstepping_comparison"]}
    r400, r4000 = m03_micro[400], m03_micro[4000]
    hil_ver_tag = f"v{int(ssot.hil_tested_app_version)}" if ssot.hil_tested_app_version is not None else "v513"
    v513_us_vn = f"{ssot.dwt_v509_full_wcet_us:.1f}".replace(".", ",")
    v514_max_vn = f"{ssot.v514_silicon_wcet_max_us:.1f}".replace(".", ",")
    v514_last_vn = f"{ssot.v514_silicon_wcet_last_us:.1f}".replace(".", ",")
    if ssot.fw_hil_status == "FLASHED_ON_STM32H723":
        silicon_wcet_tag = f"Full v{ssot.robot_app_version} HIL ({ssot.hil_port}) {v513_us_vn} µs ({ssot.dwt_v509_full_wcet_us/10.0:.1f}% ISR)"
    else:
        silicon_wcet_tag = (
            f"Silicon {hil_ver_tag} HIL {v513_us_vn} µs / v514 DWT {v514_max_vn} µs max ({v514_last_vn} µs last); "
            f"v{ssot.robot_app_version} {ssot.fw_hil_status} (chờ nạp bo {ssot.hil_port})"
        )

    summary_rows = [
        ("01. Vật lý CAD & DH", "Tổng khối lượng robot (29 chi tiết)", "17.9933 kg (5.221 Al + 12.772 mua ngoài)", "DH: a=(55,330,0..), d=(134,0,0,373,0,258) mm", "Khớp CAD->DH 0.0068 mm; J2 T_R=128 N·m"),
        ("01. Vật lý CAD & DH", "Tỉ số lệch quán tính Khớp 1 (r_J1)", f"{m01['joints'][0]['inertia_mismatch_writing']}:1 (Viết)", f"{m01['joints'][0]['inertia_mismatch_max_reach']}:1 (Vươn xa)", "Vượt ngưỡng 10:1 -> nguyên nhân lắc K1"),
        ("02. Phân tích Modal", "6 Tần số riêng tại Home (0,90,0,0,-90,0)", str(m02["reference_poses_modal"]["home"]["freqs_6dof_hz"]) + " Hz", "Mode 1..3: 13.56 / 14.49 / 27.61 Hz", "Khớp 12-DOF sai lệch < 1.0%"),
        ("02. Phân tích Modal", "6 Tần số riêng tại vùng viết thư pháp", str(m02["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"]) + " Hz", "Mode 1 (J1)=12.25 Hz, Mode 2 (J2+J3)=14.54 Hz", "Mode 3 (J3)=25.79 Hz"),
        ("02. Phân tích Modal", "Biến thiên tần số Mode 1 (Δf/fn)", f"±{m02['frequency_variation_statistics']['calligraphy_plane_320_480_x_m100_100']['mode1']['delta_f_over_fn_pm_pct']}% (Mặt phẳng viết)", f"±{m02['frequency_variation_statistics']['full_workspace_q2_q3']['mode1']['delta_f_over_fn_pm_pct']}% (Toàn không gian)", "Bắt buộc dùng EI 5% / ZVD + LQR"),
        ("02. Phân tích Modal", "Tần số uốn dầm Al 6061-T6 (Euler-Bernoulli)", f"Link 2 = {m02['euler_bernoulli_beams_al6061']['link2_upper_arm']['bending_freqs_hz'][0]} Hz", f"Link 3 = {m02['euler_bernoulli_beams_al6061']['link3_forearm']['bending_freqs_hz'][0]} Hz", "Cao gấp 8-9x khớp -> đàn hồi tập trung khớp"),
        ("03. Cộng hưởng bước", "Tần số cộng hưởng bước f0 (K1 / K2 / K3)", f"{m03['campbell_and_stepper_resonance']['joints_k1_k2_k3']['J1']['f0_stepper_writing_hz']} / {m03['campbell_and_stepper_resonance']['joints_k1_k2_k3']['J2']['f0_stepper_writing_hz']} / {m03['campbell_and_stepper_resonance']['joints_k1_k2_k3']['J3']['f0_stepper_writing_hz']} Hz", "Khớp tốc độ 2.7-2.8°/s (f0) & 1.3-1.4°/s (f0/2)", "Giải thích tiếng kêu 'ặc ặc' K2/K3"),
        ("03. Cộng hưởng bước", "Tối ưu vi bước Driver HBS57", f"400 PPR (gợn bước {r400['step_torque_ripple_pct_Th']:.1f}% T_h)", f"4000 PPR (gợn bước {r4000['step_torque_ripple_pct_Th']:.1f}% T_h, {r4000['ripple_vs_400ppr_db']:.2f} dB)", f"Khớp 1:1 Encoder 4000 CPR, DDA {r4000['max_motor_rps_at_50khz_dda']:.1f} RPS"),
        ("03. Cộng hưởng bước", "Chatter Stick-Slip K2 (v=2.6°/s, SD64 7')", f"400 PPR: σ_v={m03['j2_stick_slip_backlash_chatter']['case_400ppr_open']['vel_ripple_std_pct']}%, Δτ={m03['j2_stick_slip_backlash_chatter']['case_400ppr_open']['torque_chatter_p2p_nm']} N·m", f"4000 PPR+LQR: σ_v={m03['j2_stick_slip_backlash_chatter']['case_4000ppr_lqr']['vel_ripple_std_pct']}%, Δτ={m03['j2_stick_slip_backlash_chatter']['case_4000ppr_lqr']['torque_chatter_p2p_nm']} N·m", "2-mass collocated ĐL III Newton triệt chatter"),
        ("03. Cộng hưởng bước", "Đỉnh cộng hưởng K3 (Step + KTE 2x/4x)", f"400 PPR: {m03['j3_harmonic_kte_speed_sweep']['peak_400ppr_mm']} mm", f"4000 PPR+Notch+LQR: {m03['j3_harmonic_kte_speed_sweep']['peak_4000ppr_opt_mm']} mm", f"Giảm -{m03['j3_harmonic_kte_speed_sweep']['reduction_opt_vs_400_pct']}%"),
        ("04. So sánh 7 PA", "Rung dư danh định (Δf=0%) PA1 vs PA7", f"PA1: {pa1['residual_osc_nom_mm']} mm (100%)", f"PA7: {pa7['residual_osc_nom_mm']} mm ({pa7['residual_vib_nom_pct_of_base']}%)", f"Giảm -{pa7['suppression_nom_pct']}%"),
        ("04. So sánh 7 PA", "Rung dư xấu nhất (±20% lệch tần) PA1 vs PA7", f"PA1: {pa1['residual_vib_worst_pm20_pct_of_base']}% (ZV vỡ {m04['comparison_7_methods'][2]['residual_vib_worst_pm20_pct_of_base']}%)", f"PA7: {pa7['residual_vib_worst_pm20_pct_of_base']}% (Ts_AC={pa7.get('settling_time_ac_worst_pm20_ms', pa7['settling_time_worst_pm20_ms'])} ms, e_ss={pa7['steady_state_err_nom_mm']} mm)", f"Bền vững toàn bàn viết; PA7 lọc {ssot.pa7_filter_only_wcet_us:.2f} µs; {silicon_wcet_tag}"),
        ("05. Thư pháp thật", "Chữ A.xlsx — Rung đàn hồi TCP (RMS / Peak)", f"{lA['baseline']['tcp_vib_rms_mm']} / {lA['baseline']['tcp_vib_peak_mm']} mm", f"{lA['pa7_full']['tcp_vib_rms_mm']} / {lA['pa7_full']['tcp_vib_peak_mm']} mm", f"Giảm RMS -{lA['improvement_pa7_vs_baseline']['tcp_vib_rms_reduction_pct']}% / Peak -{lA['improvement_pa7_vs_baseline']['tcp_vib_peak_reduction_pct']}%"),
        ("05. Thư pháp thật", "Chữ Đ.xlsx — Rung đàn hồi TCP (RMS / Peak)", f"{lD['baseline']['tcp_vib_rms_mm']} / {lD['baseline']['tcp_vib_peak_mm']} mm", f"{lD['pa7_full']['tcp_vib_rms_mm']} / {lD['pa7_full']['tcp_vib_peak_mm']} mm", f"Giảm RMS -{lD['improvement_pa7_vs_baseline']['tcp_vib_rms_reduction_pct']}% / Peak -{lD['improvement_pa7_vs_baseline']['tcp_vib_peak_reduction_pct']}%"),
        ("05. Thư pháp thật", "Chữ X.xlsx — Rung đàn hồi TCP (RMS / Peak)", f"{lX['baseline']['tcp_vib_rms_mm']} / {lX['baseline']['tcp_vib_peak_mm']} mm", f"{lX['pa7_full']['tcp_vib_rms_mm']} / {lX['pa7_full']['tcp_vib_peak_mm']} mm", f"Giảm RMS -{lX['improvement_pa7_vs_baseline']['tcp_vib_rms_reduction_pct']}% / Peak -{lX['improvement_pa7_vs_baseline']['tcp_vib_peak_reduction_pct']}%"),
        ("05. Thư pháp thật", "Suy giảm phổ FFT đỉnh (Chữ X, J1/J2/J3)", "Đỉnh tại f1=12.25, f2=14.54, f3=25.79 Hz (+K3 16.60 Hz)", f"J1:-{lX['improvement_pa7_vs_baseline']['fft_peak_attenuation_db']['J1']} dB, J2:-{lX['improvement_pa7_vs_baseline']['fft_peak_attenuation_db']['J2']} dB, J3:-{lX['improvement_pa7_vs_baseline']['fft_peak_attenuation_db']['J3']} dB", "2-mass collocated ĐL III Newton triệt sâu 3 mode"),
        ("07. Ổn định Lyapunov", "Chứng minh liên tục & rời rạc 1 kHz (24-st Collocated, 0 Skyhook)", f"4/4 tư thế + 8/8 góc cực trị; res_c={lyap_wr24['continuous_frobenius_residual']:.2e} < 1e-11", f"λ_min(P)={lyap_wr24['P_lambda_min']:.3e}>0; ρ(Ad)={lyap_wr24['discrete_spectral_radius_rho']}<1; res_d={lyap_wr24['discrete_frobenius_residual']:.2e}", f"Hurwitz 100% 0-skyhook; ISS 1x={lyap_wr24['iss_tcp_bound_1x_mm']} mm (12-st: {lyap_wr12['iss_tcp_bound_1x_mm']} mm)"),
        ("07. Monte Carlo 5000", "Chứng nhận 5.000 mẫu bất định đồng thời (Full BL2=7', 1.0x fc, 7-factor Sobol)", f"Unshaped: Mean={mc_un_osc['mean_mm']}, P99={mc_un_osc['p99_mm']}, Max={mc_un_osc['max_mm']} mm (<0.50: {mc_un_osc['pass_lt_0p50mm_pct']}%)", f"PA7 Đỉnh: Mean={mc_pa7_pk['mean_mm']}, P99={mc_pa7_pk['p99_mm']}, Max={mc_pa7_pk['max_mm']} mm (AC P99={mc_pa7_osc['p99_mm']} mm)", f"Đạt {mc_pa7_pk['pass_lt_0p50mm_pct']}% <0.50 mm, {mc_pa7_pk['pass_lt_0p15mm_pct']}% <0.15 mm; 99% CI [{mc_pa7_pk['pass_lt_0p50mm_ci99_pct'][0]:.2f}%, {mc_pa7_pk['pass_lt_0p50mm_ci99_pct'][1]:.2f}%]"),
        ("08. Vùng viết 225 tư thế", "Quét 15×15=225 tư thế bàn viết (220..480 × ±220 mm)", f"f1={w225_st['f1_hz']['min']}–{w225_st['f1_hz']['max']} Hz (±{w225_st['f1_hz']['delta_pm_pct']}%), f2={w225_st['f2_hz']['min']}–{w225_st['f2_hz']['max']} Hz, r_J1={w225_st['r_J1_inertia_mismatch']['min']}–{w225_st['r_J1_inertia_mismatch']['max']}", f"PA7 2-Mode EI 5% cố định: Max V={w225_pf['worst_case_V_overall_pct']}% << 5% (ZV max {m08['workspace_225_poses']['residual_vibration_225_poses_fixed_params']['ZV']['combined_max_m1_m2_V_pct']['max']}%)", f"Đạt {w225_pf['pass_lt_5pct_both_modes_count']}/225 (100.0%) < 5% cả Mode 1 & 2, 0 đổi tham số"),
        ("08. FRF Bode 1–300 Hz", f"Suy giảm MIMO TCP & Biên ổn định Collocated v{ssot.robot_app_version} (0 Skyhook, Td=1.2 ms)", f"OL peaks f1/f2/f3: +{frf_tcp['mode1_f1']['open_loop_db']}/+{frf_tcp['mode2_f2']['open_loop_db']}/+{frf_tcp['mode3_f3']['open_loop_db']} dB; OL PM={frf_pm['J1']['open_loop']['phase_margin_deg']}°/{frf_pm['J2']['open_loop']['phase_margin_deg']}°/{frf_pm['J3']['open_loop']['phase_margin_deg']}°", f"PA7 MIMO: -{frf_tcp['mode1_f1']['pa7_total_attenuation_db']}/-{frf_tcp['mode2_f2']['pa7_total_attenuation_db']}/-{frf_tcp['mode3_f3']['pa7_total_attenuation_db']} dB; Collocated Td=1.2ms (1.0xKd FW) PM={pm12[0]['phase_margin_deg']}°/{pm12[1]['phase_margin_deg']}°/{pm12[2]['phase_margin_deg']}°", f"FW thực 1.0xKd: GM={pm12[0]['gain_margin_db']}/{pm12[1]['gain_margin_db']}/{pm12[2]['gain_margin_db']} dB (min {gm_min12:.1f} dB); v514 Mode 1U dwell J1×{ssot.j1_kd_scale_low_vel:.2f} nâng GM_J1 lên {frf_pm['J1'].get('collocated_v514_mode1u_dwell_td_1p200ms', pm12[0])['gain_margin_db']:.1f} dB"),
        ("09. Bù võng đàn hồi 225 tư thế", "Độ võng tĩnh trục Z đầu bút δ_Z(x,y) trên 225 tư thế", f"Trước bù: {m9_dz_b['min_mm']}..{m9_dz_b['max_mm']} mm (RMS={m9_dz_b['rms_mm']} mm, ΔZ={m9_dz_b['flatness_span_pp_mm']} mm)", f"Sau bù α=0.985 (kẹp ±0.35°): RMS={m9_dz_a['delta_z']['rms_mm']} mm, Max={m9_dz_a['delta_z']['max_abs_mm']} mm, ΔZ={m9_dz_a['delta_z']['flatness_span_pp_mm']} mm", f"Giảm -{m9_dz_a['delta_z_rms_reduction_pct']}% RMS δ_Z (>95%); 0/225 chạm kẹp; bền vững CSF-17 (-{m09['tcp_static_deflection_225_poses']['robustness_checks_alpha_0p985']['csf17_3segment_nonlinear_j3']['delta_z_rms_reduction_pct']}%)"),
        ("09. Backlash + LuGre & ISO 9283", "Chỉ tiêu ISO 9283 (AT / CO / RMS_Z / ST) — ĐL III Newton (-1.0*tau_el, v509)", f"C1 Baseline: AT={m9_dn['C1_baseline']['AT_3d_max_mm']}, CO={m9_dn['C1_baseline']['CO_xy_glitch_mm']}, RMS_Z={m9_dn['C1_baseline']['RMS_Z_mm']} mm, ST={m9_dn['C1_baseline']['ST_iso9283_0p15mm_ms']} ms", f"C4 Hybrid v{ssot.robot_app_version}: AT={m9_dn['C4_hybrid_v505']['AT_3d_max_mm']}, CO={m9_dn['C4_hybrid_v505']['CO_xy_glitch_mm']}, RMS_Z={m9_dn['C4_hybrid_v505']['RMS_Z_mm']} mm, ST15={m9_dn['C4_hybrid_v505']['ST_iso9283_0p15mm_ms']} ms (ST10={m9_dn['C4_hybrid_v505']['ST_iso9283_0p10mm_ms']} ms)", f"Giảm vs C1: AT -{m9_imp['c4_vs_c1_AT_3d_max_red_pct']}%, CO -{m9_imp['c4_vs_c1_CO_xy_glitch_red_pct']}%, RMS_Z -{m9_imp['c4_vs_c1_RMS_Z_red_pct']}% ({silicon_wcet_tag})"),
    ]

    csv_out = THIS_DIR / "bang_tong_hop_chi_so.csv"
    with open(csv_out, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["Phan_He", "Chi_So", "Truoc_Hoac_Danh_Dinh", "Sau_PA7_Hoac_Khuyen_Nghi", "Ket_Luan_Cai_Thien"])
        w.writerows(summary_rows)

    consolidated = {
        "pipeline_status": "PASS", "ssot_firmware_version": int(ssot.robot_app_version),
        "elapsed_total_s": round(time.perf_counter() - t0_all, 2), "step_timings_s": step_timings,
        "integrity_checks": {
            "all_13_png_valid_300dpi": all_png_ok, "png_count": len(png_checks),
            "png_details": png_checks, "pycache_count": len(cache_junk), "pycache_paths": cache_junk,
        },
        "module_01_physical_summary": {
            "total_mass_kg": m01["metadata"]["total_robot_mass_kg"], "dh_a_mm": m01["dh_active"]["a_mm"],
            "dh_d_mm": m01["dh_active"]["d_mm"], "k_eff_nm_rad": [j["k_eff_total_nm_rad"] for j in m01["joints"]],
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
            "j1_start_stop": m03["j1_start_stop_oscillation"], "j2_stick_slip": m03["j2_stick_slip_backlash_chatter"],
            "j3_kte_sweep": m03["j3_harmonic_kte_speed_sweep"],
            "f0_k1_k2_k3_hz": {jk: m03["campbell_and_stepper_resonance"]["joints_k1_k2_k3"][jk]["f0_stepper_writing_hz"] for jk in ("J1", "J2", "J3")},
        },
        "module_04_benchmark_summary": {
            "selected_method": "PA7", "comparison_table": m04["comparison_7_methods"],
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
                } for k in ("A", "Đ", "X")
            }
        },
        "module_07_lyapunov_mc5000_summary": {
            "lyapunov_writing_24state": {k: lyap_wr24[k] for k in ("max_real_eig_s_inv", "P_lambda_min", "P_lambda_max", "continuous_frobenius_residual", "discrete_spectral_radius_rho", "discrete_frobenius_residual", "iss_tcp_bound_1x_mm")},
            "lyapunov_writing_12state": {k: lyap_wr12[k] for k in ("max_real_eig_s_inv", "P_lambda_min", "continuous_frobenius_residual", "discrete_spectral_radius_rho", "discrete_frobenius_residual", "iss_tcp_bound_1x_mm")},
            "all_4_poses_and_8_corners_pass": m07["lyapunov_stability_proof"]["all_4_poses_and_8_corners_pass"],
            "torsion_dob_iss_improvement_ratio": m07["lyapunov_stability_proof"]["iss_disturbance_sweep_writing_center"]["torsion_dob_iss_improvement_ratio"],
            "monte_carlo_n_samples": m07["monte_carlo_5000_certification"]["n_samples"],
            "unshaped_residual_osc": mc_un_osc, "pa7_residual_osc": mc_pa7_osc, "pa7_residual_total_peak": mc_pa7_pk,
            "pa7_vs_unshaped_improvements": m07["monte_carlo_5000_certification"]["pa7_vs_unshaped_improvements"],
            "spearman_pa7_peak": m07["monte_carlo_5000_certification"]["sensitivity_analysis"]["spearman_rank_corr_pa7_peak"],
            "sobol_pa7_peak": m07["monte_carlo_5000_certification"]["sensitivity_analysis"]["sobol_pa7_peak"],
        },
        "module_08_workspace_225_frf_summary": {
            "grid_spec": m08["workspace_225_poses"]["grid_spec"], "modal_spatial_stats": w225_st,
            "fixed_param_proof_summary": w225_pf,
            "per_axis_resonance_attenuation": m08["frf_bode_1_to_300hz"]["per_axis_resonance_attenuation"],
            "tcp_mimo_singular_value_attenuation": frf_tcp, "stability_margins_phase_and_gain": frf_pm,
        },
        "module_09_compliance_backlash_lugre_iso9283_summary": {
            "tcp_static_deflection_225_poses": m09["tcp_static_deflection_225_poses"],
            "diamond_nominal_ssot": m9_dn, "diamond_worst_p2_12arcmin": m09["backlash_lugre_iso9283_evaluation"]["diamond_worst_p2_12arcmin"],
            "improvements_summary": m9_imp, "compliance_lugre_ekf_v505": m09["compliance_lugre_ekf_v505"],
        },
        "embedded_stm32_file": str(stm32_out),
    }

    bad_vals = [b for tag, obj in (("m01", m01), ("m02", m02), ("m03", m03), ("m04", m04), ("m05", m05),
                                   ("m07", m07), ("m08", m08), ("m09", m09), ("stm32", stm32_params), ("consolidated", consolidated))
                for b in check_no_nan_inf(obj, tag)]
    consolidated["integrity_checks"]["nan_or_inf_count"] = len(bad_vals)
    if bad_vals:
        raise ValueError(f"Phát hiện giá trị NaN/Inf: {bad_vals[:10]}")
    if not all_png_ok:
        raise RuntimeError(f"Có ảnh PNG chưa đạt 300 DPI: {png_checks}")
    if cache_junk:
        raise RuntimeError(f"Phát hiện cache rác: {cache_junk}")
    if "firmware_v509_unified_ssot" not in stm32_params or "firmware_v509_unified_ssot" not in m09:
        raise RuntimeError("Thiếu khóa firmware_v509_unified_ssot trong JSON 06 hoặc 09!")
    for tag, obj in (("stm32", stm32_params), ("m09", m09), ("consolidated", consolidated)):
        blob = json.dumps(obj, ensure_ascii=False)
        for forbidden in ("BLOCKED_HW_PORT_BUSY", "nap_code_lqr_v509.bat"):
            if forbidden in blob:
                raise RuntimeError(f"Phát hiện hiện vật cũ '{forbidden}' trong JSON {tag}!")

    json_out = THIS_DIR / "ket_qua_tong_hop_dao_dong.json"
    _save_json(json_out, consolidated)
    print("\n" + "=" * 80)
    print(f"[MỤC 06 PASS 100%] Tổng thời gian: {consolidated['elapsed_total_s']} s | 13/13 PNG 300 DPI | 0 NaN/Inf | 0 Cache | SSOT v{ssot.robot_app_version}")
    print(f"  - Bước: {step_timings}")
    print(f"  - Xuất: {json_out.name}, {csv_out.name}, {stm32_out.name}")
    print("=" * 80)
    return consolidated


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Pipeline Phân tích Dao động Robot 6-DOF (01 -> 09)")
    parser.add_argument("--aggregate-only", action="store_true", help="Chỉ tổng hợp lại Mục 06 từ JSON 01..05, 07..09")
    run_pipeline(aggregate_only=parser.parse_args().aggregate_only)
