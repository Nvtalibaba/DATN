# -*- coding: utf-8 -*-
r"""
MỤC 05: MÔ PHỎNG ĐỘNG LỰC HỌC 6-DOF TRÊN QUỸ ĐẠO CHỮ THƯ PHÁP THỰC TẾ (A, Đ, X)
Dự án: Robot 6-DOF STM32H723ZGT6 (E:\DATN)

Nạp trực tiếp 3 file quỹ đạo thật `A.xlsx`, `Đ.xlsx`, `X.xlsx` từ
`E:\DATN\code\tool_ghep_ki_tu\new\`, giải IK liên tục 6-DOF bằng `dh_nghich.py`,
và mô phỏng động lực học khớp đàn hồi 6-DOF ghép kênh (M(q) CAD 17.9933 kg +
K_eff + Stribeck + Backlash + KTE 2x/4x + gợn bước) so sánh:
  1. Trước chống rung (Baseline: nội suy tuyến tính, 400 PPR, vòng hở)
  2. Chống rung vòng hở (S-Curve + EI 5% + Biquad Notch, 4000 PPR)
  3. PA7 Tối ưu (S-Curve + EI 5% + Biquad Notch + LQR Encoder 4000 CPR)

Xuất:
  - ket_qua_thu_phap_dao_dong.json
  - fig08_dap_ung_tcp_chu_thu_phap_truoc_va_sau.png (300 DPI)
  - fig09_pho_fft_dao_dong_6_khop.png (300 DPI)
"""

from __future__ import annotations

import sys
sys.dont_write_bytecode = True

import json
import math
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
from scipy.spatial import cKDTree

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.axes_grid1.inset_locator import inset_axes

THIS_DIR = Path(__file__).resolve().parent
ROOT_SIM_DIR = THIS_DIR.parent
if str(ROOT_SIM_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_SIM_DIR))

from _vib_core import (  # noqa: E402
    CHAR_DIR,
    MOD_DIRS,
    PALETTE,
    configure_matplotlib_style,
    load_and_solve_ik_letter,
    load_firmware_ssot,
    load_robot_physical_params,
    localize_figure_vn,
    precompute_trajectory_dynamics,
    simulate_6dof_2mass_collocated,
    style_axis,
    write_json_atomic,
)
MOD02_DIR = MOD_DIRS["02"]


def compute_contour_and_fft_metrics(
    sim_res: Dict,
    P_ref_dense_mm: np.ndarray,
    dt: float,
    t_write_s: float,
    t_grid: np.ndarray,
) -> Dict:
    """Tính sai số hình học đường nét (Contour Error), rung TCP và phổ FFT 6 khớp."""
    P_act = sim_res["P_act_mm"]
    vib_mm = sim_res["vib_norm_mm"]
    dq_mrad = sim_res["dq_elast_mrad"]

    # Lọc các điểm chạm giấy viết (z <= 5.0 mm) trong thời gian viết
    pen_down_ref = P_ref_dense_mm[P_ref_dense_mm[:, 2] <= 5.0]
    pen_down_act = P_act[P_act[:, 2] <= 5.0]
    tree = cKDTree(pen_down_ref[:, :2])
    dists_xy, _ = tree.query(pen_down_act[:, :2])

    # Rung dư sau khi hoàn tất nét chữ (đoạn t >= t_write_s + 0.08 s)
    mask_post = t_grid >= (t_write_s + 0.08)
    post_vib_peak = float(np.max(vib_mm[mask_post])) if np.any(mask_post) else 0.0

    # Tính phổ FFT 6 khớp (cửa sổ Hann, chuẩn hóa biên độ mrad)
    N = len(t_grid)
    win = np.hanning(N)
    win_corr = 2.0 / np.sum(win)
    freqs = np.fft.rfftfreq(N, d=dt)
    mask_band = (freqs >= 3.0) & (freqs <= 80.0)
    fft_mags_mrad = np.zeros((6, len(freqs)), dtype=np.float64)
    fft_peaks = {}
    for j in range(6):
        sig = dq_mrad[:, j] - np.mean(dq_mrad[:, j])
        mag = np.abs(np.fft.rfft(sig * win)) * win_corr
        fft_mags_mrad[j] = mag
        band_mag = mag[mask_band]
        band_f = freqs[mask_band]
        idx_pk = int(np.argmax(band_mag))
        pk_val = float(band_mag[idx_pk])
        fft_peaks[f"J{j+1}"] = {
            "peak_freq_hz": round(float(band_f[idx_pk]), 2),
            "peak_amp_mrad": round(pk_val, 5),
            "peak_db_ref_1mrad": round(20.0 * math.log10(max(pk_val, 1e-7)), 2),
        }

    return {
        "tcp_vib_rms_mm": round(float(np.sqrt(np.mean(vib_mm ** 2))), 4),
        "tcp_vib_peak_mm": round(float(np.max(vib_mm)), 4),
        "tcp_post_stop_vib_peak_mm": round(post_vib_peak, 4),
        "contour_xy_rms_mm": round(float(np.sqrt(np.mean(dists_xy ** 2))), 4),
        "contour_xy_max_mm": round(float(np.max(dists_xy)), 4),
        "contour_xy_p95_mm": round(float(np.percentile(dists_xy, 95)), 4),
        "fft_peaks_6joints": fft_peaks,
        "freqs_hz": freqs,
        "fft_mags_mrad": fft_mags_mrad,
    }


def main(params: Dict | None = None, modal: Dict | None = None, do_plot: bool = True) -> Dict:
    ssot = load_firmware_ssot(verify_c_python_parity=True)
    if params is None:
        params = load_robot_physical_params()
    if modal is None:
        with open(MOD02_DIR / "ket_qua_modal_6dof.json", "r", encoding="utf-8") as f:
            modal = json.load(f)

    fn1 = float(modal["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"][0])
    fn2 = float(modal["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"][1])
    fn3 = float(modal["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"][2])
    stm_modal = {"modal_params": {"fn1_hz": fn1, "fn2_hz": fn2, "fn3_hz": fn3}}

    dt = 0.002
    speed_scale = 1.0  # Giữ nguyên 100% dấu thời gian gốc trong A.xlsx, Đ.xlsx, X.xlsx (v_TCP tới 87–96 mm/s)
    letters = [("A", "A.xlsx"), ("Đ", "Đ.xlsx"), ("X", "X.xlsx")]

    all_json = {
        "simulation_setup": {
            "source_dir": str(CHAR_DIR),
            "letters": ["A.xlsx", "Đ.xlsx", "X.xlsx"],
            "dt_s": dt,
            "speed_scale_factor": speed_scale,
            "plant_model": "6dof_2mass_spong_collocated_newton3_v509 (0 skyhook, -1.0*tau_el, G(q) synced Q_shaped, dt-scaled filters, K3 3-stage Notch)",
            "shaper_fn1_hz": fn1,
            "notch_fn2_hz": fn2,
            "notch_j3_local_hz": ssot.j3_local_hz,
            "notch_fn3_hz": fn3,
            "modes_compared": ["baseline (400 PPR, không lọc)", "open_shaped (4000 PPR, S-Curve+EI+Notch K3 3 tầng)", "pa7_full (4000 PPR, Full Hybrid v509 Collocated)"],
        },
        "letters_results": {},
    }

    def _run_letter(item: Tuple[str, str]) -> Tuple[str, Dict, Dict]:
        key, fname = item
        ld = load_and_solve_ik_letter(fname, speed_scale=speed_scale, dt=dt, use_cache=True)
        t_grid = ld["t_grid"]
        dc_lin = precompute_trajectory_dynamics(t_grid, ld["Q_lin"], params, sample_dt=0.100, cache_key=f"{fname}_lin")

        # S06: Các chế độ có EI+Notch để dyn_cache=None để _vib_core tự tính/cache TG_ref khớp đúng Q_shaped (0 trễ pha EI!)
        sim_base = simulate_6dof_2mass_collocated(t_grid, ld["Q_lin"], params, stm_modal, ssot, "baseline", dyn_cache=dc_lin)
        sim_open = simulate_6dof_2mass_collocated(t_grid, ld["Q_smooth"], params, stm_modal, ssot, "open_shaped", dyn_cache=None)
        sim_pa7 = simulate_6dof_2mass_collocated(t_grid, ld["Q_smooth"], params, stm_modal, ssot, "pa7_full", dyn_cache=None)

        m_base = compute_contour_and_fft_metrics(sim_base, ld["P_ref_dense_mm"], dt, ld["t_write_s"], t_grid)
        m_open = compute_contour_and_fft_metrics(sim_open, ld["P_ref_dense_mm"], dt, ld["t_write_s"], t_grid)
        m_pa7 = compute_contour_and_fft_metrics(sim_pa7, ld["P_ref_dense_mm"], dt, ld["t_write_s"], t_grid)

        red_rms_pa7 = (1.0 - m_pa7["tcp_vib_rms_mm"] / max(m_base["tcp_vib_rms_mm"], 1e-9)) * 100.0
        red_pk_pa7 = (1.0 - m_pa7["tcp_vib_peak_mm"] / max(m_base["tcp_vib_peak_mm"], 1e-9)) * 100.0
        red_cnt_pa7 = (1.0 - m_pa7["contour_xy_rms_mm"] / max(m_base["contour_xy_rms_mm"], 1e-9)) * 100.0

        fft_att_db = {}
        for j in range(1, 7):
            jk = f"J{j}"
            db_b = m_base["fft_peaks_6joints"][jk]["peak_db_ref_1mrad"]
            db_p = m_pa7["fft_peaks_6joints"][jk]["peak_db_ref_1mrad"]
            fft_att_db[jk] = round(db_b - db_p, 2)

        def strip_arrays(d: Dict) -> Dict:
            return {k: v for k, v in d.items() if k not in ("freqs_hz", "fft_mags_mrad")}

        letter_res = {
            "filename": fname,
            "waypoints_count": ld["waypoints_count"],
            "t_raw_excel_s": ld["t_raw_s"],
            "t_write_sim_s": ld["t_write_s"],
            "v_tcp_peak_mm_s": ld["v_tcp_peak_mm_s"],
            "ik_fk_max_err_mm": ld["ik_fk_max_err_mm"],
            "baseline": strip_arrays(m_base),
            "open_shaped": strip_arrays(m_open),
            "pa7_full": strip_arrays(m_pa7),
            "improvement_pa7_vs_baseline": {
                "tcp_vib_rms_reduction_pct": round(red_rms_pa7, 2),
                "tcp_vib_peak_reduction_pct": round(red_pk_pa7, 2),
                "contour_xy_rms_reduction_pct": round(red_cnt_pa7, 2),
                "fft_peak_attenuation_db": fft_att_db,
            },
        }
        bundle_item = {
            "ld": ld,
            "sim_base": sim_base,
            "sim_open": sim_open,
            "sim_pa7": sim_pa7,
            "m_base": m_base,
            "m_open": m_open,
            "m_pa7": m_pa7,
        }
        return key, letter_res, bundle_item

    plot_bundle = {}
    # Song song 3 chữ bằng ThreadPoolExecutor(3) (Numba nogil=True, 0 process phụ, giữ nguyên thứ tự A, Đ, X)
    with ThreadPoolExecutor(max_workers=3) as pool:
        for key, letter_res, bundle_item in pool.map(_run_letter, letters):
            all_json["letters_results"][key] = letter_res
            plot_bundle[key] = bundle_item

    # Tính trung bình trên cả 3 chữ
    rms_reds = [all_json["letters_results"][k]["improvement_pa7_vs_baseline"]["tcp_vib_rms_reduction_pct"] for k in ("A", "Đ", "X")]
    pk_reds = [all_json["letters_results"][k]["improvement_pa7_vs_baseline"]["tcp_vib_peak_reduction_pct"] for k in ("A", "Đ", "X")]
    all_json["summary_across_3_letters"] = {
        "mean_tcp_vib_rms_reduction_pct": round(float(np.mean(rms_reds)), 2),
        "mean_tcp_vib_peak_reduction_pct": round(float(np.mean(pk_reds)), 2),
        "max_pa7_tcp_vib_rms_mm": round(max(all_json["letters_results"][k]["pa7_full"]["tcp_vib_rms_mm"] for k in ("A", "Đ", "X")), 4),
        "max_pa7_tcp_vib_peak_mm": round(max(all_json["letters_results"][k]["pa7_full"]["tcp_vib_peak_mm"] for k in ("A", "Đ", "X")), 4),
    }

    json_out = THIS_DIR / "ket_qua_thu_phap_dao_dong.json"
    write_json_atomic(json_out, all_json)

    if do_plot:
        plot_fig08(plot_bundle, all_json, THIS_DIR / "fig08_dap_ung_tcp_chu_thu_phap_truoc_va_sau.png")
        plot_fig09(plot_bundle["X"], fn1, fn2, fn3, THIS_DIR / "fig09_pho_fft_dao_dong_6_khop.png")
    else:
        all_json["_plot_args"] = (plot_bundle, fn1, fn2, fn3)

    print("[MỤC 05 OK] Đã xuất:")
    print(f"  - {json_out}")
    for key in ("A", "Đ", "X"):
        r = all_json["letters_results"][key]
        print(
            f"  - Chữ {key} ({r['waypoints_count']} điểm, IK err={r['ik_fk_max_err_mm']:.2e} mm): "
            f"TCP Vib RMS {r['baseline']['tcp_vib_rms_mm']:.4f} -> {r['pa7_full']['tcp_vib_rms_mm']:.4f} mm "
            f"(-{r['improvement_pa7_vs_baseline']['tcp_vib_rms_reduction_pct']:.1f}%), "
            f"Peak {r['baseline']['tcp_vib_peak_mm']:.3f} -> {r['pa7_full']['tcp_vib_peak_mm']:.3f} mm "
            f"(-{r['improvement_pa7_vs_baseline']['tcp_vib_peak_reduction_pct']:.1f}%)"
        )
    return all_json


def plot_fig08(bundle: Dict, summary: Dict, save_path: Path) -> None:
    configure_matplotlib_style()
    fig, axes = plt.subplots(2, 3, figsize=(15.5, 9.2), dpi=300)

    for col_idx, key in enumerate(["A", "Đ", "X"]):
        b = bundle[key]
        r = summary["letters_results"][key]
        P_ref = b["ld"]["P_ref_dense_mm"]
        P_base = b["sim_base"]["P_act_mm"]
        P_pa7 = b["sim_pa7"]["P_act_mm"]
        t_grid = b["ld"]["t_grid"]

        # ---- Hàng trên: Nét chữ 2D XY (chỉ vẽ phần hạ bút chạm giấy z <= 5 mm) ----
        ax_top = axes[0, col_idx]
        style_axis(ax_top)
        m_ref = P_ref[:, 2] <= 5.0
        m_b = P_base[:, 2] <= 5.0
        m_p = P_pa7[:, 2] <= 5.0

        # Chú ý trục nét chữ: xoay nhẹ Y vs X hoặc vẽ đúng tọa độ bàn viết (Y ngang, X dọc cho dễ nhìn chữ đứng!)
        ax_top.plot(P_ref[m_ref, 1], P_ref[m_ref, 0], color="#94A3B8", lw=2.2, linestyle=":", label="Quỹ đạo mẫu Excel")
        ax_top.plot(P_base[m_b, 1], P_base[m_b, 0], color=PALETTE["crimson"], lw=1.05, alpha=0.82, label="Trước chống rung (Baseline)")
        ax_top.plot(P_pa7[m_p, 1], P_pa7[m_p, 0], color=PALETTE["emerald"], lw=1.35, alpha=0.95, label="Sau PA7 (S-Curve+EI+Notch+LQR)")
        ax_top.set_aspect("equal", adjustable="box")
        # BC21-15: Mở rộng biên có chủ đích & chọn góc đặt hộp Zoom không che nét chữ A, Đ, X
        y_vals_ref = P_ref[m_ref, 1]
        x_vals_ref = P_ref[m_ref, 0]
        if key == "A":
            ax_top.set_xlim(float(np.min(y_vals_ref)) - 14.0, float(np.max(y_vals_ref)) + 10.0)
            ax_top.set_ylim(float(np.min(x_vals_ref)) - 18.0, float(np.max(x_vals_ref)) + 16.0)
            ins_loc = "upper left"
            ax_top.legend(loc="lower center", fontsize=7.2, frameon=True, framealpha=0.94, ncol=1)
        elif key == "Đ":
            ax_top.set_xlim(float(np.min(y_vals_ref)) - 12.0, float(np.max(y_vals_ref)) + 22.0)
            ax_top.set_ylim(float(np.min(x_vals_ref)) - 8.0, float(np.max(x_vals_ref)) + 18.0)
            ins_loc = "upper right"
        else:
            ax_top.set_xlim(float(np.min(y_vals_ref)) - 10.0, float(np.max(y_vals_ref)) + 24.0)
            ax_top.set_ylim(float(np.min(x_vals_ref)) - 8.0, float(np.max(x_vals_ref)) + 20.0)
            ins_loc = "upper right"
        ax_top.set_xlabel("Tọa độ Y bàn viết (mm)")
        ax_top.set_ylabel("Tọa độ X bàn viết (mm)")
        ax_top.set_title(
            f"Chữ '{key}' ({r['waypoints_count']} điểm) — Sai số nét RMS: {r['baseline']['contour_xy_rms_mm']:.3f} → {r['pa7_full']['contour_xy_rms_mm']:.3f} mm",
            loc="left", fontsize=9.2, color=PALETTE["navy"], pad=8
        )

        # Phóng đại cục bộ tại vùng có độ rung lớn nhất của Baseline (trên nét chạm giấy)
        idx_candidates = np.where(m_b)[0]
        idx_pk = int(idx_candidates[int(np.argmax(b["sim_base"]["vib_norm_mm"][idx_candidates]))])
        cx, cy = float(P_ref[idx_pk, 1]), float(P_ref[idx_pk, 0])
        ax_ins = inset_axes(ax_top, width="30%", height="28%", loc=ins_loc, borderpad=0.95)
        ax_ins.plot(P_ref[m_ref, 1], P_ref[m_ref, 0], color="#64748B", lw=1.8, linestyle=":")
        ax_ins.plot(P_base[m_b, 1], P_base[m_b, 0], color=PALETTE["crimson"], lw=1.05, alpha=0.85)
        ax_ins.plot(P_pa7[m_p, 1], P_pa7[m_p, 0], color=PALETTE["emerald"], lw=1.5)
        ax_ins.set_xlim(cx - 6.0, cx + 6.0)
        ax_ins.set_ylim(cy - 6.0, cy + 6.0)
        ax_ins.set_xticks([])
        ax_ins.set_yticks([])
        ax_ins.set_title("Zoom vùng rung (±6 mm)", fontsize=7.2, color=PALETTE["crimson"], pad=2)
        for sp in ax_ins.spines.values():
            sp.set_edgecolor(PALETTE["crimson"])
            sp.set_linewidth(0.9)

        # ---- Hàng dưới: Biên độ rung đàn hồi đầu bút TCP (mm) theo thời gian ----
        ax_bot = axes[1, col_idx]
        style_axis(ax_bot)
        ds = 1
        ax_bot.plot(t_grid[::ds], b["sim_base"]["vib_norm_mm"][::ds], color=PALETTE["crimson"], lw=0.85, alpha=0.82,
                    label=f"Trước: RMS={r['baseline']['tcp_vib_rms_mm']:.3f}, Peak={r['baseline']['tcp_vib_peak_mm']:.3f} mm")
        ax_bot.plot(t_grid[::ds], b["sim_open"]["vib_norm_mm"][::ds], color=PALETTE["amber"], lw=0.95, alpha=0.88,
                    label=f"Vòng hở EI+Notch: RMS={r['open_shaped']['tcp_vib_rms_mm']:.3f} mm")
        ax_bot.plot(t_grid[::ds], b["sim_pa7"]["vib_norm_mm"][::ds], color=PALETTE["emerald"], lw=1.25,
                    label=f"PA7 + LQR Enc: RMS={r['pa7_full']['tcp_vib_rms_mm']:.3f} (-{r['improvement_pa7_vs_baseline']['tcp_vib_rms_reduction_pct']:.1f}%)")
        ax_bot.set_xlabel("Thời gian viết thực tế (s)")
        ax_bot.set_ylabel("Biên độ rung đàn hồi TCP (mm)")
        ax_bot.set_ylim(0.0, float(np.max(b["sim_base"]["vib_norm_mm"])) * 1.32)
        ax_bot.set_title(
            f"Rung đàn hồi TCP chữ '{key}' (giảm Peak -{r['improvement_pa7_vs_baseline']['tcp_vib_peak_reduction_pct']:.1f}%)",
            loc="left", fontsize=9.2, color=PALETTE["navy"]
        )
        ax_bot.legend(loc="upper right", fontsize=7.2, frameon=True, framealpha=0.93)

    fig.suptitle(
        "MỤC 05: ĐÁP ỨNG ĐẦU BÚT TCP TRÊN 3 CHỮ THƯ PHÁP THỰC TẾ (A.xlsx, Đ.xlsx, X.xlsx) — TRƯỚC & SAU PA7",
        fontsize=12.0, fontweight="bold", color=PALETTE["navy"], y=0.985
    )
    fig.subplots_adjust(left=0.055, right=0.985, top=0.925, bottom=0.065, hspace=0.28, wspace=0.24)
    localize_figure_vn(fig)
    fig.savefig(save_path, dpi=300, bbox_inches="tight")
    plt.close(fig)


def plot_fig09(letter_x_bundle: Dict, fn1: float, fn2: float, fn3: float, save_path: Path) -> None:
    configure_matplotlib_style()
    fig, axes = plt.subplots(2, 3, figsize=(15.2, 8.6), dpi=300)

    mb = letter_x_bundle["m_base"]
    mo = letter_x_bundle["m_open"]
    mp = letter_x_bundle["m_pa7"]
    freqs = mb["freqs_hz"]
    mask = (freqs >= 1.0) & (freqs <= 65.0)
    f_plot = freqs[mask]

    joint_titles = [
        ("J1 (Đế quay - GT85C 1:18)", fn1, "Mode 1"),
        ("J2 (Vai - SD64 1:70)", fn2, "Mode 2"),
        ("J3 (Khuỷu - CSF-17-100 1:100)", fn3, "Mode 3"),
        ("J4 (Xoay cẳng tay - HPG-14A-33)", fn2, "Ghép M2"),
        ("J5 (Gập cổ tay - HPG-14A-21)", fn3, "Ghép M3"),
        ("J6 (Xoay bút - Direct 1:1)", fn1, "Ghép M1"),
    ]

    for j in range(6):
        ax = axes[j // 3, j % 3]
        style_axis(ax)

        db_b = 20.0 * np.log10(np.maximum(mb["fft_mags_mrad"][j, mask], 1e-6))
        db_o = 20.0 * np.log10(np.maximum(mo["fft_mags_mrad"][j, mask], 1e-6))
        db_p = 20.0 * np.log10(np.maximum(mp["fft_mags_mrad"][j, mask], 1e-6))

        pk_b = mb["fft_peaks_6joints"][f"J{j+1}"]["peak_db_ref_1mrad"]
        pk_p = mp["fft_peaks_6joints"][f"J{j+1}"]["peak_db_ref_1mrad"]
        att = pk_b - pk_p

        ax.plot(f_plot, db_b, color=PALETTE["crimson"], lw=1.1, alpha=0.85, label=f"Trước chống rung (Đỉnh {pk_b:.1f} dB)")
        ax.plot(f_plot, db_o, color=PALETTE["amber"], lw=1.0, alpha=0.80, linestyle="--", label="Vòng hở (S-Curve + EI + Notch)")
        ax.plot(f_plot, db_p, color=PALETTE["emerald"], lw=1.3, label=f"PA7 + LQR Enc (giảm -{att:.1f} dB)")

        y_hi_j = max(float(np.max(db_b)) + 16.0, -3.0)
        ax.set_xlim(1.0, 65.0)
        ax.set_ylim(-115.0, y_hi_j)

        # Đánh dấu tần số riêng modal liên quan (BC21-15: tách hẳn f1 trái / f2 phải trên J1 không chồng dính!)
        halo_f = dict(boxstyle="round,pad=0.14", fc="white", ec="none", alpha=0.86)
        for fm, ml, mc, dx_f, ha_f in [
            (fn1, "f1", PALETTE["navy"], -0.9, "right"),
            (fn2, "f2", PALETTE["blue"], 0.9, "left"),
            (fn3, "f3", PALETTE["purple"], 0.9, "left"),
        ]:
            ax.axvline(fm, color=mc, linestyle=":", lw=1.0, alpha=0.7)
            if j == 0:
                ax.text(fm + dx_f, y_hi_j - 4.2, ml, ha=ha_f, va="top", fontsize=7.5, fontweight="bold", color=mc, bbox=halo_f)

        ax.set_xlabel("Tần số (Hz)")
        ax.set_ylabel("Biên độ dao động xoắn (dB re 1 mrad)")
        ax.set_title(f"{joint_titles[j][0]}", loc="left", fontsize=9.4, color=PALETTE["navy"])
        ax.legend(loc="upper right", fontsize=7.2, frameon=True, framealpha=0.92)

    fig.suptitle(
        "MỤC 05: PHỔ FFT DAO ĐỘNG XOẮN ĐÀN HỒI CỦA 6 KHỚP (J1..J6) TRÊN CHỮ THƯ PHÁP THẬT 'X.xlsx'",
        fontsize=12.0, fontweight="bold", color=PALETTE["navy"], y=0.995
    )
    fig.tight_layout()
    localize_figure_vn(fig)
    fig.savefig(save_path, dpi=300, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    main()
