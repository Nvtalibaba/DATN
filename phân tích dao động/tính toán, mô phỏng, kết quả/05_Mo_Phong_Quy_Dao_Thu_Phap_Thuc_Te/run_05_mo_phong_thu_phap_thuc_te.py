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
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
import openpyxl
from scipy.interpolate import PchipInterpolator
from scipy.spatial import cKDTree

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.axes_grid1.inset_locator import inset_axes

THIS_DIR = Path(__file__).resolve().parent
ROOT_SIM_DIR = THIS_DIR.parent
MOD01_DIR = ROOT_SIM_DIR / "01_Thong_So_Vat_Ly_Va_Mo_Hinh_Dong_Luc_Hoc"
MOD02_DIR = ROOT_SIM_DIR / "02_Phan_Tich_Modal_Va_Ban_Do_Tan_So_Rieng"
MOD04_DIR = ROOT_SIM_DIR / "04_So_Sanh_Lua_Chon_Giai_Phap_Chong_Rung"
PY_MODULES_DIR = Path(r"E:\DATN\code\STM32\ko_encoder\python")
CHAR_DIR = Path(r"E:\DATN\code\tool_ghep_ki_tu\new")

for p in (str(MOD01_DIR), str(MOD04_DIR), str(PY_MODULES_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from run_01_thong_so_va_mo_hinh import (  # noqa: E402
    PALETTE,
    compute_dynamics_6dof,
    configure_matplotlib_style,
    load_robot_physical_params,
    style_axis,
)
from run_04_so_sanh_phuong_an_chong_rung import (  # noqa: E402
    apply_biquad_df2t,
    apply_shaper_discrete,
    design_biquad_notch,
    design_ei_shaper,
)
from modules import dh_nghich, dh_thuan, thong_so_robot as tsr  # noqa: E402


def load_and_solve_ik_letter(filename: str, speed_scale: float = 3.5, dt: float = 0.001) -> Dict:
    """Nạp file Excel chữ thư pháp thật và giải IK liên tục bằng dh_nghich.py."""
    wb = openpyxl.load_workbook(CHAR_DIR / filename, data_only=True)
    ws = wb.active
    rows = [r for r in ws.iter_rows(min_row=2, values_only=True) if r[0] is not None]
    arr = np.asarray(rows, dtype=np.float64)

    Ps_mm = arr[:, :3]
    rpys_rad = np.radians(arr[:, 3:6])
    t_raw = arr[:, 6] - arr[0, 6]

    # Loại bỏ trùng lặp thời gian (nếu có bước dt <= 1e-6) để nội suy chuẩn
    keep = [0]
    for i in range(1, len(t_raw)):
        if t_raw[i] > t_raw[keep[-1]] + 1e-5:
            keep.append(i)
    Ps_mm = Ps_mm[keep]
    rpys_rad = rpys_rad[keep]
    t_scaled = t_raw[keep] / speed_scale

    Rs = dh_nghich.rpy_sang_R_nhieu(rpys_rad)
    q0 = np.radians(np.asarray(tsr.Q_HOME_DO, dtype=np.float64))
    res = dh_nghich.ik_lien_tuc(Rs, Ps_mm, q0)
    Q_wp = res[0] if isinstance(res, tuple) else res
    assert Q_wp is not None and len(Q_wp) == len(Ps_mm), f"Giải IK thất bại cho {filename}"

    # Xác minh độ chính xác FK ngược lại
    P_fk_chk = dh_thuan.fk_tcp_batch(Q_wp)
    ik_max_err_mm = float(np.max(np.linalg.norm(P_fk_chk - Ps_mm, axis=1)))

    # Thêm đoạn giữ yên 0.35 s cuối chữ để đo rõ rung dư sau khi nhấc bút
    t_end = float(t_scaled[-1]) + 0.35
    t_grid = np.arange(0.0, t_end + 0.5 * dt, dt)
    t_clip = np.minimum(t_grid, float(t_scaled[-1]))

    # 1. Quỹ đạo thô tuyến tính điểm-nối-điểm (Baseline không S-Curve)
    Q_lin = np.zeros((len(t_grid), 6), dtype=np.float64)
    # 2. Quỹ đạo làm mượt C1/C2 S-Curve bảo toàn đơn điệu (PCHIP + lọc thông thấp độ giật)
    Q_smooth = np.zeros((len(t_grid), 6), dtype=np.float64)
    win_j = max(3, int(round(0.028 / dt)))
    kern = np.ones(win_j, dtype=np.float64) / float(win_j)
    for j in range(6):
        Q_lin[:, j] = np.interp(t_clip, t_scaled, Q_wp[:, j])
        pchip = PchipInterpolator(t_scaled, Q_wp[:, j])
        q_p = pchip(t_clip)
        for _ in range(2):
            qp_pad = np.concatenate([np.full(win_j - 1, q_p[0]), q_p])
            q_p = np.convolve(qp_pad, kern, mode="valid")
        Q_smooth[:, j] = q_p

    # Đích đường nét chuẩn 3D dày (từ nội suy tuyến tính hình học waypoints) để tính Contour Error chuẩn xác
    P_ref_dense = dh_thuan.fk_tcp_batch(Q_lin)
    v_tcp_peak_mm_s = float(np.max(np.linalg.norm(np.gradient(P_ref_dense, dt, axis=0), axis=1)))

    return {
        "filename": filename,
        "waypoints_count": int(len(Ps_mm)),
        "t_raw_s": round(float(t_raw[-1]), 3),
        "speed_scale": speed_scale,
        "t_write_s": round(float(t_scaled[-1]), 3),
        "t_total_sim_s": round(t_end, 3),
        "ik_fk_max_err_mm": float(f"{ik_max_err_mm:.3e}"),
        "v_tcp_peak_mm_s": round(v_tcp_peak_mm_s, 1),
        "t_grid": t_grid,
        "Q_lin": Q_lin,
        "Q_smooth": Q_smooth,
        "P_ref_dense_mm": P_ref_dense,
        "Ps_wp_mm": Ps_mm,
    }


def simulate_6dof_flexible_calligraphy(
    t_grid: np.ndarray,
    Q_cmd: np.ndarray,
    params: Dict,
    fn1: float,
    fn2: float,
    mode: str,
) -> Dict:
    """
    Mô phỏng động lực học 6-DOF khớp đàn hồi ghép kênh phi tuyến:
      M(q) q_ddot + D_j (q_dot - th_dot) + tau_Stribeck(q_dot) = K_eff (th_eff - q) + tau_LQR
    với:
      - mode == "baseline": 400 PPR, không lọc, vòng hở
      - mode == "open_shaped": 4000 PPR, S-Curve + EI 5% + Biquad Notch, vòng hở
      - mode == "pa7_full": 4000 PPR, S-Curve + EI 5% + Biquad Notch + LQR Encoder hồi tiếp
    """
    dt = float(t_grid[1] - t_grid[0])
    N_pts = len(t_grid)
    joints = params["joints"]

    K_eff = np.array([j["k_eff_total_nm_rad"] for j in joints], dtype=np.float64)
    gears = np.array([j["gear_ratio"] for j in joints], dtype=np.float64)
    bl_half = 0.5 * np.array([j["backlash_rad"] for j in joints], dtype=np.float64)
    kte2 = np.array([j["kte_2x_arcsec"] for j in joints], dtype=np.float64) * math.pi / (180.0 * 3600.0)
    kte4 = np.array([j["kte_4x_arcsec"] for j in joints], dtype=np.float64) * math.pi / (180.0 * 3600.0)
    fc_vec = 0.35 * np.array([j["friction_coulomb_nm"] for j in joints], dtype=np.float64)
    fs_vec = 1.55 * fc_vec
    vs_vec = np.array([j["v_stribeck_rad_s"] for j in joints], dtype=np.float64)
    zeta = float(joints[0]["zeta_structural_nominal"])

    # Áp dụng định hình xung & Biquad Notch cho các chế độ có lọc
    Q_ref_in = Q_cmd.copy()
    group_delay_s = 0.0
    if mode in ("open_shaped", "pa7_full"):
        A_ei, t_ei = design_ei_shaper(fn1, zeta, v_tol=0.05)
        notch2 = design_biquad_notch(fn2, Q=4.5, fs_hz=1.0 / dt)
        notch3 = design_biquad_notch(25.79, Q=5.0, fs_hz=1.0 / dt)
        for j in range(6):
            s1 = apply_shaper_discrete(Q_cmd[:, j], dt, A_ei, t_ei)
            s2 = apply_biquad_df2t(s1, notch2)
            if j in (1, 2):
                s2 = apply_biquad_df2t(s2, notch3)
            Q_ref_in[:, j] = s2
        group_delay_s = float(np.sum(A_ei * t_ei))

    # Lượng tử hóa bước STEP theo PPR (400 cho baseline, 4000 cho shaped/pa7)
    ppr = 400.0 if mode == "baseline" else 4000.0
    step_rad = (2.0 * math.pi) / (gears * ppr)
    Q_step = np.round(Q_ref_in / step_rad[None, :]) * step_rad[None, :]
    Qd_ref = np.gradient(Q_ref_in, dt, axis=0)
    Qdd_ref = np.gradient(Qd_ref, dt, axis=0)

    # Khởi tạo trạng thái thực của 6 khâu
    q = Q_ref_in[0].copy()
    qd = np.zeros(6, dtype=np.float64)
    e_int = np.zeros(6, dtype=np.float64)

    q_hist = np.zeros((N_pts, 6), dtype=np.float64)
    # Ma trận M(q) và M_inv cập nhật mỗi 20 ms (nhanh & chính xác cao vì q thay đổi chậm)
    M_cur, _, _, _ = compute_dynamics_6dof(q, params)
    M_inv = np.linalg.inv(M_cur)
    D_vec = 2.0 * zeta * np.sqrt(K_eff * np.maximum(np.diag(M_cur), 1e-6))

    # Hệ số LQR 6 trục (điều chỉnh đồng bộ theo K_eff & M_diag để nâng zeta_eff ~ 0.55)
    enc_res = (2.0 * math.pi) / (gears * 4000.0)
    use_lqr = (mode == "pa7_full")

    # Tích phân Semi-implicit Euler với bước con dt_sub = 0.25 ms (ổn định tuyệt đối cả Mode 6 = 223 Hz!)
    n_sub = max(4, int(round(dt / 0.00025)))
    dt_sub = dt / float(n_sub)
    # Biên độ gợn mô-men bước 200x (mạnh ở 400 PPR, giảm 10 lần ở 4000 PPR)
    rip_scale = np.array([0.85, 1.50, 1.25, 0.28, 0.20, 0.015], dtype=np.float64) * (400.0 / ppr)

    for i in range(N_pts):
        q_hist[i] = q
        if i == N_pts - 1:
            break

        if i % max(1, int(round(0.025 / dt))) == 0:
            M_cur, _, _, _ = compute_dynamics_6dof(q, params)
            M_inv = np.linalg.inv(M_cur)
            M_diag = np.maximum(np.diag(M_cur), 1e-6)
            D_vec = 2.0 * zeta * np.sqrt(K_eff * M_diag)
            Kp_lqr = 0.70 * K_eff
            Kd_lqr = 1.25 * np.sqrt(K_eff * M_diag)
            Ki_lqr = 10.0 * np.sqrt(K_eff * M_diag)

        th_s = Q_step[i]
        th_r = Q_ref_in[i]
        thd_r = Qd_ref[i]
        thdd_r = Qdd_ref[i]

        # Sai số truyền động KTE 2x & 4x theo góc trục động cơ N*theta
        ang_m = gears * th_s
        d_kte = kte2 * np.sin(2.0 * ang_m) + kte4 * np.sin(4.0 * ang_m)
        # Gợn bước động cơ 200 bước/vòng (khi đang chạy)
        moving_mask = np.tanh(np.abs(thd_r) / 0.01)
        tau_step_rip = rip_scale * moving_mask * np.sin(200.0 * ang_m)

        for _ in range(n_sub):
            delta = (th_s + d_kte) - q
            # Backlash deadzone từng trục
            abs_d = np.abs(delta)
            delta_eff = np.where(abs_d <= bl_half, 0.0, delta - np.sign(delta) * bl_half)

            tau_el = K_eff * delta_eff + D_vec * (thd_r - qd)
            # Ma sát Stribeck phi tuyến
            gv = fc_vec + (fs_vec - fc_vec) * np.exp(-((qd / vs_vec) ** 2))
            tau_f = gv * np.tanh(qd / 0.005)

            tau_lqr = np.zeros(6, dtype=np.float64)
            if use_lqr:
                q_meas = np.round(q / enc_res) * enc_res
                tau_lqr = (
                    Kp_lqr * (th_r - q_meas)
                    + Kd_lqr * (thd_r - qd)
                    + Ki_lqr * e_int
                    + 0.85 * tau_f
                    + 0.85 * (M_cur @ thdd_r)
                )
                e_int = np.clip(e_int + (th_r - q_meas) * dt_sub, -0.015, 0.015)

            rhs = tau_el + tau_step_rip + tau_lqr - tau_f
            qdd = M_inv @ rhs
            qd = qd + qdd * dt_sub
            q = q + qd * dt_sub

    # Tính tọa độ TCP thực tế và lệnh đầu vào qua FK chuẩn dh_thuan
    P_act_mm = dh_thuan.fk_tcp_batch(q_hist)
    P_cmd_in_mm = dh_thuan.fk_tcp_batch(Q_ref_in)
    # Độ lệch đàn hồi 3D tại đầu bút TCP (do rung xoắn + backlash + Stribeck + KTE)
    vib_vec_mm = P_act_mm - P_cmd_in_mm
    vib_norm_mm = np.linalg.norm(vib_vec_mm, axis=1)

    # Độ lệch đàn hồi xoắn từng khớp (mrad) để phân tích phổ FFT 6 khớp
    dq_elast_mrad = (q_hist - Q_ref_in) * 1000.0

    return {
        "q_hist": q_hist,
        "Q_ref_in": Q_ref_in,
        "P_act_mm": P_act_mm,
        "P_cmd_in_mm": P_cmd_in_mm,
        "vib_norm_mm": vib_norm_mm,
        "dq_elast_mrad": dq_elast_mrad,
        "group_delay_ms": round(group_delay_s * 1e3, 2),
    }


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


def main() -> Dict:
    params = load_robot_physical_params()
    with open(MOD02_DIR / "ket_qua_modal_6dof.json", "r", encoding="utf-8") as f:
        modal = json.load(f)

    fn1 = float(modal["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"][0])
    fn2 = float(modal["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"][1])
    fn3 = float(modal["reference_poses_modal"]["writing_center"]["freqs_6dof_hz"][2])

    dt = 0.002
    speed_scale = 1.0  # Giữ nguyên 100% dấu thời gian gốc trong A.xlsx, Đ.xlsx, X.xlsx (v_TCP tới 87–96 mm/s)
    letters = [("A", "A.xlsx"), ("Đ", "Đ.xlsx"), ("X", "X.xlsx")]

    all_json = {
        "simulation_setup": {
            "source_dir": str(CHAR_DIR),
            "letters": ["A.xlsx", "Đ.xlsx", "X.xlsx"],
            "dt_s": dt,
            "speed_scale_factor": speed_scale,
            "shaper_fn1_hz": fn1,
            "notch_fn2_hz": fn2,
            "notch_fn3_hz": fn3,
            "modes_compared": ["baseline (400 PPR, không lọc)", "open_shaped (4000 PPR, S-Curve+EI+Notch)", "pa7_full (4000 PPR, S-Curve+EI+Notch+LQR Enc)"],
        },
        "letters_results": {},
    }

    plot_bundle = {}
    for key, fname in letters:
        ld = load_and_solve_ik_letter(fname, speed_scale=speed_scale, dt=dt)
        t_grid = ld["t_grid"]

        sim_base = simulate_6dof_flexible_calligraphy(t_grid, ld["Q_lin"], params, fn1, fn2, "baseline")
        sim_open = simulate_6dof_flexible_calligraphy(t_grid, ld["Q_smooth"], params, fn1, fn2, "open_shaped")
        sim_pa7 = simulate_6dof_flexible_calligraphy(t_grid, ld["Q_smooth"], params, fn1, fn2, "pa7_full")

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

        all_json["letters_results"][key] = {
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
        plot_bundle[key] = {
            "ld": ld,
            "sim_base": sim_base,
            "sim_open": sim_open,
            "sim_pa7": sim_pa7,
            "m_base": m_base,
            "m_open": m_open,
            "m_pa7": m_pa7,
        }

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
    with open(json_out, "w", encoding="utf-8") as f:
        json.dump(all_json, f, ensure_ascii=False, indent=2)

    plot_fig08(plot_bundle, all_json, THIS_DIR / "fig08_dap_ung_tcp_chu_thu_phap_truoc_va_sau.png")
    plot_fig09(plot_bundle["X"], fn1, fn2, fn3, THIS_DIR / "fig09_pho_fft_dao_dong_6_khop.png")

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
        ax_top.set_aspect("equal", adjustable="datalim")
        ax_top.set_xlabel("Tọa độ Y bàn viết (mm)")
        ax_top.set_ylabel("Tọa độ X bàn viết (mm)")
        ax_top.set_title(
            f"Chữ '{key}' ({r['waypoints_count']} điểm) — Sai số nét RMS: {r['baseline']['contour_xy_rms_mm']:.3f} → {r['pa7_full']['contour_xy_rms_mm']:.3f} mm",
            loc="left", fontsize=9.2, color=PALETTE["navy"]
        )
        if col_idx == 0:
            ax_top.legend(loc="lower left", fontsize=7.2, frameon=True, framealpha=0.92)

        # Phóng đại cục bộ tại vùng có độ rung lớn nhất của Baseline (trên nét chạm giấy)
        idx_candidates = np.where(m_b)[0]
        idx_pk = int(idx_candidates[int(np.argmax(b["sim_base"]["vib_norm_mm"][idx_candidates]))])
        cx, cy = float(P_ref[idx_pk, 1]), float(P_ref[idx_pk, 0])
        ax_ins = inset_axes(ax_top, width="36%", height="34%", loc="upper right", borderpad=0.8)
        ax_ins.plot(P_ref[m_ref, 1], P_ref[m_ref, 0], color="#64748B", lw=1.8, linestyle=":")
        ax_ins.plot(P_base[m_b, 1], P_base[m_b, 0], color=PALETTE["crimson"], lw=1.05, alpha=0.85)
        ax_ins.plot(P_pa7[m_p, 1], P_pa7[m_p, 0], color=PALETTE["emerald"], lw=1.5)
        ax_ins.set_xlim(cx - 6.0, cx + 6.0)
        ax_ins.set_ylim(cy - 6.0, cy + 6.0)
        ax_ins.set_xticks([])
        ax_ins.set_yticks([])
        ax_ins.set_title("Zoom vùng rung (±6 mm)", fontsize=6.6, color=PALETTE["crimson"], pad=2)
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
        ax_bot.legend(loc="upper right", fontsize=7.0, frameon=True, framealpha=0.93)

    fig.suptitle(
        "MỤC 05: ĐÁP ỨNG ĐẦU BÚT TCP TRÊN 3 CHỮ THƯ PHÁP THỰC TẾ (A.xlsx, Đ.xlsx, X.xlsx) — TRƯỚC & SAU PA7",
        fontsize=12.0, fontweight="bold", color=PALETTE["navy"], y=0.985
    )
    fig.subplots_adjust(left=0.055, right=0.985, top=0.925, bottom=0.065, hspace=0.28, wspace=0.24)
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

        # Đánh dấu tần số riêng modal liên quan
        for fm, ml, mc in [(fn1, "f1", PALETTE["navy"]), (fn2, "f2", PALETTE["blue"]), (fn3, "f3", PALETTE["purple"])]:
            ax.axvline(fm, color=mc, linestyle=":", lw=1.0, alpha=0.7)
            if j == 0:
                ax.text(fm + 0.6, -12.0, ml, fontsize=7.2, fontweight="bold", color=mc)

        ax.set_xlim(1.0, 65.0)
        ax.set_ylim(-115.0, max(float(np.max(db_b)) + 14.0, -5.0))
        ax.set_xlabel("Tần số (Hz)")
        ax.set_ylabel("Biên độ dao động xoắn (dB re 1 mrad)")
        ax.set_title(f"{joint_titles[j][0]}", loc="left", fontsize=9.4, color=PALETTE["navy"])
        ax.legend(loc="upper right", fontsize=6.9, frameon=True, framealpha=0.92)

    fig.suptitle(
        "MỤC 05: PHỔ FFT DAO ĐỘNG XOẮN ĐÀN HỒI CỦA 6 KHỚP (J1..J6) TRÊN CHỮ THƯ PHÁP THẬT 'X.xlsx'",
        fontsize=12.0, fontweight="bold", color=PALETTE["navy"], y=0.995
    )
    fig.tight_layout()
    fig.savefig(save_path, dpi=300, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    main()
