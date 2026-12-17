# -*- coding: utf-8 -*-
r"""
MỤC 01: THÔNG SỐ VẬT LÝ & MÔ HÌNH ĐỘNG LỰC HỌC KHỚP ĐÀN HỒI 2-KHỐI SPONG 6-DOF
Dự án: Robot 6-DOF STM32H723ZGT6 (E:\DATN)

Chức năng:
1. Nạp thông số CAD SolidWorks 2024 thực tế (29 chi tiết, 17.9933 kg, Al 6061-T6)
   từ `E:\DATN\LQR\mujoco\v2\thong_so_robot_ctay_rb_new5.json` và hình học DH hiện hành
   từ `E:\DATN\code\STM32\ko_encoder\python\modules\thong_so_robot.py`.
2. Ánh xạ chính xác tọa độ trọng tâm và tensor quán tính 3x3 của 6 khâu động từ hệ
   tọa độ CAD về hệ khung địa phương DH {1..6} (bảo toàn 100% tính dương xác định).
3. Xây dựng thông số đàn hồi - cản nhớt - ma sát Stribeck - backlash - KTE dựa trên
   datasheet thực tế của 6 cụm động cơ bước vòng kín & hộp số (GT85C, SD64, CSF-17-100,
   HPG-14A-11, HPG-14A-21, Direct-Drive 1:1).
4. Cung cấp hàm tính chính xác FK, Jacobian 6x6, M(q), C(q, qd)*qd, g(q), hệ 6-DOF
   và hệ 12-DOF Spong đầy đủ (6 khâu + 6 rotor + lò xo điện từ) dùng chung cho Mục 02..06.
5. Xuất:
   - `thong_so_vat_ly_dao_dong_6dof.json`
   - `bang_thong_so_6khop.csv`
   - `fig01_mo_hinh_2_khoi_spong_va_thong_so.png` (300 DPI)
"""

from __future__ import annotations

import sys
sys.dont_write_bytecode = True

import csv
import json
import math
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import numpy as np
from scipy.linalg import eigh

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

# ==============================================================================
# ĐƯỜNG DẪN NGUỒN CHUẨN (SSOT)
# ==============================================================================
THIS_DIR = Path(__file__).resolve().parent
CAD_JSON_PATH = Path(r"E:\DATN\LQR\mujoco\v2\thong_so_robot_ctay_rb_new5.json")
PY_MODULES_DIR = Path(r"E:\DATN\code\STM32\ko_encoder\python")

if str(PY_MODULES_DIR) not in sys.path:
    sys.path.insert(0, str(PY_MODULES_DIR))

from modules import thong_so_robot as tsr  # noqa: E402

GRAVITY_M_S2 = 9.80665

# Ma trận quay trực giao det=+1 chuyển hệ trục SolidWorks CAD (X: trước, Y: lên, Z: phải)
# sang hệ trục World DH chuẩn (X: trước, Y: trái, Z: lên): X_w=X_c, Y_w=-Z_c, Z_w=Y_c
R_CAD_TO_WORLD = np.array([
    [1.0, 0.0,  0.0],
    [0.0, 0.0, -1.0],
    [0.0, 1.0,  0.0],
], dtype=np.float64)

# Bảng màu khoa học đồng bộ cho toàn bộ 9 hình vẽ
PALETTE = {
    "navy": "#1E3A5F",
    "blue": "#2563EB",
    "teal": "#0F766E",
    "emerald": "#059669",
    "amber": "#D97706",
    "crimson": "#B91C1C",
    "purple": "#6D28D9",
    "slate": "#475569",
    "light_bg": "#F8FAFC",
}


def configure_matplotlib_style() -> None:
    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["DejaVu Sans", "Segoe UI", "Arial"],
        "axes.unicode_minus": False,
        "font.size": 9.5,
        "axes.titlesize": 10.8,
        "axes.titleweight": "bold",
        "axes.labelsize": 9.5,
        "xtick.labelsize": 8.8,
        "ytick.labelsize": 8.8,
        "legend.fontsize": 8.4,
        "figure.facecolor": "white",
        "axes.facecolor": "white",
        "savefig.facecolor": "white",
    })


def style_axis(ax: plt.Axes) -> None:
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.spines["left"].set_color("#334155")
    ax.spines["bottom"].set_color("#334155")
    ax.grid(True, linestyle="--", linewidth=0.55, alpha=0.45, color="#94A3B8")


# ==============================================================================
# CÁC HÀM ĐỘNG HỌC & ĐỘNG LỰC HỌC DÙNG CHUNG CHO TOÀN BỘ PIPELINE (01 -> 06)
# ==============================================================================
def fk_chain_dh(
    q_rad: np.ndarray,
    a_m: Sequence[float] | np.ndarray,
    d_m: Sequence[float] | np.ndarray,
    alpha_rad: Sequence[float] | np.ndarray,
) -> List[np.ndarray]:
    """Tính chuỗi 7 ma trận biến đổi đồng nhất T_0^0 .. T_0^6 theo chuẩn DH tiêu chuẩn."""
    T = np.eye(4, dtype=np.float64)
    transforms = [T.copy()]
    for i in range(6):
        ct = math.cos(float(q_rad[i]))
        st = math.sin(float(q_rad[i]))
        ca = math.cos(float(alpha_rad[i]))
        sa = math.sin(float(alpha_rad[i]))
        ai = float(a_m[i])
        di = float(d_m[i])
        A_i = np.array([
            [ct, -st * ca,  st * sa, ai * ct],
            [st,  ct * ca, -ct * sa, ai * st],
            [0.0, sa,       ca,      di],
            [0.0, 0.0,      0.0,     1.0],
        ], dtype=np.float64)
        T = T @ A_i
        transforms.append(T.copy())
    return transforms


def load_robot_physical_params(json_path: Path | None = None) -> Dict:
    """Nạp file JSON thông số vật lý chuẩn đã xuất từ Mục 01."""
    path = (THIS_DIR / "thong_so_vat_ly_dao_dong_6dof.json") if json_path is None else Path(json_path)
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def compute_dynamics_6dof(
    q_rad: np.ndarray,
    params: Dict,
    payload_kg: float = 0.0,
    include_direct_drive_j6_rotor: bool = True,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    Tính chính xác:
      - M_link(q): Ma trận quán tính không gian 3D (6x6, đối xứng dương xác định) của 6 khâu động
        (nếu include_direct_drive_j6_rotor=True, cộng quán tính rotor J6 truyền trực tiếp 1:1
         vào M[5,5] để mô hình 6-DOF rút gọn khớp tuyệt đối 6 mode thấp của hệ 12-DOF).
      - g(q): Vector mô-men trọng trường (6,) [Nm].
      - J_tcp(q): Ma trận Jacobian hình học (6x6) tại đầu bút TCP [m/rad; rad/rad].
      - p_tcp(q): Tọa độ đầu bút TCP (3,) [m].
    """
    dh = params["dh_active"]
    a_m = dh["a_m"]
    d_m = dh["d_m"]
    alpha_rad = dh["alpha_rad"]

    Ts = fk_chain_dh(q_rad, a_m, d_m, alpha_rad)

    M = np.zeros((6, 6), dtype=np.float64)
    g_vec = np.zeros(6, dtype=np.float64)
    g_world = np.array([0.0, 0.0, -GRAVITY_M_S2], dtype=np.float64)

    for k, lk in enumerate(params["moving_links_1_to_6"], start=1):
        mk = float(lk["mass_kg"])
        c_loc = np.asarray(lk["com_local_dh_m"], dtype=np.float64)
        I_loc = np.asarray(lk["inertia_local_dh_3x3_kgm2"], dtype=np.float64)

        Tk = Ts[k]
        Rk = Tk[:3, :3]
        p_com = Tk[:3, 3] + Rk @ c_loc

        Jv = np.zeros((3, 6), dtype=np.float64)
        Jw = np.zeros((3, 6), dtype=np.float64)
        for j in range(k):
            zj = Ts[j][:3, 2]
            pj = Ts[j][:3, 3]
            Jv[:, j] = np.cross(zj, p_com - pj)
            Jw[:, j] = zj

        Iw = Rk @ I_loc @ Rk.T
        M += mk * (Jv.T @ Jv) + (Jw.T @ Iw @ Jw)
        g_vec -= Jv.T @ (mk * g_world)

    p_tcp = Ts[6][:3, 3].copy()
    J_tcp = np.zeros((6, 6), dtype=np.float64)
    for j in range(6):
        zj = Ts[j][:3, 2]
        pj = Ts[j][:3, 3]
        J_tcp[:3, j] = np.cross(zj, p_tcp - pj)
        J_tcp[3:, j] = zj

    if payload_kg > 0.0:
        I_load = payload_kg * (0.035 ** 2) * np.eye(3, dtype=np.float64)
        M += payload_kg * (J_tcp[:3, :].T @ J_tcp[:3, :]) + (J_tcp[3:, :].T @ I_load @ J_tcp[3:, :])
        g_vec -= J_tcp[:3, :].T @ (payload_kg * g_world)

    if include_direct_drive_j6_rotor:
        # Khớp 6 truyền trực tiếp 1:1 (không hộp số): rotor và gá bút nối cứng cùng trục
        M[5, 5] += float(params["joints"][5]["armature_reflected_kgm2"])

    M = 0.5 * (M + M.T)
    return M, g_vec, J_tcp, p_tcp


def compute_coriolis_6dof(
    q_rad: np.ndarray,
    qd_rad: np.ndarray,
    params: Dict,
    payload_kg: float = 0.0,
) -> np.ndarray:
    """
    Tính vector Coriolis & ly tâm C(q, qd)*qd từ hằng đẳng thức Euler-Lagrange:
      C(q, qd)*qd = M_dot(q, qd)*qd - 0.5 * grad_q(qd^T M(q) qd)
    bảo toàn chính xác tính phản đối xứng năng lượng qd^T (M_dot - 2C) qd = 0.
    """
    spd = float(np.linalg.norm(qd_rad))
    if spd < 1e-9:
        return np.zeros(6, dtype=np.float64)

    eps = 1e-5
    dt_dir = eps / max(spd, 1.0)
    Mp, _, _, _ = compute_dynamics_6dof(q_rad + dt_dir * qd_rad, params, payload_kg=payload_kg)
    Mm, _, _, _ = compute_dynamics_6dof(q_rad - dt_dir * qd_rad, params, payload_kg=payload_kg)
    M_dot_qd = ((Mp - Mm) / (2.0 * dt_dir)) @ qd_rad

    grad_ke = np.zeros(6, dtype=np.float64)
    # q1 quay quanh trục thẳng đứng Z nên dM/dq1 = 0
    for k in range(1, 6):
        dq = np.zeros(6, dtype=np.float64)
        dq[k] = eps
        Mkp, _, _, _ = compute_dynamics_6dof(q_rad + dq, params, payload_kg=payload_kg)
        Mkm, _, _, _ = compute_dynamics_6dof(q_rad - dq, params, payload_kg=payload_kg)
        grad_ke[k] = float(qd_rad @ ((Mkp - Mkm) @ qd_rad)) / (2.0 * eps)

    return M_dot_qd - 0.5 * grad_ke


def build_spong_12dof_matrices(
    q_rad: np.ndarray,
    params: Dict,
    payload_kg: float = 0.0,
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Xây dựng cặp ma trận (M_12, K_12) của mô hình khớp đàn hồi 2-khối Spong mở rộng (12 bậc tự do):
      Tọa độ tổng quát x = [q_1..q_6 (khâu), theta_1..theta_6 (rotor quy đổi)]^T
      M_12 = blkdiag(M_link(q), diag(J_arm))
      K_12 = [[ K_mech,          -K_mech       ],
              [-K_mech,   K_mech + K_em_out    ]]
    """
    M_link, _, _, _ = compute_dynamics_6dof(
        q_rad, params, payload_kg=payload_kg, include_direct_drive_j6_rotor=False
    )
    J_arm = np.array([j["armature_reflected_kgm2"] for j in params["joints"]], dtype=np.float64)
    K_mech = np.array([j["k_mech_series_nm_rad"] for j in params["joints"]], dtype=np.float64)
    K_em = np.array([j["k_em_output_nm_rad"] for j in params["joints"]], dtype=np.float64)

    Z6 = np.zeros((6, 6), dtype=np.float64)
    M12 = np.block([[M_link, Z6], [Z6, np.diag(J_arm)]])
    Km = np.diag(K_mech)
    Ke = np.diag(K_em)
    K12 = np.block([[Km, -Km], [-Km, Km + Ke]])
    return 0.5 * (M12 + M12.T), 0.5 * (K12 + K12.T)


# ==============================================================================
# XÂY DỰNG BỘ THÔNG SỐ VẬT LÝ CHUẨN TỪ CAD + DATASHEET
# ==============================================================================
def build_physical_model_data() -> Dict:
    with open(CAD_JSON_PATH, "r", encoding="utf-8") as f:
        cad = json.load(f)

    # 1. Xác minh phép biến đổi CAD -> DH tại tư thế lắp ráp CAD
    base_origin_cad_m = np.array(cad["metadata"]["base_origin_cad_mm"], dtype=np.float64) * 1e-3
    a_cad_m = [float(r["a_mm"]) * 1e-3 for r in cad["dh_table"]]
    d_cad_m = [float(r["d_mm"]) * 1e-3 for r in cad["dh_table"]]
    alpha_rad = [math.radians(float(r["alpha_deg"])) for r in cad["dh_table"]]
    q_cad_rad = [math.radians(float(r["theta_cad_offset_deg"])) for r in cad["dh_table"]]

    Ts_cad = fk_chain_dh(np.array(q_cad_rad), a_cad_m, d_cad_m, alpha_rad)
    tcp_cad_world_mm = (R_CAD_TO_WORLD @ (np.array(cad["metadata"]["tcp_brush_tip_cad_mm"]) * 1e-3 - base_origin_cad_m)) * 1e3
    tcp_fk_cad_mm = Ts_cad[6][:3, 3] * 1e3
    cad_dh_alignment_err_mm = float(np.linalg.norm(tcp_fk_cad_mm - tcp_cad_world_mm))

    # 2. Trích xuất 6 khâu động + đế cố định trong khung DH địa phương
    base_link = cad["links"][0]
    moving_links = []
    for k in range(1, 7):
        lk = cad["links"][k]
        m_k = float(lk["total_mass_kg"])
        p_com_w = R_CAD_TO_WORLD @ (np.array(lk["com_world_m"], dtype=np.float64) - base_origin_cad_m)
        Rk = Ts_cad[k][:3, :3]
        ok = Ts_cad[k][:3, 3]
        c_loc = Rk.T @ (p_com_w - ok)

        I_cad = np.array(lk["inertia_3x3_kgm2"], dtype=np.float64)
        I_w = R_CAD_TO_WORLD @ I_cad @ R_CAD_TO_WORLD.T
        I_loc = Rk.T @ I_w @ Rk
        I_loc = 0.5 * (I_loc + I_loc.T)
        eig_I = np.linalg.eigvalsh(I_loc)
        assert np.all(eig_I > 0.0), f"Tensor quán tính Link {k} không dương xác định!"

        al_mass = sum(float(p["mass_kg"]) for p in lk["parts"] if p.get("is_aluminum", False))
        purch_mass = sum(float(p["mass_kg"]) for p in lk["parts"] if not p.get("is_aluminum", False))
        moving_links.append({
            "link_index": k,
            "link_name": lk["link_name"],
            "mass_kg": round(m_k, 4),
            "aluminum_mass_kg": round(al_mass, 4),
            "purchased_mass_kg": round(purch_mass, 4),
            "parts_count": len(lk["parts"]),
            "com_local_dh_m": [round(float(x), 6) for x in c_loc],
            "inertia_local_dh_3x3_kgm2": [[round(float(v), 8) for v in row] for row in I_loc],
            "inertia_principal_eig_kgm2": [round(float(x), 8) for x in eig_I],
        })

    # 3. Hình học DH hoạt động chuẩn theo `thong_so_robot.py`
    a_act_mm = [float(x) for x in tsr.A_MM]
    d_act_mm = [float(x) for x in tsr.D_MM]
    alpha_act_deg = [float(x) for x in tsr.ALPHA_DO]
    q_home_deg = [float(x) for x in tsr.Q_HOME_DO]
    q_min_deg = [float(x) for x in tsr.Q_MIN_DO]
    q_max_deg = [float(x) for x in tsr.Q_MAX_DO]

    # 4. Thông số Datasheet thực tế đã kiểm chứng cho 6 cụm truyền động
    # Nguồn datasheet:
    # - Motor: Yako YK257EC80E1 (2.2 Nm, 520 g.cm^2), Rtelligent 60AM30ED (3.0 Nm, 690 g.cm^2),
    #          JMC/Leadshine 57J1880EC (2.0 Nm, 480 g.cm^2), Yako YK257EC56E1 (1.2 Nm, 280 g.cm^2)
    # - Gearbox: Li-Ming GT85C (1:18, <=1' backlash, 2' lost motion), ServoBox SD64 (1:70, 14 Nm/arcmin = 48128 Nm/rad, P1<=7'/P0<=3'),
    #            Harmonic Drive CSF-17-100-2UH (1:100, K1=10000/K2=14000/K3=16000 Nm/rad, T1=3.9/T2=12.0 Nm),
    #            Harmonic Planetary HPG-14A (1:33 & 1:21, K1=4700 Nm/rad, BL3<3'/BL1<1'), Direct-Drive 1:1 (J6)
    # - Material: Al 6061-T6 (E=68.9 GPa, rho=2700 kg/m^3, nu=0.33, Sy=276 MPa, UTS=310 MPa - ASM/MatWeb)
    nr_rotor_teeth = 50  # 1.8 deg / full-step -> 200 full-steps/rev -> 50 pole pairs
    zeta_nominal = float(tsr.HARMONIC_ZETA)  # 0.035

    specs_raw = [
        {
            "joint": "J1", "role": "Đế quay (Base Yaw)",
            "motor_model": "Yako YK257EC80E1 (NEMA 23)",
            "motor_holding_torque_nm": 2.2,
            "motor_rotor_inertia_gcm2": 520.0,
            "motor_rated_current_a": 5.0,
            "motor_phase_resistance_ohm": 0.40,
            "motor_phase_inductance_mh": 2.0,
            "gearbox_model": "Li-Ming GT85C (Bàn xoay rỗng 1:18)",
            "gear_ratio": 18.0,
            "gearbox_efficiency_pct": 98.0,
            "k_gearbox_datasheet_nm_rad": 12000.0,
            "k_flange_mount_nm_rad": 26000.0,
            "backlash_arcmin": 1.0,
            "lost_motion_arcmin": 2.0,
            "gearbox_tn_rated_nm": 22.5,
            "gearbox_tr_peak_nm": 45.0,
            "gearbox_tm_estop_nm": 65.0,
            "kte_2x_arcsec": 18.0,
            "kte_4x_arcsec": 7.5,
            "stribeck_ratio_fs_fc": 1.55,
            "v_stribeck_rad_s": 0.015,
            "datasheet_source": "Yako YK257EC80E1 (2.2 Nm, 520 g.cm^2) + Li-Ming GT85C (<=1', eta>98%)",
        },
        {
            "joint": "J2", "role": "Vai nâng hạ (Shoulder Pitch)",
            "motor_model": "Rtelligent 60AM30ED (NEMA 24)",
            "motor_holding_torque_nm": 3.0,
            "motor_rotor_inertia_gcm2": 690.0,
            "motor_rated_current_a": 5.0,
            "motor_phase_resistance_ohm": 0.50,
            "motor_phase_inductance_mh": 2.2,
            "gearbox_model": "ServoBox SD64 (Hành tinh 2 cấp 1:70)",
            "gear_ratio": 70.0,
            "gearbox_efficiency_pct": 94.0,
            "k_gearbox_datasheet_nm_rad": 48128.5,  # 14 Nm/arcmin trong dải 11..15 Nm/arcmin (3.78e4..5.16e4 Nm/rad)
            "k_flange_mount_nm_rad": 18000.0,       # Mặt bích vai nhôm + gối đỡ + vùng đàn hồi tiếp xúc tải nhỏ
            "backlash_arcmin": 7.0,                 # Cấp P1 <= 7..9 arcmin (P0 <= 5 arcmin)
            "lost_motion_arcmin": 7.0,
            "gearbox_tn_rated_nm": 46.0,
            "gearbox_tr_peak_nm": 82.8,
            "gearbox_tm_estop_nm": 138.0,
            "kte_2x_arcsec": 26.0,
            "kte_4x_arcsec": 12.0,
            "stribeck_ratio_fs_fc": 1.60,
            "v_stribeck_rad_s": 0.012,
            "datasheet_source": "Rtelligent 60AM30ED (3.0 Nm, 690 g.cm^2) + ServoBox SD64 (3.78e4..5.16e4 Nm/rad, 5-9')",
        },
        {
            "joint": "J3", "role": "Khuỷu tay (Elbow Pitch)",
            "motor_model": "Leadshine/JMC 57J1880EC-1000 (NEMA 23)",
            "motor_holding_torque_nm": 2.0,
            "motor_rotor_inertia_gcm2": 480.0,
            "motor_rated_current_a": 5.0,
            "motor_phase_resistance_ohm": 0.36,
            "motor_phase_inductance_mh": 1.05,
            "gearbox_model": "Harmonic Drive CSF-17-100-2UH (1:100)",
            "gear_ratio": 100.0,
            "gearbox_efficiency_pct": 88.0,
            "k_gearbox_datasheet_nm_rad": 11500.0,  # Vùng viết thư pháp K1=1.0e4 (T1=3.9), K2=1.4e4 (T2=12), K3=1.6e4 Nm/rad
            "k_flange_mount_nm_rad": 32000.0,
            "backlash_arcmin": 0.0,                 # Zero backlash (lost motion <= 1.5 arcmin)
            "lost_motion_arcmin": 1.5,
            "gearbox_tn_rated_nm": 24.0,
            "gearbox_tr_peak_nm": 54.0,
            "gearbox_tm_estop_nm": 108.0,
            "kte_2x_arcsec": 30.0,                  # Sóng hài đặc trưng 2x của bộ tạo sóng elip Harmonic
            "kte_4x_arcsec": 13.0,
            "stribeck_ratio_fs_fc": 1.58,
            "v_stribeck_rad_s": 0.014,
            "datasheet_source": "57J1880EC-1000 (2.0 Nm, 480 g.cm^2) + CSF-17-100-2UH (K1/2/3=1.0/1.4/1.6e4, TN=24/TR=54/TM=108 Nm, Jin=0.079e-4)",
        },
        {
            "joint": "J4", "role": "Xoay cẳng tay (Forearm Roll)",
            "motor_model": "Leadshine/JMC 57J1880EC-1000 (NEMA 23)",
            "motor_holding_torque_nm": 2.0,
            "motor_rotor_inertia_gcm2": 480.0,
            "motor_rated_current_a": 5.0,
            "motor_phase_resistance_ohm": 0.36,
            "motor_phase_inductance_mh": 1.05,
            "gearbox_model": "Harmonic Planetary HPG-14A-33 (1:33)",
            "gear_ratio": 33.0,
            "gearbox_efficiency_pct": 92.0,
            "k_gearbox_datasheet_nm_rad": 4700.0,   # Datasheet HPG-14A K1 = 0.47e4 Nm/rad
            "k_flange_mount_nm_rad": 28000.0,
            "backlash_arcmin": 3.0,                 # BL3 < 3 arcmin
            "lost_motion_arcmin": 3.0,
            "gearbox_tn_rated_nm": 10.0,
            "gearbox_tr_peak_nm": 30.0,
            "gearbox_tm_estop_nm": 63.0,
            "kte_2x_arcsec": 24.0,
            "kte_4x_arcsec": 10.0,
            "stribeck_ratio_fs_fc": 1.45,
            "v_stribeck_rad_s": 0.020,
            "datasheet_source": "57J1880EC-1000 + Harmonic Planetary HPG-14A-33 (K1=4700 Nm/rad, <3', TN=10/TR=30 Nm; new5 ghi nham HPG-14A-11)",
        },
        {
            "joint": "J5", "role": "Gập cổ tay (Wrist Pitch)",
            "motor_model": "Leadshine/JMC 57J1880EC-1000 (NEMA 23)",
            "motor_holding_torque_nm": 2.0,
            "motor_rotor_inertia_gcm2": 480.0,
            "motor_rated_current_a": 5.0,
            "motor_phase_resistance_ohm": 0.36,
            "motor_phase_inductance_mh": 1.05,
            "gearbox_model": "Harmonic Planetary HPG-14A-21 (1:21)",
            "gear_ratio": 21.0,
            "gearbox_efficiency_pct": 92.0,
            "k_gearbox_datasheet_nm_rad": 4700.0,   # Datasheet HPG-14A K1 = 0.47e4 Nm/rad
            "k_flange_mount_nm_rad": 22000.0,
            "backlash_arcmin": 3.0,
            "lost_motion_arcmin": 3.0,
            "gearbox_tn_rated_nm": 8.8,
            "gearbox_tr_peak_nm": 30.0,
            "gearbox_tm_estop_nm": 63.0,
            "kte_2x_arcsec": 24.0,
            "kte_4x_arcsec": 10.0,
            "stribeck_ratio_fs_fc": 1.45,
            "v_stribeck_rad_s": 0.022,
            "datasheet_source": "57J1880EC-1000 + Harmonic Planetary HPG-14A-21 (K1=4700 Nm/rad, <3', TN=8.8/TR=30 Nm)",
        },
        {
            "joint": "J6", "role": "Xoay bút (Tool Roll Direct-Drive)",
            "motor_model": "Yako YK257EC56E1 (NEMA 23)",
            "motor_holding_torque_nm": 1.2,
            "motor_rotor_inertia_gcm2": 280.0,
            "motor_rated_current_a": 4.0,
            "motor_phase_resistance_ohm": 0.43,
            "motor_phase_inductance_mh": 1.6,
            "gearbox_model": "Truyền trực tiếp 1:1 (Direct-Drive)",
            "gear_ratio": 1.0,
            "gearbox_efficiency_pct": 100.0,
            "k_gearbox_datasheet_nm_rad": 1e9,      # Không có hộp số
            "k_flange_mount_nm_rad": 4500.0,        # Trục kẹp bút nhôm
            "backlash_arcmin": 0.0,
            "lost_motion_arcmin": 0.0,
            "gearbox_tn_rated_nm": 0.85,
            "gearbox_tr_peak_nm": 1.20,
            "gearbox_tm_estop_nm": 1.20,
            "kte_2x_arcsec": 0.0,
            "kte_4x_arcsec": 0.0,
            "stribeck_ratio_fs_fc": 1.35,
            "v_stribeck_rad_s": 0.030,
            "datasheet_source": "Yako YK257EC56E1 (1.2 Nm, 280 g.cm^2, Direct 1:1)",
        },
    ]

    joints_list = []
    for idx, sp in enumerate(specs_raw):
        jd = cad["joints_dynamics"][idx]
        N = float(sp["gear_ratio"])
        Th = float(sp["motor_holding_torque_nm"])
        Jm_motor = float(sp["motor_rotor_inertia_gcm2"]) * 1e-7  # g.cm^2 -> kg.m^2
        J_arm = float(jd["armature_kgm2"])  # Bao gồm rotor + trục nối/wave gen/phanh quy đổi qua N^2
        K_em_motor = float(nr_rotor_teeth) * Th
        K_em_out = K_em_motor * (N ** 2)
        K_gear = float(sp["k_gearbox_datasheet_nm_rad"])
        K_flng = float(sp["k_flange_mount_nm_rad"])
        K_mech = 1.0 / (1.0 / K_gear + 1.0 / K_flng)
        K_eff = 1.0 / (1.0 / K_mech + 1.0 / K_em_out)

        fc = float(jd["frictionloss_nm"])
        fs = fc * float(sp["stribeck_ratio_fs_fc"])
        d_visc = float(jd["damping_nms_rad"])
        tau_lim = float(jd["tau_limit_nm"])

        joints_list.append({
            "index": idx + 1,
            "joint": sp["joint"],
            "role": sp["role"],
            "motor_model": sp["motor_model"],
            "gearbox_model": sp["gearbox_model"],
            "gear_ratio": N,
            "motor_holding_torque_nm": Th,
            "motor_rotor_inertia_kgm2": round(Jm_motor, 8),
            "motor_rotor_inertia_gcm2": sp["motor_rotor_inertia_gcm2"],
            "motor_rated_current_a": sp["motor_rated_current_a"],
            "motor_phase_resistance_ohm": sp["motor_phase_resistance_ohm"],
            "motor_phase_inductance_mh": sp["motor_phase_inductance_mh"],
            "gearbox_efficiency_pct": sp["gearbox_efficiency_pct"],
            "rotor_teeth_Nr": nr_rotor_teeth,
            "armature_reflected_kgm2": J_arm,
            "k_gearbox_datasheet_nm_rad": round(K_gear, 2),
            "k_flange_mount_nm_rad": round(K_flng, 2),
            "k_mech_series_nm_rad": round(K_mech, 2),
            "k_em_motor_nm_rad": round(K_em_motor, 2),
            "k_em_output_nm_rad": round(K_em_out, 2),
            "k_eff_total_nm_rad": round(K_eff, 2),
            "backlash_arcmin": sp["backlash_arcmin"],
            "backlash_rad": round(sp["backlash_arcmin"] * math.pi / (180.0 * 60.0), 7),
            "lost_motion_arcmin": sp["lost_motion_arcmin"],
            "gearbox_tn_rated_nm": sp["gearbox_tn_rated_nm"],
            "gearbox_tr_peak_nm": sp["gearbox_tr_peak_nm"],
            "gearbox_tm_estop_nm": sp["gearbox_tm_estop_nm"],
            "kte_2x_arcsec": sp["kte_2x_arcsec"],
            "kte_4x_arcsec": sp["kte_4x_arcsec"],
            "damping_viscous_nms_rad": d_visc,
            "friction_coulomb_nm": fc,
            "friction_static_nm": round(fs, 4),
            "v_stribeck_rad_s": sp["v_stribeck_rad_s"],
            "tau_limit_nm": tau_lim,
            "zeta_structural_nominal": zeta_nominal,
            "safe_motor_rps_45v": float(tsr.SAFE_MOTOR_RPS_45V[idx]),
            "safe_motor_accel_rps2_45v": float(tsr.SAFE_MOTOR_ACCEL_RPS2_45V[idx]),
            "limit_deg": [q_min_deg[idx], q_max_deg[idx]],
            "datasheet_source": sp["datasheet_source"],
        })

    params = {
        "metadata": {
            "project": "Robot 6-DOF STM32H723ZGT6 (E:\\DATN)",
            "cad_source_file": str(CAD_JSON_PATH),
            "dh_source_file": str(PY_MODULES_DIR / "modules" / "thong_so_robot.py"),
            "cad_model": cad["metadata"]["model"],
            "total_parts_count": int(cad["metadata"]["total_parts_count"]),
            "aluminum_parts_count": int(cad["metadata"]["aluminum_parts_count"]),
            "purchased_parts_count": int(cad["metadata"]["purchased_parts_count"]),
            "total_robot_mass_kg": float(cad["metadata"]["total_robot_mass_kg"]),
            "fixed_base_mass_kg": float(cad["metadata"]["fixed_base_mass_kg"]),
            "moving_links_1_to_6_mass_kg": float(cad["metadata"]["moving_links_1_to_6_mass_kg"]),
            "total_aluminum_mass_kg": float(cad["metadata"]["total_aluminum_mass_kg"]),
            "total_purchased_mass_kg": float(cad["metadata"]["total_purchased_mass_kg"]),
            "cad_to_dh_tcp_alignment_err_mm": round(cad_dh_alignment_err_mm, 5),
            "encoder_optical_ppr": float(tsr.MOTOR_ENCODER_OPTICAL_PPR),
            "encoder_quadrature_cpr": float(tsr.ENCODER_COUNTS_PER_REV),
            "default_motor_step_ppr": float(tsr.MOTOR_PULSES_PER_REV),
            "firmware_max_step_hz": float(tsr.FIRMWARE_MAX_STEP_HZ),
            "pvt_max_step_hz": float(tsr.PVT_MAX_STEP_HZ),
            "dc_bus_voltage_v": 45.0,
        },
        "material_al6061_t6": {
            "grade": "Aluminum 6061-T6",
            "young_modulus_pa": 68.9e9,
            "young_modulus_gpa": 68.9,
            "density_kg_m3": 2700.0,
            "poisson_ratio": 0.33,
            "shear_modulus_gpa": round(68.9 / (2.0 * (1.0 + 0.33)), 3),
            "yield_strength_mpa": 276.0,
            "ultimate_tensile_strength_mpa": 310.0,
            "source": "ASM International / MatWeb 6061-T6 Datasheet",
        },
        "dh_active": {
            "a_mm": a_act_mm,
            "d_mm": d_act_mm,
            "a_m": [x * 1e-3 for x in a_act_mm],
            "d_m": [x * 1e-3 for x in d_act_mm],
            "alpha_deg": alpha_act_deg,
            "alpha_rad": [math.radians(x) for x in alpha_act_deg],
            "q_home_deg": q_home_deg,
            "q_min_deg": q_min_deg,
            "q_max_deg": q_max_deg,
            "home_tcp_mm": [float(x) for x in tsr.HOME_TCP_POS_MM],
        },
        "fixed_base_link0": {
            "link_name": base_link["link_name"],
            "mass_kg": float(base_link["total_mass_kg"]),
            "aluminum_mass_kg": float(base_link["total_mass_kg"]),
            "purchased_mass_kg": 0.0,
            "parts_count": len(base_link["parts"]),
        },
        "moving_links_1_to_6": moving_links,
        "joints": joints_list,
    }

    # 5. Tính kiểm chứng ma trận M(q), g(q), C_j, tỉ số lệch quán tính r_J tại các tư thế chuẩn
    ref_poses_deg = {
        "home": [0.0, 90.0, 0.0, 0.0, -90.0, 0.0],
        "writing_center": [0.0, 70.0, -12.0, 0.0, -75.0, 0.0],
        "max_reach": [0.0, 30.0, 60.0, 0.0, -90.0, 0.0],
        "retracted": [0.0, 125.0, -55.0, 0.0, -70.0, 0.0],
    }
    K_eff_vec = np.array([j["k_eff_total_nm_rad"] for j in joints_list], dtype=np.float64)
    J_arm_vec = np.array([j["armature_reflected_kgm2"] for j in joints_list], dtype=np.float64)

    ref_dynamics = {}
    for name, qd in ref_poses_deg.items():
        qr = np.radians(np.array(qd, dtype=np.float64))
        M_mat, g_vec, _, p_tcp = compute_dynamics_6dof(qr, params, payload_kg=0.0)
        eig_M = np.linalg.eigvalsh(M_mat)
        assert np.all(eig_M > 0.0), f"M(q) tại {name} không dương xác định!"
        M_diag = np.diag(M_mat)
        # Tỉ số lệch quán tính tải/rotor (dùng quán tính khâu thuần M_link / J_arm)
        M_link_pure, _, _, _ = compute_dynamics_6dof(qr, params, include_direct_drive_j6_rotor=False)
        r_inertia = np.diag(M_link_pure) / J_arm_vec
        # Hệ số giảm chấn kết cấu tương đương C_struct = 2 * zeta * sqrt(K_eff * M_diag)
        C_struct = 2.0 * zeta_nominal * np.sqrt(K_eff_vec * M_diag)
        ref_dynamics[name] = {
            "q_deg": qd,
            "tcp_mm": [round(float(x * 1e3), 3) for x in p_tcp],
            "M_matrix_kgm2": [[round(float(v), 6) for v in row] for row in M_mat],
            "M_diag_kgm2": [round(float(x), 6) for x in M_diag],
            "M_eigenvalues_kgm2": [round(float(x), 7) for x in eig_M],
            "gravity_torque_nm": [round(float(x), 4) for x in g_vec],
            "inertia_mismatch_ratio_rJ": [round(float(x), 2) for x in r_inertia],
            "C_struct_nms_rad": [round(float(x), 4) for x in C_struct],
        }

    # Bổ sung trực tiếp các giá trị danh định viết & home vào từng khớp
    for idx, j in enumerate(params["joints"]):
        m_home = ref_dynamics["home"]["M_diag_kgm2"][idx]
        m_write = ref_dynamics["writing_center"]["M_diag_kgm2"][idx]
        m_max = ref_dynamics["max_reach"]["M_diag_kgm2"][idx]
        j["M_diag_home_kgm2"] = m_home
        j["M_diag_writing_kgm2"] = m_write
        j["M_diag_max_reach_kgm2"] = m_max
        j["inertia_mismatch_writing"] = ref_dynamics["writing_center"]["inertia_mismatch_ratio_rJ"][idx]
        j["inertia_mismatch_max_reach"] = ref_dynamics["max_reach"]["inertia_mismatch_ratio_rJ"][idx]
        j["C_struct_writing_nms_rad"] = ref_dynamics["writing_center"]["C_struct_nms_rad"][idx]
        # Hệ số cản tổng hợp quy đổi trong vùng dao động quanh cân bằng viết
        j["C_total_writing_nms_rad"] = round(
            j["C_struct_writing_nms_rad"] + 0.25 * j["damping_viscous_nms_rad"], 4
        )
        # Kiểm tra tần số riêng 1-DOF ước lượng tại tư thế viết
        j["f_uncoupled_writing_hz"] = round(
            math.sqrt(j["k_eff_total_nm_rad"] / max(m_write, 1e-9)) / (2.0 * math.pi), 2
        )

    # Kiểm chứng định lý bảo toàn năng lượng Coriolis: qd^T (M_dot - 2C) qd == 0
    q_chk = np.radians(np.array([10.0, 70.0, -15.0, 20.0, -75.0, 15.0]))
    qd_chk = np.array([0.4, -0.3, 0.5, 0.2, -0.25, 0.6])
    cor_vec = compute_coriolis_6dof(q_chk, qd_chk, params)
    dt_v = 1e-5
    Mp, _, _, _ = compute_dynamics_6dof(q_chk + dt_v * qd_chk, params)
    Mm, _, _, _ = compute_dynamics_6dof(q_chk - dt_v * qd_chk, params)
    M_dot = (Mp - Mm) / (2.0 * dt_v)
    passivity_residual = abs(float(qd_chk @ (M_dot @ qd_chk - 2.0 * cor_vec)))

    # Kiểm chứng 6-DOF rút gọn vs 12-DOF Spong đầy đủ tại Home
    M6_h, _, _, _ = compute_dynamics_6dof(np.radians(ref_poses_deg["home"]), params)
    ev6, _ = eigh(np.diag(K_eff_vec), M6_h)
    f6_home = np.sqrt(np.maximum(ev6, 1e-9)) / (2.0 * np.pi)
    M12_h, K12_h = build_spong_12dof_matrices(np.radians(ref_poses_deg["home"]), params)
    ev12, _ = eigh(K12_h, M12_h)
    f12_home = np.sqrt(np.maximum(ev12, 1e-9)) / (2.0 * np.pi)

    params["reference_poses_dynamics"] = ref_dynamics
    params["model_verification"] = {
        "cad_to_dh_tcp_error_mm": round(cad_dh_alignment_err_mm, 5),
        "coriolis_passivity_residual_W": float(f"{passivity_residual:.3e}"),
        "home_6dof_freqs_hz": [round(float(x), 3) for x in f6_home],
        "home_12dof_low6_freqs_hz": [round(float(x), 3) for x in f12_home[:6]],
        "home_12dof_high6_rotor_freqs_hz": [round(float(x), 2) for x in f12_home[6:]],
        "max_diff_mode1_to_5_pct": round(
            float(np.max(np.abs(f6_home[:5] - f12_home[:5]) / f12_home[:5]) * 100.0), 3
        ),
        "j3_harmonic_local_fn_check": {
            "harmonic_f_nom_code_hz": float(tsr.HARMONIC_F_NOM_HZ),
            "csf17_K1_10000_sum_inertia_hz": round(math.sqrt(10000.0 / (ref_dynamics["home"]["M_diag_kgm2"][2] + 0.597)) / (2.0 * math.pi), 2),
            "csf17_K2_14000_sum_inertia_hz": round(math.sqrt(14000.0 / (ref_dynamics["home"]["M_diag_kgm2"][2] + 0.597)) / (2.0 * math.pi), 2),
            "csf17_K3_16000_sum_inertia_hz": round(math.sqrt(16000.0 / (ref_dynamics["home"]["M_diag_kgm2"][2] + 0.597)) / (2.0 * math.pi), 2),
            "note": "HARMONIC_F_NOM_HZ=16.60 Hz nằm chính giữa dải tần số cục bộ CSF-17-100 (15.08..17.84 Hz) ứng với vùng K1..K2.",
        },
        "hbs57_driver_verified_specs": {
            "encoder_optical_ppr": 1000,
            "quadrature_x4_cpr": 4000,
            "recommended_step_ppr": 4000,
            "mid_band_resonance_hz": [80.0, 200.0],
            "constant_torque_rpm": [0.0, 500.0],
            "rated_loaded_rpm_max": 1000.0,
            "dda_50khz_max_rps_at_4000ppr": 12.5,
            "pvt_200khz_max_rps_at_4000ppr": 50.0,
        },
    }
    return params


# ==============================================================================
# XUẤT BẢNG CSV & BIỂU ĐỒ FIG01 (300 DPI)
# ==============================================================================
def export_csv(params: Dict, csv_path: Path) -> None:
    fields = [
        "joint", "role", "motor_model", "gearbox_model", "gear_ratio",
        "motor_holding_torque_nm", "motor_rotor_inertia_gcm2", "armature_reflected_kgm2",
        "k_gearbox_datasheet_nm_rad", "k_flange_mount_nm_rad", "k_em_output_nm_rad",
        "k_eff_total_nm_rad", "backlash_arcmin", "lost_motion_arcmin",
        "M_diag_home_kgm2", "M_diag_writing_kgm2", "M_diag_max_reach_kgm2",
        "inertia_mismatch_writing", "inertia_mismatch_max_reach",
        "damping_viscous_nms_rad", "C_struct_writing_nms_rad",
        "friction_coulomb_nm", "friction_static_nm", "tau_limit_nm",
        "f_uncoupled_writing_hz",
    ]
    with open(csv_path, "w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for j in params["joints"]:
            writer.writerow({k: j[k] for k in fields})


def plot_fig01(params: Dict, save_path: Path) -> None:
    configure_matplotlib_style()
    fig = plt.figure(figsize=(14.0, 9.2), dpi=300)
    gs = fig.add_gridspec(2, 2, hspace=0.33, wspace=0.25)

    # ---- Panel A: Sơ đồ mô hình khớp đàn hồi 2-khối Spong mở rộng ----
    ax_a = fig.add_subplot(gs[0, 0])
    ax_a.set_xlim(0, 100)
    ax_a.set_ylim(0, 62)
    ax_a.axis("off")
    ax_a.set_title("(a) Mô hình khớp đàn hồi 2-khối Spong mở rộng (12-DOF)", loc="left", color=PALETTE["navy"])

    boxes = [
        (1.0, 35.0, 23.5, 19.0, "#EFF6FF", PALETTE["navy"], "LỆNH STATOR\nSTM32 + HBS57",
         r"$\theta_{\mathrm{cmd}}(t)$" + "\n4000 PPR (1:1 Enc)"),
        (35.0, 35.0, 24.5, 19.0, "#FFFBEB", PALETTE["amber"], "KHỐI 1: ROTOR\n(Động cơ bước lai)",
         r"$J_m N^2 \ddot{\theta}$" + "\n" + r"Lò xo từ $K_{\mathrm{em}} N^2$"),
        (71.5, 35.0, 27.5, 19.0, "#F0FDFA", PALETTE["teal"], "KHỐI 2: KHÂU & TẢI\n(Al 6061-T6, 16.73 kg)",
         r"$M(q)\ddot{q}+C\dot{q}+g(q)$" + "\nMa sát Stribeck + TCP"),
    ]
    for x, y, w, h, bg, bd, ttl, sub in boxes:
        ax_a.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.35,rounding_size=1.2",
                                      facecolor=bg, edgecolor=bd, linewidth=1.6))
        ax_a.text(x + w / 2, y + h - 4.6, ttl, ha="center", va="center",
                  fontsize=7.4, fontweight="bold", color=bd)
        ax_a.text(x + w / 2, y + 5.3, sub, ha="center", va="center",
                  fontsize=7.3, color="#1E293B")

    # Kết nối Stator -> Rotor (K_em)
    ax_a.annotate("", xy=(34.6, 44.5), xytext=(24.8, 44.5),
                  arrowprops=dict(arrowstyle="-|>", color=PALETTE["navy"], lw=1.8))
    ax_a.text(29.7, 48.8, r"$K_{\mathrm{em}}N^2$", ha="center", fontsize=7.6, fontweight="bold", color=PALETTE["navy"])
    ax_a.text(29.7, 39.2, r"$N_r T_h N^2$", ha="center", fontsize=6.9, color=PALETTE["slate"])

    # Kết nối Rotor -> Link (K_mech, D_j, Backlash, KTE)
    ax_a.annotate("", xy=(71.1, 44.5), xytext=(59.8, 44.5),
                  arrowprops=dict(arrowstyle="<->", color=PALETTE["crimson"], lw=1.9))
    ax_a.text(65.45, 49.0, r"$K_{\mathrm{mech}}, D_j$", ha="center", fontsize=7.6, fontweight="bold", color=PALETTE["crimson"])
    ax_a.text(65.45, 38.0, "Backlash\n+ KTE 2x/4x", ha="center", fontsize=6.8, color=PALETTE["crimson"])

    # Hộp hệ phương trình vi phân
    eq_box = FancyBboxPatch((1.0, 2.0), 98.0, 28.5, boxstyle="round,pad=0.4,rounding_size=1.2",
                            facecolor="#F8FAFC", edgecolor="#94A3B8", linewidth=1.2)
    ax_a.add_patch(eq_box)
    eq_text = (
        "Hệ phương trình động lực học khớp đàn hồi 6-DOF (12 biến trạng thái):\n"
        r"1) Khâu:  $M(q)\ddot{q} + C(q,\dot{q})\dot{q} + g(q) + \tau_{\mathrm{Stribeck}}(\dot{q}) = K_{\mathrm{mech}}(\theta + \delta_{\mathrm{KTE}} - q) + D_j(\dot{\theta} - \dot{q})$" "\n"
        r"2) Rotor: $J_{\mathrm{arm}}\ddot{\theta} + K_{\mathrm{mech}}(\theta - q) + D_j(\dot{\theta} - \dot{q}) = K_{\mathrm{em}}N^2(\theta_{\mathrm{cmd}} - \theta) + \tau_{\mathrm{LQR}}$" "\n"
        r"3) Độ cứng nối tiếp: $K_{\mathrm{eff}}^{-1} = K_{\mathrm{gear}}^{-1} + K_{\mathrm{flange}}^{-1} + (K_{\mathrm{em}}N^2)^{-1}$" "\n"
        "4) DH hoạt động: a = (55, 330, 0, 0, 0, 0) mm;  d = (134, 0, 0, 373, 0, 258) mm"
    )
    ax_a.text(2.8, 16.2, eq_text, ha="left", va="center", fontsize=7.1, color="#0F172A", linespacing=1.48)

    # ---- Panel B: Phân bố khối lượng CAD 29 chi tiết (17.9933 kg) ----
    ax_b = fig.add_subplot(gs[0, 1])
    style_axis(ax_b)
    link_labels = ["Base\n(L0)", "Link 1\n(J1)", "Link 2\n(J2)", "Link 3\n(J3)", "Link 4\n(J4)", "Link 5\n(J5)", "Link 6\n(J6)"]
    al_masses = [params["fixed_base_link0"]["aluminum_mass_kg"]] + [l["aluminum_mass_kg"] for l in params["moving_links_1_to_6"]]
    pu_masses = [params["fixed_base_link0"]["purchased_mass_kg"]] + [l["purchased_mass_kg"] for l in params["moving_links_1_to_6"]]
    x = np.arange(len(link_labels))
    b1 = ax_b.bar(x, al_masses, width=0.58, color=PALETTE["blue"], label="Nhôm 6061-T6 (15 chi tiết: 5.221 kg)")
    b2 = ax_b.bar(x, pu_masses, width=0.58, bottom=al_masses, color=PALETTE["amber"], label="Động cơ / Hộp số / Phanh (14 chi tiết: 12.772 kg)")
    for i, (a_m, p_m) in enumerate(zip(al_masses, pu_masses)):
        tot = a_m + p_m
        ax_b.text(i, tot + 0.16, f"{tot:.2f} kg", ha="center", va="bottom", fontsize=8.0, fontweight="bold", color="#1E293B")
    ax_b.set_xticks(x)
    ax_b.set_xticklabels(link_labels)
    ax_b.set_ylabel("Khối lượng (kg)")
    ax_b.set_ylim(0, 8.8)
    ax_b.set_title("(b) Phân bố khối lượng CAD thực tế (Tổng = 17.9933 kg, 29 chi tiết)", loc="left", color=PALETTE["navy"])
    ax_b.legend(loc="upper right", frameon=True, framealpha=0.92)

    # ---- Panel C: So sánh độ cứng xoắn thành phần 6 khớp (thang log) ----
    ax_c = fig.add_subplot(gs[1, 0])
    style_axis(ax_c)
    jnames = [j["joint"] for j in params["joints"]]
    xj = np.arange(6)
    w = 0.24
    k_gear_plot = [j["k_gearbox_datasheet_nm_rad"] if j["gear_ratio"] > 1.0 else np.nan for j in params["joints"]]
    k_em_plot = [j["k_em_output_nm_rad"] for j in params["joints"]]
    k_eff_plot = [j["k_eff_total_nm_rad"] for j in params["joints"]]

    ax_c.bar(xj - w, k_gear_plot, width=w, color=PALETTE["slate"], alpha=0.82, label=r"$K_{\mathrm{gear}}$ (Datasheet hộp số)")
    ax_c.bar(xj, k_em_plot, width=w, color=PALETTE["teal"], alpha=0.85, label=r"$K_{\mathrm{em}}\cdot N^2$ (Điện từ bước)")
    ax_c.bar(xj + w, k_eff_plot, width=w, color=PALETTE["crimson"], alpha=0.92, label=r"$K_{\mathrm{eff}}$ (Tổng nối tiếp hiệu dụng)")
    for i, kv in enumerate(k_eff_plot):
        lbl = f"{kv/1e3:.1f}k" if kv >= 1000 else f"{kv:.0f}"
        ax_c.text(i + w + 0.04, kv * 1.18, lbl, ha="center", va="bottom", fontsize=7.6, fontweight="bold", color=PALETTE["crimson"])
    ax_c.set_yscale("log")
    ax_c.set_ylim(20, 3.5e6)
    ax_c.set_xticks(xj)
    ax_c.set_xticklabels([f"{j['joint']}\n(1:{int(j['gear_ratio'])})" for j in params["joints"]])
    ax_c.set_ylabel("Độ cứng xoắn quy về trục ra (Nm/rad)")
    ax_c.set_title("(c) Độ cứng xoắn thành phần & độ cứng hiệu dụng nối tiếp 6 khớp", loc="left", color=PALETTE["navy"])
    ax_c.legend(loc="upper right", frameon=True, framealpha=0.92)
    ax_c.annotate("J6: Direct 1:1\n(không hộp số,\nchỉ còn K_em=60)", xy=(5 + w, 60.0), xytext=(4.35, 650),
                  arrowprops=dict(arrowstyle="->", color=PALETTE["crimson"], lw=1.2),
                  fontsize=7.3, color=PALETTE["crimson"], fontweight="bold", ha="center",
                  bbox=dict(boxstyle="round,pad=0.25", fc="#FEF2F2", ec=PALETTE["crimson"], lw=0.8))

    # ---- Panel D: Tỉ số lệch quán tính tải/rotor r_J = M_jj / J_arm ----
    ax_d = fig.add_subplot(gs[1, 1])
    style_axis(ax_d)
    r_write = [j["inertia_mismatch_writing"] for j in params["joints"]]
    r_max = [j["inertia_mismatch_max_reach"] for j in params["joints"]]
    ax_d.bar(xj - 0.19, r_write, width=0.35, color=PALETTE["blue"], label="Tư thế viết thư pháp (x≈409 mm)")
    ax_d.bar(xj + 0.19, r_max, width=0.35, color=PALETTE["crimson"], label="Tư thế vươn tối đa (x≈714 mm)")
    ax_d.axhline(10.0, color=PALETTE["emerald"], linestyle="--", linewidth=1.6, label="Ngưỡng khuyến nghị công nghiệp (r_J ≤ 10:1)")
    for i, (rw, rm) in enumerate(zip(r_write, r_max)):
        ax_d.text(i - 0.21, rw * 1.18, f"{rw:.1f}x", ha="center", va="bottom", fontsize=7.4, color=PALETTE["navy"], fontweight="bold")
        ax_d.text(i + 0.21, rm * 1.18, f"{rm:.1f}x", ha="center", va="bottom", fontsize=7.4, color=PALETTE["crimson"], fontweight="bold")
    ax_d.set_yscale("log")
    ax_d.set_ylim(0.05, 550)
    ax_d.set_xticks(xj)
    ax_d.set_xticklabels([f"{j['joint']}\n(N={int(j['gear_ratio'])})" for j in params["joints"]])
    ax_d.set_ylabel(r"Tỉ số lệch quán tính $r_J = M_{jj}(q) / J_{\mathrm{arm},j}$")
    ax_d.set_title(
        f"(d) Tỉ số lệch quán tính tải/rotor: J1 vượt ngưỡng {r_write[0]/10:.1f}–{r_max[0]/10:.1f} lần!",
        loc="left", color=PALETTE["navy"]
    )
    ax_d.legend(loc="upper right", frameon=True, framealpha=0.92)

    fig.suptitle(
        "MỤC 01: MÔ HÌNH KHỚP ĐÀN HỒI 2-KHỐI SPONG & THÔNG SỐ VẬT LÝ THỰC TẾ ROBOT 6-DOF (17.9933 kg)",
        fontsize=12.4, fontweight="bold", color=PALETTE["navy"], y=0.985
    )
    fig.savefig(save_path, dpi=300, bbox_inches="tight")
    plt.close(fig)


def main() -> Dict:
    params = build_physical_model_data()
    json_out = THIS_DIR / "thong_so_vat_ly_dao_dong_6dof.json"
    csv_out = THIS_DIR / "bang_thong_so_6khop.csv"
    fig_out = THIS_DIR / "fig01_mo_hinh_2_khoi_spong_va_thong_so.png"

    with open(json_out, "w", encoding="utf-8") as f:
        json.dump(params, f, ensure_ascii=False, indent=2)

    export_csv(params, csv_out)
    plot_fig01(params, fig_out)

    mv = params["model_verification"]
    print("[MỤC 01 OK] Đã xuất:")
    print(f"  - {json_out}")
    print(f"  - {csv_out}")
    print(f"  - {fig_out}")
    print(f"  - Sai số khớp hệ CAD -> DH: {mv['cad_to_dh_tcp_error_mm']} mm")
    print(f"  - Bảo toàn năng lượng Coriolis |qd^T(Mdot-2C)qd|: {mv['coriolis_passivity_residual_W']:.3e} W")
    print(f"  - Tần số riêng Home (6-DOF): {mv['home_6dof_freqs_hz']} Hz")
    print(f"  - Tần số riêng Home (12-DOF thấp): {mv['home_12dof_low6_freqs_hz']} Hz (sai lệch max M1..5 = {mv['max_diff_mode1_to_5_pct']}%)")
    return params


if __name__ == "__main__":
    main()
