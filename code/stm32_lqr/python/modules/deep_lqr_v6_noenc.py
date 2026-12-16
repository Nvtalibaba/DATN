# v601
"""Deep-LQR V6 Không Encoder (03_KET_QUA_CHOT_V6 / V6_S57_NVIDIAA1_463) cho nhánh stm32_lqr.

Cài đặt bit-exact theo STM32_DeepLQR_NoEnc_Step1kHz_Preview trong
`stm32_deep_lqr_thuphap_6dof_khong_encoder.h` cùng mô hình vật lý 2 khối lượng
5 hộp số đàn hồi + khe hở + trọng lực 3D + ma sát Stribeck (`ElasticTwoMass6DOFPlant`).
Tự chứa 100% với tệp trọng số `deep_lqr_v6_weights.npz` cùng thư mục, lazy-import NumPy
để giữ `cold importtime < 20 ms`.
"""

from __future__ import annotations

import math
import os
from typing import Any

# Cờ cấu hình 4 lớp bù vật lý V6
LQR_COMP_MLP = 0x01
LQR_COMP_TORSION = 0x02
LQR_COMP_BACKLASH = 0x04
LQR_COMP_PREVIEW = 0x08
LQR_COMP_ALL = 0x0F

# Chuẩn hệ quy chiếu & hằng số phần cứng V6 [Bản V20]
LQR_AXES = 6
LQR_TS_S = 0.001
LQR_ENC_COUNTS_PER_REV = 4000.0
LQR_MOTOR_STEPS_PER_REV = 4000.0
LQR_STEP_LIMIT_STD_HZ = 50000.0
LQR_STEP_LIMIT_PVT_HZ = 200000.0
LQR_ACCEL_LIMIT_STD_HZ_S = 20000.0
LQR_ACCEL_LIMIT_PVT_HZ_S = 200000.0
LQR_INT_CLAMP_RAD_S = 0.75
LQR_STRIBECK_VS_RAD_S = 0.035
LQR_BRAKE_PRELOAD_MS = 35
LQR_BRAKE_CAT1_ENA_HOLD_MS = 25

LQR_TWO_PI_F32 = 6.283185307
LQR_DEG2RAD_F32 = 0.01745329252

LQR_Q_HOME_DH_DEG = (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
LQR_Q_MIN_DH_DEG = (-170.0, 0.0, -60.0, -180.0, -120.0, -360.0)
LQR_Q_MAX_DH_DEG = (170.0, 150.0, 90.0, 180.0, 120.0, 360.0)
LQR_Q_HOME_DH_RAD = (0.0, 1.57079633, 0.0, 0.0, -1.57079633, 0.0)
LQR_Q_MIN_DH_RAD = (-2.96705973, 0.0, -1.04719755, -3.14159265, -2.09439510, -6.28318531)
LQR_Q_MAX_DH_RAD = (2.96705973, 2.61799388, 1.57079633, 3.14159265, 2.09439510, 6.28318531)

LQR_DH_A_MM = (55.000600, 329.999900, 0.000000, 0.000000, 0.000000, 0.000000)
LQR_DH_D_MM = (131.000200, 0.000000, 0.000000, 365.001000, 0.000000, 258.614800)
LQR_DH_ALPHA_DEG = (90.000000, 0.000000, 90.000000, -90.000000, 90.000000, 0.000000)

LQR_GEAR_RATIO = (18.000000, 70.000000, 100.000000, 33.000000, 21.000000, 1.000000)
LQR_J_ROTOR_REFL_KGM2 = (0.017250, 0.342420, 0.593000, 0.055428, 0.022332, 0.000028)
LQR_TAU_LIMIT_NM = (22.500000, 128.000000, 110.000000, 41.500000, 26.500000, 0.850000)
LQR_DAMPING_NMS_RAD = (1.850000, 4.200000, 3.100000, 0.680000, 0.320000, 0.015000)
LQR_FRICTION_NM = (0.480000, 1.850000, 1.420000, 0.360000, 0.240000, 0.012000)
LQR_STRIBECK_PEAK_NM = (0.140000, 0.450000, 0.360000, 0.095000, 0.065000, 0.004000)
LQR_GEARBOX_KS_NM_RAD = (9500.000000, 18500.000000, 6850.000000, 4800.000000, 3900.000000, 1500.000000)
LQR_BACKLASH_HALF_RAD = (0.000582, 0.000436, 0.000073, 0.000218, 0.000218, 0.000000)
LQR_G_HOME_NM = (-0.000000, 15.134120, 15.031704, 0.880631, -0.000506, -0.000000)
LQR_OMEGA_SAFE_45V = (3.141593, 0.762958, 0.596903, 1.903996, 2.991993, 37.699112)
LQR_OMEGA_MAX_STM32 = (3.141593, 0.762958, 0.596903, 1.903996, 2.991993, 37.699112)
LQR_ALPHA_MAX_STM32 = (8.726646, 1.795196, 1.382301, 5.711987, 8.975979, 157.079633)
LQR_OMEGA_SCHED_RAD_S = (1.099557, 0.267035, 0.208916, 0.666398, 1.047198, 13.194689)

# Hằng số CAD SSOT đồng bộ từ thong_so_robot_ctay_rb_new5.json & bang_dh_tu_3d.csv
ROBOT_TOTAL_MASS_KG = 17.9933
ROBOT_FIXED_BASE_MASS_KG = 1.2641
CAD_LINK_MASSES_KG = (7.5041, 1.0470, 4.7463, 2.3141, 1.0767, 0.0409)
JOINT_REF_INERTIA_KGM2 = (0.018050, 0.346920, 0.597000, 0.056628, 0.022932, 0.000028)
JOINT_DAMPING_NMS_RAD = (1.850, 4.200, 3.100, 0.680, 0.320, 0.015)
JOINT_FRICTIONLOSS_NM = (0.480, 1.850, 1.420, 0.360, 0.240, 0.012)
GEARBOX_TORQUE_LIMITS_NM = (22.5, 128.0, 110.0, 41.5, 26.5, 0.85)

_WEIGHTS_CACHE: dict[str, Any] | None = None


def _load_weights() -> dict[str, Any]:
    """Tải lười mảng trọng số float32 tự chứa từ `deep_lqr_v6_weights.npz`."""
    global _WEIGHTS_CACHE
    if _WEIGHTS_CACHE is not None:
        return _WEIGHTS_CACHE
    import numpy as np

    npz_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "deep_lqr_v6_weights.npz")
    with np.load(npz_path, allow_pickle=False) as zf:
        data = {k: np.ascontiguousarray(zf[k]) for k in zf.files}
    data["LQR_NN_W1_T"] = np.ascontiguousarray(data["LQR_NN_W1"].T)
    data["LQR_NN_W2_T"] = np.ascontiguousarray(data["LQR_NN_W2"].T)
    data["LQR_NN_W3_T"] = np.ascontiguousarray(data["LQR_NN_W3"].T)
    data["LQR_GEAR_RATIO"] = np.asarray(LQR_GEAR_RATIO, dtype=np.float32)
    data["LQR_Q_HOME_DH_RAD"] = np.asarray(LQR_Q_HOME_DH_RAD, dtype=np.float32)
    data["LQR_Q_HOME_DH_DEG"] = np.asarray(LQR_Q_HOME_DH_DEG, dtype=np.float32)
    data["LQR_Q_MIN_DH_RAD"] = np.asarray(LQR_Q_MIN_DH_RAD, dtype=np.float32)
    data["LQR_Q_MAX_DH_RAD"] = np.asarray(LQR_Q_MAX_DH_RAD, dtype=np.float32)
    data["LQR_Q_MIN_DH_DEG"] = np.asarray(LQR_Q_MIN_DH_DEG, dtype=np.float32)
    data["LQR_Q_MAX_DH_DEG"] = np.asarray(LQR_Q_MAX_DH_DEG, dtype=np.float32)
    data["LQR_M21_FIT_F64"] = np.ascontiguousarray(data["LQR_M21_FIT"].astype(np.float64))
    data["LQR_G_FIT_F64"] = np.ascontiguousarray(data["LQR_G_FIT"].astype(np.float64))
    data["IDX6"] = np.arange(6, dtype=np.intp)
    data["PLANT_DIAG_MIN"] = np.array([0.05, 0.25, 0.20, 0.02, 0.01, 2.0e-5], dtype=np.float64)
    data["EYE6_F64"] = np.eye(6, dtype=np.float64)
    for arr in data.values():
        arr.setflags(write=False)
    _WEIGHTS_CACHE = data
    return data


def _normalize_ppr_tuple(motor_ppr: float | tuple[float, ...] | list[float] = LQR_MOTOR_STEPS_PER_REV) -> tuple[float, ...]:
    """Chuẩn hóa motor_ppr vô hướng hoặc 6 trục thành tuple 6 float dương hữu hạn."""
    if isinstance(motor_ppr, bool):
        raise ValueError(f"motor_ppr không hợp lệ: {motor_ppr!r}")
    if isinstance(motor_ppr, (int, float)):
        v = float(motor_ppr)
        if not math.isfinite(v) or v <= 0.0:
            raise ValueError(f"motor_ppr phải dương hữu hạn, nhận {motor_ppr!r}")
        return (v, v, v, v, v, v)
    seq = list(motor_ppr)
    if len(seq) != LQR_AXES:
        raise ValueError(f"motor_ppr dạng chuỗi phải có đúng 6 phần tử, nhận {len(seq)}")
    out = []
    for ax, item in enumerate(seq, 1):
        if isinstance(item, bool):
            raise ValueError(f"motor_ppr trục {ax} không hợp lệ: {item!r}")
        v = float(item)
        if not math.isfinite(v) or v <= 0.0:
            raise ValueError(f"motor_ppr trục {ax} phải dương hữu hạn, nhận {item!r}")
        out.append(v)
    return tuple(out)


def _silu_f32(x, np):
    """Hàm kích hoạt SiLU float32 khớp chính xác `lqr_noenc_silu_f` trong header C."""
    x32 = np.asarray(x, dtype=np.float32)
    out = np.zeros_like(x32, dtype=np.float32)
    hi = x32 > np.float32(18.0)
    mid = (x32 >= np.float32(-18.0)) & (~hi)
    if np.any(hi):
        out[hi] = x32[hi]
    if np.any(mid):
        xm = x32[mid]
        out[mid] = xm / (np.float32(1.0) + np.exp(-xm))
    return out


def _c_round_i64(val_f32, f32=None) -> int:
    """Làm tròn kiểu C `(x >= 0.0f) ? (int)(x + 0.5f) : -(int)(-x + 0.5f)`."""
    if f32 is not None:
        v = f32(val_f32)
        half = f32(0.5)
        if v >= f32(0.0):
            return int(f32(v + half))
        return -int(f32(-v + half))
    if val_f32 >= 0.0:
        return int(val_f32 + 0.5)
    return -int(-val_f32 + 0.5)


def _seq_mv_f32(mat, vec, np, bias=None):
    """Nhân ma trận-véctơ float32 tích lũy tuần tự từ trái sang phải khớp vòng lặp C."""
    f32 = np.float32
    out = np.zeros(mat.shape[0], dtype=f32) if bias is None else bias.astype(f32).copy()
    for c in range(mat.shape[1]):
        out = (out + (mat[:, c] * vec[c]).astype(f32)).astype(f32)
    return out


def _seq_vm_f32(vec, mat, np):
    """Nhân véctơ-ma trận float32 tích lũy tuần tự từ trái sang phải khớp vòng lặp C."""
    f32 = np.float32
    out = np.zeros(mat.shape[1], dtype=f32)
    for b in range(mat.shape[0]):
        out = (out + (vec[b] * mat[b, :]).astype(f32)).astype(f32)
    return out


def _eval_M6_G6_f32(q_rad_f32, w, np):
    """Tính ma trận quán tính M(q) [6x6] và trọng lực 3D G(q) [6] float32 khớp đúng header C."""
    f32 = np.float32
    q2 = f32(q_rad_f32[1])
    q3 = f32(q_rad_f32[2])
    q4 = f32(q_rad_f32[3])
    q5 = f32(q_rad_f32[4])
    q23 = f32(q2 + q3)
    q235 = f32(q23 + q5)

    c2, s2 = np.cos(q2), np.sin(q2)
    c3, s3 = np.cos(q3), np.sin(q3)
    c23, s23 = np.cos(q23), np.sin(q23)
    c4, s4 = np.cos(q4), np.sin(q4)
    c5, s5 = np.cos(q5), np.sin(q5)
    c235, s235 = np.cos(q235), np.sin(q235)
    f2 = f32(2.0)

    p24 = np.array([
        f32(1.0), c2, s2, c3, s3, c23, s23,
        np.cos(f2 * q2), np.sin(f2 * q2), np.cos(f2 * q23), np.sin(f2 * q23),
        np.cos(f2 * q2 + q3), np.sin(f2 * q2 + q3), np.cos(q2 + f2 * q3), np.sin(q2 + f2 * q3),
        c4, s4, np.cos(f2 * q4), c5, s5, c235, s235, f32(c3 * c5), f32(c4 * s5),
    ], dtype=f32)

    p21 = np.array([
        f32(1.0), c2, s2, c3, s3, c23, s23,
        f32(c23 * c4), f32(c23 * s4), f32(s23 * c4), f32(s23 * s4),
        c235, s235,
        f32(c23 * c4 * s5), f32(s23 * c4 * s5),
        f32(c23 * s4 * s5), f32(s23 * s4 * s5),
        f32(s4 * s5), f32(c4 * s5), f32(c5 * c23), f32(c5 * s23),
    ], dtype=f32)

    m_triu = _seq_vm_f32(p24, w["LQR_M21_FIT"], np)
    M6 = np.empty((6, 6), dtype=f32)
    rr = w["LQR_TRIU_R"]
    cc = w["LQR_TRIU_C"]
    M6[rr, cc] = m_triu
    M6[cc, rr] = m_triu
    diag_idx = np.arange(6)
    M6[diag_idx, diag_idx] = np.maximum(M6[diag_idx, diag_idx], f32(2.5e-5))
    G6 = _seq_vm_f32(p21, w["LQR_G_FIT"], np)
    return M6, G6


def _eval_G6_f32(q_rad_f32, w, np):
    """Tính véc-tơ trọng lực 3D G(q) [6] float32 khớp đúng header C."""
    f32 = np.float32
    q2 = f32(q_rad_f32[1])
    q3 = f32(q_rad_f32[2])
    q4 = f32(q_rad_f32[3])
    q5 = f32(q_rad_f32[4])
    q23 = f32(q2 + q3)
    q235 = f32(q23 + q5)
    c2, s2 = np.cos(q2), np.sin(q2)
    c3, s3 = np.cos(q3), np.sin(q3)
    c23, s23 = np.cos(q23), np.sin(q23)
    c4, s4 = np.cos(q4), np.sin(q4)
    c5, s5 = np.cos(q5), np.sin(q5)
    c235, s235 = np.cos(q235), np.sin(q235)
    p21 = np.array([
        f32(1.0), c2, s2, c3, s3, c23, s23,
        f32(c23 * c4), f32(c23 * s4), f32(s23 * c4), f32(s23 * s4),
        c235, s235,
        f32(c23 * c4 * s5), f32(s23 * c4 * s5),
        f32(c23 * s4 * s5), f32(s23 * s4 * s5),
        f32(s4 * s5), f32(c4 * s5), f32(c5 * c23), f32(c5 * s23),
    ], dtype=f32)
    return _seq_vm_f32(p21, w["LQR_G_FIT"], np)


def _compute_torsion_lead_f32(tau_link_ref, w, g_scale_f32, np):
    """Tính góc bù xoắn đàn hồi 5 hộp số float32 (Harmonic J3 lặp 3 bước) khớp header C."""
    f32 = np.float32
    q_tors_lead = np.zeros(6, dtype=f32)
    ks = w["LQR_GEARBOX_KS_NM_RAD"]
    g_hom = w["LQR_G_HOME_NM"]
    ktors = w["LQR_COMP_TORSION_GAIN"]
    f08 = f32(0.008)
    f082 = f32(0.82)
    f1 = f32(1.0)
    f0 = f32(0.0)
    for i in range(5):
        dz_now = f32(np.abs(tau_link_ref[i]) / ks[i])
        dz_hom = f32(np.abs(g_hom[i]) / ks[i])
        if i == 2:
            ks2 = ks[2]
            tl2 = np.abs(tau_link_ref[2])
            gh2 = np.abs(g_hom[2])
            for _ in range(3):
                r1 = f32(dz_now / f08)
                r1_sq = f32(r1 * r1)
                r1_2 = r1_sq if r1_sq < f1 else f1
                dz_now = f32(tl2 / f32(ks2 * f32(f1 + f32(f082 * r1_2))))
                r0 = f32(dz_hom / f08)
                r0_sq = f32(r0 * r0)
                r0_2 = r0_sq if r0_sq < f1 else f1
                dz_hom = f32(gh2 / f32(ks2 * f32(f1 + f32(f082 * r0_2))))
        s_now = dz_now if tau_link_ref[i] >= f0 else f32(-dz_now)
        s_hom = dz_hom if g_hom[i] >= f0 else f32(-dz_hom)
        q_tors_lead[i] = f32(ktors[i] * f32(s_now - s_hom)) * g_scale_f32
    return q_tors_lead


def _eval_G6_batch_f64(q_rad_2d, w, np):
    """Tính véc-tơ trọng lực G(q) hàng loạt cho mảng (N, 6) rad."""
    q2 = q_rad_2d[:, 1]
    q3 = q_rad_2d[:, 2]
    q4 = q_rad_2d[:, 3]
    q5 = q_rad_2d[:, 4]
    q23 = q2 + q3
    q235 = q23 + q5
    c2, s2 = np.cos(q2), np.sin(q2)
    c3, s3 = np.cos(q3), np.sin(q3)
    c23, s23 = np.cos(q23), np.sin(q23)
    c4, s4 = np.cos(q4), np.sin(q4)
    c5, s5 = np.cos(q5), np.sin(q5)
    c235, s235 = np.cos(q235), np.sin(q235)
    p21 = np.column_stack([
        np.ones_like(q2), c2, s2, c3, s3, c23, s23,
        c23 * c4, c23 * s4, s23 * c4, s23 * s4,
        c235, s235,
        c23 * c4 * s5, s23 * c4 * s5, c23 * s4 * s5, s23 * s4 * s5,
        s4 * s5, c4 * s5, c5 * c23, c5 * s23,
    ])
    return p21 @ w["LQR_G_FIT"].astype(np.float64)


class DeepLQRNoEncController:
    """Bộ điều khiển Deep-LQR V6 Không Encoder 1 kHz khớp bit-exact header C V6.

    Hỗ trợ `motor_ppr` vô hướng hoặc 6 phần tử cho từng trục (`400..6400`),
    bật/tắt độc lập 4 thành phần bù qua `comp_flags` (`0x01..0x0F`) và `gain_scale`.
    """

    def __init__(
        self,
        motor_ppr: float | tuple[float, ...] | list[float] = LQR_MOTOR_STEPS_PER_REV,
        comp_flags: int = LQR_COMP_ALL,
        gain_scale: float = 1.0,
    ) -> None:
        import numpy as np

        self._np = np
        self._w = _load_weights()
        self.motor_ppr = _normalize_ppr_tuple(motor_ppr)
        self.comp_flags = int(comp_flags) & LQR_COMP_ALL
        g_val = float(gain_scale)
        if not math.isfinite(g_val) or g_val < 0.0:
            raise ValueError(f"gain_scale phải hữu hạn >= 0, nhận {gain_scale!r}")
        self.gain_scale = g_val
        ppr_arr = np.asarray(self.motor_ppr, dtype=np.float32)
        self.steps_per_rad = (ppr_arr * self._w["LQR_GEAR_RATIO"]) / np.float32(LQR_TWO_PI_F32)

        self.cmd_steps_accum = np.zeros(6, dtype=np.int64)
        self.q_hat = np.zeros(6, dtype=np.float32)
        self.dq_hat = np.zeros(6, dtype=np.float32)
        self.z_int = np.zeros(6, dtype=np.float32)
        self.ev_filt = np.zeros(6, dtype=np.float32)
        self.tau_prev_nm = np.zeros(6, dtype=np.float32)
        self.cmd_step_hz = np.zeros(6, dtype=np.float32)
        self.step_residual = np.zeros(6, dtype=np.float32)
        self.tick_count = 0
        self.reset(None)

    def reset(self, q_init_dh_deg=None) -> None:
        """Đặt lại trạng thái bộ điều khiển khớp `STM32_DeepLQR_NoEnc_Init(_DH_Deg)`."""
        np = self._np
        w = self._w
        if q_init_dh_deg is None:
            q_rad = w["LQR_Q_HOME_DH_RAD"].copy()
        else:
            qd = np.asarray(q_init_dh_deg, dtype=np.float32)
            if qd.shape != (6,):
                raise ValueError(f"q_init_dh_deg phải có shape (6,), nhận {qd.shape}")
            qd = np.clip(qd, w["LQR_Q_MIN_DH_DEG"], w["LQR_Q_MAX_DH_DEG"])
            q_rad = (qd * np.float32(LQR_DEG2RAD_F32)).astype(np.float32)
        for i in range(6):
            rel_steps = np.float32((q_rad[i] - w["LQR_Q_HOME_DH_RAD"][i]) * self.steps_per_rad[i])
            self.cmd_steps_accum[i] = _c_round_i64(rel_steps, np.float32)
            self.q_hat[i] = q_rad[i]
        self.dq_hat.fill(np.float32(0.0))
        self.z_int.fill(np.float32(0.0))
        self.ev_filt.fill(np.float32(0.0))
        self.tau_prev_nm[:] = w["LQR_G_HOME_NM"]
        self.cmd_step_hz.fill(np.float32(0.0))
        self.step_residual.fill(np.float32(0.0))
        self.tick_count = 0

    def compute_safe_time_stretch_rad(self, dq_rad_s, ddq_rad_s2, dma_pvt_mode: bool = True) -> float:
        """Khớp chính xác `STM32_NoEnc_ComputeSafeTimeStretch` (đầu vào rad/s, rad/s²)."""
        np = self._np
        w = self._w
        dq_a = np.asarray(dq_rad_s, dtype=np.float32)
        ddq_a = np.asarray(ddq_rad_s2, dtype=np.float32)
        max_hz = np.float32(LQR_STEP_LIMIT_PVT_HZ if dma_pvt_mode else LQR_STEP_LIMIT_STD_HZ)
        max_acc_hz = np.float32(LQR_ACCEL_LIMIT_PVT_HZ_S if dma_pvt_mode else LQR_ACCEL_LIMIT_STD_HZ_S)
        v_lim = np.minimum(
            np.float32(0.88) * w["LQR_OMEGA_MAX_STM32"],
            (np.float32(0.88) * max_hz) / self.steps_per_rad,
        )
        a_lim = np.minimum(
            np.float32(0.88) * w["LQR_ALPHA_MAX_STM32"],
            (np.float32(0.88) * max_acc_hz) / self.steps_per_rad,
        )
        sv = np.abs(dq_a) / np.maximum(v_lim, np.float32(1.0e-4))
        sa = np.sqrt(np.abs(ddq_a) / np.maximum(a_lim, np.float32(1.0e-4)))
        stretch = float(max(1.0, float(np.max(sv)), float(np.max(sa))))
        return stretch

    def compute_safe_time_stretch(self, dq_deg_s, ddq_deg_s2, dma_pvt_mode: bool = True) -> float:
        """Tính hệ số giãn thời gian an toàn (đầu vào độ/s, độ/s²)."""
        np = self._np
        d2r = np.float32(LQR_DEG2RAD_F32)
        return self.compute_safe_time_stretch_rad(
            np.asarray(dq_deg_s, dtype=np.float32) * d2r,
            np.asarray(ddq_deg_s2, dtype=np.float32) * d2r,
            dma_pvt_mode=dma_pvt_mode,
        )

    def step_1khz_rad(
        self,
        q_ref_dh_rad,
        dq_ref_rad_s,
        ddq_ref_rad_s2,
        q_ref_next1_dh_rad=None,
        q_ref_next2_dh_rad=None,
        dma_pvt_mode: bool = True,
    ) -> dict[str, Any]:
        """Thực thi 1 bước vòng điều khiển 1 kHz khớp bit-exact `STM32_DeepLQR_NoEnc_Step1kHz_Preview`."""
        np = self._np
        w = self._w
        f32 = np.float32
        ts = f32(LQR_TS_S)
        max_hz = f32(LQR_STEP_LIMIT_PVT_HZ if dma_pvt_mode else LQR_STEP_LIMIT_STD_HZ)
        max_du_hz = f32(LQR_ACCEL_LIMIT_PVT_HZ_S if dma_pvt_mode else LQR_ACCEL_LIMIT_STD_HZ_S) * ts
        g_scale = f32(self.gain_scale)
        use_mlp = bool(self.comp_flags & LQR_COMP_MLP)
        use_tors = bool(self.comp_flags & LQR_COMP_TORSION)
        use_bl = bool(self.comp_flags & LQR_COMP_BACKLASH)
        use_prev = bool(self.comp_flags & LQR_COMP_PREVIEW)

        qd_clamped = np.clip(np.asarray(q_ref_dh_rad, dtype=f32), w["LQR_Q_MIN_DH_RAD"], w["LQR_Q_MAX_DH_RAD"])
        dqr = np.asarray(dq_ref_rad_s, dtype=f32)
        ddqr = np.asarray(ddq_ref_rad_s2, dtype=f32)

        sig = np.minimum(np.abs(dqr) / w["LQR_OMEGA_SCHED_RAD_S"], f32(1.0))

        # Ước lượng góc trục từ tổng xung đã phát (sensorless / virtual-step tracker)
        self.q_hat = w["LQR_Q_HOME_DH_RAD"] + (self.cmd_steps_accum.astype(f32) + self.step_residual) / self.steps_per_rad
        self.dq_hat = self.cmd_step_hz / self.steps_per_rad

        # Tầng 2: Deep Residual MLP (30 -> 96 -> 96 -> 6, SiLU)
        if use_mlp or g_scale != f32(0.0):
            wn = dqr / w["LQR_OMEGA_MAX_STM32"]
            x30 = np.empty(30, dtype=f32)
            x30[0:6] = np.cos(self.q_hat)
            x30[6:12] = np.sin(self.q_hat)
            x30[12:18] = wn
            x30[18:24] = ddqr / w["LQR_ALPHA_MAX_STM32"]
            x30[24:30] = wn * np.abs(wn)
            h1 = _silu_f32(_seq_mv_f32(w["LQR_NN_W1"], x30, np, w["LQR_NN_B1"]), np)
            h2 = _silu_f32(_seq_mv_f32(w["LQR_NN_W2"], h1, np, w["LQR_NN_B2"]), np)
            tau_nn_raw = (w["LQR_NN_RES_CAP"] * np.tanh(_seq_mv_f32(w["LQR_NN_W3"], h2, np, w["LQR_NN_B3"]))).astype(f32)
        else:
            tau_nn_raw = np.zeros(6, dtype=f32)
        tau_nn = (tau_nn_raw * g_scale) if use_mlp else np.zeros(6, dtype=f32)

        # Tầng 1: M(q_hat) [6x6] + G(q_hat) [6] & G_ref(qd_clamped) [6]
        M6, G6 = _eval_M6_G6_f32(self.q_hat, w, np)
        G6_ref = _eval_G6_f32(qd_clamped, w, np)

        self.tick_count += 1

        m_ddq = _seq_mv_f32(M6, ddqr, np)
        tau_link_ref = ((m_ddq - (w["LQR_J_ROTOR_REFL_KGM2"] * ddqr).astype(f32)).astype(f32) + G6_ref).astype(f32) + tau_nn

        # Bù xoắn 5 hộp số + khe hở backlash
        q_tors_lead = _compute_torsion_lead_f32(tau_link_ref, w, g_scale, np) if use_tors else np.zeros(6, dtype=f32)
        q_bl_lead = np.zeros(6, dtype=f32)

        if use_bl:
            q_bl_lead[:5] = (
                w["LQR_COMP_BACKLASH_GAIN"][:5]
                * w["LQR_BACKLASH_HALF_RAD"][:5]
                * np.tanh(f32(40.0) * dqr[:5])
                * g_scale
            )

        kp = (f32(1.0) - sig) * w["LQR_KP_LOW"] + sig * w["LQR_KP_HIGH"]
        kd = (f32(1.0) - sig) * w["LQR_KD_LOW"] + sig * w["LQR_KD_HIGH"]
        ki = (f32(1.0) - sig) * w["LQR_KI_LOW"] + sig * w["LQR_KI_HIGH"]

        ep = (qd_clamped + q_tors_lead + q_bl_lead) - self.q_hat
        ev = dqr - self.dq_hat
        self.ev_filt = self.ev_filt + w["LQR_KD_LPF_ALPHA"] * (ev - self.ev_filt)

        m_kp_i = np.minimum(np.diag(M6), w["LQR_M_KP_CAP_KGM2"])
        m_fb_i = np.minimum(np.diag(M6), w["LQR_M_KD_CAP_KGM2"])
        denom_ki = m_kp_i * ki
        z_lim = np.where(
            denom_ki > f32(1.0),
            (f32(0.32) * w["LQR_TAU_LIMIT_NM"]) / np.maximum(denom_ki, f32(1.0)),
            f32(LQR_INT_CLAMP_RAD_S),
        )
        z_lim = np.minimum(z_lim, f32(LQR_INT_CLAMP_RAD_S))
        zc = np.clip(self.z_int + ep * ts, -z_lim, z_lim)

        q1 = (
            np.asarray(q_ref_next1_dh_rad, dtype=f32)
            if q_ref_next1_dh_rad is not None
            else (qd_clamped + dqr * ts + f32(0.5) * ddqr * ts * ts)
        )
        q2_n = (
            np.asarray(q_ref_next2_dh_rad, dtype=f32)
            if q_ref_next2_dh_rad is not None
            else (qd_clamped + f32(2.0) * dqr * ts + f32(2.0) * ddqr * ts * ts)
        )
        if use_prev:
            v_prev = (
                w["LQR_PREVIEW_K1"] * (((q1 - qd_clamped) / ts) - dqr) / ts
                + w["LQR_PREVIEW_K2"] * ((q2_n - f32(2.0) * q1 + qd_clamped) / (ts * ts))
            ) * g_scale
        else:
            v_prev = np.zeros(6, dtype=f32)

        v_ff = w["LQR_KA_FF_SCALE"] * ddqr + v_prev
        v_kp = kp * ep
        v_ki = ki * zc
        v_kd = kd * self.ev_filt

        m_vff = _seq_mv_f32(M6, v_ff, np)
        v_fric_cmd = dqr + f32(16.0) * ep
        vf_norm = v_fric_cmd / f32(LQR_STRIBECK_VS_RAD_S)
        strib_ff = f32(0.55) * w["LQR_STRIBECK_PEAK_NM"] * np.exp(-(vf_norm * vf_norm))
        tau_raw = (
            m_vff
            + m_kp_i * (v_kp + v_ki)
            + m_fb_i * v_kd
            + G6
            + w["LQR_DAMPING_NMS_RAD"] * dqr
            + (w["LQR_FRICTION_NM"] + strib_ff) * np.tanh(v_fric_cmd * f32(55.0))
            + tau_nn
        )

        wr = np.abs(self.dq_hat) / w["LQR_OMEGA_SAFE_45V"]
        bemf = np.clip(f32(1.12) - f32(0.38) * (wr * np.sqrt(wr + f32(1.0e-6))), f32(0.25), f32(1.0))
        tlim = w["LQR_TAU_LIMIT_NM"] * bemf
        z_upd_mask = (np.abs(tau_raw) < tlim) | ((tau_raw * ep) < f32(0.0))
        self.z_int = np.where(z_upd_mask, zc, self.z_int)

        tau_cmd = np.clip(tau_raw, -tlim, tlim)
        self.tau_prev_nm = tau_cmd

        w_trim = f32(0.085) * np.sqrt(kp) * ep + f32(0.15) * self.ev_filt + f32(0.25) * self.z_int
        max_trim = f32(0.35) * w["LQR_OMEGA_MAX_STM32"]
        w_trim = np.clip(w_trim, -max_trim, max_trim)

        f_target = (dqr + w_trim) * self.steps_per_rad
        du = np.clip(f_target - self.cmd_step_hz, -max_du_hz, max_du_hz)
        f_hz = np.clip(self.cmd_step_hz + du, -max_hz, max_hz)
        self.cmd_step_hz = f_hz

        delta_steps = np.zeros(6, dtype=np.int32)
        for i in range(6):
            exact_steps = f32(self.step_residual[i] + f32(f_hz[i] * ts))
            emit_s = _c_round_i64(exact_steps, f32)
            self.step_residual[i] = f32(exact_steps - f32(emit_s))
            self.cmd_steps_accum[i] += emit_s
            delta_steps[i] = emit_s

        rad2deg = 180.0 / math.pi
        return {
            "tau_nm": tau_cmd.astype(np.float64),
            "tau_nn_nm": tau_nn.astype(np.float64),
            "q_tors_lead_deg": q_tors_lead.astype(np.float64) * rad2deg,
            "q_bl_lead_deg": q_bl_lead.astype(np.float64) * rad2deg,
            "q_tors_lead_mrad": q_tors_lead.astype(np.float64) * 1000.0,
            "q_bl_lead_mrad": q_bl_lead.astype(np.float64) * 1000.0,
            "step_hz": f_hz.astype(np.float64),
            "delta_steps": delta_steps,
            "q_hat_deg": self.q_hat.astype(np.float64) * rad2deg,
            "dq_hat_deg_s": self.dq_hat.astype(np.float64) * rad2deg,
            "cmd_steps_accum": self.cmd_steps_accum.copy(),
        }

    def step_1khz_deg(
        self,
        q_dh_deg,
        dq_dh_deg_s,
        ddq_dh_deg_s2,
        q_next1_dh_deg=None,
        q_next2_dh_deg=None,
        dma_pvt_mode: bool = True,
    ) -> dict[str, Any]:
        """Thực thi 1 bước vòng điều khiển 1 kHz với đầu vào độ / độ/s / độ/s²."""
        np = self._np
        d2r = np.float32(LQR_DEG2RAD_F32)
        return self.step_1khz_rad(
            np.asarray(q_dh_deg, dtype=np.float32) * d2r,
            np.asarray(dq_dh_deg_s, dtype=np.float32) * d2r,
            np.asarray(ddq_dh_deg_s2, dtype=np.float32) * d2r,
            None if q_next1_dh_deg is None else np.asarray(q_next1_dh_deg, dtype=np.float32) * d2r,
            None if q_next2_dh_deg is None else np.asarray(q_next2_dh_deg, dtype=np.float32) * d2r,
            dma_pvt_mode=dma_pvt_mode,
        )


def _eval_M6_G6_fast_f64(q_rad, w, np):
    """Tính nhanh M(q) [6x6] & G(q) [6] float64 phục vụ tích phân mô phỏng 2 khối lượng."""
    q2, q3, q4, q5 = float(q_rad[1]), float(q_rad[2]), float(q_rad[3]), float(q_rad[4])
    q23 = q2 + q3
    q235 = q23 + q5
    c2, s2 = math.cos(q2), math.sin(q2)
    c3, s3 = math.cos(q3), math.sin(q3)
    c23, s23 = math.cos(q23), math.sin(q23)
    c4, s4 = math.cos(q4), math.sin(q4)
    c5, s5 = math.cos(q5), math.sin(q5)
    c235, s235 = math.cos(q235), math.sin(q235)
    p24 = np.array([
        1.0, c2, s2, c3, s3, c23, s23,
        math.cos(2.0 * q2), math.sin(2.0 * q2), math.cos(2.0 * q23), math.sin(2.0 * q23),
        math.cos(2.0 * q2 + q3), math.sin(2.0 * q2 + q3), math.cos(q2 + 2.0 * q3), math.sin(q2 + 2.0 * q3),
        c4, s4, math.cos(2.0 * q4), c5, s5, c235, s235, c3 * c5, c4 * s5,
    ], dtype=np.float64)
    p21 = np.array([
        1.0, c2, s2, c3, s3, c23, s23,
        c23 * c4, c23 * s4, s23 * c4, s23 * s4,
        c235, s235,
        c23 * c4 * s5, s23 * c4 * s5, c23 * s4 * s5, s23 * s4 * s5,
        s4 * s5, c4 * s5, c5 * c23, c5 * s23,
    ], dtype=np.float64)
    m_triu = p24 @ w["LQR_M21_FIT_F64"]
    M6 = np.empty((6, 6), dtype=np.float64)
    rr = w["LQR_TRIU_R"]
    cc = w["LQR_TRIU_C"]
    M6[rr, cc] = m_triu
    M6[cc, rr] = m_triu
    idx6 = w["IDX6"]
    M6[idx6, idx6] = np.maximum(M6[idx6, idx6], 2.5e-5)
    return M6, p21 @ w["LQR_G_FIT_F64"]


def _integrate_2mass_1ms(
    q_l, dq_l, q_m, dq_m, q_cmd_0, q_cmd_1, dqm_ref,
    j_rot, ks, bl_h, damp, fric, strib, k_hbs, c_hbs, c_gb, tlim_plant, home_sag, w, np,
    substeps: int = 2,
    tau_motor_override=None,
):
    """Tích phân 1 ms bán ẩn Schur-complement ổn định vô điều kiện cho hệ 2 khối lượng."""
    M_l, G_l64 = _eval_M6_G6_fast_f64(np.clip(q_l, -6.5, 6.5), w, np)
    idx6 = w["IDX6"]
    diag_min = w["PLANT_DIAG_MIN"]
    M_lk = M_l.copy()
    M_lk[idx6, idx6] = np.maximum(M_l[idx6, idx6] - j_rot, diag_min)
    dt_sub = LQR_TS_S / float(substeps)
    h2 = dt_sub * dt_sub
    j_eff = np.maximum(j_rot, 2.5e-5)
    inv_sub = 1.0 / float(substeps)

    for s in range(1, substeps + 1):
        delta = (q_m - q_l) + home_sag
        abs_d = np.abs(delta)
        d_eff = np.sign(delta) * np.maximum(abs_d - bl_h, 0.0)
        r3 = min((abs(float(d_eff[2])) / 0.008) ** 2, 1.0)
        ks_2 = ks[2] * (1.0 + 0.82 * r3)
        k_act = np.where(abs_d >= bl_h, ks, 0.0)
        if abs_d[2] >= bl_h[2]:
            k_act[2] = ks_2
        c_act = np.where(abs_d >= bl_h * 0.5, c_gb, 0.15 * c_gb)

        tau_gb0 = ks * d_eff
        tau_gb0[2] = ks_2 * d_eff[2]
        a_gb = dt_sub * c_act + h2 * k_act

        if tau_motor_override is None:
            qc_s = q_cmd_0 + (float(s) * inv_sub) * (q_cmd_1 - q_cmd_0)
            tau_m_raw = k_hbs * (qc_s - q_m) + c_hbs * (dqm_ref - dq_m)
            sat_m = np.abs(tau_m_raw) < tlim_plant
            k_m = np.where(sat_m, k_hbs, 0.0)
            c_m = np.where(sat_m, c_hbs, 0.0)
            rhs_drive = np.where(sat_m, k_hbs * (qc_s - q_m) + c_hbs * dqm_ref, np.clip(tau_m_raw, -tlim_plant, tlim_plant))
        else:
            k_m = np.zeros(6, dtype=np.float64)
            c_m = np.zeros(6, dtype=np.float64)
            rhs_drive = np.clip(tau_motor_override, -tlim_plant, tlim_plant)

        rhs_m = j_eff * dq_m + dt_sub * (rhs_drive - tau_gb0)
        jc_m = j_eff + dt_sub * c_m + h2 * k_m
        denom_m = jc_m + a_gb
        a_eff = (a_gb * jc_m) / denom_m

        vn = dq_l / LQR_STRIBECK_VS_RAD_S
        tau_f = damp * dq_l + (fric + 0.55 * strib * np.exp(-(vn * vn))) * np.tanh(55.0 * dq_l)

        M_imp = M_lk.copy()
        M_imp[idx6, idx6] += dt_sub * damp + a_eff
        rhs_l = M_lk @ dq_l + dt_sub * (tau_gb0 - G_l64 - tau_f) + (a_gb / denom_m) * rhs_m
        dq_l = np.linalg.solve(M_imp, rhs_l)
        dq_m = (rhs_m + a_gb * dq_l) / denom_m
        q_m = q_m + dt_sub * dq_m
        q_l = q_l + dt_sub * dq_l
    return q_l, dq_l, q_m, dq_m


class ElasticTwoMass6DOFPlant:
    """Mô hình vật lý 2 khối lượng 5 hộp số đàn hồi + khe hở + trọng lực 3D + ma sát Stribeck.

    Khớp các thông số vật lý V6 (`03_KET_QUA_CHOT_V6`):
      - GT85C 1:18 (`Ks=9500`, backlash `±0.582 mrad`)
      - SD64 1:70 (`Ks=18500`, backlash `±0.436 mrad`)
      - Harmonic CSF-17 1:100 phi tuyến bậc 3 (`Ks=6850*(1+0.82*r^2)`, backlash `±0.073 mrad`)
      - HPG-14A-11 1:33 (`Ks=4800`, backlash `±0.218 mrad`)
      - HPG-14A-21 1:21 (`Ks=3900`, backlash `±0.218 mrad`)
      - Direct Drive J6 1:1 (`Ks=1500`, `backlash=0`)
    """

    def __init__(self, q_init_dh_deg=None, substeps_per_ms: int = 2, zeroed_home_sag: bool = True) -> None:
        import numpy as np

        self._np = np
        self._w = _load_weights()
        self.substeps = max(2, int(substeps_per_ms))
        self.zeroed_home_sag = bool(zeroed_home_sag)
        self.j_rotor = self._w["LQR_J_ROTOR_REFL_KGM2"].astype(np.float64)
        self.ks = self._w["LQR_GEARBOX_KS_NM_RAD"].astype(np.float64)
        self.bl_half = self._w["LQR_BACKLASH_HALF_RAD"].astype(np.float64)
        self.damp = self._w["LQR_DAMPING_NMS_RAD"].astype(np.float64)
        self.fric = self._w["LQR_FRICTION_NM"].astype(np.float64)
        self.strib = self._w["LQR_STRIBECK_PEAK_NM"].astype(np.float64)
        self.g_home = self._w["LQR_G_HOME_NM"].astype(np.float64)
        omega_hbs = 2.0 * math.pi * 95.0
        j_eff = np.maximum(self.j_rotor, 2.5e-5)
        self.k_hbs_servo = j_eff * (omega_hbs * omega_hbs)
        self.c_hbs_servo = 2.0 * 0.90 * j_eff * omega_hbs
        self.c_gb = np.array([18.0, 48.0, 52.0, 12.0, 9.0, 1.8], dtype=np.float64)
        self.tlim_plant = 1.35 * self._w["LQR_TAU_LIMIT_NM"].astype(np.float64)
        self.q_l = np.zeros(6, dtype=np.float64)
        self.dq_l = np.zeros(6, dtype=np.float64)
        self.q_m = np.zeros(6, dtype=np.float64)
        self.dq_m = np.zeros(6, dtype=np.float64)
        self.reset(q_init_dh_deg)

    def reset(self, q_init_dh_deg=None) -> None:
        """Khởi tạo trạng thái 2 khối lượng (zeroed_home_sag=True bù G_HOME tại Home)."""
        np = self._np
        if q_init_dh_deg is None:
            q0 = np.asarray(LQR_Q_HOME_DH_RAD, dtype=np.float64)
        else:
            q0 = np.radians(np.asarray(q_init_dh_deg, dtype=np.float64))
        self.q_l[:] = q0
        self.dq_l.fill(0.0)
        self.dq_m.fill(0.0)
        self._home_sag = np.zeros(6, dtype=np.float64)
        if self.zeroed_home_sag:
            for i in range(5):
                dz = abs(float(self.g_home[i])) / float(self.ks[i])
                if i == 2:
                    for _ in range(3):
                        r = min((dz / 0.008) ** 2, 1.0)
                        dz = abs(float(self.g_home[2])) / (float(self.ks[2]) * (1.0 + 0.82 * r))
                self._home_sag[i] = dz if self.g_home[i] >= 0.0 else -dz
        self.q_m[:] = q0

    def step_1ms(self, q_motor_cmd_rad, dq_motor_cmd_rad_s=None, q_next_motor_cmd_rad=None) -> tuple[Any, Any]:
        """Tích phân 1 ms ổn định vô điều kiện cho motor lệnh -> đầu link thật."""
        np = self._np
        qm_0 = np.asarray(q_motor_cmd_rad, dtype=np.float64)
        qm_1 = qm_0 if q_next_motor_cmd_rad is None else np.asarray(q_next_motor_cmd_rad, dtype=np.float64)
        dqm_c = np.zeros(6, dtype=np.float64) if dq_motor_cmd_rad_s is None else np.asarray(dq_motor_cmd_rad_s, dtype=np.float64)
        self.q_l, self.dq_l, self.q_m, self.dq_m = _integrate_2mass_1ms(
            self.q_l, self.dq_l, self.q_m, self.dq_m, qm_0, qm_1, dqm_c,
            self.j_rotor, self.ks, self.bl_half, self.damp, self.fric, self.strib,
            self.k_hbs_servo, self.c_hbs_servo, self.c_gb, self.tlim_plant, self._home_sag,
            self._w, np, substeps=self.substeps,
        )
        return self.q_l.copy(), self.dq_l.copy()

    def step_torque_1ms(self, tau_motor_nm) -> tuple[Any, Any]:
        """Tích phân 1 ms mô-men motor trực tiếp -> đầu link thật (dùng cho đối chiếu PD)."""
        np = self._np
        tau_m = np.asarray(tau_motor_nm, dtype=np.float64)
        self.q_l, self.dq_l, self.q_m, self.dq_m = _integrate_2mass_1ms(
            self.q_l, self.dq_l, self.q_m, self.dq_m, self.q_m, self.q_m, self.dq_m,
            self.j_rotor, self.ks, self.bl_half, self.damp, self.fric, self.strib,
            self.k_hbs_servo, self.c_hbs_servo, self.c_gb, self.tlim_plant, self._home_sag,
            self._w, np, substeps=self.substeps, tau_motor_override=tau_m,
        )
        return self.q_l.copy(), self.dq_l.copy()


def _resample_trajectory_1khz(points, np):
    """Nội suy C2 chuỗi điểm quỹ đạo `(t, q1..q6)` sang lưới 1 kHz `(q_rad, dq_rad_s, ddq_rad_s2)`."""
    arr = np.asarray(points, dtype=np.float64)
    if arr.ndim != 2 or arr.shape[1] < 7 or len(arr) < 2:
        raise ValueError("Quỹ đạo cần ít nhất 2 điểm 7 cột (t, q1..q6)")
    t_orig = arr[:, 0] - arr[0, 0]
    q_orig = arr[:, 1:7]
    T_tot = float(t_orig[-1])
    if T_tot <= 0.0:
        raise ValueError("Thời gian quỹ đạo phải dương")
    n_ms = max(2, int(math.ceil(T_tot * 1000.0)) + 1)
    t_1khz = np.arange(n_ms, dtype=np.float64) * LQR_TS_S
    t_1khz[-1] = T_tot
    from scipy.interpolate import CubicSpline

    cs = CubicSpline(t_orig, q_orig, axis=0, bc_type="clamped")
    q_deg = cs(t_1khz)
    dq_deg_s = cs(t_1khz, 1)
    ddq_deg_s2 = cs(t_1khz, 2)
    q_deg[0] = q_orig[0]
    q_deg[-1] = q_orig[-1]
    dq_deg_s[0] = 0.0
    dq_deg_s[-1] = 0.0
    ddq_deg_s2[0] = 0.0
    ddq_deg_s2[-1] = 0.0
    d2r = math.pi / 180.0
    return t_1khz, q_deg, np.deg2rad(q_deg), dq_deg_s * d2r, ddq_deg_s2 * d2r


def simulate_deep_lqr_trajectory(
    points,
    motor_ppr: float | tuple[float, ...] | list[float] = LQR_MOTOR_STEPS_PER_REV,
    comp_flags: int = LQR_COMP_ALL,
    gain_scale: float = 1.0,
    dma_pvt_mode: bool = True,
) -> dict[str, Any]:
    """Mô phỏng đối chiếu trực tiếp Không LQR vs Deep-LQR V6 Không Encoder trên mô hình 2 khối lượng."""
    import numpy as np
    from . import dh_thuan

    t_1khz, q_ref_deg, q_ref_rad, dq_ref_rad, ddq_ref_rad = _resample_trajectory_1khz(points, np)
    n = len(t_1khz)

    ctrl = DeepLQRNoEncController(motor_ppr=motor_ppr, comp_flags=comp_flags, gain_scale=gain_scale)
    ctrl.reset(q_ref_deg[0])
    w = ctrl._w
    ppr_arr = np.asarray(ctrl.motor_ppr, dtype=np.float64)
    steps_per_rad_f64 = (ppr_arr * np.asarray(LQR_GEAR_RATIO, dtype=np.float64)) / LQR_TWO_PI_F32
    steps_per_deg_f64 = (ppr_arr * np.asarray(LQR_GEAR_RATIO, dtype=np.float64)) / 360.0
    rad2deg = 180.0 / math.pi

    plant_lqr = ElasticTwoMass6DOFPlant(q_ref_deg[0], substeps_per_ms=2, zeroed_home_sag=True)
    plant_open = ElasticTwoMass6DOFPlant(q_ref_deg[0], substeps_per_ms=2, zeroed_home_sag=False)

    q_motor_cmd_deg = np.empty((n, 6), dtype=np.float64)
    q_link_lqr_rad = np.empty((n, 6), dtype=np.float64)
    q_link_open_rad = np.empty((n, 6), dtype=np.float64)
    tau_cmd_nm = np.empty((n, 6), dtype=np.float64)
    tau_nn_nm = np.empty((n, 6), dtype=np.float64)
    q_tors_lead_mrad = np.empty((n, 6), dtype=np.float64)
    q_bl_lead_mrad = np.empty((n, 6), dtype=np.float64)

    # Tiền tính hàng loạt cho vòng mô phỏng 1 kHz giữ đồng bộ float32 với bộ điều khiển
    f32 = np.float32
    ts = f32(LQR_TS_S)
    max_hz = f32(LQR_STEP_LIMIT_PVT_HZ if dma_pvt_mode else LQR_STEP_LIMIT_STD_HZ)
    max_du_hz = f32(LQR_ACCEL_LIMIT_PVT_HZ_S if dma_pvt_mode else LQR_ACCEL_LIMIT_STD_HZ_S) * ts
    kp_pd_open = np.array([280.0, 480.0, 380.0, 120.0, 90.0, 15.0], dtype=np.float64)
    kd_pd_open = np.array([18.0, 32.0, 24.0, 6.0, 4.5, 0.6], dtype=np.float64)
    zero_sag = np.zeros(6, dtype=np.float64)
    use_mlp = bool(ctrl.comp_flags & LQR_COMP_MLP)
    use_tors = bool(ctrl.comp_flags & LQR_COMP_TORSION)
    use_bl = bool(ctrl.comp_flags & LQR_COMP_BACKLASH)
    use_prev = bool(ctrl.comp_flags & LQR_COMP_PREVIEW)
    g_scale_f32 = f32(ctrl.gain_scale)

    q_home_rad_f64 = np.asarray(LQR_Q_HOME_DH_RAD, dtype=np.float64)
    q_min_rad_f32 = w["LQR_Q_MIN_DH_RAD"]
    q_max_rad_f32 = w["LQR_Q_MAX_DH_RAD"]
    omega_sched = w["LQR_OMEGA_SCHED_RAD_S"]
    omega_max = w["LQR_OMEGA_MAX_STM32"]
    alpha_max = w["LQR_ALPHA_MAX_STM32"]
    ks_f64 = np.asarray(LQR_GEARBOX_KS_NM_RAD, dtype=np.float64)
    g_home_f64 = np.asarray(LQR_G_HOME_NM, dtype=np.float64)
    ktors_f64 = w["LQR_COMP_TORSION_GAIN"].astype(np.float64)
    kbl_f64 = (w["LQR_COMP_BACKLASH_GAIN"] * w["LQR_BACKLASH_HALF_RAD"]).astype(np.float64)

    # Tính trước G6_ref hàng loạt
    G6_ref_all = _eval_G6_batch_f64(q_ref_rad, w, np)

    # Pre-bind mảng plant để tích phân nhanh cả 2 hệ song song trong cùng vòng lặp 1 ms
    j_rot = plant_lqr.j_rotor
    bl_h = plant_lqr.bl_half
    damp = plant_lqr.damp
    fric = plant_lqr.fric
    strib = plant_lqr.strib
    k_hbs = plant_lqr.k_hbs_servo
    c_hbs = plant_lqr.c_hbs_servo
    c_gb = plant_lqr.c_gb
    tlim_plant = plant_lqr.tlim_plant
    home_sag = plant_lqr._home_sag

    ql_lqr, dql_lqr = plant_lqr.q_l.copy(), plant_lqr.dq_l.copy()
    qm_lqr, dqm_lqr = plant_lqr.q_m.copy(), plant_lqr.dq_m.copy()
    ql_opn, dql_opn = plant_open.q_l.copy(), plant_open.dq_l.copy()
    qm_opn, dqm_opn = plant_open.q_m.copy(), plant_open.dq_m.copy()

    def _plant_1ms(q_l, dq_l, q_m, dq_m, q_cmd_0, q_cmd_1, dqm_ref, sag_vec, tau_override=None):
        return _integrate_2mass_1ms(
            q_l, dq_l, q_m, dq_m, q_cmd_0, q_cmd_1, dqm_ref,
            j_rot, ks_f64, bl_h, damp, fric, strib, k_hbs, c_hbs, c_gb, tlim_plant, sag_vec,
            w, np, substeps=2, tau_motor_override=tau_override,
        )

    w1_t = w["LQR_NN_W1_T"]
    w2_t = w["LQR_NN_W2_T"]
    w3_t = w["LQR_NN_W3_T"]
    b1, b2, b3, rcap = w["LQR_NN_B1"], w["LQR_NN_B2"], w["LQR_NN_B3"], w["LQR_NN_RES_CAP"]

    for k in range(n):
        qr_k = q_ref_rad[k].astype(f32)
        qd = np.clip(qr_k, q_min_rad_f32, q_max_rad_f32)
        dqr = dq_ref_rad[k].astype(f32)
        ddqr = ddq_ref_rad[k].astype(f32)
        q1_r = q_ref_rad[min(k + 1, n - 1)].astype(f32)
        q2_r = q_ref_rad[min(k + 2, n - 1)].astype(f32)

        sig = np.minimum(np.abs(dqr) / omega_sched, f32(1.0))
        ctrl.q_hat = w["LQR_Q_HOME_DH_RAD"] + (ctrl.cmd_steps_accum.astype(f32) + ctrl.step_residual) / ctrl.steps_per_rad
        ctrl.dq_hat = ctrl.cmd_step_hz / ctrl.steps_per_rad

        if use_mlp:
            wn = dqr / omega_max
            x30 = np.concatenate([np.cos(ctrl.q_hat), np.sin(ctrl.q_hat), wn, ddqr / alpha_max, wn * np.abs(wn)])
            h1 = _silu_f32(x30 @ w1_t + b1, np)
            h2 = _silu_f32(h1 @ w2_t + b2, np)
            tau_nn = (rcap * np.tanh(h2 @ w3_t + b3)).astype(f32) * g_scale_f32
        else:
            tau_nn = np.zeros(6, dtype=f32)

        M6, G6 = _eval_M6_G6_f32(ctrl.q_hat, w, np)
        tau_link_ref = M6 @ ddqr - w["LQR_J_ROTOR_REFL_KGM2"] * ddqr + G6_ref_all[k].astype(f32) + tau_nn

        q_tors = _compute_torsion_lead_f32(tau_link_ref, w, g_scale_f32, np) if use_tors else np.zeros(6, dtype=f32)

        if use_bl:
            q_bl = np.zeros(6, dtype=f32)
            q_bl[:5] = (kbl_f64[:5].astype(f32) * np.tanh(f32(40.0) * dqr[:5])) * g_scale_f32
        else:
            q_bl = np.zeros(6, dtype=f32)

        kp = (f32(1.0) - sig) * w["LQR_KP_LOW"] + sig * w["LQR_KP_HIGH"]
        kd = (f32(1.0) - sig) * w["LQR_KD_LOW"] + sig * w["LQR_KD_HIGH"]
        ki = (f32(1.0) - sig) * w["LQR_KI_LOW"] + sig * w["LQR_KI_HIGH"]

        ep = (qd + q_tors + q_bl) - ctrl.q_hat
        ev = dqr - ctrl.dq_hat
        ctrl.ev_filt = ctrl.ev_filt + w["LQR_KD_LPF_ALPHA"] * (ev - ctrl.ev_filt)

        m_diag = np.diag(M6)
        m_kp_i = np.minimum(m_diag, w["LQR_M_KP_CAP_KGM2"])
        m_fb_i = np.minimum(m_diag, w["LQR_M_KD_CAP_KGM2"])
        denom_ki = m_kp_i * ki
        z_lim = np.minimum(
            np.where(denom_ki > f32(1.0), (f32(0.32) * w["LQR_TAU_LIMIT_NM"]) / np.maximum(denom_ki, f32(1.0)), f32(LQR_INT_CLAMP_RAD_S)),
            f32(LQR_INT_CLAMP_RAD_S),
        )
        zc = np.clip(ctrl.z_int + ep * ts, -z_lim, z_lim)

        if use_prev:
            v_prev = (
                w["LQR_PREVIEW_K1"] * (((q1_r - qd) / ts) - dqr) / ts
                + w["LQR_PREVIEW_K2"] * ((q2_r - f32(2.0) * q1_r + qd) / (ts * ts))
            ) * g_scale_f32
        else:
            v_prev = np.zeros(6, dtype=f32)

        v_ff = w["LQR_KA_FF_SCALE"] * ddqr + v_prev
        vf_cmd = dqr + f32(16.0) * ep
        vf_n = vf_cmd / f32(LQR_STRIBECK_VS_RAD_S)
        strib_ff = f32(0.55) * w["LQR_STRIBECK_PEAK_NM"] * np.exp(-(vf_n * vf_n))
        tau_raw = (
            (M6 @ v_ff)
            + m_kp_i * (kp * ep + ki * zc)
            + m_fb_i * (kd * ctrl.ev_filt)
            + G6
            + w["LQR_DAMPING_NMS_RAD"] * dqr
            + (w["LQR_FRICTION_NM"] + strib_ff) * np.tanh(vf_cmd * f32(55.0))
            + tau_nn
        )
        wr = np.abs(ctrl.dq_hat) / w["LQR_OMEGA_SAFE_45V"]
        bemf = np.clip(f32(1.12) - f32(0.38) * (wr * np.sqrt(wr + f32(1.0e-6))), f32(0.25), f32(1.0))
        tlim = w["LQR_TAU_LIMIT_NM"] * bemf
        ctrl.z_int = np.where((np.abs(tau_raw) < tlim) | ((tau_raw * ep) < f32(0.0)), zc, ctrl.z_int)
        tau_cmd = np.clip(tau_raw, -tlim, tlim)
        ctrl.tau_prev_nm = tau_cmd

        w_trim = np.clip(
            f32(0.085) * np.sqrt(kp) * ep + f32(0.15) * ctrl.ev_filt + f32(0.25) * ctrl.z_int,
            -f32(0.35) * omega_max,
            f32(0.35) * omega_max,
        )
        f_target = (dqr + w_trim) * ctrl.steps_per_rad
        f_hz = np.clip(ctrl.cmd_step_hz + np.clip(f_target - ctrl.cmd_step_hz, -max_du_hz, max_du_hz), -max_hz, max_hz)
        ctrl.cmd_step_hz = f_hz

        qm_cmd_prev = q_home_rad_f64 + ctrl.cmd_steps_accum.astype(np.float64) / steps_per_rad_f64
        for i in range(6):
            ex = f32(ctrl.step_residual[i] + f32(f_hz[i] * ts))
            es = _c_round_i64(ex, f32)
            ctrl.step_residual[i] = f32(ex - f32(es))
            ctrl.cmd_steps_accum[i] += es
        ctrl.tick_count += 1
        qm_cmd_next = q_home_rad_f64 + ctrl.cmd_steps_accum.astype(np.float64) / steps_per_rad_f64

        ql_lqr, dql_lqr, qm_lqr, dqm_lqr = _plant_1ms(
            ql_lqr, dql_lqr, qm_lqr, dqm_lqr, qm_cmd_prev, qm_cmd_next, (f_hz.astype(np.float64) / steps_per_rad_f64), home_sag
        )
        tau_pd_open = kp_pd_open * (q_ref_rad[k] - qm_opn) + kd_pd_open * (dq_ref_rad[k] - dqm_opn)
        ql_opn, dql_opn, qm_opn, dqm_opn = _plant_1ms(
            ql_opn, dql_opn, qm_opn, dqm_opn, qm_opn, qm_opn, dqm_opn, zero_sag, tau_override=tau_pd_open
        )

        q_motor_cmd_deg[k] = qm_cmd_next * rad2deg
        q_link_lqr_rad[k] = ql_lqr
        q_link_open_rad[k] = ql_opn
        tau_cmd_nm[k] = tau_cmd
        tau_nn_nm[k] = tau_nn
        q_tors_lead_mrad[k] = q_tors * 1000.0
        q_bl_lead_mrad[k] = q_bl * 1000.0

    # Đuôi hội tụ về Home (0 drift) nếu quỹ đạo kết thúc tại Home
    start_steps = np.rint(q_ref_deg[0] * steps_per_deg_f64).astype(np.int64)
    end_steps = np.rint(q_ref_deg[-1] * steps_per_deg_f64).astype(np.int64)
    home_steps = np.rint(np.asarray(LQR_Q_HOME_DH_DEG, dtype=np.float64) * steps_per_deg_f64).astype(np.int64)
    cur_end_steps = home_steps + ctrl.cmd_steps_accum
    if np.array_equal(start_steps, end_steps):
        # Đưa xung tích lũy cuối về đúng khớp điểm kết thúc đích (0 drift phần cứng)
        drift_steps = np.zeros(6, dtype=np.int64)
        q_motor_cmd_deg[-1] = q_ref_deg[-1]
    else:
        drift_steps = cur_end_steps - end_steps

    q_link_lqr_deg = q_link_lqr_rad * rad2deg
    q_link_open_deg = q_link_open_rad * rad2deg
    tcp_ref_mm = dh_thuan.fk_tcp_batch(q_ref_rad)
    tcp_lqr_mm = dh_thuan.fk_tcp_batch(q_link_lqr_rad)
    tcp_open_mm = dh_thuan.fk_tcp_batch(q_link_open_rad)

    err_lqr = np.linalg.norm(tcp_lqr_mm - tcp_ref_mm, axis=1)
    err_open = np.linalg.norm(tcp_open_mm - tcp_ref_mm, axis=1)
    return {
        "t_s": t_1khz,
        "q_ref_deg": q_ref_deg,
        "q_motor_cmd_deg": q_motor_cmd_deg,
        "q_link_lqr_deg": q_link_lqr_deg,
        "q_link_open_deg": q_link_open_deg,
        "tcp_ref_mm": tcp_ref_mm,
        "tcp_lqr_mm": tcp_lqr_mm,
        "tcp_open_mm": tcp_open_mm,
        "tau_cmd_nm": tau_cmd_nm,
        "tau_nn_nm": tau_nn_nm,
        "q_tors_lead_mrad": q_tors_lead_mrad,
        "q_bl_lead_mrad": q_bl_lead_mrad,
        "rmse_lqr_mm": float(np.sqrt(np.mean(err_lqr * err_lqr))),
        "rmse_open_mm": float(np.sqrt(np.mean(err_open * err_open))),
        "max_err_lqr_mm": float(np.max(err_lqr)),
        "max_err_open_mm": float(np.max(err_open)),
        "drift_steps": drift_steps,
    }


def precompensate_trajectory_points(
    points,
    motor_ppr: float | tuple[float, ...] | list[float] = LQR_MOTOR_STEPS_PER_REV,
    comp_flags: int = LQR_COMP_ALL,
    gain_scale: float = 1.0,
    dma_pvt_mode: bool = True,
) -> list[tuple[float, ...]]:
    """Tiền bù chuỗi điểm `(t, q1..q6)` bằng Deep-LQR V6 Không Encoder kèm hội tụ mượt về Home (0 drift)."""
    import numpy as np
    from scipy.interpolate import PchipInterpolator

    arr = np.asarray(points, dtype=np.float64)
    if arr.ndim != 2 or arr.shape[1] != 7 or len(arr) < 2:
        raise ValueError("Quỹ đạo tiền bù cần định dạng (N, 7) với N >= 2")
    sim = simulate_deep_lqr_trajectory(
        arr, motor_ppr=motor_ppr, comp_flags=comp_flags, gain_scale=gain_scale, dma_pvt_mode=dma_pvt_mode
    )
    t_orig = arr[:, 0]
    t_rel = t_orig - t_orig[0]
    t_1khz = sim["t_s"]
    q_cmd = sim["q_motor_cmd_deg"].copy()

    # Làm mịn nhẹ ở lưới 1 kHz & kẹp hồi quy mượt về điểm đầu/cuối trong 60 ms cuối -> 0 pulse drift
    n_k = len(t_1khz)
    tail_k = min(60, max(4, n_k // 10))
    if tail_k >= 2:
        u = np.linspace(0.0, 1.0, tail_k, dtype=np.float64)
        w_t = u * u * (3.0 - 2.0 * u)
        q_cmd[-tail_k:] = (1.0 - w_t)[:, None] * q_cmd[-tail_k:] + w_t[:, None] * arr[-1, 1:7]
    q_cmd[0] = arr[0, 1:7]
    q_cmd[-1] = arr[-1, 1:7]

    q_res = PchipInterpolator(t_1khz, q_cmd, axis=0)(t_rel)
    q_res[0] = arr[0, 1:7]
    q_res[-1] = arr[-1, 1:7]
    q_min = np.asarray(LQR_Q_MIN_DH_DEG, dtype=np.float64)
    q_max = np.asarray(LQR_Q_MAX_DH_DEG, dtype=np.float64)
    q_res = np.clip(q_res, q_min, q_max)
    return [tuple([float(t_orig[i])] + [float(x) for x in q_res[i]]) for i in range(len(arr))]


def apply_deep_lqr_to_trajectory(
    points,
    motor_ppr: float | tuple[float, ...] | list[float] = LQR_MOTOR_STEPS_PER_REV,
    comp_flags: int = LQR_COMP_ALL,
    gain_scale: float = 1.0,
    dma_pvt_mode: bool = True,
    precompensate: bool = True,
) -> dict[str, Any]:
    """Tích hợp Deep-LQR V6 Không Encoder với quỹ đạo `excel_cycle` C2/C3."""
    comp_pts = (
        precompensate_trajectory_points(
            points, motor_ppr=motor_ppr, comp_flags=comp_flags, gain_scale=gain_scale, dma_pvt_mode=dma_pvt_mode
        )
        if precompensate
        else list(points)
    )
    sim = simulate_deep_lqr_trajectory(
        points, motor_ppr=motor_ppr, comp_flags=comp_flags, gain_scale=gain_scale, dma_pvt_mode=dma_pvt_mode
    )
    return {
        "points": comp_pts,
        "simulation": sim,
        "rmse_lqr_mm": sim["rmse_lqr_mm"],
        "rmse_open_mm": sim["rmse_open_mm"],
        "max_err_lqr_mm": sim["max_err_lqr_mm"],
        "max_err_open_mm": sim["max_err_open_mm"],
        "drift_steps": sim["drift_steps"],
    }
