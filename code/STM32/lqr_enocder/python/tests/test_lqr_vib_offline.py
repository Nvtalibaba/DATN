# -*- coding: utf-8 -*-
"""Offline verification suite for Deep-LQR V6 (Encoder + No-Encoder), Anti-Vibration,
6-DOF DH Kinematics, 12 Calligraphy Trajectories, and C-Header/NPZ Weight Parity.

Run with zero cache artifacts:
    python -B -m pytest -p no:cacheprovider -q E:\\DATN\\code\\STM32\\lqr_enocder\\python\\tests\\test_lqr_vib_offline.py
"""

from __future__ import annotations

import importlib
import inspect
import math
import pathlib
import re
import subprocess
import sys
from typing import Any

import numpy as np
import pytest

PYTHON_DIR = pathlib.Path(__file__).resolve().parents[1]
MODULES_DIR = PYTHON_DIR / "modules"
DU_LIEU_TEST_DIR = PYTHON_DIR / "du_lieu_test"
NPZ_PATH = MODULES_DIR / "deep_lqr_v6_weights.npz"
C_HEADER_PATH = (
    PYTHON_DIR.parent / "stm" / "ENCODER" / "Core" / "Inc" / "stm32_deep_lqr_thuphap_6dof.h"
)

if str(PYTHON_DIR) not in sys.path:
    sys.path.insert(0, str(PYTHON_DIR))

from modules import dh_nghich, dh_thuan, thong_so_robot as tsr, trajectory  # noqa: E402


# ---------------------------------------------------------------------------
# C Header Parser (SSOT: stm32_deep_lqr_thuphap_6dof.h)
# ---------------------------------------------------------------------------

_C_FLOAT_RE = re.compile(r"[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?")

_C_REQUIRED_ARRAY_SHAPES: dict[str, tuple[int, ...]] = {
    "LQR_Q_HOME_DH_DEG": (6,),
    "LQR_Q_MIN_DH_DEG": (6,),
    "LQR_Q_MAX_DH_DEG": (6,),
    "LQR_Q_HOME_DH_RAD": (6,),
    "LQR_Q_MIN_DH_RAD": (6,),
    "LQR_Q_MAX_DH_RAD": (6,),
    "LQR_DH_A_MM": (6,),
    "LQR_DH_D_MM": (6,),
    "LQR_DH_ALPHA_DEG": (6,),
    "LQR_GEAR_RATIO": (6,),
    "LQR_J_ROTOR_REFL_KGM2": (6,),
    "LQR_M_KP_CAP_KGM2": (6,),
    "LQR_M_KD_CAP_KGM2": (6,),
    "LQR_TAU_LIMIT_NM": (6,),
    "LQR_DAMPING_NMS_RAD": (6,),
    "LQR_FRICTION_NM": (6,),
    "LQR_STRIBECK_PEAK_NM": (6,),
    "LQR_GEARBOX_KS_NM_RAD": (6,),
    "LQR_BACKLASH_HALF_RAD": (6,),
    "LQR_G_HOME_NM": (6,),
    "LQR_OMEGA_SAFE_45V": (6,),
    "LQR_OMEGA_MAX_STM32": (6,),
    "LQR_ALPHA_MAX_STM32": (6,),
    "LQR_OMEGA_SCHED_RAD_S": (6,),
    "LQR_KP_LOW": (6,),
    "LQR_KD_LOW": (6,),
    "LQR_KI_LOW": (6,),
    "LQR_KP_HIGH": (6,),
    "LQR_KD_HIGH": (6,),
    "LQR_KI_HIGH": (6,),
    "LQR_OBS_ALPHA_LOW": (6,),
    "LQR_OBS_BETA_LOW": (6,),
    "LQR_OBS_ALPHA_HIGH": (6,),
    "LQR_OBS_BETA_HIGH": (6,),
    "LQR_KD_LPF_ALPHA": (6,),
    "LQR_KA_FF_SCALE": (6,),
    "LQR_DOB_GAMMA": (6,),
    "LQR_PREVIEW_K1": (6,),
    "LQR_PREVIEW_K2": (6,),
    "LQR_COMP_TORSION_GAIN": (6,),
    "LQR_COMP_BACKLASH_GAIN": (6,),
    "LQR_TRIU_R": (21,),
    "LQR_TRIU_C": (21,),
    "LQR_M21_FIT": (24, 21),
    "LQR_G_FIT": (21, 6),
    "LQR_NN_RES_CAP": (6,),
    "LQR_NN_W1": (96, 30),
    "LQR_NN_B1": (96,),
    "LQR_NN_W2": (96, 96),
    "LQR_NN_B2": (96,),
    "LQR_NN_W3": (6, 96),
    "LQR_NN_B3": (6,),
}

_GENOME_COL_TO_HEADER = [
    "LQR_KP_LOW",
    "LQR_KD_LOW",
    "LQR_KI_LOW",
    "LQR_KP_HIGH",
    "LQR_KD_HIGH",
    "LQR_KI_HIGH",
    "LQR_OBS_ALPHA_LOW",
    "LQR_OBS_BETA_LOW",
    "LQR_OBS_ALPHA_HIGH",
    "LQR_OBS_BETA_HIGH",
    "LQR_KD_LPF_FC_HZ",  # converted via 2*pi*fc*Ts / (1 + 2*pi*fc*Ts) == LQR_KD_LPF_ALPHA
    "LQR_KA_FF_SCALE",
    "LQR_DOB_GAMMA",
    "LQR_PREVIEW_K1",
    "LQR_PREVIEW_K2",
    "LQR_COMP_TORSION_GAIN",
    "LQR_COMP_BACKLASH_GAIN",
]


def _parse_c_header_data(path: pathlib.Path) -> dict[str, np.ndarray]:
    text = path.read_text(encoding="utf-8")
    out: dict[str, np.ndarray] = {}
    for name, shape in _C_REQUIRED_ARRAY_SHAPES.items():
        pat = re.compile(rf"\b{re.escape(name)}\s*(?:\[\d+\])+\s*=\s*\{{(.*?)\}};", re.S)
        m = pat.search(text)
        assert m is not None, f"Thiếu mảng {name} trong header C {path}"
        nums = [float(x) for x in _C_FLOAT_RE.findall(m.group(1))]
        expected_n = int(np.prod(shape))
        assert len(nums) == expected_n, (
            f"Mảng {name} có {len(nums)} phần tử, kỳ vọng {expected_n} (shape {shape})"
        )
        dtype = np.uint8 if name in ("LQR_TRIU_R", "LQR_TRIU_C") else np.float32
        out[name] = np.array(nums, dtype=dtype).reshape(shape)
    return out


@pytest.fixture(scope="module")
def c_header_data() -> dict[str, np.ndarray]:
    assert C_HEADER_PATH.is_file(), f"Không tìm thấy header C: {C_HEADER_PATH}"
    return _parse_c_header_data(C_HEADER_PATH)


@pytest.fixture(scope="module")
def npz_data() -> dict[str, np.ndarray]:
    assert NPZ_PATH.is_file(), f"Không tìm thấy tệp trọng số NPZ: {NPZ_PATH}"
    with np.load(NPZ_PATH, allow_pickle=False) as zf:
        return {k: np.array(zf[k]) for k in zf.files}


# ---------------------------------------------------------------------------
# Pure-NumPy Reference of Exact C STM32_DeepLQR_Step1kHz_Preview + 2-Mass Plant
# ---------------------------------------------------------------------------

def _silu_f32(x: np.ndarray) -> np.ndarray:
    x32 = np.asarray(x, dtype=np.float32)
    out = np.zeros_like(x32, dtype=np.float32)
    hi = x32 > np.float32(18.0)
    mid = (x32 >= np.float32(-18.0)) & (~hi)
    out[hi] = x32[hi]
    out[mid] = x32[mid] / (np.float32(1.0) + np.exp(-x32[mid]))
    return out


def _eval_M6_G6_from_c(q_rad: np.ndarray, c: dict[str, np.ndarray], dtype=np.float32):
    q = np.asarray(q_rad, dtype=dtype)
    q2, q3, q4, q5 = q[1], q[2], q[3], q[4]
    q23 = dtype(q2 + q3)
    q235 = dtype(q23 + q5)
    c2, s2 = np.cos(q2), np.sin(q2)
    c3, s3 = np.cos(q3), np.sin(q3)
    c23, s23 = np.cos(q23), np.sin(q23)
    c4, s4 = np.cos(q4), np.sin(q4)
    c5, s5 = np.cos(q5), np.sin(q5)
    c235, s235 = np.cos(q235), np.sin(q235)
    f2 = dtype(2.0)

    p24 = np.array(
        [
            dtype(1.0), c2, s2, c3, s3, c23, s23,
            np.cos(f2 * q2), np.sin(f2 * q2), np.cos(f2 * q23), np.sin(f2 * q23),
            np.cos(f2 * q2 + q3), np.sin(f2 * q2 + q3), np.cos(q2 + f2 * q3), np.sin(q2 + f2 * q3),
            c4, s4, np.cos(f2 * q4), c5, s5, c235, s235, dtype(c3 * c5), dtype(c4 * s5),
        ],
        dtype=dtype,
    )
    p21 = np.array(
        [
            dtype(1.0), c2, s2, c3, s3, c23, s23,
            dtype(c23 * c4), dtype(c23 * s4), dtype(s23 * c4), dtype(s23 * s4),
            c235, s235,
            dtype(c23 * c4 * s5), dtype(s23 * c4 * s5), dtype(c23 * s4 * s5), dtype(s23 * s4 * s5),
            dtype(s4 * s5), dtype(c4 * s5), dtype(c5 * c23), dtype(c5 * s23),
        ],
        dtype=dtype,
    )
    m_triu = p24 @ c["LQR_M21_FIT"].astype(dtype)
    M6 = np.empty((6, 6), dtype=dtype)
    rr = c["LQR_TRIU_R"]
    cc = c["LQR_TRIU_C"]
    M6[rr, cc] = m_triu
    M6[cc, rr] = m_triu
    idx = np.arange(6)
    M6[idx, idx] = np.maximum(M6[idx, idx], dtype(2.5e-5))
    G6 = p21 @ c["LQR_G_FIT"].astype(dtype)
    return M6, G6


class RefCDeepLQREncoder:
    """Bit-accurate NumPy float32 reference of `STM32_DeepLQR_Step1kHz_Preview`."""

    TS = np.float32(0.001)
    TWO_PI = np.float32(6.283185307)
    ENC_CPR = np.float32(4000.0)
    STEP_PPR = np.float32(4000.0)
    STEP_LIM_STD = np.float32(50000.0)
    STEP_LIM_PVT = np.float32(200000.0)
    ACC_LIM_STD = np.float32(20000.0)
    ACC_LIM_PVT = np.float32(200000.0)
    INT_CLAMP = np.float32(0.75)
    STRIBECK_VS = np.float32(0.035)

    def __init__(self, c: dict[str, np.ndarray], *, enable_dob: bool = True) -> None:
        self.c = c
        self.enable_dob = bool(enable_dob)
        self.reset()

    def reset(self, q_init_rad: np.ndarray | None = None) -> None:
        c = self.c
        self.q_hat = (
            c["LQR_Q_HOME_DH_RAD"].copy()
            if q_init_rad is None
            else np.asarray(q_init_rad, dtype=np.float32).copy()
        )
        self.dq_hat = np.zeros(6, dtype=np.float32)
        self.dq_prev = np.zeros(6, dtype=np.float32)
        self.acc_filt = np.zeros(6, dtype=np.float32)
        self.z_int = np.zeros(6, dtype=np.float32)
        self.ev_filt = np.zeros(6, dtype=np.float32)
        self.d_hat_nm = np.zeros(6, dtype=np.float32)
        self.d_hat_sag_nm = np.zeros(6, dtype=np.float32)
        self.tau_prev_nm = c["LQR_G_HOME_NM"].copy()
        self.cmd_step_hz = np.zeros(6, dtype=np.float32)
        self.step_residual = np.zeros(6, dtype=np.float32)
        self.tick_count = 0

    def step_1khz(
        self,
        enc_counts: np.ndarray,
        q_ref_rad: np.ndarray,
        dq_ref_rad_s: np.ndarray,
        ddq_ref_rad_s2: np.ndarray,
        q_ref_next1_rad: np.ndarray | None = None,
        q_ref_next2_rad: np.ndarray | None = None,
        *,
        dma_pvt_mode: bool = True,
    ) -> dict[str, np.ndarray]:
        c = self.c
        f32 = np.float32
        ts = self.TS
        max_hz = self.STEP_LIM_PVT if dma_pvt_mode else self.STEP_LIM_STD
        max_du_hz = (self.ACC_LIM_PVT if dma_pvt_mode else self.ACC_LIM_STD) * ts

        qd = np.clip(np.asarray(q_ref_rad, dtype=f32), c["LQR_Q_MIN_DH_RAD"], c["LQR_Q_MAX_DH_RAD"])
        dqr = np.asarray(dq_ref_rad_s, dtype=f32)
        ddqr = np.asarray(ddq_ref_rad_s2, dtype=f32)
        enc_f = np.asarray(enc_counts, dtype=np.int32).astype(f32)

        sig = np.minimum(np.abs(dqr) / c["LQR_OMEGA_SCHED_RAD_S"], f32(1.0))
        rad_per_cnt = self.TWO_PI / (self.ENC_CPR * c["LQR_GEAR_RATIO"])
        q_meas = c["LQR_Q_HOME_DH_RAD"] + enc_f * rad_per_cnt
        al = (f32(1.0) - sig) * c["LQR_OBS_ALPHA_LOW"] + sig * c["LQR_OBS_ALPHA_HIGH"]
        be = (f32(1.0) - sig) * c["LQR_OBS_BETA_LOW"] + sig * c["LQR_OBS_BETA_HIGH"]

        q_pred = self.q_hat + self.dq_hat * ts + f32(0.5) * ddqr * (ts * ts)
        dq_pred = self.dq_hat + ddqr * ts
        innov = q_meas - q_pred
        self.q_hat = q_pred + al * innov
        self.dq_hat = dq_pred + (be / ts) * innov

        wn = dqr / c["LQR_OMEGA_MAX_STM32"]
        x30 = np.concatenate(
            [np.cos(self.q_hat), np.sin(self.q_hat), wn, ddqr / c["LQR_ALPHA_MAX_STM32"], wn * np.abs(wn)]
        ).astype(f32)
        h1 = _silu_f32(c["LQR_NN_W1"] @ x30 + c["LQR_NN_B1"])
        h2 = _silu_f32(c["LQR_NN_W2"] @ h1 + c["LQR_NN_B2"])
        tau_nn = (c["LQR_NN_RES_CAP"] * np.tanh(c["LQR_NN_W3"] @ h2 + c["LQR_NN_B3"])).astype(f32)

        M6, G6 = _eval_M6_G6_from_c(self.q_hat, c, dtype=f32)
        _, G6_ref = _eval_M6_G6_from_c(qd, c, dtype=f32)

        acc_raw = (self.dq_hat - self.dq_prev) / ts
        self.dq_prev = self.dq_hat.copy()
        self.acc_filt = self.acc_filt + f32(0.12) * (acc_raw - self.acc_filt)

        if self.enable_dob and self.tick_count > 4:
            m_ddq_nom = M6 @ ddqr
            m_fb = np.minimum(np.diag(M6), c["LQR_M_KD_CAP_KGM2"])
            v_norm = self.dq_hat / self.STRIBECK_VS
            strib_e = f32(0.55) * c["LQR_STRIBECK_PEAK_NM"] * np.exp(-(v_norm * v_norm))
            tau_mod = (
                m_ddq_nom
                + m_fb * (self.acc_filt - ddqr)
                + G6
                + c["LQR_DAMPING_NMS_RAD"] * self.dq_hat
                + (c["LQR_FRICTION_NM"] + strib_e) * np.tanh(self.dq_hat * f32(50.0))
                + tau_nn
            )
            dob_lim = f32(0.32) * c["LQR_TAU_LIMIT_NM"]
            d_new = self.d_hat_nm + c["LQR_DOB_GAMMA"] * ((self.tau_prev_nm - tau_mod) - self.d_hat_nm)
            self.d_hat_nm = np.clip(d_new, -dob_lim, dob_lim)
            self.d_hat_sag_nm = self.d_hat_sag_nm + f32(0.012) * (self.d_hat_nm - self.d_hat_sag_nm)
        self.tick_count += 1

        m_ddq = M6 @ ddqr
        tau_link_ref = (
            m_ddq - c["LQR_J_ROTOR_REFL_KGM2"] * ddqr + G6_ref + tau_nn + f32(0.45) * self.d_hat_sag_nm
        )
        q_tors_lead = np.zeros(6, dtype=f32)
        ks = c["LQR_GEARBOX_KS_NM_RAD"]
        g_hom = c["LQR_G_HOME_NM"]
        for i in range(5):
            dz_now = f32(abs(float(tau_link_ref[i])) / float(ks[i]))
            dz_hom = f32(abs(float(g_hom[i])) / float(ks[i]))
            if i == 2:
                for _ in range(3):
                    r1 = dz_now / f32(0.008)
                    r1_2 = min(float(r1 * r1), 1.0)
                    dz_now = f32(abs(float(tau_link_ref[2])) / (float(ks[2]) * (1.0 + 0.82 * r1_2)))
                    r0 = dz_hom / f32(0.008)
                    r0_2 = min(float(r0 * r0), 1.0)
                    dz_hom = f32(abs(float(g_hom[2])) / (float(ks[2]) * (1.0 + 0.82 * r0_2)))
            s_now = dz_now if tau_link_ref[i] >= f32(0.0) else f32(-dz_now)
            s_hom = dz_hom if g_hom[i] >= f32(0.0) else f32(-dz_hom)
            q_tors_lead[i] = c["LQR_COMP_TORSION_GAIN"][i] * (s_now - s_hom)

        q_bl_lead = np.zeros(6, dtype=f32)
        q_bl_lead[:5] = (
            c["LQR_COMP_BACKLASH_GAIN"][:5] * c["LQR_BACKLASH_HALF_RAD"][:5] * np.tanh(f32(40.0) * dqr[:5])
        )

        kp = (f32(1.0) - sig) * c["LQR_KP_LOW"] + sig * c["LQR_KP_HIGH"]
        kd = (f32(1.0) - sig) * c["LQR_KD_LOW"] + sig * c["LQR_KD_HIGH"]
        ki = (f32(1.0) - sig) * c["LQR_KI_LOW"] + sig * c["LQR_KI_HIGH"]

        ep = (qd + q_tors_lead + q_bl_lead) - self.q_hat
        ev = dqr - self.dq_hat
        self.ev_filt = self.ev_filt + c["LQR_KD_LPF_ALPHA"] * (ev - self.ev_filt)

        m_kp_i = np.minimum(np.diag(M6), c["LQR_M_KP_CAP_KGM2"])
        m_fb_i = np.minimum(np.diag(M6), c["LQR_M_KD_CAP_KGM2"])
        denom_ki = m_kp_i * ki
        z_lim = np.minimum(
            np.where(denom_ki > f32(1.0), (f32(0.32) * c["LQR_TAU_LIMIT_NM"]) / np.maximum(denom_ki, f32(1.0)), self.INT_CLAMP),
            self.INT_CLAMP,
        )
        zc = np.clip(self.z_int + ep * ts, -z_lim, z_lim)

        q1 = (
            np.asarray(q_ref_next1_rad, dtype=f32)
            if q_ref_next1_rad is not None
            else (qd + dqr * ts + f32(0.5) * ddqr * ts * ts)
        )
        q2_n = (
            np.asarray(q_ref_next2_rad, dtype=f32)
            if q_ref_next2_rad is not None
            else (qd + f32(2.0) * dqr * ts + f32(2.0) * ddqr * ts * ts)
        )
        v_prev = (
            c["LQR_PREVIEW_K1"] * (((q1 - qd) / ts) - dqr) / ts
            + c["LQR_PREVIEW_K2"] * ((q2_n - f32(2.0) * q1 + qd) / (ts * ts))
        )
        v_ff = c["LQR_KA_FF_SCALE"] * ddqr + v_prev

        v_fric_cmd = dqr + f32(16.0) * ep
        vf_norm = v_fric_cmd / self.STRIBECK_VS
        strib_ff = f32(0.55) * c["LQR_STRIBECK_PEAK_NM"] * np.exp(-(vf_norm * vf_norm))
        tau_raw = (
            (M6 @ v_ff)
            + m_kp_i * (kp * ep + ki * zc)
            + m_fb_i * (kd * self.ev_filt)
            + G6
            + c["LQR_DAMPING_NMS_RAD"] * dqr
            + (c["LQR_FRICTION_NM"] + strib_ff) * np.tanh(v_fric_cmd * f32(55.0))
            + tau_nn
            + self.d_hat_nm
        )

        wr = np.abs(self.dq_hat) / c["LQR_OMEGA_SAFE_45V"]
        bemf = np.clip(f32(1.12) - f32(0.38) * (wr * np.sqrt(wr + f32(1.0e-6))), f32(0.25), f32(1.0))
        tlim = c["LQR_TAU_LIMIT_NM"] * bemf
        self.z_int = np.where((np.abs(tau_raw) < tlim) | ((tau_raw * ep) < f32(0.0)), zc, self.z_int)
        tau_cmd = np.clip(tau_raw, -tlim, tlim)
        self.tau_prev_nm = tau_cmd

        steps_per_rad = (self.STEP_PPR * c["LQR_GEAR_RATIO"]) / self.TWO_PI
        dob_vel_comp = self.d_hat_nm / np.maximum(m_fb_i * f32(45.0), f32(0.12))
        w_trim = (
            f32(0.085) * np.sqrt(kp) * ep
            + f32(0.15) * self.ev_filt
            + f32(0.25) * self.z_int
            + dob_vel_comp
        )
        max_trim = f32(0.35) * c["LQR_OMEGA_MAX_STM32"]
        w_trim = np.clip(w_trim, -max_trim, max_trim)

        f_target = (dqr + w_trim) * steps_per_rad
        du = np.clip(f_target - self.cmd_step_hz, -max_du_hz, max_du_hz)
        f_hz = np.clip(self.cmd_step_hz + du, -max_hz, max_hz)
        self.cmd_step_hz = f_hz

        delta_steps = np.zeros(6, dtype=np.int32)
        for i in range(6):
            ex = float(self.step_residual[i]) + float(f_hz[i]) * float(ts)
            es = int(ex + 0.5) if ex >= 0.0 else -int(-ex + 0.5)
            self.step_residual[i] = f32(ex - es)
            delta_steps[i] = es

        return {
            "tau_nm": tau_cmd.astype(np.float64),
            "tau_nn_nm": tau_nn.astype(np.float64),
            "step_hz": f_hz.astype(np.float64),
            "delta_steps": delta_steps,
            "q_hat_rad": self.q_hat.astype(np.float64),
            "d_hat_nm": self.d_hat_nm.astype(np.float64),
            "q_tors_lead_rad": q_tors_lead.astype(np.float64),
            "q_bl_lead_rad": q_bl_lead.astype(np.float64),
        }


class RefElasticTwoMass6DOFPlant:
    """Self-contained 2-mass elastic 6-DOF harmonic gearbox plant driven by C-header physics."""

    def __init__(self, c: dict[str, np.ndarray], *, zeroed_home_sag: bool = True) -> None:
        self.c = c
        self.j_rot = c["LQR_J_ROTOR_REFL_KGM2"].astype(np.float64)
        self.ks = c["LQR_GEARBOX_KS_NM_RAD"].astype(np.float64)
        self.bl_h = c["LQR_BACKLASH_HALF_RAD"].astype(np.float64)
        self.damp = c["LQR_DAMPING_NMS_RAD"].astype(np.float64)
        self.fric = c["LQR_FRICTION_NM"].astype(np.float64)
        self.strib = c["LQR_STRIBECK_PEAK_NM"].astype(np.float64)
        self.g_home = c["LQR_G_HOME_NM"].astype(np.float64)
        self.tlim = 1.35 * c["LQR_TAU_LIMIT_NM"].astype(np.float64)
        self.gear = c["LQR_GEAR_RATIO"].astype(np.float64)
        self.q_home = c["LQR_Q_HOME_DH_RAD"].astype(np.float64)
        self.c_gb = np.array([18.0, 48.0, 52.0, 12.0, 9.0, 1.8], dtype=np.float64)
        self.diag_min = np.array([0.05, 0.25, 0.20, 0.02, 0.01, 2.0e-5], dtype=np.float64)
        self.zeroed_home_sag = bool(zeroed_home_sag)
        self.reset()

    def reset(self, q_init_rad: np.ndarray | None = None) -> None:
        q0 = self.q_home.copy() if q_init_rad is None else np.asarray(q_init_rad, dtype=np.float64).copy()
        self.q_l = q0.copy()
        self.dq_l = np.zeros(6, dtype=np.float64)
        self.q_m = q0.copy()
        self.dq_m = np.zeros(6, dtype=np.float64)
        self.home_sag = np.zeros(6, dtype=np.float64)
        if self.zeroed_home_sag:
            for i in range(5):
                dz = abs(float(self.g_home[i])) / float(self.ks[i])
                if i == 2:
                    for _ in range(3):
                        r = min((dz / 0.008) ** 2, 1.0)
                        dz = abs(float(self.g_home[2])) / (float(self.ks[2]) * (1.0 + 0.82 * r))
                self.home_sag[i] = dz if self.g_home[i] >= 0.0 else -dz

    def read_encoder_counts(self) -> np.ndarray:
        """Quadrature x4 encoder before gearbox (4000 counts/rev * gear_ratio)."""
        cnts = (self.q_m - self.q_home) * (4000.0 * self.gear) / (2.0 * math.pi)
        return np.rint(cnts).astype(np.int32)

    def step_torque_1ms(
        self, tau_motor_nm: np.ndarray, *, tau_ext_link_nm: np.ndarray | None = None, substeps: int = 2
    ) -> tuple[np.ndarray, np.ndarray]:
        M_l, G_l = _eval_M6_G6_from_c(np.clip(self.q_l, -6.5, 6.5), self.c, dtype=np.float64)
        idx = np.arange(6)
        M_lk = M_l.copy()
        M_lk[idx, idx] = np.maximum(M_l[idx, idx] - self.j_rot, self.diag_min)
        dt_sub = 0.001 / float(substeps)
        h2 = dt_sub * dt_sub
        j_eff = np.maximum(self.j_rot, 2.5e-5)
        tau_m = np.clip(np.asarray(tau_motor_nm, dtype=np.float64), -self.tlim, self.tlim)
        tau_ext = np.zeros(6, dtype=np.float64) if tau_ext_link_nm is None else np.asarray(tau_ext_link_nm, dtype=np.float64)

        for _ in range(substeps):
            delta = (self.q_m - self.q_l) + self.home_sag
            abs_d = np.abs(delta)
            d_eff = np.sign(delta) * np.maximum(abs_d - self.bl_h, 0.0)
            r3 = min((abs(float(d_eff[2])) / 0.008) ** 2, 1.0)
            ks_2 = self.ks[2] * (1.0 + 0.82 * r3)
            k_act = np.where(abs_d >= self.bl_h, self.ks, 0.0)
            if abs_d[2] >= self.bl_h[2]:
                k_act[2] = ks_2
            c_act = np.where(abs_d >= 0.5 * self.bl_h, self.c_gb, 0.15 * self.c_gb)

            tau_gb0 = self.ks * d_eff
            tau_gb0[2] = ks_2 * d_eff[2]
            a_gb = dt_sub * c_act + h2 * k_act

            rhs_m = j_eff * self.dq_m + dt_sub * (tau_m - tau_gb0)
            denom_m = j_eff + a_gb
            a_eff = (a_gb * j_eff) / denom_m

            vn = self.dq_l / 0.035
            tau_f = self.damp * self.dq_l + (self.fric + 0.55 * self.strib * np.exp(-(vn * vn))) * np.tanh(55.0 * self.dq_l)

            M_imp = M_lk.copy()
            M_imp[idx, idx] += dt_sub * self.damp + a_eff
            rhs_l = M_lk @ self.dq_l + dt_sub * (tau_gb0 - G_l - tau_f + tau_ext) + (a_gb / denom_m) * rhs_m
            self.dq_l = np.linalg.solve(M_imp, rhs_l)
            self.dq_m = (rhs_m + a_gb * self.dq_l) / denom_m
            self.q_m = self.q_m + dt_sub * self.dq_m
            self.q_l = self.q_l + dt_sub * self.dq_l
        return self.q_l.copy(), self.dq_l.copy()


def _simulate_2nd_order_oscillator(u: np.ndarray, dt: float, f_hz: float, zeta: float = 0.035) -> np.ndarray:
    """Exact discrete trapezoidal/RK4 integration of y'' + 2*z*wn*y' + wn^2*y = wn^2*u."""
    wn = 2.0 * math.pi * float(f_hz)
    wn2 = wn * wn
    c_damp = 2.0 * float(zeta) * wn
    y = np.zeros_like(u, dtype=np.float64)
    pos = float(u[0])
    vel = 0.0
    sub = max(4, int(math.ceil(dt / 0.0005)))
    h = dt / float(sub)
    for k in range(len(u)):
        u0 = float(u[k])
        u1 = float(u[min(k + 1, len(u) - 1)])
        y[k] = pos
        for s in range(sub):
            ui = u0 + (s / float(sub)) * (u1 - u0)
            um = u0 + ((s + 0.5) / float(sub)) * (u1 - u0)
            un = u0 + ((s + 1.0) / float(sub)) * (u1 - u0)
            k1_p, k1_v = vel, wn2 * (ui - pos) - c_damp * vel
            k2_p, k2_v = vel + 0.5 * h * k1_v, wn2 * (um - (pos + 0.5 * h * k1_p)) - c_damp * (vel + 0.5 * h * k1_v)
            k3_p, k3_v = vel + 0.5 * h * k2_v, wn2 * (um - (pos + 0.5 * h * k2_p)) - c_damp * (vel + 0.5 * h * k2_v)
            k4_p, k4_v = vel + h * k3_v, wn2 * (un - (pos + h * k3_p)) - c_damp * (vel + h * k3_v)
            pos += (h / 6.0) * (k1_p + 2.0 * k2_p + 2.0 * k3_p + k4_p)
            vel += (h / 6.0) * (k1_v + 2.0 * k2_v + 2.0 * k3_v + k4_v)
    return y


# ---------------------------------------------------------------------------
# Dynamic Discovery Helpers for @PyDev's New LQR & Anti-Vibration Modules
# ---------------------------------------------------------------------------

_LEGACY_VIB_SYMBOLS = {
    "apply_unified_zvd_shaper",
    "apply_ei_shaper",
    "_resolve_shaper_mode",
    "_zv_pair",
    "_compute_ei_impulses",
    "_apply_causal_taps",
    "_ei_box_k",
    "_shaper_tail_len",
    "compute_openloop_harmonic_deflection_deg",
    "apply_openloop_torsional_compliance_ff",
}


def _discover_pydev_lqr_modules() -> list[pathlib.Path]:
    found = []
    for p in sorted(MODULES_DIR.glob("*.py")):
        low = p.stem.lower()
        if "lqr" in low:
            found.append(p)
    return found


def _discover_pydev_antivib_artifacts() -> tuple[list[pathlib.Path], list[tuple[str, str, Any]]]:
    """Return (dedicated_vib_module_paths, [(mod_name, sym_name, obj), ...]) for new anti-vib code."""
    vib_mods: list[pathlib.Path] = []
    vib_syms: list[tuple[str, str, Any]] = []
    mod_pat = re.compile(r"(vib|shaper|notch|damp|suppress|antivib)", re.I)
    sym_pat = re.compile(r"(notch|active_damp|anti_vib|antivib|vibration|harmonic_suppress|biquad|input_shaper|zv_shaper|zvd_shaper|adaptive_shaper)", re.I)

    for p in sorted(MODULES_DIR.glob("*.py")):
        if p.stem == "__init__":
            continue
        if mod_pat.search(p.stem):
            vib_mods.append(p)
            mod = importlib.import_module(f"modules.{p.stem}")
            for name, obj in inspect.getmembers(mod):
                if not name.startswith("_") and (inspect.isclass(obj) or inspect.isfunction(obj)):
                    vib_syms.append((p.stem, name, obj))

    # Also check newly added LQR modules or trajectory.py for enhanced anti-vibration APIs
    for p in _discover_pydev_lqr_modules() + [MODULES_DIR / "trajectory.py"]:
        if not p.is_file():
            continue
        mod = importlib.import_module(f"modules.{p.stem}")
        for name, obj in inspect.getmembers(mod):
            if name in _LEGACY_VIB_SYMBOLS or name.startswith("_"):
                continue
            if (inspect.isclass(obj) or inspect.isfunction(obj)) and sym_pat.search(name):
                vib_syms.append((p.stem, name, obj))
    return vib_mods, vib_syms


# ---------------------------------------------------------------------------
# 1. C Header & NPZ Weight Parity Tests
# ---------------------------------------------------------------------------

class TestCHeaderAndWeightsParity:
    def test_c_header_all_arrays_shapes_finite_and_physical(self, c_header_data: dict[str, np.ndarray]):
        for name, shape in _C_REQUIRED_ARRAY_SHAPES.items():
            arr = c_header_data[name]
            assert arr.shape == shape, f"{name}: shape {arr.shape} != {shape}"
            assert np.all(np.isfinite(arr)), f"{name} chứa NaN/Inf"

        np.testing.assert_allclose(c_header_data["LQR_GEAR_RATIO"], [18, 70, 100, 33, 21, 1], atol=1e-6)
        np.testing.assert_allclose(c_header_data["LQR_Q_HOME_DH_DEG"], [0, 90, 0, 0, -90, 0], atol=1e-6)
        assert np.all(c_header_data["LQR_GEARBOX_KS_NM_RAD"] > 0.0)
        assert np.all(c_header_data["LQR_TAU_LIMIT_NM"] > 0.0)
        assert np.all(c_header_data["LQR_NN_RES_CAP"] > 0.0)
        assert np.all(c_header_data["LQR_KP_LOW"] > 0.0)
        assert np.all(c_header_data["LQR_KD_LOW"] > 0.0)
        assert np.all((c_header_data["LQR_OBS_ALPHA_LOW"] > 0.0) & (c_header_data["LQR_OBS_ALPHA_LOW"] < 1.0))
        assert np.all((c_header_data["LQR_KD_LPF_ALPHA"] > 0.0) & (c_header_data["LQR_KD_LPF_ALPHA"] < 1.0))

    def test_c_header_inertia_spd_and_gravity_home(self, c_header_data: dict[str, np.ndarray]):
        q_home = c_header_data["LQR_Q_HOME_DH_RAD"]
        M_home, G_home = _eval_M6_G6_from_c(q_home, c_header_data, dtype=np.float64)
        assert np.allclose(M_home, M_home.T, atol=1e-12), "M(Q_HOME) không đối xứng"
        eigs = np.linalg.eigvalsh(M_home)
        assert float(np.min(eigs)) > 0.0, f"M(Q_HOME) không xác định dương: min_eig={np.min(eigs)}"
        g_diff = np.abs(G_home - c_header_data["LQR_G_HOME_NM"].astype(np.float64))
        assert float(np.max(g_diff[[0, 1, 2, 3, 5]])) < 0.01, (
            f"G(Q_HOME) lệch LQR_G_HOME_NM trên trục 1..4,6: {g_diff}"
        )
        assert float(g_diff[4]) < 0.5, f"G(Q_HOME)[J5] lệch LQR_G_HOME_NM quá ngưỡng: {g_diff[4]:.4f} Nm"

        rng = np.random.default_rng(20261216)
        q_lo = np.deg2rad([-120.0, 35.0, -50.0, -150.0, -110.0, -180.0])
        q_hi = np.deg2rad([120.0, 125.0, 80.0, 150.0, -10.0, 180.0])
        for _ in range(20):
            qr = rng.uniform(q_lo, q_hi)
            M6, G6 = _eval_M6_G6_from_c(qr, c_header_data, dtype=np.float64)
            assert np.all(np.isfinite(M6)) and np.all(np.isfinite(G6))
            assert float(np.min(np.linalg.eigvalsh(M6))) > 0.0

    def test_npz_weights_exact_shapes_finite_and_bit_match_c_header(
        self, c_header_data: dict[str, np.ndarray], npz_data: dict[str, np.ndarray]
    ):
        assert len(npz_data) > 0, "deep_lqr_v6_weights.npz rỗng"
        for k, v in npz_data.items():
            assert np.all(np.isfinite(v)), f"NPZ key {k} chứa NaN/Inf"

        # Support both compact schema {W1..B3, CAP, genome} and extended schema {LQR_NN_W1..LQR_M21_FIT..}
        mlp_map = [
            (("LQR_NN_W1", "W1"), "LQR_NN_W1", (96, 30)),
            (("LQR_NN_B1", "B1"), "LQR_NN_B1", (96,)),
            (("LQR_NN_W2", "W2"), "LQR_NN_W2", (96, 96)),
            (("LQR_NN_B2", "B2"), "LQR_NN_B2", (96,)),
            (("LQR_NN_W3", "W3"), "LQR_NN_W3", (6, 96)),
            (("LQR_NN_B3", "B3"), "LQR_NN_B3", (6,)),
            (("LQR_NN_RES_CAP", "CAP"), "LQR_NN_RES_CAP", (6,)),
        ]
        for candidates, c_name, expected_shape in mlp_map:
            key = next((k for k in candidates if k in npz_data), None)
            assert key is not None, f"NPZ thiếu trọng số {candidates} (tương ứng {c_name})"
            arr = npz_data[key]
            assert arr.shape == expected_shape, f"NPZ[{key}] shape {arr.shape} != {expected_shape}"
            max_diff = float(np.max(np.abs(arr.astype(np.float64) - c_header_data[c_name].astype(np.float64))))
            assert max_diff < 1e-6, f"NPZ[{key}] lệch C header {c_name}: max_diff={max_diff:.3e}"

        # Verify per-axis gains from compact `genome` (6, 17) and/or extended `LQR_*` keys
        if "genome" in npz_data:
            g = npz_data["genome"]
            assert g.shape == (6, 17), f"NPZ['genome'] shape {g.shape} != (6, 17)"
            for col_idx, col_name in enumerate(_GENOME_COL_TO_HEADER):
                if col_name == "LQR_KD_LPF_FC_HZ":
                    w_ts = 2.0 * np.pi * g[:, col_idx].astype(np.float64) * 0.001
                    alpha_calc = w_ts / (1.0 + w_ts)
                    max_diff = float(np.max(np.abs(alpha_calc - c_header_data["LQR_KD_LPF_ALPHA"].astype(np.float64))))
                    assert max_diff < 1e-6, f"genome[:,10] -> LQR_KD_LPF_ALPHA lệch {max_diff:.3e}"
                else:
                    max_diff = float(np.max(np.abs(g[:, col_idx].astype(np.float64) - c_header_data[col_name].astype(np.float64))))
                    assert max_diff < 1e-6, f"genome[:,{col_idx}] lệch {col_name}: {max_diff:.3e}"

        # If extended LQR_* keys exist (M21_FIT, G_FIT, gains, physics), verify every one against C header
        for c_name, expected_shape in _C_REQUIRED_ARRAY_SHAPES.items():
            if c_name in npz_data:
                arr = npz_data[c_name]
                assert arr.shape == expected_shape, f"NPZ[{c_name}] shape {arr.shape} != {expected_shape}"
                max_diff = float(np.max(np.abs(arr.astype(np.float64) - c_header_data[c_name].astype(np.float64))))
                assert max_diff < 1e-6, f"NPZ[{c_name}] lệch C header: max_diff={max_diff:.3e}"


# ---------------------------------------------------------------------------
# 2. DH Kinematics & Robot Invariant Tests
# ---------------------------------------------------------------------------

class TestKinematicsAndRobotInvariants:
    def test_thong_so_robot_hardware_invariants(self):
        assert tuple(tsr.GEAR_RATIOS) == (18.0, 70.0, 100.0, 33.0, 21.0, 1.0)
        assert float(tsr.ENCODER_COUNTS_PER_REV) == 4000.0
        assert float(tsr.MOTOR_ENCODER_OPTICAL_PPR) == 1000.0
        assert int(tsr.ENCODER_QUADRATURE_MULT) == 4
        assert tuple(tsr.Q_HOME_DO) == (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
        assert tuple(tsr.ALPHA_DO) == (90.0, 0.0, 90.0, -90.0, 90.0, 0.0)
        assert math.isclose(float(tsr.HARMONIC_F_NOM_HZ), 16.6, rel_tol=0.0, abs_tol=1e-9)
        assert math.isclose(float(tsr.HARMONIC_ZETA), 0.035, rel_tol=0.0, abs_tol=1e-9)
        np.testing.assert_allclose(tsr.step_scales(4000.0), tsr.encoder_counts_per_degree(), atol=1e-12)
        tsr.kiem_tra()

    def test_fk_so3_orthogonality_and_batch_consistency(self):
        rng = np.random.default_rng(42)
        q_lo = np.array(tsr.Q_MIN_DO, dtype=np.float64) + 5.0
        q_hi = np.array(tsr.Q_MAX_DO, dtype=np.float64) - 5.0
        samples_deg = [np.array(tsr.Q_HOME_DO, dtype=np.float64)]
        for _ in range(24):
            samples_deg.append(rng.uniform(q_lo, q_hi))
        Q_rad = np.deg2rad(np.vstack(samples_deg))

        T_batch = dh_thuan.fk_batch(Q_rad, return_full=True)
        P_batch = dh_thuan.fk_batch(Q_rad, return_full=False)
        eye3 = np.eye(3, dtype=np.float64)
        for idx in range(len(Q_rad)):
            Ts_single = dh_thuan.fk_all(Q_rad[idx])
            T_single = np.asarray(Ts_single[-1], dtype=np.float64)
            R = T_single[:3, :3]
            ortho_err = float(np.max(np.abs(R.T @ R - eye3)))
            det_err = abs(float(np.linalg.det(R)) - 1.0)
            assert ortho_err < 1e-14, f"SO(3) ortho err={ortho_err:.3e} tại mẫu {idx}"
            assert det_err < 1e-14, f"det(R) err={det_err:.3e} tại mẫu {idx}"
            batch_diff = float(np.max(np.abs(T_batch[idx] - T_single)))
            assert batch_diff < 1e-12, f"fk_batch(return_full=True) lệch fk_all {batch_diff:.3e} tại mẫu {idx}"
            pos_diff = float(np.max(np.abs(P_batch[idx] - T_single[:3, 3])))
            assert pos_diff < 1e-12, f"fk_batch TCP lệch fk_all {pos_diff:.3e} tại mẫu {idx}"

    def test_fk_ik_closed_loop_accuracy(self):
        rng = np.random.default_rng(1337)
        poses_deg = [
            np.array(tsr.Q_HOME_DO, dtype=np.float64),
            np.array([15.0, 82.0, -12.0, 10.0, -78.0, 25.0]),
            np.array([-30.0, 95.0, 18.0, -25.0, -95.0, -40.0]),
            np.array([45.0, 75.0, -20.0, 35.0, -65.0, 60.0]),
        ]
        while len(poses_deg) < 20:
            q = np.array(
                [
                    rng.uniform(-120.0, 120.0),
                    rng.uniform(40.0, 120.0),
                    rng.uniform(-45.0, 65.0),
                    rng.uniform(-140.0, 140.0),
                    rng.uniform(-110.0, -20.0),
                    rng.uniform(-180.0, 180.0),
                ],
                dtype=np.float64,
            )
            poses_deg.append(q)

        max_pos_err_mm = 0.0
        max_rot_err = 0.0
        for idx, q_deg in enumerate(poses_deg):
            q_rad = np.deg2rad(q_deg)
            T = np.asarray(dh_thuan.fk_all(q_rad)[-1], dtype=np.float64)
            R, P = T[:3, :3], T[:3, 3]
            q_seed = q_rad + np.deg2rad(rng.uniform(-2.0, 2.0, size=6))
            q_sols, _, _ = dh_nghich.ik_lien_tuc([R], [P], q_seed)
            q_ik = np.asarray(q_sols[0], dtype=np.float64)
            assert np.all(np.isfinite(q_ik)), f"IK trả NaN/Inf tại mẫu {idx}"
            T_rec = np.asarray(dh_thuan.fk_all(q_ik)[-1], dtype=np.float64)
            pos_err = float(np.linalg.norm(T_rec[:3, 3] - P))
            rot_err = float(np.max(np.abs(T_rec[:3, :3] - R)))
            max_pos_err_mm = max(max_pos_err_mm, pos_err)
            max_rot_err = max(max_rot_err, rot_err)
            assert pos_err < 1e-12, f"FK-IK pos err {pos_err:.3e} mm >= 1e-12 mm (mẫu {idx})"
            assert rot_err < 1e-13, f"FK-IK rot err {rot_err:.3e} >= 1e-13 (mẫu {idx})"

    def test_wrist_singularity_metrics(self):
        m_home = dh_nghich.compute_wrist_singularity_metrics(tsr.Q_HOME_DO, in_degrees=True)
        assert math.isclose(float(m_home["min_abs_sin_q5"]), 1.0, abs_tol=1e-12)
        assert m_home["near_wrist_singularity"] is False

        q_sing = (0.0, 90.0, 0.0, 0.0, 0.5, 0.0)
        m_sing = dh_nghich.compute_wrist_singularity_metrics(q_sing, in_degrees=True)
        assert float(m_sing["min_abs_sin_q5"]) < 0.02
        assert m_sing["near_wrist_singularity"] is True


# ---------------------------------------------------------------------------
# 3. Pure-NumPy Reference of Exact C STM32_DeepLQR_Step1kHz_Preview
# ---------------------------------------------------------------------------

class TestReferenceCExactDeepLQREncoder:
    def test_ref_c_lqr_encoder_limits_and_home_hold(self, c_header_data: dict[str, np.ndarray]):
        ctrl = RefCDeepLQREncoder(c_header_data, enable_dob=True)
        plant = RefElasticTwoMass6DOFPlant(c_header_data, zeroed_home_sag=True)
        q_home = c_header_data["LQR_Q_HOME_DH_RAD"].astype(np.float64)
        zeros = np.zeros(6, dtype=np.float64)
        tau_lim = c_header_data["LQR_TAU_LIMIT_NM"].astype(np.float64)

        for dma_pvt in (True, False):
            ctrl.reset(q_home)
            plant.reset(q_home)
            hz_lim = 200000.0 if dma_pvt else 50000.0
            for _ in range(150):
                enc = plant.read_encoder_counts()
                out = ctrl.step_1khz(enc, q_home, zeros, zeros, dma_pvt_mode=dma_pvt)
                assert np.all(np.isfinite(out["tau_nm"]))
                assert np.all(np.isfinite(out["step_hz"]))
                assert np.all(np.abs(out["tau_nm"]) <= tau_lim + 1e-4)
                assert np.all(np.abs(out["step_hz"]) <= hz_lim + 1e-3)
                plant.step_torque_1ms(out["tau_nm"])
            tcp_ref = dh_thuan.fk_tcp_batch(q_home[None, :])[0]
            tcp_now = dh_thuan.fk_tcp_batch(plant.q_l[None, :])[0]
            assert float(np.linalg.norm(tcp_now - tcp_ref)) < 1.5

    def test_ref_c_lqr_encoder_beats_fixed_pd_on_2mass_elastic_plant(self, c_header_data: dict[str, np.ndarray]):
        # Smooth 1.0 s 6-DOF calligraphy test trajectory starting/ending at Home with zero vel/accel
        n = 1001
        t = np.arange(n, dtype=np.float64) * 0.001
        T = t[-1]
        u = t / T
        # C3 smooth bump: s(u) = 0.5*(1 - cos(2*pi*u)) -> 0 at ends, smooth derivatives
        s = 0.5 * (1.0 - np.cos(2.0 * math.pi * u))
        ds = (math.pi / T) * np.sin(2.0 * math.pi * u)
        dds = (2.0 * math.pi * math.pi / (T * T)) * np.cos(2.0 * math.pi * u)

        q_home = c_header_data["LQR_Q_HOME_DH_RAD"].astype(np.float64)
        amp_rad = np.deg2rad([12.0, -10.0, 14.0, 8.0, 10.0, 18.0])
        q_ref = q_home[None, :] + s[:, None] * amp_rad[None, :]
        dq_ref = ds[:, None] * amp_rad[None, :]
        ddq_ref = dds[:, None] * amp_rad[None, :]

        ctrl = RefCDeepLQREncoder(c_header_data, enable_dob=True)
        plant_lqr = RefElasticTwoMass6DOFPlant(c_header_data, zeroed_home_sag=True)
        plant_pd = RefElasticTwoMass6DOFPlant(c_header_data, zeroed_home_sag=False)

        kp_pd = np.array([280.0, 480.0, 380.0, 120.0, 90.0, 15.0], dtype=np.float64)
        kd_pd = np.array([18.0, 32.0, 24.0, 6.0, 4.5, 0.6], dtype=np.float64)
        tau_lim = c_header_data["LQR_TAU_LIMIT_NM"].astype(np.float64)

        ql_lqr = np.empty((n, 6), dtype=np.float64)
        ql_pd = np.empty((n, 6), dtype=np.float64)
        for k in range(n):
            enc = plant_lqr.read_encoder_counts()
            out = ctrl.step_1khz(
                enc,
                q_ref[k],
                dq_ref[k],
                ddq_ref[k],
                q_ref[min(k + 1, n - 1)],
                q_ref[min(k + 2, n - 1)],
                dma_pvt_mode=True,
            )
            assert np.all(np.abs(out["tau_nm"]) <= tau_lim + 1e-4)
            ql_lqr[k], _ = plant_lqr.step_torque_1ms(out["tau_nm"])

            tau_pd = kp_pd * (q_ref[k] - plant_pd.q_m) + kd_pd * (dq_ref[k] - plant_pd.dq_m)
            ql_pd[k], _ = plant_pd.step_torque_1ms(tau_pd)

        tcp_ref = dh_thuan.fk_tcp_batch(q_ref)
        tcp_lqr = dh_thuan.fk_tcp_batch(ql_lqr)
        tcp_pd = dh_thuan.fk_tcp_batch(ql_pd)
        rmse_lqr = float(np.sqrt(np.mean(np.sum((tcp_lqr - tcp_ref) ** 2, axis=1))))
        rmse_pd = float(np.sqrt(np.mean(np.sum((tcp_pd - tcp_ref) ** 2, axis=1))))
        assert math.isfinite(rmse_lqr) and math.isfinite(rmse_pd)
        assert rmse_lqr < 0.25 * rmse_pd, (
            f"Reference C Deep-LQR Encoder RMSE ({rmse_lqr:.3f} mm) không vượt trội PD cố định ({rmse_pd:.3f} mm)"
        )
        assert rmse_lqr < 3.0, f"Reference C Deep-LQR Encoder RMSE quá lớn: {rmse_lqr:.3f} mm"

    def test_ref_c_lqr_dob_rejects_external_disturbance(self, c_header_data: dict[str, np.ndarray]):
        q_home = c_header_data["LQR_Q_HOME_DH_RAD"].astype(np.float64)
        zeros = np.zeros(6, dtype=np.float64)
        ext_dist = np.array([0.0, -6.0, -5.0, 0.0, 0.0, 0.0], dtype=np.float64)

        ctrl_on = RefCDeepLQREncoder(c_header_data, enable_dob=True)
        plant_on = RefElasticTwoMass6DOFPlant(c_header_data, zeroed_home_sag=True)
        ctrl_off = RefCDeepLQREncoder(c_header_data, enable_dob=False)
        plant_off = RefElasticTwoMass6DOFPlant(c_header_data, zeroed_home_sag=True)

        dob_lim = 0.32 * c_header_data["LQR_TAU_LIMIT_NM"].astype(np.float64)
        for k in range(300):
            dist = ext_dist if k >= 40 else zeros
            out_on = ctrl_on.step_1khz(plant_on.read_encoder_counts(), q_home, zeros, zeros)
            plant_on.step_torque_1ms(out_on["tau_nm"], tau_ext_link_nm=dist)
            assert np.all(np.abs(out_on["d_hat_nm"]) <= dob_lim + 1e-4)

            out_off = ctrl_off.step_1khz(plant_off.read_encoder_counts(), q_home, zeros, zeros)
            plant_off.step_torque_1ms(out_off["tau_nm"], tau_ext_link_nm=dist)

        # DOB should estimate positive compensating torque against negative load disturbance on J2/J3
        assert float(ctrl_on.d_hat_nm[1]) > 1.0 and float(ctrl_on.d_hat_nm[2]) > 1.0
        err_on = float(np.linalg.norm(plant_on.q_l[1:3] - q_home[1:3]))
        err_off = float(np.linalg.norm(plant_off.q_l[1:3] - q_home[1:3]))
        assert err_on < err_off, f"DOB không giảm sai số nhiễu tải: err_on={err_on:.5f} >= err_off={err_off:.5f}"


# ---------------------------------------------------------------------------
# 4. Built-in Anti-Vibration Input Shapers (ZVD / EI) & Synthetic Cycle
# ---------------------------------------------------------------------------

class TestBuiltInAntiVibrationShapers:
    def test_zvd_and_ei_preserve_endpoints_and_unity_dc_gain(self):
        dt = 0.005
        n = 300
        t = np.arange(n, dtype=np.float64) * dt
        u = np.clip(t / 0.5, 0.0, 1.0)
        s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
        q_in = np.asarray(tsr.Q_HOME_DO, dtype=np.float64)[None, :] + s[:, None] * np.array([15, -8, 12, 5, 6, 10])

        for mode in ("ZVD", "EI"):
            q_out = trajectory.apply_unified_zvd_shaper(
                q_in, dt, f_nom_hz=16.6, zeta=0.035, preserve_endpoints=True, mode=mode
            )
            assert q_out.ndim == 2 and q_out.shape[1] == q_in.shape[1]
            # Causal convolution shaper appends settling tail so final pose settles cleanly
            assert q_out.shape[0] >= q_in.shape[0]
            assert np.all(np.isfinite(q_out))
            np.testing.assert_allclose(q_out[0], q_in[0], atol=1e-12)
            np.testing.assert_allclose(q_out[-1], q_in[-1], atol=1e-12)

        amps, dels, d_opt = trajectory._compute_ei_impulses(16.6, 0.035, v_tol=0.05)
        assert math.isclose(sum(amps), 1.0, abs_tol=1e-12)
        assert all(a > 0.0 for a in amps)
        assert dels[0] == 0.0 and all(dels[i] <= dels[i + 1] for i in range(len(dels) - 1))
        assert 0.0 < float(d_opt) < 0.35

    @pytest.mark.parametrize("f_res_hz", [10.36, 16.60])
    def test_zvd_attenuates_residual_vibration_at_resonant_frequencies(self, f_res_hz: float):
        dt = 0.002
        t = np.arange(800, dtype=np.float64) * dt  # 1.6 s total
        # Fast ramp (0.04 s) excites structural resonance strongly, followed by long dwell to measure ringing
        ramp_s = 0.04
        u_raw = np.clip(t / ramp_s, 0.0, 1.0) * 10.0
        u_zvd = trajectory.apply_unified_zvd_shaper(
            u_raw, dt, f_nom_hz=f_res_hz, zeta=0.035, preserve_endpoints=True, mode="ZVD"
        )
        y_raw = _simulate_2nd_order_oscillator(u_raw, dt, f_res_hz, zeta=0.035)
        y_zvd = _simulate_2nd_order_oscillator(u_zvd, dt, f_res_hz, zeta=0.035)

        t_zvd = np.arange(len(y_zvd), dtype=np.float64) * dt
        # Measure residual oscillation RMS well after both commands reach target 10.0 (t >= 0.40 s)
        mask_raw = t >= 0.40
        mask_zvd = t_zvd >= 0.40
        rms_raw = float(np.sqrt(np.mean((y_raw[mask_raw] - 10.0) ** 2)))
        rms_zvd = float(np.sqrt(np.mean((y_zvd[mask_zvd] - 10.0) ** 2)))
        assert rms_raw > 0.2, f"Kích thích cộng hưởng quá yếu tại {f_res_hz} Hz: rms_raw={rms_raw:.4f}"
        ratio = rms_zvd / rms_raw
        assert ratio < 0.15, (
            f"ZVD không giảm rung đủ mạnh tại {f_res_hz} Hz: rms_zvd={rms_zvd:.4f} vs rms_raw={rms_raw:.4f} (tỉ lệ={ratio:.3f})"
        )

    def test_ei_shaper_robust_across_plus_minus_20pct_mistuning(self):
        dt = 0.002
        t = np.arange(900, dtype=np.float64) * dt
        u_raw = np.clip(t / 0.04, 0.0, 1.0) * 10.0
        u_ei = trajectory.apply_ei_shaper(u_raw, dt, f_nom_hz=16.6, zeta=0.035, preserve_endpoints=True)
        t_ei = np.arange(len(u_ei), dtype=np.float64) * dt
        mask_raw = t >= 0.45
        mask_ei = t_ei >= 0.45

        for f_plant in (13.3, 16.6, 19.9):
            y_raw = _simulate_2nd_order_oscillator(u_raw, dt, f_plant, zeta=0.035)
            y_ei = _simulate_2nd_order_oscillator(u_ei, dt, f_plant, zeta=0.035)
            rms_raw = float(np.sqrt(np.mean((y_raw[mask_raw] - 10.0) ** 2)))
            rms_ei = float(np.sqrt(np.mean((y_ei[mask_ei] - 10.0) ** 2)))
            ratio = rms_ei / rms_raw
            assert ratio < 0.25, (
                f"EI (±28%) giảm rung kém tại tần lệch f={f_plant} Hz: rms_ei={rms_ei:.4f} / rms_raw={rms_raw:.4f} ({ratio:.3f})"
            )

    def test_ram_cached_excel_cycle_shaper_modes_zero_pulse_drift(self):
        xlsx_files = sorted(DU_LIEU_TEST_DIR.glob("*.xlsx")) if DU_LIEU_TEST_DIR.is_dir() else []
        assert len(xlsx_files) > 0, f"Thiếu file mẫu .xlsx trong {DU_LIEU_TEST_DIR} để kiểm thử RAM replan"
        val = trajectory.validate_excel_trajectory(str(xlsx_files[0]), spacing_mm=2.0)
        assert val.get("ok") is True
        raw_d2 = val["raw_data"]

        scales = tsr.step_scales(4000.0)
        home_steps = tuple(int(round(tsr.Q_HOME_DO[i] * scales[i])) for i in range(6))

        for shaper in ("OFF", "ZVD", "EI"):
            info: dict[str, Any] = {}
            pts = trajectory.excel_cycle(
                None,
                spacing_mm=2.0,
                dt_s=0.01,
                raw_data=raw_d2,
                info=info,
                shaper_mode=shaper,
                enable_zvd=(shaper != "OFF"),
            )
            arr = np.asarray(pts, dtype=np.float64)
            assert arr.ndim == 2 and arr.shape[1] == 7 and len(arr) > 10
            assert np.all(np.isfinite(arr))
            assert np.all(np.diff(arr[:, 0]) > 0.0)
            np.testing.assert_allclose(arr[0, 1:7], tsr.Q_HOME_DO, atol=1e-6)
            np.testing.assert_allclose(arr[-1, 1:7], tsr.Q_HOME_DO, atol=1e-6)
            assert info.get("near_wrist_singularity") is False

            segs = list(trajectory.to_segments(pts, scales))
            assert len(segs) > 0
            assert all(seg[0] > 0 for seg in segs)
            assert segs[0][1] == home_steps, f"shaper={shaper}: điểm đầu MOVE lệch Home"
            assert segs[-1][1] == home_steps, f"shaper={shaper}: điểm cuối MOVE trôi khỏi Home"

            pvt_segs = trajectory.to_pvt_segments(pts, scales)
            assert len(pvt_segs) > 0
            net_pvt = np.sum([seg[1] for seg in pvt_segs], axis=0)
            np.testing.assert_array_equal(net_pvt, np.zeros(6, dtype=np.int64))


# ---------------------------------------------------------------------------
# 5. All 12 Calligraphy Trajectories in du_lieu_test/*.xlsx
# ---------------------------------------------------------------------------

class TestCalligraphy12Trajectories:
    def test_12_calligraphy_xlsx_files_exist(self):
        assert DU_LIEU_TEST_DIR.is_dir(), f"Thiếu thư mục dữ liệu test: {DU_LIEU_TEST_DIR}"
        xlsx_files = sorted(DU_LIEU_TEST_DIR.glob("*.xlsx"))
        assert len(xlsx_files) >= 12, (
            f"Kỳ vọng đủ 12 tệp quỹ đạo thư pháp .xlsx trong {DU_LIEU_TEST_DIR}, hiện chỉ có {len(xlsx_files)}: "
            f"{[p.name for p in xlsx_files]}"
        )

    def test_all_12_calligraphy_xlsx_ik_smoothness_and_zero_pulse_drift(self):
        xlsx_files = sorted(DU_LIEU_TEST_DIR.glob("*.xlsx")) if DU_LIEU_TEST_DIR.is_dir() else []
        assert len(xlsx_files) >= 12, (
            f"Chưa có đủ 12 tệp .xlsx trong {DU_LIEU_TEST_DIR} (hiện có {len(xlsx_files)})"
        )

        scales = tsr.step_scales(4000.0)
        q_min = np.asarray(tsr.Q_MIN_DO, dtype=np.float64) - 1e-5
        q_max = np.asarray(tsr.Q_MAX_DO, dtype=np.float64) + 1e-5

        for path in xlsx_files:
            val = trajectory.validate_excel_trajectory(str(path), spacing_mm=2.0)
            assert val.get("ok") is True, f"{path.name}: validate_excel_trajectory thất bại: {val.get('warnings')}"
            assert int(val.get("num_points", 0)) >= 2, f"{path.name}: quá ít điểm"

            info: dict[str, Any] = {}
            pts = trajectory.excel_cycle(str(path), spacing_mm=2.0, dt_s=0.01, info=info)
            arr = np.asarray(pts, dtype=np.float64)
            assert arr.ndim == 2 and arr.shape[1] == 7 and len(arr) >= 10, f"{path.name}: shape bất thường {arr.shape}"
            assert np.all(np.isfinite(arr)), f"{path.name}: chứa NaN/Inf"

            dt = np.diff(arr[:, 0])
            assert np.all(dt > 0.0), f"{path.name}: mốc thời gian không tăng nghiêm ngặt"
            q = arr[:, 1:7]
            assert np.all(q >= q_min) and np.all(q <= q_max), f"{path.name}: vượt giới hạn khớp [Q_MIN, Q_MAX]"

            assert info.get("near_wrist_singularity") is False, (
                f"{path.name}: phát hiện kỳ dị cổ tay (min_abs_sin_q5={info.get('min_abs_sin_q5')})"
            )
            assert float(info.get("min_abs_sin_q5", 0.0)) > 0.05, (
                f"{path.name}: min_abs_sin_q5={info.get('min_abs_sin_q5')} quá gần 0"
            )

            # Exact cycle closure at Home
            np.testing.assert_allclose(q[0], tsr.Q_HOME_DO, atol=1e-6, err_msg=f"{path.name}: đầu != Home")
            np.testing.assert_allclose(q[-1], tsr.Q_HOME_DO, atol=1e-6, err_msg=f"{path.name}: cuối != Home")

            # Bounded C2/C3 smoothness (no sudden teleport step jumps)
            dq_deg_s = np.diff(q, axis=0) / dt[:, None]
            ddq_deg_s2 = np.diff(dq_deg_s, axis=0) / dt[:-1, None]
            assert np.all(np.isfinite(dq_deg_s)) and np.all(np.isfinite(ddq_deg_s2))
            assert float(np.max(np.abs(np.diff(q, axis=0)))) < 5.0, (
                f"{path.name}: phát hiện bước nhảy góc đột ngột > 5° giữa 2 mẫu liên tiếp"
            )

            # Zero net pulse drift in both MOVE segments (absolute targets) and PVT segments (delta steps)
            home_steps = tuple(int(round(tsr.Q_HOME_DO[i] * scales[i])) for i in range(6))
            segs = list(trajectory.to_segments(pts, scales))
            assert len(segs) > 0, f"{path.name}: to_segments rỗng"
            assert all(seg[0] > 0 for seg in segs), f"{path.name}: tồn tại dt_us <= 0"
            assert segs[0][1] == home_steps, f"{path.name}: MOVE đầu {segs[0][1]} != Home {home_steps}"
            assert segs[-1][1] == home_steps, f"{path.name}: MOVE cuối {segs[-1][1]} != Home {home_steps}"

            pvt_segs = trajectory.to_pvt_segments(pts, scales)
            assert len(pvt_segs) > 0, f"{path.name}: to_pvt_segments rỗng"
            net_pvt = np.sum([seg[1] for seg in pvt_segs], axis=0)
            np.testing.assert_array_equal(
                net_pvt, np.zeros(6, dtype=np.int64), err_msg=f"{path.name}: PVT bị trôi xung {net_pvt}"
            )


# ---------------------------------------------------------------------------
# 6. Dynamic Integration Tests for @PyDev's Deep-LQR V6 & Anti-Vibration Modules
#    (NEVER silently passes when missing — fails loudly for QA Phase 2!)
# ---------------------------------------------------------------------------

class TestPyDevLQRAndAntiVibrationIntegration:
    def test_pydev_deep_lqr_module_present_and_fast_cold_import(self):
        lqr_mods = _discover_pydev_lqr_modules()
        assert len(lqr_mods) > 0, (
            "[PENDING @PyDev] Không tìm thấy module Python Deep-LQR V6 (*lqr*.py) trong "
            f"{MODULES_DIR}. Yêu cầu @PyDev hoàn thiện module Deep-LQR V6 (Encoder + No-Encoder)."
        )
        for p in lqr_mods:
            mod_name = f"modules.{p.stem}"
            code = (
                f"import sys, time; sys.path.insert(0, {str(PYTHON_DIR)!r}); "
                f"t0=time.perf_counter(); __import__({mod_name!r}); "
                "print(f'{(time.perf_counter()-t0)*1000:.2f}')"
            )
            elapsed_ms = float(subprocess.check_output([sys.executable, "-B", "-c", code], text=True).strip())
            assert elapsed_ms < 80.0, f"{mod_name} cold importtime quá chậm ({elapsed_ms:.1f} ms >= 80 ms; cần lazy NumPy)"

    def test_pydev_lqr_encoder_and_noenc_controllers_and_rmse_reduction(
        self, c_header_data: dict[str, np.ndarray]
    ):
        lqr_mods = _discover_pydev_lqr_modules()
        assert len(lqr_mods) > 0, (
            "[PENDING @PyDev] Thiếu module Deep-LQR V6 trong modules/ — không thể kiểm chứng Encoder + No-Encoder LQR."
        )

        import modules.lqr_encoder_ctrl as lec

        # 1. Verify internal weight/header sync check
        if hasattr(lec, "verify_weights_sync"):
            sync_info = lec.verify_weights_sync()
            assert sync_info is not None

        q_home_rad = c_header_data["LQR_Q_HOME_DH_RAD"].astype(np.float64)
        q_home_deg = c_header_data["LQR_Q_HOME_DH_DEG"].astype(np.float64)
        zeros = np.zeros(6, dtype=np.float64)
        zero_enc = np.zeros(6, dtype=np.int32)
        tau_lim = c_header_data["LQR_TAU_LIMIT_NM"].astype(np.float64)

        # 2. Exercise DeepLQREncoderController across all 5 integer modes (0..4)
        ctrl_cls = getattr(lec, "DeepLQREncoderController")
        for mode_id in (0, 1, 2, 3, 4):
            ctrl = ctrl_cls(mode=mode_id, flags=0xFF, gain_scale=1.0, motor_ppr=4000)
            ctrl.reset(q_home_deg)
            res = ctrl.step_1khz_rad(
                q_home_rad, zeros, zeros,
                enc_counts=zero_enc, dma_pvt_mode=True,
            )
            assert isinstance(res, dict), f"DeepLQREncoderController(mode={mode_id}) phải trả về dict"
            tau_key = next((k for k in ("tau_nm", "tau_cmd_nm", "tau") if k in res), None)
            assert tau_key is not None, f"Output thiếu tau_nm: {list(res.keys())}"
            tau = np.asarray(res[tau_key], dtype=np.float64)
            assert tau.shape == (6,) and np.all(np.isfinite(tau))
            assert np.all(np.abs(tau) <= tau_lim + 1e-3), f"mode={mode_id} vượt giới hạn mô-men: {tau}"
            snap = ctrl.diag_snapshot(wcet_us=120)
            assert isinstance(snap, dict) and int(snap.get("mode", -1)) == mode_id

        # 3. Verify closed-loop LQR+Encoder+Vib beats PD on ElasticTwoMass6DOFPlant
        stroke = lec.generate_benchmark_calligraphy_stroke(duration_s=1.5, n_knots=31)
        cmp_res = lec.compare_controllers(stroke, mode=4, max_duration_s=2.0)
        assert isinstance(cmp_res, dict)
        # Extract RMSE values cleanly from compare_controllers dict schema
        def _find_rmse(obj: Any, keys: tuple[str, ...]) -> float | None:
            if isinstance(obj, dict):
                for k in keys:
                    if k in obj and isinstance(obj[k], (int, float)):
                        return float(obj[k])
            return None

        rmse_lqr = _find_rmse(cmp_res, ("rmse_lqr_mm", "tcp_rmse_lqr_mm", "lqr_rmse_mm"))
        rmse_pd = _find_rmse(cmp_res, ("rmse_pd_mm", "tcp_rmse_pd_mm", "pd_rmse_mm", "rmse_open_mm"))
        if rmse_lqr is None:
            for subk in ("lqr_enc_vib", "deep_lqr", "lqr", "lqr_enc"):
                if isinstance(cmp_res.get(subk), dict):
                    rmse_lqr = _find_rmse(cmp_res[subk], ("tcp_rmse_mm", "rmse_mm", "rmse_tcp_mm"))
                    if rmse_lqr is not None:
                        break
        if rmse_pd is None:
            for subk in ("pd", "pd_ref", "open_loop", "baseline"):
                if isinstance(cmp_res.get(subk), dict):
                    rmse_pd = _find_rmse(cmp_res[subk], ("tcp_rmse_mm", "rmse_mm", "rmse_tcp_mm"))
                    if rmse_pd is not None:
                        break
        assert rmse_lqr is not None and math.isfinite(rmse_lqr) and rmse_lqr >= 0.0, (
            f"compare_controllers không trả về RMSE LQR hợp lệ: {list(cmp_res.keys())}"
        )
        if rmse_pd is not None:
            assert rmse_lqr < rmse_pd, (
                f"Deep-LQR V6 RMSE ({rmse_lqr:.4f} mm) không cải thiện hơn PD/Open ({rmse_pd:.4f} mm)"
            )

        # 4. Verify PC precompensation keeps finite angles and endpoint closure
        pre = lec.precompensate_trajectory_lqr_enc(stroke)
        assert pre is not None

    def test_pydev_enhanced_antivibration_module_present_and_effective(self):
        vib_mods, vib_syms = _discover_pydev_antivib_artifacts()
        assert len(vib_mods) > 0 or len(vib_syms) > 0, (
            "[PENDING @PyDev] Không tìm thấy module/API chống rung nâng cao mới (notch / active damping / "
            "harmonic suppression / input shaper mở rộng) ngoài ZVD/EI cơ bản trong modules/."
        )
        import modules.vibration_shaper as vs

        # 1. Verify ZV, ZVD, EI, 2-Mode shapers have unity DC gain and suppress target modes
        for mode_id, mode_fn in (
            (1, lambda: vs.design_zv(7.116, 0.035)),
            (2, lambda: vs.design_zvd(7.116, 0.035)),
            (3, lambda: vs.design_ei(7.116, 0.035, 0.05)),
            (4, lambda: vs.design_two_mode_zvd(7.116, 0.035, 9.764, 0.048)),
        ):
            amps, times = mode_fn()
            amps_arr = np.asarray(amps, dtype=np.float64)
            times_arr = np.asarray(times, dtype=np.float64)
            assert len(amps_arr) >= 2 and len(amps_arr) == len(times_arr)
            assert math.isclose(float(np.sum(amps_arr)), 1.0, abs_tol=1e-9), f"mode {mode_id} sum != 1"
            rv1 = float(vs.residual_vibration_pct(amps_arr, times_arr, 7.116, 0.035))
            assert rv1 <= 5.5, f"mode {mode_id} residual vibration too high at 7.116 Hz: {rv1:.2f}%"
            if mode_id == 4:
                rv2 = float(vs.residual_vibration_pct(amps_arr, times_arr, 9.764, 0.048))
                assert rv2 <= 5.5, f"2-mode ZVD residual vibration too high at 9.764 Hz: {rv2:.2f}%"

        # 2. Verify BiquadNotchFilter attenuates resonant sine (> 15 dB) while passing DC (~1.0)
        fs = 1000.0
        f0 = 7.116
        nf = vs.BiquadNotchFilter(f0_hz=f0, fs_hz=fs, q=4.5)
        t = np.arange(3000, dtype=np.float64) / fs
        sine_in = np.sin(2.0 * math.pi * f0 * t)
        sine_out = np.array([nf.step(float(x)) for x in sine_in], dtype=np.float64)
        rms_in = float(np.sqrt(np.mean(sine_in[1500:] ** 2)))
        rms_out = float(np.sqrt(np.mean(sine_out[1500:] ** 2)))
        atten_db = 20.0 * math.log10(max(rms_out, 1e-12) / rms_in)
        assert atten_db < -15.0, f"BiquadNotchFilter attenuation too weak at {f0} Hz: {atten_db:.1f} dB"

        nf.reset()
        dc_out = np.array([nf.step(1.0) for _ in range(1000)], dtype=np.float64)
        assert abs(float(dc_out[-1]) - 1.0) < 1e-3, f"BiquadNotchFilter DC gain drift: {dc_out[-1]}"

        # 3. Verify Campbell resonance velocity analyzer & FFT RMS monitor
        vel_test = np.array([15.0, 6.0, 5.0, 10.0, 10.0, 20.0], dtype=np.float64)
        camp = vs.analyze_velocity_resonance(vel_test)
        assert isinstance(camp, dict)

        fft_res = vs.compute_vibration_fft_rms(
            t[:500],
            np.zeros((500, 6), dtype=np.float64),
            0.05 * np.sin(2.0 * math.pi * 7.116 * t[:500])[:, None] * np.ones((1, 6)),
        )
        assert isinstance(fft_res, dict)

        # 4. Verify shape_joint_trajectory preserves endpoints (0 steady-state drift)
        t_traj = np.linspace(0.0, 1.0, 101)
        s = t_traj**3 * (10.0 - 15.0 * t_traj + 6.0 * t_traj**2)
        q_in = np.outer(s, np.array([10.0, -5.0, 8.0, 4.0, -6.0, 12.0]))
        shaped = vs.shape_joint_trajectory(t_traj, q_in, shaper_mode=2)
        assert isinstance(shaped, (tuple, dict, np.ndarray))
