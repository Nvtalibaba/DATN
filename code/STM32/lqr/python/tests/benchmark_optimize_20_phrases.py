"""Benchmark, Parameter Optimization & Cross-Robustness Suite across ALL 20 Vietnamese Calligraphy Trajectories.

Evaluates `E:\\DATN\\code\\STM32\\lqr_enocder\\python\\du_lieu_test\\01_chu_A.xlsx` ..
`20_cau_KHONG_CO_GI_QUY_HON_DOC_LAP_TU_DO.xlsx` on the full 1 kHz 2-mass 5-elastic-gearbox 6-DOF plant:

1. 5-Configuration Comparison on all 20 phrases:
   - `PD`: Fixed PD (`PDReferenceController`)
   - `LQR_Linear`: Linear Standard LQR (`StandardLQRController`, LQR-Nominal)
   - `DeepLQR_Enc`: Deep-LQR V6 + Encoder (`DeepLQREncoderController`, mode=3, flags=0x1F)
   - `DeepLQR_Enc_EI5`: Deep-LQR V6 + Encoder + PA7 EI 5% Shaper + Biquad Notch + Campbell Guard
                        (`mode=4, flags=0xFF, shaper=3, fn1=12.252 Hz, fn2=14.539 Hz, Q=4.5`)
   - `DeepLQR_Enc_2Mode`: Deep-LQR V6 + Encoder + PA7 2-Mode Shaper + Biquad Notch + Campbell Guard
                        (`mode=4, flags=0xFF, shaper=4, fn1=12.252 Hz, fn2=14.539 Hz, Q=4.5`)
   (Also mirrors `DeepLQR_Enc_EI5` as `DeepLQR_Enc_PA7` in `summary_4_configs` for full HMI compatibility.)

2. Parameter Optimization Grid Sweep across all 20 phrases:
   - `gain_scale` in `{0.6, 0.8, 1.0, 1.2}` x `shaper` in `{ZVD (2), EI 5% (3), 2-Mode (4)}`
   - Proves the Pareto-optimal operating point for:
     `RMSE_TCP (mm)`, `Peak_Vib (mm & deg)`, `Max_Tau_J3 <= 54.0 Nm`, and `T_cycle_s (s)`.

3. Cross-Robustness Stress Test (+/-15% Gearbox Stiffness x +/-15% Link Inertia/Payload Mass)
   directly on the 4 hardest extreme calligraphy phrases (`17..20`: dense consecutive diacritics,
   tight hooks/curls, dense pen-up/pen-down lifts, maximum-length 9-word sentence):
   - Corners: `nominal (1.00, 1.00)`, `soft_heavy (0.85, 1.15; dfn=-14.0%)`,
     `stiff_light (1.15, 0.85; dfn=+16.3%)`, `soft_light (0.85, 0.85)`, `stiff_heavy (1.15, 1.15)`.
   - Evaluates all 5 controllers (`PD`, `LQR_Linear`, `DeepLQR_Enc`, `DeepLQR_Enc_EI5`, `DeepLQR_Enc_2Mode`)
     with NOMINAL controller gains against the PERTURBED physical 2-mass 6-DOF plant.

4. Exports verified JSON report to:
   `E:\\DATN\\code\\STM32\\lqr_enocder\\python\\tests\\optimization_20_phrases_results.json`

Always run with `python -B` (zero `__pycache__`).
"""

from __future__ import annotations

import argparse
import concurrent.futures
import datetime as _dt
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Any

# Prevent bytecode & BLAS oversubscription inside worker processes
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

import numpy as np  # noqa: E402

TESTS_DIR = Path(__file__).resolve().parent
PYTHON_DIR = TESTS_DIR.parent
DU_LIEU_TEST_DIR = PYTHON_DIR / "du_lieu_test"
OUTPUT_JSON_PATH = TESTS_DIR / "optimization_20_phrases_results.json"

if str(PYTHON_DIR) not in sys.path:
    sys.path.insert(0, str(PYTHON_DIR))

from modules import dh_thuan  # noqa: E402
from modules import lqr_encoder_ctrl as lec  # noqa: E402
from modules import thong_so_robot as tsr  # noqa: E402
from modules import trajectory  # noqa: E402
from modules import vibration_shaper as vs  # noqa: E402

# PA7 verified modal parameters (synced 1:1 with STM32H723 v503/v504 & thong_so_nhung_stm32.json)
PA7_FN1_HZ = float(getattr(vs, "DEFAULT_FN1_HZ", 12.252))
PA7_ZETA1 = float(getattr(vs, "DEFAULT_ZETA1", 0.035))
PA7_FN2_HZ = float(getattr(vs, "DEFAULT_FN2_HZ", 14.539))
PA7_ZETA2 = float(getattr(vs, "DEFAULT_ZETA2", 0.035))
PA7_FN3_HZ = float(getattr(vs, "DEFAULT_FN3_HZ", 25.790))
PA7_J3_LOCAL_HZ = float(getattr(vs, "DEFAULT_F_J3_LOCAL_HZ", 16.600))
PA7_NOTCH_Q = float(getattr(vs, "DEFAULT_NOTCH_Q", 4.5))

TAU_J3_BUDGET_NM = 54.0

GAIN_SCALE_GRID = (0.6, 0.8, 1.0, 1.2)
SHAPER_GRID = (
    ("ZVD", 2),
    ("EI5%", 3),
    ("2-Mode", 4),
)

CONFIG_5_ORDER = ("PD", "LQR_Linear", "DeepLQR_Enc", "DeepLQR_Enc_EI5", "DeepLQR_Enc_2Mode")
V505_ISO9283_CONFIG_5_ORDER = ("PD", "LQR_Linear", "DeepLQR_Enc", "DeepLQR_Enc_PA7", "V505_Full_Hybrid")
V505_ISO9283_SHAPER_MODE = 4
V505_ISO9283_GAIN_SCALE = 1.2
V505_ISO9283_V504_VIB_FLAGS = 0x07
V505_ISO9283_V505_VIB_FLAGS = 0x77
V505_ISO9283_WINDOW_S = 4.0
RATED_TR_NM = tuple(float(x) for x in tsr.GEARBOX_RATED_TR_NM)
CATEGORY_ORDER = ("short", "medium", "long", "extra_long")

PHRASE_SPECS = (
    ("01_chu_A.xlsx", "A", "short"),
    ("02_chu_D_gach.xlsx", "Đ", "short"),
    ("03_chu_U_moc.xlsx", "Ư", "short"),
    ("04_chu_X.xlsx", "X", "short"),
    ("05_tu_TAM.xlsx", "TÂM", "medium"),
    ("06_tu_DUC.xlsx", "ĐỨC", "medium"),
    ("07_tu_PHUC.xlsx", "PHÚC", "medium"),
    ("08_tu_NHAN.xlsx", "NHẪN", "medium"),
    ("09_cum_VIET_NAM.xlsx", "VIỆT NAM", "long"),
    ("10_cum_BACH_KHOA.xlsx", "BÁCH KHOA", "long"),
    ("11_cau_TOI_YEU_VIET_NAM.xlsx", "TÔI YÊU VIỆT NAM", "long"),
    ("12_cau_UONG_NUOC_NHO_NGUON.xlsx", "UỐNG NƯỚC NHỚ NGUỒN", "extra_long"),
    ("13_tu_TRI_TUE.xlsx", "TRÍ TUỆ", "medium"),
    ("14_cum_DA_NANG.xlsx", "ĐÀ NẴNG", "long"),
    ("15_cau_HOC_HOC_NUA_HOC_MAI.xlsx", "HỌC HỌC NỮA HỌC MÃI", "extra_long"),
    ("16_cau_DOAN_KET_THANH_CONG.xlsx", "ĐOÀN KẾT THÀNH CÔNG", "extra_long"),
    ("17_cum_TIENG_VIET_NGAN_NAM.xlsx", "TIẾNG VIỆT NGÀN NĂM", "long"),
    ("18_cum_RONG_BAY_PHUONG_MUA.xlsx", "RỒNG BAY PHƯỢNG MÚA", "long"),
    ("19_cau_NHAT_TU_VI_SU_BAN_TU_VI_SU.xlsx", "NHẤT TỰ VI SƯ BÁN TỰ VI SƯ", "extra_long"),
    ("20_cau_KHONG_CO_GI_QUY_HON_DOC_LAP_TU_DO.xlsx", "KHÔNG CÓ GÌ QUÝ HƠN ĐỘC LẬP TỰ DO", "extra_long"),
)

# Hardest extreme calligraphy stress phrases tested under +/-15% stiffness & +/-15% payload/inertia
ROBUSTNESS_FILES = (
    "17_cum_TIENG_VIET_NGAN_NAM.xlsx",
    "18_cum_RONG_BAY_PHUONG_MUA.xlsx",
    "19_cau_NHAT_TU_VI_SU_BAN_TU_VI_SU.xlsx",
    "20_cau_KHONG_CO_GI_QUY_HON_DOC_LAP_TU_DO.xlsx",
)

# (corner_key, label, stiffness_scale, payload_scale)
ROBUSTNESS_CORNERS = (
    ("nominal", "Nominal (k=1.00, m=1.00, dfn=0.0%)", 1.00, 1.00),
    ("soft_heavy", "Soft+Heavy (k=0.85, m=1.15, dfn=-14.0%)", 0.85, 1.15),
    ("stiff_light", "Stiff+Light (k=1.15, m=0.85, dfn=+16.3%)", 1.15, 0.85),
    ("soft_light", "Soft+Light (k=0.85, m=0.85, dfn=0.0%)", 0.85, 0.85),
    ("stiff_heavy", "Stiff+Heavy (k=1.15, m=1.15, dfn=0.0%)", 1.15, 1.15),
)


def _get_synced_dh_params() -> tuple[tuple[float, ...], tuple[float, ...], tuple[float, ...]]:
    """Read synced 6-DOF DH parameters from `lqr_encoder_ctrl` (fallback `thong_so_robot`)."""
    a_src = getattr(lec, "LQR_DH_A_MM", None)
    d_src = getattr(lec, "LQR_DH_D_MM", None)
    alpha_src = getattr(lec, "LQR_DH_ALPHA_DEG", None)
    a_mm = tuple(float(x) for x in (a_src if a_src is not None else tsr.A_MM))
    d_mm = tuple(float(x) for x in (d_src if d_src is not None else tsr.D_MM))
    alpha_rad = tuple(
        math.radians(float(x))
        for x in (alpha_src if alpha_src is not None else tsr.ALPHA_DO)
    )
    return a_mm, d_mm, alpha_rad


def _highpass_1st_order(sig: np.ndarray, fc_hz: float = 3.5, fs_hz: float = 1000.0) -> np.ndarray:
    """First-order DC-blocking / structural-band HPF isolating elastic vibration (>3.5 Hz)."""
    alpha = 1.0 / (1.0 + 2.0 * math.pi * fc_hz / fs_hz)
    out = np.zeros_like(sig, dtype=np.float64)
    if len(sig) < 2:
        return out
    y_prev = np.zeros(sig.shape[1:], dtype=np.float64)
    x_prev = sig[0]
    for k in range(1, len(sig)):
        x = sig[k]
        y = alpha * (y_prev + x - x_prev)
        out[k] = y
        y_prev = y
        x_prev = x
    return out


def _fk_tcp_batch_mm(q_rad: np.ndarray) -> np.ndarray:
    """Shared SSOT 6-DOF DH FK delegating directly to `modules.dh_thuan.fk_tcp_batch`."""
    q = np.asarray(q_rad, dtype=np.float64)
    squeeze = q.ndim == 1
    pos = np.asarray(dh_thuan.fk_tcp_batch(q[None, :] if squeeze else q), dtype=np.float64)
    return pos[0] if squeeze else pos


def _step_perturbed_torque_1ms(
    plant: lec.ElasticTwoMass6DOFPlant,
    tau_motor_nm: np.ndarray,
    payload_scale: float = 1.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Step the 2-mass 5-elastic-gearbox plant with optional payload/inertia/gravity scaling.

    When `payload_scale == 1.0`, delegates directly to `plant.step_torque_1ms` (bit-identical).
    When `payload_scale != 1.0`, scales link inertia matrix `M_l` and gravity torque vector `G_l`
    by `payload_scale` while keeping motor rotor inertia unchanged (physically faithful payload/mass shift).
    """
    if abs(payload_scale - 1.0) < 1e-12:
        return plant.step_torque_1ms(tau_motor_nm)

    w = plant._w
    q_l = plant.q_l
    dq_l = plant.dq_l
    q_m = plant.q_m
    dq_m = plant.dq_m
    j_rot = plant.j_rotor
    ks = plant.ks
    bl_h = plant.bl_half
    damp = plant.damp
    fric = plant.fric
    strib = plant.strib
    c_gb = plant.c_gb
    tlim_plant = plant.tlim_plant
    home_sag = plant._home_sag
    substeps = plant.substeps

    M_l, G_l64 = lec._eval_M6_G6_fast_f64(np.minimum(np.maximum(q_l, -6.5), 6.5), w, np)
    M_l = M_l * payload_scale
    G_l64 = G_l64 * payload_scale

    idx6 = w["IDX6"]
    M_lk = M_l.copy()
    M_lk[idx6, idx6] = np.maximum(M_l[idx6, idx6] - j_rot, w["PLANT_DIAG_MIN"])
    dt_sub = lec.LQR_TS_S / float(substeps)
    h2 = dt_sub * dt_sub
    j_eff = np.maximum(j_rot, 2.5e-5)
    half_bl = 0.5 * bl_h
    rhs_drive = np.minimum(np.maximum(np.asarray(tau_motor_nm, dtype=np.float64), -tlim_plant), tlim_plant)

    for _ in range(substeps):
        delta = (q_m - q_l) + home_sag
        abs_d = np.abs(delta)
        d_eff = np.sign(delta) * np.maximum(abs_d - bl_h, 0.0)
        r3 = min((abs(float(d_eff[2])) / 0.008) ** 2, 1.0)
        ks_2 = ks[2] * (1.0 + 0.82 * r3)
        k_act = np.where(abs_d >= bl_h, ks, 0.0)
        if abs_d[2] >= bl_h[2]:
            k_act[2] = ks_2
        c_act = np.where(abs_d >= half_bl, c_gb, 0.15 * c_gb)
        tau_gb0 = ks * d_eff
        tau_gb0[2] = ks_2 * d_eff[2]
        a_gb = dt_sub * c_act + h2 * k_act

        rhs_m = j_eff * dq_m + dt_sub * (rhs_drive - tau_gb0)
        denom_m = j_eff + a_gb
        a_eff = (a_gb * j_eff) / denom_m
        vn = dq_l / lec.LQR_STRIBECK_VS_RAD_S
        tau_f = damp * dq_l + (fric + 0.55 * strib * np.exp(-(vn * vn))) * np.tanh(55.0 * dq_l)
        M_imp = M_lk.copy()
        M_imp[idx6, idx6] += dt_sub * damp + a_eff
        rhs_l = M_lk @ dq_l + dt_sub * (tau_gb0 - G_l64 - tau_f) + (a_gb / denom_m) * rhs_m
        dq_l = np.linalg.solve(M_imp, rhs_l)
        dq_m = (rhs_m + a_gb * dq_l) / denom_m
        q_m = q_m + dt_sub * dq_m
        q_l = q_l + dt_sub * dq_l

    plant.q_l, plant.dq_l, plant.q_m, plant.dq_m = q_l, dq_l, q_m, dq_m
    plant._q_cmd_prev = q_m.copy()
    return q_l.copy(), dq_l.copy()


def _extract_active_window(
    pts_arr: np.ndarray,
    d1_dur_s: float,
    window_s: float = 4.0,
) -> tuple[np.ndarray, float, float]:
    """Select the highest-dynamic active calligraphy writing window of duration `window_s`."""
    t = pts_arr[:, 0]
    t_total = float(t[-1] - t[0])
    if t_total <= window_s + 0.1:
        win = pts_arr.copy()
        win[:, 0] -= win[0, 0]
        return win, 0.0, t_total

    q = pts_arr[:, 1:7]
    dt = np.maximum(np.diff(t), 1e-4)
    dq = np.diff(q, axis=0) / dt[:, None]
    ddq = np.diff(dq, axis=0) / np.maximum(0.5 * (dt[1:] + dt[:-1]), 1e-4)[:, None]
    energy = np.sum(ddq * ddq, axis=1)

    t_start_min = max(0.0, min(d1_dur_s, t_total - window_s))
    t_start_max = max(t_start_min, t_total - window_s)
    best_t0 = t_start_min
    best_score = -1.0
    for c_t0 in np.linspace(t_start_min, t_start_max, 14):
        mask = (t[1:-1] >= c_t0) & (t[1:-1] <= c_t0 + window_s)
        if np.any(mask):
            sc = float(np.mean(energy[mask]))
            if sc > best_score:
                best_score = sc
                best_t0 = float(c_t0)

    sel = (t >= best_t0 - 1e-9) & (t <= best_t0 + window_s + 1e-9)
    win = pts_arr[sel].copy()
    if len(win) < 10:
        win = pts_arr[: min(len(pts_arr), 500)].copy()
    win[:, 0] -= win[0, 0]
    return win, best_t0, float(win[-1, 0])


def _resample_window_1khz(
    t_s: np.ndarray,
    q_deg: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Resample (t_s, q_deg) to uniform 1 kHz grid with smooth derivatives."""
    dur = float(t_s[-1] - t_s[0])
    n = max(11, int(round(dur * 1000.0)) + 1)
    t_1khz = np.linspace(0.0, dur, n, dtype=np.float64)
    q_1khz = np.column_stack([np.interp(t_1khz, t_s - t_s[0], q_deg[:, j]) for j in range(6)])
    q_rad = np.radians(q_1khz)
    dq_rad = np.gradient(q_rad, 0.001, axis=0)
    ddq_rad = np.gradient(dq_rad, 0.001, axis=0)
    return t_1khz, q_1khz, q_rad, dq_rad, ddq_rad


def _shaper_delay_s(shaper_mode: int) -> float:
    """Exact duration (last impulse time) added by the PA7 input shaper."""
    if shaper_mode == 0 or shaper_mode == 5:
        return 0.0
    info = vs.design_shaper(
        shaper_mode,
        fn1_hz=PA7_FN1_HZ,
        zeta1=PA7_ZETA1,
        fn2_hz=PA7_FN2_HZ,
        zeta2=PA7_ZETA2,
        dt=None,
        use_zss=False,
        v_tol=0.05,
    )
    if isinstance(info, dict):
        return float(info.get("duration_s", 0.0))
    _, times = info
    return float(times[-1]) if len(times) else 0.0


def _apply_pa7_shaper_and_campbell(
    t_orig: np.ndarray,
    q_orig_deg: np.ndarray,
    *,
    shaper_mode: int,
    use_campbell: bool,
    notch_enable: bool,
) -> tuple[np.ndarray, np.ndarray, float, float]:
    """Apply PA7 input shaper + optional Campbell speed guard scaling to a joint trajectory."""
    dt = np.maximum(np.diff(t_orig), 1e-4)
    dq_deg_s = np.diff(q_orig_deg, axis=0) / dt[:, None]
    v_p90 = np.percentile(np.abs(dq_deg_s), 90, axis=0)
    camp = vs.analyze_velocity_resonance(
        v_p90,
        fn1_hz=PA7_FN1_HZ,
        fn2_hz=PA7_FN2_HZ,
        fn3_hz=PA7_FN3_HZ,
        zeta=PA7_ZETA1,
        ppr=tsr.MOTOR_PULSES_PER_REV,
        gear_ratios=tsr.GEAR_RATIOS,
        f_j3_local_hz=PA7_J3_LOCAL_HZ,
    )
    safe_scale = float(camp.get("safe_feed_scale", 1.0)) if use_campbell else 1.0
    safe_scale = max(0.75, min(1.0, safe_scale))

    t_scaled = (t_orig - t_orig[0]) / safe_scale

    if shaper_mode in (1, 2, 3, 4):
        t_sh, q_sh, _ = vs.shape_joint_trajectory(
            t_scaled,
            q_orig_deg,
            shaper_mode=shaper_mode,
            fn1_hz=PA7_FN1_HZ,
            zeta1=PA7_ZETA1,
            fn2_hz=PA7_FN2_HZ,
            zeta2=PA7_ZETA2,
            notch_enable=notch_enable,
            notch_q=PA7_NOTCH_Q,
        )
        return (
            np.asarray(t_sh, dtype=np.float64),
            np.asarray(q_sh, dtype=np.float64),
            safe_scale,
            _shaper_delay_s(shaper_mode),
        )

    return t_scaled, q_orig_deg.copy(), safe_scale, 0.0


def _simulate_single_config(
    t_s: np.ndarray,
    q_deg: np.ndarray,
    *,
    kind: str,  # "pd" | "lqr_linear" | "deep_lqr_enc" | "deep_lqr_enc_pa7"
    gain_scale: float = 1.0,
    shaper_mode: int = 0,
    notch_enable: bool = False,
    use_campbell: bool = False,
    stiffness_scale: float = 1.0,
    payload_scale: float = 1.0,
) -> dict[str, Any]:
    """Run one 1 kHz closed-loop simulation on `ElasticTwoMass6DOFPlant` (nominal or perturbed)."""
    if kind == "deep_lqr_enc_pa7":
        # F08: mode=4 already applies the 5-biquad Notch on w_trim inside DeepLQREncoderController;
        # keep reference-path notch disabled (notch_enable=False) to prevent double-notch distortion.
        t_cmd, q_cmd_deg, camp_scale, sh_delay = _apply_pa7_shaper_and_campbell(
            t_s, q_deg, shaper_mode=shaper_mode, use_campbell=use_campbell, notch_enable=False
        )
    else:
        t_cmd, q_cmd_deg, camp_scale, sh_delay = t_s - t_s[0], q_deg, 1.0, 0.0

    t_1khz, q_ref_deg, q_ref_rad, dq_ref_rad, ddq_ref_rad = _resample_window_1khz(t_cmd, q_cmd_deg)
    n = len(t_1khz)
    motor_ppr = int(round(tsr.MOTOR_PULSES_PER_REV))

    plant = lec.ElasticTwoMass6DOFPlant(q_ref_deg[0], substeps_per_ms=2, zeroed_home_sag=True)
    if abs(stiffness_scale - 1.0) > 1e-12 or abs(payload_scale - 1.0) > 1e-12:
        plant.ks = plant.ks * float(stiffness_scale)
        plant.c_gb = plant.c_gb * math.sqrt(float(stiffness_scale))
        plant.g_home = plant.g_home * float(payload_scale)
        plant.reset(q_ref_deg[0])

    if kind == "pd":
        ctrl = lec.PDReferenceController(motor_ppr=motor_ppr)
        ctrl.reset(q_ref_deg[0])
    elif kind == "lqr_linear":
        ctrl = lec.StandardLQRController(gain_scale=gain_scale, motor_ppr=motor_ppr)
        ctrl.reset(q_ref_deg[0])
    elif kind == "deep_lqr_enc":
        ctrl = lec.DeepLQREncoderController(
            mode=3,
            flags=0x1F,
            gain_scale=gain_scale,
            motor_ppr=motor_ppr,
            notch_fn1_hz=PA7_FN1_HZ,
            notch_fn2_hz=PA7_FN2_HZ,
            notch_q=PA7_NOTCH_Q,
        )
        ctrl.reset(q_ref_deg[0])
    else:
        ctrl = lec.DeepLQREncoderController(
            mode=4,
            flags=0xFF,
            gain_scale=gain_scale,
            motor_ppr=motor_ppr,
            notch_fn1_hz=PA7_FN1_HZ,
            notch_fn2_hz=PA7_FN2_HZ,
            notch_q=PA7_NOTCH_Q,
        )
        ctrl.reset(q_ref_deg[0])

    q_link_rad = np.empty((n, 6), dtype=np.float64)
    q_motor_rad = np.empty((n, 6), dtype=np.float64)
    tau_nm = np.empty((n, 6), dtype=np.float64)

    is_deep = kind in ("deep_lqr_enc", "deep_lqr_enc_pa7")
    for k in range(n):
        enc_k = plant.enc_counts()
        qr = q_ref_rad[k]
        dqr = dq_ref_rad[k]
        ddqr = ddq_ref_rad[k]
        if is_deep:
            qp1 = q_ref_rad[k + 1] if (k + 1) < n else q_ref_rad[-1]
            qp2 = q_ref_rad[k + 2] if (k + 2) < n else q_ref_rad[-1]
            out = ctrl.step_1khz_rad(qr, dqr, ddqr, q_ref_p1_rad=qp1, q_ref_p2_rad=qp2, enc_counts=enc_k)
        else:
            out = ctrl.step_1khz_rad(qr, dqr, ddqr, enc_counts=enc_k)
        tau_k = out["tau_nm"]
        ql, _ = _step_perturbed_torque_1ms(plant, tau_k, payload_scale=payload_scale)
        q_link_rad[k] = ql
        q_motor_rad[k] = plant.q_m
        tau_nm[k] = tau_k

    tcp_ref_mm = _fk_tcp_batch_mm(q_ref_rad)
    tcp_link_mm = _fk_tcp_batch_mm(q_link_rad)
    err_vec_mm = tcp_link_mm - tcp_ref_mm
    err_norm_mm = np.linalg.norm(err_vec_mm, axis=1)

    rmse_tcp_mm = float(np.sqrt(np.mean(err_norm_mm * err_norm_mm)))
    max_err_tcp_mm = float(np.max(err_norm_mm))

    hp_tcp = _highpass_1st_order(err_vec_mm, fc_hz=3.5, fs_hz=1000.0)
    hp_tcp_norm = np.linalg.norm(hp_tcp, axis=1)
    s0 = min(50, n // 4)
    peak_vib_mm = float(np.max(hp_tcp_norm[s0:])) if n > s0 else float(np.max(hp_tcp_norm))
    rms_vib_mm = float(np.sqrt(np.mean(hp_tcp_norm[s0:] ** 2))) if n > s0 else 0.0

    twist_deg = np.degrees(q_link_rad - q_motor_rad)
    hp_twist_deg = _highpass_1st_order(twist_deg, fc_hz=3.5, fs_hz=1000.0)
    peak_vib_deg = float(np.max(np.abs(hp_twist_deg[s0:]))) if n > s0 else 0.0
    rms_vib_deg = float(np.sqrt(np.mean(hp_twist_deg[s0:] ** 2))) if n > s0 else 0.0

    max_tau_axes_nm = [round(float(np.max(np.abs(tau_nm[:, j]))), 3) for j in range(6)]
    max_tau_j3_nm = max_tau_axes_nm[2]
    rms_tau_j3_nm = float(np.sqrt(np.mean(tau_nm[:, 2] ** 2)))
    is_stable = bool(np.all(np.isfinite(err_norm_mm)) and max_err_tcp_mm < 150.0)

    return {
        "rmse_tcp_mm": round(rmse_tcp_mm, 4),
        "max_err_tcp_mm": round(max_err_tcp_mm, 4),
        "peak_vib_mm": round(peak_vib_mm, 4),
        "rms_vib_mm": round(rms_vib_mm, 4),
        "peak_vib_deg": round(peak_vib_deg, 5),
        "rms_vib_deg": round(rms_vib_deg, 5),
        "max_tau_j3_nm": round(max_tau_j3_nm, 3),
        "rms_tau_j3_nm": round(rms_tau_j3_nm, 3),
        "max_tau_axes_nm": max_tau_axes_nm,
        "tau_j3_ok": bool(max_tau_j3_nm <= TAU_J3_BUDGET_NM),
        "stable": is_stable,
        "campbell_scale": round(camp_scale, 4),
        "shaper_delay_s": round(sh_delay, 4),
        "sim_steps": int(n),
    }


def _evaluate_one_phrase(spec: tuple[str, str, str]) -> dict[str, Any]:
    """Worker: plan one phrase, evaluate 5 configs + 12 grid pts (+ +/-15% robustness on 17..20)."""
    fname, text_label, category = spec
    xlsx_path = DU_LIEU_TEST_DIR / fname
    t_wall0 = time.perf_counter()

    plan = trajectory.plan_trajectory_for_ui(
        str(xlsx_path),
        spacing_mm=2.0,
        v_max_rps=tsr.SAFE_MOTOR_RPS_45V,
        a_max_rps2=tsr.SAFE_MOTOR_ACCEL_RPS2_45V,
        motor_ppr=tsr.MOTOR_PULSES_PER_REV,
        use_pvt=True,
        dt_s=0.010,
    )
    pts_arr = np.asarray(plan["points"], dtype=np.float64)
    t_cycle_base_s = float(plan["total_time_s"])
    d1_dur_s = float(plan.get("d1_time_s", min(3.0, 0.15 * t_cycle_base_s)))
    pvt_segs = plan.get("pvt_segments") or []
    sum_dp = [int(sum(int(s[1][j]) for s in pvt_segs)) for j in range(6)] if pvt_segs else [0] * 6

    win_arr, win_t0, win_dur = _extract_active_window(pts_arr, d1_dur_s, window_s=4.0)
    t_w = win_arr[:, 0]
    q_w = win_arr[:, 1:7]

    # 1. Compare 5 architectures (PD, LQR-Nominal, Deep-LQR V6, Deep-LQR+EI5%, Deep-LQR+2-Mode)
    c_pd = _simulate_single_config(t_w, q_w, kind="pd", gain_scale=1.0)
    c_pd["cycle_time_s"] = round(t_cycle_base_s, 3)

    c_lqr = _simulate_single_config(t_w, q_w, kind="lqr_linear", gain_scale=1.0)
    c_lqr["cycle_time_s"] = round(t_cycle_base_s, 3)

    c_deep = _simulate_single_config(t_w, q_w, kind="deep_lqr_enc", gain_scale=1.0)
    c_deep["cycle_time_s"] = round(t_cycle_base_s, 3)

    c_ei5 = _simulate_single_config(
        t_w, q_w, kind="deep_lqr_enc_pa7", gain_scale=1.0, shaper_mode=3, notch_enable=False, use_campbell=True
    )
    c_ei5["cycle_time_s"] = round(t_cycle_base_s / c_ei5["campbell_scale"] + c_ei5["shaper_delay_s"], 3)

    c_2mode = _simulate_single_config(
        t_w, q_w, kind="deep_lqr_enc_pa7", gain_scale=1.0, shaper_mode=4, notch_enable=False, use_campbell=True
    )
    c_2mode["cycle_time_s"] = round(t_cycle_base_s / c_2mode["campbell_scale"] + c_2mode["shaper_delay_s"], 3)

    # 2. Grid Sweep: gain_scale {0.6, 0.8, 1.0, 1.2} x shaper {ZVD (2), EI5% (3), 2-Mode (4)}
    grid_results: dict[str, dict[str, Any]] = {}
    for g_scale in GAIN_SCALE_GRID:
        for sh_name, sh_mode in SHAPER_GRID:
            key = f"g{g_scale:.1f}_{sh_name}"
            if abs(g_scale - 1.0) < 1e-9 and sh_mode == 3:
                m = dict(c_ei5)
            elif abs(g_scale - 1.0) < 1e-9 and sh_mode == 4:
                m = dict(c_2mode)
            else:
                m = _simulate_single_config(
                    t_w,
                    q_w,
                    kind="deep_lqr_enc_pa7",
                    gain_scale=g_scale,
                    shaper_mode=sh_mode,
                    notch_enable=False,
                    use_campbell=True,
                )
                m["cycle_time_s"] = round(t_cycle_base_s / m["campbell_scale"] + m["shaper_delay_s"], 3)
            m["gain_scale"] = g_scale
            m["shaper_name"] = sh_name
            m["shaper_mode"] = sh_mode
            grid_results[key] = m

    # 3. Cross-robustness (+/-15% stiffness & +/-15% payload/inertia) on hardest stress phrases
    robustness: dict[str, dict[str, Any]] | None = None
    if fname in ROBUSTNESS_FILES:
        robustness = {}
        nominal_map = {
            "PD": c_pd,
            "LQR_Linear": c_lqr,
            "DeepLQR_Enc": c_deep,
            "DeepLQR_Enc_EI5": c_ei5,
            "DeepLQR_Enc_2Mode": c_2mode,
        }
        for c_key, c_lbl, k_sc, m_sc in ROBUSTNESS_CORNERS:
            if c_key == "nominal":
                robustness[c_key] = {
                    "label": c_lbl,
                    "stiffness_scale": k_sc,
                    "payload_scale": m_sc,
                    "fn_shift_pct": 0.0,
                    "controllers": {k: dict(v) for k, v in nominal_map.items()},
                }
            else:
                fn_shift_pct = round((math.sqrt(k_sc / m_sc) - 1.0) * 100.0, 2)
                c_res: dict[str, Any] = {}
                c_res["PD"] = _simulate_single_config(
                    t_w, q_w, kind="pd", gain_scale=1.0, stiffness_scale=k_sc, payload_scale=m_sc
                )
                c_res["LQR_Linear"] = _simulate_single_config(
                    t_w, q_w, kind="lqr_linear", gain_scale=1.0, stiffness_scale=k_sc, payload_scale=m_sc
                )
                c_res["DeepLQR_Enc"] = _simulate_single_config(
                    t_w, q_w, kind="deep_lqr_enc", gain_scale=1.0, stiffness_scale=k_sc, payload_scale=m_sc
                )
                c_res["DeepLQR_Enc_EI5"] = _simulate_single_config(
                    t_w,
                    q_w,
                    kind="deep_lqr_enc_pa7",
                    gain_scale=1.0,
                    shaper_mode=3,
                    notch_enable=False,
                    use_campbell=True,
                    stiffness_scale=k_sc,
                    payload_scale=m_sc,
                )
                c_res["DeepLQR_Enc_2Mode"] = _simulate_single_config(
                    t_w,
                    q_w,
                    kind="deep_lqr_enc_pa7",
                    gain_scale=1.0,
                    shaper_mode=4,
                    notch_enable=False,
                    use_campbell=True,
                    stiffness_scale=k_sc,
                    payload_scale=m_sc,
                )
                robustness[c_key] = {
                    "label": c_lbl,
                    "stiffness_scale": k_sc,
                    "payload_scale": m_sc,
                    "fn_shift_pct": fn_shift_pct,
                    "controllers": c_res,
                }

    elapsed_s = time.perf_counter() - t_wall0
    v505_iso_entry = _evaluate_v505_iso9283_on_window(
        fname, text_label, category, win_arr, win_t0, win_dur
    )
    return {
        "file": fname,
        "text": text_label,
        "category": category,
        "planned_cycle_time_s": round(t_cycle_base_s, 3),
        "pvt_segments": len(pvt_segs),
        "pvt_zero_drift": bool(sum_dp == [0] * 6),
        "eval_window_start_s": round(win_t0, 3),
        "eval_window_dur_s": round(win_dur, 3),
        "compare_4_configs": {
            "PD": c_pd,
            "LQR_Linear": c_lqr,
            "DeepLQR_Enc": c_deep,
            "DeepLQR_Enc_PA7": c_ei5,
        },
        "compare_5_configs": {
            "PD": c_pd,
            "LQR_Linear": c_lqr,
            "DeepLQR_Enc": c_deep,
            "DeepLQR_Enc_EI5": c_ei5,
            "DeepLQR_Enc_2Mode": c_2mode,
        },
        "grid_sweep": grid_results,
        "robustness_corners": robustness,
        "improvement_pa7_vs_pd_rmse_pct": round((1.0 - c_ei5["rmse_tcp_mm"] / max(c_pd["rmse_tcp_mm"], 1e-9)) * 100.0, 2),
        "improvement_pa7_vs_lqr_rmse_pct": round((1.0 - c_ei5["rmse_tcp_mm"] / max(c_lqr["rmse_tcp_mm"], 1e-9)) * 100.0, 2),
        "improvement_pa7_vs_deep_vib_pct": round((1.0 - c_ei5["peak_vib_mm"] / max(c_deep["peak_vib_mm"], 1e-9)) * 100.0, 2),
        "improvement_2mode_vs_deep_vib_pct": round((1.0 - c_2mode["peak_vib_mm"] / max(c_deep["peak_vib_mm"], 1e-9)) * 100.0, 2),
        "wall_time_s": round(elapsed_s, 2),
        "_v505_iso9283_entry": v505_iso_entry,
    }


def _apply_physical_grav_sag(q_link_deg: np.ndarray) -> np.ndarray:
    """Apply physical static gravity sag (K_j^-1 * tau_g - delta_s_gb) synced 1:1 with Wave 1/2 engine."""
    q_rad = np.radians(np.asarray(q_link_deg, dtype=np.float64))
    if hasattr(lec, "_load_ext"):
        lec._load_ext()
    w = lec._load_weights()
    _, g_ql = lec._eval_M6_G6_batch_f64(q_rad, w, np)
    g_home_row = np.asarray(lec.G_HOME_NM, dtype=np.float64)[None, :]
    s_gb_rel = lec._gb_grav_deflection_batch(g_ql, np) - lec._gb_grav_deflection_batch(g_home_row, np)
    return q_rad - (w["V505_KJ_INV_F64"] * g_ql - s_gb_rel)


def _pack_iso9283_cfg_metrics(
    iso: dict[str, Any],
    max_tau_axes_nm: list[float] | tuple[float, ...],
    extra_arrays: tuple[np.ndarray, ...] = (),
) -> dict[str, Any]:
    """Pack per-controller ISO 9283 + gravity sag + T_R safety metrics."""
    tau_axes = [float(x) for x in max_tau_axes_nm]
    max_tau_j3 = tau_axes[2]
    j3_pct_tr = (max_tau_j3 / RATED_TR_NM[2]) * 100.0
    all_axes_within_tr = all(
        math.isfinite(tau_axes[j]) and (tau_axes[j] <= RATED_TR_NM[j] + 1.0e-6)
        for j in range(6)
    )
    metric_keys = (
        "rmse_tcp_mm",
        "max_err_tcp_mm",
        "at_path_accuracy_mm",
        "co_corner_overshoot_mm",
        "delta_z_sag_rms_mm",
        "delta_z_sag_max_mm",
        "peak_vib_mm",
    )
    scalars_finite = all(math.isfinite(float(iso[k])) for k in metric_keys) and all(
        math.isfinite(v) for v in tau_axes
    )
    arrays_finite = all(bool(np.all(np.isfinite(a))) for a in extra_arrays)
    return {
        "rmse_tcp_mm": round(float(iso["rmse_tcp_mm"]), 4),
        "max_err_tcp_mm": round(float(iso["max_err_tcp_mm"]), 4),
        "at_path_accuracy_mm": round(float(iso["at_path_accuracy_mm"]), 4),
        "co_corner_overshoot_mm": round(float(iso["co_corner_overshoot_mm"]), 4),
        "delta_z_sag_rms_mm": round(float(iso["delta_z_sag_rms_mm"]), 4),
        "delta_z_sag_max_mm": round(float(iso["delta_z_sag_max_mm"]), 4),
        "peak_vib_mm": round(float(iso["peak_vib_mm"]), 4),
        "max_tau_j3_nm": round(max_tau_j3, 3),
        "j3_pct_tr": round(j3_pct_tr, 2),
        "max_tau_axes_nm": [round(v, 3) for v in tau_axes],
        "all_axes_within_tr": bool(all_axes_within_tr),
        "all_finite": bool(scalars_finite and arrays_finite),
    }


def _evaluate_v505_iso9283_on_window(
    fname: str,
    text_label: str,
    category: str,
    win_arr: np.ndarray,
    win_t0: float,
    win_dur: float,
) -> dict[str, Any]:
    """Evaluate 5-config Wave 1/2 ISO 9283 & physical gravity sag comparison on the active writing window.

    Matches STM32H723 firmware v509 (`lqr_enc_vib.c`) & `lqr_encoder_ctrl.simulate_v505_closed_loop` 100%:
    - PD, LQR_Linear, DeepLQR_Enc with physical gravity sag (`K_j^-1 * tau_g - delta_s_gb`)
    - DeepLQR_Enc_PA7 (v504 PA7 0x07): mode=4, flags=0xFF, gain_scale=1.2, shaper=4 (2-Mode on q_ref, 5-biquad Notch on w_trim), vib_flags=0x07
    - V505_Full_Hybrid (v509 0x77): mode=4, flags=0xFF, gain_scale=1.2, shaper=4 (2-Mode on q_ref, 5-biquad Notch on w_trim), vib_flags=0x77,
      v509 tuned LuGre (LPF=0.52, veps_scale=1.20, kep=20.0) + Parallel 3-state EKF (ev_blend=0.16, lambda_d=0.940, gamma_scale=0.60), F13 250 ms warm-start settling + compliance pre-seed
    """
    motor_ppr = float(tsr.MOTOR_PULSES_PER_REV)
    comp = lec.compare_controllers(
        win_arr,
        motor_ppr=motor_ppr,
        flags=0xFF,
        gain_scale=V505_ISO9283_GAIN_SCALE,
        axis_kp_scale=(1.0,) * 6,
        mode=4,
        max_duration_s=None,
    )
    t_s = np.asarray(comp["t_s"], dtype=np.float64)
    q_ref_base = np.asarray(comp["q_ref_deg"], dtype=np.float64)
    q_ref_base_rad = np.radians(q_ref_base)
    tcp_ref_mm = np.asarray(comp["tcp_ref_mm"], dtype=np.float64)
    tau_pd_nm = np.asarray(comp["tau_pd_nm"], dtype=np.float64)
    tau_lqr_nm = np.asarray(comp["tau_lqr_nm"], dtype=np.float64)
    tau_deep_nm = np.asarray(comp["tau_deep_nm"], dtype=np.float64)

    q_pd_phys_rad = _apply_physical_grav_sag(comp["q_link_pd_deg"])
    q_lqr_phys_rad = _apply_physical_grav_sag(comp["q_link_lqr_deg"])
    q_deep_phys_rad = _apply_physical_grav_sag(comp["q_link_deep_deg"])

    tcp_pd_mm = _fk_tcp_batch_mm(q_pd_phys_rad)
    tcp_lqr_mm = _fk_tcp_batch_mm(q_lqr_phys_rad)
    tcp_deep_mm = _fk_tcp_batch_mm(q_deep_phys_rad)

    iso_pd = lec.compute_iso9283_and_sag_metrics(
        tcp_ref_mm, tcp_pd_mm, q_ref_base_rad, q_pd_phys_rad, compliance_active=False
    )
    iso_lqr = lec.compute_iso9283_and_sag_metrics(
        tcp_ref_mm, tcp_lqr_mm, q_ref_base_rad, q_lqr_phys_rad, compliance_active=False
    )
    iso_deep = lec.compute_iso9283_and_sag_metrics(
        tcp_ref_mm, tcp_deep_mm, q_ref_base_rad, q_deep_phys_rad, compliance_active=False
    )

    # Shared PA7 2-Mode shaped reference matching FW v509 topology (Input Shaper on q_ref ONLY;
    # 5-biquad Notch runs inside DeepLQREncoderController on w_trim -> avoids double-notch distortion)
    t_pa7_raw, q_pa7_raw, _ = vs.shape_joint_trajectory(
        t_s,
        q_ref_base,
        shaper_mode=V505_ISO9283_SHAPER_MODE,
        fn1_hz=PA7_FN1_HZ,
        zeta1=PA7_ZETA1,
        fn2_hz=PA7_FN2_HZ,
        zeta2=PA7_ZETA2,
        notch_enable=False,
        notch_q=PA7_NOTCH_Q,
    )
    t_pa7_raw = np.asarray(t_pa7_raw, dtype=np.float64).ravel()
    q_pa7_raw = np.asarray(q_pa7_raw, dtype=np.float64)
    t_pa7_raw = t_pa7_raw - t_pa7_raw[0]
    dur_pa7 = float(t_pa7_raw[-1]) if len(t_pa7_raw) > 1 else 0.0
    dt_med = float(np.median(np.diff(t_pa7_raw))) if len(t_pa7_raw) > 1 else 0.001
    if len(t_pa7_raw) >= 2 and abs(dt_med - 0.001) <= 5.0e-5:
        t_pa7 = t_pa7_raw
        q_ref_pa7_deg = q_pa7_raw
    else:
        n_res = max(2, int(round(dur_pa7 * 1000.0)) + 1)
        t_pa7 = np.linspace(0.0, dur_pa7, n_res, dtype=np.float64)
        q_ref_pa7_deg = np.column_stack(
            [np.interp(t_pa7, t_pa7_raw, q_pa7_raw[:, j]) for j in range(6)]
        )

    sim_v504 = lec.simulate_v505_closed_loop(
        t_pa7,
        q_ref_pa7_deg,
        lqr_mode=4,
        lqr_flags=0xFF,
        gain_scale=V505_ISO9283_GAIN_SCALE,
        axis_kp_scale=(1.0,) * 6,
        vib_flags=V505_ISO9283_V504_VIB_FLAGS,
        motor_ppr=motor_ppr,
        include_gravity_sag=True,
        fn1_hz=PA7_FN1_HZ,
        fn2_hz=PA7_FN2_HZ,
        notch_q=PA7_NOTCH_Q,
    )
    sim_v505 = lec.simulate_v505_closed_loop(
        t_pa7,
        q_ref_pa7_deg,
        lqr_mode=4,
        lqr_flags=0xFF,
        gain_scale=V505_ISO9283_GAIN_SCALE,
        axis_kp_scale=(1.0,) * 6,
        vib_flags=V505_ISO9283_V505_VIB_FLAGS,
        motor_ppr=motor_ppr,
        include_gravity_sag=True,
        fn1_hz=PA7_FN1_HZ,
        fn2_hz=PA7_FN2_HZ,
        notch_q=PA7_NOTCH_Q,
    )

    max_tau_pd = [float(np.max(np.abs(tau_pd_nm[:, j]))) for j in range(6)]
    max_tau_lqr = [float(np.max(np.abs(tau_lqr_nm[:, j]))) for j in range(6)]
    max_tau_deep = [float(np.max(np.abs(tau_deep_nm[:, j]))) for j in range(6)]

    compare_5 = {
        "PD": _pack_iso9283_cfg_metrics(iso_pd, max_tau_pd, (tcp_pd_mm, tau_pd_nm)),
        "LQR_Linear": _pack_iso9283_cfg_metrics(iso_lqr, max_tau_lqr, (tcp_lqr_mm, tau_lqr_nm)),
        "DeepLQR_Enc": _pack_iso9283_cfg_metrics(iso_deep, max_tau_deep, (tcp_deep_mm, tau_deep_nm)),
        "DeepLQR_Enc_PA7": _pack_iso9283_cfg_metrics(
            sim_v504["iso9283_metrics"],
            sim_v504["max_tau_axes_nm"],
            (sim_v504["tcp_act_mm"], sim_v504["tau_nm"]),
        ),
        "V505_Full_Hybrid": _pack_iso9283_cfg_metrics(
            sim_v505["iso9283_metrics"],
            sim_v505["max_tau_axes_nm"],
            (sim_v505["tcp_act_mm"], sim_v505["tau_nm"]),
        ),
    }

    dz_504 = max(float(sim_v504["iso9283_metrics"]["delta_z_sag_rms_mm"]), 1.0e-9)
    dz_505 = float(sim_v505["iso9283_metrics"]["delta_z_sag_rms_mm"])
    at_504 = max(float(sim_v504["iso9283_metrics"]["at_path_accuracy_mm"]), 1.0e-9)
    at_505 = float(sim_v505["iso9283_metrics"]["at_path_accuracy_mm"])
    co_504 = max(float(sim_v504["iso9283_metrics"]["co_corner_overshoot_mm"]), 1.0e-9)
    co_505 = float(sim_v505["iso9283_metrics"]["co_corner_overshoot_mm"])

    return {
        "file": fname,
        "text": text_label,
        "category": category,
        "eval_window_start_s": round(win_t0, 3),
        "eval_window_dur_s": round(win_dur, 3),
        "compare_5_iso9283": compare_5,
        "v505_all_axes_within_tr": bool(compare_5["V505_Full_Hybrid"]["all_axes_within_tr"]),
        "v505_vs_v504_dz_reduction_pct": round((1.0 - dz_505 / dz_504) * 100.0, 2),
        "v505_vs_v504_at_reduction_pct": round((1.0 - at_505 / at_504) * 100.0, 2),
        "v505_vs_v504_co_reduction_pct": round((1.0 - co_505 / co_504) * 100.0, 2),
    }


def _evaluate_one_phrase_v505_iso9283(spec: tuple[str, str, str]) -> dict[str, Any]:
    """Worker: plan one phrase and evaluate 5-config Wave 1/2 ISO 9283 + physical gravity sag."""
    fname, text_label, category = spec
    xlsx_path = DU_LIEU_TEST_DIR / fname
    t_wall0 = time.perf_counter()

    plan = trajectory.plan_trajectory_for_ui(
        str(xlsx_path),
        spacing_mm=2.0,
        v_max_rps=tsr.SAFE_MOTOR_RPS_45V,
        a_max_rps2=tsr.SAFE_MOTOR_ACCEL_RPS2_45V,
        motor_ppr=tsr.MOTOR_PULSES_PER_REV,
        use_pvt=True,
        dt_s=0.010,
    )
    pts_arr = np.asarray(plan["points"], dtype=np.float64)
    t_cycle_base_s = float(plan["total_time_s"])
    d1_dur_s = float(plan.get("d1_time_s", min(3.0, 0.15 * t_cycle_base_s)))
    win_arr, win_t0, win_dur = _extract_active_window(pts_arr, d1_dur_s, window_s=V505_ISO9283_WINDOW_S)

    entry = _evaluate_v505_iso9283_on_window(fname, text_label, category, win_arr, win_t0, win_dur)
    entry["wall_time_s"] = round(time.perf_counter() - t_wall0, 2)
    return entry


def _aggregate_v505_iso9283_results(
    per_phrase: list[dict[str, Any]],
    *,
    workers: int,
    wall_time_s: float,
) -> dict[str, Any]:
    """Aggregate 20-phrase Wave 1/2 ISO 9283 & physical gravity sag comparison."""
    summary_5_configs: dict[str, dict[str, Any]] = {}
    for cfg_name in V505_ISO9283_CONFIG_5_ORDER:
        rows = [p["compare_5_iso9283"][cfg_name] for p in per_phrase]
        max_axes = [
            round(float(np.max([r["max_tau_axes_nm"][j] for r in rows])), 3)
            for j in range(6)
        ]
        summary_5_configs[cfg_name] = {
            "mean_rmse_tcp_mm": round(float(np.mean([r["rmse_tcp_mm"] for r in rows])), 4),
            "max_rmse_tcp_mm": round(float(np.max([r["rmse_tcp_mm"] for r in rows])), 4),
            "mean_at_mm": round(float(np.mean([r["at_path_accuracy_mm"] for r in rows])), 4),
            "max_at_mm": round(float(np.max([r["at_path_accuracy_mm"] for r in rows])), 4),
            "mean_co_mm": round(float(np.mean([r["co_corner_overshoot_mm"] for r in rows])), 4),
            "max_co_mm": round(float(np.max([r["co_corner_overshoot_mm"] for r in rows])), 4),
            "mean_delta_z_sag_rms_mm": round(float(np.mean([r["delta_z_sag_rms_mm"] for r in rows])), 4),
            "max_delta_z_sag_rms_mm": round(float(np.max([r["delta_z_sag_rms_mm"] for r in rows])), 4),
            "max_delta_z_sag_max_mm": round(float(np.max([r["delta_z_sag_max_mm"] for r in rows])), 4),
            "mean_peak_vib_mm": round(float(np.mean([r["peak_vib_mm"] for r in rows])), 4),
            "max_peak_vib_mm": round(float(np.max([r["peak_vib_mm"] for r in rows])), 4),
            "max_tau_j3_nm": round(float(np.max([r["max_tau_j3_nm"] for r in rows])), 3),
            "mean_tau_j3_nm": round(float(np.mean([r["max_tau_j3_nm"] for r in rows])), 3),
            "max_j3_pct_tr": round(float(np.max([r["j3_pct_tr"] for r in rows])), 2),
            "mean_j3_pct_tr": round(float(np.mean([r["j3_pct_tr"] for r in rows])), 2),
            "max_tau_axes_nm": max_axes,
            "all_axes_within_tr": bool(all(r["all_axes_within_tr"] for r in rows)),
            "all_finite": bool(all(r["all_finite"] for r in rows)),
        }

    s_pd = summary_5_configs["PD"]
    s_504 = summary_5_configs["DeepLQR_Enc_PA7"]
    s_505 = summary_5_configs["V505_Full_Hybrid"]

    v505_vs_v504_improvements = {
        "rmse_reduction_pct": round(
            (1.0 - s_505["mean_rmse_tcp_mm"] / max(s_504["mean_rmse_tcp_mm"], 1.0e-9)) * 100.0, 2
        ),
        "at_reduction_pct": round(
            (1.0 - s_505["mean_at_mm"] / max(s_504["mean_at_mm"], 1.0e-9)) * 100.0, 2
        ),
        "co_reduction_pct": round(
            (1.0 - s_505["mean_co_mm"] / max(s_504["mean_co_mm"], 1.0e-9)) * 100.0, 2
        ),
        "delta_z_sag_rms_reduction_pct": round(
            (1.0 - s_505["mean_delta_z_sag_rms_mm"] / max(s_504["mean_delta_z_sag_rms_mm"], 1.0e-9)) * 100.0, 2
        ),
        "peak_vib_reduction_pct": round(
            (1.0 - s_505["mean_peak_vib_mm"] / max(s_504["mean_peak_vib_mm"], 1.0e-9)) * 100.0, 2
        ),
        "improve_v505_vs_pd_x": round(
            s_pd["mean_rmse_tcp_mm"] / max(s_505["mean_rmse_tcp_mm"], 1.0e-9), 2
        ),
        "improve_v505_vs_v504_x": round(
            s_504["mean_rmse_tcp_mm"] / max(s_505["mean_rmse_tcp_mm"], 1.0e-9), 2
        ),
        "all_20_v505_better_dz_than_v504": bool(
            all(
                p["compare_5_iso9283"]["V505_Full_Hybrid"]["delta_z_sag_rms_mm"]
                < p["compare_5_iso9283"]["DeepLQR_Enc_PA7"]["delta_z_sag_rms_mm"]
                for p in per_phrase
            )
        ),
        "all_20_v505_axes_within_tr": bool(all(p["v505_all_axes_within_tr"] for p in per_phrase)),
        "all_20_finite": bool(
            all(
                all(cfg["all_finite"] for cfg in p["compare_5_iso9283"].values())
                for p in per_phrase
            )
        ),
    }

    return {
        "meta": {
            "firmware_version": "v509",
            "phrase_count": len(per_phrase),
            "shaper_mode": V505_ISO9283_SHAPER_MODE,
            "shaper_name": "2-Mode",
            "ref_notch_enable": False,
            "warm_start_settle_ms": 250,
            "gain_scale": V505_ISO9283_GAIN_SCALE,
            "v504_vib_flags": f"0x{V505_ISO9283_V504_VIB_FLAGS:02x}",
            "v505_vib_flags": f"0x{V505_ISO9283_V505_VIB_FLAGS:02x}",
            "rated_tr_nm": list(RATED_TR_NM),
            "window_s": V505_ISO9283_WINDOW_S,
            "workers": int(workers),
            "wall_time_s": round(wall_time_s, 2),
            "generated_utc": _dt.datetime.now(_dt.timezone.utc).isoformat(),
        },
        "summary_5_configs": summary_5_configs,
        "v505_vs_v504_improvements": v505_vs_v504_improvements,
        "per_phrase": per_phrase,
    }


def _print_v505_iso9283_summary(iso_block: dict[str, Any]) -> None:
    """Print concise verified summary table for v509 ISO 9283 20-phrase evaluation."""
    s5 = iso_block["summary_5_configs"]
    imp = iso_block["v505_vs_v504_improvements"]
    meta = iso_block["meta"]
    fw_ver = str(meta.get("firmware_version", "v509")).upper()
    print(
        f"\n[{fw_ver} ISO 9283 — 20 PHRASES] shaper={meta['shaper_mode']} ({meta['shaper_name']}), "
        f"ref_notch={meta.get('ref_notch_enable', False)}, warm_start={meta.get('warm_start_settle_ms', 250)}ms, "
        f"gain_scale={meta['gain_scale']}, v504={meta['v504_vib_flags']} vs {fw_ver.lower()}={meta['v505_vib_flags']} "
        f"({meta['wall_time_s']}s)",
        flush=True,
    )
    print(
        "  Config             | MeanRMSE  MaxRMSE |  MeanAT    MaxAT |  MeanCO    MaxCO | "
        "Mean_dZ   Max_dZ | MeanVib | MaxJ3(%TR) | TR_OK FIN",
        flush=True,
    )
    for cfg in V505_ISO9283_CONFIG_5_ORDER:
        r = s5[cfg]
        print(
            f"  {cfg:18s} | {r['mean_rmse_tcp_mm']:8.4f} {r['max_rmse_tcp_mm']:8.4f} | "
            f"{r['mean_at_mm']:7.4f} {r['max_at_mm']:8.4f} | "
            f"{r['mean_co_mm']:7.4f} {r['max_co_mm']:8.4f} | "
            f"{r['mean_delta_z_sag_rms_mm']:7.4f} {r['max_delta_z_sag_rms_mm']:8.4f} | "
            f"{r['mean_peak_vib_mm']:7.4f} | "
            f"{r['max_tau_j3_nm']:5.2f}({r['max_j3_pct_tr']:4.1f}%) | "
            f"{str(r['all_axes_within_tr']):5s} {str(r['all_finite']):5s}",
            flush=True,
        )
    print(
        f"  v505 vs v504: RMSE={imp['rmse_reduction_pct']:+.2f}%, AT={imp['at_reduction_pct']:+.2f}%, "
        f"CO={imp['co_reduction_pct']:+.2f}%, dZ_RMS={imp['delta_z_sag_rms_reduction_pct']:+.2f}%, "
        f"PeakVib={imp['peak_vib_reduction_pct']:+.2f}% | "
        f"xPD={imp['improve_v505_vs_pd_x']:.2f}x, xv504={imp['improve_v505_vs_v504_x']:.2f}x | "
        f"20/20 dZ_better={imp['all_20_v505_better_dz_than_v504']}, "
        f"TR_safe={imp['all_20_v505_axes_within_tr']}, finite={imp['all_20_finite']}",
        flush=True,
    )


def run_v505_iso9283_20_phrases(max_workers: int | None = None) -> dict[str, Any]:
    """Run ONLY the 20-phrase Wave 1/2 ISO 9283 + physical gravity sag evaluation in parallel."""
    t0 = time.perf_counter()
    missing = [spec[0] for spec in PHRASE_SPECS if not (DU_LIEU_TEST_DIR / spec[0]).is_file()]
    if missing:
        raise FileNotFoundError(
            f"Missing {len(missing)} calligraphy trajectory file(s) in {DU_LIEU_TEST_DIR}: {missing}"
        )

    workers = max_workers if (max_workers is not None and max_workers > 0) else min(8, max(2, os.cpu_count() or 4))
    print(
        f"[V509 ISO 9283] Evaluating {len(PHRASE_SPECS)} phrases x 5 configs "
        f"(PD / LQR / DeepV6 / v504 0x07 / v509 0x77, gain_scale={V505_ISO9283_GAIN_SCALE}, "
        f"shaper={V505_ISO9283_SHAPER_MODE}, ref_notch=False, warm_start=250ms) on {workers} workers...",
        flush=True,
    )

    per_phrase: list[dict[str, Any]] = []
    with concurrent.futures.ProcessPoolExecutor(max_workers=workers) as ex:
        for entry in ex.map(_evaluate_one_phrase_v505_iso9283, PHRASE_SPECS):
            wt = entry.pop("wall_time_s", 0.0)
            per_phrase.append(entry)
            c5 = entry["compare_5_iso9283"]
            v4 = c5["DeepLQR_Enc_PA7"]
            v5 = c5["V505_Full_Hybrid"]
            print(
                f"  OK {entry['file']:46s} | "
                f"RMSE {v4['rmse_tcp_mm']:.3f}->{v5['rmse_tcp_mm']:.3f} | "
                f"AT {v4['at_path_accuracy_mm']:.3f}->{v5['at_path_accuracy_mm']:.3f} | "
                f"CO {v4['co_corner_overshoot_mm']:.3f}->{v5['co_corner_overshoot_mm']:.3f} | "
                f"dZ {v4['delta_z_sag_rms_mm']:.3f}->{v5['delta_z_sag_rms_mm']:.3f}mm "
                f"(-{entry['v505_vs_v504_dz_reduction_pct']:.1f}%) | "
                f"J3={v5['max_tau_j3_nm']:.2f}Nm({v5['j3_pct_tr']:.1f}%) TR={entry['v505_all_axes_within_tr']} ({wt}s)",
                flush=True,
            )

    wall_s = time.perf_counter() - t0
    iso_block = _aggregate_v505_iso9283_results(per_phrase, workers=workers, wall_time_s=wall_s)
    _print_v505_iso9283_summary(iso_block)
    return iso_block


def update_iso9283_in_json(max_workers: int | None = None) -> dict[str, Any]:
    """Load existing JSON, preserve 100% of existing keys/values, attach v505_iso9283_20_phrases, and save."""
    if not OUTPUT_JSON_PATH.is_file():
        raise FileNotFoundError(
            f"Existing benchmark JSON not found at {OUTPUT_JSON_PATH}. Run full benchmark first."
        )
    report = json.loads(OUTPUT_JSON_PATH.read_text(encoding="utf-8"))
    if not isinstance(report, dict):
        raise ValueError(f"Invalid JSON structure in {OUTPUT_JSON_PATH}")

    iso_block = run_v505_iso9283_20_phrases(max_workers=max_workers)
    report["v505_iso9283_20_phrases"] = iso_block
    OUTPUT_JSON_PATH.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"[DONE] Updated {OUTPUT_JSON_PATH} with verified `v505_iso9283_20_phrases` (existing keys preserved 100%).", flush=True)
    return report


def _aggregate_metrics(items: list[dict[str, Any]]) -> dict[str, Any]:
    """Aggregate closed-loop KPIs across a collection of simulation results."""
    res: dict[str, Any] = {
        "mean_rmse_tcp_mm": round(float(np.mean([x["rmse_tcp_mm"] for x in items])), 4),
        "max_rmse_tcp_mm": round(float(np.max([x["rmse_tcp_mm"] for x in items])), 4),
        "mean_peak_vib_mm": round(float(np.mean([x["peak_vib_mm"] for x in items])), 4),
        "max_peak_vib_mm": round(float(np.max([x["peak_vib_mm"] for x in items])), 4),
        "mean_peak_vib_deg": round(float(np.mean([x["peak_vib_deg"] for x in items])), 5),
        "max_peak_vib_deg": round(float(np.max([x["peak_vib_deg"] for x in items])), 5),
        "max_tau_j3_nm": round(float(np.max([x["max_tau_j3_nm"] for x in items])), 3),
        "mean_tau_j3_nm": round(float(np.mean([x["max_tau_j3_nm"] for x in items])), 3),
        "all_j3_under_54nm": bool(all(x["max_tau_j3_nm"] <= TAU_J3_BUDGET_NM for x in items)),
        "all_stable": bool(all(x.get("stable", True) for x in items)),
    }
    if all("cycle_time_s" in x for x in items):
        res["mean_cycle_time_s"] = round(float(np.mean([x["cycle_time_s"] for x in items])), 3)
    return res


def run_benchmark_and_optimization(max_workers: int | None = None) -> dict[str, Any]:
    """Execute the 20-phrase benchmark, 12-pt grid optimization, and +/-15% robustness stress test."""
    t0 = time.perf_counter()
    missing = [spec[0] for spec in PHRASE_SPECS if not (DU_LIEU_TEST_DIR / spec[0]).is_file()]
    if missing:
        raise FileNotFoundError(
            f"Missing {len(missing)} calligraphy trajectory file(s) in {DU_LIEU_TEST_DIR}: {missing}"
        )

    dh_a_mm, dh_d_mm, dh_alpha_rad = _get_synced_dh_params()
    workers = max_workers if (max_workers is not None and max_workers > 0) else min(8, max(2, os.cpu_count() or 4))
    configs_per_phrase = 5
    grid_points_per_phrase = len(GAIN_SCALE_GRID) * len(SHAPER_GRID)
    nominal_evaluations = len(PHRASE_SPECS) * (configs_per_phrase + grid_points_per_phrase - 2)
    robustness_evaluations = len(ROBUSTNESS_FILES) * (len(ROBUSTNESS_CORNERS) - 1) * configs_per_phrase
    total_unique_sims = nominal_evaluations + robustness_evaluations

    print(
        f"[BENCHMARK 20] Evaluating {len(PHRASE_SPECS)} phrases x "
        f"(5 configs + {grid_points_per_phrase} grid pts) + "
        f"{len(ROBUSTNESS_FILES)} hard phrases x 4 perturbed (+/-15% k/m) x 5 configs "
        f"= {total_unique_sims} unique 1kHz sims on {workers} workers...",
        flush=True,
    )
    print(f"  Synced DH: A_MM={dh_a_mm} | D_MM={dh_d_mm}", flush=True)

    phrase_results: list[dict[str, Any]] = []
    v505_iso_entries: list[dict[str, Any]] = []
    with concurrent.futures.ProcessPoolExecutor(max_workers=workers) as ex:
        for res in ex.map(_evaluate_one_phrase, PHRASE_SPECS):
            iso_entry = res.pop("_v505_iso9283_entry", None)
            if iso_entry is not None:
                v505_iso_entries.append(iso_entry)
            phrase_results.append(res)
            c5 = res["compare_5_configs"]
            rob_tag = " +ROB" if res["robustness_corners"] else ""
            print(
                f"  OK {res['file']:46s} [{res['category']:10s}]{rob_tag} | "
                f"PD={c5['PD']['rmse_tcp_mm']:6.3f} "
                f"LQR={c5['LQR_Linear']['rmse_tcp_mm']:5.3f} "
                f"Deep={c5['DeepLQR_Enc']['rmse_tcp_mm']:5.3f} "
                f"EI5={c5['DeepLQR_Enc_EI5']['rmse_tcp_mm']:5.3f} "
                f"2M={c5['DeepLQR_Enc_2Mode']['rmse_tcp_mm']:5.3f}mm | "
                f"Vib {c5['DeepLQR_Enc']['peak_vib_mm']:.3f}->{c5['DeepLQR_Enc_EI5']['peak_vib_mm']:.3f}/"
                f"{c5['DeepLQR_Enc_2Mode']['peak_vib_mm']:.3f}mm | "
                f"J3={c5['DeepLQR_Enc_EI5']['max_tau_j3_nm']:.2f}/{c5['DeepLQR_Enc_2Mode']['max_tau_j3_nm']:.2f}Nm "
                f"({res['wall_time_s']}s)",
                flush=True,
            )

    # 1. Aggregate 5-config & backward-compatible 4-config summary across all 20 phrases
    summary_5: dict[str, dict[str, Any]] = {}
    for cfg_name in CONFIG_5_ORDER:
        items = [r["compare_5_configs"][cfg_name] for r in phrase_results]
        summary_5[cfg_name] = _aggregate_metrics(items)

    summary_4: dict[str, dict[str, Any]] = {
        "PD": summary_5["PD"],
        "LQR_Linear": summary_5["LQR_Linear"],
        "DeepLQR_Enc": summary_5["DeepLQR_Enc"],
        "DeepLQR_Enc_PA7": summary_5["DeepLQR_Enc_EI5"],
    }

    # 2. Category breakdown
    summary_by_category: dict[str, dict[str, Any]] = {}
    for cat in CATEGORY_ORDER:
        cat_rows = [r for r in phrase_results if r["category"] == cat]
        if not cat_rows:
            continue
        pd_agg = _aggregate_metrics([r["compare_5_configs"]["PD"] for r in cat_rows])
        lqr_agg = _aggregate_metrics([r["compare_5_configs"]["LQR_Linear"] for r in cat_rows])
        deep_agg = _aggregate_metrics([r["compare_5_configs"]["DeepLQR_Enc"] for r in cat_rows])
        ei5_agg = _aggregate_metrics([r["compare_5_configs"]["DeepLQR_Enc_EI5"] for r in cat_rows])
        m2_agg = _aggregate_metrics([r["compare_5_configs"]["DeepLQR_Enc_2Mode"] for r in cat_rows])
        summary_by_category[cat] = {
            "phrase_count": len(cat_rows),
            "phrases": [r["text"] for r in cat_rows],
            "files": [r["file"] for r in cat_rows],
            "PD": pd_agg,
            "LQR_Linear": lqr_agg,
            "DeepLQR_Enc": deep_agg,
            "DeepLQR_Enc_PA7": ei5_agg,
            "DeepLQR_Enc_EI5": ei5_agg,
            "DeepLQR_Enc_2Mode": m2_agg,
            "pa7_vs_pd_rmse_reduction_pct": round(
                (1.0 - ei5_agg["mean_rmse_tcp_mm"] / max(pd_agg["mean_rmse_tcp_mm"], 1e-9)) * 100.0, 2
            ),
            "pa7_vs_pd_vib_reduction_pct": round(
                (1.0 - ei5_agg["mean_peak_vib_mm"] / max(pd_agg["mean_peak_vib_mm"], 1e-9)) * 100.0, 2
            ),
            "pa7_vs_deep_rmse_reduction_pct": round(
                (1.0 - ei5_agg["mean_rmse_tcp_mm"] / max(deep_agg["mean_rmse_tcp_mm"], 1e-9)) * 100.0, 2
            ),
            "pa7_vs_deep_vib_reduction_pct": round(
                (1.0 - ei5_agg["mean_peak_vib_mm"] / max(deep_agg["mean_peak_vib_mm"], 1e-9)) * 100.0, 2
            ),
            "twomode_vs_deep_vib_reduction_pct": round(
                (1.0 - m2_agg["mean_peak_vib_mm"] / max(deep_agg["mean_peak_vib_mm"], 1e-9)) * 100.0, 2
            ),
            "all_pvt_zero_drift": bool(all(r["pvt_zero_drift"] for r in cat_rows)),
        }

    # 3. 12-point optimization grid across all 20 phrases
    grid_summary: list[dict[str, Any]] = []
    for g_scale in GAIN_SCALE_GRID:
        for sh_name, sh_mode in SHAPER_GRID:
            key = f"g{g_scale:.1f}_{sh_name}"
            items = [r["grid_sweep"][key] for r in phrase_results]
            agg = _aggregate_metrics(items)
            sh_delay = float(items[0]["shaper_delay_s"])
            grid_summary.append({
                "key": key,
                "gain_scale": g_scale,
                "shaper_name": sh_name,
                "shaper_mode": sh_mode,
                **agg,
                "shaper_delay_ms": round(sh_delay * 1000.0, 2),
            })

    feas = [g for g in grid_summary if g["all_j3_under_54nm"]] or grid_summary
    min_r = min(g["mean_rmse_tcp_mm"] for g in feas)
    max_r = max(g["mean_rmse_tcp_mm"] for g in feas)
    min_v = min(g["mean_peak_vib_mm"] for g in feas)
    max_v = max(g["mean_peak_vib_mm"] for g in feas)
    min_j = min(g["max_tau_j3_nm"] for g in feas)
    max_j = max(g["max_tau_j3_nm"] for g in feas)
    min_d = min(g["shaper_delay_ms"] for g in feas)
    max_d = max(g["shaper_delay_ms"] for g in feas)

    def _norm(val: float, lo: float, hi: float) -> float:
        return (val - lo) / (hi - lo) if (hi - lo) > 1e-9 else 0.0

    for g in grid_summary:
        robust_pen = 0.0 if g["shaper_name"] == "EI5%" else (0.04 if g["shaper_name"] == "2-Mode" else 0.10)
        score = (
            0.45 * _norm(g["mean_rmse_tcp_mm"], min_r, max_r)
            + 0.35 * _norm(g["mean_peak_vib_mm"], min_v, max_v)
            + 0.10 * _norm(g["max_tau_j3_nm"], min_j, max_j)
            + 0.10 * _norm(g["shaper_delay_ms"], min_d, max_d)
            + robust_pen
            + (10.0 if not g["all_j3_under_54nm"] else 0.0)
        )
        g["composite_score"] = round(score, 4)

    grid_summary.sort(key=lambda x: x["composite_score"])
    for rank_idx, g in enumerate(grid_summary, start=1):
        g["rank"] = rank_idx

    optimal_point = grid_summary[0]
    best_rmse_point = min(feas, key=lambda x: x["mean_rmse_tcp_mm"])
    best_vib_point = min(feas, key=lambda x: x["mean_peak_vib_mm"])
    feas_ei5 = [g for g in grid_summary if g["all_j3_under_54nm"] and g["shaper_name"] == "EI5%"]
    if not feas_ei5:
        feas_ei5 = [g for g in grid_summary if g["shaper_name"] == "EI5%"]
    best_low_latency_ei5_point = feas_ei5[0]

    # 4. Cross-robustness (+/-15% stiffness & +/-15% payload) aggregation
    rob_rows = [r for r in phrase_results if r["robustness_corners"] is not None]
    perturbed_keys = [c[0] for c in ROBUSTNESS_CORNERS if c[0] != "nominal"]
    rob_by_corner: dict[str, dict[str, Any]] = {}
    for c_key, c_lbl, k_sc, m_sc in ROBUSTNESS_CORNERS:
        ctrl_aggs: dict[str, Any] = {}
        for cfg_name in CONFIG_5_ORDER:
            items = [r["robustness_corners"][c_key]["controllers"][cfg_name] for r in rob_rows]
            ctrl_aggs[cfg_name] = _aggregate_metrics(items)
        rob_by_corner[c_key] = {
            "label": c_lbl,
            "stiffness_scale": k_sc,
            "payload_scale": m_sc,
            "fn_shift_pct": round((math.sqrt(k_sc / m_sc) - 1.0) * 100.0, 2),
            "controllers": ctrl_aggs,
        }

    rob_by_controller: dict[str, dict[str, Any]] = {}
    for cfg_name in CONFIG_5_ORDER:
        nom_items = [r["robustness_corners"]["nominal"]["controllers"][cfg_name] for r in rob_rows]
        pert_items = [
            r["robustness_corners"][ck]["controllers"][cfg_name]
            for r in rob_rows
            for ck in perturbed_keys
        ]
        nom_agg = _aggregate_metrics(nom_items)
        pert_agg = _aggregate_metrics(pert_items)
        deg_rmse_pct = round(
            ((pert_agg["mean_rmse_tcp_mm"] / max(nom_agg["mean_rmse_tcp_mm"], 1e-9)) - 1.0) * 100.0, 2
        )
        deg_vib_pct = round(
            ((pert_agg["mean_peak_vib_mm"] / max(nom_agg["mean_peak_vib_mm"], 1e-9)) - 1.0) * 100.0, 2
        )
        rob_by_controller[cfg_name] = {
            "nominal": nom_agg,
            "perturbed_all_corners": pert_agg,
            "rmse_degradation_pct": deg_rmse_pct,
            "peak_vib_degradation_pct": deg_vib_pct,
            "all_perturbed_stable": pert_agg["all_stable"],
            "all_perturbed_j3_under_54nm": pert_agg["all_j3_under_54nm"],
        }

    robustness_summary = {
        "tested_files": [r["file"] for r in rob_rows],
        "tested_texts": [r["text"] for r in rob_rows],
        "stiffness_perturbation_pct": 15.0,
        "payload_perturbation_pct": 15.0,
        "corners_count": len(ROBUSTNESS_CORNERS),
        "perturbed_evaluations": robustness_evaluations,
        "by_corner": rob_by_corner,
        "by_controller": rob_by_controller,
        "all_pa7_perturbed_stable_and_j3_safe": bool(
            rob_by_controller["DeepLQR_Enc_EI5"]["all_perturbed_stable"]
            and rob_by_controller["DeepLQR_Enc_EI5"]["all_perturbed_j3_under_54nm"]
            and rob_by_controller["DeepLQR_Enc_2Mode"]["all_perturbed_stable"]
            and rob_by_controller["DeepLQR_Enc_2Mode"]["all_perturbed_j3_under_54nm"]
        ),
    }

    total_wall = time.perf_counter() - t0
    v505_iso_block = _aggregate_v505_iso9283_results(
        v505_iso_entries, workers=workers, wall_time_s=total_wall
    )
    report = {
        "meta": {
            "generated_utc": _dt.datetime.now(_dt.timezone.utc).isoformat(),
            "phrase_count": len(phrase_results),
            "configs_per_phrase": configs_per_phrase,
            "grid_points_per_phrase": grid_points_per_phrase,
            "nominal_evaluations": len(PHRASE_SPECS) * (configs_per_phrase + grid_points_per_phrase),
            "robustness_evaluations": robustness_evaluations,
            "total_unique_simulations": total_unique_sims,
            "pa7_params": {
                "fn1_hz": PA7_FN1_HZ,
                "zeta1": PA7_ZETA1,
                "fn2_hz": PA7_FN2_HZ,
                "zeta2": PA7_ZETA2,
                "fn3_hz": PA7_FN3_HZ,
                "j3_local_hz": PA7_J3_LOCAL_HZ,
                "notch_q": PA7_NOTCH_Q,
            },
            "tau_j3_budget_nm": TAU_J3_BUDGET_NM,
            "dh_a_mm": list(dh_a_mm),
            "dh_d_mm": list(dh_d_mm),
            "dh_alpha_deg": [round(math.degrees(x), 6) for x in dh_alpha_rad],
            "gain_scale_grid": list(GAIN_SCALE_GRID),
            "shaper_grid": [s[0] for s in SHAPER_GRID],
            "workers": workers,
            "total_wall_time_s": round(total_wall, 2),
        },
        "summary_4_configs": summary_4,
        "summary_5_configs": summary_5,
        "summary_by_category": summary_by_category,
        "grid_optimization_ranked": grid_summary,
        "optimal_operating_point": optimal_point,
        "best_rmse_point": best_rmse_point,
        "best_peak_vib_point": best_vib_point,
        "best_low_latency_ei5_point": best_low_latency_ei5_point,
        "robustness_stress_test": robustness_summary,
        "all_20_phrases_pvt_zero_drift": bool(all(r["pvt_zero_drift"] for r in phrase_results)),
        "all_20_phrases_j3_under_54nm_pa7": bool(
            summary_5["DeepLQR_Enc_EI5"]["all_j3_under_54nm"]
            and summary_5["DeepLQR_Enc_2Mode"]["all_j3_under_54nm"]
        ),
        "ranking_verified_pd_gt_lqr_gt_deep": bool(
            summary_5["DeepLQR_Enc_2Mode"]["mean_rmse_tcp_mm"]
            < summary_5["LQR_Linear"]["mean_rmse_tcp_mm"]
            < summary_5["PD"]["mean_rmse_tcp_mm"]
            and summary_5["DeepLQR_Enc_EI5"]["mean_rmse_tcp_mm"]
            < summary_5["LQR_Linear"]["mean_rmse_tcp_mm"]
        ),
        "phrases": phrase_results,
        "v505_iso9283_20_phrases": v505_iso_block,
    }

    OUTPUT_JSON_PATH.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"\n[DONE] Saved {OUTPUT_JSON_PATH} in {total_wall:.2f}s ({total_unique_sims} unique 1kHz sims)", flush=True)
    print(
        f"  5-Config Mean RMSE_TCP: "
        f"PD={summary_5['PD']['mean_rmse_tcp_mm']} | "
        f"LQR={summary_5['LQR_Linear']['mean_rmse_tcp_mm']} | "
        f"Deep={summary_5['DeepLQR_Enc']['mean_rmse_tcp_mm']} | "
        f"EI5%={summary_5['DeepLQR_Enc_EI5']['mean_rmse_tcp_mm']} | "
        f"2-Mode={summary_5['DeepLQR_Enc_2Mode']['mean_rmse_tcp_mm']} mm"
    )
    print(
        f"  5-Config Mean Peak_Vib: "
        f"PD={summary_5['PD']['mean_peak_vib_mm']} | "
        f"LQR={summary_5['LQR_Linear']['mean_peak_vib_mm']} | "
        f"Deep={summary_5['DeepLQR_Enc']['mean_peak_vib_mm']} | "
        f"EI5%={summary_5['DeepLQR_Enc_EI5']['mean_peak_vib_mm']} | "
        f"2-Mode={summary_5['DeepLQR_Enc_2Mode']['mean_peak_vib_mm']} mm"
    )
    print(
        f"  5-Config Max Tau_J3:    "
        f"PD={summary_5['PD']['max_tau_j3_nm']} | "
        f"LQR={summary_5['LQR_Linear']['max_tau_j3_nm']} | "
        f"Deep={summary_5['DeepLQR_Enc']['max_tau_j3_nm']} | "
        f"EI5%={summary_5['DeepLQR_Enc_EI5']['max_tau_j3_nm']} | "
        f"2-Mode={summary_5['DeepLQR_Enc_2Mode']['max_tau_j3_nm']} Nm (budget <= {TAU_J3_BUDGET_NM} Nm)"
    )
    print(
        f"  OPTIMAL POINT:          {optimal_point['key']} -> "
        f"RMSE={optimal_point['mean_rmse_tcp_mm']} mm, "
        f"PeakVib={optimal_point['mean_peak_vib_mm']} mm, "
        f"MaxJ3={optimal_point['max_tau_j3_nm']} Nm, "
        f"Delay={optimal_point['shaper_delay_ms']} ms (score={optimal_point['composite_score']})"
    )
    print(
        f"  BEST LOW-LATENCY EI5%:  {best_low_latency_ei5_point['key']} -> "
        f"RMSE={best_low_latency_ei5_point['mean_rmse_tcp_mm']} mm, "
        f"PeakVib={best_low_latency_ei5_point['mean_peak_vib_mm']} mm, "
        f"MaxJ3={best_low_latency_ei5_point['max_tau_j3_nm']} Nm, "
        f"Delay={best_low_latency_ei5_point['shaper_delay_ms']} ms (score={best_low_latency_ei5_point['composite_score']})"
    )
    print("  ROBUSTNESS (+/-15% k & m on 4 hardest phrases 17..20):")
    for cfg_name in CONFIG_5_ORDER:
        rc = rob_by_controller[cfg_name]
        print(
            f"    {cfg_name:18s}: nom={rc['nominal']['mean_rmse_tcp_mm']:.4f}mm -> "
            f"pert_mean={rc['perturbed_all_corners']['mean_rmse_tcp_mm']:.4f}mm "
            f"(worst={rc['perturbed_all_corners']['max_rmse_tcp_mm']:.4f}mm, "
            f"vib_mean={rc['perturbed_all_corners']['mean_peak_vib_mm']:.4f}mm, "
            f"maxJ3={rc['perturbed_all_corners']['max_tau_j3_nm']:.2f}Nm, "
            f"stable={rc['all_perturbed_stable']}, J3_ok={rc['all_perturbed_j3_under_54nm']})"
        )
    _print_v505_iso9283_summary(v505_iso_block)
    return report


def _parse_cli_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="20-Phrase Vietnamese Calligraphy Benchmark, Optimization & v505 ISO 9283 Suite"
    )
    parser.add_argument(
        "--update-iso9283",
        action="store_true",
        help="Load existing optimization_20_phrases_results.json, run ONLY the 20-phrase v504 vs v505 ISO 9283 evaluation, and save cleanly.",
    )
    parser.add_argument(
        "--workers",
        type=int,
        default=None,
        help="Optional max worker processes (default: min(8, cpu_count)).",
    )
    return parser.parse_args(argv)


if __name__ == "__main__":
    cli_args = _parse_cli_args()
    if cli_args.update_iso9283:
        update_iso9283_in_json(max_workers=cli_args.workers)
    else:
        run_benchmark_and_optimization(max_workers=cli_args.workers)
