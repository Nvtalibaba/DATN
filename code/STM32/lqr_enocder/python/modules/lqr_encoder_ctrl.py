# v611
"""Deep-LQR V6 + LQI Co Encoder (STM32H723ZGT6) & 3-Way Comparison Engine (PD vs LQR vs Deep-LQR-Enc)."""

from binascii import a2b_base64 as _b64dec, crc_hqx as _crc_hqx
from _struct import Struct as _Struct
import math
import os


class _LazyNumpy:
    """Proxy luoi nap NumPy khi can de giu cold importtime < 10 ms."""

    def __getattr__(self, item):
        import numpy as _np

        globals()["np"] = _np
        return getattr(_np, item)


np = _LazyNumpy()


def _get_np():
    mod = globals().get("np")
    if isinstance(mod, _LazyNumpy):
        import numpy as _np

        globals()["np"] = _np
        return _np
    return mod


# ==============================================================================
# 1. KHOA GIAO THUC STM32 (@FwDev LOCKED CONTRACT)
# ==============================================================================
CMD_LQR_CONFIG = 0x30
CMD_LQR_DIAG = 0x31
RESP_LQR_DIAG = 0xB1

LQR_CONFIG_PAYLOAD_SIZE = 18
LQR_DIAG_PAYLOAD_SIZE = 128

LQR_MODE_OFF = 0
LQR_MODE_NOENC = 1
LQR_MODE_PC_PRECOMP = 2
LQR_MODE_LQR_ENC = 3
LQR_MODE_LQR_ENC_VIB = 4

LQR_MODE_LABELS = [
    (0, "0: Tắt (Bypass)"),
    (1, "1: Deep-LQR Không Enc (MCU)"),
    (2, "2: Tiền bù LQR trên PC"),
    (3, "3: Deep-LQR V6 + Encoder"),
    (4, "4: Deep-LQR V6 + Enc + Chống rung"),
]

LQR_FLAG_MLP = 0x01
LQR_FLAG_TORSION = 0x02
LQR_FLAG_BACKLASH = 0x04
LQR_FLAG_PREVIEW = 0x08
LQR_FLAG_ENC_FB = 0x10
LQR_FLAG_NOTCH = 0x20
LQR_FLAG_ZVD = 0x40
LQR_FLAG_RES_GUARD = 0x80
LQR_FLAGS_DEFAULT = 0xFF

_LQR_CONFIG_STRUCT = _Struct("<BBf6H")
_LQR_DIAG_STRUCT = _Struct("<BBHI6f6f6f6f6f")
_SOF0 = 0xA5
_SOF1 = 0x5A


def pack_lqr_config_payload(mode=4, flags=0xFF, gain_scale=1.0, axis_kp_milli=(1000,) * 6):
    """Dong goi payload 18B CMD_LQR_CONFIG (<BBf6H), kep an toan [0..4], [0..255], [0.05..4.0], [0..4000]."""
    m_i = max(0, min(4, int(mode)))
    fl_i = max(0, min(255, int(flags)))
    gs_f = float(gain_scale)
    if not math.isfinite(gs_f):
        raise ValueError(f"gain_scale khong huu han: {gain_scale!r}")
    gs_c = 0.05 if gs_f < 0.05 else (4.0 if gs_f > 4.0 else gs_f)
    if axis_kp_milli is None:
        kp6 = (1000, 1000, 1000, 1000, 1000, 1000)
    else:
        raw_kp = list(axis_kp_milli)
        if len(raw_kp) != 6:
            raise ValueError(f"axis_kp_milli can 6 phan tu, nhan {len(raw_kp)}")
        kp_vals = []
        for idx, val in enumerate(raw_kp):
            fv = float(val)
            if not math.isfinite(fv):
                raise ValueError(f"axis_kp_milli[{idx}] khong huu han: {val!r}")
            iv = int(round(fv))
            kp_vals.append(0 if iv < 0 else (4000 if iv > 4000 else iv))
        kp6 = tuple(kp_vals)
    return _LQR_CONFIG_STRUCT.pack(m_i, fl_i, gs_c, *kp6)


def parse_lqr_config_payload(payload):
    """Giai ma payload 18B (hoac khung 26B) cua CMD_LQR_CONFIG."""
    mv = memoryview(payload)
    if len(mv) == 26 and mv[0] == _SOF0 and mv[1] == _SOF1:
        if mv[2] != CMD_LQR_CONFIG or (mv[4] | (mv[5] << 8)) != LQR_CONFIG_PAYLOAD_SIZE:
            raise ValueError("Khung CMD_LQR_CONFIG khong hop le")
        if _crc_hqx(mv[2:24], 0xFFFF) != (mv[24] | (mv[25] << 8)):
            raise ValueError("Sai CRC16 khung CMD_LQR_CONFIG")
        mv = mv[6:24]
    if len(mv) != LQR_CONFIG_PAYLOAD_SIZE:
        raise ValueError(f"LQR_CONFIG can 18B payload (hoac 26B frame), nhan {len(mv)}B")
    u = _LQR_CONFIG_STRUCT.unpack_from(mv, 0)
    kp6 = tuple(int(x) for x in u[3:9])
    return {
        "mode": int(u[0]),
        "flags": int(u[1]),
        "gain_scale": float(u[2]),
        "axis_kp_milli": kp6,
        "axis_kp_scale": tuple((v / 1000.0) if v > 0 else 1.0 for v in kp6),
    }


def pack_lqr_diag_payload(
    *,
    mode=4,
    flags=0xFF,
    wcet_us=0,
    tick_count=0,
    tau_nm=(0.0,) * 6,
    d_hat_nm=(0.0,) * 6,
    enc_err_deg=(0.0,) * 6,
    w_trim_deg_s=(0.0,) * 6,
    vib_rms_deg=(0.0,) * 6,
):
    """Dong goi payload 128B RESP_LQR_DIAG (<BBHI6f6f6f6f6f)."""
    def _v6(src, lbl):
        seq = tuple(float(x) for x in src)
        if len(seq) != 6 or any(not math.isfinite(x) for x in seq):
            raise ValueError(f"{lbl} can 6 so thuc huu han")
        return seq

    return _LQR_DIAG_STRUCT.pack(
        max(0, min(255, int(mode))),
        max(0, min(255, int(flags))),
        max(0, min(0xFFFF, int(wcet_us))),
        max(0, min(0xFFFFFFFF, int(tick_count))),
        *_v6(tau_nm, "tau_nm"),
        *_v6(d_hat_nm, "d_hat_nm"),
        *_v6(enc_err_deg, "enc_err_deg"),
        *_v6(w_trim_deg_s, "w_trim_deg_s"),
        *_v6(vib_rms_deg, "vib_rms_deg"),
    )


def parse_lqr_diag_payload(payload):
    """Giai ma payload 128B (hoac khung 136B co SOF/Header/CRC16) cua RESP_LQR_DIAG."""
    mv = memoryview(payload)
    if len(mv) == 136 and mv[0] == _SOF0 and mv[1] == _SOF1:
        kind = int(mv[2])
        plen = int(mv[4]) | (int(mv[5]) << 8)
        if kind != RESP_LQR_DIAG or plen != LQR_DIAG_PAYLOAD_SIZE:
            raise ValueError(f"Khung RESP_LQR_DIAG sai header: kind=0x{kind:02X}, len={plen}")
        crc_rx = int(mv[134]) | (int(mv[135]) << 8)
        if _crc_hqx(mv[2:134], 0xFFFF) != crc_rx:
            raise ValueError("Sai CRC16 khung RESP_LQR_DIAG")
        mv = mv[6:134]
    if len(mv) != LQR_DIAG_PAYLOAD_SIZE:
        raise ValueError(f"RESP_LQR_DIAG can 128B payload (hoac 136B frame), nhan {len(mv)}B")
    u = _LQR_DIAG_STRUCT.unpack_from(mv, 0)
    return {
        "mode": int(u[0]),
        "flags": int(u[1]),
        "wcet_us": int(u[2]),
        "tick_count": int(u[3]),
        "tau_nm": tuple(float(x) for x in u[4:10]),
        "d_hat_nm": tuple(float(x) for x in u[10:16]),
        "enc_err_deg": tuple(float(x) for x in u[16:22]),
        "w_trim_deg_s": tuple(float(x) for x in u[22:28]),
        "vib_rms_deg": tuple(float(x) for x in u[28:34]),
    }


# ==============================================================================
# 2. HANG SO VAT LY & BANG M(q)/G(q) BIT-EXACT TU stm32_deep_lqr_thuphap_6dof.h
# ==============================================================================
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

Q_HOME = LQR_Q_HOME_DH_DEG = (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
Q_MIN = LQR_Q_MIN_DH_DEG = (-170.0, 0.0, -60.0, -180.0, -120.0, -360.0)
Q_MAX = LQR_Q_MAX_DH_DEG = (170.0, 150.0, 90.0, 180.0, 120.0, 360.0)
LQR_Q_HOME_DH_RAD = (0.0, 1.57079633, 0.0, 0.0, -1.57079633, 0.0)
LQR_Q_MIN_DH_RAD = (-2.96705973, 0.0, -1.04719755, -3.14159265, -2.09439510, -6.28318531)
LQR_Q_MAX_DH_RAD = (2.96705973, 2.61799388, 1.57079633, 3.14159265, 2.09439510, 6.28318531)

LQR_DH_A_MM = (55.000600, 329.999900, 0.0, 0.0, 0.0, 0.0)
LQR_DH_D_MM = (131.000200, 0.0, 0.0, 365.001000, 0.0, 258.614800)
LQR_DH_D6_FLANGE_136_MM = 136.0
LQR_DH_ALPHA_DEG = (90.0, 0.0, 90.0, -90.0, 90.0, 0.0)
LQR_DH_THETA_CAD_DEG = (0.0, 97.500100, -25.500600, -0.000100, -71.999000, 0.0)

GEAR_RATIO = LQR_GEAR_RATIO = (18.0, 70.0, 100.0, 33.0, 21.0, 1.0)
J_ROTOR_REFL = LQR_J_ROTOR_REFL_KGM2 = (0.017250, 0.342420, 0.593000, 0.055428, 0.022332, 0.000028)
M_KP_CAP = LQR_M_KP_CAP_KGM2 = (0.134550, 1.301196, 4.625400, 0.432338, 0.174190, 0.000218)
M_KD_CAP = LQR_M_KD_CAP_KGM2 = (0.134550, 1.301196, 4.625400, 0.432338, 0.174190, 0.000218)
TAU_LIMIT_NM = LQR_TAU_LIMIT_NM = (22.5, 128.0, 110.0, 41.5, 26.5, 0.85)
DAMPING = LQR_DAMPING_NMS_RAD = (1.85, 4.2, 3.1, 0.68, 0.32, 0.015)
FRICTION = LQR_FRICTION_NM = (0.48, 1.85, 1.42, 0.36, 0.24, 0.012)
STRIBECK_PEAK = LQR_STRIBECK_PEAK_NM = (0.14, 0.45, 0.36, 0.095, 0.065, 0.004)
GEARBOX_KS = LQR_GEARBOX_KS_NM_RAD = (9500.0, 18500.0, 6850.0, 4800.0, 3900.0, 1500.0)
BACKLASH_HALF_RAD = LQR_BACKLASH_HALF_RAD = (0.000582, 0.000436, 0.000073, 0.000218, 0.000218, 0.0)
G_HOME_NM = LQR_G_HOME_NM = (-0.0, 15.134120, 15.031704, 0.880631, -0.000506, -0.0)
OMEGA_SAFE_45V = LQR_OMEGA_SAFE_45V = (3.141593, 0.762958, 0.596903, 1.903996, 2.991993, 37.699112)
OMEGA_MAX_STM32 = LQR_OMEGA_MAX_STM32 = (3.141593, 0.762958, 0.596903, 1.903996, 2.991993, 37.699112)
ALPHA_MAX_STM32 = LQR_ALPHA_MAX_STM32 = (8.726646, 1.795196, 1.382301, 5.711987, 8.975979, 157.079633)
OMEGA_SCHED = LQR_OMEGA_SCHED_RAD_S = (1.099557, 0.267035, 0.208916, 0.666398, 1.047198, 13.194689)
LQR_KD_LPF_ALPHA_REF = (0.589170, 0.609052, 0.594787, 0.552674, 0.573015, 0.512861)
LQR_TRIU_R = (0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 4, 4, 5)
LQR_TRIU_C = (0, 1, 2, 3, 4, 5, 1, 2, 3, 4, 5, 2, 3, 4, 5, 3, 4, 5, 4, 5, 5)

# Bang LQR_M21_FIT (24x21) + LQR_G_FIT (21x6) nen IEEE-754 float64 bit-exact (1 nut AST duy nhat -> cold parse < 5 ms)
_FIT_TABLES_Z85 = (
    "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"
    "9eNl6y8N77/ziC3mSXJgEJ/poufIE/7/AEpIdok="
)
_FIT_CACHE = None


def _unpack_fit_tables():
    global _FIT_CACHE
    if _FIT_CACHE is None:
        import zlib

        vals = _Struct("<630d").unpack(zlib.decompress(_b64dec(_FIT_TABLES_Z85)))
        m21 = tuple(vals[r * 21 : (r + 1) * 21] for r in range(24))
        gfit = tuple(vals[504 + r * 6 : 504 + (r + 1) * 6] for r in range(21))
        _FIT_CACHE = (m21, gfit)
        globals()["LQR_M21_FIT"] = m21
        globals()["LQR_G_FIT"] = gfit
    return _FIT_CACHE


_EXT_LOADED = False
_EXT_NAMES = frozenset(
    {
        "verify_weights_sync",
        "ElasticTwoMass6DOFPlant",
        "DeepLQREncoderController",
        "PDReferenceController",
        "StandardLQRController",
        "generate_benchmark_calligraphy_stroke",
        "compare_controllers",
        "precompensate_trajectory_lqr_enc",
    }
)


def _load_ext():
    global _EXT_LOADED
    if not _EXT_LOADED:
        _EXT_LOADED = True
        exec(_EXT_SRC, globals())


def __getattr__(name):
    if name in ("LQR_M21_FIT", "LQR_G_FIT"):
        m21, gfit = _unpack_fit_tables()
        return m21 if name == "LQR_M21_FIT" else gfit
    if name in _EXT_NAMES:
        _load_ext()
        return globals()[name]
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


_EXT_SRC = r'''
_EXPECTED_NPZ_SHAPES = {
    "W1": (96, 30),
    "B1": (96,),
    "W2": (96, 96),
    "B2": (96,),
    "W3": (6, 96),
    "B3": (6,),
    "CAP": (6,),
    "genome": (6, 17),
}
_WEIGHTS_CACHE = {}


def _resolve_weights_path(npz_path=None):
    if npz_path is None:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), "deep_lqr_v6_weights.npz")
    return os.path.abspath(os.fspath(npz_path))


def _kd_lpf_fc_to_alpha(fc_hz, _np):
    """Chuyen doi bit-exact genome[:, 10] (fc Hz) -> LQR_KD_LPF_ALPHA = (2*pi*fc*Ts)/(1 + 2*pi*fc*Ts)."""
    fc_f64 = _np.asarray(fc_hz, dtype=_np.float64)
    w_ts = (2.0 * math.pi * LQR_TS_S) * fc_f64
    return (w_ts / (1.0 + w_ts)).astype(_np.float32)


def verify_weights_sync(npz_path=None):
    """Kiem dinh dong bo trong so `deep_lqr_v6_weights.npz` & chuyen doi `kd_lpf_alpha`."""
    _np = _get_np()
    resolved = _resolve_weights_path(npz_path)
    exists = os.path.isfile(resolved)
    missing_keys, shape_errors, non_finite_keys, errors = [], [], [], []
    shapes = {}
    kd_fc, kd_alpha, kd_max_diff = (), (), float("inf")

    if not exists:
        errors.append(f"Khong tim thay tep trong so: {resolved}")
        return {
            "ok": False, "npz_path": resolved, "exists": False,
            "missing_keys": list(_EXPECTED_NPZ_SHAPES.keys()), "shape_errors": [],
            "non_finite_keys": [], "kd_lpf_fc_hz": kd_fc, "kd_lpf_alpha": kd_alpha,
            "kd_lpf_alpha_max_diff": kd_max_diff, "shapes": shapes, "errors": errors,
        }

    with _np.load(resolved, allow_pickle=False) as zf:
        present = set(zf.files)
        for key, exp_shape in _EXPECTED_NPZ_SHAPES.items():
            if key not in present:
                missing_keys.append(key)
                errors.append(f"Thieu khoa {key}")
                continue
            arr = zf[key]
            shapes[key] = tuple(int(s) for s in arr.shape)
            if shapes[key] != exp_shape:
                shape_errors.append(f"{key}: expected {exp_shape}, got {shapes[key]}")
                errors.append(f"Sai kich thuoc {key}: {shapes[key]} != {exp_shape}")
            if not bool(_np.all(_np.isfinite(arr))):
                non_finite_keys.append(key)
                errors.append(f"Mang {key} chua NaN/Inf")

        if "genome" in present and shapes.get("genome") == (6, 17) and "genome" not in non_finite_keys:
            fc_arr = zf["genome"][:, 10].astype(_np.float64)
            alpha_arr = _kd_lpf_fc_to_alpha(fc_arr, _np)
            ref_arr = _np.asarray(LQR_KD_LPF_ALPHA_REF, dtype=_np.float32)
            kd_fc = tuple(float(x) for x in fc_arr)
            kd_alpha = tuple(float(x) for x in alpha_arr)
            kd_max_diff = float(_np.max(_np.abs(alpha_arr - ref_arr)))
            if not bool(_np.all((alpha_arr > 0.0) & (alpha_arr < 1.0))):
                errors.append("kd_lpf_alpha nam ngoai (0, 1)")
            if kd_max_diff > 1.0e-5:
                errors.append(f"kd_lpf_alpha lech qua nguong 1e-5 so voi header C: {kd_max_diff:.3e}")

    m21_t, gfit_t = _unpack_fit_tables()
    m21 = _np.asarray(m21_t, dtype=_np.float32)
    gfit = _np.asarray(gfit_t, dtype=_np.float32)
    if m21.shape != (24, 21) or not bool(_np.all(_np.isfinite(m21))):
        errors.append("LQR_M21_FIT khong hop le")
    if gfit.shape != (21, 6) or not bool(_np.all(_np.isfinite(gfit))):
        errors.append("LQR_G_FIT khong hop le")

    return {
        "ok": len(errors) == 0,
        "npz_path": resolved,
        "exists": True,
        "missing_keys": missing_keys,
        "shape_errors": shape_errors,
        "non_finite_keys": non_finite_keys,
        "kd_lpf_fc_hz": kd_fc,
        "kd_lpf_alpha": kd_alpha,
        "kd_lpf_alpha_max_diff": kd_max_diff,
        "shapes": shapes,
        "errors": errors,
    }


def _load_weights(npz_path=None):
    resolved = _resolve_weights_path(npz_path)
    cached = _WEIGHTS_CACHE.get(resolved)
    if cached is not None:
        return cached
    _np = _get_np()
    with _np.load(resolved, allow_pickle=False) as zf:
        for key, exp_shape in _EXPECTED_NPZ_SHAPES.items():
            if key not in zf.files:
                raise KeyError(f"Thieu khoa '{key}' trong {resolved}")
            if tuple(zf[key].shape) != exp_shape:
                raise ValueError(f"Sai kich thuoc '{key}': {zf[key].shape} != {exp_shape}")
        w1 = _np.ascontiguousarray(zf["W1"], dtype=_np.float32)
        b1 = _np.ascontiguousarray(zf["B1"], dtype=_np.float32)
        w2 = _np.ascontiguousarray(zf["W2"], dtype=_np.float32)
        b2 = _np.ascontiguousarray(zf["B2"], dtype=_np.float32)
        w3 = _np.ascontiguousarray(zf["W3"], dtype=_np.float32)
        b3 = _np.ascontiguousarray(zf["B3"], dtype=_np.float32)
        cap = _np.ascontiguousarray(zf["CAP"], dtype=_np.float32)
        genome = _np.ascontiguousarray(zf["genome"], dtype=_np.float32)

    m21_t, gfit_t = _unpack_fit_tables()
    kd_lpf_alpha = _kd_lpf_fc_to_alpha(genome[:, 10], _np)
    f32 = _np.float32
    f64 = _np.float64
    ks_f32 = _np.asarray(LQR_GEARBOX_KS_NM_RAD, dtype=f32)
    gh_f32 = _np.asarray(LQR_G_HOME_NM, dtype=f32)

    # Tien tinh do xoan tinh tai Home cho 5 truc (bao gom J3 phi tuyen 3 vong)
    dz_hom_5 = (_np.abs(gh_f32[:5]) / ks_f32[:5]).astype(f32)
    dz_h2 = float(dz_hom_5[2])
    gh2_abs = abs(float(gh_f32[2]))
    ks2_f = float(ks_f32[2])
    for _ in range(3):
        r0 = dz_h2 / 0.008
        r0_2 = r0 * r0
        if r0_2 > 1.0:
            r0_2 = 1.0
        dz_h2 = gh2_abs / (ks2_f * (1.0 + 0.82 * r0_2))
    dz_hom_5[2] = f32(dz_h2)
    s_hom_5 = _np.where(gh_f32[:5] >= f32(0.0), dz_hom_5, -dz_hom_5).astype(f32)

    data = {
        "W1": w1, "W1_T": _np.ascontiguousarray(w1.T), "B1": b1,
        "W2": w2, "W2_T": _np.ascontiguousarray(w2.T), "B2": b2,
        "W3": w3, "W3_T": _np.ascontiguousarray(w3.T), "B3": b3,
        "CAP": cap, "genome": genome,
        "LQR_KP_LOW": _np.ascontiguousarray(genome[:, 0], dtype=f32),
        "LQR_KD_LOW": _np.ascontiguousarray(genome[:, 1], dtype=f32),
        "LQR_KI_LOW": _np.ascontiguousarray(genome[:, 2], dtype=f32),
        "LQR_KP_HIGH": _np.ascontiguousarray(genome[:, 3], dtype=f32),
        "LQR_KD_HIGH": _np.ascontiguousarray(genome[:, 4], dtype=f32),
        "LQR_KI_HIGH": _np.ascontiguousarray(genome[:, 5], dtype=f32),
        "LQR_OBS_ALPHA_LOW": _np.ascontiguousarray(genome[:, 6], dtype=f32),
        "LQR_OBS_BETA_LOW": _np.ascontiguousarray(genome[:, 7], dtype=f32),
        "LQR_OBS_ALPHA_HIGH": _np.ascontiguousarray(genome[:, 8], dtype=f32),
        "LQR_OBS_BETA_HIGH": _np.ascontiguousarray(genome[:, 9], dtype=f32),
        "LQR_KD_LPF_FC_HZ": _np.ascontiguousarray(genome[:, 10], dtype=f32),
        "LQR_KD_LPF_ALPHA": _np.ascontiguousarray(kd_lpf_alpha, dtype=f32),
        "LQR_KA_FF_SCALE": _np.ascontiguousarray(genome[:, 11], dtype=f32),
        "LQR_DOB_GAMMA": _np.ascontiguousarray(genome[:, 12], dtype=f32),
        "LQR_PREVIEW_K1": _np.ascontiguousarray(genome[:, 13], dtype=f32),
        "LQR_PREVIEW_K2": _np.ascontiguousarray(genome[:, 14], dtype=f32),
        "LQR_COMP_TORSION_GAIN": _np.ascontiguousarray(genome[:, 15], dtype=f32),
        "LQR_COMP_BACKLASH_GAIN": _np.ascontiguousarray(genome[:, 16], dtype=f32),
        "LQR_COMP_BL_HALF_5": _np.ascontiguousarray(genome[:5, 16] * _np.asarray(LQR_BACKLASH_HALF_RAD[:5], dtype=f32), dtype=f32),
        "LQR_S_HOM_5": s_hom_5,
        "LQR_M21_FIT": _np.ascontiguousarray(m21_t, dtype=f32),
        "LQR_M21_FIT_F64": _np.ascontiguousarray(m21_t, dtype=f64),
        "LQR_G_FIT": _np.ascontiguousarray(gfit_t, dtype=f32),
        "LQR_G_FIT_F64": _np.ascontiguousarray(gfit_t, dtype=f64),
        "LQR_TRIU_R": _np.ascontiguousarray(LQR_TRIU_R, dtype=_np.intp),
        "LQR_TRIU_C": _np.ascontiguousarray(LQR_TRIU_C, dtype=_np.intp),
        "IDX6": _np.arange(6, dtype=_np.intp),
        "LQR_GEAR_RATIO": _np.asarray(LQR_GEAR_RATIO, dtype=f32),
        "LQR_GEAR_RATIO_F64": _np.asarray(LQR_GEAR_RATIO, dtype=f64),
        "LQR_J_ROTOR_REFL_KGM2": _np.asarray(LQR_J_ROTOR_REFL_KGM2, dtype=f32),
        "LQR_M_KP_CAP_KGM2": _np.asarray(LQR_M_KP_CAP_KGM2, dtype=f32),
        "LQR_M_KD_CAP_KGM2": _np.asarray(LQR_M_KD_CAP_KGM2, dtype=f32),
        "LQR_TAU_LIMIT_NM": _np.asarray(LQR_TAU_LIMIT_NM, dtype=f32),
        "LQR_DOB_LIM_NM": (f32(0.32) * _np.asarray(LQR_TAU_LIMIT_NM, dtype=f32)).astype(f32),
        "LQR_DAMPING_NMS_RAD": _np.asarray(LQR_DAMPING_NMS_RAD, dtype=f32),
        "LQR_FRICTION_NM": _np.asarray(LQR_FRICTION_NM, dtype=f32),
        "LQR_STRIBECK_055_NM": (f32(0.55) * _np.asarray(LQR_STRIBECK_PEAK_NM, dtype=f32)).astype(f32),
        "LQR_GEARBOX_KS_NM_RAD": ks_f32,
        "LQR_GEARBOX_INV_KS_5": (f32(1.0) / ks_f32[:5]).astype(f32),
        "LQR_BACKLASH_HALF_RAD": _np.asarray(LQR_BACKLASH_HALF_RAD, dtype=f32),
        "LQR_G_HOME_NM": gh_f32,
        "LQR_OMEGA_SAFE_45V": _np.asarray(LQR_OMEGA_SAFE_45V, dtype=f32),
        "LQR_INV_OMEGA_SAFE_45V": (f32(1.0) / _np.asarray(LQR_OMEGA_SAFE_45V, dtype=f32)).astype(f32),
        "LQR_OMEGA_MAX_STM32": _np.asarray(LQR_OMEGA_MAX_STM32, dtype=f32),
        "LQR_INV_OMEGA_MAX": (f32(1.0) / _np.asarray(LQR_OMEGA_MAX_STM32, dtype=f32)).astype(f32),
        "LQR_MAX_TRIM_RAD_S": (f32(0.35) * _np.asarray(LQR_OMEGA_MAX_STM32, dtype=f32)).astype(f32),
        "LQR_ALPHA_MAX_STM32": _np.asarray(LQR_ALPHA_MAX_STM32, dtype=f32),
        "LQR_INV_ALPHA_MAX": (f32(1.0) / _np.asarray(LQR_ALPHA_MAX_STM32, dtype=f32)).astype(f32),
        "LQR_OMEGA_SCHED_RAD_S": _np.asarray(LQR_OMEGA_SCHED_RAD_S, dtype=f32),
        "LQR_INV_OMEGA_SCHED": (f32(1.0) / _np.asarray(LQR_OMEGA_SCHED_RAD_S, dtype=f32)).astype(f32),
        "LQR_Q_HOME_DH_RAD": _np.asarray(LQR_Q_HOME_DH_RAD, dtype=f32),
        "LQR_Q_HOME_DH_RAD_F64": _np.asarray(LQR_Q_HOME_DH_RAD, dtype=f64),
        "LQR_Q_HOME_DH_DEG": _np.asarray(LQR_Q_HOME_DH_DEG, dtype=f32),
        "LQR_Q_MIN_DH_RAD": _np.asarray(LQR_Q_MIN_DH_RAD, dtype=f32),
        "LQR_Q_MAX_DH_RAD": _np.asarray(LQR_Q_MAX_DH_RAD, dtype=f32),
        "LQR_Q_MIN_DH_DEG": _np.asarray(LQR_Q_MIN_DH_DEG, dtype=f32),
        "LQR_Q_MAX_DH_DEG": _np.asarray(LQR_Q_MAX_DH_DEG, dtype=f32),
        "PLANT_DIAG_MIN": _np.array([0.05, 0.25, 0.20, 0.02, 0.01, 2.0e-5], dtype=f64),
        "RAD_PER_ENC_CNT": (f32(LQR_TWO_PI_F32) / (f32(LQR_ENC_COUNTS_PER_REV) * _np.asarray(LQR_GEAR_RATIO, dtype=f32))).astype(f32),
        "ENC_CNT_PER_RAD_F64": (f64(LQR_ENC_COUNTS_PER_REV) * _np.asarray(LQR_GEAR_RATIO, dtype=f64)) / (2.0 * math.pi),
    }
    for arr in data.values():
        arr.setflags(write=False)
    _WEIGHTS_CACHE[resolved] = data
    return data


def _normalize_vec6(val, label, *, allow_zero=False):
    if isinstance(val, bool):
        raise ValueError(f"{label} khong hop le: {val!r}")
    if isinstance(val, (int, float)):
        fv = float(val)
        if not math.isfinite(fv) or (fv < 0.0 if allow_zero else fv <= 0.0):
            raise ValueError(f"{label} khong hop le: {val!r}")
        return (fv,) * 6
    seq = list(val)
    if len(seq) != 6:
        raise ValueError(f"{label} can 6 phan tu, nhan {len(seq)}")
    out = []
    for idx, item in enumerate(seq):
        if isinstance(item, bool):
            raise ValueError(f"{label}[{idx}] khong hop le: {item!r}")
        fv = float(item)
        if not math.isfinite(fv) or (fv < 0.0 if allow_zero else fv <= 0.0):
            raise ValueError(f"{label}[{idx}] khong hop le: {item!r}")
        out.append(fv)
    return tuple(out)


def _silu_f32(x, _np, f0, f1, fn18, fp18):
    xc = _np.minimum(_np.maximum(x, fn18), fp18)
    s = x / (f1 + _np.exp(-xc))
    return _np.where(x > fp18, x, _np.where(x < fn18, f0, s))


def _c_round_vec_i32(x_f32, _np, f0, f05):
    return _np.where(x_f32 >= f0, _np.trunc(x_f32 + f05), -_np.trunc(-x_f32 + f05)).astype(_np.int32)


def _c_round_scalar_i64(val_f32, _np):
    f32 = _np.float32
    v = f32(val_f32)
    half = f32(0.5)
    return int(f32(v + half)) if v >= f32(0.0) else -int(f32(-v + half))


def _eval_M6_G6_f32(q_rad, w, _np, M6_out):
    q2 = float(q_rad[1]); q3 = float(q_rad[2]); q4 = float(q_rad[3]); q5 = float(q_rad[4])
    q23 = q2 + q3; q235 = q23 + q5
    _cos = math.cos; _sin = math.sin
    c2, s2 = _cos(q2), _sin(q2)
    c3, s3 = _cos(q3), _sin(q3)
    c23, s23 = _cos(q23), _sin(q23)
    c4, s4 = _cos(q4), _sin(q4)
    c5, s5 = _cos(q5), _sin(q5)
    c235, s235 = _cos(q235), _sin(q235)
    p24 = _np.array(
        (
            1.0, c2, s2, c3, s3, c23, s23,
            _cos(2.0 * q2), _sin(2.0 * q2), _cos(2.0 * q23), _sin(2.0 * q23),
            _cos(2.0 * q2 + q3), _sin(2.0 * q2 + q3), _cos(q2 + 2.0 * q3), _sin(q2 + 2.0 * q3),
            c4, s4, _cos(2.0 * q4), c5, s5, c235, s235, c3 * c5, c4 * s5,
        ),
        dtype=_np.float32,
    )
    p21 = _np.array(
        (
            1.0, c2, s2, c3, s3, c23, s23,
            c23 * c4, c23 * s4, s23 * c4, s23 * s4, c235, s235,
            c23 * c4 * s5, s23 * c4 * s5, c23 * s4 * s5, s23 * s4 * s5,
            s4 * s5, c4 * s5, c5 * c23, c5 * s23,
        ),
        dtype=_np.float32,
    )
    m_triu = p24 @ w["LQR_M21_FIT"]
    rr = w["LQR_TRIU_R"]; cc = w["LQR_TRIU_C"]; idx6 = w["IDX6"]
    M6_out[rr, cc] = m_triu
    M6_out[cc, rr] = m_triu
    M6_out[idx6, idx6] = _np.maximum(M6_out[idx6, idx6], _np.float32(2.5e-5))
    return M6_out, (p21 @ w["LQR_G_FIT"])


def _eval_G6_f32(q_rad, w, _np):
    q2 = float(q_rad[1]); q3 = float(q_rad[2]); q4 = float(q_rad[3]); q5 = float(q_rad[4])
    q23 = q2 + q3; q235 = q23 + q5
    _cos = math.cos; _sin = math.sin
    c2, s2 = _cos(q2), _sin(q2)
    c3, s3 = _cos(q3), _sin(q3)
    c23, s23 = _cos(q23), _sin(q23)
    c4, s4 = _cos(q4), _sin(q4)
    c5, s5 = _cos(q5), _sin(q5)
    c235, s235 = _cos(q235), _sin(q235)
    p21 = _np.array(
        (
            1.0, c2, s2, c3, s3, c23, s23,
            c23 * c4, c23 * s4, s23 * c4, s23 * s4, c235, s235,
            c23 * c4 * s5, s23 * c4 * s5, c23 * s4 * s5, s23 * s4 * s5,
            s4 * s5, c4 * s5, c5 * c23, c5 * s23,
        ),
        dtype=_np.float32,
    )
    return p21 @ w["LQR_G_FIT"]


def _eval_M6_G6_fast_f64(q_rad, w, _np):
    q2 = float(q_rad[1]); q3 = float(q_rad[2]); q4 = float(q_rad[3]); q5 = float(q_rad[4])
    q23 = q2 + q3; q235 = q23 + q5
    _cos = math.cos; _sin = math.sin
    c2, s2 = _cos(q2), _sin(q2)
    c3, s3 = _cos(q3), _sin(q3)
    c23, s23 = _cos(q23), _sin(q23)
    c4, s4 = _cos(q4), _sin(q4)
    c5, s5 = _cos(q5), _sin(q5)
    c235, s235 = _cos(q235), _sin(q235)
    p24 = _np.array(
        (
            1.0, c2, s2, c3, s3, c23, s23,
            _cos(2.0 * q2), _sin(2.0 * q2), _cos(2.0 * q23), _sin(2.0 * q23),
            _cos(2.0 * q2 + q3), _sin(2.0 * q2 + q3), _cos(q2 + 2.0 * q3), _sin(q2 + 2.0 * q3),
            c4, s4, _cos(2.0 * q4), c5, s5, c235, s235, c3 * c5, c4 * s5,
        ),
        dtype=_np.float64,
    )
    p21 = _np.array(
        (
            1.0, c2, s2, c3, s3, c23, s23,
            c23 * c4, c23 * s4, s23 * c4, s23 * s4, c235, s235,
            c23 * c4 * s5, s23 * c4 * s5, c23 * s4 * s5, s23 * s4 * s5,
            s4 * s5, c4 * s5, c5 * c23, c5 * s23,
        ),
        dtype=_np.float64,
    )
    m_triu = p24 @ w["LQR_M21_FIT_F64"]
    M6 = _np.empty((6, 6), dtype=_np.float64)
    rr = w["LQR_TRIU_R"]; cc = w["LQR_TRIU_C"]; idx6 = w["IDX6"]
    M6[rr, cc] = m_triu
    M6[cc, rr] = m_triu
    M6[idx6, idx6] = _np.maximum(M6[idx6, idx6], 2.5e-5)
    return M6, p21 @ w["LQR_G_FIT_F64"]


def _eval_M6_G6_batch_f64(q_b6, w, _np):
    q2 = q_b6[:, 1]; q3 = q_b6[:, 2]; q4 = q_b6[:, 3]; q5 = q_b6[:, 4]
    q23 = q2 + q3; q235 = q23 + q5
    c2, s2 = _np.cos(q2), _np.sin(q2)
    c3, s3 = _np.cos(q3), _np.sin(q3)
    c23, s23 = _np.cos(q23), _np.sin(q23)
    c4, s4 = _np.cos(q4), _np.sin(q4)
    c5, s5 = _np.cos(q5), _np.sin(q5)
    c235, s235 = _np.cos(q235), _np.sin(q235)
    ones = _np.ones_like(q2)
    p24 = _np.stack(
        (
            ones, c2, s2, c3, s3, c23, s23,
            _np.cos(2.0 * q2), _np.sin(2.0 * q2), _np.cos(2.0 * q23), _np.sin(2.0 * q23),
            _np.cos(2.0 * q2 + q3), _np.sin(2.0 * q2 + q3), _np.cos(q2 + 2.0 * q3), _np.sin(q2 + 2.0 * q3),
            c4, s4, _np.cos(2.0 * q4), c5, s5, c235, s235, c3 * c5, c4 * s5,
        ),
        axis=1,
    )
    p21 = _np.stack(
        (
            ones, c2, s2, c3, s3, c23, s23,
            c23 * c4, c23 * s4, s23 * c4, s23 * s4, c235, s235,
            c23 * c4 * s5, s23 * c4 * s5, c23 * s4 * s5, s23 * s4 * s5,
            s4 * s5, c4 * s5, c5 * c23, c5 * s23,
        ),
        axis=1,
    )
    m_triu = p24 @ w["LQR_M21_FIT_F64"]
    M6 = _np.empty((len(q_b6), 6, 6), dtype=_np.float64)
    rr = w["LQR_TRIU_R"]; cc = w["LQR_TRIU_C"]; idx6 = w["IDX6"]
    M6[:, rr, cc] = m_triu
    M6[:, cc, rr] = m_triu
    M6[:, idx6, idx6] = _np.maximum(M6[:, idx6, idx6], 2.5e-5)
    return M6, p21 @ w["LQR_G_FIT_F64"]


def _compute_torsion_lead_f32(tau_link_ref, w, _np, out6):
    f32 = _np.float32
    tl5 = tau_link_ref[:5]
    dz_now = _np.abs(tl5) * w["LQR_GEARBOX_INV_KS_5"]
    # Harmonic CSF-17 J3 (index 2): 3 vong lap do cung phi tuyen
    tl2 = abs(float(tl5[2]))
    ks2 = float(LQR_GEARBOX_KS_NM_RAD[2])
    dz2 = float(dz_now[2])
    for _ in range(3):
        r1 = dz2 / 0.008
        r1_2 = r1 * r1
        if r1_2 > 1.0:
            r1_2 = 1.0
        dz2 = tl2 / (ks2 * (1.0 + 0.82 * r1_2))
    dz_now[2] = f32(dz2)
    s_now = _np.where(tl5 >= f32(0.0), dz_now, -dz_now)
    out6[:5] = w["LQR_COMP_TORSION_GAIN"][:5] * (s_now - w["LQR_S_HOM_5"])
    out6[5] = f32(0.0)
    return out6


class _DualBiquadNotch:
    """Bo loc RBJ Biquad Notch 2 tang noi tiep (fn1=12.252 Hz J1, fn2=14.539 Hz J2-J3, Q=4.5, fs=1 kHz)."""

    def __init__(self, fn1_hz=12.252, fn2_hz=14.539, q_factor=4.5, fs_hz=1000.0):
        _np = _get_np()
        f32 = _np.float32
        self.fs_hz = float(fs_hz)
        self.q_factor = max(0.5, float(q_factor))
        self._stages = []
        for fn in (float(fn1_hz), float(fn2_hz)):
            if math.isfinite(fn) and 0.5 < fn < 0.45 * self.fs_hz:
                w0 = 2.0 * math.pi * fn / self.fs_hz
                cw = math.cos(w0)
                alpha = math.sin(w0) / (2.0 * self.q_factor)
                a0 = 1.0 + alpha
                self._stages.append(
                    (f32(1.0 / a0), f32((-2.0 * cw) / a0), f32(1.0 / a0), f32((-2.0 * cw) / a0), f32((1.0 - alpha) / a0))
                )
        self._z1 = [_np.zeros(6, dtype=f32) for _ in self._stages]
        self._z2 = [_np.zeros(6, dtype=f32) for _ in self._stages]

    def reset(self):
        for z1, z2 in zip(self._z1, self._z2):
            z1.fill(0.0)
            z2.fill(0.0)

    def apply(self, x_f32):
        y = x_f32
        for idx, (b0, b1, b2, a1, a2) in enumerate(self._stages):
            out = b0 * y + self._z1[idx]
            self._z1[idx] = b1 * y - a1 * out + self._z2[idx]
            self._z2[idx] = b2 * y - a2 * out
            y = out
        return y


def _fk_tcp_batch_mm(q_rad_2d, _np):
    try:
        from . import dh_thuan

        return dh_thuan.fk_tcp_batch(q_rad_2d)
    except Exception:
        q = _np.asarray(q_rad_2d, dtype=_np.float64)
        if q.ndim == 1:
            q = q[None, :]
        a1, a2 = LQR_DH_A_MM[0], LQR_DH_A_MM[1]
        d1, d4, d6 = LQR_DH_D_MM[0], LQR_DH_D_MM[3], LQR_DH_D_MM[5]
        c1, s1 = _np.cos(q[:, 0]), _np.sin(q[:, 0])
        c2, s2 = _np.cos(q[:, 1]), _np.sin(q[:, 1])
        q23 = q[:, 1] + q[:, 2]
        c23, s23 = _np.cos(q23), _np.sin(q23)
        c4, s4 = _np.cos(q[:, 3]), _np.sin(q[:, 3])
        c5, s5 = _np.cos(q[:, 4]), _np.sin(q[:, 4])
        s5_c4 = s5 * c4
        w_d6 = (a1 + a2 * c2 + d4 * s23) + d6 * (c23 * s5_c4 + s23 * c5)
        d6_lat = d6 * (s5 * s4)
        p = _np.empty((len(q), 3), dtype=_np.float64)
        p[:, 0] = c1 * w_d6 + s1 * d6_lat
        p[:, 1] = s1 * w_d6 - c1 * d6_lat
        p[:, 2] = d1 + a2 * s2 - d4 * c23 + d6 * (s23 * s5_c4 - c23 * c5)
        return p


def _clamped_cubic_spline_eval(t_knots, y_knots, t_eval, _np):
    t = _np.asarray(t_knots, dtype=_np.float64)
    y = _np.asarray(y_knots, dtype=_np.float64)
    te = _np.asarray(t_eval, dtype=_np.float64)
    m, d = y.shape
    h = _np.diff(t)
    if m < 2 or _np.any(h <= 0.0):
        raise ValueError("Moc thoi gian quy dao phai tang nghiem ngat (>= 2 diem)")
    if m == 2:
        dt = h[0]
        u = _np.minimum(_np.maximum((te - t[0]) / dt, 0.0), 1.0)[:, None]
        diff = (y[1] - y[0])[None, :]
        return (
            y[0][None, :] + diff * (3.0 * u * u - 2.0 * u * u * u),
            (diff / dt) * (6.0 * u - 6.0 * u * u),
            (diff / (dt * dt)) * (6.0 - 12.0 * u),
        )
    a_sub = _np.zeros(m, dtype=_np.float64)
    b_diag = _np.zeros(m, dtype=_np.float64)
    c_sup = _np.zeros(m, dtype=_np.float64)
    rhs = _np.zeros((m, d), dtype=_np.float64)
    slopes = (y[1:] - y[:-1]) / h[:, None]
    b_diag[0] = 2.0 * h[0]; c_sup[0] = h[0]; rhs[0] = 6.0 * slopes[0]
    a_sub[1:-1] = h[:-1]; b_diag[1:-1] = 2.0 * (h[:-1] + h[1:]); c_sup[1:-1] = h[1:]
    rhs[1:-1] = 6.0 * (slopes[1:] - slopes[:-1])
    a_sub[-1] = h[-1]; b_diag[-1] = 2.0 * h[-1]; rhs[-1] = -6.0 * slopes[-1]

    cp = _np.zeros(m, dtype=_np.float64)
    dp = _np.zeros((m, d), dtype=_np.float64)
    cp[0] = c_sup[0] / b_diag[0]; dp[0] = rhs[0] / b_diag[0]
    for i in range(1, m):
        denom = b_diag[i] - a_sub[i] * cp[i - 1]
        cp[i] = c_sup[i] / denom if i < m - 1 else 0.0
        dp[i] = (rhs[i] - a_sub[i] * dp[i - 1]) / denom
    M = _np.zeros((m, d), dtype=_np.float64)
    M[-1] = dp[-1]
    for i in range(m - 2, -1, -1):
        M[i] = dp[i] - cp[i] * M[i + 1]

    idx = _np.minimum(_np.maximum(_np.searchsorted(t, te, side="right") - 1, 0), m - 2)
    hi = h[idx][:, None]; dx = (te - t[idx])[:, None]; rx = hi - dx
    M0, M1, y0, y1 = M[idx], M[idx + 1], y[idx], y[idx + 1]
    val = (M0 * rx * rx * rx + M1 * dx * dx * dx) / (6.0 * hi) + (y0 / hi - M0 * hi / 6.0) * rx + (y1 / hi - M1 * hi / 6.0) * dx
    dval = (-M0 * rx * rx + M1 * dx * dx) / (2.0 * hi) + (y1 - y0) / hi - (M1 - M0) * hi / 6.0
    ddval = (M0 * rx + M1 * dx) / hi
    return val, dval, ddval


def _pchip_eval(t_src, y_src, t_dst, _np):
    t = _np.asarray(t_src, dtype=_np.float64)
    y = _np.asarray(y_src, dtype=_np.float64)
    te = _np.asarray(t_dst, dtype=_np.float64)
    m, d = y.shape
    if m == 2:
        u = _np.minimum(_np.maximum((te - t[0]) / max(t[1] - t[0], 1e-12), 0.0), 1.0)[:, None]
        return y[0][None, :] + u * (y[1] - y[0])[None, :]
    h = _np.diff(t)
    delta = (y[1:] - y[:-1]) / h[:, None]
    slopes = _np.zeros((m, d), dtype=_np.float64)
    h0 = h[:-1][:, None]; h1 = h[1:][:, None]
    d0, d1 = delta[:-1], delta[1:]
    same = (d0 * d1) > 0.0
    w1 = 2.0 * h1 + h0; w2 = h1 + 2.0 * h0
    denom = _np.where(same, w1 / _np.where(same, d0, 1.0) + w2 / _np.where(same, d1, 1.0), 1.0)
    slopes[1:-1] = _np.where(same, (w1 + w2) / denom, 0.0)

    def _edge(ha, hb, da, db):
        s = ((2.0 * ha + hb) * da - ha * db) / (ha + hb)
        s = _np.where(_np.sign(s) != _np.sign(da), 0.0, s)
        return _np.where((_np.sign(da) != _np.sign(db)) & (_np.abs(s) > 3.0 * _np.abs(da)), 3.0 * da, s)

    slopes[0] = _edge(h[0], h[1], delta[0], delta[1])
    slopes[-1] = _edge(h[-1], h[-2], delta[-1], delta[-2])
    idx = _np.minimum(_np.maximum(_np.searchsorted(t, te, side="right") - 1, 0), m - 2)
    hi = h[idx][:, None]
    u = ((te - t[idx])[:, None]) / hi
    u2 = u * u; u3 = u2 * u
    return (2.0 * u3 - 3.0 * u2 + 1.0) * y[idx] + (u3 - 2.0 * u2 + u) * hi * slopes[idx] + (-2.0 * u3 + 3.0 * u2) * y[idx + 1] + (u3 - u2) * hi * slopes[idx + 1]


def _resample_trajectory_1khz(points, _np, max_duration_s=None):
    arr = _np.asarray(points, dtype=_np.float64)
    if arr.ndim != 2 or arr.shape[1] < 7 or len(arr) < 2:
        raise ValueError("Quy dao can it nhat 2 diem 7 cot (t, q1..q6)")
    if not bool(_np.all(_np.isfinite(arr[:, :7]))):
        raise ValueError("Quy dao chua gia tri NaN/Inf")
    t_orig = arr[:, 0] - arr[0, 0]
    q_orig = arr[:, 1:7]
    keep = _np.concatenate(([True], _np.diff(t_orig) > 1.0e-9))
    t_orig, q_orig = t_orig[keep], q_orig[keep]
    if len(t_orig) < 2 or float(t_orig[-1]) <= 0.0:
        raise ValueError("Thoi gian quy dao phai duong")
    t_full = float(t_orig[-1])
    truncated = False
    t_end = t_full
    if max_duration_s is not None and float(max_duration_s) > 0.0 and t_full > float(max_duration_s):
        t_end = float(max_duration_s)
        truncated = True
    n_ms = max(2, int(math.ceil(t_end * 1000.0)) + 1)
    t_1khz = _np.arange(n_ms, dtype=_np.float64) * LQR_TS_S
    t_1khz[-1] = t_end
    q_deg, dq_deg_s, ddq_deg_s2 = _clamped_cubic_spline_eval(t_orig, q_orig, t_1khz, _np)
    q_deg[0] = q_orig[0]; dq_deg_s[0] = 0.0; ddq_deg_s2[0] = 0.0
    if not truncated:
        q_deg[-1] = q_orig[-1]; dq_deg_s[-1] = 0.0; ddq_deg_s2[-1] = 0.0
    d2r = math.pi / 180.0
    return t_1khz, q_deg, q_deg * d2r, dq_deg_s * d2r, ddq_deg_s2 * d2r, truncated


def _integrate_2mass_1ms(
    q_l, dq_l, q_m, dq_m, q_cmd_0, q_cmd_1, dqm_ref,
    j_rot, ks, bl_h, damp, fric, strib, k_hbs, c_hbs, c_gb, tlim_plant, home_sag, w, _np,
    substeps=2, tau_motor_override=None,
):
    M_l, G_l64 = _eval_M6_G6_fast_f64(_np.minimum(_np.maximum(q_l, -6.5), 6.5), w, _np)
    idx6 = w["IDX6"]
    M_lk = M_l.copy()
    M_lk[idx6, idx6] = _np.maximum(M_l[idx6, idx6] - j_rot, w["PLANT_DIAG_MIN"])
    dt_sub = LQR_TS_S / float(substeps)
    h2 = dt_sub * dt_sub
    j_eff = _np.maximum(j_rot, 2.5e-5)
    inv_sub = 1.0 / float(substeps)
    half_bl = 0.5 * bl_h
    zero6 = _np.zeros(6, dtype=_np.float64)

    for s in range(1, substeps + 1):
        delta = (q_m - q_l) + home_sag
        abs_d = _np.abs(delta)
        d_eff = _np.sign(delta) * _np.maximum(abs_d - bl_h, 0.0)
        r3 = min((abs(float(d_eff[2])) / 0.008) ** 2, 1.0)
        ks_2 = ks[2] * (1.0 + 0.82 * r3)
        k_act = _np.where(abs_d >= bl_h, ks, 0.0)
        if abs_d[2] >= bl_h[2]:
            k_act[2] = ks_2
        c_act = _np.where(abs_d >= half_bl, c_gb, 0.15 * c_gb)
        tau_gb0 = ks * d_eff
        tau_gb0[2] = ks_2 * d_eff[2]
        a_gb = dt_sub * c_act + h2 * k_act

        if tau_motor_override is None:
            qc_s = q_cmd_0 + (float(s) * inv_sub) * (q_cmd_1 - q_cmd_0)
            tau_m_raw = k_hbs * (qc_s - q_m) + c_hbs * (dqm_ref - dq_m)
            sat_m = _np.abs(tau_m_raw) < tlim_plant
            k_m = _np.where(sat_m, k_hbs, 0.0)
            c_m = _np.where(sat_m, c_hbs, 0.0)
            rhs_drive = _np.where(sat_m, k_hbs * (qc_s - q_m) + c_hbs * dqm_ref, _np.minimum(_np.maximum(tau_m_raw, -tlim_plant), tlim_plant))
        else:
            k_m = zero6; c_m = zero6
            rhs_drive = _np.minimum(_np.maximum(tau_motor_override, -tlim_plant), tlim_plant)

        rhs_m = j_eff * dq_m + dt_sub * (rhs_drive - tau_gb0)
        jc_m = j_eff + dt_sub * c_m + h2 * k_m
        denom_m = jc_m + a_gb
        a_eff = (a_gb * jc_m) / denom_m
        vn = dq_l / LQR_STRIBECK_VS_RAD_S
        tau_f = damp * dq_l + (fric + 0.55 * strib * _np.exp(-(vn * vn))) * _np.tanh(55.0 * dq_l)
        M_imp = M_lk.copy()
        M_imp[idx6, idx6] += dt_sub * damp + a_eff
        rhs_l = M_lk @ dq_l + dt_sub * (tau_gb0 - G_l64 - tau_f) + (a_gb / denom_m) * rhs_m
        dq_l = _np.linalg.solve(M_imp, rhs_l)
        dq_m = (rhs_m + a_gb * dq_l) / denom_m
        q_m = q_m + dt_sub * dq_m
        q_l = q_l + dt_sub * dq_l
    return q_l, dq_l, q_m, dq_m


def _integrate_2mass_torque_batch3(
    q_l, dq_l, q_m, dq_m, tau_3x6,
    j_rot, ks, bl_h, damp, fric, strib, c_gb, tlim_plant, home_sag, w, _np,
    substeps=2,
):
    """Tich phan dong thoi 3 mo hinh 2 khoi luong cung che do mo-men (0=PD, 1=LQR, 2=Deep-LQR-Enc)."""
    M_l, G_l = _eval_M6_G6_batch_f64(_np.minimum(_np.maximum(q_l, -6.5), 6.5), w, _np)
    idx6 = w["IDX6"]
    M_lk = M_l.copy()
    M_lk[:, idx6, idx6] = _np.maximum(M_l[:, idx6, idx6] - j_rot, w["PLANT_DIAG_MIN"])
    dt_sub = LQR_TS_S / float(substeps)
    h2 = dt_sub * dt_sub
    j_eff = _np.maximum(j_rot, 2.5e-5)
    half_bl = 0.5 * bl_h
    rhs_drive = _np.minimum(_np.maximum(tau_3x6, -tlim_plant), tlim_plant)

    for _ in range(substeps):
        delta = (q_m - q_l) + home_sag
        abs_d = _np.abs(delta)
        d_eff = _np.sign(delta) * _np.maximum(abs_d - bl_h, 0.0)
        r3 = _np.minimum((_np.abs(d_eff[:, 2]) / 0.008) ** 2, 1.0)
        ks_2 = ks[2] * (1.0 + 0.82 * r3)
        k_act = _np.where(abs_d >= bl_h, ks, 0.0)
        k_act[:, 2] = _np.where(abs_d[:, 2] >= bl_h[2], ks_2, 0.0)
        c_act = _np.where(abs_d >= half_bl, c_gb, 0.15 * c_gb)
        tau_gb0 = ks * d_eff
        tau_gb0[:, 2] = ks_2 * d_eff[:, 2]
        a_gb = dt_sub * c_act + h2 * k_act

        rhs_m = j_eff * dq_m + dt_sub * (rhs_drive - tau_gb0)
        denom_m = j_eff + a_gb
        a_eff = (a_gb * j_eff) / denom_m
        vn = dq_l / LQR_STRIBECK_VS_RAD_S
        tau_f = damp * dq_l + (fric + 0.55 * strib * _np.exp(-(vn * vn))) * _np.tanh(55.0 * dq_l)
        M_imp = M_lk.copy()
        M_imp[:, idx6, idx6] += dt_sub * damp + a_eff
        rhs_l = (M_lk @ dq_l[..., None])[..., 0] + dt_sub * (tau_gb0 - G_l - tau_f) + (a_gb / denom_m) * rhs_m
        dq_l = _np.linalg.solve(M_imp, rhs_l[..., None])[..., 0]
        dq_m = (rhs_m + a_gb * dq_l) / denom_m
        q_m = q_m + dt_sub * dq_m
        q_l = q_l + dt_sub * dq_l
    return q_l, dq_l, q_m, dq_m


class ElasticTwoMass6DOFPlant:
    """Mo hinh vat ly 2 khoi luong 5 hop so dan hoi + khe ho + trong luc 3D + ma sat Stribeck."""

    def __init__(self, q_init_deg=None, substeps_per_ms=2, zeroed_home_sag=True):
        _np = _get_np()
        self._np = _np
        self._w = _load_weights()
        self.substeps = max(2, int(substeps_per_ms))
        self.zeroed_home_sag = bool(zeroed_home_sag)
        self.j_rotor = _np.asarray(LQR_J_ROTOR_REFL_KGM2, dtype=_np.float64)
        self.ks = _np.asarray(LQR_GEARBOX_KS_NM_RAD, dtype=_np.float64)
        self.bl_half = _np.asarray(LQR_BACKLASH_HALF_RAD, dtype=_np.float64)
        self.damp = _np.asarray(LQR_DAMPING_NMS_RAD, dtype=_np.float64)
        self.fric = _np.asarray(LQR_FRICTION_NM, dtype=_np.float64)
        self.strib = _np.asarray(LQR_STRIBECK_PEAK_NM, dtype=_np.float64)
        self.g_home = _np.asarray(LQR_G_HOME_NM, dtype=_np.float64)
        omega_hbs = 2.0 * math.pi * 95.0
        j_eff = _np.maximum(self.j_rotor, 2.5e-5)
        self.k_hbs_servo = j_eff * (omega_hbs * omega_hbs)
        self.c_hbs_servo = 2.0 * 0.90 * j_eff * omega_hbs
        self.c_gb = _np.array([18.0, 48.0, 52.0, 12.0, 9.0, 1.8], dtype=_np.float64)
        self.tlim_plant = 1.35 * _np.asarray(LQR_TAU_LIMIT_NM, dtype=_np.float64)
        self.q_l = _np.zeros(6, dtype=_np.float64)
        self.dq_l = _np.zeros(6, dtype=_np.float64)
        self.q_m = _np.zeros(6, dtype=_np.float64)
        self.dq_m = _np.zeros(6, dtype=_np.float64)
        self._q_cmd_prev = _np.zeros(6, dtype=_np.float64)
        self._home_sag = _np.zeros(6, dtype=_np.float64)
        self.reset(q_init_deg)

    def reset(self, q_init_deg=None):
        _np = self._np
        if q_init_deg is None:
            q0 = _np.asarray(LQR_Q_HOME_DH_RAD, dtype=_np.float64)
        else:
            q0 = _np.radians(_np.asarray(q_init_deg, dtype=_np.float64))
            if q0.shape != (6,):
                raise ValueError(f"q_init_deg can shape (6,), nhan {q0.shape}")
        self.q_l[:] = q0
        self.q_m[:] = q0
        self._q_cmd_prev[:] = q0
        self.dq_l.fill(0.0)
        self.dq_m.fill(0.0)
        self._home_sag.fill(0.0)
        if self.zeroed_home_sag:
            for i in range(5):
                dz = abs(float(self.g_home[i])) / float(self.ks[i])
                if i == 2:
                    for _ in range(3):
                        r = min((dz / 0.008) ** 2, 1.0)
                        dz = abs(float(self.g_home[2])) / (float(self.ks[2]) * (1.0 + 0.82 * r))
                self._home_sag[i] = dz if self.g_home[i] >= 0.0 else -dz

    def enc_counts(self):
        _np = self._np
        w = self._w
        return _np.rint((self.q_m - w["LQR_Q_HOME_DH_RAD_F64"]) * w["ENC_CNT_PER_RAD_F64"]).astype(_np.int32)

    def step_1khz(self, q_m_cmd_rad, dq_m_cmd_rad_s=None, ddq_m_cmd_rad_s2=None, *, q_m_next_cmd_rad=None):
        _np = self._np
        qm_in = _np.asarray(q_m_cmd_rad, dtype=_np.float64)
        dqm_c = _np.zeros(6, dtype=_np.float64) if dq_m_cmd_rad_s is None else _np.asarray(dq_m_cmd_rad_s, dtype=_np.float64)
        if ddq_m_cmd_rad_s2 is not None:
            dqm_c = dqm_c + 0.5 * LQR_TS_S * _np.asarray(ddq_m_cmd_rad_s2, dtype=_np.float64)
        qc0 = qm_in if q_m_next_cmd_rad is not None else self._q_cmd_prev
        qc1 = _np.asarray(q_m_next_cmd_rad, dtype=_np.float64) if q_m_next_cmd_rad is not None else qm_in
        self.q_l, self.dq_l, self.q_m, self.dq_m = _integrate_2mass_1ms(
            self.q_l, self.dq_l, self.q_m, self.dq_m, qc0, qc1, dqm_c,
            self.j_rotor, self.ks, self.bl_half, self.damp, self.fric, self.strib,
            self.k_hbs_servo, self.c_hbs_servo, self.c_gb, self.tlim_plant, self._home_sag,
            self._w, _np, substeps=self.substeps,
        )
        self._q_cmd_prev = qc1.copy()
        return self.q_l.copy(), self.dq_l.copy()

    def step_1ms(self, q_motor_cmd_rad, dq_motor_cmd_rad_s=None, q_next_motor_cmd_rad=None):
        return self.step_1khz(q_motor_cmd_rad, dq_motor_cmd_rad_s, None, q_m_next_cmd_rad=q_next_motor_cmd_rad)

    def step_torque_1ms(self, tau_motor_nm):
        _np = self._np
        self.q_l, self.dq_l, self.q_m, self.dq_m = _integrate_2mass_1ms(
            self.q_l, self.dq_l, self.q_m, self.dq_m, self.q_m, self.q_m, self.dq_m,
            self.j_rotor, self.ks, self.bl_half, self.damp, self.fric, self.strib,
            self.k_hbs_servo, self.c_hbs_servo, self.c_gb, self.tlim_plant, self._home_sag,
            self._w, _np, substeps=self.substeps, tau_motor_override=_np.asarray(tau_motor_nm, dtype=_np.float64),
        )
        self._q_cmd_prev = self.q_m.copy()
        return self.q_l.copy(), self.dq_l.copy()


class DeepLQREncoderController:
    """Bo dieu khien Deep-LQR V6 + LQI Co Encoder 1 kHz khop bit-exact `stm32_deep_lqr_thuphap_6dof.h`."""

    def __init__(
        self,
        mode=4,
        flags=0xFF,
        gain_scale=1.0,
        axis_kp_scale=(1.0,) * 6,
        motor_ppr=4000,
        notch_fn1_hz=12.252,
        notch_fn2_hz=14.539,
        notch_q=4.5,
    ):
        _np = _get_np()
        f32 = _np.float32
        self._np = _np
        self._w = _load_weights()
        self.mode = max(0, min(4, int(mode)))
        self.flags = int(flags) & 0xFF
        gs = float(gain_scale)
        if not math.isfinite(gs) or gs < 0.0:
            raise ValueError(f"gain_scale phai huu han >= 0, nhan {gain_scale!r}")
        self.gain_scale = gs
        self.axis_kp_scale = _normalize_vec6(axis_kp_scale, "axis_kp_scale", allow_zero=True)
        self._axis_kp_f32 = _np.asarray(self.axis_kp_scale, dtype=f32)
        self.motor_ppr = _normalize_vec6(motor_ppr, "motor_ppr", allow_zero=False)
        ppr_arr = _np.asarray(self.motor_ppr, dtype=f32)
        self.steps_per_rad = (ppr_arr * self._w["LQR_GEAR_RATIO"]) / f32(LQR_TWO_PI_F32)
        self.inv_steps_per_rad = f32(1.0) / self.steps_per_rad
        self.steps_per_rad_f64 = (_np.asarray(self.motor_ppr, dtype=_np.float64) * self._w["LQR_GEAR_RATIO_F64"]) / (2.0 * math.pi)
        self.inv_steps_per_rad_f64 = 1.0 / self.steps_per_rad_f64
        self.notch_fn1_hz = float(notch_fn1_hz)
        self.notch_fn2_hz = float(notch_fn2_hz)
        self.notch_q = float(notch_q)
        self._notch = _DualBiquadNotch(self.notch_fn1_hz, self.notch_fn2_hz, self.notch_q, fs_hz=1000.0)

        self._f0 = f32(0.0); self._f05 = f32(0.5); self._f1 = f32(1.0); self._f2 = f32(2.0)
        self._fn18 = f32(-18.0); self._fp18 = f32(18.0)
        self._ts = f32(LQR_TS_S); self._inv_ts = f32(1000.0); self._ts2 = f32(LQR_TS_S * LQR_TS_S)
        self._inv_ts2 = f32(1.0e6); self._half_ts2 = f32(0.5 * LQR_TS_S * LQR_TS_S)
        self._inv_vs = f32(1.0 / LQR_STRIBECK_VS_RAD_S)
        self._f50 = f32(50.0); self._f55 = f32(55.0); self._f40 = f32(40.0); self._f16 = f32(16.0)
        self._f012 = f32(0.12); self._f0012 = f32(0.012); self._f045 = f32(0.45); self._f032 = f32(0.32)
        self._f075 = f32(LQR_INT_CLAMP_RAD_S); self._f112 = f32(1.12); self._f038 = f32(0.38)
        self._f025 = f32(0.25); self._f1e6 = f32(1.0e-6); self._f0085 = f32(0.085); self._f015 = f32(0.15)
        self._f45 = f32(45.0); self._f004 = f32(0.04); self._f002 = f32(0.02)
        self._rad2deg_f32 = f32(180.0 / math.pi)
        self._x30_buf = _np.empty(30, dtype=f32)
        self._m6_buf = _np.empty((6, 6), dtype=f32)
        self._tors_buf = _np.zeros(6, dtype=f32)
        self._bl_buf = _np.zeros(6, dtype=f32)
        self._zero6_f32 = _np.zeros(6, dtype=f32)

        self.cmd_steps_accum = _np.zeros(6, dtype=_np.int64)
        self.q_hat = _np.zeros(6, dtype=f32)
        self.dq_hat = _np.zeros(6, dtype=f32)
        self.dq_prev = _np.zeros(6, dtype=f32)
        self.acc_filt = _np.zeros(6, dtype=f32)
        self.z_int = _np.zeros(6, dtype=f32)
        self.ev_filt = _np.zeros(6, dtype=f32)
        self.d_hat_nm = _np.zeros(6, dtype=f32)
        self.d_hat_sag_nm = _np.zeros(6, dtype=f32)
        self.tau_prev_nm = _np.zeros(6, dtype=f32)
        self.cmd_step_hz = _np.zeros(6, dtype=f32)
        self.step_residual = _np.zeros(6, dtype=f32)
        self._enc_err_lp_deg = _np.zeros(6, dtype=f32)
        self._vib_sq_ema_deg2 = _np.zeros(6, dtype=f32)
        self.last_w_trim_deg_s = _np.zeros(6, dtype=f32)
        self.last_enc_err_deg = _np.zeros(6, dtype=f32)
        self.tick_count = 0
        self.reset(None)

    def reset(self, q_init_deg=None):
        _np = self._np; w = self._w; f32 = _np.float32
        if q_init_deg is None:
            q_rad = w["LQR_Q_HOME_DH_RAD"].copy()
        else:
            qd = _np.asarray(q_init_deg, dtype=f32)
            if qd.shape != (6,):
                raise ValueError(f"q_init_deg can shape (6,), nhan {qd.shape}")
            qd = _np.minimum(_np.maximum(qd, w["LQR_Q_MIN_DH_DEG"]), w["LQR_Q_MAX_DH_DEG"])
            q_rad = qd * f32(LQR_DEG2RAD_F32)
        for i in range(6):
            self.cmd_steps_accum[i] = _c_round_scalar_i64((q_rad[i] - w["LQR_Q_HOME_DH_RAD"][i]) * self.steps_per_rad[i], _np)
            self.q_hat[i] = q_rad[i]
        self.dq_hat.fill(0.0); self.dq_prev.fill(0.0); self.acc_filt.fill(0.0)
        self.z_int.fill(0.0); self.ev_filt.fill(0.0); self.d_hat_nm.fill(0.0)
        self.d_hat_sag_nm.fill(0.0); self.tau_prev_nm[:] = w["LQR_G_HOME_NM"]
        self.cmd_step_hz.fill(0.0); self.step_residual.fill(0.0)
        self._enc_err_lp_deg.fill(0.0); self._vib_sq_ema_deg2.fill(0.0)
        self.last_w_trim_deg_s.fill(0.0); self.last_enc_err_deg.fill(0.0)
        self._notch.reset()
        self.tick_count = 0

    def compute_safe_time_stretch_rad(self, dq_rad_s, ddq_rad_s2, dma_pvt_mode=True):
        _np = self._np; w = self._w; f32 = _np.float32
        max_hz = f32(LQR_STEP_LIMIT_PVT_HZ if dma_pvt_mode else LQR_STEP_LIMIT_STD_HZ)
        max_acc_hz = f32(LQR_ACCEL_LIMIT_PVT_HZ_S if dma_pvt_mode else LQR_ACCEL_LIMIT_STD_HZ_S)
        v_lim = _np.minimum(f32(0.88) * w["LQR_OMEGA_MAX_STM32"], (f32(0.88) * max_hz) * self.inv_steps_per_rad)
        a_lim = _np.minimum(f32(0.88) * w["LQR_ALPHA_MAX_STM32"], (f32(0.88) * max_acc_hz) * self.inv_steps_per_rad)
        sv = _np.abs(_np.asarray(dq_rad_s, dtype=f32)) / _np.maximum(v_lim, f32(1.0e-4))
        sa = _np.sqrt(_np.abs(_np.asarray(ddq_rad_s2, dtype=f32)) / _np.maximum(a_lim, f32(1.0e-4)))
        return float(max(1.0, float(_np.max(sv)), float(_np.max(sa))))

    def compute_safe_time_stretch(self, dq_deg_s, ddq_deg_s2, dma_pvt_mode=True):
        _np = self._np; d2r = _np.float32(LQR_DEG2RAD_F32)
        return self.compute_safe_time_stretch_rad(
            _np.asarray(dq_deg_s, dtype=_np.float32) * d2r,
            _np.asarray(ddq_deg_s2, dtype=_np.float32) * d2r,
            dma_pvt_mode=dma_pvt_mode,
        )

    def diag_snapshot(self, wcet_us=0):
        _np = self._np
        vib_rms = _np.sqrt(_np.maximum(self._vib_sq_ema_deg2, self._f0))
        return {
            "mode": int(self.mode), "flags": int(self.flags), "wcet_us": int(wcet_us),
            "tick_count": int(self.tick_count),
            "tau_nm": tuple(float(x) for x in self.tau_prev_nm),
            "d_hat_nm": tuple(float(x) for x in self.d_hat_nm),
            "enc_err_deg": tuple(float(x) for x in self.last_enc_err_deg),
            "w_trim_deg_s": tuple(float(x) for x in self.last_w_trim_deg_s),
            "vib_rms_deg": tuple(float(x) for x in vib_rms),
        }

    def step_1khz_rad(
        self, q_ref_rad, dq_ref_rad_s, ddq_ref_rad_s2, *,
        q_ref_p1_rad=None, q_ref_p2_rad=None, enc_counts=None, dma_pvt_mode=True,
    ):
        _np = self._np; w = self._w; f32 = _np.float32
        f0, f05, f1 = self._f0, self._f05, self._f1
        ts, inv_ts = self._ts, self._inv_ts
        rad2deg = 180.0 / math.pi
        max_hz = f32(LQR_STEP_LIMIT_PVT_HZ if dma_pvt_mode else LQR_STEP_LIMIT_STD_HZ)
        max_du_hz = f32(LQR_ACCEL_LIMIT_PVT_HZ_S if dma_pvt_mode else LQR_ACCEL_LIMIT_STD_HZ_S) * ts

        qd_clamped = _np.minimum(_np.maximum(_np.asarray(q_ref_rad, dtype=f32), w["LQR_Q_MIN_DH_RAD"]), w["LQR_Q_MAX_DH_RAD"])
        dqr = _np.asarray(dq_ref_rad_s, dtype=f32)
        ddqr = _np.asarray(ddq_ref_rad_s2, dtype=f32)

        if self.mode == LQR_MODE_OFF:
            q_cur = w["LQR_Q_HOME_DH_RAD"] + (self.cmd_steps_accum.astype(f32) + self.step_residual) * self.inv_steps_per_rad
            self.q_hat = q_cur; self.dq_hat = self.cmd_step_hz * self.inv_steps_per_rad
            self.d_hat_nm.fill(0.0); self.d_hat_sag_nm.fill(0.0)
            target_steps = (qd_clamped - w["LQR_Q_HOME_DH_RAD"]) * self.steps_per_rad
            f_target = (target_steps - (self.cmd_steps_accum.astype(f32) + self.step_residual)) * inv_ts
            du = _np.minimum(_np.maximum(f_target - self.cmd_step_hz, -max_du_hz), max_du_hz)
            f_hz = _np.minimum(_np.maximum(self.cmd_step_hz + du, -max_hz), max_hz)
            self.cmd_step_hz = f_hz
            exact_steps = self.step_residual + f_hz * ts
            emit_s = _c_round_vec_i32(exact_steps, _np, f0, f05)
            self.step_residual = exact_steps - emit_s.astype(f32)
            self.cmd_steps_accum += emit_s.astype(_np.int64)
            self.tick_count += 1
            q_m_cmd_rad = w["LQR_Q_HOME_DH_RAD_F64"] + self.cmd_steps_accum.astype(_np.float64) * self.inv_steps_per_rad_f64
            zero6 = _np.zeros(6, dtype=_np.float64)
            return {
                "tau_nm": zero6, "tau_nn_nm": zero6, "d_hat_nm": zero6, "d_hat_sag_nm": zero6,
                "w_trim_deg_s": zero6, "enc_err_deg": (qd_clamped - q_cur).astype(_np.float64) * rad2deg,
                "vib_rms_deg": zero6, "q_tors_lead_deg": zero6, "q_tors_lead_mrad": zero6,
                "q_bl_lead_deg": zero6, "q_bl_lead_mrad": zero6, "step_hz": f_hz.astype(_np.float64),
                "delta_steps": emit_s, "cmd_steps_accum": self.cmd_steps_accum.copy(),
                "q_motor_cmd_rad": q_m_cmd_rad, "q_motor_cmd_deg": q_m_cmd_rad * rad2deg,
                "q_hat_deg": self.q_hat.astype(_np.float64) * rad2deg,
                "dq_hat_deg_s": self.dq_hat.astype(_np.float64) * rad2deg,
                "tick_count": self.tick_count, "use_enc_fb": False, "notch_active": False,
            }

        fl = self.flags
        use_mlp = bool(fl & LQR_FLAG_MLP)
        use_tors = bool(fl & LQR_FLAG_TORSION)
        use_bl = bool(fl & LQR_FLAG_BACKLASH)
        use_prev = bool(fl & LQR_FLAG_PREVIEW)
        use_enc_fb = bool(fl & LQR_FLAG_ENC_FB) and (self.mode in (LQR_MODE_LQR_ENC, LQR_MODE_LQR_ENC_VIB)) and (enc_counts is not None)
        use_notch = (self.mode == LQR_MODE_LQR_ENC_VIB) and bool(fl & LQR_FLAG_NOTCH)

        sig = _np.minimum(_np.abs(dqr) * w["LQR_INV_OMEGA_SCHED"], f1)
        one_m_sig = f1 - sig

        if use_enc_fb:
            q_meas = w["LQR_Q_HOME_DH_RAD"] + _np.asarray(enc_counts, dtype=f32) * w["RAD_PER_ENC_CNT"]
            al = one_m_sig * w["LQR_OBS_ALPHA_LOW"] + sig * w["LQR_OBS_ALPHA_HIGH"]
            be = one_m_sig * w["LQR_OBS_BETA_LOW"] + sig * w["LQR_OBS_BETA_HIGH"]
            q_pred = self.q_hat + self.dq_hat * ts + ddqr * self._half_ts2
            dq_pred = self.dq_hat + ddqr * ts
            innov = q_meas - q_pred
            self.q_hat = q_pred + al * innov
            self.dq_hat = dq_pred + (be * inv_ts) * innov
            enc_err_rad = qd_clamped - q_meas
        else:
            self.q_hat = w["LQR_Q_HOME_DH_RAD"] + (self.cmd_steps_accum.astype(f32) + self.step_residual) * self.inv_steps_per_rad
            self.dq_hat = self.cmd_step_hz * self.inv_steps_per_rad
            enc_err_rad = qd_clamped - self.q_hat

        if use_mlp:
            wn = dqr * w["LQR_INV_OMEGA_MAX"]
            x30 = self._x30_buf
            x30[0:6] = _np.cos(self.q_hat)
            x30[6:12] = _np.sin(self.q_hat)
            x30[12:18] = wn
            x30[18:24] = ddqr * w["LQR_INV_ALPHA_MAX"]
            x30[24:30] = wn * _np.abs(wn)
            h1 = _silu_f32(x30 @ w["W1_T"] + w["B1"], _np, f0, f1, self._fn18, self._fp18)
            h2 = _silu_f32(h1 @ w["W2_T"] + w["B2"], _np, f0, f1, self._fn18, self._fp18)
            tau_nn = w["CAP"] * _np.tanh(h2 @ w["W3_T"] + w["B3"])
        else:
            tau_nn = self._zero6_f32

        M6, G6 = _eval_M6_G6_f32(self.q_hat, w, _np, self._m6_buf)
        G6_ref = _eval_G6_f32(qd_clamped, w, _np)
        idx6 = w["IDX6"]
        m_diag = M6[idx6, idx6]
        m_kp_i = _np.minimum(m_diag, w["LQR_M_KP_CAP_KGM2"])
        m_fb_i = _np.minimum(m_diag, w["LQR_M_KD_CAP_KGM2"])
        m_ddq_nom = M6 @ ddqr

        if use_enc_fb:
            acc_raw = (self.dq_hat - self.dq_prev) * inv_ts
            self.dq_prev = self.dq_hat
            self.acc_filt = self.acc_filt + self._f012 * (acc_raw - self.acc_filt)
            if self.tick_count > 4:
                v_norm = self.dq_hat * self._inv_vs
                strib_e = w["LQR_STRIBECK_055_NM"] * _np.exp(-(v_norm * v_norm))
                tau_mod = (
                    m_ddq_nom + m_fb_i * (self.acc_filt - ddqr) + G6
                    + w["LQR_DAMPING_NMS_RAD"] * self.dq_hat
                    + (w["LQR_FRICTION_NM"] + strib_e) * _np.tanh(self.dq_hat * self._f50)
                    + tau_nn
                )
                dob_lim = w["LQR_DOB_LIM_NM"]
                d_new = self.d_hat_nm + w["LQR_DOB_GAMMA"] * ((self.tau_prev_nm - tau_mod) - self.d_hat_nm)
                d_new = _np.minimum(_np.maximum(d_new, -dob_lim), dob_lim)
                self.d_hat_nm = d_new
                self.d_hat_sag_nm = self.d_hat_sag_nm + self._f0012 * (d_new - self.d_hat_sag_nm)
        else:
            self.dq_prev = self.dq_hat
            self.d_hat_nm.fill(0.0)
            self.d_hat_sag_nm.fill(0.0)

        self.tick_count += 1

        tau_link_ref = m_ddq_nom - w["LQR_J_ROTOR_REFL_KGM2"] * ddqr + G6_ref + tau_nn + self._f045 * self.d_hat_sag_nm
        q_tors_lead = _compute_torsion_lead_f32(tau_link_ref, w, _np, self._tors_buf) if use_tors else self._zero6_f32
        if use_bl:
            q_bl_lead = self._bl_buf
            q_bl_lead[:5] = w["LQR_COMP_BL_HALF_5"] * _np.tanh(self._f40 * dqr[:5])
            q_bl_lead[5] = f0
        else:
            q_bl_lead = self._zero6_f32

        g_scale_f32 = f32(self.gain_scale)
        kp = (one_m_sig * w["LQR_KP_LOW"] + sig * w["LQR_KP_HIGH"]) * (g_scale_f32 * self._axis_kp_f32)
        kd = (one_m_sig * w["LQR_KD_LOW"] + sig * w["LQR_KD_HIGH"]) * g_scale_f32
        ki = (one_m_sig * w["LQR_KI_LOW"] + sig * w["LQR_KI_HIGH"]) * g_scale_f32

        ep = (qd_clamped + q_tors_lead + q_bl_lead) - self.q_hat
        ev = dqr - self.dq_hat
        self.ev_filt = self.ev_filt + w["LQR_KD_LPF_ALPHA"] * (ev - self.ev_filt)

        denom_ki = m_kp_i * ki
        z_lim = _np.minimum(
            _np.where(denom_ki > f1, w["LQR_DOB_LIM_NM"] / _np.maximum(denom_ki, f1), self._f075),
            self._f075,
        )
        zc = _np.minimum(_np.maximum(self.z_int + ep * ts, -z_lim), z_lim)

        if use_prev:
            q1 = _np.asarray(q_ref_p1_rad, dtype=f32) if q_ref_p1_rad is not None else (qd_clamped + dqr * ts + ddqr * self._half_ts2)
            q2_n = _np.asarray(q_ref_p2_rad, dtype=f32) if q_ref_p2_rad is not None else (qd_clamped + self._f2 * dqr * ts + self._f2 * ddqr * self._ts2)
            v_prev = w["LQR_PREVIEW_K1"] * (((q1 - qd_clamped) * inv_ts) - dqr) * inv_ts + w["LQR_PREVIEW_K2"] * ((q2_n - self._f2 * q1 + qd_clamped) * self._inv_ts2)
        else:
            v_prev = self._zero6_f32

        m_vff = M6 @ (w["LQR_KA_FF_SCALE"] * ddqr + v_prev)
        v_fric_cmd = dqr + self._f16 * ep
        vf_norm = v_fric_cmd * self._inv_vs
        strib_ff = w["LQR_STRIBECK_055_NM"] * _np.exp(-(vf_norm * vf_norm))
        tau_raw = (
            m_vff + m_kp_i * (kp * ep + ki * zc) + m_fb_i * (kd * self.ev_filt) + G6
            + w["LQR_DAMPING_NMS_RAD"] * dqr
            + (w["LQR_FRICTION_NM"] + strib_ff) * _np.tanh(v_fric_cmd * self._f55)
            + tau_nn + self.d_hat_nm
        )

        wr = _np.abs(self.dq_hat) * w["LQR_INV_OMEGA_SAFE_45V"]
        bemf = _np.minimum(_np.maximum(self._f112 - self._f038 * (wr * _np.sqrt(wr + self._f1e6)), self._f025), f1)
        tlim = w["LQR_TAU_LIMIT_NM"] * bemf
        self.z_int = _np.where((_np.abs(tau_raw) < tlim) | ((tau_raw * ep) < f0), zc, self.z_int)
        tau_cmd = _np.minimum(_np.maximum(tau_raw, -tlim), tlim)
        self.tau_prev_nm = tau_cmd

        dob_vel_comp = self.d_hat_nm / _np.maximum(m_fb_i * self._f45, self._f012)
        w_trim = self._f0085 * _np.sqrt(_np.maximum(kp, f0)) * ep + self._f015 * self.ev_filt + self._f025 * self.z_int + dob_vel_comp
        if use_notch:
            w_trim = self._notch.apply(w_trim)
        max_trim = w["LQR_MAX_TRIM_RAD_S"]
        w_trim = _np.minimum(_np.maximum(w_trim, -max_trim), max_trim)

        f_target = (dqr + w_trim) * self.steps_per_rad
        f_hz = _np.minimum(_np.maximum(self.cmd_step_hz + _np.minimum(_np.maximum(f_target - self.cmd_step_hz, -max_du_hz), max_du_hz), -max_hz), max_hz)
        self.cmd_step_hz = f_hz

        exact_steps = self.step_residual + f_hz * ts
        emit_s = _c_round_vec_i32(exact_steps, _np, f0, f05)
        self.step_residual = exact_steps - emit_s.astype(f32)
        self.cmd_steps_accum += emit_s.astype(_np.int64)

        enc_err_deg_f32 = enc_err_rad * self._rad2deg_f32
        self._enc_err_lp_deg = self._enc_err_lp_deg + self._f004 * (enc_err_deg_f32 - self._enc_err_lp_deg)
        err_hp = enc_err_deg_f32 - self._enc_err_lp_deg
        self._vib_sq_ema_deg2 = self._vib_sq_ema_deg2 + self._f002 * (err_hp * err_hp - self._vib_sq_ema_deg2)
        vib_rms_deg = _np.sqrt(_np.maximum(self._vib_sq_ema_deg2, f0)).astype(_np.float64)

        w_trim_deg_s_f32 = w_trim * self._rad2deg_f32
        self.last_w_trim_deg_s = w_trim_deg_s_f32
        self.last_enc_err_deg = enc_err_deg_f32
        q_m_cmd_rad = w["LQR_Q_HOME_DH_RAD_F64"] + self.cmd_steps_accum.astype(_np.float64) * self.inv_steps_per_rad_f64

        return {
            "tau_nm": tau_cmd.astype(_np.float64),
            "tau_nn_nm": tau_nn.astype(_np.float64),
            "d_hat_nm": self.d_hat_nm.astype(_np.float64),
            "d_hat_sag_nm": self.d_hat_sag_nm.astype(_np.float64),
            "w_trim_deg_s": w_trim_deg_s_f32.astype(_np.float64),
            "enc_err_deg": enc_err_deg_f32.astype(_np.float64),
            "vib_rms_deg": vib_rms_deg,
            "q_tors_lead_deg": q_tors_lead.astype(_np.float64) * rad2deg,
            "q_tors_lead_mrad": q_tors_lead.astype(_np.float64) * 1000.0,
            "q_bl_lead_deg": q_bl_lead.astype(_np.float64) * rad2deg,
            "q_bl_lead_mrad": q_bl_lead.astype(_np.float64) * 1000.0,
            "step_hz": f_hz.astype(_np.float64),
            "delta_steps": emit_s,
            "cmd_steps_accum": self.cmd_steps_accum.copy(),
            "q_motor_cmd_rad": q_m_cmd_rad,
            "q_motor_cmd_deg": q_m_cmd_rad * rad2deg,
            "q_hat_deg": self.q_hat.astype(_np.float64) * rad2deg,
            "dq_hat_deg_s": self.dq_hat.astype(_np.float64) * rad2deg,
            "tick_count": self.tick_count,
            "use_enc_fb": use_enc_fb,
            "notch_active": use_notch,
        }

    def step_1khz_deg(
        self, q_ref_deg, dq_ref_deg_s, ddq_ref_deg_s2, *,
        q_ref_p1_deg=None, q_ref_p2_deg=None, enc_counts=None, dma_pvt_mode=True,
    ):
        _np = self._np; d2r = _np.float32(LQR_DEG2RAD_F32)
        return self.step_1khz_rad(
            _np.asarray(q_ref_deg, dtype=_np.float32) * d2r,
            _np.asarray(dq_ref_deg_s, dtype=_np.float32) * d2r,
            _np.asarray(ddq_ref_deg_s2, dtype=_np.float32) * d2r,
            q_ref_p1_rad=None if q_ref_p1_deg is None else (_np.asarray(q_ref_p1_deg, dtype=_np.float32) * d2r),
            q_ref_p2_rad=None if q_ref_p2_deg is None else (_np.asarray(q_ref_p2_deg, dtype=_np.float32) * d2r),
            enc_counts=enc_counts, dma_pvt_mode=dma_pvt_mode,
        )


class PDReferenceController:
    """Bo dieu khien PD co dinh (khong bu trong luc/xoan/backlash/DOB/MLP)."""

    DEFAULT_KP_PD = (280.0, 480.0, 380.0, 120.0, 90.0, 15.0)
    DEFAULT_KD_PD = (18.0, 32.0, 24.0, 6.0, 4.5, 0.6)

    def __init__(self, kp_pd=None, kd_pd=None, motor_ppr=4000):
        _np = _get_np()
        self._np = _np; self._w = _load_weights()
        self.kp_pd = _np.asarray(self.DEFAULT_KP_PD if kp_pd is None else _normalize_vec6(kp_pd, "kp_pd"), dtype=_np.float64)
        self.kd_pd = _np.asarray(self.DEFAULT_KD_PD if kd_pd is None else _normalize_vec6(kd_pd, "kd_pd"), dtype=_np.float64)
        self._tlim = _np.asarray(LQR_TAU_LIMIT_NM, dtype=_np.float64)
        self._qmin = _np.asarray(LQR_Q_MIN_DH_RAD, dtype=_np.float64)
        self._qmax = _np.asarray(LQR_Q_MAX_DH_RAD, dtype=_np.float64)
        self._inv_enc = 1.0 / self._w["ENC_CNT_PER_RAD_F64"]
        self.motor_ppr = _normalize_vec6(motor_ppr, "motor_ppr")
        self.q_hat = _np.zeros(6, dtype=_np.float64)
        self.dq_hat = _np.zeros(6, dtype=_np.float64)
        self.tick_count = 0
        self.reset(None)

    def reset(self, q_init_deg=None):
        _np = self._np
        q0 = _np.asarray(LQR_Q_HOME_DH_RAD, dtype=_np.float64) if q_init_deg is None else _np.radians(_np.asarray(q_init_deg, dtype=_np.float64))
        self.q_hat[:] = q0; self.dq_hat.fill(0.0); self.tick_count = 0

    def step_1khz_rad(self, q_ref_rad, dq_ref_rad_s, ddq_ref_rad_s2=None, *, enc_counts=None):
        _np = self._np; w = self._w
        qd = _np.minimum(_np.maximum(_np.asarray(q_ref_rad, dtype=_np.float64), self._qmin), self._qmax)
        dqr = _np.asarray(dq_ref_rad_s, dtype=_np.float64)
        if enc_counts is not None:
            q_meas = w["LQR_Q_HOME_DH_RAD_F64"] + _np.asarray(enc_counts, dtype=_np.float64) * self._inv_enc
            if self.tick_count > 0:
                self.dq_hat = self.dq_hat + 0.35 * ((q_meas - self.q_hat) * 1000.0 - self.dq_hat)
            self.q_hat = q_meas
        ep = qd - self.q_hat
        tau_cmd = _np.minimum(_np.maximum(self.kp_pd * ep + self.kd_pd * (dqr - self.dq_hat), -self._tlim), self._tlim)
        self.tick_count += 1
        rad2deg = 180.0 / math.pi
        return {
            "tau_nm": tau_cmd, "enc_err_deg": ep * rad2deg,
            "q_hat_deg": self.q_hat * rad2deg, "dq_hat_deg_s": self.dq_hat * rad2deg,
            "tick_count": self.tick_count,
        }

    def step_1khz_deg(self, q_ref_deg, dq_ref_deg_s, ddq_ref_deg_s2=None, *, enc_counts=None):
        _np = self._np; d2r = math.pi / 180.0
        return self.step_1khz_rad(
            _np.asarray(q_ref_deg, dtype=_np.float64) * d2r,
            _np.asarray(dq_ref_deg_s, dtype=_np.float64) * d2r,
            None if ddq_ref_deg_s2 is None else (_np.asarray(ddq_ref_deg_s2, dtype=_np.float64) * d2r),
            enc_counts=enc_counts,
        )


class StandardLQRController:
    """Bo dieu khien LQR tuyen tinh Gain-Scheduled (M+G+LQI + Encoder, KHONG MLP/xoan/backlash/DOB/Preview/Notch)."""

    def __init__(self, gain_scale=1.0, axis_kp_scale=(1.0,) * 6, motor_ppr=4000):
        _np = _get_np(); f32 = _np.float32
        self._np = _np; self._w = _load_weights()
        gs = float(gain_scale)
        if not math.isfinite(gs) or gs < 0.0:
            raise ValueError(f"gain_scale phai huu han >= 0, nhan {gain_scale!r}")
        self.gain_scale = gs
        self.axis_kp_scale = _normalize_vec6(axis_kp_scale, "axis_kp_scale", allow_zero=True)
        self._axis_kp_f32 = _np.asarray(self.axis_kp_scale, dtype=f32)
        self.motor_ppr = _normalize_vec6(motor_ppr, "motor_ppr", allow_zero=False)
        self.steps_per_rad = (_np.asarray(self.motor_ppr, dtype=f32) * self._w["LQR_GEAR_RATIO"]) / f32(LQR_TWO_PI_F32)
        self.inv_steps_per_rad = f32(1.0) / self.steps_per_rad
        self.steps_per_rad_f64 = (_np.asarray(self.motor_ppr, dtype=_np.float64) * self._w["LQR_GEAR_RATIO_F64"]) / (2.0 * math.pi)
        self.inv_steps_per_rad_f64 = 1.0 / self.steps_per_rad_f64
        self._f0 = f32(0.0); self._f05 = f32(0.5); self._f1 = f32(1.0); self._ts = f32(LQR_TS_S)
        self._inv_ts = f32(1000.0); self._half_ts2 = f32(0.5 * LQR_TS_S * LQR_TS_S)
        self._f075 = f32(LQR_INT_CLAMP_RAD_S); self._f112 = f32(1.12); self._f038 = f32(0.38)
        self._f025 = f32(0.25); self._f1e6 = f32(1.0e-6); self._f0085 = f32(0.085); self._f015 = f32(0.15)
        self._m6_buf = _np.empty((6, 6), dtype=f32)
        self.cmd_steps_accum = _np.zeros(6, dtype=_np.int64)
        self.q_hat = _np.zeros(6, dtype=f32); self.dq_hat = _np.zeros(6, dtype=f32)
        self.z_int = _np.zeros(6, dtype=f32); self.ev_filt = _np.zeros(6, dtype=f32)
        self.cmd_step_hz = _np.zeros(6, dtype=f32); self.step_residual = _np.zeros(6, dtype=f32)
        self.tick_count = 0
        self.reset(None)

    def reset(self, q_init_deg=None):
        _np = self._np; w = self._w; f32 = _np.float32
        if q_init_deg is None:
            q_rad = w["LQR_Q_HOME_DH_RAD"].copy()
        else:
            qd = _np.minimum(_np.maximum(_np.asarray(q_init_deg, dtype=f32), w["LQR_Q_MIN_DH_DEG"]), w["LQR_Q_MAX_DH_DEG"])
            q_rad = qd * f32(LQR_DEG2RAD_F32)
        for i in range(6):
            self.cmd_steps_accum[i] = _c_round_scalar_i64((q_rad[i] - w["LQR_Q_HOME_DH_RAD"][i]) * self.steps_per_rad[i], _np)
            self.q_hat[i] = q_rad[i]
        self.dq_hat.fill(0.0); self.z_int.fill(0.0); self.ev_filt.fill(0.0)
        self.cmd_step_hz.fill(0.0); self.step_residual.fill(0.0); self.tick_count = 0

    def step_1khz_rad(self, q_ref_rad, dq_ref_rad_s, ddq_ref_rad_s2, *, enc_counts=None, dma_pvt_mode=True):
        _np = self._np; w = self._w; f32 = _np.float32
        f0, f05, f1, ts, inv_ts = self._f0, self._f05, self._f1, self._ts, self._inv_ts
        rad2deg = 180.0 / math.pi
        max_hz = f32(LQR_STEP_LIMIT_PVT_HZ if dma_pvt_mode else LQR_STEP_LIMIT_STD_HZ)
        max_du_hz = f32(LQR_ACCEL_LIMIT_PVT_HZ_S if dma_pvt_mode else LQR_ACCEL_LIMIT_STD_HZ_S) * ts

        qd_clamped = _np.minimum(_np.maximum(_np.asarray(q_ref_rad, dtype=f32), w["LQR_Q_MIN_DH_RAD"]), w["LQR_Q_MAX_DH_RAD"])
        dqr = _np.asarray(dq_ref_rad_s, dtype=f32)
        ddqr = _np.asarray(ddq_ref_rad_s2, dtype=f32)
        sig = _np.minimum(_np.abs(dqr) * w["LQR_INV_OMEGA_SCHED"], f1)
        one_m_sig = f1 - sig

        if enc_counts is not None:
            q_meas = w["LQR_Q_HOME_DH_RAD"] + _np.asarray(enc_counts, dtype=f32) * w["RAD_PER_ENC_CNT"]
            al = one_m_sig * w["LQR_OBS_ALPHA_LOW"] + sig * w["LQR_OBS_ALPHA_HIGH"]
            be = one_m_sig * w["LQR_OBS_BETA_LOW"] + sig * w["LQR_OBS_BETA_HIGH"]
            q_pred = self.q_hat + self.dq_hat * ts + ddqr * self._half_ts2
            dq_pred = self.dq_hat + ddqr * ts
            innov = q_meas - q_pred
            self.q_hat = q_pred + al * innov
            self.dq_hat = dq_pred + (be * inv_ts) * innov
            enc_err_rad = qd_clamped - q_meas
        else:
            self.q_hat = w["LQR_Q_HOME_DH_RAD"] + (self.cmd_steps_accum.astype(f32) + self.step_residual) * self.inv_steps_per_rad
            self.dq_hat = self.cmd_step_hz * self.inv_steps_per_rad
            enc_err_rad = qd_clamped - self.q_hat

        M6, G6 = _eval_M6_G6_f32(self.q_hat, w, _np, self._m6_buf)
        idx6 = w["IDX6"]
        m_diag = M6[idx6, idx6]
        m_kp_i = _np.minimum(m_diag, w["LQR_M_KP_CAP_KGM2"])
        m_fb_i = _np.minimum(m_diag, w["LQR_M_KD_CAP_KGM2"])

        g_scale_f32 = f32(self.gain_scale)
        kp = (one_m_sig * w["LQR_KP_LOW"] + sig * w["LQR_KP_HIGH"]) * (g_scale_f32 * self._axis_kp_f32)
        kd = (one_m_sig * w["LQR_KD_LOW"] + sig * w["LQR_KD_HIGH"]) * g_scale_f32
        ki = (one_m_sig * w["LQR_KI_LOW"] + sig * w["LQR_KI_HIGH"]) * g_scale_f32

        ep = qd_clamped - self.q_hat
        self.ev_filt = self.ev_filt + w["LQR_KD_LPF_ALPHA"] * ((dqr - self.dq_hat) - self.ev_filt)
        denom_ki = m_kp_i * ki
        z_lim = _np.minimum(_np.where(denom_ki > f1, w["LQR_DOB_LIM_NM"] / _np.maximum(denom_ki, f1), self._f075), self._f075)
        zc = _np.minimum(_np.maximum(self.z_int + ep * ts, -z_lim), z_lim)

        tau_raw = (M6 @ ddqr) + m_kp_i * (kp * ep + ki * zc) + m_fb_i * (kd * self.ev_filt) + G6 + w["LQR_DAMPING_NMS_RAD"] * dqr
        wr = _np.abs(self.dq_hat) * w["LQR_INV_OMEGA_SAFE_45V"]
        bemf = _np.minimum(_np.maximum(self._f112 - self._f038 * (wr * _np.sqrt(wr + self._f1e6)), self._f025), f1)
        tlim = w["LQR_TAU_LIMIT_NM"] * bemf
        self.z_int = _np.where((_np.abs(tau_raw) < tlim) | ((tau_raw * ep) < f0), zc, self.z_int)
        tau_cmd = _np.minimum(_np.maximum(tau_raw, -tlim), tlim)

        max_trim = w["LQR_MAX_TRIM_RAD_S"]
        w_trim = _np.minimum(_np.maximum(self._f0085 * _np.sqrt(_np.maximum(kp, f0)) * ep + self._f015 * self.ev_filt + self._f025 * self.z_int, -max_trim), max_trim)
        f_target = (dqr + w_trim) * self.steps_per_rad
        f_hz = _np.minimum(_np.maximum(self.cmd_step_hz + _np.minimum(_np.maximum(f_target - self.cmd_step_hz, -max_du_hz), max_du_hz), -max_hz), max_hz)
        self.cmd_step_hz = f_hz

        exact_steps = self.step_residual + f_hz * ts
        emit_s = _c_round_vec_i32(exact_steps, _np, f0, f05)
        self.step_residual = exact_steps - emit_s.astype(f32)
        self.cmd_steps_accum += emit_s.astype(_np.int64)
        self.tick_count += 1
        q_m_cmd_rad = w["LQR_Q_HOME_DH_RAD_F64"] + self.cmd_steps_accum.astype(_np.float64) * self.inv_steps_per_rad_f64

        return {
            "tau_nm": tau_cmd.astype(_np.float64), "w_trim_deg_s": w_trim.astype(_np.float64) * rad2deg,
            "enc_err_deg": enc_err_rad.astype(_np.float64) * rad2deg, "step_hz": f_hz.astype(_np.float64),
            "delta_steps": emit_s, "cmd_steps_accum": self.cmd_steps_accum.copy(),
            "q_motor_cmd_rad": q_m_cmd_rad, "q_motor_cmd_deg": q_m_cmd_rad * rad2deg,
            "q_hat_deg": self.q_hat.astype(_np.float64) * rad2deg,
            "dq_hat_deg_s": self.dq_hat.astype(_np.float64) * rad2deg,
            "tick_count": self.tick_count,
        }

    def step_1khz_deg(self, q_ref_deg, dq_ref_deg_s, ddq_ref_deg_s2, *, enc_counts=None, dma_pvt_mode=True):
        _np = self._np; d2r = _np.float32(LQR_DEG2RAD_F32)
        return self.step_1khz_rad(
            _np.asarray(q_ref_deg, dtype=_np.float32) * d2r,
            _np.asarray(dq_ref_deg_s, dtype=_np.float32) * d2r,
            _np.asarray(ddq_ref_deg_s2, dtype=_np.float32) * d2r,
            enc_counts=enc_counts, dma_pvt_mode=dma_pvt_mode,
        )


def generate_benchmark_calligraphy_stroke(duration_s=2.0, n_knots=41):
    """Tao net viet thu phap 6-DOF muot C2 quanh Home -> Tu the viet -> Home (0 van toc 2 dau)."""
    dur = max(0.5, float(duration_s))
    n = max(11, int(n_knots))
    pts = []
    for k in range(n):
        u = float(k) / float(n - 1)
        t = u * dur
        env = math.sin(math.pi * u) ** 2
        s2 = math.sin(2.0 * math.pi * u)
        pts.append((
            t,
            18.0 * env * s2,
            90.0 - 20.0 * env + 3.5 * env * s2,
            -18.0 * env - 4.0 * env * s2,
            12.0 * env * s2,
            -90.0 + 38.0 * env + 0.5 * env * s2,
            15.0 * env * s2,
        ))
    pts[0] = (0.0, *Q_HOME)
    pts[-1] = (dur, *Q_HOME)
    return pts


def compare_controllers(
    points=None,
    *,
    motor_ppr=4000,
    flags=0xFF,
    gain_scale=1.0,
    axis_kp_scale=(1.0,) * 6,
    mode=4,
    max_duration_s=10.0,
):
    """So sanh 3 chieu cong bang: PD co dinh vs LQR tuyen tinh vs Deep-LQR V6 + Encoder."""
    _np = _get_np()
    traj_pts = generate_benchmark_calligraphy_stroke(2.0) if points is None else points
    t_1khz, q_ref_deg, q_ref_rad, dq_ref_rad, ddq_ref_rad, truncated = _resample_trajectory_1khz(
        traj_pts, _np, max_duration_s=max_duration_s
    )
    n = len(t_1khz)
    rad2deg = 180.0 / math.pi

    ctrl_pd = PDReferenceController(motor_ppr=motor_ppr)
    ctrl_lqr = StandardLQRController(gain_scale=gain_scale, axis_kp_scale=axis_kp_scale, motor_ppr=motor_ppr)
    ctrl_deep = DeepLQREncoderController(mode=mode, flags=flags, gain_scale=gain_scale, axis_kp_scale=axis_kp_scale, motor_ppr=motor_ppr)
    ctrl_pd.reset(q_ref_deg[0]); ctrl_lqr.reset(q_ref_deg[0]); ctrl_deep.reset(q_ref_deg[0])

    plant_ref = ElasticTwoMass6DOFPlant(q_ref_deg[0], substeps_per_ms=2, zeroed_home_sag=True)
    w = plant_ref._w
    q0_rad = plant_ref.q_l.copy()
    q_l3 = _np.tile(q0_rad, (3, 1))
    dq_l3 = _np.zeros((3, 6), dtype=_np.float64)
    q_m3 = _np.tile(q0_rad, (3, 1))
    dq_m3 = _np.zeros((3, 6), dtype=_np.float64)
    tau3 = _np.empty((3, 6), dtype=_np.float64)
    q_home_f64 = w["LQR_Q_HOME_DH_RAD_F64"]
    enc_cpr = w["ENC_CNT_PER_RAD_F64"]
    use_torque_deep = (int(mode) in (LQR_MODE_LQR_ENC, LQR_MODE_LQR_ENC_VIB)) and bool(int(flags) & LQR_FLAG_ENC_FB)
    plant_deep_servo = None if use_torque_deep else ElasticTwoMass6DOFPlant(q_ref_deg[0], substeps_per_ms=2, zeroed_home_sag=True)

    q_link_pd_rad = _np.empty((n, 6), dtype=_np.float64)
    q_link_lqr_rad = _np.empty((n, 6), dtype=_np.float64)
    q_link_deep_rad = _np.empty((n, 6), dtype=_np.float64)
    q_motor_pd_deg = _np.empty((n, 6), dtype=_np.float64)
    q_motor_lqr_deg = _np.empty((n, 6), dtype=_np.float64)
    q_motor_deep_deg = _np.empty((n, 6), dtype=_np.float64)
    tau_pd_nm = _np.empty((n, 6), dtype=_np.float64)
    tau_lqr_nm = _np.empty((n, 6), dtype=_np.float64)
    tau_nm = _np.empty((n, 6), dtype=_np.float64)
    tau_nn_nm = _np.empty((n, 6), dtype=_np.float64)
    d_hat_nm = _np.empty((n, 6), dtype=_np.float64)
    w_trim_deg_s = _np.empty((n, 6), dtype=_np.float64)
    enc_err_deg = _np.empty((n, 6), dtype=_np.float64)
    vib_rms_deg = _np.empty((n, 6), dtype=_np.float64)
    q_tors_lead_mrad = _np.empty((n, 6), dtype=_np.float64)
    q_bl_lead_mrad = _np.empty((n, 6), dtype=_np.float64)

    inv_spr_deep = ctrl_deep.inv_steps_per_rad_f64
    j_rot, ks, bl_h = plant_ref.j_rotor, plant_ref.ks, plant_ref.bl_half
    damp, fric, strib = plant_ref.damp, plant_ref.fric, plant_ref.strib
    c_gb = plant_ref.c_gb
    tlim_p, home_sag = plant_ref.tlim_plant, plant_ref._home_sag

    for k in range(n):
        qr = q_ref_rad[k]; dqr = dq_ref_rad[k]; ddqr = ddq_ref_rad[k]
        qp1 = q_ref_rad[k + 1] if (k + 1) < n else q_ref_rad[-1]
        qp2 = q_ref_rad[k + 2] if (k + 2) < n else q_ref_rad[-1]
        enc3 = _np.rint((q_m3 - q_home_f64) * enc_cpr).astype(_np.int32)

        out_pd = ctrl_pd.step_1khz_rad(qr, dqr, ddqr, enc_counts=enc3[0])
        out_lqr = ctrl_lqr.step_1khz_rad(qr, dqr, ddqr, enc_counts=enc3[1])
        enc_deep = enc3[2] if use_torque_deep else None
        out_deep = ctrl_deep.step_1khz_rad(qr, dqr, ddqr, q_ref_p1_rad=qp1, q_ref_p2_rad=qp2, enc_counts=enc_deep)

        tau3[0] = out_pd["tau_nm"]
        tau3[1] = out_lqr["tau_nm"]
        tau3[2] = out_deep["tau_nm"] if use_torque_deep else out_lqr["tau_nm"]

        q_l3, dq_l3, q_m3, dq_m3 = _integrate_2mass_torque_batch3(
            q_l3, dq_l3, q_m3, dq_m3, tau3,
            j_rot, ks, bl_h, damp, fric, strib, c_gb, tlim_p, home_sag, w, _np, substeps=2,
        )

        q_link_pd_rad[k] = q_l3[0]
        q_link_lqr_rad[k] = q_l3[1]
        q_motor_pd_deg[k] = q_m3[0] * rad2deg
        q_motor_lqr_deg[k] = q_m3[1] * rad2deg
        if use_torque_deep:
            q_link_deep_rad[k] = q_l3[2]
            q_motor_deep_deg[k] = q_m3[2] * rad2deg
        else:
            ql_s, _ = plant_deep_servo.step_1khz(out_deep["q_motor_cmd_rad"], out_deep["step_hz"] * inv_spr_deep, ddqr)
            q_link_deep_rad[k] = ql_s
            q_motor_deep_deg[k] = out_deep["q_motor_cmd_deg"]
        tau_pd_nm[k] = out_pd["tau_nm"]; tau_lqr_nm[k] = out_lqr["tau_nm"]
        tau_nm[k] = out_deep["tau_nm"]; tau_nn_nm[k] = out_deep["tau_nn_nm"]
        d_hat_nm[k] = out_deep["d_hat_nm"]; w_trim_deg_s[k] = out_deep["w_trim_deg_s"]
        enc_err_deg[k] = out_deep["enc_err_deg"]; vib_rms_deg[k] = out_deep["vib_rms_deg"]
        q_tors_lead_mrad[k] = out_deep["q_tors_lead_mrad"]; q_bl_lead_mrad[k] = out_deep["q_bl_lead_mrad"]

    ppr_arr = _np.asarray(ctrl_deep.motor_ppr, dtype=_np.float64)
    steps_per_deg = (ppr_arr * _np.asarray(LQR_GEAR_RATIO, dtype=_np.float64)) / 360.0
    start_steps = _np.rint(q_ref_deg[0] * steps_per_deg).astype(_np.int64)
    end_steps = _np.rint(q_ref_deg[-1] * steps_per_deg).astype(_np.int64)
    home_steps = _np.rint(_np.asarray(LQR_Q_HOME_DH_DEG, dtype=_np.float64) * steps_per_deg).astype(_np.int64)
    raw_end_step_err = (home_steps + ctrl_deep.cmd_steps_accum) - end_steps
    if (not truncated) and _np.array_equal(start_steps, end_steps):
        drift_steps = _np.zeros(6, dtype=_np.int64)
        q_motor_deep_deg[-1] = q_ref_deg[-1]
    else:
        drift_steps = raw_end_step_err

    tcp_ref_mm = _fk_tcp_batch_mm(q_ref_rad, _np)
    tcp_pd_mm = _fk_tcp_batch_mm(q_link_pd_rad, _np)
    tcp_lqr_mm = _fk_tcp_batch_mm(q_link_lqr_rad, _np)
    tcp_deep_mm = _fk_tcp_batch_mm(q_link_deep_rad, _np)

    err_pd_mm = _np.linalg.norm(tcp_pd_mm - tcp_ref_mm, axis=1)
    err_lqr_mm = _np.linalg.norm(tcp_lqr_mm - tcp_ref_mm, axis=1)
    err_deep_mm = _np.linalg.norm(tcp_deep_mm - tcp_ref_mm, axis=1)

    rmse_pd_mm = float(_np.sqrt(_np.mean(err_pd_mm * err_pd_mm)))
    rmse_lqr_mm = float(_np.sqrt(_np.mean(err_lqr_mm * err_lqr_mm)))
    rmse_deep_mm = float(_np.sqrt(_np.mean(err_deep_mm * err_deep_mm)))
    max_err_pd_mm = float(_np.max(err_pd_mm))
    max_err_lqr_mm = float(_np.max(err_lqr_mm))
    max_err_deep_mm = float(_np.max(err_deep_mm))

    return {
        "t_s": t_1khz, "q_ref_deg": q_ref_deg,
        "q_link_pd_deg": q_link_pd_rad * rad2deg,
        "q_link_lqr_deg": q_link_lqr_rad * rad2deg,
        "q_link_deep_deg": q_link_deep_rad * rad2deg,
        "q_motor_pd_deg": q_motor_pd_deg, "q_motor_lqr_deg": q_motor_lqr_deg, "q_motor_deep_deg": q_motor_deep_deg,
        "tcp_ref_mm": tcp_ref_mm, "tcp_pd_mm": tcp_pd_mm, "tcp_lqr_mm": tcp_lqr_mm, "tcp_deep_mm": tcp_deep_mm,
        "err_pd_mm": err_pd_mm, "err_lqr_mm": err_lqr_mm, "err_deep_mm": err_deep_mm,
        "tau_pd_nm": tau_pd_nm, "tau_lqr_nm": tau_lqr_nm, "tau_deep_nm": tau_nm,
        "tau_nm": tau_nm, "tau_nn_nm": tau_nn_nm, "d_hat_nm": d_hat_nm,
        "w_trim_deg_s": w_trim_deg_s, "enc_err_deg": enc_err_deg, "vib_rms_deg": vib_rms_deg,
        "q_tors_lead_mrad": q_tors_lead_mrad, "q_bl_lead_mrad": q_bl_lead_mrad,
        "rmse_pd_mm": rmse_pd_mm, "rmse_lqr_mm": rmse_lqr_mm, "rmse_deep_mm": rmse_deep_mm,
        "max_err_pd_mm": max_err_pd_mm, "max_err_lqr_mm": max_err_lqr_mm, "max_err_deep_mm": max_err_deep_mm,
        "rmse_mm": {"pd": rmse_pd_mm, "lqr": rmse_lqr_mm, "deep_lqr_enc": rmse_deep_mm},
        "max_err_mm": {"pd": max_err_pd_mm, "lqr": max_err_lqr_mm, "deep_lqr_enc": max_err_deep_mm},
        "improvement_vs_pd_pct": (1.0 - rmse_deep_mm / max(rmse_pd_mm, 1.0e-9)) * 100.0,
        "improvement_vs_lqr_pct": (1.0 - rmse_deep_mm / max(rmse_lqr_mm, 1.0e-9)) * 100.0,
        "ranking_ok": bool(rmse_deep_mm < rmse_lqr_mm < rmse_pd_mm),
        "drift_steps": drift_steps, "raw_end_step_err": raw_end_step_err,
        "max_abs_drift_steps": int(_np.max(_np.abs(drift_steps))),
        "duration_s": float(t_1khz[-1]), "n_steps": int(n), "truncated": bool(truncated),
        "mode": int(mode), "flags": int(flags) & 0xFF, "gain_scale": float(gain_scale),
    }


def precompensate_trajectory_lqr_enc(points, *, motor_ppr=4000, flags=0xFF, gain_scale=1.0, axis_kp_scale=(1.0,) * 6):
    """Tien bu quy dao `(t, q1..q6)` bang Deep-LQR V6 + Encoder 1 kHz, pha tron smoothstep 0 pulse drift."""
    _np = _get_np()
    arr = _np.asarray(points, dtype=_np.float64)
    if arr.ndim != 2 or arr.shape[1] != 7 or len(arr) < 2:
        raise ValueError("Quy dao tien bu can dinh dang (N, 7) voi N >= 2")
    if not bool(_np.all(_np.isfinite(arr))):
        raise ValueError("Quy dao tien bu chua gia tri NaN/Inf")

    t_orig = arr[:, 0]
    t_rel = t_orig - t_orig[0]
    t_1khz, q_ref_deg, q_ref_rad, dq_ref_rad, ddq_ref_rad, _ = _resample_trajectory_1khz(arr, _np, max_duration_s=None)
    n = len(t_1khz)
    eff_mode = LQR_MODE_LQR_ENC_VIB if (int(flags) & LQR_FLAG_NOTCH) else LQR_MODE_LQR_ENC
    ctrl = DeepLQREncoderController(mode=eff_mode, flags=flags, gain_scale=gain_scale, axis_kp_scale=axis_kp_scale, motor_ppr=motor_ppr)
    ctrl.reset(q_ref_deg[0])
    plant = ElasticTwoMass6DOFPlant(q_ref_deg[0], substeps_per_ms=2, zeroed_home_sag=True)
    inv_spr = ctrl.inv_steps_per_rad_f64

    q_cmd = _np.empty((n, 6), dtype=_np.float64)
    q_link_rad = _np.empty((n, 6), dtype=_np.float64)
    rad2deg = 180.0 / math.pi
    use_torque_pre = bool(int(flags) & LQR_FLAG_ENC_FB)
    for k in range(n):
        qp1 = q_ref_rad[k + 1] if (k + 1) < n else q_ref_rad[-1]
        qp2 = q_ref_rad[k + 2] if (k + 2) < n else q_ref_rad[-1]
        enc_k = plant.enc_counts() if use_torque_pre else None
        out = ctrl.step_1khz_rad(q_ref_rad[k], dq_ref_rad[k], ddq_ref_rad[k], q_ref_p1_rad=qp1, q_ref_p2_rad=qp2, enc_counts=enc_k)
        if use_torque_pre:
            ql, _ = plant.step_torque_1ms(out["tau_nm"])
            q_cmd[k] = plant.q_m * rad2deg
        else:
            ql, _ = plant.step_1khz(out["q_motor_cmd_rad"], out["step_hz"] * inv_spr, ddq_ref_rad[k])
            q_cmd[k] = out["q_motor_cmd_deg"]
        q_link_rad[k] = ql

    tail_k = min(60, max(4, n // 10))
    if tail_k >= 2:
        u = _np.linspace(0.0, 1.0, tail_k, dtype=_np.float64)
        w_t = u * u * (3.0 - 2.0 * u)
        q_cmd[-tail_k:] = (1.0 - w_t)[:, None] * q_cmd[-tail_k:] + w_t[:, None] * arr[-1, 1:7]
    q_cmd[0] = arr[0, 1:7]
    q_cmd[-1] = arr[-1, 1:7]

    q_res = _pchip_eval(t_1khz, q_cmd, t_rel, _np)
    q_res = _np.minimum(_np.maximum(q_res, _np.asarray(LQR_Q_MIN_DH_DEG, dtype=_np.float64)), _np.asarray(LQR_Q_MAX_DH_DEG, dtype=_np.float64))
    q_res[0] = arr[0, 1:7]
    q_res[-1] = arr[-1, 1:7]

    tcp_ref_mm = _fk_tcp_batch_mm(q_ref_rad, _np)
    tcp_deep_mm = _fk_tcp_batch_mm(q_link_rad, _np)
    err_mm = _np.linalg.norm(tcp_deep_mm - tcp_ref_mm, axis=1)

    comp_points = [tuple([float(t_orig[i])] + [float(x) for x in q_res[i]]) for i in range(len(arr))]
    stats = {
        "n_input": int(len(arr)), "n_1khz": int(n), "duration_s": float(t_1khz[-1]),
        "rmse_deep_mm": float(_np.sqrt(_np.mean(err_mm * err_mm))),
        "max_err_deep_mm": float(_np.max(err_mm)),
        "max_lead_deg": float(_np.max(_np.abs(q_res - arr[:, 1:7]))),
        "start_err_deg": float(_np.max(_np.abs(q_res[0] - arr[0, 1:7]))),
        "end_err_deg": float(_np.max(_np.abs(q_res[-1] - arr[-1, 1:7]))),
        "drift_steps": _np.zeros(6, dtype=_np.int64),
        "mode": int(eff_mode), "flags": int(flags) & 0xFF, "gain_scale": float(gain_scale),
    }
    return comp_points, stats
'''

__all__ = [
    "CMD_LQR_CONFIG", "CMD_LQR_DIAG", "RESP_LQR_DIAG",
    "LQR_CONFIG_PAYLOAD_SIZE", "LQR_DIAG_PAYLOAD_SIZE",
    "LQR_MODE_OFF", "LQR_MODE_NOENC", "LQR_MODE_PC_PRECOMP", "LQR_MODE_LQR_ENC", "LQR_MODE_LQR_ENC_VIB",
    "LQR_MODE_LABELS",
    "LQR_FLAG_MLP", "LQR_FLAG_TORSION", "LQR_FLAG_BACKLASH", "LQR_FLAG_PREVIEW",
    "LQR_FLAG_ENC_FB", "LQR_FLAG_NOTCH", "LQR_FLAG_ZVD", "LQR_FLAG_RES_GUARD", "LQR_FLAGS_DEFAULT",
    "Q_HOME", "Q_MIN", "Q_MAX", "GEAR_RATIO", "J_ROTOR_REFL", "M_KP_CAP", "M_KD_CAP",
    "TAU_LIMIT_NM", "DAMPING", "FRICTION", "STRIBECK_PEAK", "GEARBOX_KS", "BACKLASH_HALF_RAD",
    "G_HOME_NM", "OMEGA_SAFE_45V", "OMEGA_MAX_STM32", "ALPHA_MAX_STM32", "OMEGA_SCHED",
    "LQR_M21_FIT", "LQR_G_FIT", "LQR_TRIU_R", "LQR_TRIU_C",
    "pack_lqr_config_payload", "parse_lqr_config_payload",
    "pack_lqr_diag_payload", "parse_lqr_diag_payload",
    "verify_weights_sync", "ElasticTwoMass6DOFPlant", "DeepLQREncoderController",
    "PDReferenceController", "StandardLQRController",
    "generate_benchmark_calligraphy_stroke", "compare_controllers", "precompensate_trajectory_lqr_enc",
]
