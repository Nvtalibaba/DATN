# -*- coding: utf-8 -*-
"""Module Chống Rung Công Nghiệp 6-DOF STM32H723 (PA7 SSOT · cold import < 5 ms, lazy NumPy)."""

import math
from _collections import deque
from _thread import allocate_lock as _allocate_lock

# 1. KHÓA GIAO THỨC NHỊ PHÂN CHỐNG RUNG (ĐỒNG BỘ 1:1 VỚI @FwDev & @Req PA7)
CMD_VIB_CONFIG = 0x32
CMD_VIB_DIAG = 0x33
RESP_VIB_DIAG = 0xB3
VIB_CONFIG_PAYLOAD_SIZE = 20
VIB_DIAG_PAYLOAD_SIZE = 56

VIB_MODE_OFF = 0
VIB_MODE_ZV = 1
VIB_MODE_ZVD = 2
VIB_MODE_EI = 3
VIB_MODE_2MODE = 4
VIB_MODE_NOTCH = 5
DEFAULT_SHAPER_MODE = VIB_MODE_EI  # PA7 mặc định: EI 5% + Biquad Notch

VIB_MODE_NAMES = {0: "Tắt", 1: "ZV", 2: "ZVD", 3: "EI", 4: "2-Mode ZVD", 5: "Biquad Notch"}

VIB_FLAG_NOTCH = 0x01
VIB_FLAG_SHAPER = 0x02
VIB_FLAG_RES_GUARD = 0x04
VIB_FLAG_ADAPTIVE = 0x08
VIB_FLAG_COMPLIANCE = 0x10  # Bù võng đàn hồi TCP K_j^-1 * tau_g
VIB_FLAG_LUGRE_FRIC = 0x20  # Bù ma sát LuGre/Stribeck mềm
VIB_FLAG_EKF_VEL = 0x40     # Lọc vận tốc EKF 3 trạng thái
VIB_FLAGS_DEFAULT = 0x07
VIB_FLAGS_V505_FULL = 0x77  # NOTCH|SHAPER|RES_GUARD|COMPLIANCE|LUGRE_FRIC|EKF_VEL

# Wave 1/v509 SSOT kéo lười PEP 562 từ modules.lqr_encoder_ctrl (0 trùng lặp, giữ cold import < 5 ms, không nạp NumPy)
_V505_ATTR_MAP = (
    ("V505_ALPHA_COMP", "V505_ALPHA_COMP"), ("V505_K_J_INV_RAD_PER_NM", "V505_K_J_INV_RAD_PER_NM"),
    ("V505_GRAV_COMP_LIMIT_DEG", "V505_GRAV_COMP_LIMIT_DEG"), ("V505_LUGRE_TAU_C", "LQR_V505_LUGRE_TAU_C"),
    ("V505_LUGRE_TAU_S", "LQR_V505_LUGRE_TAU_S"), ("V505_LUGRE_VS", "LQR_V505_LUGRE_VS"),
    ("V505_LUGRE_BV", "LQR_V505_LUGRE_BV"), ("V505_LUGRE_VEPS", "LQR_V505_LUGRE_VEPS"),
    ("V505_LUGRE_CAP", "LQR_V505_LUGRE_CAP"), ("V505_LUGRE_LPF_ALPHA", "LQR_V505_LUGRE_LPF_ALPHA"),
    ("V508_LUGRE_VEPS_SCALE", "LQR_V508_LUGRE_VEPS_SCALE"), ("V509_LUGRE_KEP", "LQR_V509_LUGRE_KEP"),
)
_V505_SSOT_KEYS = frozenset(k for k, _ in _V505_ATTR_MAP) | frozenset(("V505_EKF_ALPHA_BETA",))

def _load_v505_ssot():
    try: from . import lqr_encoder_ctrl as _lec
    except ImportError: import lqr_encoder_ctrl as _lec  # type: ignore
    g = globals()
    for dst, src in _V505_ATTR_MAP: g[dst] = getattr(_lec, src)
    g["V505_EKF_ALPHA_BETA"] = {
        "alpha": _lec.LQR_V505_EKF_ALPHA, "beta": _lec.LQR_V505_EKF_BETA,
        "gamma": _lec.LQR_V505_EKF_GAMMA, "lambda_d": _lec.LQR_V505_EKF_LAMBDA_D,
        "gamma_scale": _lec.LQR_V509_EKF_GAMMA_SCALE, "ev_blend": _lec.LQR_V507_EKF_EV_BLEND,
    }

DEFAULT_FN1_HZ = 12.252
DEFAULT_ZETA1 = 0.035
DEFAULT_FN2_HZ = 14.539
DEFAULT_ZETA2 = 0.035
DEFAULT_FN3_HZ = 25.79
DEFAULT_F_J3_LOCAL_HZ = 16.60
DEFAULT_FBASE_HZ = 18.60
DEFAULT_NOTCH_Q = 4.5
GEAR_RATIOS = (18.0, 70.0, 100.0, 33.0, 21.0, 1.0)

_MODE_STR_MAP = {
    "0": 0, "off": 0, "none": 0, "bypass": 0, "tat": 0, "tắt": 0,
    "1": 1, "zv": 1, "2": 2, "zvd": 2, "3": 3, "ei": 3, "1h_ei": 3,
    "4": 4, "2mode": 4, "2-mode": 4, "2_mode": 4, "two_mode": 4,
    "two_mode_zvd": 4, "2mode_zvd": 4, "2-mode zvd": 4,
    "5": 5, "notch": 5, "biquad": 5, "biquad notch": 5,
}

# 2. 10-BASIS MODAL SURROGATE & DẢI TRÁNH CAMPBELL THỰC NGHIỆM
MODAL_SURROGATE_C1 = (
    20.917718, -0.937868, -6.040338, 0.186501, -5.995498,
    -1.74776, 1.100011, -5.173137, -3.046914, -0.085136,
)
MODAL_SURROGATE_C2 = (
    68.963695, -6.91307, -47.065928, 8.393394, -6.816122,
    -8.58924, -6.764242, -28.908832, -6.09823, 3.897394,
)

# Dải tốc độ an toàn Campbell thực nghiệm (thong_so_nhung_stm32.json: J1..J3); bảng chi tiết lazy-load trong _EXT_SRC
CAMPBELL_SAFE_SPEED_RANGES = {1: (6.0, 42.0), 2: (4.5, 15.0), 3: (4.0, 11.0)}

_np = None

def _gnp():
    global _np
    if _np is None:
        import numpy as np
        _np = np
    return _np

def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)

def _clamp_finite(v, lo, hi, default):
    try: fv = float(v)
    except (TypeError, ValueError): return float(default)
    return float(default) if not math.isfinite(fv) else _clamp(fv, lo, hi)

def _normalize_mode(mode):
    if isinstance(mode, bool): return DEFAULT_SHAPER_MODE if mode else 0
    if isinstance(mode, int): return int(_clamp(mode, 0, 5))
    if isinstance(mode, float): return 0 if not math.isfinite(mode) else int(_clamp(int(round(mode)), 0, 5))
    if isinstance(mode, str):
        k = mode.strip().lower()
        if k in _MODE_STR_MAP: return _MODE_STR_MAP[k]
        if ":" in k:
            head = k.split(":", 1)[0].strip()
            if head in _MODE_STR_MAP: return _MODE_STR_MAP[head]
        for tok, val in (("2-mode", 4), ("2mode", 4), ("two", 4), ("notch", 5), ("biquad", 5), ("zvd", 2), ("ei", 3), ("zv", 1), ("tắt", 0), ("tat", 0), ("off", 0)):
            if tok in k: return val
    return DEFAULT_SHAPER_MODE

def _get_proto():
    from . import protocol as _proto
    return _proto

def _clamp_proto_fn(fn_hz, default_fn):
    try: fv = float(fn_hz)
    except (TypeError, ValueError): return float(default_fn)
    return float(default_fn) if not math.isfinite(fv) else (0.0 if fv <= 0.0 else _clamp(fv, 1.5, 250.0))

def _clamp_int(v, lo, hi, default=0):
    try: return int(_clamp(int(v), lo, hi))
    except (TypeError, ValueError): return int(default)

# --- 3. Đóng gói / giải mã payload 0x32 / 0x33 / 0xB3 (ủy quyền lười protocol.py) ---
def pack_vib_config_payload(shaper_mode=DEFAULT_SHAPER_MODE, flags=VIB_FLAGS_DEFAULT, reserved=0, fn1_hz=DEFAULT_FN1_HZ, zeta1=DEFAULT_ZETA1, fn2_hz=DEFAULT_FN2_HZ, zeta2=DEFAULT_ZETA2):
    """Đóng gói payload 20B cho CMD_VIB_CONFIG (0x32): <BBH4f, giữ trọn 8-bit cờ (gồm v505 0x10/0x20/0x40)."""
    try: fl = int(flags) & 0xFF
    except (TypeError, ValueError): fl = VIB_FLAGS_DEFAULT
    return _get_proto().vib_config_payload(
        shaper_mode=_normalize_mode(shaper_mode), flags=fl, reserved=_clamp_int(reserved, 0, 65535),
        fn1_hz=_clamp_proto_fn(fn1_hz, DEFAULT_FN1_HZ), zeta1=_clamp_finite(zeta1, 0.0, 0.85, DEFAULT_ZETA1),
        fn2_hz=_clamp_proto_fn(fn2_hz, DEFAULT_FN2_HZ), zeta2=_clamp_finite(zeta2, 0.0, 0.85, DEFAULT_ZETA2),
    )

def parse_vib_config_payload(payload):
    """Giải mã payload 20B (hoặc khung đầy đủ 28B) của CMD_VIB_CONFIG (0x32)."""
    return _get_proto().parse_vib_config(payload)

def pack_vib_diag_payload(shaper_mode=0, flags=0, reserved=1000, sample_count=0, vib_rms_deg=(0.0,) * 6, peak_freq_hz=(0.0,) * 6):
    """Đóng gói payload 56B cho RESP_VIB_DIAG (0xB3): <BBHI6f6f."""
    v6, p6 = (tuple(float(x) if math.isfinite(float(x)) else 0.0 for x in list(seq)[:6]) for seq in (vib_rms_deg, peak_freq_hz))
    if len(v6) != 6 or len(p6) != 6: raise ValueError("vib_rms_deg và peak_freq_hz phải đủ 6 trục")
    return _get_proto().vib_diag_payload(
        shaper_mode=_clamp_int(shaper_mode, 0, 255), flags=_clamp_int(flags, 0, 255),
        reserved=_clamp_int(reserved, 0, 65535), sample_count=int(sample_count) & 0xFFFFFFFF,
        vib_rms_deg=v6, peak_freq_hz=p6,
    )

def parse_vib_diag_payload(payload):
    """Giải mã payload 56B (hoặc tự bóc 8B header/CRC nếu truyền khung 64B) của RESP_VIB_DIAG (0xB3)."""
    return _get_proto().parse_vib_diag(payload)

# 4..9. BIÊN DỊCH TRÌ HOÃN PEP 562 (COLD IMPORT < 5 MS)
_EXT_SRC = r'''
# --- 4. Toán học Input Shaper (Liên tục + ZSS Rời rạc + Fallback AUD-101/113) ---
def _check_pos_finite(val, name):
    fv = float(val)
    if not math.isfinite(fv) or fv <= 0.0: raise ValueError(f"{name} phải dương hữu hạn, nhận {val!r}")
    return fv

def _check_fn_zeta(fn, zeta):
    fn_f, zt_f = _check_pos_finite(fn, "Tần số tự nhiên fn"), float(zeta)
    if not math.isfinite(zt_f) or not (0.0 <= zt_f < 1.0): raise ValueError(f"Hệ số cản zeta phải nằm trong [0.0, 1.0), nhận {zeta!r}")
    fn_c, zt_c = _clamp(fn_f, 0.5, 500.0), _clamp(zt_f, 0.0, 0.85)
    root, wn = math.sqrt(max(1.0 - zt_c * zt_c, 1e-12)), 2.0 * math.pi * fn_c
    return fn_c, zt_c, root, wn, wn * root

def _impulse_shaper_pair(fn, zeta, amps_fn):
    np = _gnp()
    _, zt_c, root, _, wd = _check_fn_zeta(fn, zeta)
    A = np.asarray(amps_fn(math.exp(-zt_c * math.pi / root)), dtype=np.float64)
    A /= float(np.sum(A))
    return A, np.arange(len(A), dtype=np.float64) * (math.pi / wd)

def design_zv(fn, zeta=DEFAULT_ZETA1):
    """Thiết kế Input Shaper ZV (Zero Vibration, 2 xung): sum(A) == 1, A >= 0."""
    return _impulse_shaper_pair(fn, zeta, lambda K: (1.0, K))

def design_zvd(fn, zeta=DEFAULT_ZETA1):
    """Thiết kế Input Shaper ZVD (Zero Vibration & Derivative, 3 xung): sum(A) == 1, A >= 0."""
    return _impulse_shaper_pair(fn, zeta, lambda K: (1.0, 2.0 * K, K * K))

def design_ei(fn, zeta=DEFAULT_ZETA1, v_tol=0.05):
    """Thiết kế Input Shaper 1-Hump EI (Extra-Insensitive, 3 xung) nghiệm đóng."""
    v_f = _clamp_finite(v_tol, 0.005, 0.25, 0.05)
    def _amps(K):
        v_eff = min(_clamp(v_f * 0.96, 0.005, 0.20), 0.95 * (2.0 * K * K) / (1.0 + K * K))
        a1 = (K + v_eff) / (K * ((1.0 + K) ** 2))
        a3 = (K * K) * a1
        return (a1, 1.0 - a1 - a3, a3)
    return _impulse_shaper_pair(fn, zeta, _amps)

def design_two_hump_ei(fn, zeta=DEFAULT_ZETA1, v_tol=0.05):
    """Thiết kế Input Shaper 2-Hump EI (Singhose et al. 1997, 4 xung)."""
    v = _clamp_finite(v_tol, 0.005, 0.20, 0.05)
    v2 = v * v
    X = (v2 * (math.sqrt(max(1.0 - v2, 1e-12)) + 1.0)) ** (1.0 / 3.0)
    a1 = _clamp((3.0 * X * X + 2.0 * X + 3.0 * v2) / max(16.0 * X, 1e-12), 0.05, 0.249)
    a2 = 0.5 - a1
    return _impulse_shaper_pair(fn, zeta, lambda K: (a1, a2 * K, a2 * K * K, a1 * K * K * K))

def design_two_mode_zvd(fn1, zeta1, fn2, zeta2):
    """Thiết kế Input Shaper 2-Mode ZVD (tích chập 9 xung chính xác, sắp xếp & gộp)."""
    np = _gnp()
    A1, t1 = design_zvd(fn1, zeta1)
    if fn2 is None or float(fn2) <= 0.0: return A1, t1
    A2, t2 = design_zvd(fn2, zeta2)
    pairs = sorted((float(t1[i] + t2[j]), float(A1[i] * A2[j])) for i in range(len(A1)) for j in range(len(A2)))
    out_t, out_a = [], []
    for tk, ak in pairs:
        if out_t and abs(tk - out_t[-1]) <= 1e-9: out_a[-1] += ak
        else:
            out_t.append(tk)
            out_a.append(ak)
    A_arr = np.asarray(out_a, dtype=np.float64)
    A_arr /= float(np.sum(A_arr))
    t_arr = np.asarray(out_t, dtype=np.float64)
    t_arr -= t_arr[0]
    return A_arr, t_arr

def _normalize_discrete_impulses(acc_dict, *, as_np=True):
    keys = sorted(k for k, v in acc_dict.items() if abs(v) > 1e-15)
    if not keys: amps_l, idxs_l = [1.0], [0]
    else:
        idxs_l, amps_l = [k - keys[0] for k in keys], [acc_dict[k] for k in keys]
        if (s := sum(amps_l)) > 1e-15: amps_l = [v / s for v in amps_l]
    if not as_np: return amps_l, idxs_l
    np = _gnp()
    return np.asarray(amps_l, dtype=np.float64), np.asarray(idxs_l, dtype=np.int64)

def _convolve_discrete_pairs(a1, idx1, a2, idx2):
    acc = {}
    for ai, di in zip(a1, idx1):
        for aj, dj in zip(a2, idx2): acc[di + dj] = acc.get(di + dj, 0.0) + ai * aj
    return _normalize_discrete_impulses(acc, as_np=False)

def _zss_single_zv_discrete(fn, zeta, dt):
    """ZSS-ZV chính xác trên lưới nguyên dt (theta < pi/2) + z-plane quadratic notch (AUD-101/113)."""
    fn_c, zt_c, _, wn, wd = _check_fn_zeta(fn, zeta)
    dt_f = _check_pos_finite(dt, "dt")
    theta = wd * dt_f
    if theta < 0.5 * math.pi:
        theta_c = max(theta, 1e-6)
        m = max(1, int(math.floor(math.pi / theta_c)))
        r1, rm = math.exp(-zt_c * wn * dt_f), math.exp(-zt_c * wn * dt_f * m)
        w0, wm, wm1 = math.sin(theta_c), rm * math.sin(max(0.0, (m + 1) * theta_c - math.pi)), (rm * r1) * math.sin(max(0.0, math.pi - m * theta_c))
        return _normalize_discrete_impulses({0: w0, m: wm, m + 1: wm1}, as_np=False)
    for st in (1, 2, 3, 4):
        if math.cos(st * theta) <= 0.0:
            rs = math.exp(-zt_c * wn * dt_f * float(st))
            return _normalize_discrete_impulses({0: 1.0, st: max(0.0, -2.0 * rs * math.cos(st * theta)), 2 * st: rs * rs}, as_np=False)
    k_box = max(4, min(16, int(math.ceil(0.5 / max(fn_c * dt_f, 1e-4)))))
    return [1.0 / float(k_box)] * k_box, list(range(k_box))

def _is_2h_ei_mode(mode):
    return isinstance(mode, str) and mode.strip().lower() in ("two_hump_ei", "2h_ei", "zss_two_hump_ei", "zss_2h_ei")

def _zss_zvd_discrete(fn, zeta, dt_f):
    a1, i1 = _zss_single_zv_discrete(fn, zeta, dt_f)
    return _convolve_discrete_pairs(a1, i1, a1, i1)

def design_zss_discrete(mode, fn1, zeta1, fn2, zeta2, dt, v_tol=0.05):
    """Thiết kế Input Shaper ZSS rời rạc trên lưới nguyên dt -> (amplitudes, times_s, delays_idx)."""
    np, dt_f = _gnp(), _check_pos_finite(dt, "dt")
    if _is_2h_ei_mode(mode):
        fn_c, zt_c, _, _, _ = _check_fn_zeta(fn1, zeta1)
        d2 = _clamp((2.0 / math.pi) * ((2.59807621 * _clamp_finite(v_tol, 0.005, 0.20, 0.05) * 0.94) ** (1.0 / 3.0)), 0.05, 0.42)
        p_lo, p_md, p_hi = (_zss_single_zv_discrete(f_k, zt_c, dt_f) for f_k in (max(1.0, fn_c * (1.0 - d2)), fn_c, min(450.0, fn_c * (1.0 + d2))))
        amps, idxs = _convolve_discrete_pairs(*_convolve_discrete_pairs(*p_lo, *p_md), *p_hi)
    else:
        mode_i = _normalize_mode(mode)
        if mode_i == VIB_MODE_ZV: amps, idxs = _zss_single_zv_discrete(fn1, zeta1, dt_f)
        elif mode_i == VIB_MODE_ZVD: amps, idxs = _zss_zvd_discrete(fn1, zeta1, dt_f)
        elif mode_i == VIB_MODE_EI:
            fn_c, zt_c, _, _, _ = _check_fn_zeta(fn1, zeta1)
            d1 = _clamp((2.0 / math.pi) * math.sqrt(_clamp(_clamp_finite(v_tol, 0.005, 0.25, 0.05) * 0.96, 0.005, 0.20)), 0.03, 0.32)
            amps, idxs = _convolve_discrete_pairs(*_zss_single_zv_discrete(max(1.0, fn_c * (1.0 - d1)), zt_c, dt_f), *_zss_single_zv_discrete(min(450.0, fn_c * (1.0 + d1)), zt_c, dt_f))
        elif mode_i == VIB_MODE_2MODE:
            a1, i1 = _zss_zvd_discrete(fn1, zeta1, dt_f)
            amps, idxs = _convolve_discrete_pairs(a1, i1, *_zss_zvd_discrete(fn2, zeta2, dt_f)) if (fn2 is not None and float(fn2) > 0.0) else (a1, i1)
        else: amps, idxs = [1.0], [0]
    A_arr, idx_arr = np.asarray(amps, dtype=np.float64), np.asarray(idxs, dtype=np.int64)
    A_arr /= float(np.sum(A_arr))
    return A_arr, idx_arr.astype(np.float64) * dt_f, idx_arr

def residual_vibration_pct(amplitudes, times_s, f_hz, zeta=DEFAULT_ZETA1):
    """Phần trăm biên độ dao động dư V(f, zeta) (%) theo Singer & Seering (1990)."""
    f_val, n = float(f_hz), len(amplitudes)
    if not math.isfinite(f_val) or f_val <= 0.0 or n == 0 or len(times_s) != n: return 0.0
    zt_c = _clamp_finite(zeta, 0.0, 0.95, DEFAULT_ZETA1)
    wn = 2.0 * math.pi * f_val
    wd = wn * math.sqrt(max(1.0 - zt_c * zt_c, 1e-12))
    t_list = [float(x) for x in times_s]
    t_end, c_sum, s_sum = max(t_list), 0.0, 0.0
    for ak, tk in zip(amplitudes, t_list):
        w, ang = float(ak) * math.exp(-zt_c * wn * (t_end - tk)), wd * tk
        c_sum += w * math.cos(ang)
        s_sum += w * math.sin(ang)
    return 100.0 * math.hypot(c_sum, s_sum)

def compute_sensitivity_curve(amplitudes, times_s, f_min=1.0, f_max=32.0, zeta=DEFAULT_ZETA1, n_pts=220):
    """Tính đường cong độ nhạy dao động dư V(f) (%) trên dải tần [f_min, f_max]."""
    np = _gnp()
    n_p, f_lo = max(8, int(n_pts)), max(0.1, float(f_min))
    f_hi, zt_c = max(f_lo + 0.1, float(f_max)), _clamp_finite(zeta, 0.0, 0.95, DEFAULT_ZETA1)
    sq = math.sqrt(max(1.0 - zt_c * zt_c, 1e-12))
    A, t = np.asarray(amplitudes, dtype=np.float64).ravel(), np.asarray(times_s, dtype=np.float64).ravel()
    freqs = np.linspace(f_lo, f_hi, n_p, dtype=np.float64)
    if len(A) == 0 or len(t) != len(A):
        zeros = np.zeros(n_p, dtype=np.float64)
        return {"freqs_hz": freqs, "residual_pct": zeros, "vib_pct": zeros, "zeta": zt_c, "min_pct": 0.0, "max_pct": 0.0, "below_5pct_frac": 1.0}
    wn = (2.0 * math.pi) * freqs[:, None]
    w_eff, ang = np.exp(-zt_c * wn * (float(np.max(t)) - t[None, :])) * A[None, :], (wn * sq) * t[None, :]
    vib_pct = 100.0 * np.hypot(np.sum(w_eff * np.cos(ang), axis=1), np.sum(w_eff * np.sin(ang), axis=1))
    return {"freqs_hz": freqs, "residual_pct": vib_pct, "vib_pct": vib_pct, "zeta": zt_c, "min_pct": float(np.min(vib_pct)), "max_pct": float(np.max(vib_pct)), "below_5pct_frac": float(np.mean(vib_pct <= 5.0))}

def design_shaper(mode=DEFAULT_SHAPER_MODE, fn1_hz=DEFAULT_FN1_HZ, zeta1=DEFAULT_ZETA1, fn2_hz=DEFAULT_FN2_HZ, zeta2=DEFAULT_ZETA2, *, dt=None, use_zss=True, v_tol=0.05):
    """Thiết kế tổng hợp Input Shaper, trả về dict thông số xung, trễ nhóm, mu2 và độ nhạy."""
    np = _gnp()
    is_2h_ei = _is_2h_ei_mode(mode)
    mode_i = VIB_MODE_EI if is_2h_ei else _normalize_mode(mode)
    mode_name = "2H-EI" if is_2h_ei else VIB_MODE_NAMES.get(mode_i, f"Mode {mode_i}")
    delays_idx = None
    if dt is not None and use_zss:
        A, t, delays_idx = design_zss_discrete("two_hump_ei" if is_2h_ei else mode_i, fn1_hz, zeta1, fn2_hz, zeta2, dt, v_tol=v_tol)
    else:
        _cont_fn = {VIB_MODE_ZV: lambda: design_zv(fn1_hz, zeta1), VIB_MODE_ZVD: lambda: design_zvd(fn1_hz, zeta1), VIB_MODE_EI: lambda: design_ei(fn1_hz, zeta1, v_tol=v_tol), VIB_MODE_2MODE: lambda: design_two_mode_zvd(fn1_hz, zeta1, fn2_hz, zeta2)}
        A, t = design_two_hump_ei(fn1_hz, zeta1, v_tol=v_tol) if is_2h_ei else (_cont_fn[mode_i]() if mode_i in _cont_fn else (np.array([1.0], dtype=np.float64), np.array([0.0], dtype=np.float64)))
        if dt is not None:
            dt_f, acc = _check_pos_finite(dt, "dt"), {}
            for ak, tk in zip(A, t):
                ik = int(math.floor(float(tk) / dt_f + 0.5))
                acc[ik] = acc.get(ik, 0.0) + float(ak)
            A, delays_idx = _normalize_discrete_impulses(acc)
            t = delays_idx.astype(np.float64) * dt_f
    group_delay_s = float(np.sum(A * t)) if len(t) else 0.0
    return {
        "mode": mode_i, "mode_name": mode_name, "amplitudes": A, "times_s": t, "delays_idx": delays_idx,
        "duration_s": float(t[-1]) if len(t) else 0.0, "group_delay_s": group_delay_s,
        "mu2_s2": float(np.sum(A * ((t - group_delay_s) ** 2))) if len(t) else 0.0,
        "l1_norm": float(np.sum(np.abs(A))) if len(A) else 0.0,
        "sensitivity_at_fn1_pct": residual_vibration_pct(A, t, fn1_hz, zeta1) if (fn1_hz and float(fn1_hz) > 0.0) else 0.0,
        "sensitivity_at_fn2_pct": residual_vibration_pct(A, t, fn2_hz, zeta2) if (fn2_hz and float(fn2_hz) > 0.0) else 0.0,
    }

# --- 5. Bộ ước lượng tần số riêng theo tư thế (10-Basis Surrogate · thong_so_nhung_stm32.json) ---
def estimate_pose_modal_freqs(q_deg, payload_kg=0.0, d6_mm=258.6148, temp_c=25.0):
    """Dự báo nhanh (f1_hz, f2_hz) theo tư thế khớp (q2, q3) dùng 10-basis surrogate chuẩn thực nghiệm."""
    q_vals = [float(x) for x in q_deg]
    p_f, d6_f, t_f = float(payload_kg), float(d6_mm), float(temp_c)
    if len(q_vals) < 3 or not (all(math.isfinite(x) for x in q_vals) and math.isfinite(p_f) and math.isfinite(d6_f) and math.isfinite(t_f)):
        raise ValueError("estimate_pose_modal_freqs: đầu vào phải hữu hạn (không NaN/Inf)")
    q2, q3 = math.radians(q_vals[1]), math.radians(q_vals[2])
    c2, s2, c3, s3, c23, s23 = math.cos(q2), math.sin(q2), math.cos(q3), math.sin(q3), math.cos(q2 + q3), math.sin(q2 + q3)
    basis = (1.0, c2, s2, c3, s3, c23, s23, c2 * c2, c3 * c3, c2 * c3)
    f1, f2 = sum(c * b for c, b in zip(MODAL_SURROGATE_C1, basis)), sum(c * b for c, b in zip(MODAL_SURROGATE_C2, basis))
    mL, d6_clamped, delta_t, scale = _clamp(p_f, 0.0, 4.5), _clamp(d6_f, 80.0, 360.0), _clamp(t_f - 25.0, -15.0, 75.0), 1.0
    if mL > 0.0: scale /= math.sqrt(1.0 + 0.18 * mL)
    if abs(d6_clamped - 258.6148) > 1e-6: scale /= math.sqrt(_clamp(1.0 + (0.34 + 0.16 * mL) * (d6_clamped - 258.6148) * 0.001, 0.72, 1.35))
    if abs(delta_t) > 1e-6: scale *= math.sqrt(_clamp(1.0 - 0.0011 * delta_t, 0.80, 1.05))
    f1 = _clamp(f1 * scale, 3.2, 45.0)
    return (f1, _clamp(f2 * scale, f1 + 0.8, 70.0))

# --- 6. Bộ lọc Biquad Notch RBJ Unity-DC DF2T & AdaptiveNotchCascade ---
import numbers as _numbers

def _is_real_scalar(x):
    return type(x) is float or type(x) is int or (isinstance(x, _numbers.Real) and not isinstance(x, bool))

def _rbj_notch_coeffs(f0_hz, fs_val, q_val):
    f0_val = float(f0_hz) if f0_hz is not None else 0.0
    if not math.isfinite(f0_val) or f0_val <= 0.0 or f0_val >= 0.495 * fs_val:
        return (max(0.0, f0_val) if math.isfinite(f0_val) else 0.0, True, 1.0, 0.0, 0.0, 0.0, 0.0)
    w0 = 2.0 * math.pi * f0_val / fs_val
    alpha = math.sin(w0) / (2.0 * q_val)
    inv_a0 = 1.0 / (1.0 + alpha)
    b1 = (-2.0 * math.cos(w0)) * inv_a0
    return (f0_val, False, inv_a0, b1, inv_a0, b1, (1.0 - alpha) * inv_a0)

def _prep_filter_input(arr, pad_tail, rec_tail_fn):
    np = _gnp()
    x_in = np.asarray(arr, dtype=np.float64)
    if x_in.size == 0: return x_in.copy(), True, True
    is_1d = x_in.ndim == 1
    x_mat = x_in[:, None] if is_1d else x_in
    if x_mat.ndim != 2: raise ValueError(f"arr phải có ndim 1 hoặc 2, nhận shape {x_in.shape}")
    n_tail = (rec_tail_fn() if pad_tail else 0) if isinstance(pad_tail, bool) else max(0, int(pad_tail))
    x_work = np.vstack([x_mat, np.repeat(x_mat[-1:, :], n_tail, axis=0)]) if n_tail > 0 else x_mat
    return x_work, is_1d, False

class BiquadNotchFilter:
    """Bộ lọc chắn dải Biquad Notch chuẩn RBJ (DC gain == 1.0, H(f0) == 0, DF2T bumpless)."""
    __slots__ = ("f0_hz", "fs_hz", "q", "bypass", "b0", "b1", "b2", "a1", "a2", "z1", "z2", "_z1_vec", "_z2_vec")
    def __init__(self, f0_hz, fs_hz, q=DEFAULT_NOTCH_Q):
        self.fs_hz, self.q = 1000.0, DEFAULT_NOTCH_Q
        self.update_params(f0_hz, fs_hz, q)
        self.reset(0.0)
    def update_params(self, f0_hz, fs_hz=None, q=None, *, bumpless_x=None):
        self.fs_hz = self.fs_hz if fs_hz is None else _check_pos_finite(fs_hz, "fs_hz")
        self.q = self.q if q is None else _clamp_finite(q, 0.25, 60.0, DEFAULT_NOTCH_Q)
        self.f0_hz, self.bypass, self.b0, self.b1, self.b2, self.a1, self.a2 = _rbj_notch_coeffs(f0_hz, self.fs_hz, self.q)
        if bumpless_x is not None: self.reset(bumpless_x)
    def dc_gain(self): return (self.b0 + self.b1 + self.b2) / (1.0 + self.a1 + self.a2)
    def freq_response_db(self, f_hz):
        if self.bypass: return 0.0
        w = 2.0 * math.pi * float(f_hz) / self.fs_hz
        c1, s1, c2, s2 = math.cos(w), -math.sin(w), math.cos(2.0 * w), -math.sin(2.0 * w)
        return 20.0 * math.log10(max(math.hypot(self.b0 + self.b1 * c1 + self.b2 * c2, self.b1 * s1 + self.b2 * s2) / max(math.hypot(1.0 + self.a1 * c1 + self.a2 * c2, self.a1 * s1 + self.a2 * s2), 1e-30), 1e-15))
    def _set_state(self, z1_seq, z2_seq, is_1d):
        if is_1d:
            self.z1, self.z2, self._z1_vec, self._z2_vec = float(z1_seq), float(z2_seq), None, None
        else:
            self._z1_vec, self._z2_vec = [float(v) for v in z1_seq], [float(v) for v in z2_seq]
            self.z1, self.z2 = (self._z1_vec[0], self._z2_vec[0]) if self._z1_vec else (0.0, 0.0)
    def reset(self, x0=0.0):
        """Khởi tạo trạng thái xác lập không xung nhảy: z2=(b2-a2)*x0, z1=(b1-a1)*x0+z2."""
        k2 = self.b2 - self.a2
        k1 = (self.b1 - self.a1) + k2
        if _is_real_scalar(x0):
            xf = float(x0) if math.isfinite(float(x0)) else 0.0
            self._set_state(k1 * xf, k2 * xf, True)
        else:
            xs = [float(v) if math.isfinite(float(v)) else 0.0 for v in x0]
            self._set_state((k1 * xf for xf in xs), (k2 * xf for xf in xs), False)
    def _df2t_scalar(self, xi, z1, z2):
        _isf = math.isfinite
        if not _isf(xi): return 0.0, 0.0, 0.0
        y = self.b0 * xi + z1
        z1n, z2n = self.b1 * xi - self.a1 * y + z2, self.b2 * xi - self.a2 * y
        return (y, z1n, z2n) if (_isf(y) and _isf(z1n) and _isf(z2n)) else (0.0, 0.0, 0.0)
    def step(self, x):
        if _is_real_scalar(x):
            xf = float(x)
            if not math.isfinite(xf):
                self.z1 = self.z2 = 0.0
                return 0.0
            if self.bypass: return xf
            y, self.z1, self.z2 = self._df2t_scalar(xf, self.z1, self.z2)
            return y
        xs = [float(v) for v in x]
        if self.bypass: return tuple(xi if math.isfinite(xi) else 0.0 for xi in xs)
        if self._z1_vec is None or len(self._z1_vec) != len(xs): self.reset(xs)
        z1v, z2v, out = self._z1_vec, self._z2_vec, [0.0] * len(xs)
        for i, xi in enumerate(xs): out[i], z1v[i], z2v[i] = self._df2t_scalar(xi, z1v[i], z2v[i])
        return tuple(out)
    def _recommended_tail_samples(self):
        if self.bypass or self.f0_hz <= 0.0: return 0
        return max(1, int(math.ceil(_clamp((2.0 * self.q) / (math.pi * self.f0_hz), 0.05, 0.50) * self.fs_hz)))
    def filter_array(self, arr, pad_tail=True, use_state=False):
        np = _gnp()
        x_work, is_1d, is_empty = _prep_filter_input(arr, pad_tail, self._recommended_tail_samples)
        if is_empty: return x_work
        if self.bypass:
            x_clean = np.where(np.isfinite(x_work), x_work, 0.0)
            return x_clean[:, 0].copy() if is_1d else x_clean.copy()
        n_s, cols = x_work.shape
        b0, b1, b2, a1, a2, all_fin = self.b0, self.b1, self.b2, self.a1, self.a2, bool(np.all(np.isfinite(x_work)))
        if use_state:
            if is_1d: z1_0, z2_0 = np.array([self.z1], dtype=np.float64), np.array([self.z2], dtype=np.float64)
            elif self._z1_vec is not None and len(self._z1_vec) == cols: z1_0, z2_0 = np.asarray(self._z1_vec, dtype=np.float64), np.asarray(self._z2_vec, dtype=np.float64)
            else: z1_0, z2_0 = np.full(cols, self.z1, dtype=np.float64), np.full(cols, self.z2, dtype=np.float64)
            z1_0, z2_0 = np.where(np.isfinite(z1_0), z1_0, 0.0), np.where(np.isfinite(z2_0), z2_0, 0.0)
        else:
            x0_s = np.where(np.isfinite(x_work[0]), x_work[0], 0.0)
            z2_0 = (b2 - a2) * x0_s
            z1_0 = (b1 - a1) * x0_s + z2_0
        if (not use_state) and all_fin and n_s >= 64 and 0.0 < a2 < 1.0 and abs((b0 + b1 + b2) - (1.0 + a1 + a2)) <= 1e-11:
            disc = 4.0 * a2 - a1 * a1
            r = math.sqrt(a2) if disc > 1e-15 else 0.5 * (abs(a1) + math.sqrt(max(0.0, -disc)))
            r = r if (0.0 < r < 1.0) else math.sqrt(a2)
            l_eff, p1, p2 = max(3, min(n_s, int(math.ceil(-36.0 / math.log(r))) + 4)), b1 - b0 * a1, b2 - b0 * a2
            h = np.empty(l_eff, dtype=np.float64)
            h[0] = b0
            if disc > 1e-15:
                r_sin = 0.5 * math.sqrt(disc)
                theta, a_c, b_c = math.atan2(r_sin, -0.5 * a1), p1, (p2 - 0.5 * a1 * p1) / r_sin
                m_idx = np.arange(l_eff - 1, dtype=np.float64)
                h[1:] = (r ** m_idx) * (a_c * np.cos(m_idx * theta) + b_c * np.sin(m_idx * theta))
            else:
                h[1], h[2] = p1, p2 - a1 * p1
                for k_i in range(3, l_eff): h[k_i] = -a1 * h[k_i - 1] - a2 * h[k_i - 2]
            dx, n_fft = x_work - x_work[0:1, :], 1 << (n_s + l_eff - 2).bit_length()
            out = np.fft.irfft(np.fft.rfft(dx, n=n_fft, axis=0) * np.fft.rfft(h, n=n_fft)[:, None], n=n_fft, axis=0)[:n_s] + x_work[0:1, :]
            z2 = b2 * x_work[-1] - a2 * out[-1]
            z2_prev = (b2 * x_work[-2] - a2 * out[-2]) if n_s >= 2 else (b2 - a2) * x_work[0]
            z1 = b1 * x_work[-1] - a1 * out[-1] + z2_prev
        else:
            out, z1, z2 = np.empty_like(x_work), z1_0.copy(), z2_0.copy()
            for k in range(n_s):
                xk = x_work[k]
                fin_x = np.isfinite(xk)
                xs = xk if all_fin else np.where(fin_x, xk, 0.0)
                yk = b0 * xs + z1
                z1n, z2n = b1 * xs - a1 * yk + z2, b2 * xs - a2 * yk
                ok = fin_x & np.isfinite(yk) & np.isfinite(z1n) & np.isfinite(z2n)
                if bool(np.all(ok)): z1, z2, out[k] = z1n, z2n, yk
                else: z1, z2, out[k] = np.where(ok, z1n, 0.0), np.where(ok, z2n, 0.0), np.where(ok, yk, 0.0)
        self._set_state(z1[0] if is_1d else z1, z2[0] if is_1d else z2, is_1d)
        return out[:, 0] if is_1d else out

class AdaptiveNotchCascade:
    """Cặp Biquad Notch nối tầng 2 mode (fn1 + fn2) hỗ trợ 1D hoặc 6 trục & cập nhật tần số trực tuyến."""
    __slots__ = ("stage1", "stage2", "enable_fn2", "fs_hz", "q")
    def __init__(self, fn1_hz, fn2_hz, fs_hz, q=DEFAULT_NOTCH_Q, enable_fn2=True):
        self.fs_hz, self.q = _check_pos_finite(fs_hz, "fs_hz"), _clamp_finite(q, 0.25, 60.0, DEFAULT_NOTCH_Q)
        self.stage1 = BiquadNotchFilter(fn1_hz, self.fs_hz, q=self.q)
        f2_eff = float(fn2_hz) if (enable_fn2 and fn2_hz is not None and float(fn2_hz) > 0.0) else 0.0
        self.enable_fn2 = bool(enable_fn2 and f2_eff > 0.0 and abs(f2_eff - self.stage1.f0_hz) > 0.15)
        self.stage2 = BiquadNotchFilter(f2_eff if self.enable_fn2 else 0.0, self.fs_hz, q=self.q)
    def _has_s2(self): return self.enable_fn2 and not self.stage2.bypass
    def _recommended_tail_samples(self):
        return max(self.stage1._recommended_tail_samples(), self.stage2._recommended_tail_samples() if self._has_s2() else 0)
    def reset(self, x0=0.0):
        self.stage1.reset(x0)
        self.stage2.reset(x0)
    def dc_gain(self): return self.stage1.dc_gain() * (self.stage2.dc_gain() if self.enable_fn2 else 1.0)
    def freq_response_db(self, f_hz): return self.stage1.freq_response_db(f_hz) + (self.stage2.freq_response_db(f_hz) if self._has_s2() else 0.0)
    def step(self, x):
        y = self.stage1.step(x)
        return self.stage2.step(y) if self._has_s2() else y
    def filter_array(self, arr, pad_tail=True, use_state=False):
        x_work, is_1d, is_empty = _prep_filter_input(arr, pad_tail, self._recommended_tail_samples)
        if is_empty: return x_work
        y = self.stage1.filter_array(x_work[:, 0] if is_1d else x_work, pad_tail=False, use_state=use_state)
        return self.stage2.filter_array(y, pad_tail=False, use_state=use_state) if self._has_s2() else y

# --- 7. Định hình quỹ đạo cách ly pha không trôi điểm cuối (shape_joint_trajectory) ---
def _makima_interp_np(x, y, x_eval):
    """Nội suy Modified Akima kẹp đơn điệu Fritsch-Carlson thuần NumPy (C1, 0 vọt lố, 0 SciPy) cho mảng (N,) hoặc (N, C)."""
    np = _gnp()
    x_a, y_raw, xe = np.asarray(x, dtype=np.float64).ravel(), np.asarray(y, dtype=np.float64), np.asarray(x_eval, dtype=np.float64).ravel()
    is_1d, n = y_raw.ndim == 1, len(x_a)
    y_a = y_raw[:, None] if is_1d else y_raw
    if xe.size == 0: return np.empty((0,) if is_1d else (0,) + y_a.shape[1:], dtype=np.float64)
    if n == 0: return np.zeros((len(xe),) if is_1d else (len(xe),) + y_a.shape[1:], dtype=np.float64)
    if n == 1:
        out = np.repeat(y_a[:1], len(xe), axis=0)
        return out[:, 0] if is_1d else out
    if n == 2:
        t_f = np.clip((xe - x_a[0]) / max(float(x_a[1] - x_a[0]), 1e-15), 0.0, 1.0)
        out = y_a[0] + t_f[:, None] * (y_a[1] - y_a[0])
    else:
        h = np.maximum(np.diff(x_a), 1e-15)
        m = np.diff(y_a, axis=0) / h[:, None]
        m_ext = np.empty((n + 3, y_a.shape[1]), dtype=np.float64)
        m_ext[2:-2] = m
        m_ext[1], m_ext[-2] = 2.0 * m[0] - m[1], 2.0 * m[-1] - m[-2]
        m_ext[0], m_ext[-1] = 2.0 * m_ext[1] - m[0], 2.0 * m_ext[-2] - m[-1]
        dm = np.abs(np.diff(m_ext, axis=0))
        w1, w2 = dm[2:] + 0.5 * np.abs(m_ext[3:] + m_ext[2:-1]), dm[:-2] + 0.5 * np.abs(m_ext[1:-2] + m_ext[:-3])
        ws = w1 + w2
        d = np.where(ws > 1e-15, (w1 * m_ext[1:-2] + w2 * m_ext[2:-1]) / np.where(ws > 1e-15, ws, 1.0), 0.5 * (m_ext[1:-2] + m_ext[2:-1]))
        m_min = np.minimum(np.abs(m[:-1]), np.abs(m[1:]))
        d[1:-1] = np.where((m[:-1] * m[1:]) > 0.0, np.sign(d[1:-1]) * np.minimum(np.abs(d[1:-1]), 3.0 * m_min), 0.0)
        d[0] = np.where(d[0] * m[0] <= 0.0, 0.0, np.sign(m[0]) * np.minimum(np.abs(d[0]), 3.0 * np.abs(m[0])))
        d[-1] = np.where(d[-1] * m[-1] <= 0.0, 0.0, np.sign(m[-1]) * np.minimum(np.abs(d[-1]), 3.0 * np.abs(m[-1])))
        idx = np.clip(np.searchsorted(x_a, xe, side="right") - 1, 0, n - 2)
        hi = h[idx]
        u = np.clip((xe - x_a[idx]) / hi, 0.0, 1.0)
        u2, u3 = u * u, u * u * u
        out = (2.0 * u3 - 3.0 * u2 + 1.0)[:, None] * y_a[idx] + ((u3 - 2.0 * u2 + u) * hi)[:, None] * d[idx] + (-2.0 * u3 + 3.0 * u2)[:, None] * y_a[idx + 1] + ((u3 - u2) * hi)[:, None] * d[idx + 1]
    tol_lo, tol_hi = min(1e-12, 0.25 * max(0.0, float(x_a[1] - x_a[0]))), min(1e-12, 0.25 * max(0.0, float(x_a[-1] - x_a[-2])))
    at_lo, at_hi = xe <= (x_a[0] + tol_lo), xe >= (x_a[-1] - tol_hi)
    if bool(np.any(at_lo)): out[at_lo] = y_a[0]
    if bool(np.any(at_hi)): out[at_hi] = y_a[-1]
    return out[:, 0] if is_1d else out

def _shape_single_phase(t_ph, q_ph, mode_i, fn1_hz, zeta1, fn2_hz, zeta2, notch_enable, notch_q, q_lo=None, q_hi=None):
    np = _gnp()
    t_rel = t_ph - t_ph[0]
    T_ph = float(t_rel[-1]) if len(t_rel) > 1 else 0.0
    if len(t_rel) <= 1 or T_ph < 1e-4: return t_rel.copy(), q_ph.copy(), 0.005, 0.0, 0.0
    dts = np.diff(t_rel)
    pos_dts = dts[dts > 1e-9]
    dt_target = _clamp(min(float(np.median(pos_dts)) if len(pos_dts) > 0 else 0.005, 0.005), 0.001, 0.010)
    n_steps = max(1, int(math.ceil(T_ph / dt_target)))
    dt_u = T_ph / float(n_steps)
    if dt_u < 0.001 and n_steps > 1:
        n_steps = max(1, int(math.floor(T_ph / 0.001)))
        dt_u = T_ph / float(n_steps)
    dt_u = max(dt_u, 1e-4)
    t_u, n_axes = np.linspace(0.0, T_ph, n_steps + 1, dtype=np.float64), q_ph.shape[1]
    q_u = _makima_interp_np(t_rel, q_ph, t_u)
    q_u[0], q_u[-1] = q_ph[0], q_ph[-1]
    shaper_dur_s = group_delay_s = 0.0
    is_fir = mode_i in (VIB_MODE_ZV, VIB_MODE_ZVD, VIB_MODE_EI, VIB_MODE_2MODE)
    if is_fir:
        amps, times_sh, delays_idx = design_zss_discrete(mode_i, fn1_hz, zeta1, fn2_hz, zeta2, dt_u)
        max_d = int(delays_idx[-1]) if len(delays_idx) else 0
        if max_d > 4096:
            delays_idx = np.minimum(4096, np.rint(delays_idx * (4096.0 / float(max_d))).astype(np.int64))
            max_d = int(delays_idx[-1])
            times_sh = delays_idx.astype(np.float64) * dt_u
        shaper_dur_s = float(times_sh[-1]) if len(times_sh) else 0.0
        group_delay_s = float(np.sum(amps * times_sh)) if len(times_sh) else 0.0
        dq, dq_sh = np.diff(q_u, axis=0), np.zeros((n_steps + max_d, n_axes), dtype=np.float64)
        for ak, dk in zip(amps, delays_idx): dq_sh[int(dk) : int(dk) + n_steps] += float(ak) * dq
        q_cur = np.empty((n_steps + max_d + 1, n_axes), dtype=np.float64)
        q_cur[0], q_cur[1:] = q_u[0], q_u[0] + np.cumsum(dq_sh, axis=0)
    else: q_cur = q_u
    q_pre_notch = q_cur
    fn1_v, fn2_v = float(fn1_hz) if fn1_hz is not None else 0.0, float(fn2_hz) if fn2_hz is not None else 0.0
    if (notch_enable or mode_i == VIB_MODE_NOTCH) and (fn1_v > 0.0 or fn2_v > 0.0):
        fs_u, n_before, axis_filters = 1.0 / dt_u, len(q_cur), []
        if n_axes >= 1 and fn1_v > 0.0: axis_filters.append((0, BiquadNotchFilter(fn1_v, fs_u, q=notch_q)))
        if n_axes >= 2 and fn2_v > 0.0: axis_filters.append((1, BiquadNotchFilter(fn2_v, fs_u, q=notch_q)))
        if n_axes >= 3:
            axis_filters.append((2, AdaptiveNotchCascade(fn2_v, DEFAULT_FN3_HZ, fs_u, q=notch_q, enable_fn2=True) if fn2_v > 0.0 else BiquadNotchFilter(DEFAULT_FN3_HZ, fs_u, q=notch_q)))
        n_tail = min(4096, max((flt._recommended_tail_samples() for _, flt in axis_filters), default=0))
        q_nf = np.vstack([q_cur, np.repeat(q_cur[-1:, :], n_tail, axis=0)]) if n_tail > 0 else q_cur.copy()
        for ax_i, flt in axis_filters: q_nf[:, ax_i] = flt.filter_array(q_nf[:, ax_i], pad_tail=False)
        rem = q_ph[-1] - q_nf[-1]
        if n_tail > 0 and float(np.max(np.abs(rem))) > 0.0:
            tau = np.linspace(0.0, 1.0, n_tail + 1, dtype=np.float64)[1:]
            s_c2 = (10.0 * (tau ** 3)) - (15.0 * (tau ** 4)) + (6.0 * (tau ** 5))
            for ax_i, _ in axis_filters:
                if abs(float(rem[ax_i])) > 0.0: q_nf[n_before:, ax_i] += s_c2 * float(rem[ax_i])
        for ax_i, _ in axis_filters: q_nf[0, ax_i], q_nf[-1, ax_i] = q_ph[0, ax_i], q_ph[-1, ax_i]
        q_cur = q_nf
    if q_lo is not None or q_hi is not None:
        if (q_lo is not None and bool(np.any(q_cur < q_lo))) or (q_hi is not None and bool(np.any(q_cur > q_hi))):
            q_cur = np.clip(q_pre_notch if (is_fir and q_cur is not q_pre_notch) else q_cur, q_lo, q_hi)
            q_cur[0], q_cur[-1] = np.clip(q_ph[0], q_lo, q_hi), np.clip(q_ph[-1], q_lo, q_hi)
    return np.arange(len(q_cur), dtype=np.float64) * dt_u, q_cur, dt_u, shaper_dur_s, group_delay_s

def shape_joint_trajectory(times_s, q_deg, *, shaper_mode=DEFAULT_SHAPER_MODE, fn1_hz=DEFAULT_FN1_HZ, zeta1=DEFAULT_ZETA1, fn2_hz=DEFAULT_FN2_HZ, zeta2=DEFAULT_ZETA2, notch_enable=False, notch_q=DEFAULT_NOTCH_Q, phase_ranges=None, q_min_deg=None, q_max_deg=None):
    """Định hình quỹ đạo khớp (N, 6) theo từng pha độc lập (D2 / d / d2) với 0 trôi điểm đầu/cuối."""
    np = _gnp()
    t_in, q_raw = np.asarray(times_s, dtype=np.float64).ravel(), np.asarray(q_deg, dtype=np.float64)
    is_1d = q_raw.ndim == 1
    q_in = q_raw[:, None] if is_1d else q_raw
    if q_in.ndim != 2 or len(t_in) != len(q_in): raise ValueError(f"Kích thước times_s {t_in.shape} không khớp q_deg {q_raw.shape}")
    n_in = len(t_in)
    if n_in > 0:
        if not bool(np.all(np.isfinite(t_in))) or not bool(np.all(np.isfinite(q_in))): raise ValueError("times_s và q_deg phải chứa giá trị hữu hạn (không NaN/Inf)")
        if n_in > 1 and bool(np.any(np.diff(t_in) <= 0.0)): raise ValueError("times_s phải tăng nghiêm ngặt (dt > 0)")
    q_lo = None if q_min_deg is None else np.asarray(q_min_deg, dtype=np.float64)
    q_hi = None if q_max_deg is None else np.asarray(q_max_deg, dtype=np.float64)
    mode_i = _normalize_mode(shaper_mode)
    eff_notch, t_in_span = bool(notch_enable or mode_i == VIB_MODE_NOTCH), (float(t_in[-1] - t_in[0]) if n_in > 1 else 0.0)
    def _make_info(n_out, t_out_s, dt_s, notch_en, sh_dur, gd_s, r_in, r_out, e0, e1):
        return {
            "shaper_mode": mode_i, "mode_name": VIB_MODE_NAMES.get(mode_i, f"Mode {mode_i}"),
            "fn1_hz": float(fn1_hz) if fn1_hz is not None else 0.0, "zeta1": float(zeta1) if zeta1 is not None else 0.0,
            "fn2_hz": float(fn2_hz) if fn2_hz is not None else 0.0, "zeta2": float(zeta2) if zeta2 is not None else 0.0,
            "notch_enable": notch_en, "notch_q": float(notch_q), "dt_s": dt_s, "n_in": n_in, "n_out": n_out,
            "t_in_s": t_in_span, "t_out_s": t_out_s, "added_time_s": t_out_s - t_in_span,
            "shaper_duration_s": sh_dur, "group_delay_s": gd_s, "phase_ranges_in": r_in,
            "phase_ranges_out": r_out, "start_err_deg": e0, "end_err_deg": e1,
        }
    if n_in == 0 or (mode_i == VIB_MODE_OFF and not eff_notch):
        rng, dt_med = ([(0, n_in)] if n_in > 0 else []), (float(np.median(np.diff(t_in))) if n_in > 1 else 0.0)
        return t_in.copy(), q_raw.copy(), _make_info(n_in, t_in_span, dt_med, False, 0.0, 0.0, rng, rng, 0.0, 0.0)
    norm_ranges = [(0, n_in)] if phase_ranges is None else [(max(0, min(n_in, int(r[0]))), max(0, min(n_in, int(r[1])))) for r in phase_ranges]
    norm_ranges = [(s, e) for s, e in norm_ranges if e > s] or [(0, n_in)]
    t_parts, q_parts, out_ranges, t_cursor = [], [], [], float(t_in[0])
    out_idx, last_dt_u, max_shaper_dur, max_group_delay = 0, 0.005, 0.0, 0.0
    for p_idx, (s_i, e_i) in enumerate(norm_ranges):
        t_po, q_po, dt_u, sh_dur, gd_s = _shape_single_phase(t_in[s_i:e_i], q_in[s_i:e_i], mode_i, fn1_hz, zeta1, fn2_hz, zeta2, notch_enable, notch_q, q_lo, q_hi)
        last_dt_u, max_shaper_dur, max_group_delay = dt_u, max(max_shaper_dur, sh_dur), max(max_group_delay, gd_s)
        if p_idx == 0: t_seg, q_seg, p_start = t_cursor + t_po, q_po, 0
        elif float(np.max(np.abs(q_po[0] - q_parts[-1][-1]))) < 1e-9 and len(q_po) > 1: t_seg, q_seg, p_start = t_cursor + t_po[1:], q_po[1:], out_idx - 1
        else:
            dt_gap = float(t_in[s_i] - t_in[s_i - 1]) if s_i > 0 else dt_u
            t_seg, q_seg, p_start = (t_cursor + (dt_gap if math.isfinite(dt_gap) and dt_gap > 1e-6 else dt_u)) + t_po, q_po, out_idx
        out_idx += len(q_seg)
        out_ranges.append((p_start, out_idx))
        t_parts.append(t_seg)
        q_parts.append(q_seg)
        t_cursor = float(t_seg[-1])
    t_out, q_out = np.concatenate(t_parts, axis=0), np.concatenate(q_parts, axis=0)
    t_out_span = float(t_out[-1] - t_out[0]) if len(t_out) > 1 else 0.0
    info = _make_info(int(len(t_out)), t_out_span, float(last_dt_u), eff_notch, max_shaper_dur, max_group_delay, norm_ranges, out_ranges, float(np.max(np.abs(q_out[0] - q_in[0]))), float(np.max(np.abs(q_out[-1] - q_in[-1]))))
    return t_out, (q_out[:, 0] if is_1d else q_out), info

# --- 8. Cảnh báo dải tốc độ cộng hưởng Campbell (thong_so_nhung_stm32.json) & Điều tốc ---
_CAMPBELL_KEYS = ("v_min", "v_max", "peaks", "f_mode_hz", "type", "mechanism", "mode_name", "severity", "label_vi", "risk_note_vi")
_CAMPBELL_SPECS = {
    1: (
        (2.02, 3.51, (2.81,), 12.252, "campbell_j1_f0", "Cộng hưởng bước f0_J1 (200x)", "f0_J1 200x (đỉnh 2.81°/s)", "HIGH", "Lắc K1 (cộng hưởng bước f0_J1 200x)", "Cộng hưởng bước f0_J1 200x gây lắc K1 (đỉnh 2.81°/s)"),
        (52.07, 70.45, (61.26,), 12.252, "campbell_kte4x", "KTE 4x Mode 1", "KTE 4x Mode 1 (12.252 Hz)", "HIGH", "Lắc K1 (KTE 4x Mode 1)", "KTE 4x kích thích Mode 1 (12.25 Hz) gây lắc ngang K1"),
    ),
    2: (
        (1.06, 3.39, (1.41, 2.83), 12.252, "stick_slip", "Stick-Slip K2 (kêu 'ặc ạc')", "Stick-Slip K2 (đỉnh 1.41 & 2.83°/s)", "HIGH", "Ạc ạc K2 (Stick-Slip)", "Stick-Slip kêu 'ặc ạc' (đỉnh 1.41 & 2.83°/s)"),
        (15.89, 21.50, (18.69,), 14.539, "campbell_kte4x", "KTE 4x SD64 Mode 2", "KTE 4x SD64 Mode 2 (14.54 Hz)", "HIGH", "Ạc ạc K2 (KTE 4x SD64 Mode 2)", "KTE 4x SD64 kích thích Mode 2 (14.54 Hz) gây ạc ạc K2"),
        (31.78, 42.99, (37.39,), 14.539, "campbell_kte2x", "KTE 2x SD64 Mode 2", "KTE 2x SD64 Mode 2 (14.54 Hz)", "HIGH", "Ạc ạc K2 (KTE 2x SD64 Mode 2)", "KTE 2x SD64 kích thích Mode 2 (14.54 Hz) gây ạc ạc K2"),
    ),
    3: (
        (1.01, 3.23, (1.34, 2.69), 12.252, "stick_slip", "Stick-Slip K3 (kêu 'ặc ạc')", "Stick-Slip K3 (đỉnh 1.34 & 2.69°/s)", "HIGH", "Ạc ạc K3 (Stick-Slip)", "Stick-Slip kêu 'ặc ạc' (đỉnh 1.34 & 2.69°/s)"),
        (11.12, 15.05, (13.10,), 14.539, "campbell_kte4x", "KTE 4x Harmonic Mode 2", "KTE 4x Harmonic Mode 2 (đỉnh 13.1°/s)", "HIGH", "Ạc ạc K3 (KTE 4x Harmonic Mode 2)", "KTE 4x Harmonic Mode 2 (đỉnh 13.1°/s) gây ạc ạc K3"),
        (19.73, 30.10, (26.10,), 14.539, "campbell_kte2x", "KTE 2x Mode 2 & 4x Mode 3", "KTE 2x Mode 2 & 4x Mode 3 (đỉnh 26.1°/s)", "HIGH", "Ạc ạc K3 (KTE 2x Mode 2 & 4x Mode 3)", "KTE 2x Mode 2 (14.54 Hz) & 4x Mode 3 (25.79 Hz, đỉnh 26.1°/s)"),
    ),
}
CAMPBELL_AVOID_BANDS = {ax: tuple(dict(zip(_CAMPBELL_KEYS, row)) for row in rows) for ax, rows in _CAMPBELL_SPECS.items()}

def _dedup_modes(mode_pairs, tol_hz=0.10):
    out = []
    for name, fm in mode_pairs:
        if fm is None: continue
        fv = float(fm)
        if math.isfinite(fv) and fv > 1.0 and not any(abs(fv - pf) <= tol_hz for _, pf in out): out.append((name, fv))
    return out

def _make_res_hit(ax_num, htype, order, sev, f_exc, f_mode, m_label, detune, label_vi, detail_vi, **extra):
    hit = {"axis": ax_num, "axis_name": f"K{ax_num}", "type": htype, "order": order, "severity": sev, "f_exc_hz": f_exc, "f_mode_hz": f_mode, "mode_label": m_label, "detune_pct": detune, "label_vi": label_vi, "detail_vi": detail_vi}
    if extra: hit.update(extra)
    return hit

_STATIC_ELEC_BANDS = (
    (145.0, 185.0, 165.0, "stepper_em", "MEDIUM", "Stepper EM 145–185 Hz", "Cộng hưởng điện từ Stepper (145–185 Hz)", "nằm trong vùng cộng hưởng điện từ Stepper [145, 185] Hz"),
    (352.0, 388.0, 370.0, "mathieu_hill", "HIGH", "Mathieu-Hill 370±18 Hz", "Bất ổn tham số Mathieu-Hill (370±18 Hz)", "rơi vào lưỡi Mathieu-Hill 370±18 Hz"),
    (650.0, 1350.0, 950.0, "midband", "HIGH", "Midband cản âm 650–1350 Hz", "Dải trung cản âm Stepper (650–1350 Hz)", "trong vùng cản âm dải trung [650, 1350] Hz"),
)

def _eval_axis_resonance_hits(ax, v_deg_s, gear_ratio, ppr_i, ord2_modes, ord50_modes, half_band):
    hits = []
    if v_deg_s < 0.02: return hits
    motor_rps = (v_deg_s * gear_ratio) / 360.0
    f_ord2, f_elec, ax_num, ax_name, campbell_matched_f = 2.0 * motor_rps, 50.0 * motor_rps, ax + 1, f"K{ax + 1}", []
    for band in CAMPBELL_AVOID_BANDS.get(ax_num, ()):
        if band["v_min"] <= v_deg_s <= band["v_max"]:
            peaks = band["peaks"]
            nearest_pk = min(peaks, key=lambda p: abs(v_deg_s - p))
            fm_b, mech_b = float(band["f_mode_hz"]), band["mechanism"]
            campbell_matched_f.append(fm_b)
            order = 200 if "200x" in mech_b else (4 if "4x" in mech_b else 2)
            f_exc = (200.0 * motor_rps) if "200x" in mech_b else (f_ord2 if "2x" in mech_b else (4.0 * motor_rps if "4x" in mech_b else f_elec))
            hits.append(_make_res_hit(ax_num, band["type"], order, band["severity"], f_exc, fm_b, band["mode_name"], 100.0 * (v_deg_s - nearest_pk) / max(nearest_pk, 1e-6), band["label_vi"], f"{ax_name} chạy {v_deg_s:.2f}°/s rơi vào dải [{band['v_min']:.2f}, {band['v_max']:.2f}]°/s — {band['risk_note_vi']}", band_deg_s=(band["v_min"], band["v_max"]), peaks_deg_s=peaks))
    for m_label, fm in ord2_modes:
        if abs(f_ord2 - fm) <= fm * half_band and not any(abs(fm - cmf) <= 0.30 for cmf in campbell_matched_f):
            sev, tag_vi, suf = ("HIGH", "Lắc K1 (bậc 2)", " gây lắc K1") if ax == 0 else (("HIGH", "Ạc ạc K2-K3 (2x Wave-Gen)", " gây tiếng ạc ạc") if ax in (1, 2) else ("MEDIUM", "Cộng hưởng bậc 2", ""))
            hits.append(_make_res_hit(ax_num, "order2", 2, sev, f_ord2, fm, m_label, 100.0 * (f_ord2 - fm) / fm, tag_vi, f"{ax_name} chạy {v_deg_s:.2f}°/s -> 2×f_motor={f_ord2:.2f} Hz trùng {m_label} ({fm:.2f} Hz){suf}"))
    for m_label, fm in ord50_modes:
        if abs(f_elec - fm) <= fm * half_band:
            sev = "HIGH" if ax in (0, 1, 2) else "MEDIUM"
            tag_vi = "Gợn chậm K2-K3 (bậc 50)" if ax in (1, 2) else ("Gợn chậm K1 (bậc 50)" if ax == 0 else "Gợn bậc 50 Stepper")
            hits.append(_make_res_hit(ax_num, "order50", 50, sev, f_elec, fm, m_label, 100.0 * (f_elec - fm) / fm, tag_vi, f"{ax_name} chạy {v_deg_s:.3f}°/s -> 50×f_motor={f_elec:.2f} Hz trùng {m_label} ({fm:.2f} Hz) gây gợn nét"))
    for lo, hi, f_ref, htype, sev, m_lbl, lbl_vi, desc in _STATIC_ELEC_BANDS:
        if lo <= f_elec <= hi:
            extra_s = f" (step={motor_rps * ppr_i:.0f} Hz)" if htype == "midband" else ""
            hits.append(_make_res_hit(ax_num, htype, 50, sev, f_elec, f_ref, m_lbl, 100.0 * (f_elec - f_ref) / f_ref, lbl_vi, f"{ax_name} f_elec={f_elec:.1f} Hz {desc}{extra_s}"))
    return hits

def analyze_velocity_resonance(joint_vel_deg_s, *, fn1_hz=DEFAULT_FN1_HZ, fn2_hz=DEFAULT_FN2_HZ, fn3_hz=DEFAULT_FN3_HZ, zeta=DEFAULT_ZETA1, ppr=4000.0, gear_ratios=GEAR_RATIOS, f_j3_local_hz=DEFAULT_F_J3_LOCAL_HZ, f_base_hz=DEFAULT_FBASE_HZ):
    """Phân tích cảnh báo vùng tốc độ cộng hưởng Campbell J1..J6 và tính hệ số điều tốc (0.75..1.00)."""
    if len(joint_vel_deg_s) == 6 and isinstance(joint_vel_deg_s[0], (int, float)):
        raw_v = [float(x) for x in joint_vel_deg_s]
        if not all(math.isfinite(x) for x in raw_v): raise ValueError("joint_vel_deg_s chứa giá trị không hữu hạn (NaN/Inf)")
        vels = [abs(x) for x in raw_v]
    else:
        np = _gnp()
        arr = np.asarray(joint_vel_deg_s, dtype=np.float64)
        if arr.size and not bool(np.all(np.isfinite(arr))): raise ValueError("joint_vel_deg_s chứa giá trị không hữu hạn (NaN/Inf)")
        if arr.ndim == 1 and len(arr) == 6: vels = [abs(float(x)) for x in arr]
        elif arr.ndim == 2 and arr.shape[1] == 6: vels = [float(x) for x in np.max(np.abs(arr), axis=0)] if len(arr) else [0.0] * 6
        else: raise ValueError(f"joint_vel_deg_s phải có shape (6,) hoặc (N, 6), nhận {arr.shape}")
    ratios = tuple(float(g) for g in gear_ratios)
    if len(ratios) != 6 or not all(math.isfinite(g) for g in ratios): raise ValueError(f"gear_ratios phải gồm 6 số hữu hạn, nhận {len(ratios)}")
    ppr_vec = (float(ppr),) * 6 if _is_real_scalar(ppr) else tuple(float(x) for x in ppr)
    if len(ppr_vec) != 6 or not all(math.isfinite(p) for p in ppr_vec): raise ValueError("ppr phải gồm 6 số hữu hạn")
    for _pv in (fn1_hz, fn2_hz, fn3_hz, zeta, f_j3_local_hz, f_base_hz):
        if _pv is not None and not math.isfinite(float(_pv)): raise ValueError("Tham số tần số/cản phải hữu hạn (không NaN/Inf)")
    half_band = 3.2 * _clamp_finite(zeta, 0.015, 0.15, DEFAULT_ZETA1)
    ord2_modes = _dedup_modes([("Mode 1 (fn1)", fn1_hz), ("Mode 2 (fn2)", fn2_hz), ("Harmonic K3 16.60 Hz", f_j3_local_hz), ("Bệ đế 18.60 Hz", f_base_hz), ("Mode 3 (fn3)", fn3_hz)])
    ord50_modes = _dedup_modes([("Mode 1 (fn1)", fn1_hz), ("Mode 2 (fn2)", fn2_hz), ("Mode 3 (fn3)", fn3_hz)])
    axes_details, warnings, k1_sway_warning, k23_ac_ac_warning, max_sev_rank = [], [], False, False, 0
    sev_rank = {"NONE": 0, "MEDIUM": 1, "HIGH": 2}
    _k1_types, _k23_types = ("campbell_j1_f0", "campbell_kte4x", "campbell_kte2x", "order2", "order50"), ("stick_slip", "campbell_kte4x", "campbell_kte2x", "order2", "order50")
    for ax in range(6):
        v_i, g_i, p_i = vels[ax], ratios[ax], ppr_vec[ax]
        m_rps, ax_hits, ax_sev = (v_i * g_i) / 360.0, _eval_axis_resonance_hits(ax, v_i, g_i, p_i, ord2_modes, ord50_modes, half_band), "NONE"
        for h in ax_hits:
            warnings.append(h)
            r = sev_rank[h["severity"]]
            if r > sev_rank[ax_sev]: ax_sev = h["severity"]
            max_sev_rank = max(max_sev_rank, r)
            if ax == 0 and h["type"] in _k1_types: k1_sway_warning = True
            if ax in (1, 2) and h["type"] in _k23_types: k23_ac_ac_warning = True
        axes_details.append({"axis": ax + 1, "axis_name": f"K{ax + 1}", "vel_deg_s": v_i, "gear_ratio": g_i, "motor_rps": m_rps, "step_hz": m_rps * p_i, "f_order2_hz": 2.0 * m_rps, "f_elec_hz": 50.0 * m_rps, "safe_range_deg_s": CAMPBELL_SAFE_SPEED_RANGES.get(ax + 1), "severity": ax_sev, "hits": ax_hits})
    def _risk_score(alpha):
        return sum((3.0 if h["severity"] == "HIGH" else 1.0) + 1.0 / (1.0 + 0.5 * abs(float(h.get("detune_pct", 0.0)))) for ax in range(6) for h in _eval_axis_resonance_hits(ax, vels[ax] * alpha, ratios[ax], ppr_vec[ax], ord2_modes, ord50_modes, half_band))
    best_alpha, best_score = 1.00, _risk_score(1.00)
    if best_score > 0.0:
        for step_pct in range(1, 26):
            cand = round(1.00 - 0.01 * step_pct, 2)
            sc = _risk_score(cand)
            if sc == 0.0:
                best_alpha = cand
                break
            if sc < best_score - 1e-9: best_score, best_alpha = sc, cand
    overall_sev = "HIGH" if max_sev_rank == 2 else ("MEDIUM" if max_sev_rank == 1 else "NONE")
    if not warnings: summary_vi = "An toàn: Không chạm dải cộng hưởng Campbell K1..K6 (tỷ lệ tốc độ 100%)."
    else:
        tags = (["Cảnh báo lắc K1"] if k1_sway_warning else []) + (["Cảnh báo ạc ạc K2-K3"] if k23_ac_ac_warning else []) or ["Cảnh báo cộng hưởng tốc độ"]
        top_msgs = "; ".join(w["detail_vi"] for w in warnings[:2]) + (f" (+{len(warnings) - 2} vùng khác)" if len(warnings) > 2 else "")
        summary_vi = f"{' · '.join(tags)}: {top_msgs}. Khuyến nghị hạ feedrate xuống {int(round(best_alpha * 100.0))}%."
    return {
        "has_warning": bool(warnings), "severity": overall_sev, "hit_count": len(warnings),
        "k1_sway_warning": k1_sway_warning, "k23_ac_ac_warning": k23_ac_ac_warning, "safe_feed_scale": best_alpha,
        "safe_feed_scale_permille": int(round(best_alpha * 1000.0)), "safe_feed_scale_q16": int(round(best_alpha * 65535.0)),
        "safe_speed_ranges_deg_s": dict(CAMPBELL_SAFE_SPEED_RANGES), "axes": axes_details, "warnings": warnings, "summary_vi": summary_vi,
    }

# --- 9. Phân tích phổ FFT & RMS dao động thời gian thực (Hann + nội suy đỉnh Parabol) ---
def compute_vibration_fft_rms(times_s, q_step_deg, q_enc_deg, *, fn1_hz=DEFAULT_FN1_HZ, fn2_hz=DEFAULT_FN2_HZ, fn3_hz=DEFAULT_FN3_HZ, min_freq_hz=0.5):
    """Tính phổ biên độ FFT cửa sổ Hann và RMS dao động sai lệch (q_step - q_enc) cho 6 trục."""
    np = _gnp()
    t_arr, qs, qe = np.asarray(times_s, dtype=np.float64).ravel(), np.asarray(q_step_deg, dtype=np.float64), np.asarray(q_enc_deg, dtype=np.float64)
    if qs.ndim == 1: qs = qs[:, None]
    if qe.ndim == 1: qe = qe[:, None]
    n_axes = qs.shape[1] if (qs.ndim == 2 and qs.shape[1] > 0) else 6
    def _fft_dict(valid, n_s, fs_hz, rms_v, pk_f, pk_a, mod_e, dom_ax, freqs, amp):
        return {
            "valid": valid, "n_samples": int(n_s), "fs_hz": fs_hz, "vib_rms_deg": rms_v, "peak_freq_hz": pk_f,
            "peak_amp_deg": pk_a, "modal_band_energy_pct": mod_e, "dominant_axis": dom_ax, "dominant_axis_name": f"K{dom_ax + 1}",
            "dominant_freq_hz": float(pk_f[dom_ax]) if (valid and n_axes > 0) else 0.0,
            "dominant_rms_deg": float(rms_v[dom_ax]) if (valid and n_axes > 0) else 0.0, "freqs_hz": freqs, "amp_deg": amp,
        }
    _empty_result = lambda n_s=0: _fft_dict(False, n_s, 0.0, (0.0,) * n_axes, (0.0,) * n_axes, (0.0,) * n_axes, (0.0,) * n_axes, 0, np.zeros(0, dtype=np.float64), np.zeros((n_axes, 0), dtype=np.float64))
    if qs.shape != qe.shape or len(t_arr) != len(qs) or len(t_arr) < 4: return _empty_result(len(t_arr))
    with np.errstate(invalid="ignore"): err = qs - qe
    fin_m = np.isfinite(t_arr) & np.all(np.isfinite(err), axis=1)
    if not bool(np.all(fin_m)): t_arr, err = t_arr[fin_m], err[fin_m]
    if len(t_arr) >= 4 and bool(np.any(np.diff(t_arr) <= 1e-9)):
        keep = [0]
        for i in range(1, len(t_arr)):
            if float(t_arr[i]) > float(t_arr[keep[-1]]) + 1e-9: keep.append(i)
        t_arr, err = t_arr[keep], err[keep]
    if len(t_arr) < 4 or (span_s := float(t_arr[-1] - t_arr[0])) <= 1e-6: return _empty_result(len(t_arr))
    m, dt_raw = len(t_arr), np.diff(t_arr)
    dt_med = float(np.median(dt_raw))
    if float(np.max(np.abs(dt_raw - dt_med))) / max(dt_med, 1e-12) > 0.02:
        t_u = np.linspace(float(t_arr[0]), float(t_arr[-1]), m, dtype=np.float64)
        dt_u, err_u = float(t_u[1] - t_u[0]), np.column_stack([np.interp(t_u, t_arr, err[:, ax]) for ax in range(n_axes)])
    else: dt_u, err_u = span_s / float(m - 1), err
    idx_c, err_zero = np.arange(m, dtype=np.float64) - 0.5 * float(m - 1), err_u - np.mean(err_u, axis=0, keepdims=True)
    denom = float(np.dot(idx_c, idx_c))
    err_det = err_zero - np.outer(idx_c, (idx_c @ err_zero) / denom) if denom > 1e-12 else err_zero
    rms = np.sqrt(np.mean(err_det * err_det, axis=0))
    win = 0.5 - 0.5 * np.cos((2.0 * math.pi / float(m)) * np.arange(m, dtype=np.float64))
    spec, freqs_hz = np.fft.rfft(err_det * win[:, None], axis=0), np.fft.rfftfreq(m, d=dt_u)
    amp_deg = np.abs(spec).T * (2.0 / max(float(np.sum(win)), 1e-12))
    if amp_deg.shape[1] > 0:
        amp_deg[:, 0] *= 0.5
        if (m % 2) == 0 and amp_deg.shape[1] > 1: amp_deg[:, -1] *= 0.5
    nf, df, valid_mask = len(freqs_hz), (float(freqs_hz[1] - freqs_hz[0]) if len(freqs_hz) > 1 else 0.0), freqs_hz >= max(0.0, float(min_freq_hz))
    peak_freq, peak_amp = [0.0] * n_axes, [0.0] * n_axes
    if bool(np.any(valid_mask)):
        idx_start = int(np.argmax(valid_mask))
        for ax in range(n_axes):
            k = idx_start + int(np.argmax(amp_deg[ax, idx_start:]))
            pk_a = peak_amp[ax] = float(amp_deg[ax, k])
            if pk_a <= 1e-12: peak_freq[ax] = 0.0
            elif idx_start < k < nf - 1:
                y1, y3 = float(amp_deg[ax, k - 1]), float(amp_deg[ax, k + 1])
                den_p = y1 - 2.0 * pk_a + y3
                peak_freq[ax] = max(0.0, float(freqs_hz[k]) + (_clamp(0.5 * (y1 - y3) / den_p, -0.5, 0.5) if abs(den_p) > 1e-18 else 0.0) * df)
            else: peak_freq[ax] = float(freqs_hz[k])
    pwr = amp_deg * amp_deg
    tot_pwr = np.sum(pwr[:, valid_mask], axis=1) if bool(np.any(valid_mask)) else np.zeros(n_axes, dtype=np.float64)
    modal_mask = np.zeros(nf, dtype=bool)
    for fm in (fn1_hz, fn2_hz, fn3_hz):
        if fm and float(fm) > 0.0: modal_mask |= (freqs_hz >= 0.85 * float(fm)) & (freqs_hz <= 1.15 * float(fm))
    modal_mask &= valid_mask
    mod_pwr = np.sum(pwr[:, modal_mask], axis=1) if bool(np.any(modal_mask)) else np.zeros(n_axes, dtype=np.float64)
    modal_energy_pct = tuple(float(100.0 * mod_pwr[ax] / tot_pwr[ax]) if tot_pwr[ax] > 1e-24 else 0.0 for ax in range(n_axes))
    dom_ax = int(np.argmax(rms)) if n_axes > 0 else 0
    return _fft_dict(True, m, 1.0 / dt_u, tuple(float(x) for x in rms), tuple(peak_freq), tuple(peak_amp), modal_energy_pct, dom_ax, freqs_hz, amp_deg)

class RealtimeVibrationMonitor:
    """Bộ đệm vòng O(1) dựa trên collections.deque theo dõi phổ FFT & RMS dao động 6 trục trực tiếp."""
    __slots__ = ("maxlen", "_t", "_q_step", "_q_enc")
    def __init__(self, maxlen=512):
        n = self.maxlen = max(16, int(maxlen))
        self._t, self._q_step, self._q_enc = deque(maxlen=n), deque(maxlen=n), deque(maxlen=n)
    def __len__(self): return len(self._t)
    def clear(self):
        for dq in (self._t, self._q_step, self._q_enc): dq.clear()
    def push(self, t_s, q_step_deg, q_enc_deg):
        tf = float(t_s)
        if not math.isfinite(tf): return False
        if self._t and tf < self._t[-1] - 1e-6: self.clear()
        qs, qe = tuple(float(x) for x in q_step_deg), tuple(float(x) for x in q_enc_deg)
        if not qs or len(qs) != len(qe): return False
        for dq, val in ((self._t, tf), (self._q_step, qs), (self._q_enc, qe)): dq.append(val)
        return True
    def compute_fft(self, *, fn1_hz=DEFAULT_FN1_HZ, fn2_hz=DEFAULT_FN2_HZ, fn3_hz=DEFAULT_FN3_HZ, min_freq_hz=0.5):
        return compute_vibration_fft_rms(list(self._t), list(self._q_step), list(self._q_enc), fn1_hz=fn1_hz, fn2_hz=fn2_hz, fn3_hz=fn3_hz, min_freq_hz=min_freq_hz)
'''

_EXT_DONE = False
_EXT_LOCK = _allocate_lock()
__all__ = [
    "CMD_VIB_CONFIG", "CMD_VIB_DIAG", "RESP_VIB_DIAG", "VIB_CONFIG_PAYLOAD_SIZE", "VIB_DIAG_PAYLOAD_SIZE",
    "VIB_MODE_OFF", "VIB_MODE_ZV", "VIB_MODE_ZVD", "VIB_MODE_EI", "VIB_MODE_2MODE", "VIB_MODE_NOTCH", "DEFAULT_SHAPER_MODE", "VIB_MODE_NAMES",
    "VIB_FLAG_NOTCH", "VIB_FLAG_SHAPER", "VIB_FLAG_RES_GUARD", "VIB_FLAG_ADAPTIVE", "VIB_FLAG_COMPLIANCE", "VIB_FLAG_LUGRE_FRIC", "VIB_FLAG_EKF_VEL", "VIB_FLAGS_DEFAULT", "VIB_FLAGS_V505_FULL",
    "V505_ALPHA_COMP", "V505_K_J_INV_RAD_PER_NM", "V505_GRAV_COMP_LIMIT_DEG", "V505_LUGRE_TAU_C", "V505_LUGRE_TAU_S", "V505_LUGRE_VS", "V505_LUGRE_BV", "V505_LUGRE_VEPS", "V505_LUGRE_CAP", "V505_LUGRE_LPF_ALPHA", "V508_LUGRE_VEPS_SCALE", "V509_LUGRE_KEP", "V505_EKF_ALPHA_BETA",
    "DEFAULT_FN1_HZ", "DEFAULT_ZETA1", "DEFAULT_FN2_HZ", "DEFAULT_ZETA2", "DEFAULT_FN3_HZ", "DEFAULT_F_J3_LOCAL_HZ", "DEFAULT_FBASE_HZ", "DEFAULT_NOTCH_Q", "GEAR_RATIOS",
    "MODAL_SURROGATE_C1", "MODAL_SURROGATE_C2", "CAMPBELL_SAFE_SPEED_RANGES", "CAMPBELL_AVOID_BANDS",
    "pack_vib_config_payload", "parse_vib_config_payload", "pack_vib_diag_payload", "parse_vib_diag_payload",
    "design_zv", "design_zvd", "design_ei", "design_two_hump_ei", "design_two_mode_zvd", "design_zss_discrete", "design_shaper",
    "residual_vibration_pct", "compute_sensitivity_curve", "estimate_pose_modal_freqs",
    "BiquadNotchFilter", "AdaptiveNotchCascade", "shape_joint_trajectory", "analyze_velocity_resonance", "compute_vibration_fft_rms", "RealtimeVibrationMonitor",
]

def __getattr__(name):
    if name in _V505_SSOT_KEYS:
        with _EXT_LOCK:
            if name not in globals():
                _load_v505_ssot()
        return globals()[name]
    global _EXT_DONE
    if not _EXT_DONE:
        with _EXT_LOCK:
            if not _EXT_DONE:
                tmp = dict(globals())
                exec(compile(_EXT_SRC, __file__, "exec"), tmp)
                globals().update(tmp)
                _EXT_DONE = True
    if name in globals(): return globals()[name]
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

def __dir__():
    return sorted(set(globals().keys()) | set(__all__))
