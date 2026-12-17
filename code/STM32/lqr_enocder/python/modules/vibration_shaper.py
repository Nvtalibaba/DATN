# -*- coding: utf-8 -*-
"""Module Chống Rung Công Nghiệp 6-DOF STM32H723 (Đồng bộ thông số thực tế PA7 · thong_so_nhung_stm32.json).

Bao gồm:
- Khóa giao thức 0x32 / 0x33 / 0xB3 & bộ Preset PA7 đã kiểm chứng (12.252 / 14.539 / 25.79 / 16.60 Hz)
- Input Shaper (ZV, ZVD, EI 5%, 2H-EI, 2-Mode ZVD, ZSS rời rạc + fallback lưới thô AUD-101/113)
- Ước lượng tần số riêng theo tư thế (10-Basis Surrogate từ thong_so_nhung_stm32.json)
- Bộ lọc Biquad Notch RBJ Unity-DC DF2T, AdaptiveNotchCascade & Regalia-Nehorai Tracker
- Định hình quỹ đạo cách ly pha 0 trôi điểm cuối (shape_joint_trajectory)
- Cảnh báo dải tốc độ cộng hưởng Campbell J1/J2/J3 (Stick-Slip 'ặc ạc', KTE 2x/4x, f0_J1 200x) & điều tốc
- Phân tích phổ FFT Hann & RMS thời gian thực (RealtimeVibrationMonitor)

Khởi động lạnh < 5 ms (chỉ nạp math, _struct, _collections ở top-level; lazy-import numpy).
"""

import math
from _collections import deque
from _struct import Struct as _Struct

# ============================================================================
# 1. KHÓA GIAO THỨC NHỊ PHÂN CHỐNG RUNG (ĐỒNG BỘ 1:1 VỚI @FwDev & @Req PA7)
# ============================================================================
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

VIB_MODE_LABELS = [
    (0, "0: Tắt"),
    (1, "1: ZV (2 xung)"),
    (2, "2: ZVD (3 xung)"),
    (3, "3: EI (±28%)"),
    (4, "4: 2-Mode ZVD (9 xung)"),
    (5, "5: Biquad Notch"),
]
VIB_MODE_NAMES = {
    0: "Tắt",
    1: "ZV",
    2: "ZVD",
    3: "EI",
    4: "2-Mode ZVD",
    5: "Biquad Notch",
}

VIB_FLAG_NOTCH = 0x01
VIB_FLAG_SHAPER = 0x02
VIB_FLAG_RES_GUARD = 0x04
VIB_FLAG_ADAPTIVE = 0x08
VIB_FLAGS_DEFAULT = 0x07

DEFAULT_FN1_HZ = 12.252
DEFAULT_ZETA1 = 0.035
DEFAULT_FN2_HZ = 14.539
DEFAULT_ZETA2 = 0.035
DEFAULT_FN3_HZ = 25.79
DEFAULT_F_J3_LOCAL_HZ = 16.60
DEFAULT_FBASE_HZ = 18.60
DEFAULT_NOTCH_Q = 4.5

GEAR_RATIOS = (18.0, 70.0, 100.0, 33.0, 21.0, 1.0)
_VIB_CONFIG_STRUCT = _Struct("<BBH4f")
_VIB_DIAG_STRUCT = _Struct("<BBHI6f6f")

_MODE_STR_MAP = {
    "0": 0, "off": 0, "none": 0, "bypass": 0, "tat": 0, "tắt": 0,
    "1": 1, "zv": 1, "2": 2, "zvd": 2, "3": 3, "ei": 3, "1h_ei": 3,
    "4": 4, "2mode": 4, "2-mode": 4, "2_mode": 4, "two_mode": 4,
    "two_mode_zvd": 4, "2mode_zvd": 4, "2-mode zvd": 4,
    "5": 5, "notch": 5, "biquad": 5, "biquad notch": 5,
}

# ============================================================================
# 2. PRESET PA7, 10-BASIS MODAL SURROGATE & DẢI TRÁNH CAMPBELL THỰC NGHIỆM
# ============================================================================
VIBRATION_PRESETS = {
    "PA7 Chuẩn (EI 5% + Notch · 12.25/14.54 Hz)": {
        "shaper_mode": VIB_MODE_EI, "flags": 0x07,
        "fn1_hz": 12.252, "zeta1": 0.035, "fn2_hz": 14.539, "zeta2": 0.035, "notch_q": 4.5,
        "desc": "PA7 mặc định: EI 5% (±28%) + Biquad Notch khử Mode 1 (12.25 Hz) & Mode 2 (14.54 Hz)",
    },
    "Khử lắc K1 (ZVD Mode 1 · 12.25 Hz)": {
        "shaper_mode": VIB_MODE_ZVD, "flags": 0x07,
        "fn1_hz": 12.252, "zeta1": 0.035, "fn2_hz": 14.539, "zeta2": 0.035, "notch_q": 4.5,
        "desc": "Triệt dao động lắc ngang khớp đế K1 theo Mode 1 thực tế (12.252 Hz)",
    },
    "Khử ạc ạc K2-K3 (2-Mode ZVD · 12.25 + 14.54 Hz)": {
        "shaper_mode": VIB_MODE_2MODE, "flags": 0x07,
        "fn1_hz": 12.252, "zeta1": 0.035, "fn2_hz": 14.539, "zeta2": 0.035, "notch_q": 4.5,
        "desc": "Triệt đồng thời Mode 1 (12.25 Hz) & Mode 2 (14.54 Hz) khử kêu ạc ạc K2-K3",
    },
    "Cục bộ Harmonic K3 (ZVD 16.60 Hz)": {
        "shaper_mode": VIB_MODE_ZVD, "flags": 0x07,
        "fn1_hz": 16.60, "zeta1": 0.035, "fn2_hz": 25.79, "zeta2": 0.040, "notch_q": 5.0,
        "desc": "Khử cộng hưởng cục bộ Harmonic K3 (16.60 Hz) & Mode 3 (25.79 Hz)",
    },
    "Tắt chống rung": {
        "shaper_mode": VIB_MODE_OFF, "flags": 0x00,
        "fn1_hz": 12.252, "zeta1": 0.035, "fn2_hz": 14.539, "zeta2": 0.035, "notch_q": 4.5,
        "desc": "Tắt toàn bộ Input Shaper & Notch",
    },
}

# 10-Basis Surrogate (thong_so_nhung_stm32.json):
# [1, cos(q2), sin(q2), cos(q3), sin(q3), cos(q2+q3), sin(q2+q3), cos^2(q2), cos^2(q3), cos(q2)*cos(q3)]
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
    try:
        fv = float(v)
    except (TypeError, ValueError):
        return float(default)
    return float(default) if not math.isfinite(fv) else _clamp(fv, lo, hi)


def _normalize_mode(mode):
    if isinstance(mode, bool):
        return DEFAULT_SHAPER_MODE if mode else 0
    if isinstance(mode, int):
        return int(_clamp(mode, 0, 5))
    if isinstance(mode, float):
        return 0 if not math.isfinite(mode) else int(_clamp(int(round(mode)), 0, 5))
    if isinstance(mode, str):
        k = mode.strip().lower()
        if k in _MODE_STR_MAP:
            return _MODE_STR_MAP[k]
        if ":" in k:
            head = k.split(":", 1)[0].strip()
            if head in _MODE_STR_MAP:
                return _MODE_STR_MAP[head]
        for tok, val in (
            ("2-mode", 4), ("2mode", 4), ("two", 4), ("notch", 5), ("biquad", 5),
            ("zvd", 2), ("ei", 3), ("zv", 1), ("tắt", 0), ("tat", 0), ("off", 0),
        ):
            if tok in k:
                return val
    return DEFAULT_SHAPER_MODE


def _clamp_proto_fn(fn_hz, default_fn):
    try:
        fv = float(fn_hz)
    except (TypeError, ValueError):
        return float(default_fn)
    if not math.isfinite(fv):
        return float(default_fn)
    return 0.0 if fv <= 0.0 else _clamp(fv, 1.5, 250.0)


def _unwrap_proto(payload, cmd_id, pay_len, label):
    mv = memoryview(payload)
    if len(mv) == pay_len + 8 and mv[0] == 0xA5 and mv[1] == 0x5A:
        if mv[2] != cmd_id or (mv[4] | (mv[5] << 8)) != pay_len:
            raise ValueError(f"Khung {label} không hợp lệ")
        from binascii import crc_hqx
        if crc_hqx(mv[2 : 6 + pay_len], 0xFFFF) != (mv[6 + pay_len] | (mv[7 + pay_len] << 8)):
            raise ValueError(f"{label} sai CRC16")
        mv = mv[6 : 6 + pay_len]
    if len(mv) != pay_len:
        raise ValueError(f"{label} yêu cầu {pay_len}B, nhận {len(mv)}B")
    return mv


# ============================================================================
# 3. ĐÓNG GÓI / GIẢI MÃ PAYLOAD GIAO THỨC 0x32 / 0x33 / 0xB3 (LUÔN NẠP SẴN)
# ============================================================================
def pack_vib_config_payload(
    shaper_mode=DEFAULT_SHAPER_MODE, flags=VIB_FLAGS_DEFAULT, reserved=0,
    fn1_hz=DEFAULT_FN1_HZ, zeta1=DEFAULT_ZETA1, fn2_hz=DEFAULT_FN2_HZ, zeta2=DEFAULT_ZETA2,
):
    """Đóng gói payload 20B cho CMD_VIB_CONFIG (0x32): <BBH4f, mặc định PA7 EI 5% + Notch."""
    m = _normalize_mode(shaper_mode)
    try:
        fl = int(_clamp(int(flags), 0, 255))
    except (TypeError, ValueError):
        fl = VIB_FLAGS_DEFAULT
    try:
        rs = int(_clamp(int(reserved), 0, 65535))
    except (TypeError, ValueError):
        rs = 0
    return _VIB_CONFIG_STRUCT.pack(
        m, fl, rs,
        _clamp_proto_fn(fn1_hz, DEFAULT_FN1_HZ),
        _clamp_finite(zeta1, 0.0, 0.85, DEFAULT_ZETA1),
        _clamp_proto_fn(fn2_hz, DEFAULT_FN2_HZ),
        _clamp_finite(zeta2, 0.0, 0.85, DEFAULT_ZETA2),
    )


def parse_vib_config_payload(payload):
    """Giải mã payload 20B (hoặc khung đầy đủ 28B) của CMD_VIB_CONFIG (0x32)."""
    u = _VIB_CONFIG_STRUCT.unpack_from(_unwrap_proto(payload, CMD_VIB_CONFIG, 20, "CMD_VIB_CONFIG"), 0)
    sm = int(u[0])
    return {
        "shaper_mode": sm, "mode": sm, "flags": int(u[1]), "reserved": int(u[2]),
        "fn1_hz": float(u[3]), "zeta1": float(u[4]), "fn2_hz": float(u[5]), "zeta2": float(u[6]),
    }


def pack_vib_diag_payload(
    shaper_mode=0, flags=0, reserved=1000, sample_count=0,
    vib_rms_deg=(0.0,) * 6, peak_freq_hz=(0.0,) * 6,
):
    """Đóng gói payload 56B cho RESP_VIB_DIAG (0xB3): <BBHI6f6f."""
    v6 = tuple(float(x) if math.isfinite(float(x)) else 0.0 for x in list(vib_rms_deg)[:6])
    p6 = tuple(float(x) if math.isfinite(float(x)) else 0.0 for x in list(peak_freq_hz)[:6])
    if len(v6) != 6 or len(p6) != 6:
        raise ValueError("vib_rms_deg và peak_freq_hz phải đủ 6 trục")
    return _VIB_DIAG_STRUCT.pack(
        int(_clamp(int(shaper_mode), 0, 255)),
        int(_clamp(int(flags), 0, 255)),
        int(_clamp(int(reserved), 0, 65535)),
        int(sample_count) & 0xFFFFFFFF,
        *v6, *p6,
    )


def parse_vib_diag_payload(payload):
    """Giải mã payload 56B (hoặc tự bóc 8B header/CRC nếu truyền khung 64B) của RESP_VIB_DIAG (0xB3)."""
    u = _VIB_DIAG_STRUCT.unpack_from(_unwrap_proto(payload, RESP_VIB_DIAG, 56, "RESP_VIB_DIAG"), 0)
    sm, fl, res, sc = int(u[0]), int(u[1]), int(u[2]), int(u[3])
    return {
        "shaper_mode": sm, "mode": sm, "flags": fl, "reserved": res,
        "res_guard_scale_permille": res, "sample_count": sc,
        "vib_rms_deg": tuple(float(x) for x in u[4:10]),
        "peak_freq_hz": tuple(float(x) for x in u[10:16]),
    }


# ============================================================================
# 4..9. BIÊN DỊCH TRÌ HOÃN PEP 562 (TƯƠNG TỰ protocol.py -> COLD IMPORT < 5 MS)
# ============================================================================
_EXT_SRC = r'''
# --- 4. Toán học Input Shaper (Liên tục + ZSS Rời rạc + Fallback AUD-101/113) ---
def _check_fn_zeta(fn, zeta):
    fn_f = float(fn)
    zt_f = float(zeta)
    if not math.isfinite(fn_f) or fn_f <= 0.0:
        raise ValueError(f"Tần số tự nhiên fn phải dương hữu hạn, nhận {fn!r}")
    if not math.isfinite(zt_f) or not (0.0 <= zt_f < 1.0):
        raise ValueError(f"Hệ số cản zeta phải nằm trong [0.0, 1.0), nhận {zeta!r}")
    fn_c = _clamp(fn_f, 0.5, 500.0)
    zt_c = _clamp(zt_f, 0.0, 0.85)
    root = math.sqrt(max(1.0 - zt_c * zt_c, 1e-12))
    wn = 2.0 * math.pi * fn_c
    return fn_c, zt_c, root, wn, wn * root


def design_zv(fn, zeta=DEFAULT_ZETA1):
    """Thiết kế Input Shaper ZV (Zero Vibration, 2 xung): sum(A) == 1, A >= 0."""
    np = _gnp()
    _, zt_c, root, _, wd = _check_fn_zeta(fn, zeta)
    K = math.exp(-zt_c * math.pi / root)
    denom = 1.0 + K
    return (
        np.array([1.0 / denom, K / denom], dtype=np.float64),
        np.array([0.0, math.pi / wd], dtype=np.float64),
    )


def design_zvd(fn, zeta=DEFAULT_ZETA1):
    """Thiết kế Input Shaper ZVD (Zero Vibration & Derivative, 3 xung): sum(A) == 1, A >= 0."""
    np = _gnp()
    _, zt_c, root, _, wd = _check_fn_zeta(fn, zeta)
    K = math.exp(-zt_c * math.pi / root)
    denom = (1.0 + K) * (1.0 + K)
    half_td = math.pi / wd
    return (
        np.array([1.0 / denom, (2.0 * K) / denom, (K * K) / denom], dtype=np.float64),
        np.array([0.0, half_td, 2.0 * half_td], dtype=np.float64),
    )


def design_ei(fn, zeta=DEFAULT_ZETA1, v_tol=0.05):
    """Thiết kế Input Shaper 1-Hump EI (Extra-Insensitive, 3 xung) nghiệm đóng."""
    np = _gnp()
    _, zt_c, root, _, wd = _check_fn_zeta(fn, zeta)
    v_f = _clamp_finite(v_tol, 0.005, 0.25, 0.05)
    K = math.exp(-zt_c * math.pi / root)
    v_eff = _clamp(v_f * 0.96, 0.005, 0.20)
    v_eff = min(v_eff, 0.95 * (2.0 * K * K) / (1.0 + K * K))
    denom = K * ((1.0 + K) ** 2)
    A1 = (K + v_eff) / denom
    A3 = (K * K) * A1
    A = np.array([A1, 1.0 - A1 - A3, A3], dtype=np.float64)
    A /= float(np.sum(A))
    half_td = math.pi / wd
    return A, np.array([0.0, half_td, 2.0 * half_td], dtype=np.float64)


def design_two_hump_ei(fn, zeta=DEFAULT_ZETA1, v_tol=0.05):
    """Thiết kế Input Shaper 2-Hump EI (Singhose et al. 1997, 4 xung)."""
    np = _gnp()
    _, zt_c, root, _, wd = _check_fn_zeta(fn, zeta)
    v = _clamp_finite(v_tol, 0.005, 0.20, 0.05)
    v2 = v * v
    X = (v2 * (math.sqrt(max(1.0 - v2, 1e-12)) + 1.0)) ** (1.0 / 3.0)
    a1_0 = _clamp((3.0 * X * X + 2.0 * X + 3.0 * v2) / max(16.0 * X, 1e-12), 0.05, 0.249)
    a2_0 = 0.5 - a1_0
    half_td = math.pi / wd
    K = math.exp(-zt_c * math.pi / root)
    A = np.array([a1_0, a2_0 * K, a2_0 * (K * K), a1_0 * (K * K * K)], dtype=np.float64)
    A /= float(np.sum(A))
    return A, np.array([0.0, half_td, 2.0 * half_td, 3.0 * half_td], dtype=np.float64)


def design_two_mode_zvd(fn1, zeta1, fn2, zeta2):
    """Thiết kế Input Shaper 2-Mode ZVD (tích chập 9 xung chính xác, sắp xếp & gộp)."""
    np = _gnp()
    A1, t1 = design_zvd(fn1, zeta1)
    if fn2 is None or float(fn2) <= 0.0:
        return A1, t1
    A2, t2 = design_zvd(fn2, zeta2)
    pairs = sorted(
        (float(t1[i] + t2[j]), float(A1[i] * A2[j]))
        for i in range(len(A1)) for j in range(len(A2))
    )
    out_t, out_a = [], []
    for tk, ak in pairs:
        if out_t and abs(tk - out_t[-1]) <= 1e-9:
            out_a[-1] += ak
        else:
            out_t.append(tk)
            out_a.append(ak)
    A_arr = np.asarray(out_a, dtype=np.float64)
    A_arr /= float(np.sum(A_arr))
    t_arr = np.asarray(out_t, dtype=np.float64)
    t_arr -= t_arr[0]
    return A_arr, t_arr


def _convolve_discrete_pairs(a1, idx1, a2, idx2):
    acc = {}
    for ai, di in zip(a1, idx1):
        for aj, dj in zip(a2, idx2):
            k = di + dj
            acc[k] = acc.get(k, 0.0) + ai * aj
    keys = sorted(k for k, v in acc.items() if abs(v) > 1e-15)
    if not keys:
        return [1.0], [0]
    k0 = keys[0]
    idxs = [k - k0 for k in keys]
    amps = [acc[k] for k in keys]
    s = sum(amps)
    if s > 1e-15:
        amps = [v / s for v in amps]
    return amps, idxs


def _zss_single_zv_discrete(fn, zeta, dt):
    """ZSS-ZV chính xác trên lưới nguyên dt (theta < pi/2) + z-plane quadratic notch (AUD-101/113)."""
    fn_c, zt_c, _, wn, wd = _check_fn_zeta(fn, zeta)
    dt_f = float(dt)
    if not math.isfinite(dt_f) or dt_f <= 0.0:
        raise ValueError(f"dt phải dương hữu hạn, nhận {dt!r}")
    theta = wd * dt_f
    if theta < 0.5 * math.pi:
        theta_c = max(theta, 1e-6)
        m = max(1, int(math.floor(math.pi / theta_c)))
        beta1 = max(0.0, math.pi - m * theta_c)
        beta2 = max(0.0, (m + 1) * theta_c - math.pi)
        r1 = math.exp(-zt_c * wn * dt_f)
        rm = math.exp(-zt_c * wn * dt_f * m)
        w0 = math.sin(theta_c)
        wm = rm * math.sin(beta2)
        wm1 = (rm * r1) * math.sin(beta1)
        w_sum = w0 + wm + wm1
        amps, idxs = [], []
        for idx_k, w_k in ((0, w0 / w_sum), (m, wm / w_sum), (m + 1, wm1 / w_sum)):
            if w_k > 1e-15:
                idxs.append(idx_k)
                amps.append(w_k)
        s = sum(amps)
        return [v / s for v in amps], idxs

    # Fallback lưới thô (AUD-101/113): đa thức notch bậc 2 trên mặt phẳng z với trọng số >= 0
    for st in (1, 2, 3, 4):
        if math.cos(st * theta) <= 0.0:
            rs = math.exp(-zt_c * wn * dt_f * float(st))
            p0 = 1.0
            p1 = max(0.0, -2.0 * rs * math.cos(st * theta))
            p2 = rs * rs
            ps = p0 + p1 + p2
            return [p0 / ps, p1 / ps, p2 / ps], [0, st, 2 * st]

    # Alias cực hạn (theta ~ 2*k*pi): trung bình boxcar không âm
    k_box = max(4, min(16, int(math.ceil(0.5 / max(fn_c * dt_f, 1e-4)))))
    return [1.0 / float(k_box)] * k_box, list(range(k_box))


def design_zss_discrete(mode, fn1, zeta1, fn2, zeta2, dt, v_tol=0.05):
    """Thiết kế Input Shaper ZSS rời rạc trên lưới nguyên dt -> (amplitudes, times_s, delays_idx)."""
    np = _gnp()
    dt_f = float(dt)
    if not math.isfinite(dt_f) or dt_f <= 0.0:
        raise ValueError(f"dt phải dương hữu hạn, nhận {dt!r}")

    mode_str = mode.strip().lower() if isinstance(mode, str) else ""
    if mode_str in ("two_hump_ei", "2h_ei", "zss_two_hump_ei", "zss_2h_ei"):
        fn_c, zt_c, _, _, _ = _check_fn_zeta(fn1, zeta1)
        v_c = _clamp_finite(v_tol, 0.005, 0.20, 0.05) * 0.94
        d2 = _clamp((2.0 / math.pi) * ((2.59807621 * v_c) ** (1.0 / 3.0)), 0.05, 0.42)
        a_lo, i_lo = _zss_single_zv_discrete(max(1.0, fn_c * (1.0 - d2)), zt_c, dt_f)
        a_md, i_md = _zss_single_zv_discrete(fn_c, zt_c, dt_f)
        a_hi, i_hi = _zss_single_zv_discrete(min(450.0, fn_c * (1.0 + d2)), zt_c, dt_f)
        a12, i12 = _convolve_discrete_pairs(a_lo, i_lo, a_md, i_md)
        amps, idxs = _convolve_discrete_pairs(a12, i12, a_hi, i_hi)
    else:
        mode_i = _normalize_mode(mode)
        if mode_i in (VIB_MODE_OFF, VIB_MODE_NOTCH):
            amps, idxs = [1.0], [0]
        elif mode_i == VIB_MODE_ZV:
            amps, idxs = _zss_single_zv_discrete(fn1, zeta1, dt_f)
        elif mode_i == VIB_MODE_ZVD:
            a1, i1 = _zss_single_zv_discrete(fn1, zeta1, dt_f)
            amps, idxs = _convolve_discrete_pairs(a1, i1, a1, i1)
        elif mode_i == VIB_MODE_EI:
            fn_c, zt_c, _, _, _ = _check_fn_zeta(fn1, zeta1)
            v_c = _clamp(_clamp_finite(v_tol, 0.005, 0.25, 0.05) * 0.96, 0.005, 0.20)
            d1 = _clamp((2.0 / math.pi) * math.sqrt(v_c), 0.03, 0.32)
            a_lo, i_lo = _zss_single_zv_discrete(max(1.0, fn_c * (1.0 - d1)), zt_c, dt_f)
            a_hi, i_hi = _zss_single_zv_discrete(min(450.0, fn_c * (1.0 + d1)), zt_c, dt_f)
            amps, idxs = _convolve_discrete_pairs(a_lo, i_lo, a_hi, i_hi)
        elif mode_i == VIB_MODE_2MODE:
            a1_zv, i1_zv = _zss_single_zv_discrete(fn1, zeta1, dt_f)
            a1, i1 = _convolve_discrete_pairs(a1_zv, i1_zv, a1_zv, i1_zv)
            if fn2 is not None and float(fn2) > 0.0:
                a2_zv, i2_zv = _zss_single_zv_discrete(fn2, zeta2, dt_f)
                a2, i2 = _convolve_discrete_pairs(a2_zv, i2_zv, a2_zv, i2_zv)
                amps, idxs = _convolve_discrete_pairs(a1, i1, a2, i2)
            else:
                amps, idxs = a1, i1
        else:
            amps, idxs = [1.0], [0]

    A_arr = np.asarray(amps, dtype=np.float64)
    A_arr /= float(np.sum(A_arr))
    idx_arr = np.asarray(idxs, dtype=np.int64)
    return A_arr, idx_arr.astype(np.float64) * dt_f, idx_arr


def residual_vibration_pct(amplitudes, times_s, f_hz, zeta=DEFAULT_ZETA1):
    """Phần trăm biên độ dao động dư V(f, zeta) (%) theo Singer & Seering (1990)."""
    f_val = float(f_hz)
    if not math.isfinite(f_val) or f_val <= 0.0:
        return 0.0
    n = len(amplitudes)
    if n == 0 or len(times_s) != n:
        return 0.0
    zt_c = _clamp_finite(zeta, 0.0, 0.95, DEFAULT_ZETA1)
    wn = 2.0 * math.pi * f_val
    wd = wn * math.sqrt(max(1.0 - zt_c * zt_c, 1e-12))
    t_list = [float(x) for x in times_s]
    t_end = max(t_list)
    c_sum = s_sum = 0.0
    for ak, tk in zip(amplitudes, t_list):
        w = float(ak) * math.exp(-zt_c * wn * (t_end - tk))
        ang = wd * tk
        c_sum += w * math.cos(ang)
        s_sum += w * math.sin(ang)
    return 100.0 * math.hypot(c_sum, s_sum)


def compute_sensitivity_curve(
    amplitudes, times_s, f_min=1.0, f_max=32.0, zeta=DEFAULT_ZETA1, n_pts=220,
):
    """Tính đường cong độ nhạy dao động dư V(f) (%) trên dải tần [f_min, f_max]."""
    np = _gnp()
    n_p = max(8, int(n_pts))
    f_lo = max(0.1, float(f_min))
    f_hi = max(f_lo + 0.1, float(f_max))
    zt_c = _clamp_finite(zeta, 0.0, 0.95, DEFAULT_ZETA1)
    sq = math.sqrt(max(1.0 - zt_c * zt_c, 1e-12))
    A = np.asarray(amplitudes, dtype=np.float64).ravel()
    t = np.asarray(times_s, dtype=np.float64).ravel()
    freqs = np.linspace(f_lo, f_hi, n_p, dtype=np.float64)
    if len(A) == 0 or len(t) != len(A):
        zeros = np.zeros(n_p, dtype=np.float64)
        return {"freqs_hz": freqs, "residual_pct": zeros, "vib_pct": zeros, "zeta": zt_c, "min_pct": 0.0, "max_pct": 0.0, "below_5pct_frac": 1.0}
    wn = (2.0 * math.pi) * freqs[:, None]
    wd = wn * sq
    w_eff = np.exp(-zt_c * wn * (float(np.max(t)) - t[None, :])) * A[None, :]
    ang = wd * t[None, :]
    vib_pct = 100.0 * np.hypot(np.sum(w_eff * np.cos(ang), axis=1), np.sum(w_eff * np.sin(ang), axis=1))
    return {
        "freqs_hz": freqs,
        "residual_pct": vib_pct,
        "vib_pct": vib_pct,
        "zeta": zt_c,
        "min_pct": float(np.min(vib_pct)),
        "max_pct": float(np.max(vib_pct)),
        "below_5pct_frac": float(np.mean(vib_pct <= 5.0)),
    }


def design_shaper(
    mode=DEFAULT_SHAPER_MODE, fn1_hz=DEFAULT_FN1_HZ, zeta1=DEFAULT_ZETA1,
    fn2_hz=DEFAULT_FN2_HZ, zeta2=DEFAULT_ZETA2,
    *, dt=None, use_zss=True, v_tol=0.05,
):
    """Thiết kế tổng hợp Input Shaper, trả về dict thông số xung, trễ nhóm, mu2 và độ nhạy."""
    np = _gnp()
    mode_str = mode.strip().lower() if isinstance(mode, str) else ""
    is_2h_ei = mode_str in ("two_hump_ei", "2h_ei", "zss_two_hump_ei", "zss_2h_ei")
    mode_i = VIB_MODE_EI if is_2h_ei else _normalize_mode(mode)
    mode_name = "2H-EI" if is_2h_ei else VIB_MODE_NAMES.get(mode_i, f"Mode {mode_i}")

    delays_idx = None
    if dt is not None and use_zss:
        A, t, delays_idx = design_zss_discrete(
            "two_hump_ei" if is_2h_ei else mode_i, fn1_hz, zeta1, fn2_hz, zeta2, dt, v_tol=v_tol,
        )
    else:
        if is_2h_ei:
            A, t = design_two_hump_ei(fn1_hz, zeta1, v_tol=v_tol)
        elif mode_i == VIB_MODE_ZV:
            A, t = design_zv(fn1_hz, zeta1)
        elif mode_i == VIB_MODE_ZVD:
            A, t = design_zvd(fn1_hz, zeta1)
        elif mode_i == VIB_MODE_EI:
            A, t = design_ei(fn1_hz, zeta1, v_tol=v_tol)
        elif mode_i == VIB_MODE_2MODE:
            A, t = design_two_mode_zvd(fn1_hz, zeta1, fn2_hz, zeta2)
        else:
            A = np.array([1.0], dtype=np.float64)
            t = np.array([0.0], dtype=np.float64)
        if dt is not None:
            dt_f = float(dt)
            if not math.isfinite(dt_f) or dt_f <= 0.0:
                raise ValueError(f"dt phải dương hữu hạn, nhận {dt!r}")
            acc = {}
            for ak, tk in zip(A, t):
                ik = int(math.floor(float(tk) / dt_f + 0.5))
                acc[ik] = acc.get(ik, 0.0) + float(ak)
            keys = sorted(acc)
            delays_idx = np.asarray([k - keys[0] for k in keys], dtype=np.int64)
            A = np.asarray([acc[k] for k in keys], dtype=np.float64)
            A /= float(np.sum(A))
            t = delays_idx.astype(np.float64) * dt_f

    group_delay_s = float(np.sum(A * t)) if len(t) else 0.0
    return {
        "mode": mode_i,
        "mode_name": mode_name,
        "amplitudes": A,
        "times_s": t,
        "delays_idx": delays_idx,
        "duration_s": float(t[-1]) if len(t) else 0.0,
        "group_delay_s": group_delay_s,
        "mu2_s2": float(np.sum(A * ((t - group_delay_s) ** 2))) if len(t) else 0.0,
        "l1_norm": float(np.sum(np.abs(A))) if len(A) else 0.0,
        "sensitivity_at_fn1_pct": residual_vibration_pct(A, t, fn1_hz, zeta1) if (fn1_hz and float(fn1_hz) > 0.0) else 0.0,
        "sensitivity_at_fn2_pct": residual_vibration_pct(A, t, fn2_hz, zeta2) if (fn2_hz and float(fn2_hz) > 0.0) else 0.0,
    }


# --- 5. Bộ ước lượng tần số riêng theo tư thế (10-Basis Surrogate · thong_so_nhung_stm32.json) ---
def estimate_pose_modal_freqs(q_deg, payload_kg=0.0, d6_mm=258.6148, temp_c=25.0):
    """Dự báo nhanh (f1_hz, f2_hz) theo tư thế khớp (q2, q3) dùng 10-basis surrogate chuẩn thực nghiệm."""
    q2 = math.radians(float(q_deg[1]))
    q3 = math.radians(float(q_deg[2]))
    c2, s2 = math.cos(q2), math.sin(q2)
    c3, s3 = math.cos(q3), math.sin(q3)
    c23, s23 = math.cos(q2 + q3), math.sin(q2 + q3)
    basis = (1.0, c2, s2, c3, s3, c23, s23, c2 * c2, c3 * c3, c2 * c3)
    f1 = sum(c * b for c, b in zip(MODAL_SURROGATE_C1, basis))
    f2 = sum(c * b for c, b in zip(MODAL_SURROGATE_C2, basis))

    # Hiệu chỉnh vật lý tùy chọn khi tải trọng / d6 / nhiệt độ lệch khỏi chuẩn (0 kg, 258.6148 mm, 25°C)
    mL = _clamp_finite(payload_kg, 0.0, 4.5, 0.0)
    d6_clamped = _clamp_finite(d6_mm, 80.0, 360.0, 258.6148)
    delta_t = _clamp_finite(float(temp_c) - 25.0, -15.0, 75.0, 0.0)
    scale = 1.0
    if mL > 0.0:
        scale /= math.sqrt(1.0 + 0.18 * mL)
    if abs(d6_clamped - 258.6148) > 1e-6:
        delta_d6_m = (d6_clamped - 258.6148) * 0.001
        scale /= math.sqrt(_clamp(1.0 + (0.34 + 0.16 * mL) * delta_d6_m, 0.72, 1.35))
    if abs(delta_t) > 1e-6:
        scale *= math.sqrt(_clamp(1.0 - 0.0011 * delta_t, 0.80, 1.05))
    f1 = _clamp(f1 * scale, 3.2, 45.0)
    f2 = _clamp(f2 * scale, f1 + 0.8, 70.0)
    return (f1, f2)


# --- 6. Bộ lọc Biquad Notch RBJ Unity-DC DF2T & Adaptive Regalia-Nehorai Tracker ---
class BiquadNotchFilter:
    """Bộ lọc chắn dải Biquad Notch chuẩn RBJ (DC gain == 1.0, H(f0) == 0, DF2T bumpless)."""

    __slots__ = (
        "f0_hz", "fs_hz", "q", "bypass",
        "b0", "b1", "b2", "a1", "a2",
        "z1", "z2", "_z1_vec", "_z2_vec",
    )

    def __init__(self, f0_hz, fs_hz, q=DEFAULT_NOTCH_Q):
        self.f0_hz = 0.0
        self.fs_hz = 1000.0
        self.q = DEFAULT_NOTCH_Q
        self.bypass = False
        self.b0, self.b1, self.b2, self.a1, self.a2 = 1.0, 0.0, 0.0, 0.0, 0.0
        self.z1 = self.z2 = 0.0
        self._z1_vec = self._z2_vec = None
        self.update_params(f0_hz, fs_hz, q)
        self.reset(0.0)

    def update_params(self, f0_hz, fs_hz=None, q=None, *, bumpless_x=None):
        fs_val = self.fs_hz if fs_hz is None else float(fs_hz)
        if not math.isfinite(fs_val) or fs_val <= 0.0:
            raise ValueError(f"fs_hz phải dương hữu hạn, nhận {fs_hz!r}")
        q_val = self.q if q is None else _clamp_finite(q, 0.25, 60.0, DEFAULT_NOTCH_Q)
        f0_val = float(f0_hz) if f0_hz is not None else 0.0
        self.fs_hz, self.q = fs_val, q_val
        if not math.isfinite(f0_val) or f0_val <= 0.0 or f0_val >= 0.495 * fs_val:
            self.f0_hz = max(0.0, f0_val) if math.isfinite(f0_val) else 0.0
            self.bypass = True
            self.b0, self.b1, self.b2, self.a1, self.a2 = 1.0, 0.0, 0.0, 0.0, 0.0
        else:
            self.f0_hz = f0_val
            self.bypass = False
            w0 = 2.0 * math.pi * f0_val / fs_val
            alpha = math.sin(w0) / (2.0 * q_val)
            inv_a0 = 1.0 / (1.0 + alpha)
            self.b0 = self.b2 = inv_a0
            self.b1 = self.a1 = (-2.0 * math.cos(w0)) * inv_a0
            self.a2 = (1.0 - alpha) * inv_a0
        if bumpless_x is not None:
            self.reset(bumpless_x)

    def dc_gain(self):
        return (self.b0 + self.b1 + self.b2) / (1.0 + self.a1 + self.a2)

    def freq_response_db(self, f_hz):
        if self.bypass:
            return 0.0
        w = 2.0 * math.pi * float(f_hz) / self.fs_hz
        c1, s1 = math.cos(w), -math.sin(w)
        c2, s2 = math.cos(2.0 * w), -math.sin(2.0 * w)
        nr, ni = self.b0 + self.b1 * c1 + self.b2 * c2, self.b1 * s1 + self.b2 * s2
        dr, di = 1.0 + self.a1 * c1 + self.a2 * c2, self.a1 * s1 + self.a2 * s2
        return 20.0 * math.log10(max(math.hypot(nr, ni) / max(math.hypot(dr, di), 1e-30), 1e-15))

    def reset(self, x0=0.0):
        """Khởi tạo trạng thái xác lập không xung nhảy: z2=(b2-a2)*x0, z1=(b1-a1)*x0+z2."""
        k2 = self.b2 - self.a2
        k1 = (self.b1 - self.a1) + k2
        if isinstance(x0, (int, float)):
            xf = float(x0)
            self.z1, self.z2 = k1 * xf, k2 * xf
            self._z1_vec = self._z2_vec = None
        else:
            xs = [float(v) for v in x0]
            self._z1_vec = [k1 * xf for xf in xs]
            self._z2_vec = [k2 * xf for xf in xs]
            self.z1 = self._z1_vec[0] if self._z1_vec else 0.0
            self.z2 = self._z2_vec[0] if self._z2_vec else 0.0

    def step(self, x):
        if isinstance(x, (int, float)):
            xf = float(x)
            if self.bypass:
                return xf
            y = self.b0 * xf + self.z1
            self.z1 = self.b1 * xf - self.a1 * y + self.z2
            self.z2 = self.b2 * xf - self.a2 * y
            return y
        xs = [float(v) for v in x]
        if self.bypass:
            return tuple(xs)
        if self._z1_vec is None or len(self._z1_vec) != len(xs):
            self.reset(xs)
        b0, b1, b2, a1, a2 = self.b0, self.b1, self.b2, self.a1, self.a2
        z1v, z2v = self._z1_vec, self._z2_vec
        out = [0.0] * len(xs)
        for i, xi in enumerate(xs):
            yi = b0 * xi + z1v[i]
            z1v[i] = b1 * xi - a1 * yi + z2v[i]
            z2v[i] = b2 * xi - a2 * yi
            out[i] = yi
        return tuple(out)

    def _recommended_tail_samples(self):
        if self.bypass or self.f0_hz <= 0.0:
            return 0
        t_settle = _clamp((2.0 * self.q) / (math.pi * self.f0_hz), 0.05, 0.50)
        return max(1, int(math.ceil(t_settle * self.fs_hz)))

    def filter_array(self, arr, pad_tail=True):
        np = _gnp()
        x_in = np.asarray(arr, dtype=np.float64)
        if x_in.size == 0:
            return x_in.copy()
        is_1d = x_in.ndim == 1
        x_mat = x_in[:, None] if is_1d else x_in
        if x_mat.ndim != 2:
            raise ValueError(f"arr phải có ndim 1 hoặc 2, nhận shape {x_in.shape}")
        n_tail = (self._recommended_tail_samples() if pad_tail else 0) if isinstance(pad_tail, bool) else max(0, int(pad_tail))
        x_work = np.vstack([x_mat, np.repeat(x_mat[-1:, :], n_tail, axis=0)]) if n_tail > 0 else x_mat
        if self.bypass:
            return x_work[:, 0].copy() if is_1d else x_work.copy()
        out = np.empty_like(x_work)
        b0, b1, b2, a1, a2 = self.b0, self.b1, self.b2, self.a1, self.a2
        z2 = (b2 - a2) * x_work[0]
        z1 = (b1 - a1) * x_work[0] + z2
        for k in range(len(x_work)):
            xk = x_work[k]
            yk = b0 * xk + z1
            z1 = b1 * xk - a1 * yk + z2
            z2 = b2 * xk - a2 * yk
            out[k] = yk
        if is_1d:
            self.z1, self.z2 = float(z1[0]), float(z2[0])
            return out[:, 0]
        self._z1_vec, self._z2_vec = [float(v) for v in z1], [float(v) for v in z2]
        return out


class AdaptiveNotchCascade:
    """Cặp Biquad Notch nối tầng 2 mode (fn1 + fn2) hỗ trợ 1D hoặc 6 trục & cập nhật tần số trực tuyến."""

    __slots__ = ("stage1", "stage2", "enable_fn2", "fs_hz", "q")

    def __init__(self, fn1_hz, fn2_hz, fs_hz, q=DEFAULT_NOTCH_Q, enable_fn2=True):
        self.fs_hz = float(fs_hz)
        self.q = _clamp_finite(q, 0.25, 60.0, DEFAULT_NOTCH_Q)
        self.stage1 = BiquadNotchFilter(fn1_hz, self.fs_hz, q=self.q)
        f2_eff = float(fn2_hz) if (enable_fn2 and fn2_hz is not None and float(fn2_hz) > 0.0) else 0.0
        self.enable_fn2 = bool(enable_fn2 and f2_eff > 0.0 and abs(f2_eff - self.stage1.f0_hz) > 0.15)
        self.stage2 = BiquadNotchFilter(f2_eff if self.enable_fn2 else 0.0, self.fs_hz, q=self.q)

    def reset(self, x0=0.0):
        self.stage1.reset(x0)
        self.stage2.reset(x0)

    def update_freqs(self, fn1_hz, fn2_hz=None, *, q=None, enable_fn2=None, bumpless_x=None):
        if q is not None:
            self.q = _clamp_finite(q, 0.25, 60.0, self.q)
        self.stage1.update_params(fn1_hz, self.fs_hz, self.q, bumpless_x=bumpless_x)
        if enable_fn2 is not None:
            self.enable_fn2 = bool(enable_fn2)
        if fn2_hz is not None:
            f2 = float(fn2_hz)
            use2 = self.enable_fn2 and f2 > 0.0 and abs(f2 - self.stage1.f0_hz) > 0.15
            self.stage2.update_params(f2 if use2 else 0.0, self.fs_hz, self.q, bumpless_x=bumpless_x)
        elif not self.enable_fn2:
            self.stage2.update_params(0.0, self.fs_hz, self.q, bumpless_x=bumpless_x)

    def dc_gain(self):
        return self.stage1.dc_gain() * (self.stage2.dc_gain() if self.enable_fn2 else 1.0)

    def freq_response_db(self, f_hz):
        return self.stage1.freq_response_db(f_hz) + (self.stage2.freq_response_db(f_hz) if (self.enable_fn2 and not self.stage2.bypass) else 0.0)

    def step(self, x):
        y = self.stage1.step(x)
        return self.stage2.step(y) if (self.enable_fn2 and not self.stage2.bypass) else y

    def filter_array(self, arr, pad_tail=True):
        np = _gnp()
        x_in = np.asarray(arr, dtype=np.float64)
        if x_in.size == 0:
            return x_in.copy()
        is_1d = x_in.ndim == 1
        x_mat = x_in[:, None] if is_1d else x_in
        if isinstance(pad_tail, bool):
            n_tail = max(self.stage1._recommended_tail_samples(), self.stage2._recommended_tail_samples() if (self.enable_fn2 and not self.stage2.bypass) else 0) if pad_tail else 0
        else:
            n_tail = max(0, int(pad_tail))
        x_work = np.vstack([x_mat, np.repeat(x_mat[-1:, :], n_tail, axis=0)]) if n_tail > 0 else x_mat
        y = self.stage1.filter_array(x_work, pad_tail=False)
        if self.enable_fn2 and not self.stage2.bypass:
            y = self.stage2.filter_array(y, pad_tail=False)
        return y[:, 0] if is_1d else y


class AdaptiveRegaliaNehoraiNotch:
    """Bộ lọc chắn dải thích nghi Regalia-Nehorai (1991) tự bám đỉnh cộng hưởng trực tuyến."""

    __slots__ = (
        "fs_hz", "rho", "rho2", "lam", "f_min_hz", "f_max_hz",
        "_a", "_a_min", "_a_max", "_u1", "_u2", "_p_reg", "_x_dc", "_dc_alpha",
    )

    def __init__(self, f_init_hz=DEFAULT_FN1_HZ, fs_hz=1000.0, rho=0.95, lam=0.99, *, f_min_hz=1.5, f_max_hz=None):
        fs_val = float(fs_hz)
        if not math.isfinite(fs_val) or fs_val <= 0.0:
            raise ValueError(f"fs_hz phải dương hữu hạn, nhận {fs_hz!r}")
        self.fs_hz = fs_val
        self.rho = _clamp_finite(rho, 0.50, 0.995, 0.95)
        self.rho2 = self.rho * self.rho
        self.lam = _clamp_finite(lam, 0.85, 0.9999, 0.99)
        self.f_min_hz = _clamp_finite(f_min_hz, 0.5, 0.25 * fs_val, 1.5)
        f_hi_def = min(0.45 * fs_val, 250.0)
        self.f_max_hz = _clamp_finite(f_hi_def if f_max_hz is None else f_max_hz, self.f_min_hz + 0.5, 0.48 * fs_val, f_hi_def)
        self._a_min = -math.cos(2.0 * math.pi * self.f_min_hz / fs_val)
        self._a_max = -math.cos(2.0 * math.pi * self.f_max_hz / fs_val)
        self._dc_alpha = min(0.05, (2.0 * math.pi * 0.25) / fs_val)
        self._a = self._u1 = self._u2 = self._x_dc = 0.0
        self._p_reg = 1e-4
        self.reset(f_init_hz=f_init_hz, x0=0.0)

    @property
    def freq_hz(self):
        return (self.fs_hz / (2.0 * math.pi)) * math.acos(_clamp(-self._a, -1.0, 1.0))

    def reset(self, f_init_hz=None, x0=0.0):
        if f_init_hz is not None:
            f0 = _clamp_finite(f_init_hz, self.f_min_hz, self.f_max_hz, DEFAULT_FN1_HZ)
            self._a = _clamp(-math.cos(2.0 * math.pi * f0 / self.fs_hz), self._a_min, self._a_max)
        self._x_dc = float(x0)
        self._u1 = self._u2 = 0.0
        self._p_reg = 1e-4

    def step(self, x, *, adapt=True):
        xf = float(x)
        self._x_dc += self._dc_alpha * (xf - self._x_dc)
        x_ac = xf - self._x_dc
        a = self._a
        c_gain = 1.0 + self.rho2
        u0 = x_ac - a * c_gain * self._u1 - self.rho2 * self._u2
        y_ac = 0.5 * c_gain * (u0 + 2.0 * a * self._u1 + self._u2)
        if adapt:
            u1 = self._u1
            self._p_reg = self.lam * self._p_reg + (1.0 - self.lam) * (u1 * u1)
            if self._p_reg > 1e-12:
                da = -((1.0 - self.lam) / c_gain) * (y_ac * u1) / (self._p_reg + 1e-10)
                max_step = max(1e-4, 0.08 * (1.0 + a))
                self._a = _clamp(a + _clamp(da, -max_step, max_step), self._a_min, self._a_max)
        self._u2 = self._u1
        self._u1 = u0
        return self._x_dc + y_ac

    def filter_and_track(self, arr, *, adapt=True):
        np = _gnp()
        x = np.asarray(arr, dtype=np.float64).ravel()
        y = np.empty(len(x), dtype=np.float64)
        f_hist = np.empty(len(x), dtype=np.float64)
        if len(x) == 0:
            return y, f_hist
        self.reset(x0=float(x[0]))
        for i, xv in enumerate(x):
            y[i] = self.step(float(xv), adapt=adapt)
            f_hist[i] = self.freq_hz
        return y, f_hist


# --- 7. Định hình quỹ đạo cách ly pha không trôi điểm cuối (shape_joint_trajectory) ---
def _shape_single_phase(t_ph, q_ph, mode_i, fn1_hz, zeta1, fn2_hz, zeta2, notch_enable, notch_q):
    np = _gnp()
    t_rel = t_ph - t_ph[0]
    T_ph = float(t_rel[-1]) if len(t_rel) > 1 else 0.0
    if len(t_rel) <= 1 or T_ph <= 1e-9:
        return t_rel.copy(), q_ph.copy(), 0.005, 0.0, 0.0
    dts = np.diff(t_rel)
    pos_dts = dts[dts > 1e-9]
    median_dt = float(np.median(pos_dts)) if len(pos_dts) > 0 else 0.005
    dt_target = _clamp(min(median_dt, 0.005), 0.001, 0.010)
    n_steps = max(1, int(math.ceil(T_ph / dt_target)))
    dt_u = T_ph / float(n_steps)
    if dt_u < 0.001 and n_steps > 1:
        n_steps = max(1, int(math.floor(T_ph / 0.001)))
        dt_u = T_ph / float(n_steps)

    t_u = np.linspace(0.0, T_ph, n_steps + 1, dtype=np.float64)
    n_axes = q_ph.shape[1]
    q_u = np.column_stack([np.interp(t_u, t_rel, q_ph[:, ax]) for ax in range(n_axes)])
    q_u[0], q_u[-1] = q_ph[0], q_ph[-1]

    shaper_dur_s = group_delay_s = 0.0
    if mode_i in (VIB_MODE_ZV, VIB_MODE_ZVD, VIB_MODE_EI, VIB_MODE_2MODE):
        amps, times_sh, delays_idx = design_zss_discrete(mode_i, fn1_hz, zeta1, fn2_hz, zeta2, dt_u)
        max_d = int(delays_idx[-1]) if len(delays_idx) else 0
        shaper_dur_s = float(times_sh[-1]) if len(times_sh) else 0.0
        group_delay_s = float(np.sum(amps * times_sh)) if len(times_sh) else 0.0
        dq = np.diff(q_u, axis=0)
        dq_sh = np.zeros((n_steps + max_d, n_axes), dtype=np.float64)
        for ak, dk in zip(amps, delays_idx):
            d_i = int(dk)
            dq_sh[d_i : d_i + n_steps] += float(ak) * dq
        q_cur = np.empty((n_steps + max_d + 1, n_axes), dtype=np.float64)
        q_cur[0] = q_u[0]
        q_cur[1:] = q_u[0] + np.cumsum(dq_sh, axis=0)
    else:
        q_cur = q_u

    if (notch_enable or mode_i == VIB_MODE_NOTCH) and fn1_hz and float(fn1_hz) > 0.0:
        fs_u = 1.0 / dt_u
        use_fn2 = bool(fn2_hz and float(fn2_hz) > 0.0 and mode_i in (VIB_MODE_EI, VIB_MODE_2MODE, VIB_MODE_NOTCH))
        n_before = len(q_cur)
        nf = AdaptiveNotchCascade(fn1_hz, fn2_hz, fs_u, q=notch_q, enable_fn2=True) if use_fn2 else BiquadNotchFilter(fn1_hz, fs_u, q=notch_q)
        q_nf = nf.filter_array(q_cur, pad_tail=True)
        n_tail = len(q_nf) - n_before
        rem = q_ph[-1] - q_nf[-1]
        if n_tail > 0 and float(np.max(np.abs(rem))) > 0.0:
            tau = np.linspace(0.0, 1.0, n_tail + 1, dtype=np.float64)[1:]
            s_c2 = (10.0 * (tau ** 3)) - (15.0 * (tau ** 4)) + (6.0 * (tau ** 5))
            q_nf[n_before:] += s_c2[:, None] * rem[None, :]
        q_nf[0], q_nf[-1] = q_ph[0], q_ph[-1]
        q_cur = q_nf

    return np.arange(len(q_cur), dtype=np.float64) * dt_u, q_cur, dt_u, shaper_dur_s, group_delay_s


def shape_joint_trajectory(
    times_s, q_deg, *, shaper_mode=DEFAULT_SHAPER_MODE,
    fn1_hz=DEFAULT_FN1_HZ, zeta1=DEFAULT_ZETA1,
    fn2_hz=DEFAULT_FN2_HZ, zeta2=DEFAULT_ZETA2,
    notch_enable=False, notch_q=DEFAULT_NOTCH_Q, phase_ranges=None,
):
    """Định hình quỹ đạo khớp (N, 6) theo từng pha độc lập (D2 / d / d2) với 0 trôi điểm đầu/cuối."""
    np = _gnp()
    t_in = np.asarray(times_s, dtype=np.float64).ravel()
    q_raw = np.asarray(q_deg, dtype=np.float64)
    is_1d = q_raw.ndim == 1
    q_in = q_raw[:, None] if is_1d else q_raw
    if q_in.ndim != 2 or len(t_in) != len(q_in):
        raise ValueError(f"Kích thước times_s {t_in.shape} không khớp q_deg {q_raw.shape}")

    n_in = len(t_in)
    mode_i = _normalize_mode(shaper_mode)
    eff_notch = bool(notch_enable or mode_i == VIB_MODE_NOTCH)
    t_in_span = float(t_in[-1] - t_in[0]) if n_in > 1 else 0.0

    if n_in == 0 or (mode_i == VIB_MODE_OFF and not eff_notch):
        rng = [(0, n_in)] if n_in > 0 else []
        return t_in.copy(), q_raw.copy(), {
            "shaper_mode": mode_i, "mode_name": VIB_MODE_NAMES.get(mode_i, "Tắt"),
            "fn1_hz": float(fn1_hz), "zeta1": float(zeta1),
            "fn2_hz": float(fn2_hz), "zeta2": float(zeta2),
            "notch_enable": False, "notch_q": float(notch_q),
            "dt_s": float(np.median(np.diff(t_in))) if n_in > 1 else 0.0,
            "n_in": n_in, "n_out": n_in, "t_in_s": t_in_span, "t_out_s": t_in_span,
            "added_time_s": 0.0, "shaper_duration_s": 0.0, "group_delay_s": 0.0,
            "phase_ranges_in": rng, "phase_ranges_out": rng,
            "start_err_deg": 0.0, "end_err_deg": 0.0,
        }

    if phase_ranges is None:
        norm_ranges = [(0, n_in)]
    else:
        norm_ranges = []
        for rng in phase_ranges:
            s_i, e_i = max(0, min(n_in, int(rng[0]))), max(0, min(n_in, int(rng[1])))
            if e_i > s_i:
                norm_ranges.append((s_i, e_i))
        if not norm_ranges:
            norm_ranges = [(0, n_in)]

    t_parts, q_parts, out_ranges = [], [], []
    t_cursor = float(t_in[0])
    out_idx, last_dt_u, max_shaper_dur, max_group_delay = 0, 0.005, 0.0, 0.0
    for p_idx, (s_i, e_i) in enumerate(norm_ranges):
        t_po, q_po, dt_u, sh_dur, gd_s = _shape_single_phase(
            t_in[s_i:e_i], q_in[s_i:e_i], mode_i, fn1_hz, zeta1, fn2_hz, zeta2, notch_enable, notch_q,
        )
        last_dt_u = dt_u
        max_shaper_dur = max(max_shaper_dur, sh_dur)
        max_group_delay = max(max_group_delay, gd_s)
        if p_idx == 0:
            t_seg, q_seg, p_start = t_cursor + t_po, q_po, 0
        elif float(np.max(np.abs(q_po[0] - q_parts[-1][-1]))) < 1e-9 and len(q_po) > 1:
            t_seg, q_seg, p_start = t_cursor + t_po[1:], q_po[1:], out_idx - 1
        else:
            dt_gap = float(t_in[s_i] - t_in[s_i - 1]) if s_i > 0 else dt_u
            if not math.isfinite(dt_gap) or dt_gap <= 1e-6:
                dt_gap = dt_u
            t_seg, q_seg, p_start = (t_cursor + dt_gap) + t_po, q_po, out_idx
        out_idx += len(q_seg)
        out_ranges.append((p_start, out_idx))
        t_parts.append(t_seg)
        q_parts.append(q_seg)
        t_cursor = float(t_seg[-1])

    t_out = np.concatenate(t_parts, axis=0)
    q_out = np.concatenate(q_parts, axis=0)
    t_out_span = float(t_out[-1] - t_out[0]) if len(t_out) > 1 else 0.0
    info = {
        "shaper_mode": mode_i, "mode_name": VIB_MODE_NAMES.get(mode_i, f"Mode {mode_i}"),
        "fn1_hz": float(fn1_hz), "zeta1": float(zeta1),
        "fn2_hz": float(fn2_hz), "zeta2": float(zeta2),
        "notch_enable": eff_notch, "notch_q": float(notch_q), "dt_s": float(last_dt_u),
        "n_in": n_in, "n_out": int(len(t_out)), "t_in_s": t_in_span, "t_out_s": t_out_span,
        "added_time_s": t_out_span - t_in_span, "shaper_duration_s": max_shaper_dur,
        "group_delay_s": max_group_delay, "phase_ranges_in": norm_ranges, "phase_ranges_out": out_ranges,
        "start_err_deg": float(np.max(np.abs(q_out[0] - q_in[0]))),
        "end_err_deg": float(np.max(np.abs(q_out[-1] - q_in[-1]))),
    }
    return t_out, (q_out[:, 0] if is_1d else q_out), info


# --- 8. Cảnh báo dải tốc độ cộng hưởng Campbell (thong_so_nhung_stm32.json) & Điều tốc ---
CAMPBELL_AVOID_BANDS = {
    1: (
        {
            "v_min": 2.02, "v_max": 3.51, "peaks": (2.81,), "f_mode_hz": 12.252,
            "type": "campbell_j1_f0", "mechanism": "Cộng hưởng bước f0_J1 (200x)",
            "mode_name": "f0_J1 200x (đỉnh 2.81°/s)", "severity": "HIGH",
            "label_vi": "Lắc K1 (cộng hưởng bước f0_J1 200x)",
            "risk_note_vi": "Cộng hưởng bước f0_J1 200x gây lắc K1 (đỉnh 2.81°/s)",
        },
        {
            "v_min": 52.07, "v_max": 70.45, "peaks": (61.26,), "f_mode_hz": 12.252,
            "type": "campbell_kte4x", "mechanism": "KTE 4x Mode 1",
            "mode_name": "KTE 4x Mode 1 (12.252 Hz)", "severity": "HIGH",
            "label_vi": "Lắc K1 (KTE 4x Mode 1)",
            "risk_note_vi": "KTE 4x kích thích Mode 1 (12.25 Hz) gây lắc ngang K1",
        },
    ),
    2: (
        {
            "v_min": 1.06, "v_max": 3.39, "peaks": (1.41, 2.83), "f_mode_hz": 12.252,
            "type": "stick_slip", "mechanism": "Stick-Slip K2 (kêu 'ặc ạc')",
            "mode_name": "Stick-Slip K2 (đỉnh 1.41 & 2.83°/s)", "severity": "HIGH",
            "label_vi": "Ạc ạc K2 (Stick-Slip)",
            "risk_note_vi": "Stick-Slip kêu 'ặc ạc' (đỉnh 1.41 & 2.83°/s)",
        },
        {
            "v_min": 15.89, "v_max": 21.50, "peaks": (18.69,), "f_mode_hz": 14.539,
            "type": "campbell_kte4x", "mechanism": "KTE 4x SD64 Mode 2",
            "mode_name": "KTE 4x SD64 Mode 2 (14.54 Hz)", "severity": "HIGH",
            "label_vi": "Ạc ạc K2 (KTE 4x SD64 Mode 2)",
            "risk_note_vi": "KTE 4x SD64 kích thích Mode 2 (14.54 Hz) gây ạc ạc K2",
        },
        {
            "v_min": 31.78, "v_max": 42.99, "peaks": (37.39,), "f_mode_hz": 14.539,
            "type": "campbell_kte2x", "mechanism": "KTE 2x SD64 Mode 2",
            "mode_name": "KTE 2x SD64 Mode 2 (14.54 Hz)", "severity": "HIGH",
            "label_vi": "Ạc ạc K2 (KTE 2x SD64 Mode 2)",
            "risk_note_vi": "KTE 2x SD64 kích thích Mode 2 (14.54 Hz) gây ạc ạc K2",
        },
    ),
    3: (
        {
            "v_min": 1.01, "v_max": 3.23, "peaks": (1.34, 2.69), "f_mode_hz": 12.252,
            "type": "stick_slip", "mechanism": "Stick-Slip K3 (kêu 'ặc ạc')",
            "mode_name": "Stick-Slip K3 (đỉnh 1.34 & 2.69°/s)", "severity": "HIGH",
            "label_vi": "Ạc ạc K3 (Stick-Slip)",
            "risk_note_vi": "Stick-Slip kêu 'ặc ạc' (đỉnh 1.34 & 2.69°/s)",
        },
        {
            "v_min": 11.12, "v_max": 15.05, "peaks": (13.10,), "f_mode_hz": 14.539,
            "type": "campbell_kte4x", "mechanism": "KTE 4x Harmonic Mode 2",
            "mode_name": "KTE 4x Harmonic Mode 2 (đỉnh 13.1°/s)", "severity": "HIGH",
            "label_vi": "Ạc ạc K3 (KTE 4x Harmonic Mode 2)",
            "risk_note_vi": "KTE 4x Harmonic Mode 2 (đỉnh 13.1°/s) gây ạc ạc K3",
        },
        {
            "v_min": 19.73, "v_max": 30.10, "peaks": (26.10,), "f_mode_hz": 14.539,
            "type": "campbell_kte2x", "mechanism": "KTE 2x Mode 2 & 4x Mode 3",
            "mode_name": "KTE 2x Mode 2 & 4x Mode 3 (đỉnh 26.1°/s)", "severity": "HIGH",
            "label_vi": "Ạc ạc K3 (KTE 2x Mode 2 & 4x Mode 3)",
            "risk_note_vi": "KTE 2x Mode 2 (14.54 Hz) & 4x Mode 3 (25.79 Hz, đỉnh 26.1°/s)",
        },
    ),
}


def _dedup_modes(mode_pairs, tol_hz=0.10):
    out = []
    for name, fm in mode_pairs:
        if fm is None:
            continue
        fv = float(fm)
        if not math.isfinite(fv) or fv <= 1.0:
            continue
        if any(abs(fv - prev_f) <= tol_hz for _, prev_f in out):
            continue
        out.append((name, fv))
    return out


def _eval_axis_resonance_hits(ax, v_deg_s, gear_ratio, ppr_i, ord2_modes, ord50_modes, half_band):
    hits = []
    if v_deg_s < 0.02:
        return hits
    motor_rps = (v_deg_s * gear_ratio) / 360.0
    f_ord2 = 2.0 * motor_rps
    f_elec = 50.0 * motor_rps
    ax_num = ax + 1
    ax_name = f"K{ax_num}"

    # 1. Các dải tránh cộng hưởng Campbell thực nghiệm (thong_so_nhung_stm32.json: J1, J2, J3)
    campbell_matched_f = []
    for band in CAMPBELL_AVOID_BANDS.get(ax_num, ()):
        if band["v_min"] <= v_deg_s <= band["v_max"]:
            peaks = band["peaks"]
            nearest_pk = min(peaks, key=lambda p: abs(v_deg_s - p))
            detune_pct = 100.0 * (v_deg_s - nearest_pk) / max(nearest_pk, 1e-6)
            fm_b = float(band["f_mode_hz"])
            campbell_matched_f.append(fm_b)
            hits.append({
                "axis": ax_num, "axis_name": ax_name, "type": band["type"], "order": 4 if "4x" in band["mechanism"] else 2,
                "severity": band["severity"], "f_exc_hz": f_ord2 if "2x" in band["mechanism"] else (4.0 * motor_rps if "4x" in band["mechanism"] else f_elec),
                "f_mode_hz": fm_b, "mode_label": band["mode_name"], "detune_pct": detune_pct,
                "band_deg_s": (band["v_min"], band["v_max"]), "peaks_deg_s": peaks,
                "label_vi": band["label_vi"],
                "detail_vi": f"{ax_name} chạy {v_deg_s:.2f}°/s rơi vào dải [{band['v_min']:.2f}, {band['v_max']:.2f}]°/s — {band['risk_note_vi']}",
            })

    # 2. Bậc 2 hộp số hài (2x Wave-Generator) đối chiếu toàn dải tần số riêng
    for m_label, fm in ord2_modes:
        if abs(f_ord2 - fm) <= fm * half_band:
            if any(abs(fm - cmf) <= 0.30 for cmf in campbell_matched_f):
                continue
            detune_pct = 100.0 * (f_ord2 - fm) / fm
            if ax == 0:
                sev, tag_vi = "HIGH", "Lắc K1 (bậc 2)"
                detail_vi = f"{ax_name} chạy {v_deg_s:.2f}°/s -> 2×f_motor={f_ord2:.2f} Hz trùng {m_label} ({fm:.2f} Hz) gây lắc K1"
            elif ax in (1, 2):
                sev, tag_vi = "HIGH", "Ạc ạc K2-K3 (2x Wave-Gen)"
                detail_vi = f"{ax_name} chạy {v_deg_s:.2f}°/s -> 2×f_motor={f_ord2:.2f} Hz trùng {m_label} ({fm:.2f} Hz) gây tiếng ạc ạc"
            else:
                sev, tag_vi = "MEDIUM", "Cộng hưởng bậc 2"
                detail_vi = f"{ax_name} chạy {v_deg_s:.2f}°/s -> 2×f_motor={f_ord2:.2f} Hz trùng {m_label} ({fm:.2f} Hz)"
            hits.append({
                "axis": ax_num, "axis_name": ax_name, "type": "order2", "order": 2,
                "severity": sev, "f_exc_hz": f_ord2, "f_mode_hz": fm, "mode_label": m_label,
                "detune_pct": detune_pct, "label_vi": tag_vi, "detail_vi": detail_vi,
            })

    # 3. Bậc 50 răng rotor Stepper (gợn nét chậm)
    for m_label, fm in ord50_modes:
        if abs(f_elec - fm) <= fm * half_band:
            detune_pct = 100.0 * (f_elec - fm) / fm
            sev = "HIGH" if ax in (0, 1, 2) else "MEDIUM"
            tag_vi = "Gợn chậm K2-K3 (bậc 50)" if ax in (1, 2) else ("Gợn chậm K1 (bậc 50)" if ax == 0 else "Gợn bậc 50 Stepper")
            hits.append({
                "axis": ax_num, "axis_name": ax_name, "type": "order50", "order": 50,
                "severity": sev, "f_exc_hz": f_elec, "f_mode_hz": fm, "mode_label": m_label,
                "detune_pct": detune_pct, "label_vi": tag_vi,
                "detail_vi": f"{ax_name} chạy {v_deg_s:.3f}°/s -> 50×f_motor={f_elec:.2f} Hz trùng {m_label} ({fm:.2f} Hz) gây gợn nét",
            })

    # 4. Đồng bộ điện từ Stepper [145, 185] Hz
    if 145.0 <= f_elec <= 185.0:
        hits.append({
            "axis": ax_num, "axis_name": ax_name, "type": "stepper_em", "order": 50,
            "severity": "MEDIUM", "f_exc_hz": f_elec, "f_mode_hz": 165.0,
            "mode_label": "Stepper EM 145–185 Hz", "detune_pct": 100.0 * (f_elec - 165.0) / 165.0,
            "label_vi": "Cộng hưởng điện từ Stepper (145–185 Hz)",
            "detail_vi": f"{ax_name} f_elec={f_elec:.1f} Hz nằm trong vùng cộng hưởng điện từ Stepper [145, 185] Hz",
        })

    # 5. Cộng hưởng tham số Mathieu-Hill (370 ± 18 Hz)
    if abs(f_elec - 370.0) <= 18.0:
        hits.append({
            "axis": ax_num, "axis_name": ax_name, "type": "mathieu_hill", "order": 50,
            "severity": "HIGH", "f_exc_hz": f_elec, "f_mode_hz": 370.0,
            "mode_label": "Mathieu-Hill 370±18 Hz", "detune_pct": 100.0 * (f_elec - 370.0) / 370.0,
            "label_vi": "Bất ổn tham số Mathieu-Hill (370±18 Hz)",
            "detail_vi": f"{ax_name} f_elec={f_elec:.1f} Hz rơi vào lưỡi Mathieu-Hill 370±18 Hz",
        })

    # 6. Dải trung cản âm Stepper [650, 1350] Hz
    if 650.0 <= f_elec <= 1350.0:
        hits.append({
            "axis": ax_num, "axis_name": ax_name, "type": "midband", "order": 50,
            "severity": "HIGH", "f_exc_hz": f_elec, "f_mode_hz": 950.0,
            "mode_label": "Midband cản âm 650–1350 Hz", "detune_pct": 100.0 * (f_elec - 950.0) / 950.0,
            "label_vi": "Dải trung cản âm Stepper (650–1350 Hz)",
            "detail_vi": f"{ax_name} f_elec={f_elec:.1f} Hz trong vùng cản âm dải trung [650, 1350] Hz (step={motor_rps * ppr_i:.0f} Hz)",
        })

    return hits


def analyze_velocity_resonance(
    joint_vel_deg_s, *, fn1_hz=DEFAULT_FN1_HZ, fn2_hz=DEFAULT_FN2_HZ, fn3_hz=DEFAULT_FN3_HZ,
    zeta=DEFAULT_ZETA1, ppr=4000.0, gear_ratios=GEAR_RATIOS,
    f_j3_local_hz=DEFAULT_F_J3_LOCAL_HZ, f_base_hz=DEFAULT_FBASE_HZ,
):
    """Phân tích cảnh báo vùng tốc độ cộng hưởng Campbell J1..J6 và tính hệ số điều tốc (0.75..1.00)."""
    if len(joint_vel_deg_s) == 6 and isinstance(joint_vel_deg_s[0], (int, float)):
        vels = [abs(float(x)) for x in joint_vel_deg_s]
    else:
        np = _gnp()
        arr = np.asarray(joint_vel_deg_s, dtype=np.float64)
        if arr.ndim == 1 and len(arr) == 6:
            vels = [abs(float(x)) for x in arr]
        elif arr.ndim == 2 and arr.shape[1] == 6:
            vels = [float(x) for x in np.max(np.abs(arr), axis=0)] if len(arr) else [0.0] * 6
        else:
            raise ValueError(f"joint_vel_deg_s phải có shape (6,) hoặc (N, 6), nhận {arr.shape}")

    ratios = tuple(float(g) for g in gear_ratios)
    if len(ratios) != 6:
        raise ValueError(f"gear_ratios phải có đúng 6 phần tử, nhận {len(ratios)}")
    ppr_vec = (float(ppr),) * 6 if isinstance(ppr, (int, float)) else tuple(float(x) for x in ppr)
    if len(ppr_vec) != 6:
        raise ValueError("ppr dạng chuỗi phải có đúng 6 phần tử")

    half_band = 3.2 * _clamp_finite(zeta, 0.015, 0.15, DEFAULT_ZETA1)
    ord2_modes = _dedup_modes([
        ("Mode 1 (fn1)", fn1_hz), ("Mode 2 (fn2)", fn2_hz),
        ("Harmonic K3 16.60 Hz", f_j3_local_hz), ("Bệ đế 18.60 Hz", f_base_hz),
        ("Mode 3 (fn3)", fn3_hz),
    ])
    ord50_modes = _dedup_modes([("Mode 1 (fn1)", fn1_hz), ("Mode 2 (fn2)", fn2_hz), ("Mode 3 (fn3)", fn3_hz)])

    axes_details, warnings = [], []
    k1_sway_warning = k23_ac_ac_warning = False
    max_sev_rank = 0
    sev_rank = {"NONE": 0, "MEDIUM": 1, "HIGH": 2}
    _k1_types = ("campbell_j1_f0", "campbell_kte4x", "campbell_kte2x", "order2", "order50")
    _k23_types = ("stick_slip", "campbell_kte4x", "campbell_kte2x", "order2", "order50")

    for ax in range(6):
        v_i, g_i, p_i = vels[ax], ratios[ax], ppr_vec[ax]
        m_rps = (v_i * g_i) / 360.0
        ax_hits = _eval_axis_resonance_hits(ax, v_i, g_i, p_i, ord2_modes, ord50_modes, half_band)
        ax_sev = "NONE"
        for h in ax_hits:
            warnings.append(h)
            r = sev_rank[h["severity"]]
            if r > sev_rank[ax_sev]:
                ax_sev = h["severity"]
            max_sev_rank = max(max_sev_rank, r)
            if ax == 0 and h["type"] in _k1_types:
                k1_sway_warning = True
            if ax in (1, 2) and h["type"] in _k23_types:
                k23_ac_ac_warning = True
        axes_details.append({
            "axis": ax + 1, "axis_name": f"K{ax + 1}", "vel_deg_s": v_i, "gear_ratio": g_i,
            "motor_rps": m_rps, "step_hz": m_rps * p_i,
            "f_order2_hz": 2.0 * m_rps, "f_elec_hz": 50.0 * m_rps,
            "safe_range_deg_s": CAMPBELL_SAFE_SPEED_RANGES.get(ax + 1),
            "severity": ax_sev, "hits": ax_hits,
        })

    def _risk_score(alpha):
        score = 0.0
        for ax in range(6):
            for h in _eval_axis_resonance_hits(ax, vels[ax] * alpha, ratios[ax], ppr_vec[ax], ord2_modes, ord50_modes, half_band):
                base = 3.0 if h["severity"] == "HIGH" else 1.0
                score += base + 1.0 / (1.0 + 0.5 * abs(float(h.get("detune_pct", 0.0))))
        return score

    best_alpha, best_score = 1.00, _risk_score(1.00)
    if best_score > 0.0:
        for step_pct in range(1, 26):
            cand = round(1.00 - 0.01 * step_pct, 2)
            sc = _risk_score(cand)
            if sc == 0.0:
                best_alpha = cand
                break
            if sc < best_score - 1e-9:
                best_score, best_alpha = sc, cand

    overall_sev = "HIGH" if max_sev_rank == 2 else ("MEDIUM" if max_sev_rank == 1 else "NONE")
    if not warnings:
        summary_vi = "An toàn: Không chạm dải cộng hưởng Campbell K1..K6 (tỷ lệ tốc độ 100%)."
    else:
        tags = (["Cảnh báo lắc K1"] if k1_sway_warning else []) + (["Cảnh báo ạc ạc K2-K3"] if k23_ac_ac_warning else []) or ["Cảnh báo cộng hưởng tốc độ"]
        top_msgs = "; ".join(w["detail_vi"] for w in warnings[:2])
        if len(warnings) > 2:
            top_msgs += f" (+{len(warnings) - 2} vùng khác)"
        summary_vi = f"{' · '.join(tags)}: {top_msgs}. Khuyến nghị hạ feedrate xuống {int(round(best_alpha * 100.0))}%."

    return {
        "has_warning": bool(warnings), "severity": overall_sev, "hit_count": len(warnings),
        "k1_sway_warning": k1_sway_warning, "k23_ac_ac_warning": k23_ac_ac_warning,
        "safe_feed_scale": best_alpha,
        "safe_feed_scale_permille": int(round(best_alpha * 1000.0)),
        "safe_feed_scale_q16": int(round(best_alpha * 65535.0)),
        "safe_speed_ranges_deg_s": dict(CAMPBELL_SAFE_SPEED_RANGES),
        "axes": axes_details, "warnings": warnings, "summary_vi": summary_vi,
    }


def get_resonant_velocity_bands_table(
    *, fn1_hz=DEFAULT_FN1_HZ, fn2_hz=DEFAULT_FN2_HZ, fn3_hz=DEFAULT_FN3_HZ,
    zeta=DEFAULT_ZETA1, gear_ratios=GEAR_RATIOS,
    f_j3_local_hz=DEFAULT_F_J3_LOCAL_HZ, f_base_hz=DEFAULT_FBASE_HZ,
):
    """Sinh bảng tra đầy đủ các dải tốc độ tránh cộng hưởng Campbell (thong_so_nhung_stm32.json) + Order-2/50/EM."""
    hb = 3.2 * _clamp_finite(zeta, 0.015, 0.15, DEFAULT_ZETA1)
    ord2_modes = _dedup_modes([
        ("Mode 1 (fn1)", fn1_hz), ("Mode 2 (fn2)", fn2_hz),
        ("Harmonic K3 16.60 Hz", f_j3_local_hz), ("Bệ đế 18.60 Hz", f_base_hz),
        ("Mode 3 (fn3)", fn3_hz),
    ])
    ord50_modes = _dedup_modes([("Mode 1 (fn1)", fn1_hz), ("Mode 2 (fn2)", fn2_hz), ("Mode 3 (fn3)", fn3_hz)])

    rows = []
    for ax, g in enumerate(float(x) for x in gear_ratios):
        ax_num = ax + 1
        ax_name = f"K{ax_num}"
        safe_rng = CAMPBELL_SAFE_SPEED_RANGES.get(ax_num)
        # 1. Dải tránh thực nghiệm từ thong_so_nhung_stm32.json
        for b in CAMPBELL_AVOID_BANDS.get(ax_num, ()):
            rows.append({
                "axis": ax_num, "axis_name": ax_name, "gear_ratio": g,
                "mechanism": b["mechanism"], "mode_name": b["mode_name"],
                "f_mode_hz": float(b["f_mode_hz"]),
                "v_center_deg_s": round(float(b["peaks"][0]) if len(b["peaks"]) == 1 else 0.5 * (b["v_min"] + b["v_max"]), 3),
                "v_min_deg_s": float(b["v_min"]), "v_max_deg_s": float(b["v_max"]),
                "peaks_deg_s": b["peaks"], "safe_range_deg_s": safe_rng,
                "risk_note_vi": b["risk_note_vi"],
            })
        # 2. Bậc 2 hộp số hài
        risk_note = "Lắc ngang K1" if ax == 0 else ("Tiếng ạc ạc K2-K3 (2x Wave-Gen)" if ax in (1, 2) else "Rung bậc 2 hộp số")
        for m_name, fm in ord2_modes:
            vc = (180.0 * fm) / g
            rows.append({
                "axis": ax_num, "axis_name": ax_name, "gear_ratio": g,
                "mechanism": "Order-2 (2×f_motor)", "mode_name": m_name, "f_mode_hz": fm,
                "v_center_deg_s": round(vc, 3), "v_min_deg_s": round(vc * (1.0 - hb), 3),
                "v_max_deg_s": round(vc * (1.0 + hb), 3), "safe_range_deg_s": safe_rng,
                "risk_note_vi": risk_note,
            })
        # 3. Bậc 50 răng Stepper (nét chậm)
        for m_name, fm in ord50_modes:
            vc = (7.2 * fm) / g
            rows.append({
                "axis": ax_num, "axis_name": ax_name, "gear_ratio": g,
                "mechanism": "Order-50 (50 răng Stepper)", "mode_name": m_name, "f_mode_hz": fm,
                "v_center_deg_s": round(vc, 4), "v_min_deg_s": round(vc * (1.0 - hb), 4),
                "v_max_deg_s": round(vc * (1.0 + hb), 4), "safe_range_deg_s": safe_rng,
                "risk_note_vi": "Gợn sóng nét chậm",
            })
        # 4. Stepper EM / Mathieu-Hill / Midband
        for mech, m_name, f_lo, f_hi, note in (
            ("Stepper EM", "Đồng bộ điện từ 145–185 Hz", 145.0, 185.0, "Rung đồng bộ điện từ động cơ bước"),
            ("Mathieu-Hill", "Lưỡi tham số 370±18 Hz", 352.0, 388.0, "Cộng hưởng tham số Mathieu-Hill"),
            ("Midband", "Cản âm dải trung 650–1350 Hz", 650.0, 1350.0, "Dao động hunting dải trung"),
        ):
            v_lo, v_hi = (7.2 * f_lo) / g, (7.2 * f_hi) / g
            rows.append({
                "axis": ax_num, "axis_name": ax_name, "gear_ratio": g,
                "mechanism": mech, "mode_name": m_name, "f_mode_hz": 0.5 * (f_lo + f_hi),
                "v_center_deg_s": round(0.5 * (v_lo + v_hi), 3),
                "v_min_deg_s": round(v_lo, 3), "v_max_deg_s": round(v_hi, 3),
                "safe_range_deg_s": safe_rng, "risk_note_vi": note,
            })
    return rows


# --- 9. Phân tích phổ FFT & RMS dao động thời gian thực (Hann + nội suy đỉnh Parabol) ---
def compute_vibration_fft_rms(
    times_s, q_step_deg, q_enc_deg, *,
    fn1_hz=DEFAULT_FN1_HZ, fn2_hz=DEFAULT_FN2_HZ, fn3_hz=DEFAULT_FN3_HZ, min_freq_hz=0.5,
):
    """Tính phổ biên độ FFT cửa sổ Hann và RMS dao động sai lệch (q_step - q_enc) cho 6 trục."""
    np = _gnp()
    t_arr = np.asarray(times_s, dtype=np.float64).ravel()
    qs = np.asarray(q_step_deg, dtype=np.float64)
    qe = np.asarray(q_enc_deg, dtype=np.float64)
    if qs.ndim == 1:
        qs = qs[:, None]
    if qe.ndim == 1:
        qe = qe[:, None]
    n_axes = qs.shape[1] if (qs.ndim == 2 and qs.shape[1] > 0) else 6

    def _empty_result(n_s=0):
        return {
            "valid": False, "n_samples": int(n_s), "fs_hz": 0.0,
            "vib_rms_deg": (0.0,) * n_axes, "peak_freq_hz": (0.0,) * n_axes,
            "peak_amp_deg": (0.0,) * n_axes, "modal_band_energy_pct": (0.0,) * n_axes,
            "dominant_axis": 0, "dominant_axis_name": "K1",
            "dominant_freq_hz": 0.0, "dominant_rms_deg": 0.0,
            "freqs_hz": np.zeros(0, dtype=np.float64),
            "amp_deg": np.zeros((n_axes, 0), dtype=np.float64),
        }

    if qs.shape != qe.shape or len(t_arr) != len(qs) or len(t_arr) < 4:
        return _empty_result(len(t_arr))
    err = qs - qe
    finite_mask = np.isfinite(t_arr) & np.all(np.isfinite(err), axis=1)
    if not bool(np.all(finite_mask)):
        t_arr, err = t_arr[finite_mask], err[finite_mask]
    if len(t_arr) < 4:
        return _empty_result(len(t_arr))

    dt_raw = np.diff(t_arr)
    if bool(np.any(dt_raw <= 1e-9)):
        keep = [0]
        for i in range(1, len(t_arr)):
            if float(t_arr[i]) > float(t_arr[keep[-1]]) + 1e-9:
                keep.append(i)
        t_arr, err = t_arr[keep], err[keep]
        if len(t_arr) < 4:
            return _empty_result(len(t_arr))
        dt_raw = np.diff(t_arr)

    span_s = float(t_arr[-1] - t_arr[0])
    if span_s <= 1e-6:
        return _empty_result(len(t_arr))

    m = len(t_arr)
    dt_med = float(np.median(dt_raw))
    if float(np.max(np.abs(dt_raw - dt_med))) / max(dt_med, 1e-12) > 0.02:
        t_u = np.linspace(float(t_arr[0]), float(t_arr[-1]), m, dtype=np.float64)
        dt_u = float(t_u[1] - t_u[0])
        err_u = np.column_stack([np.interp(t_u, t_arr, err[:, ax]) for ax in range(n_axes)])
    else:
        dt_u, err_u = span_s / float(m - 1), err

    idx_c = np.arange(m, dtype=np.float64) - 0.5 * float(m - 1)
    err_zero = err_u - np.mean(err_u, axis=0, keepdims=True)
    denom = float(np.dot(idx_c, idx_c))
    err_det = err_zero - np.outer(idx_c, (idx_c @ err_zero) / denom) if denom > 1e-12 else err_zero
    rms = np.sqrt(np.mean(err_det * err_det, axis=0))

    win = 0.5 - 0.5 * np.cos((2.0 * math.pi / float(m)) * np.arange(m, dtype=np.float64))
    spec = np.fft.rfft(err_det * win[:, None], axis=0)
    freqs_hz = np.fft.rfftfreq(m, d=dt_u)
    amp_deg = np.abs(spec).T * (2.0 / max(float(np.sum(win)), 1e-12))
    if amp_deg.shape[1] > 0:
        amp_deg[:, 0] *= 0.5
        if (m % 2) == 0 and amp_deg.shape[1] > 1:
            amp_deg[:, -1] *= 0.5

    nf = len(freqs_hz)
    df = float(freqs_hz[1] - freqs_hz[0]) if nf > 1 else 0.0
    valid_mask = freqs_hz >= max(0.0, float(min_freq_hz))
    peak_freq, peak_amp = [0.0] * n_axes, [0.0] * n_axes
    if bool(np.any(valid_mask)):
        idx_start = int(np.argmax(valid_mask))
        for ax in range(n_axes):
            k = idx_start + int(np.argmax(amp_deg[ax, idx_start:]))
            pk_a = float(amp_deg[ax, k])
            peak_amp[ax] = pk_a
            if pk_a <= 1e-12:
                peak_freq[ax] = 0.0
            elif idx_start < k < nf - 1:
                y1, y3 = float(amp_deg[ax, k - 1]), float(amp_deg[ax, k + 1])
                den_p = y1 - 2.0 * pk_a + y3
                delta = _clamp(0.5 * (y1 - y3) / den_p, -0.5, 0.5) if abs(den_p) > 1e-18 else 0.0
                peak_freq[ax] = max(0.0, float(freqs_hz[k]) + delta * df)
            else:
                peak_freq[ax] = float(freqs_hz[k])

    pwr = amp_deg * amp_deg
    tot_pwr = np.sum(pwr[:, valid_mask], axis=1) if bool(np.any(valid_mask)) else np.zeros(n_axes, dtype=np.float64)
    modal_mask = np.zeros(nf, dtype=bool)
    for fm in (fn1_hz, fn2_hz, fn3_hz):
        if fm and float(fm) > 0.0:
            modal_mask |= (freqs_hz >= 0.85 * float(fm)) & (freqs_hz <= 1.15 * float(fm))
    modal_mask &= valid_mask
    mod_pwr = np.sum(pwr[:, modal_mask], axis=1) if bool(np.any(modal_mask)) else np.zeros(n_axes, dtype=np.float64)
    modal_energy_pct = tuple(float(100.0 * mod_pwr[ax] / tot_pwr[ax]) if tot_pwr[ax] > 1e-24 else 0.0 for ax in range(n_axes))

    dom_ax = int(np.argmax(rms)) if n_axes > 0 else 0
    return {
        "valid": True, "n_samples": int(m), "fs_hz": 1.0 / dt_u,
        "vib_rms_deg": tuple(float(x) for x in rms),
        "peak_freq_hz": tuple(peak_freq), "peak_amp_deg": tuple(peak_amp),
        "modal_band_energy_pct": modal_energy_pct,
        "dominant_axis": dom_ax, "dominant_axis_name": f"K{dom_ax + 1}",
        "dominant_freq_hz": float(peak_freq[dom_ax]) if n_axes > 0 else 0.0,
        "dominant_rms_deg": float(rms[dom_ax]) if n_axes > 0 else 0.0,
        "freqs_hz": freqs_hz, "amp_deg": amp_deg,
    }


class RealtimeVibrationMonitor:
    """Bộ đệm vòng O(1) dựa trên collections.deque theo dõi phổ FFT & RMS dao động 6 trục trực tiếp."""

    __slots__ = ("maxlen", "_t", "_q_step", "_q_enc")

    def __init__(self, maxlen=512):
        n = max(16, int(maxlen))
        self.maxlen = n
        self._t = deque(maxlen=n)
        self._q_step = deque(maxlen=n)
        self._q_enc = deque(maxlen=n)

    def __len__(self):
        return len(self._t)

    def clear(self):
        self._t.clear()
        self._q_step.clear()
        self._q_enc.clear()

    def push(self, t_s, q_step_deg, q_enc_deg):
        tf = float(t_s)
        if not math.isfinite(tf):
            return False
        if self._t and tf < self._t[-1] - 1e-6:
            self.clear()
        qs = tuple(float(x) for x in q_step_deg)
        qe = tuple(float(x) for x in q_enc_deg)
        if not qs or len(qs) != len(qe):
            return False
        self._t.append(tf)
        self._q_step.append(qs)
        self._q_enc.append(qe)
        return True

    def compute_fft(
        self, *, fn1_hz=DEFAULT_FN1_HZ, fn2_hz=DEFAULT_FN2_HZ,
        fn3_hz=DEFAULT_FN3_HZ, min_freq_hz=0.5,
    ):
        return compute_vibration_fft_rms(
            list(self._t), list(self._q_step), list(self._q_enc),
            fn1_hz=fn1_hz, fn2_hz=fn2_hz, fn3_hz=fn3_hz, min_freq_hz=min_freq_hz,
        )
'''

_EXT_DONE = False

__all__ = [
    "CMD_VIB_CONFIG", "CMD_VIB_DIAG", "RESP_VIB_DIAG",
    "VIB_CONFIG_PAYLOAD_SIZE", "VIB_DIAG_PAYLOAD_SIZE",
    "VIB_MODE_OFF", "VIB_MODE_ZV", "VIB_MODE_ZVD", "VIB_MODE_EI",
    "VIB_MODE_2MODE", "VIB_MODE_NOTCH", "DEFAULT_SHAPER_MODE",
    "VIB_MODE_LABELS", "VIB_MODE_NAMES",
    "VIB_FLAG_NOTCH", "VIB_FLAG_SHAPER", "VIB_FLAG_RES_GUARD",
    "VIB_FLAG_ADAPTIVE", "VIB_FLAGS_DEFAULT",
    "DEFAULT_FN1_HZ", "DEFAULT_ZETA1", "DEFAULT_FN2_HZ", "DEFAULT_ZETA2",
    "DEFAULT_FN3_HZ", "DEFAULT_F_J3_LOCAL_HZ", "DEFAULT_FBASE_HZ",
    "DEFAULT_NOTCH_Q", "GEAR_RATIOS",
    "VIBRATION_PRESETS", "MODAL_SURROGATE_C1", "MODAL_SURROGATE_C2",
    "CAMPBELL_SAFE_SPEED_RANGES", "CAMPBELL_AVOID_BANDS",
    "pack_vib_config_payload", "parse_vib_config_payload",
    "pack_vib_diag_payload", "parse_vib_diag_payload",
    "design_zv", "design_zvd", "design_ei", "design_two_hump_ei",
    "design_two_mode_zvd", "design_zss_discrete", "design_shaper",
    "residual_vibration_pct", "compute_sensitivity_curve",
    "estimate_pose_modal_freqs",
    "BiquadNotchFilter", "AdaptiveNotchCascade", "AdaptiveRegaliaNehoraiNotch",
    "shape_joint_trajectory",
    "analyze_velocity_resonance", "get_resonant_velocity_bands_table",
    "compute_vibration_fft_rms", "RealtimeVibrationMonitor",
]


def __getattr__(name):
    global _EXT_DONE
    if not _EXT_DONE:
        _EXT_DONE = True
        exec(compile(_EXT_SRC, __file__, "exec"), globals())
        if name in globals():
            return globals()[name]
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def __dir__():
    return sorted(set(globals().keys()) | set(__all__))
