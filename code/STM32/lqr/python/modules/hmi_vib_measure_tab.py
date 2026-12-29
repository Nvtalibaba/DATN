# -*- coding: utf-8 -*-
"""Tab con 4b — Đo tần số riêng (Gõ xung) tích hợp trong `robot_control.py` (ISA-101 Light).

Dùng chung 100% cổng COM và luồng STATUS 100 Hz của `robot_control.py` (không mở cổng thứ 2):
- Lazy-import NumPy & Matplotlib (không làm chậm cold-start `robot_control.py`).
- Toàn bộ lõi phân tích đã kiểm chứng: khử nền cuối `y_tail`, FFT zero-padding, khớp tắt dần phi tuyến,
  chống gõ đúp, chặn cú tắt quá nhanh (`ζ >= 0.30` hoặc lắng `< 0.20 s`), chế độ 2 phương tự do ưu tiên K2/K3,
  đơn vị `xung` kèm tooltip rõ ràng, và nút `[Áp thẳng vào Tab 3]` gửi ngay `CMD 0x32` xuống STM32.
"""
from __future__ import annotations

import csv
import math
import os
import time
import tkinter as tk
from contextlib import suppress
from tkinter import filedialog, ttk
from typing import Any

from modules import hmi_lqr_vib_panels as _hmi

# ---------------------------------------------------------------------------
# 1. HẰNG SỐ PHẦN CỨNG, TƯ THẾ & NGƯỠNG CHẤT LƯỢNG
# ---------------------------------------------------------------------------
ENC_CPR = 4000.0
PA7_THEORY_HZ = (12.252, 14.539, 25.790)
PA7_THEORY_ZETA = (0.035, 0.035, 0.040)
STM32_SHAPER_MAX_DELAY_MS = 511.0

POSE_CURRENT_LABEL = "Theo robot hiện tại"
POSE_PRESETS: dict[str, tuple[float, ...]] = {
    "write": (0.0, 70.0, -12.0, 0.0, -75.0, 0.0),
    "home": (0.0, 90.0, 0.0, 0.0, -90.0, 0.0),
    "reach": (0.0, 55.0, -5.0, 0.0, -50.0, 0.0),
}
POSE_LABELS = (
    POSE_CURRENT_LABEL,
    "Tâm viết (0, 70, -12, 0, -75, 0)",
    "Home (0, 90, 0, 0, -90, 0)",
    "Viết xa (0, 55, -5, 0, -50, 0)",
)

PLANE_CHOICES = (
    ("Y", "Ngang Y (K1)"),
    ("Z", "Đứng Z (K2/K3)"),
    ("X", "Dọc X (K2/K3)"),
)

MIN_P2P_TICKS_DEFAULT = 6.0
MIN_P2P_TICKS_K23 = 6.0
GOOD_P2P_TICKS_DEFAULT = 10.0
GOOD_P2P_TICKS_K23 = 10.0
MIN_R2_ACCEPT = 0.78
GOOD_R2 = 0.88
MIN_SNR_DB_ACCEPT = 14.0
GOOD_SNR_DB = 20.0
MAX_ZETA_ACCEPT = 0.30
MIN_SETTLING_S_ACCEPT = 0.20
VALID_FN_RANGE_HZ = (1.8, 42.0)

CLR_BG_APP = _hmi.ISA_BG_WINDOW
CLR_BG_CARD = _hmi.ISA_BG_CARD
CLR_BG_HDR = _hmi.ISA_BG_SURFACE
CLR_BORDER = _hmi.ISA_BORDER_CARD
CLR_TEXT = _hmi.ISA_TEXT_PRIMARY
CLR_TEXT_SUB = _hmi.ISA_TEXT_SECONDARY
CLR_TEXT_MUTED = _hmi.ISA_TEXT_MUTED
CLR_PRIMARY = _hmi.ISA_ACCENT
CLR_SUCCESS = _hmi.ISA_READY_GREEN
CLR_DANGER = _hmi.ISA_ALARM_RED
CLR_WARN = _hmi.ISA_WARN_AMBER
CLR_SLATE = "#334155"


def _enc_per_deg() -> tuple[float, ...]:
    from modules import thong_so_robot as _tsr

    return tuple(float(x) for x in _tsr.encoder_counts_per_degree())


def parse_pose_arg(raw: str, *, robot_pose: tuple[float, ...] | None = None) -> tuple[float, ...]:
    """Chuyển nhãn tư thế ('Theo robot hiện tại', 'write', 'home', 'reach') hoặc 6 góc độ sang tuple 6 float."""
    k = str(raw or "").strip().lower()
    if not k or "hiện tại" in k or "hien tai" in k or k == "current":
        if robot_pose is not None and len(robot_pose) == 6:
            return tuple(float(x) for x in robot_pose)
        return POSE_PRESETS["write"]
    if k in POSE_PRESETS:
        return POSE_PRESETS[k]
    if "home" in k:
        return POSE_PRESETS["home"]
    if "xa" in k or "reach" in k:
        return POSE_PRESETS["reach"]
    if "viết" in k or "viet" in k or "write" in k:
        return POSE_PRESETS["write"]
    pts = [float(x.strip()) for x in k.replace(";", ",").split(",") if x.strip()]
    if len(pts) != 6 or not all(math.isfinite(v) for v in pts):
        raise ValueError("Tư thế cần 6 góc độ hợp lệ")
    return tuple(pts)


def detect_pose_key(q0_deg: tuple[float, ...]) -> str:
    """Nhận diện gần đúng tư thế đo ('write', 'home', 'reach' hoặc 'custom')."""
    for key, ref in POSE_PRESETS.items():
        if max(abs(float(a) - float(b)) for a, b in zip(q0_deg, ref)) <= 1.5:
            return key
    return "custom"


def counts_to_q_and_tcp(enc_counts, q0_deg: tuple[float, ...]):
    """Đổi mảng xung encoder (N, 6) sang góc 6 khớp (độ) và tọa độ TCP (mm)."""
    import numpy as np
    from modules import dh_thuan as _dh

    enc = np.asarray(enc_counts, dtype=np.float64)
    if enc.ndim == 1:
        enc = enc[None, :]
    epd = np.asarray(_enc_per_deg(), dtype=np.float64)[None, :]
    qd = np.asarray(q0_deg, dtype=np.float64)[None, :] + (enc - enc[0:1, :]) / epd
    tcp = _dh.fk_tcp_batch(np.deg2rad(qd))
    return qd, tcp


# ---------------------------------------------------------------------------
# 2. XỬ LÝ TÍN HIỆU: RESAMPLE, KHỬ NỀN CUỐI (Y_TAIL), FFT, KHỚP TẮT DẦN
# ---------------------------------------------------------------------------
def resample_uniform(t_s, y):
    import numpy as np

    t = np.asarray(t_s, dtype=np.float64)
    arr = np.asarray(y, dtype=np.float64)
    if arr.ndim == 1:
        arr = arr[:, None]
    idx = np.argsort(t)
    t = t[idx]
    arr = arr[idx]
    keep = np.concatenate(([True], np.diff(t) > 1e-6))
    t = t[keep]
    arr = arr[keep]
    if len(t) < 16:
        raise ValueError(f"Quá ít mẫu hợp lệ ({len(t)} < 16)")
    dt_med = max(float(np.median(np.diff(t))), 1e-4)
    n_u = max(16, int(round((t[-1] - t[0]) / dt_med)) + 1)
    tu = np.linspace(t[0], t[-1], n_u, dtype=np.float64)
    cols = [np.interp(tu, t, arr[:, c]) for c in range(arr.shape[1])]
    fs = (n_u - 1) / max(float(tu[-1] - tu[0]), 1e-6)
    return tu - tu[0], np.column_stack(cols), fs


def detrend_tail(y, tail_frac: float = 0.30):
    """Khử nền theo trạng thái cân bằng cuối (median 30% cuối) chống tai phổ giả."""
    import numpy as np

    arr = np.asarray(y, dtype=np.float64)
    if arr.size == 0:
        return arr.copy(), 0.0
    tail_n = min(len(arr), max(5, int(round(float(tail_frac) * len(arr)))))
    y_tail = float(np.median(arr[-tail_n:]))
    return arr - y_tail, y_tail


def _impact_win(n: int):
    import numpy as np

    w = np.ones(n, dtype=np.float64)
    tail = max(4, n // 6)
    w[n - tail :] = 0.5 * (1.0 + np.cos(np.linspace(0.0, math.pi, tail, dtype=np.float64)))
    return w


def compute_fft_zp(y, fs: float, zp: int = 16, *, use_tail_detrend: bool = True):
    import numpy as np

    arr = np.asarray(y, dtype=np.float64)
    yd = detrend_tail(arr)[0] if use_tail_detrend else (arr - float(np.mean(arr)))
    win = _impact_win(len(yd))
    nf = 1 << int(math.ceil(math.log2(max(512, len(yd) * max(1, int(zp))))))
    sp = np.fft.rfft(yd * win, n=nf)
    freqs = np.fft.rfftfreq(nf, d=1.0 / max(float(fs), 1e-6))
    amp = (2.0 / max(float(np.sum(win)), 1e-12)) * np.abs(sp)
    return freqs, amp, sp


def parabolic_peak(freqs, mag, idx: int) -> tuple[float, float]:
    if not (0 < idx < len(mag) - 1):
        return float(freqs[idx]), float(mag[idx])
    y0, y1, y2 = float(mag[idx - 1]), float(mag[idx]), float(mag[idx + 1])
    denom = y0 - 2.0 * y1 + y2
    delta = max(-0.5, min(0.5, 0.5 * (y0 - y2) / denom if abs(denom) > 1e-18 else 0.0))
    df = float(freqs[1] - freqs[0]) if len(freqs) > 1 else 0.0
    return float(freqs[idx]) + delta * df, y1 - 0.25 * (y0 - y2) * delta


def _hilbert_logdec(sig, fs: float, fn_hz: float) -> float | None:
    import numpy as np

    n = len(sig)
    if n < 16 or fn_hz <= 0.1:
        return None
    yd, _ = detrend_tail(np.asarray(sig, dtype=np.float64))
    sf = np.fft.fft(yd)
    ff = np.fft.fftfreq(n, d=1.0 / max(float(fs), 1e-6))
    mult = np.where(ff > 0.0, 2.0, np.where(ff == 0.0, 1.0, 0.0))
    env = np.abs(np.fft.ifft(sf * mult))
    i0 = int(np.argmax(env[: max(4, n // 3)]))
    e0 = float(env[i0])
    if e0 <= 1e-12:
        return None
    below = np.flatnonzero(env[i0:] < 0.15 * e0)
    i1 = i0 + (int(below[0]) if len(below) else len(env) - i0)
    ts = np.arange(i0, i1, dtype=np.float64) / fs
    es = env[i0:i1]
    mask = (es <= 0.88 * e0) & (es >= max(0.15 * e0, 1e-12))
    if int(np.count_nonzero(mask)) < 6:
        return None
    slope = float(np.polyfit(ts[mask], np.log(es[mask]), 1)[0])
    if slope >= 0.0:
        return None
    return min(0.35, max(0.001, -slope / max(2.0 * math.pi * fn_hz, 1e-6)))


def estimate_damping(y, fs: float, freqs, amp, idx_pk: int, fn_hz: float) -> tuple[float, float]:
    lvl = float(amp[idx_pk]) / math.sqrt(2.0)
    lo, hi = idx_pk, idx_pk
    while lo > 0 and amp[lo] > lvl:
        lo -= 1
    while hi < len(amp) - 1 and amp[hi] > lvl:
        hi += 1
    f_lo = (
        float(freqs[lo]) + (lvl - float(amp[lo])) / max(float(amp[lo + 1] - amp[lo]), 1e-18) * float(freqs[lo + 1] - freqs[lo])
        if lo < idx_pk
        else float(freqs[lo])
    )
    f_hi = (
        float(freqs[hi - 1]) + (float(amp[hi - 1]) - lvl) / max(float(amp[hi - 1] - amp[hi]), 1e-18) * float(freqs[hi] - freqs[hi - 1])
        if hi > idx_pk
        else float(freqs[hi])
    )
    z_hp = min(0.35, max(0.001, max(0.0, f_hi - f_lo) / max(2.0 * fn_hz, 1e-6)))
    z_ld = _hilbert_logdec(y, fs, fn_hz)
    return z_hp, (z_ld if z_ld is not None else z_hp)


def _pick_peaks(freqs, mag, f_lo: float, f_hi: float, k: int = 3, sep: float = 1.5) -> list[int]:
    import numpy as np

    idx_all = np.flatnonzero((freqs >= f_lo) & (freqs <= f_hi))
    if len(idx_all) < 3:
        return []
    sub = mag[idx_all]
    loc = np.flatnonzero((sub[1:-1] > sub[:-2]) & (sub[1:-1] >= sub[2:])) + 1
    cand = idx_all[loc] if len(loc) else np.array([idx_all[int(np.argmax(sub))]])
    out: list[int] = []
    for ci in cand[np.argsort(mag[cand])[::-1]]:
        if all(abs(float(freqs[ci]) - float(freqs[p])) >= sep for p in out):
            out.append(int(ci))
        if len(out) >= k:
            break
    return sorted(out)


def _damped_cos_model(t, y0: float, amp: float, sigma: float, fd: float, phi: float):
    import numpy as np

    return y0 + amp * np.exp(-sigma * t) * np.cos(2.0 * math.pi * fd * t + phi)


def _varproj_grid_init(t, y, fn_hint: float) -> tuple[float, float, float, float, float]:
    import numpy as np

    f_grid = np.linspace(max(1.2, fn_hint * 0.72), min(45.0, fn_hint * 1.28), 29, dtype=np.float64)
    z_grid = np.array([0.015, 0.035, 0.06, 0.10, 0.16, 0.24], dtype=np.float64)
    ones = np.ones_like(t)
    best_sse = float("inf")
    best_p = (0.0, float(y[0]) if len(y) else 1.0, max(0.2, 2.0 * math.pi * fn_hint * 0.05), fn_hint, 0.0)
    for fd in f_grid:
        w = 2.0 * math.pi * float(fd)
        ct, st = np.cos(w * t), np.sin(w * t)
        for zt in z_grid:
            sig = max(0.05, w * float(zt))
            env = np.exp(-sig * t)
            X = np.column_stack((ones, env * ct, env * st))
            coef, _, _, _ = np.linalg.lstsq(X, y, rcond=None)
            err = y - X @ coef
            sse = float(np.dot(err, err))
            if sse < best_sse:
                best_sse = sse
                c0, c1, c2 = float(coef[0]), float(coef[1]), float(coef[2])
                best_p = (c0, math.hypot(c1, c2), sig, float(fd), math.atan2(-c2, c1))
    return best_p


def _numpy_refine_damped_sine(t, y, p0: tuple[float, float, float, float, float]) -> tuple[float, float, float, float, float]:
    import numpy as np

    _, _, sig_c, fd_c, _ = p0
    ones = np.ones_like(t)
    best_p = p0
    best_sse = float(np.sum((y - _damped_cos_model(t, *p0)) ** 2))
    df_span, ds_span = max(0.25, 0.06 * fd_c), max(0.3, 0.4 * sig_c)
    for _ in range(3):
        f_vals = np.linspace(max(1.0, fd_c - df_span), min(46.0, fd_c + df_span), 13)
        s_vals = np.linspace(max(0.02, sig_c - ds_span), min(35.0, sig_c + ds_span), 11)
        for fd in f_vals:
            w = 2.0 * math.pi * float(fd)
            ct, st = np.cos(w * t), np.sin(w * t)
            for sig in s_vals:
                env = np.exp(-float(sig) * t)
                X = np.column_stack((ones, env * ct, env * st))
                coef, _, _, _ = np.linalg.lstsq(X, y, rcond=None)
                err = y - X @ coef
                sse = float(np.dot(err, err))
                if sse < best_sse:
                    best_sse = sse
                    c0, c1, c2 = float(coef[0]), float(coef[1]), float(coef[2])
                    best_p = (c0, math.hypot(c1, c2), float(sig), float(fd), math.atan2(-c2, c1))
        _, _, sig_c, fd_c, _ = best_p
        df_span *= 0.30
        ds_span *= 0.30
    return best_p


def detect_double_hit(t_rel, y_rel, fd_hz: float) -> bool:
    import numpy as np

    n = len(y_rel)
    if n < 16 or fd_hz <= 0.5:
        return False
    abs_y = np.abs(y_rel)
    a0 = max(
        float(np.max(abs_y[: max(4, min(n, int(round(0.45 * len(t_rel) / max(float(t_rel[-1]), 0.1) / fd_hz)) + 2))])),
        float(abs_y[0]),
    )
    if a0 < 2.5:
        return False
    half_p = 0.5 / max(fd_hz, 0.5)
    n_bins = int(math.floor(float(t_rel[-1]) / max(half_p, 1e-3)))
    if n_bins < 3:
        return False
    bin_peaks: list[float] = []
    for k in range(n_bins):
        mask = (t_rel >= k * half_p) & (t_rel < (k + 1) * half_p)
        if np.any(mask):
            bin_peaks.append(float(np.max(abs_y[mask])))
    if len(bin_peaks) < 3:
        return False
    dropped_low = False
    for k, pk in enumerate(bin_peaks[1:], start=1):
        if k >= 2 and pk > 1.15 * a0 and pk >= 3.5:
            return True
        if pk < 0.45 * a0:
            dropped_low = True
        elif dropped_low and pk > 0.85 * a0 and pk >= 3.5:
            return True
    min_sig_pk = max(3.5, 0.35 * a0)
    for k in range(2, len(bin_peaks)):
        prev_env = max(bin_peaks[k - 1], bin_peaks[k - 2] * 0.72)
        if bin_peaks[k] >= min_sig_pk and bin_peaks[k] > 1.35 * max(prev_env, 1e-6):
            return True
    return False


def fit_damped_sine(t_s, y_detrend, fs: float, fn_hint: float) -> dict[str, Any]:
    import numpy as np

    t = np.asarray(t_s, dtype=np.float64)
    y = np.asarray(y_detrend, dtype=np.float64)
    n = len(y)
    search_end = min(n, max(12, int(round(0.35 * fs))))
    i_peak = int(np.argmax(np.abs(y[:search_end])))
    i_end = min(n, i_peak + max(20, int(round(2.5 * fs))))
    if i_end - i_peak < 12:
        i_peak, i_end = 0, n
    tf, yf = t[i_peak:i_end] - t[i_peak], y[i_peak:i_end]
    fn_seed = max(1.5, min(42.0, float(fn_hint) if math.isfinite(fn_hint) else 5.0))
    p0 = _varproj_grid_init(tf, yf, fn_seed)

    method, popt = "numpy", p0
    try:
        from scipy.optimize import curve_fit

        amp_cap = max(float(np.max(np.abs(yf))) * 3.5, 5.0)
        lo_b = (-amp_cap, -amp_cap, 0.01, max(1.0, fn_seed * 0.55), -2.0 * math.pi)
        hi_b = (amp_cap, amp_cap, 40.0, min(46.0, fn_seed * 1.55), 2.0 * math.pi)
        p0_c = tuple(max(lo + 1e-6, min(hi - 1e-6, val)) for val, lo, hi in zip(p0, lo_b, hi_b))
        res_p, _ = curve_fit(_damped_cos_model, tf, yf, p0=p0_c, bounds=(lo_b, hi_b), maxfev=8000)
        popt = tuple(float(v) for v in res_p)
        method = "scipy"
    except Exception:
        popt = _numpy_refine_damped_sine(tf, yf, p0)

    y0_f, amp_f, sig_f, fd_f, phi_f = popt
    if amp_f < 0.0:
        amp_f = -amp_f
        phi_f = ((phi_f + math.pi) % (2.0 * math.pi)) - math.pi
    yhat = _damped_cos_model(tf, y0_f, amp_f, sig_f, fd_f, phi_f)
    ss_res = float(np.sum((yf - yhat) ** 2))
    ss_tot = float(np.sum((yf - float(np.mean(yf))) ** 2))
    r2 = max(-1.0, min(1.0, 1.0 - ss_res / max(ss_tot, 1e-12)))
    wn = math.hypot(sig_f, 2.0 * math.pi * fd_f)
    fn_hz = wn / (2.0 * math.pi)
    zeta = max(0.001, min(0.50, sig_f / max(wn, 1e-9)))
    settling_s = min(15.0, math.log(20.0) / max(sig_f, 1e-6))
    dbl_hit = detect_double_hit(t[i_peak:] - t[i_peak], y[i_peak:] - y0_f, fd_f)
    return {
        "y0": y0_f,
        "A": amp_f,
        "sigma": sig_f,
        "fd_hz": fd_f,
        "fn_hz": fn_hz,
        "zeta": zeta,
        "phi": phi_f,
        "r2": r2,
        "settling_s": settling_s,
        "double_hit": dbl_hit,
        "i_peak": i_peak,
        "t_fit": t[i_peak:i_end].copy(),
        "y_fit": yhat,
        "method": method,
    }


# ---------------------------------------------------------------------------
# 3. ĐÁNH GIÁ CHẤT LƯỢNG TỨC THÌ & PHÂN TÍCH TỪNG CÚ GÕ
# ---------------------------------------------------------------------------
def _plane_for_joint(joint_1based: int) -> tuple[str, str]:
    if joint_1based == 1:
        return "Y", "Ngang Y (K1)"
    if joint_1based == 2:
        return "XZ", "Dọc/Đứng (K2)"
    if joint_1based == 3:
        return "XZ", "Dọc/Đứng (K3)"
    return "WRIST", f"Cổ tay (K{joint_1based})"


def evaluate_hit_quality(
    hit_info: dict[str, Any],
    expected_plane: str | None = None,
    expected_joint: int | None = None,
) -> tuple[str, str, str]:
    p2p_all = tuple(float(x) for x in hit_info["p2p_all_ticks"])
    dom_j = int(hit_info["dom_joint"])
    dom_p2p = float(hit_info["dom_p2p_ticks"])
    r2 = float(hit_info["r2"])
    snr_db = float(hit_info["snr_db"])
    fn_hz = float(hit_info["fn_hz"])
    zeta = float(hit_info["zeta"])
    settling_s = float(hit_info.get("settling_s", 1.0))
    double_hit = bool(hit_info["double_hit"])

    exp_p = str(expected_plane).upper() if expected_plane else None
    if expected_joint is not None:
        ej = max(1, min(6, int(expected_joint)))
        ej_min = MIN_P2P_TICKS_K23 if ej in (2, 3) else MIN_P2P_TICKS_DEFAULT
        if p2p_all[ej - 1] < ej_min and max(p2p_all) >= 6.0 and dom_j != ej:
            return ("RETRY", "✗ GÕ LẠI", f"Sai hướng/khớp gõ — đang rung K{dom_j} ({p2p_all[dom_j - 1]:.0f} xung), hãy gõ đúng khớp K{ej}!")
    elif exp_p in ("XZ", "Z", "X"):
        if p2p_all[1] < 6.0 and p2p_all[2] < 6.0 and p2p_all[0] >= 6.0:
            dir_name = "Đứng Z" if exp_p == "Z" else ("Dọc X" if exp_p == "X" else "Đứng Z / Dọc X")
            return ("RETRY", "✗ GÕ LẠI", f"Sai hướng gõ — đang rung ngang K1 ({p2p_all[0]:.0f} xung), hãy gõ theo phương {dir_name} (K2/K3)!")
    elif exp_p == "Y":
        if p2p_all[0] < 6.0 and max(p2p_all[1], p2p_all[2]) >= 6.0:
            return ("RETRY", "✗ GÕ LẠI", f"Sai hướng gõ — đang rung K2/K3 ({max(p2p_all[1], p2p_all[2]):.0f} xung), hãy gõ theo phương Ngang Y (K1)!")

    min_p2p = MIN_P2P_TICKS_K23 if dom_j in (2, 3) else MIN_P2P_TICKS_DEFAULT
    good_p2p = GOOD_P2P_TICKS_K23 if dom_j in (2, 3) else GOOD_P2P_TICKS_DEFAULT
    if dom_p2p < min_p2p:
        return ("RETRY", "✗ GÕ LẠI", f"Gõ quá nhẹ ({dom_p2p:.0f} xung < {min_p2p:.0f} xung ở K{dom_j}) — gõ dứt khoát mạnh hơn!")
    if double_hit:
        return ("RETRY", "✗ GÕ LẠI", f"Gõ đúp / sóng méo (R²={r2:.2f}) — gõ dứt khoát 1 cái rồi rút tay ngay!")
    if r2 < MIN_R2_ACCEPT:
        return ("RETRY", "✗ GÕ LẠI", f"Gõ đúp / sóng méo (R²={r2:.2f} < {MIN_R2_ACCEPT:.2f}) — gõ dứt khoát 1 cái rồi rút tay ngay!")
    if snr_db < MIN_SNR_DB_ACCEPT:
        return ("RETRY", "✗ GÕ LẠI", f"Tín hiệu nhiễu (SNR={snr_db:.1f} dB < {MIN_SNR_DB_ACCEPT:.0f} dB) — giữ yên robot rồi gõ lại!")
    if fn_hz < VALID_FN_RANGE_HZ[0] or fn_hz > VALID_FN_RANGE_HZ[1]:
        return ("RETRY", "✗ GÕ LẠI", f"Tần số bất thường (fn={fn_hz:.2f} Hz ngoài 1.8–42 Hz) — giữ chắc chân đế và gõ lại!")
    if zeta >= MAX_ZETA_ACCEPT or settling_s < MIN_SETTLING_S_ACCEPT:
        return ("RETRY", "✗ GÕ LẠI", f"Dao động tắt quá nhanh / không đủ chu kỳ (ζ={zeta:.3f}, lắng {settling_s:.2f} s) — gõ dứt khoát rồi rút tay ngay!")

    if dom_p2p >= good_p2p and r2 >= GOOD_R2 and snr_db >= GOOD_SNR_DB:
        return ("OK", "✓ ĐẠT", f"Tốt: K{dom_j} ({dom_p2p:.0f} xung), fn={fn_hz:.3f} Hz, ζ={zeta:.4f}, R²={r2:.3f}, SNR={snr_db:.1f} dB")

    hints: list[str] = []
    if dom_p2p < good_p2p:
        hints.append(f"biên độ hơi nhẹ ({dom_p2p:.0f} xung, nên ≥{good_p2p:.0f} xung)")
    if r2 < GOOD_R2:
        hints.append(f"R²={r2:.2f} (nên ≥{GOOD_R2:.2f})")
    if snr_db < GOOD_SNR_DB:
        hints.append(f"SNR={snr_db:.1f} dB")
    return ("WARN", "! Nhẹ", f"Đạt nhưng {', '.join(hints) or 'chấp nhận được'} — gõ mạnh dứt khoát hơn sẽ chuẩn hơn (fn={fn_hz:.3f} Hz, ζ={zeta:.4f}).")


def analyze_single_hit(
    t_s,
    enc_counts,
    q0_deg: tuple[float, ...],
    *,
    hit_id: int = 1,
    expected_plane: str | None = None,
    expected_joint: int | None = None,
) -> dict[str, Any]:
    import numpy as np

    tu, eu, fs = resample_uniform(t_s, enc_counts)
    qd, tcp = counts_to_q_and_tcp(eu, q0_deg)
    epd = _enc_per_deg()
    p2p_all = tuple(float(v) for v in np.ptp(eu, axis=0))
    tcp_p2p = tuple(float(v) for v in np.ptp(tcp, axis=0))

    exp_p = str(expected_plane).upper() if expected_plane else None
    if expected_joint is not None and 1 <= int(expected_joint) <= 6:
        ej = int(expected_joint)
        j_idx = ej - 1 if p2p_all[ej - 1] >= 2.0 else int(np.argmax(p2p_all))
    elif exp_p in ("XZ", "Z", "X"):
        j_idx = (1 if p2p_all[1] >= p2p_all[2] else 2) if max(p2p_all[1], p2p_all[2]) >= 6.0 else int(np.argmax(p2p_all))
    elif exp_p == "Y":
        j_idx = 0 if p2p_all[0] >= 6.0 else int(np.argmax(p2p_all))
    else:
        p23 = max(p2p_all[1], p2p_all[2])
        if p23 >= 6.0 and (p23 >= 0.45 * p2p_all[0] or p2p_all[0] < 6.0):
            j_idx = 1 if p2p_all[1] >= p2p_all[2] else 2
        else:
            j_idx = int(np.argmax(p2p_all))

    dom_j = j_idx + 1
    plane_code, plane_label = _plane_for_joint(dom_j)
    y_raw = eu[:, j_idx]
    y_init = float(y_raw[0])
    yd_ticks, y_tail = detrend_tail(y_raw)
    static_shift_tk = y_tail - y_init

    freqs, amp_ticks, _ = compute_fft_zp(y_raw, fs, zp=16, use_tail_detrend=True)
    f_hi = min(46.0, 0.46 * fs)
    band = (freqs >= 1.5) & (freqs <= f_hi)
    b_idx = np.flatnonzero(band)
    if len(b_idx) == 0:
        raise ValueError(f"Dải tần rỗng (fs={fs:.1f} Hz)")
    pi = int(b_idx[int(np.argmax(amp_ticks[b_idx]))])
    fn_fft, pk_amp = parabolic_peak(freqs, amp_ticks, pi)
    noise_mask = band & (np.abs(freqs - fn_fft) > 2.0)
    noise_floor = float(np.median(amp_ticks[noise_mask])) if np.any(noise_mask) else 1e-9
    snr_db = 20.0 * math.log10(max(pk_amp, 1e-12) / max(noise_floor, 1e-12))
    z_hp, z_ld = estimate_damping(yd_ticks, fs, freqs, amp_ticks, pi, fn_fft)

    fit = fit_damped_sine(tu, yd_ticks, fs, fn_fft)
    dom_p2p_ticks = p2p_all[j_idx]
    dom_tcp_mm = tcp_p2p[1] if plane_code == "Y" else (math.hypot(tcp_p2p[0], tcp_p2p[2]) if plane_code == "XZ" else max(tcp_p2p))

    rec: dict[str, Any] = {
        "hit_id": int(hit_id),
        "t_s": np.asarray(t_s, dtype=np.float64),
        "enc": np.asarray(enc_counts, dtype=np.float64),
        "tu": tu,
        "eu": eu,
        "qd": qd,
        "tcp": tcp,
        "fs_hz": fs,
        "p2p_all_ticks": p2p_all,
        "dom_joint": dom_j,
        "dom_p2p_ticks": dom_p2p_ticks,
        "dom_p2p_deg": dom_p2p_ticks / epd[j_idx],
        "tcp_p2p_mm": tcp_p2p,
        "dom_tcp_mm": dom_tcp_mm,
        "plane": plane_code,
        "plane_label": plane_label,
        "expected_plane": exp_p,
        "expected_joint": expected_joint,
        "y_init": y_init,
        "y_tail": y_tail,
        "static_shift_tk": static_shift_tk,
        "y_dom_ticks": yd_ticks,
        "y_dom_deg": yd_ticks / epd[j_idx],
        "freqs": freqs,
        "amp_ticks": amp_ticks,
        "amp_deg": amp_ticks / epd[j_idx],
        "fn_fft_hz": fn_fft,
        "fn_hz": float(fit["fn_hz"]),
        "fd_hz": float(fit["fd_hz"]),
        "zeta": float(fit["zeta"]),
        "zeta_hp": z_hp,
        "zeta_logdec": z_ld,
        "sigma": float(fit["sigma"]),
        "A_peak_ticks": float(fit["A"]),
        "r2": float(fit["r2"]),
        "settling_s": float(fit["settling_s"]),
        "snr_db": snr_db,
        "double_hit": bool(fit["double_hit"]),
        "i_peak": int(fit["i_peak"]),
        "t_fit": fit["t_fit"],
        "y_fit_ticks": fit["y_fit"],
        "fit_method": fit["method"],
    }
    status, badge, reason = evaluate_hit_quality(rec, expected_plane=exp_p, expected_joint=expected_joint)
    rec["status"] = status
    rec["badge"] = badge
    rec["reason"] = reason
    rec["excluded"] = (status == "RETRY")
    return rec


# ---------------------------------------------------------------------------
# 4. TỔNG HỢP THÔNG SỐ BỎ VÀO TAB 3 (CHỐNG RUNG PA7) & FDD
# ---------------------------------------------------------------------------
def _weighted_modal_aggregate(records: list[dict[str, Any]]) -> dict[str, Any] | None:
    import numpy as np

    if not records:
        return None
    weights = np.array(
        [max(1.0, float(r["dom_p2p_ticks"])) ** 1.15 * max(0.20, float(r["r2"])) for r in records],
        dtype=np.float64,
    )
    w_sum = float(np.sum(weights))
    fns = np.array([float(r["fn_hz"]) for r in records], dtype=np.float64)
    zts = np.array([float(r["zeta"]) for r in records], dtype=np.float64)
    r2s = np.array([float(r["r2"]) for r in records], dtype=np.float64)
    return {
        "count": len(records),
        "fn_hz": float(np.sum(weights * fns) / w_sum),
        "fn_std": float(np.std(fns)) if len(fns) > 1 else 0.0,
        "zeta": float(np.sum(weights * zts) / w_sum),
        "zeta_std": float(np.std(zts)) if len(zts) > 1 else 0.0,
        "r2_mean": float(np.mean(r2s)),
        "max_p2p_ticks": float(max(float(r["dom_p2p_ticks"]) for r in records)),
    }


def _shaper_delay_ms(shaper_mode: int, fn1: float, z1: float, fn2: float, z2: float) -> float:
    from modules import vibration_shaper as _vsh

    def _td(fn: float, zt: float) -> float:
        zc = max(0.0, min(0.95, float(zt)))
        return 1000.0 / (max(0.5, float(fn)) * math.sqrt(max(1e-6, 1.0 - zc * zc)))

    td1 = _td(fn1, z1)
    if shaper_mode == _vsh.VIB_MODE_ZV:
        return 0.5 * td1
    if shaper_mode in (_vsh.VIB_MODE_ZVD, _vsh.VIB_MODE_EI):
        return td1
    if shaper_mode == _vsh.VIB_MODE_2MODE:
        return td1 + _td(fn2, z2)
    return 0.0


def _recommend_notch_q(zeta_ref: float) -> float:
    if zeta_ref <= 0.045:
        return 4.5
    if zeta_ref <= 0.065:
        return 3.5
    return 2.8


def summarize_modal_params(
    hit_records: list[dict[str, Any]],
    q0_deg: tuple[float, ...] = POSE_PRESETS["write"],
    *,
    compute_vf: bool = True,
) -> dict[str, Any]:
    from modules import vibration_shaper as _vsh

    active = [r for r in hit_records if not bool(r.get("excluded", False))]
    m1 = _weighted_modal_aggregate([r for r in active if r.get("plane") == "Y"])
    m2 = _weighted_modal_aggregate([r for r in active if r.get("plane") == "XZ"])
    mw = _weighted_modal_aggregate([r for r in active if r.get("plane") == "WRIST"])

    fn1_measured, fn2_measured = m1 is not None, m2 is not None
    fn1_hz = float(m1["fn_hz"]) if m1 is not None else PA7_THEORY_HZ[0]
    zeta1 = float(m1["zeta"]) if m1 is not None else PA7_THEORY_ZETA[0]
    fn2_hz = float(m2["fn_hz"]) if m2 is not None else PA7_THEORY_HZ[1]
    zeta2 = float(m2["zeta"]) if m2 is not None else PA7_THEORY_ZETA[1]

    shaper_fn1, shaper_z1, shaper_fn2, shaper_z2 = fn1_hz, zeta1, fn2_hz, zeta2
    if fn1_measured and fn2_measured:
        if shaper_fn2 < shaper_fn1:
            shaper_fn1, shaper_z1, shaper_fn2, shaper_z2 = shaper_fn2, shaper_z2, shaper_fn1, shaper_z1
        t_2m = _shaper_delay_ms(_vsh.VIB_MODE_2MODE, shaper_fn1, shaper_z1, shaper_fn2, shaper_z2)
        if abs(shaper_fn2 - shaper_fn1) >= 0.8 and t_2m <= STM32_SHAPER_MAX_DELAY_MS:
            shaper_mode, shaper_name, delay_ms = _vsh.VIB_MODE_2MODE, "2-Mode ZVD", t_2m
        else:
            t_ei = _shaper_delay_ms(_vsh.VIB_MODE_EI, shaper_fn1, shaper_z1, shaper_fn2, shaper_z2)
            if t_ei <= STM32_SHAPER_MAX_DELAY_MS:
                shaper_mode, shaper_name, delay_ms = _vsh.VIB_MODE_EI, "EI 5% (PA7)", t_ei
            else:
                shaper_mode, shaper_name = _vsh.VIB_MODE_ZV, "ZV (2 xung)"
                delay_ms = _shaper_delay_ms(_vsh.VIB_MODE_ZV, shaper_fn1, shaper_z1, shaper_fn2, shaper_z2)
    elif fn1_measured or fn2_measured or mw is not None:
        f_dom = fn1_hz if fn1_measured else (fn2_hz if fn2_measured else float(mw["fn_hz"]))
        z_dom = zeta1 if fn1_measured else (zeta2 if fn2_measured else float(mw["zeta"]))
        shaper_fn1, shaper_z1 = f_dom, z_dom
        t_ei = _shaper_delay_ms(_vsh.VIB_MODE_EI, f_dom, z_dom, f_dom, z_dom)
        if t_ei <= STM32_SHAPER_MAX_DELAY_MS:
            shaper_mode, shaper_name, delay_ms = _vsh.VIB_MODE_EI, "EI 5% (1 mode)", t_ei
        else:
            shaper_mode, shaper_name = _vsh.VIB_MODE_ZV, "ZV (2 xung)"
            delay_ms = _shaper_delay_ms(_vsh.VIB_MODE_ZV, f_dom, z_dom, f_dom, z_dom)
    else:
        shaper_mode, shaper_name = _vsh.VIB_MODE_2MODE, "2-Mode ZVD (mặc định)"
        delay_ms = _shaper_delay_ms(_vsh.VIB_MODE_2MODE, PA7_THEORY_HZ[0], PA7_THEORY_ZETA[0], PA7_THEORY_HZ[1], PA7_THEORY_ZETA[1])

    zeta_ref = zeta1 if fn1_measured else (zeta2 if fn2_measured else PA7_THEORY_ZETA[0])
    notch_q = _recommend_notch_q(zeta_ref)
    vf_curve = None
    if compute_vf:
        f_span_max = min(45.0, max(24.0, (max(shaper_fn1, shaper_fn2) if (fn1_measured and fn2_measured) else shaper_fn1) * 2.2))
        sh_design = _vsh.design_shaper(
            mode=shaper_mode,
            fn1_hz=shaper_fn1,
            zeta1=shaper_z1,
            fn2_hz=shaper_fn2 if shaper_mode == _vsh.VIB_MODE_2MODE else shaper_fn1,
            zeta2=shaper_z2 if shaper_mode == _vsh.VIB_MODE_2MODE else shaper_z1,
            dt=None,
        )
        vf_curve = _vsh.compute_sensitivity_curve(sh_design["amplitudes"], sh_design["times_s"], f_min=1.0, f_max=f_span_max, zeta=shaper_z1, n_pts=240)

    if fn1_measured and fn2_measured:
        hmi_line = f"fn1={fn1_hz:.3f}, z1={zeta1:.3f}, fn2={fn2_hz:.3f}, z2={zeta2:.3f}, Shaper={shaper_name}, Q={notch_q:.1f}"
    elif fn1_measured:
        hmi_line = f"fn1={fn1_hz:.3f}, z1={zeta1:.3f}, fn2={fn2_hz:.3f} (CHƯA ĐO - tạm PA7), z2={zeta2:.3f}, Shaper={shaper_name}, Q={notch_q:.1f}"
    elif fn2_measured:
        hmi_line = f"fn1={fn1_hz:.3f} (CHƯA ĐO - tạm PA7), z1={zeta1:.3f}, fn2={fn2_hz:.3f}, z2={zeta2:.3f}, Shaper={shaper_name}, Q={notch_q:.1f}"
    elif mw is not None:
        hmi_line = f"fn={mw['fn_hz']:.3f}, z={mw['zeta']:.3f}, Shaper={shaper_name}, Q={notch_q:.1f}"
    else:
        hmi_line = ""

    return {
        "n_total": len(hit_records),
        "n_active": len(active),
        "n_retry": sum(1 for r in hit_records if r.get("status") == "RETRY"),
        "fn1_measured": fn1_measured,
        "fn1_hz": fn1_hz,
        "zeta1": zeta1,
        "fn1_count": int(m1["count"]) if m1 else 0,
        "fn2_measured": fn2_measured,
        "fn2_hz": fn2_hz,
        "zeta2": zeta2,
        "fn2_count": int(m2["count"]) if m2 else 0,
        "wrist_summary": mw,
        "shaper_mode": shaper_mode,
        "shaper_name": shaper_name,
        "shaper_fn1": shaper_fn1,
        "shaper_z1": shaper_z1,
        "shaper_fn2": shaper_fn2,
        "shaper_z2": shaper_z2,
        "delay_ms": delay_ms,
        "delay_over_limit": delay_ms > STM32_SHAPER_MAX_DELAY_MS,
        "notch_q": notch_q,
        "vf_curve": vf_curve,
        "hmi_line": hmi_line,
        "pose_key": detect_pose_key(q0_deg),
        "q0_deg": tuple(float(x) for x in q0_deg),
    }


def analyze_joint_hits(hits_t: list, hits_enc: list, j_idx: int, f_min: float = 2.0, q0_deg: tuple[float, ...] = POSE_PRESETS["write"]) -> dict[str, Any]:
    import numpy as np

    j_i = max(0, min(5, int(j_idx)))
    epd = _enc_per_deg()
    records = [analyze_single_hit(ts, enc, q0_deg, hit_id=i, expected_joint=j_i + 1) for i, (ts, enc) in enumerate(zip(hits_t, hits_enc), start=1)]
    valid_recs = [r for r in records if not r["excluded"]]
    use_recs = valid_recs if valid_recs else records
    fs_m = float(np.mean([float(r["fs_hz"]) for r in use_recs]))
    agg = _weighted_modal_aggregate(use_recs)
    p2p_c = float(np.mean([float(r["dom_p2p_ticks"]) for r in use_recs]))
    return {
        "mode_kind": "joint",
        "joint": j_i + 1,
        "hits": len(use_recs),
        "hits_total": len(records),
        "fs_hz": fs_m,
        "fn_hz": float(agg["fn_hz"]) if agg else 0.0,
        "zeta_logdec": float(agg["zeta"]) if agg else 0.0,
        "p2p_counts": p2p_c,
        "p2p_deg": p2p_c / epd[j_i],
        "hit_records": records,
        "summary": summarize_modal_params(records, q0_deg=q0_deg),
    }


def analyze_system_fdd(hits_t: list, hits_enc: list, q0_deg: tuple[float, ...], f_min: float = 2.0) -> dict[str, Any]:
    import numpy as np

    del f_min
    records = [analyze_single_hit(ts, enc, q0_deg, hit_id=i) for i, (ts, enc) in enumerate(zip(hits_t, hits_enc), start=1)]
    valid_recs = [r for r in records if not r["excluded"]]
    use_recs = valid_recs if valid_recs else records
    fs = float(np.mean([float(r["fs_hz"]) for r in use_recs])) if use_recs else 100.0
    return {
        "mode_kind": "system",
        "hits": len(use_recs),
        "hits_total": len(records),
        "fs_hz": fs,
        "hit_records": records,
        "summary": summarize_modal_params(records, q0_deg=q0_deg),
    }


def generate_demo_data(
    q0_deg: tuple[float, ...],
    fs_hz: float = 100.0,
    dur_s: float = 4.0,
    n_hits: int = 4,
    *,
    mode: str = "two_plane",
    plane: str | None = None,
    joint: int | None = None,
):
    import numpy as np

    del q0_deg
    rng = np.random.default_rng(42)
    n = max(64, int(round(fs_hz * dur_s)))
    t = np.arange(n, dtype=np.float64) / fs_hz
    epd = np.asarray(_enc_per_deg(), dtype=np.float64)[None, :]
    shape_y = np.array([0.145, 0.008, 0.004, 0.012, 0.005, 0.002], dtype=np.float64)
    shape_xz = np.array([0.010, 0.045, 0.032, 0.006, 0.012, 0.003], dtype=np.float64)
    hits_t, hits_enc = [], []
    for h in range(max(1, int(n_hits))):
        if mode == "joint" and joint is not None and 1 <= int(joint) <= 6:
            ji = int(joint) - 1
            fn = PA7_THEORY_HZ[0] if ji == 0 else (PA7_THEORY_HZ[1] if ji in (1, 2) else PA7_THEORY_HZ[2])
            zt = PA7_THEORY_ZETA[0] if ji == 0 else (PA7_THEORY_ZETA[1] if ji in (1, 2) else PA7_THEORY_ZETA[2])
            sh = np.zeros(6, dtype=np.float64)
            sh[ji] = 26.0 / _enc_per_deg()[ji]
        elif mode == "one_plane" and str(plane or "Y").upper() == "Y":
            fn, zt, sh = PA7_THEORY_HZ[0], PA7_THEORY_ZETA[0], shape_y
        elif mode == "one_plane" and str(plane or "Y").upper() in ("Z", "X", "XZ"):
            fn, zt, sh = PA7_THEORY_HZ[1], PA7_THEORY_ZETA[1], shape_xz
        else:
            fn, zt, sh = (PA7_THEORY_HZ[0], PA7_THEORY_ZETA[0], shape_y) if (h % 2 == 0) else (PA7_THEORY_HZ[1], PA7_THEORY_ZETA[1], shape_xz)
        fn_h = fn * (1.0 + 0.004 * ((h % 3) - 1))
        zt_h = zt * (1.0 + 0.05 * ((h % 2) - 0.5))
        scale_h = 0.92 + 0.14 * (h % 3)
        wd = 2.0 * math.pi * fn_h * math.sqrt(max(1e-6, 1.0 - zt_h * zt_h))
        sig = 2.0 * math.pi * fn_h * zt_h
        wave = scale_h * np.exp(-sig * t) * np.sin(wd * t)
        enc_f = wave[:, None] * sh[None, :] * epd + rng.normal(0.0, 0.25, size=(n, 6))
        enc_f[0, :] += np.array([2.0 if h % 2 == 0 else 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        hits_t.append(t.copy())
        hits_enc.append(np.rint(enc_f).astype(np.int64))
    return hits_t, hits_enc


def save_hits_csv(path: str, hits_t: list, hits_enc: list, q0_deg: tuple[float, ...]) -> None:
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["hit", "uptime_ms", "t_s", *(f"enc{i}" for i in range(1, 7)), *(f"q{i}_deg" for i in range(1, 7)), "x_mm", "y_mm", "z_mm"])
        for hi, (ts, enc) in enumerate(zip(hits_t, hits_enc), start=1):
            qd, tcp = counts_to_q_and_tcp(enc, q0_deg)
            for k in range(len(ts)):
                w.writerow([hi, int(round(float(ts[k]) * 1000.0)), f"{float(ts[k]):.6f}", *(int(round(float(v))) for v in enc[k]), *(f"{float(v):.5f}" for v in qd[k]), *(f"{float(v):.4f}" for v in tcp[k])])


def load_hits_csv_with_pose(path: str) -> tuple[list, list, tuple[float, ...] | None]:
    import numpy as np

    bh: dict[int, tuple[list[float], list[list[float]]]] = {}
    q0_csv: tuple[float, ...] | None = None
    with open(path, "r", encoding="utf-8-sig") as fh:
        for idx_r, row in enumerate(csv.DictReader(fh)):
            if idx_r == 0 and all(row.get(f"q{i}_deg") not in (None, "") for i in range(1, 7)):
                with suppress(ValueError):
                    vals = tuple(float(row[f"q{i}_deg"]) for i in range(1, 7))
                    if all(math.isfinite(v) for v in vals):
                        q0_csv = vals
            hid = int(float(row.get("hit", 1) or 1))
            bh.setdefault(hid, ([], []))
            t_val = float(row["t_s"]) if row.get("t_s") not in (None, "") else float(row.get("uptime_ms", 0.0)) * 1e-3
            bh[hid][0].append(t_val)
            bh[hid][1].append([float(row[f"enc{i}"]) for i in range(1, 7)])
    keys = sorted(bh)
    hits_t = [np.asarray(bh[k][0], dtype=np.float64) - bh[k][0][0] for k in keys]
    hits_enc = [np.asarray(bh[k][1], dtype=np.float64) for k in keys]
    return hits_t, hits_enc, q0_csv


# ---------------------------------------------------------------------------
# 5. VẼ BIỂU ĐỒ 3 TẦNG (LAZY MATPLOTLIB)
# ---------------------------------------------------------------------------
def render_figure_results(
    fig,
    res: dict[str, Any] | None,
    *,
    selected_hit: dict[str, Any] | None = None,
    hit_records: list[dict[str, Any]] | None = None,
    summary: dict[str, Any] | None = None,
    live_chunk: tuple[Any, Any, str] | None = None,
) -> None:
    import numpy as np
    from modules import vibration_shaper as _vsh

    fig.clear()
    gs = fig.add_gridspec(3, 2, height_ratios=[1.12, 1.12, 1.0], hspace=0.58, wspace=0.28)
    ax_time = fig.add_subplot(gs[0, :])
    ax_fft = fig.add_subplot(gs[1, :])
    ax_bar = fig.add_subplot(gs[2, 0])
    ax_vf = fig.add_subplot(gs[2, 1])

    records = list(hit_records) if hit_records is not None else list((res or {}).get("hit_records", []) or [])
    if summary is None and isinstance(res, dict) and isinstance(res.get("summary"), dict):
        summary = res["summary"]
    if summary is None and records:
        summary = summarize_modal_params(records)

    cur_hit = selected_hit
    if cur_hit is None and records:
        valid = [r for r in records if not r.get("excluded", False)]
        cur_hit = valid[-1] if valid else records[-1]

    # Tầng 1: Dao động theo thời gian + khớp tắt dần
    if live_chunk is not None:
        t_live, enc_live, target_lbl = live_chunk
        p2p_live = np.ptp(enc_live, axis=0) if len(enc_live) else np.zeros(6)
        j_live = int(np.argmax(p2p_live))
        y_live = enc_live[:, j_live] - enc_live[0, j_live]
        ax_time.plot(t_live, y_live, color=CLR_PRIMARY, lw=1.45, label=f"Đang thu K{j_live + 1}")
        ax_time.axhline(0.0, color="#94a3b8", ls=":", lw=0.9)
        ax_time.set_title(f"1. ĐANG THU SÓNG TRỰC TIẾP — {target_lbl} (K{j_live + 1})", fontsize=9.2, fontweight="bold", color=CLR_PRIMARY)
        ax_time.set_xlabel("Thời gian (s)", fontsize=8.2)
        ax_time.set_ylabel("ΔEncoder (xung)", fontsize=8.2)
        ax_time.legend(loc="upper right", fontsize=7.6, framealpha=0.9)
    elif cur_hit is not None:
        tu = np.asarray(cur_hit["tu"], dtype=np.float64)
        yd = np.asarray(cur_hit["y_dom_ticks"], dtype=np.float64)
        t_fit = np.asarray(cur_hit["t_fit"], dtype=np.float64)
        y_fit = np.asarray(cur_hit["y_fit_ticks"], dtype=np.float64)
        st = str(cur_hit.get("status", "OK"))
        dom_j = int(cur_hit["dom_joint"])
        ax_time.plot(tu, yd, color="#0f172a", lw=1.25, label=f"Đo thực tế K{dom_j} (khử nền cuối)")
        ax_time.plot(t_fit, y_fit, color=CLR_DANGER, ls="--", lw=1.35, label="Khớp tắt dần lý thuyết")
        ax_time.axhline(0.0, color="#94a3b8", ls=":", lw=0.85)
        info_txt = (
            f"fn = {float(cur_hit['fn_hz']):.3f} Hz  |  ζ = {float(cur_hit['zeta']):.4f}  |  R² = {float(cur_hit['r2']):.3f}\n"
            f"Ts(5%) = {float(cur_hit['settling_s']):.2f} s  |  P2P = {float(cur_hit['dom_p2p_ticks']):.0f} xung ({float(cur_hit['dom_tcp_mm']):.2f} mm)"
        )
        box_ec = CLR_SUCCESS if st == "OK" else (CLR_WARN if st == "WARN" else CLR_DANGER)
        ax_time.text(0.985, 0.94, info_txt, transform=ax_time.transAxes, ha="right", va="top", fontsize=7.6, family="Consolas", color=CLR_TEXT, bbox={"boxstyle": "round,pad=0.30", "facecolor": "#ffffff", "edgecolor": box_ec, "alpha": 0.92})
        ax_time.set_title(f"1. Dao động theo thời gian — Lượt #{cur_hit['hit_id']} · {cur_hit['plane_label']} ({cur_hit['badge']})", fontsize=9.2, fontweight="bold", color=CLR_TEXT)
        ax_time.set_xlabel("Thời gian (s)", fontsize=8.2)
        ax_time.set_ylabel(f"ΔK{dom_j} (xung)", fontsize=8.2)
        ax_time.legend(loc="lower right", fontsize=7.4, framealpha=0.88)
    else:
        ax_time.text(0.5, 0.5, "Chưa có dữ liệu dao động\nKết nối COM (Tab 1) → BẮT ĐẦU ĐO, Mở CSV hoặc CHẠY THỬ DEMO", transform=ax_time.transAxes, ha="center", va="center", fontsize=8.8, color=CLR_TEXT_MUTED)
        ax_time.set_title("1. Dao động theo thời gian & Đường khớp tắt dần", fontsize=9.2, fontweight="bold")

    # Tầng 2: Phổ FFT
    if cur_hit is not None:
        fr_cur = np.asarray(cur_hit["freqs"], dtype=np.float64)
        am_cur = np.asarray(cur_hit["amp_ticks"], dtype=np.float64)
        ax_fft.plot(fr_cur, am_cur, color="#60a5fa", lw=1.05, alpha=0.85, label=f"Phổ lượt #{cur_hit['hit_id']} (K{cur_hit['dom_joint']})")
        valid_same = [r for r in records if not r.get("excluded", False) and r.get("plane") == cur_hit.get("plane")] or [r for r in records if not r.get("excluded", False)]
        amp_top = float(np.max(am_cur)) if len(am_cur) else 1.0
        if valid_same:
            stack = [np.interp(fr_cur, np.asarray(r["freqs"], dtype=np.float64), np.asarray(r["amp_ticks"], dtype=np.float64)) for r in valid_same]
            am_avg = np.mean(np.vstack(stack), axis=0)
            ax_fft.plot(fr_cur, am_avg, color=CLR_PRIMARY, lw=1.75, label=f"Trung bình {len(valid_same)} lượt ĐẠT")
            amp_top = max(amp_top, float(np.max(am_avg)))
        nyq = 0.5 * float(cur_hit["fs_hz"])
        f_focus = max(22.0, float(cur_hit["fn_hz"]) * 2.2)
        if summary:
            if summary["fn1_measured"]:
                f_focus = max(f_focus, float(summary["fn1_hz"]) * 2.2)
            if summary["fn2_measured"]:
                f_focus = max(f_focus, float(summary["fn2_hz"]) * 1.9)
        x_lim_hi = min(nyq, max(16.0, min(45.0, f_focus)))
        y_lim_hi = max(amp_top, 1e-3) * 1.30
        if summary and summary["fn1_measured"]:
            f1 = float(summary["fn1_hz"])
            ax_fft.axvline(f1, color=CLR_DANGER, ls="--", lw=1.25)
            ax_fft.text(f1 + x_lim_hi * 0.015, y_lim_hi * 0.88, f"fn1 = {f1:.2f} Hz (Y)", color=CLR_DANGER, fontsize=8.0, fontweight="bold", ha="left")
        if summary and summary["fn2_measured"]:
            f2 = float(summary["fn2_hz"])
            ax_fft.axvline(f2, color=CLR_SUCCESS, ls="--", lw=1.25)
            yp2 = y_lim_hi * (0.74 if (summary["fn1_measured"] and abs(f2 - float(summary["fn1_hz"])) < 4.5) else 0.88)
            ax_fft.text(f2 + x_lim_hi * 0.015, yp2, f"fn2 = {f2:.2f} Hz (Z/X)", color=CLR_SUCCESS, fontsize=8.0, fontweight="bold", ha="left")
        ax_fft.set_xlim(0.0, x_lim_hi)
        ax_fft.set_ylim(0.0, y_lim_hi)
        ax_fft.set_title("2. Phổ FFT khử nền cuối (không tai phổ giả)", fontsize=9.2, fontweight="bold", color=CLR_TEXT)
        ax_fft.set_xlabel("Tần số (Hz)", fontsize=8.2)
        ax_fft.set_ylabel("Biên độ (xung)", fontsize=8.2)
        ax_fft.legend(loc="upper right", fontsize=7.4, framealpha=0.88)
    else:
        ax_fft.text(0.5, 0.5, "Phổ FFT sẽ cập nhật ngay sau cú gõ đầu tiên", ha="center", va="center", fontsize=8.8, color=CLR_TEXT_MUTED)
        ax_fft.set_title("2. Phổ FFT khử nền cuối", fontsize=9.2, fontweight="bold")

    # Tầng 3a: Biên độ 6 khớp
    if cur_hit is not None:
        p2ps = list(cur_hit["p2p_all_ticks"])
        dom_j = int(cur_hit["dom_joint"])
        st = str(cur_hit.get("status", "OK"))
        dom_col = CLR_SUCCESS if st == "OK" else (CLR_WARN if st == "WARN" else CLR_DANGER)
        colors = [dom_col if (i + 1) == dom_j else "#94a3b8" for i in range(6)]
        bars = ax_bar.bar([f"K{i + 1}" for i in range(6)], p2ps, color=colors, edgecolor="#334155", linewidth=0.7)
        y_top = max(max(p2ps) if p2ps else 1.0, 5.0) * 1.28
        ax_bar.set_ylim(0.0, y_top)
        for bar, val in zip(bars, p2ps):
            ax_bar.text(bar.get_x() + bar.get_width() * 0.5, val + y_top * 0.03, f"{val:.0f}", ha="center", va="bottom", fontsize=7.6, fontweight="bold" if val == max(p2ps) else "normal", color=CLR_TEXT)
        ax_bar.set_title(f"3a. Biên độ 6 khớp — Lượt #{cur_hit['hit_id']} (xung)", fontsize=8.8, fontweight="bold", color=CLR_TEXT)
        ax_bar.set_ylabel("P2P (xung)", fontsize=8.0)
    elif live_chunk is not None:
        p2ps = list(np.ptp(live_chunk[1], axis=0))
        ax_bar.bar([f"K{i + 1}" for i in range(6)], p2ps, color=CLR_PRIMARY, edgecolor="#334155", linewidth=0.7)
        ax_bar.set_title("3a. Biên độ 6 khớp đang thu (xung)", fontsize=8.8, fontweight="bold")
        ax_bar.set_ylabel("P2P (xung)", fontsize=8.0)
    else:
        ax_bar.bar([f"K{i + 1}" for i in range(6)], [0] * 6, color="#cbd5e1")
        ax_bar.set_title("3a. Biên độ 6 khớp K1..K6 (xung)", fontsize=8.8, fontweight="bold")
        ax_bar.set_ylabel("P2P (xung)", fontsize=8.0)

    # Tầng 3b: Độ nhạy V(f)
    if summary and isinstance(summary.get("vf_curve"), dict):
        vfc = summary["vf_curve"]
        vf_f = np.asarray(vfc["freqs_hz"], dtype=np.float64)
        vf_p = np.asarray(vfc["vib_pct"], dtype=np.float64)
        ax_vf.axhspan(0.0, 5.0, color="#dcfce7", alpha=0.65, label="Vùng triệt ≤ 5%")
        ax_vf.axhline(5.0, color=CLR_SUCCESS, ls="--", lw=0.9)
        ax_vf.plot(vf_f, vf_p, color=CLR_PRIMARY, lw=1.55, label=str(summary["shaper_name"]))
        f1_s = float(summary["shaper_fn1"])
        if summary["fn1_measured"] or summary["fn2_measured"]:
            ax_vf.axvspan(f1_s * 0.85, f1_s * 1.15, color="#fef3c7", alpha=0.45, label="±15% lệch tư thế")
            ax_vf.axvline(f1_s, color=CLR_DANGER, ls=":", lw=1.15)
            if summary["fn1_measured"] and summary["fn2_measured"] and summary["shaper_mode"] == _vsh.VIB_MODE_2MODE:
                ax_vf.axvline(float(summary["shaper_fn2"]), color=CLR_SUCCESS, ls=":", lw=1.15)
        ax_vf.set_xlim(float(vf_f[0]), float(vf_f[-1]))
        ax_vf.set_ylim(0.0, min(105.0, max(25.0, float(np.max(vf_p)) * 1.08)))
        ax_vf.set_title(f"3b. Độ nhạy V(f) — {summary['shaper_name']}", fontsize=8.8, fontweight="bold", color=CLR_TEXT)
        ax_vf.set_xlabel("Tần số (Hz)", fontsize=8.0)
        ax_vf.set_ylabel("Rung dư V(f) (%)", fontsize=8.0)
        ax_vf.legend(loc="upper right", fontsize=6.8, framealpha=0.88)
    else:
        ax_vf.set_title("3b. Đường cong độ nhạy V(f) (%)", fontsize=8.8, fontweight="bold")
        ax_vf.set_xlabel("Tần số (Hz)", fontsize=8.0)
        ax_vf.set_ylabel("Rung dư (%)", fontsize=8.0)

    for ax in (ax_time, ax_fft, ax_bar, ax_vf):
        ax.grid(True, ls=":", alpha=0.50)
        ax.tick_params(labelsize=7.8)


def plan_hit_target(cfg: dict, valid_idx: int, *, y_count: int = 0, xz_count: int = 0) -> tuple[str | None, int | None, str]:
    del valid_idx
    mode = str(cfg.get("mode", "two_plane"))
    if mode in ("two_plane", "system"):
        hint = "ưu tiên Z/X để lấy fn2" if xz_count < y_count else ("ưu tiên Ngang Y để lấy fn1" if y_count < xz_count else "gõ tự do Y hoặc Z/X")
        return None, None, f"Y:{y_count}, Z/X:{xz_count} · {hint}"
    if mode == "one_plane":
        pl = str(cfg.get("plane", "Y")).upper()
        return (pl, None, "Đứng Z (K2/K3)" if pl == "Z" else ("Dọc X (K2/K3)" if pl == "X" else "Ngang Y (K1)"))
    j_num = max(1, min(6, int(cfg.get("joint", 1))))
    return None, j_num, f"Khớp K{j_num}"


# ---------------------------------------------------------------------------
# 6. CONTROLLER TAB 4B NHÚNG TRONG `robot_control.py` (DÙNG CHUNG STATUS 100 Hz)
# ---------------------------------------------------------------------------
class _VibMeasureController:
    """Quản lý trạng thái, bộ thu STATUS 100 Hz không mở COM thứ 2, bảng lượt gõ & đồ thị lazy."""

    def __init__(self, app, parent) -> None:
        self.app = app
        self.root = app.root
        self.parent = parent
        self.outer = tk.Frame(parent, bg=CLR_BG_APP)

        # Trạng thái đo (state machine ăn thẳng từng gói STATUS 100 Hz từ app_poll_once)
        self.phase: str = "IDLE"  # IDLE | BASELINE | WAIT_TRIG | CAPTURING
        self.cfg: dict[str, Any] | None = None
        self.valid_count: int = 0
        self.target_hits: int = 4
        self.y_count: int = 0
        self.xz_count: int = 0
        self.attempt_id: int = 0
        self.exp_plane: str | None = None
        self.exp_joint: int | None = None
        self.target_lbl: str = ""
        self._base_s: list[tuple[int, ...]] = []
        self._base_t0_ms: int | None = None
        self._base_enc: tuple[float, ...] | None = None
        self._ts_ms: list[int] = []
        self._encs: list[tuple[int, ...]] = []
        self._trig_up_ms: int = 0
        self._last_chunk_t: float = 0.0
        self._last_live_ui_t: float = 0.0
        self._last_up_ms: int | None = None
        self._fs_est: float = 100.0
        self._live_ref_enc: tuple[float, ...] | None = None
        self._epd_cache: tuple[float, ...] | None = None

        self.hit_records: list[dict[str, Any]] = []
        self._selected_hit_idx: int | None = None
        self.last_hits: tuple[list, list] | None = None
        self.last_res: dict[str, Any] | None = None
        self.last_summary: dict[str, Any] | None = None
        self.last_hmi_line: str = ""
        self.last_pose: tuple[float, ...] = POSE_PRESETS["write"]

        # Lazy Matplotlib
        self.fig = None
        self.canvas = None
        self._plot_host = None
        self._plot_placeholder = None

        self._build_ui()

    def _mk_btn(self, parent, text, cmd, *, bg=CLR_BG_HDR, fg=CLR_TEXT, bold=False, padx=7, pady=2, font_size=8):
        return tk.Button(
            parent,
            text=text,
            command=cmd,
            bg=bg,
            fg=fg,
            activebackground=bg,
            activeforeground=fg,
            font=("Segoe UI", font_size, "bold" if bold else "normal"),
            relief="solid",
            bd=1,
            cursor="hand2",
            padx=padx,
            pady=pady,
        )

    def _mk_card(self, parent, title: str):
        outer = tk.Frame(parent, bg=CLR_BG_CARD, highlightbackground=CLR_BORDER, highlightthickness=1)
        hdr = tk.Frame(outer, bg=CLR_BG_HDR)
        hdr.pack(fill="x")
        tk.Label(hdr, text=title, bg=CLR_BG_HDR, fg=CLR_TEXT, font=("Segoe UI", 8, "bold"), anchor="w", padx=7, pady=1).pack(side="left", fill="x", expand=True)
        tk.Frame(outer, bg=CLR_BORDER, height=1).pack(fill="x")
        body = tk.Frame(outer, bg=CLR_BG_CARD, padx=6, pady=3)
        body.pack(fill="both", expand=True)
        return outer, hdr, body

    def _build_ui(self) -> None:
        SVar = lambda v="": tk.StringVar(master=self.root, value=v)

        # Thanh trên gọn: 6 ô encoder sống + TCP Δ + badge kết nối dùng chung Tab 1
        top = tk.Frame(self.outer, bg=CLR_BG_CARD, highlightbackground=CLR_BORDER, highlightthickness=1, padx=6, pady=2)
        top.pack(fill="x", padx=6, pady=(3, 2))

        self.conn_badge_var = SVar("Chưa kết nối — kết nối COM ở Tab 1")
        self.lbl_conn_badge = tk.Label(top, textvariable=self.conn_badge_var, bg="#e2e8f0", fg=CLR_TEXT_SUB, font=("Segoe UI", 8, "bold"), padx=8, pady=1)
        self.lbl_conn_badge.pack(side="right", padx=(6, 0))

        tk.Label(top, text="Encoder:", bg=CLR_BG_CARD, fg=CLR_TEXT_SUB, font=("Segoe UI", 8, "bold")).pack(side="left", padx=(0, 4))
        self.live_j_vars = [SVar(f"K{j + 1}: +0.00° (0)") for j in range(6)]
        for sv in self.live_j_vars:
            tk.Label(top, textvariable=sv, bg=CLR_BG_HDR, fg=CLR_TEXT, font=("Consolas", 8), relief="solid", bd=1, padx=4, pady=1).pack(side="left", fill="x", expand=True, padx=1)
        self.live_tcp_var = SVar("TCP Δ: Y +0.00 · Z +0.00 · X +0.00 mm")
        tk.Label(top, textvariable=self.live_tcp_var, bg="#eff6ff", fg="#1e3a8a", font=("Consolas", 8, "bold"), relief="solid", bd=1, padx=5, pady=1).pack(side="left", padx=(4, 0))

        # Khu vực chính: Trái 47% | Phải 53%
        main = tk.Frame(self.outer, bg=CLR_BG_APP)
        main.pack(fill="both", expand=True, padx=6, pady=(0, 5))
        main.columnconfigure(0, weight=47, minsize=540)
        main.columnconfigure(1, weight=53, minsize=560)
        main.rowconfigure(0, weight=1)

        left = tk.Frame(main, bg=CLR_BG_APP)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        left.columnconfigure(0, weight=1)
        left.rowconfigure(0, weight=0)
        left.rowconfigure(1, weight=1)
        left.rowconfigure(2, weight=0)

        # === CARD 1: CẤU HÌNH ĐO ===
        c1, _, b1 = self._mk_card(left, "1. CẤU HÌNH ĐO GÕ XUNG (DÙNG CHUNG COM TAB 1)")
        c1.grid(row=0, column=0, sticky="ew", pady=(0, 3))

        self.mode_var = SVar("two_plane")
        self.plane_var = SVar("Y")
        self.joint_var = tk.IntVar(master=self.root, value=1)
        self.pose_var = SVar(POSE_CURRENT_LABEL)
        self.hits_var = SVar("4")
        self.dur_var = SVar("4.0")
        self.trig_var = SVar("2")
        self.auto_retry_var = tk.BooleanVar(master=self.root, value=True)

        m_row = tk.Frame(b1, bg=CLR_BG_CARD)
        m_row.pack(fill="x", pady=(0, 2))
        for ci in range(3):
            m_row.columnconfigure(ci, weight=1, uniform="vm_m3")
        self.mode_btns: dict[str, tk.Button] = {}
        for ci, (mk, ml) in enumerate((("two_plane", "Toàn hệ 2 phương (Y + Z/X)"), ("one_plane", "1 phương (Y / Z / X)"), ("joint", "Từng khớp (K1..K6)"))):
            btn = self._mk_btn(m_row, ml, lambda k=mk: self._set_mode(k), padx=4, pady=1, font_size=8)
            btn.grid(row=0, column=ci, sticky="ew", padx=(0 if ci == 0 else 2, 0 if ci == 2 else 2))
            self.mode_btns[mk] = btn

        self.sub_sel_frame = tk.Frame(b1, bg=CLR_BG_CARD, height=22)
        self.sub_sel_frame.pack(fill="x", pady=(0, 2))
        self.sub_sel_frame.pack_propagate(False)

        self._sub_two_plane = tk.Frame(self.sub_sel_frame, bg="#eff6ff", highlightbackground="#bfdbfe", highlightthickness=1)
        tk.Label(self._sub_two_plane, text="Đo tự do 2 phương (không chặn sai hướng): gõ Ngang Y (K1 → fn1) & Đứng Z / Dọc X (K2/K3 → fn2)", bg="#eff6ff", fg="#1e40af", font=("Segoe UI", 8), anchor="w", padx=6).pack(fill="both", expand=True)

        self._sub_one_plane = tk.Frame(self.sub_sel_frame, bg=CLR_BG_CARD)
        for ci in range(3):
            self._sub_one_plane.columnconfigure(ci, weight=1, uniform="vm_p3")
        self.plane_btns: dict[str, tk.Button] = {}
        for ci, (pk, pl) in enumerate(PLANE_CHOICES):
            btn = self._mk_btn(self._sub_one_plane, pl, lambda p=pk: self._set_plane(p), padx=4, pady=1, font_size=8)
            btn.grid(row=0, column=ci, sticky="ew", padx=(0 if ci == 0 else 2, 0 if ci == 2 else 2))
            self.plane_btns[pk] = btn

        self._sub_joint = tk.Frame(self.sub_sel_frame, bg=CLR_BG_CARD)
        tk.Label(self._sub_joint, text="Khớp:", bg=CLR_BG_CARD, fg=CLR_TEXT_SUB, font=("Segoe UI", 8, "bold")).pack(side="left", padx=(0, 4))
        self.joint_btns: dict[int, tk.Button] = {}
        for j in range(1, 7):
            btn = self._mk_btn(self._sub_joint, f"K{j}", lambda jj=j: self._set_joint(jj), padx=4, pady=1, font_size=8)
            btn.pack(side="left", fill="x", expand=True, padx=1)
            self.joint_btns[j] = btn

        p_row = tk.Frame(b1, bg=CLR_BG_CARD)
        p_row.pack(fill="x", pady=(0, 2))
        tk.Label(p_row, text="Tư thế đo:", bg=CLR_BG_CARD, fg=CLR_TEXT_SUB, font=("Segoe UI", 8, "bold")).pack(side="left", padx=(0, 5))
        self.cmb_pose = ttk.Combobox(p_row, textvariable=self.pose_var, values=POSE_LABELS, state="readonly")
        self.cmb_pose.pack(side="left", fill="x", expand=True)
        self.cmb_pose.bind("<<ComboboxSelected>>", lambda _e=None: self._on_pose_changed(), add="+")

        n_row = tk.Frame(b1, bg=CLR_BG_CARD)
        n_row.pack(fill="x", pady=(0, 2))
        param_specs = (
            ("Số cú ĐẠT:", self.hits_var, 3, "Số lượt gõ ĐẠT cần thu. Nếu đã có lượt cũ và nâng số này lên rồi bấm ĐO TIẾP, phần mềm giữ nguyên lượt cũ và đo bổ sung."),
            ("Thu (s):", self.dur_var, 4, "Thời gian thu sóng dao động tắt dần sau mỗi cú gõ (giây). Mặc định 4.0 s."),
            ("Ngưỡng (xung):", self.trig_var, 3, "Ngưỡng kích thu theo xung encoder 4000 CPR (1 xung = 1 tick; K1 ≈ 0.036 mm, K2 ≈ 0.009 mm, K3 ≈ 0.006 mm)."),
        )
        for lbl, var, w_e, tip in param_specs:
            lw = tk.Label(n_row, text=lbl, bg=CLR_BG_CARD, fg=CLR_TEXT_SUB, font=("Segoe UI", 8))
            lw.pack(side="left", padx=(0, 2))
            ew = ttk.Entry(n_row, textvariable=var, width=w_e, justify="center")
            ew.pack(side="left", padx=(0, 7))
            _hmi.attach_tooltip(lw, tip)
            _hmi.attach_tooltip(ew, tip)
        self.chk_auto_retry = tk.Checkbutton(n_row, text="Tự gõ lại nếu không đạt", variable=self.auto_retry_var, bg=CLR_BG_CARD, fg=CLR_TEXT, activebackground=CLR_BG_CARD, selectcolor="#ffffff", font=("Segoe UI", 8, "bold"), cursor="hand2")
        self.chk_auto_retry.pack(side="right")
        _hmi.attach_tooltip(self.chk_auto_retry, "Khi bật: cú quá nhẹ, gõ đúp, tắt quá nhanh hoặc nhiễu tự gắn [✗ GÕ LẠI] và tự chuẩn bị nền cho cú tiếp theo.")

        act1 = tk.Frame(b1, bg=CLR_BG_CARD)
        act1.pack(fill="x", pady=(0, 2))
        for ci in range(3):
            act1.columnconfigure(ci, weight=1, uniform="vm_a3")
        self.btn_start = self._mk_btn(act1, "▶ BẮT ĐẦU ĐO", self.on_start_measure, bg=CLR_SUCCESS, fg="#ffffff", bold=True, padx=6, pady=2, font_size=9)
        self.btn_stop = self._mk_btn(act1, "■ DỪNG ĐO", self.on_stop_measure, bg=CLR_DANGER, fg="#ffffff", bold=True, padx=6, pady=2, font_size=9)
        self.btn_demo = self._mk_btn(act1, "CHẠY THỬ DEMO", self.on_run_demo, bg=CLR_PRIMARY, fg="#ffffff", bold=True, padx=6, pady=2, font_size=9)
        self.btn_start.grid(row=0, column=0, sticky="ew", padx=(0, 3))
        self.btn_stop.grid(row=0, column=1, sticky="ew", padx=3)
        self.btn_demo.grid(row=0, column=2, sticky="ew", padx=(3, 0))

        act2 = tk.Frame(b1, bg=CLR_BG_CARD)
        act2.pack(fill="x", pady=(0, 2))
        for ci in range(4):
            act2.columnconfigure(ci, weight=1, uniform="vm_a4")
        for ci, (txt, cmd) in enumerate((("Mở CSV", lambda: self._file_action("open_csv")), ("Lưu CSV", lambda: self._file_action("save_csv")), ("Lưu PNG", lambda: self._file_action("save_png")), ("Xóa hết", self.on_clear_all))):
            self._mk_btn(act2, txt, cmd, padx=4, pady=1, font_size=8).grid(row=0, column=ci, sticky="ew", padx=(0 if ci == 0 else 2, 0 if ci == 3 else 2))

        self.banner_var = SVar("Kết nối COM ở Tab 1 → bấm [▶ BẮT ĐẦU ĐO], hoặc bấm [Mở CSV] / [CHẠY THỬ DEMO].")
        self.lbl_banner = tk.Label(b1, textvariable=self.banner_var, bg=CLR_BG_HDR, fg=CLR_TEXT, font=("Segoe UI", 8, "bold"), wraplength=520, justify="left", anchor="w", padx=6, pady=2, relief="solid", bd=1)
        self.lbl_banner.pack(fill="x", pady=(0, 2))
        b1.bind("<Configure>", lambda e: self.lbl_banner.configure(wraplength=max(300, e.width - 24)), add="+")
        self.prog = ttk.Progressbar(b1, mode="determinate", maximum=100.0)
        self.prog.pack(fill="x")

        # === CARD 2: BẢNG TỪNG CÚ GÕ ===
        c2, h2, b2 = self._mk_card(left, "2. BẢNG TỪNG CÚ GÕ (CẬP NHẬT TỨC THÌ)")
        c2.grid(row=1, column=0, sticky="nsew", pady=(0, 3))
        self.hit_count_var = SVar("Đạt: 0 · Gõ lại: 0")
        tk.Label(h2, textvariable=self.hit_count_var, bg=CLR_BG_HDR, fg=CLR_TEXT_SUB, font=("Segoe UI", 8, "bold"), padx=7).pack(side="right")

        tbl_btns = tk.Frame(b2, bg=CLR_BG_CARD)
        tbl_btns.pack(side="bottom", fill="x", pady=(2, 0))
        self._mk_btn(tbl_btns, "Dùng / Bỏ lượt chọn", self.on_toggle_selected_hit, padx=7, pady=1, font_size=8).pack(side="left", padx=(0, 5))
        self._mk_btn(tbl_btns, "Xóa các lượt GÕ LẠI", self.on_remove_retry_hits, padx=7, pady=1, font_size=8).pack(side="left")

        self.hit_detail_var = SVar("Bấm vào một dòng trong bảng để xem chi tiết sóng, phổ FFT và lý do đánh giá.")
        self.lbl_hit_detail = tk.Label(b2, textvariable=self.hit_detail_var, bg="#f8fafc", fg=CLR_TEXT_SUB, font=("Segoe UI", 8), anchor="w", justify="left", wraplength=510, padx=6, pady=1, relief="solid", bd=1)
        self.lbl_hit_detail.pack(side="bottom", fill="x", pady=(2, 0))
        b2.bind("<Configure>", lambda e: self.lbl_hit_detail.configure(wraplength=max(300, e.width - 30)), add="+")

        tbl_wrap = tk.Frame(b2, bg=CLR_BG_CARD)
        tbl_wrap.pack(side="top", fill="both", expand=True)
        cols = ("id", "plane", "amp", "fn", "zeta", "ts", "r2", "status")
        self.tree_hits = ttk.Treeview(tbl_wrap, columns=cols, show="headings", selectmode="browse", height=5)
        for cid, heading, w_c, mw_c, anc in (
            ("id", "#", 24, 22, "center"),
            ("plane", "Phương/Trục", 84, 78, "w"),
            ("amp", "Biên độ", 100, 96, "center"),
            ("fn", "fn (Hz)", 56, 52, "center"),
            ("zeta", "ζ", 44, 40, "center"),
            ("ts", "Lắng (s)", 64, 60, "center"),
            ("r2", "R²", 40, 36, "center"),
            ("status", "Kết quả", 66, 60, "center"),
        ):
            self.tree_hits.heading(cid, text=heading, anchor="center")
            self.tree_hits.column(cid, width=w_c, minwidth=mw_c, anchor=anc, stretch=(cid in ("plane", "amp", "status")))
        self.tree_hits.tag_configure("ok", background="#dcfce7", foreground="#14532d")
        self.tree_hits.tag_configure("warn", background="#fef9c3", foreground="#854d0e")
        self.tree_hits.tag_configure("retry", background="#fee2e2", foreground="#991b1b")
        self.tree_hits.tag_configure("excluded", background="#f1f5f9", foreground="#64748b")
        sb_y = ttk.Scrollbar(tbl_wrap, orient="vertical", command=self.tree_hits.yview)
        self.tree_hits.configure(yscrollcommand=sb_y.set)
        self.tree_hits.pack(side="left", fill="both", expand=True)
        sb_y.pack(side="right", fill="y")
        self.tree_hits.bind("<<TreeviewSelect>>", lambda _e=None: self._on_tree_select(), add="+")

        # === CARD 3: THÔNG SỐ BỎ VÀO TAB 3 ===
        c3, h3, b3 = self._mk_card(left, "3. THÔNG SỐ BỎ VÀO MÔ HÌNH (TAB 3 — CHỐNG RUNG PA7)")
        c3.grid(row=2, column=0, sticky="ew")
        self.btn_apply_tab3 = self._mk_btn(h3, "Áp thẳng vào Tab 3", self.on_apply_to_tab3, bg=CLR_SUCCESS, fg="#ffffff", bold=True, padx=8, pady=1, font_size=8)
        self.btn_apply_tab3.pack(side="right", padx=(3, 5), pady=2)
        self.btn_copy_tab3 = self._mk_btn(h3, "Chép thông số Tab 3", self.on_copy_hmi, bg="#eff6ff", fg=CLR_PRIMARY, bold=True, padx=7, pady=1, font_size=8)
        self.btn_copy_tab3.pack(side="right", padx=(4, 2), pady=2)

        self.m1_val_var = SVar("fn1 = — Hz · ζ1 = —")
        self.m1_st_var = SVar("Chưa đo (Y)")
        self.m2_val_var = SVar("fn2 = — Hz · ζ2 = —")
        self.m2_st_var = SVar("Cần gõ Z/X")
        for title_m, v_var, s_var, attr_lbl in (
            ("Mode 1 · Ngang Y (K1)", self.m1_val_var, self.m1_st_var, "lbl_m1_st"),
            ("Mode 2 · Dọc/Đứng Z/X", self.m2_val_var, self.m2_st_var, "lbl_m2_st"),
        ):
            row_m = tk.Frame(b3, bg="#f8fafc", highlightbackground=CLR_BORDER, highlightthickness=1, padx=5, pady=1)
            row_m.pack(fill="x", pady=(0, 2))
            lbl_st = tk.Label(row_m, textvariable=s_var, bg="#e2e8f0", fg=CLR_TEXT_SUB, font=("Segoe UI", 8, "bold"), padx=6, pady=0)
            lbl_st.pack(side="right", padx=(5, 0))
            tk.Label(row_m, text=title_m, bg="#f8fafc", fg=CLR_TEXT_SUB, font=("Segoe UI", 8, "bold"), width=19, anchor="w").pack(side="left")
            tk.Label(row_m, textvariable=v_var, bg="#f8fafc", fg=CLR_TEXT, font=("Consolas", 8, "bold"), anchor="w").pack(side="left", fill="x", expand=True, padx=(3, 3))
            setattr(self, attr_lbl, lbl_st)

        sh_row = tk.Frame(b3, bg=CLR_BG_CARD)
        sh_row.pack(fill="x", pady=(0, 2))
        for ci in range(3):
            sh_row.columnconfigure(ci, weight=1, uniform="vm_sh3")
        self.shaper_rec_var = SVar("2-Mode ZVD")
        self.shaper_delay_var = SVar("— / 511 ms")
        self.notch_q_var = SVar("4.5")
        for ci, (ctitle, cvar, attr_c, ctip) in enumerate((
            ("Shaper khuyên dùng", self.shaper_rec_var, "chip_shaper", "Kiểu bộ lọc Input Shaper phù hợp nhất với tần số vừa đo."),
            ("Trễ T (giới hạn 511 ms)", self.shaper_delay_var, "chip_delay", "Tổng độ trễ bộ lọc Input Shaper (ms). Bộ đệm STM32 giới hạn tối đa 511 ms."),
            ("Notch Q khuyên dùng", self.notch_q_var, "chip_q", "Hệ số phẩm chất Q khuyên dùng cho bộ lọc Notch trên Tab 3."),
        )):
            chip = tk.Frame(sh_row, bg=CLR_BG_HDR, highlightbackground=CLR_BORDER, highlightthickness=1, padx=5, pady=1)
            chip.grid(row=0, column=ci, sticky="ew", padx=(0 if ci == 0 else 3, 0 if ci == 2 else 3))
            lc1 = tk.Label(chip, text=ctitle, bg=CLR_BG_HDR, fg=CLR_TEXT_MUTED, font=("Segoe UI", 7), anchor="w")
            lc1.pack(fill="x")
            lc2 = tk.Label(chip, textvariable=cvar, bg=CLR_BG_HDR, fg=CLR_TEXT, font=("Segoe UI", 8, "bold"), anchor="w")
            lc2.pack(fill="x")
            for w_t in (chip, lc1, lc2):
                _hmi.attach_tooltip(w_t, ctip)
            setattr(self, attr_c, (chip, lc2))

        self.pose_note_var = SVar("")
        self.lbl_pose_note = tk.Label(b3, textvariable=self.pose_note_var, bg="#dcfce7", fg="#14532d", font=("Segoe UI", 8, "bold"), anchor="w", justify="left", wraplength=520, padx=6, pady=1, relief="solid", bd=1)
        self.lbl_pose_note.pack(fill="x")
        b3.bind("<Configure>", lambda e: self.lbl_pose_note.configure(wraplength=max(300, e.width - 20)), add="+")

        # === CỘT PHẢI: 3 TẦNG BIỂU ĐỒ (LAZY MATPLOTLIB) ===
        right, _, rb = self._mk_card(main, "BIỂU ĐỒ DAO ĐỘNG, PHỔ FFT, 6 KHỚP & ĐỘ NHẠY V(f)")
        right.grid(row=0, column=1, sticky="nsew")
        self._plot_host = rb
        self._plot_placeholder = tk.Label(
            rb,
            text="Biểu đồ 3 tầng (Dao động · Phổ FFT · 6 khớp · Độ nhạy V(f))\nsẽ tự khởi tạo khi mở Tab 4b, bấm [Mở CSV], [CHẠY THỬ DEMO] hoặc [▶ BẮT ĐẦU ĐO].",
            bg=CLR_BG_HDR,
            fg=CLR_TEXT_MUTED,
            font=_hmi.FONT_UI,
            justify="center",
        )
        self._plot_placeholder.pack(fill="both", expand=True)

        self._set_mode("two_plane")
        self._set_plane("Y")
        self._set_joint(1)
        self._refresh_pose_advisory()

    def ensure_canvas(self) -> None:
        """Khởi tạo Figure/Canvas Matplotlib theo kiểu lười — không gọi lúc startup `robot_control.py`."""
        if self.canvas is not None:
            return
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure

        if self._plot_placeholder is not None:
            with suppress(Exception):
                self._plot_placeholder.destroy()
            self._plot_placeholder = None
        self.fig = Figure(figsize=(7.2, 6.2), dpi=96, facecolor="#ffffff")
        self.fig.subplots_adjust(left=0.095, right=0.975, top=0.94, bottom=0.07)
        self.canvas = FigureCanvasTkAgg(self.fig, master=self._plot_host)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self.app._vm_fig = self.fig
        self._render_current_charts()

    def close_canvas(self) -> None:
        """Hủy mọi lịch vẽ idle_draw của FigureCanvasTkAgg và giải phóng Figure sạch sẽ trước khi đóng Tk."""
        cv = self.canvas
        if cv is not None:
            idle_id = getattr(cv, "_idle_draw_id", None)
            if idle_id:
                with suppress(Exception):
                    self.root.after_cancel(idle_id)
                with suppress(Exception):
                    cv._idle_draw_id = None
            with suppress(Exception):
                cv.get_tk_widget().destroy()
            self.canvas = None
        if self.fig is not None:
            with suppress(Exception):
                import matplotlib.pyplot as _plt
                _plt.close(self.fig)
            self.fig = None
        self.app._vm_fig = None

    # -----------------------------------------------------------------------
    # TRẠNG THÁI ĐO & DÙNG CHUNG KẾT NỐI
    # -----------------------------------------------------------------------
    def is_active(self) -> bool:
        return self.phase != "IDLE"

    def _set_measuring_ui(self, active: bool) -> None:
        if active:
            self.btn_start.configure(text="↻ ĐO LẠI / ĐO TIẾP", bg=CLR_PRIMARY, fg="#ffffff")
        else:
            self.btn_start.configure(text="▶ BẮT ĐẦU ĐO", bg=CLR_SUCCESS, fg="#ffffff")

    def _set_banner(self, kind: str, msg: str, prog: float | None = None) -> None:
        palette = {
            "idle": (CLR_BG_HDR, CLR_TEXT),
            "wait": (CLR_WARN, "#ffffff"),
            "run": (CLR_PRIMARY, "#ffffff"),
            "done": (CLR_SUCCESS, "#ffffff"),
            "warn": ("#fef3c7", "#92400e"),
            "retry": (CLR_DANGER, "#ffffff"),
        }
        bg, fg = palette.get(kind, (CLR_BG_HDR, CLR_TEXT))
        self.banner_var.set(msg)
        self.lbl_banner.configure(bg=bg, fg=fg)
        if prog is not None:
            self.prog["value"] = float(prog)

    def _notify_minor(self, kind: str, msg: str) -> None:
        if self.is_active():
            self.hit_detail_var.set(msg)
            bg, fg = ("#fef3c7", "#92400e") if kind == "warn" else (("#dcfce7", "#14532d") if kind == "done" else ("#f8fafc", CLR_TEXT_SUB))
            self.lbl_hit_detail.configure(bg=bg, fg=fg)
            return
        self._set_banner(kind, msg)

    def sync_connection_state(self, connected: bool) -> None:
        if connected:
            self.conn_badge_var.set(f"ĐÃ KẾT NỐI · fs={self._fs_est:.1f} Hz")
            self.lbl_conn_badge.configure(bg=CLR_SUCCESS, fg="#ffffff")
        else:
            self._live_ref_enc = None
            self._last_up_ms = None
            self.conn_badge_var.set("Chưa kết nối — kết nối COM ở Tab 1")
            self.lbl_conn_badge.configure(bg="#e2e8f0", fg=CLR_TEXT_SUB)

    def _set_mode(self, mk: str) -> None:
        mk = "two_plane" if mk == "system" else mk
        self.mode_var.set(mk)
        for k, b in self.mode_btns.items():
            act = k == mk
            b.configure(bg=CLR_SLATE if act else CLR_BG_HDR, fg="#ffffff" if act else CLR_TEXT, font=("Segoe UI", 8, "bold" if act else "normal"))
        for frm in (self._sub_two_plane, self._sub_one_plane, self._sub_joint):
            frm.pack_forget()
        (self._sub_two_plane if mk == "two_plane" else (self._sub_one_plane if mk == "one_plane" else self._sub_joint)).pack(fill="both", expand=True)
        self._set_joint(int(self.joint_var.get()))

    def _set_plane(self, pk: str) -> None:
        self.plane_var.set(pk)
        for k, b in self.plane_btns.items():
            act = k == pk
            b.configure(bg=CLR_PRIMARY if act else CLR_BG_HDR, fg="#ffffff" if act else CLR_TEXT, font=("Segoe UI", 8, "bold" if act else "normal"))

    def _set_joint(self, j: int) -> None:
        self.joint_var.set(int(j))
        is_j = self.mode_var.get() == "joint"
        for k, b in self.joint_btns.items():
            act = is_j and (k == int(j))
            b.configure(bg=CLR_PRIMARY if act else CLR_BG_HDR, fg="#ffffff" if act else (CLR_TEXT if is_j else "#94a3b8"), state="normal" if is_j else "disabled")

    def _resolve_active_pose(self) -> tuple[float, ...]:
        raw_p = self.pose_var.get()
        rob_q = self.app._get_current_robot_angles_deg() if callable(getattr(self.app, "_get_current_robot_angles_deg", None)) else POSE_PRESETS["write"]
        return parse_pose_arg(raw_p, robot_pose=rob_q)

    def _on_pose_changed(self) -> None:
        with suppress(Exception):
            self.last_pose = self._resolve_active_pose()
        self._refresh_pose_advisory()
        if self.hit_records:
            self._refresh_summary_and_charts()

    def _refresh_pose_advisory(self) -> None:
        pk = detect_pose_key(self.last_pose)
        if pk == "home":
            self.pose_note_var.set("⚠ Tư thế Home (vai dựng 90°): fn2 thường cao hơn ~20–30% so với lúc viết — nên đo ở 'Tâm viết' để áp Tab 3!")
            self.lbl_pose_note.configure(bg="#fef3c7", fg="#92400e")
        elif pk == "write":
            self.pose_note_var.set("✓ Tư thế Tâm viết chuẩn (0, 70, -12, 0, -75, 0) — thông số áp trực tiếp vào Tab 3 (Chống rung PA7).")
            self.lbl_pose_note.configure(bg="#dcfce7", fg="#14532d")
        elif pk == "reach":
            self.pose_note_var.set("ℹ Tư thế Viết xa (0, 55, -5, 0, -50, 0) — phản ánh tần số riêng cận dưới khi vươn xa trên mặt giấy.")
            self.lbl_pose_note.configure(bg="#eff6ff", fg="#1e40af")
        else:
            q_txt = ", ".join(f"{v:g}" for v in self.last_pose)
            self.pose_note_var.set(f"ℹ Tư thế đo theo robot hiện tại ({q_txt})°.")
            self.lbl_pose_note.configure(bg=CLR_BG_HDR, fg=CLR_TEXT_SUB)

    def _read_cfg(self) -> dict[str, Any]:
        q0 = self._resolve_active_pose()
        return {
            "mode": self.mode_var.get(),
            "plane": self.plane_var.get(),
            "joint": int(self.joint_var.get()),
            "hits": max(1, min(30, int(float(self.hits_var.get() or 4)))),
            "dur": max(1.0, min(10.0, float(self.dur_var.get() or 4.0))),
            "trig": max(1, min(500, int(float(self.trig_var.get() or 2)))),
            "auto_retry": bool(self.auto_retry_var.get()),
            "q0": q0,
        }

    def _wait_banner_text(self) -> str:
        if self.cfg and str(self.cfg.get("mode", "two_plane")) in ("two_plane", "system"):
            pref = "ưu tiên Z/X để lấy fn2" if self.xz_count < self.y_count else ("ưu tiên Ngang Y để lấy fn1" if self.y_count < self.xz_count else "gõ tự do Y hoặc Z/X")
            return f"SẴN SÀNG (Đạt {self.valid_count}/{self.target_hits} · Y:{self.y_count}, Z/X:{self.xz_count}) — Gõ Ngang Y hoặc Đứng Z/Dọc X ({pref})!"
        return f"SẴN SÀNG (Đạt {self.valid_count}/{self.target_hits} · {self.target_lbl}) — GÕ DỨT KHOÁT 1 CÁI RỒI RÚT TAY!"

    def on_start_measure(self) -> bool:
        if not self.app._is_link_open():
            self._set_banner("warn", "Chưa kết nối STM32! Hãy kết nối COM ở Tab 1 rồi bấm [▶ BẮT ĐẦU ĐO], hoặc dùng [Mở CSV] / [CHẠY THỬ DEMO].", 0.0)
            return False
        if self.app._is_motion_busy():
            self._set_banner("warn", "CHẶN ĐO GÕ XUNG: Robot đang chạy quỹ đạo / chạy tay / quay trục K6 — hãy dừng chuyển động trước!", 0.0)
            return False
        try:
            cfg = self._read_cfg()
        except Exception as exc:
            self._set_banner("warn", f"Thông số đo không hợp lệ: {exc}", 0.0)
            return False

        self.ensure_canvas()
        valid_recs = [r for r in self.hit_records if not bool(r.get("excluded", False))]
        cur_valid = len(valid_recs)
        req_hits = int(cfg["hits"])
        self.valid_count = cur_valid
        self.target_hits = req_hits if (0 < cur_valid < req_hits) else (cur_valid + req_hits if cur_valid >= req_hits else req_hits)
        self.y_count = sum(1 for r in valid_recs if r.get("plane") == "Y")
        self.xz_count = sum(1 for r in valid_recs if r.get("plane") == "XZ")
        self.attempt_id = max((int(r.get("hit_id", 0)) for r in self.hit_records), default=0)
        self.cfg = cfg
        self.last_pose = cfg["q0"]
        self._refresh_pose_advisory()

        self.phase = "BASELINE"
        self._base_s = []
        self._base_t0_ms = None
        self._base_enc = None
        self._ts_ms = []
        self._encs = []
        self.exp_plane, self.exp_joint, self.target_lbl = plan_hit_target(cfg, self.valid_count, y_count=self.y_count, xz_count=self.xz_count)
        self._set_measuring_ui(True)
        self._set_banner(
            "warn",
            f"Đang lấy nền tĩnh (Đạt {self.valid_count}/{self.target_hits} · {self.target_lbl}) — giữ yên robot 0.4 s...",
            100.0 * self.valid_count / max(self.target_hits, 1),
        )
        self.app._log(f"Bắt đầu đo gõ xung Tab 4b (mục tiêu {self.target_hits} cú ĐẠT · tư thế {self.pose_var.get()})", "CHỐNG RUNG")
        return True

    def stop_measure(self, reason: str = "Đã dừng phiên đo hiện tại.") -> None:
        was_active = self.is_active()
        self.phase = "IDLE"
        self.cfg = None
        self._base_s = []
        self._ts_ms = []
        self._encs = []
        self._set_measuring_ui(False)
        if was_active:
            self._set_banner("idle", reason, 0.0)

    def on_stop_measure(self) -> None:
        self.stop_measure("Đã dừng phiên đo gõ xung.")

    # -----------------------------------------------------------------------
    # HOOK NHẬN GÓI STATUS 100 Hz TRỰC TIẾP TỪ `app_poll_once` (< 10 us KHI IDLE)
    # -----------------------------------------------------------------------
    def on_status_packet(self, uptime_ms: int, enc6: tuple[int, ...]) -> None:
        up_i = int(uptime_ms)
        if self._last_up_ms is not None:
            dt_ms = (up_i - self._last_up_ms) & 0xFFFFFFFF
            if 1 <= dt_ms <= 200:
                self._fs_est = 0.85 * self._fs_est + 0.15 * (1000.0 / float(dt_ms))
        self._last_up_ms = up_i

        # Cập nhật thanh Encoder sống (~10 Hz khi đang hiển thị Tab 4b hoặc đang đo)
        now = time.monotonic()
        if (now - self._last_live_ui_t) >= 0.10:
            self._last_live_ui_t = now
            self.conn_badge_var.set(f"ĐÃ KẾT NỐI · fs={self._fs_est:.1f} Hz")
            self.lbl_conn_badge.configure(bg=CLR_SUCCESS, fg="#ffffff")
            if self.phase != "IDLE" or self.outer.winfo_ismapped():
                if self._epd_cache is None:
                    self._epd_cache = _enc_per_deg()
                epd = self._epd_cache
                for j in range(6):
                    self.live_j_vars[j].set(f"K{j + 1}: {enc6[j] / epd[j]:+6.2f}° ({enc6[j]})")
                if self._live_ref_enc is None:
                    self._live_ref_enc = tuple(float(v) for v in enc6)
                with suppress(Exception):
                    import numpy as np

                    _, tcp2 = counts_to_q_and_tcp(np.asarray([self._live_ref_enc, enc6], dtype=np.float64), self.last_pose)
                    d_tcp = tcp2[1] - tcp2[0]
                    self.live_tcp_var.set(f"TCP Δ: Y {d_tcp[1]:+5.2f} · Z {d_tcp[2]:+5.2f} · X {d_tcp[0]:+5.2f} mm")

        # Đường nhanh khi không đo: < 10 µs
        if self.phase == "IDLE" or self.cfg is None:
            return

        if self.phase == "BASELINE":
            if self._base_t0_ms is None:
                self._base_t0_ms = up_i
            self._base_s.append(tuple(int(v) for v in enc6))
            el_ms = (up_i - self._base_t0_ms) & 0xFFFFFFFF
            if el_ms >= 400 and len(self._base_s) >= 3:
                cols_s = [sorted(row[j] for row in self._base_s) for j in range(6)]
                mid = len(self._base_s) // 2
                self._base_enc = tuple(float(cols_s[j][mid]) for j in range(6))
                self.phase = "WAIT_TRIG"
                self._ts_ms = []
                self._encs = []
                self.exp_plane, self.exp_joint, self.target_lbl = plan_hit_target(self.cfg, self.valid_count, y_count=self.y_count, xz_count=self.xz_count)
                self._set_banner("wait", self._wait_banner_text(), 100.0 * self.valid_count / max(self.target_hits, 1))
            return

        if self.phase == "WAIT_TRIG" and self._base_enc is not None:
            if self.exp_joint is not None:
                ji = self.exp_joint - 1
                delta_tr = abs(float(enc6[ji]) - self._base_enc[ji])
            else:
                delta_tr = max(abs(float(enc6[j]) - self._base_enc[j]) for j in range(6))
            if delta_tr >= float(self.cfg["trig"]):
                self.phase = "CAPTURING"
                self._trig_up_ms = up_i
                self._last_chunk_t = now
                self._ts_ms = [up_i]
                self._encs = [tuple(int(v) for v in enc6)]
                self._set_banner("run", f"ĐANG THU DAO ĐỘNG (Đạt {self.valid_count}/{self.target_hits} · {self.target_lbl}) — GIỮ YÊN ROBOT!", 2.0)
            return

        if self.phase == "CAPTURING":
            self._ts_ms.append(up_i)
            self._encs.append(tuple(int(v) for v in enc6))
            elapsed_s = ((up_i - self._trig_up_ms) & 0xFFFFFFFF) * 1e-3
            dur_s = float(self.cfg["dur"])
            if (now - self._last_chunk_t) >= 0.18 and len(self._ts_ms) >= 4:
                self._last_chunk_t = now
                import numpy as np

                t_cur = (np.asarray(self._ts_ms, dtype=np.float64) - float(self._ts_ms[0])) * 1e-3
                e_cur = np.asarray(self._encs, dtype=np.float64)
                self._render_current_charts(live_chunk=(t_cur, e_cur, self.target_lbl))
                self.prog["value"] = min(99.0, 100.0 * elapsed_s / max(dur_s, 0.2))
            if elapsed_s >= dur_s:
                self._finalize_captured_hit(up_i)

    def _finalize_captured_hit(self, cur_up_ms: int) -> None:
        import numpy as np

        cfg = self.cfg
        if cfg is None:
            return
        t_arr = (np.asarray(self._ts_ms, dtype=np.float64) - float(self._ts_ms[0])) * 1e-3
        enc_arr = np.asarray(self._encs, dtype=np.float64)
        self.attempt_id += 1
        try:
            hit_rec = analyze_single_hit(t_arr, enc_arr, cfg["q0"], hit_id=self.attempt_id, expected_plane=self.exp_plane, expected_joint=self.exp_joint)
        except Exception as exc:
            hit_rec = {
                "hit_id": self.attempt_id,
                "t_s": t_arr,
                "enc": enc_arr,
                "tu": t_arr,
                "eu": enc_arr,
                "fs_hz": self._fs_est,
                "p2p_all_ticks": tuple(float(v) for v in np.ptp(enc_arr, axis=0)),
                "dom_joint": 1,
                "dom_p2p_ticks": 0.0,
                "dom_p2p_deg": 0.0,
                "tcp_p2p_mm": (0.0, 0.0, 0.0),
                "dom_tcp_mm": 0.0,
                "plane": self.exp_plane or "Y",
                "plane_label": self.target_lbl,
                "fn_hz": 0.0,
                "zeta": 0.0,
                "r2": 0.0,
                "settling_s": 0.0,
                "snr_db": 0.0,
                "double_hit": False,
                "status": "RETRY",
                "badge": "✗ GÕ LẠI",
                "reason": f"Lỗi mẫu tín hiệu ({exc}) — giữ yên rồi gõ lại!",
                "excluded": True,
            }

        is_retry = (hit_rec.get("status") == "RETRY") and bool(cfg.get("auto_retry", True))
        self.hit_records.append(hit_rec)
        self._rebuild_hits_tree(select_index=len(self.hit_records) - 1)
        self._refresh_summary_and_charts()

        if is_retry:
            with suppress(Exception):
                self.root.bell()
            self.phase = "BASELINE"
            self._base_s = []
            self._base_t0_ms = cur_up_ms
            self._set_banner("retry", f"✗ GÕ LẠI ({hit_rec.get('plane_label', self.target_lbl)}): {hit_rec['reason']} (Chờ 0.4 s...)", 100.0 * self.valid_count / max(self.target_hits, 1))
            return

        self.valid_count += 1
        if hit_rec.get("plane") == "Y":
            self.y_count += 1
        elif hit_rec.get("plane") == "XZ":
            self.xz_count += 1

        if self.valid_count < self.target_hits:
            self.phase = "BASELINE"
            self._base_s = []
            self._base_t0_ms = cur_up_ms
            _, _, nxt = plan_hit_target(cfg, self.valid_count, y_count=self.y_count, xz_count=self.xz_count)
            self._set_banner("warn", f"{hit_rec['badge']} lượt đạt {self.valid_count}/{self.target_hits} (fn={hit_rec['fn_hz']:.2f} Hz)! Chuẩn bị lượt tiếp ({nxt})...", 100.0 * self.valid_count / max(self.target_hits, 1))
            return

        # Hoàn tất phiên đo
        self.phase = "IDLE"
        self.cfg = None
        self._set_measuring_ui(False)
        sm = self.last_summary or {}
        self._set_banner("done", f"HOÀN TẤT PHIÊN ĐO ({sm.get('n_active', 0)} lượt ĐẠT)! Bấm [Áp thẳng vào Tab 3] để nạp vào Chống rung PA7.", 100.0)
        self.app._log(f"Hoàn tất đo gõ xung Tab 4b: {sm.get('hmi_line', '')}", "CHỐNG RUNG")

    # -----------------------------------------------------------------------
    # BẢNG LƯỢT GÕ, TỔNG HỢP, CSV, DEMO & ÁP THẲNG VÀO TAB 3
    # -----------------------------------------------------------------------
    def _hit_row_values_and_tag(self, rec: dict[str, Any]) -> tuple[tuple[str, ...], str]:
        st, excl = str(rec.get("status", "OK")), bool(rec.get("excluded", False))
        badge, tag = ("✗ GÕ LẠI", "retry") if st == "RETRY" else (("— Bỏ", "excluded") if excl else (("! Nhẹ", "warn") if st == "WARN" else ("✓ ĐẠT", "ok")))
        vals = (
            str(int(rec["hit_id"])),
            str(rec.get("plane_label", f"K{rec.get('dom_joint', 1)}")),
            f"{float(rec['dom_p2p_ticks']):.0f} xung · {float(rec['dom_tcp_mm']):.2f}mm",
            f"{float(rec['fn_hz']):.2f}" if float(rec.get("fn_hz", 0.0)) > 0 else "—",
            f"{float(rec['zeta']):.3f}" if float(rec.get("zeta", 0.0)) > 0 else "—",
            f"{float(rec['settling_s']):.2f}" if float(rec.get("settling_s", 0.0)) > 0 else "—",
            f"{float(rec['r2']):.2f}",
            badge,
        )
        return vals, tag

    def _rebuild_hits_tree(self, *, select_index: int | None = None) -> None:
        tree = self.tree_hits
        for iid in tree.get_children():
            tree.delete(iid)
        for idx, rec in enumerate(self.hit_records):
            vals, tag = self._hit_row_values_and_tag(rec)
            tree.insert("", "end", iid=str(idx), values=vals, tags=(tag,))
        n_ok = sum(1 for r in self.hit_records if not r.get("excluded", False))
        n_ret = sum(1 for r in self.hit_records if r.get("status") == "RETRY")
        self.hit_count_var.set(f"Đạt: {n_ok} · Gõ lại: {n_ret}")
        if not self.hit_records:
            self._selected_hit_idx = None
            self.hit_detail_var.set("Chưa có lượt gõ nào — bấm [▶ BẮT ĐẦU ĐO], [Mở CSV] hoặc [CHẠY THỬ DEMO].")
            self.lbl_hit_detail.configure(bg="#f8fafc", fg=CLR_TEXT_SUB)
            return
        if select_index is None:
            select_index = self._selected_hit_idx if (self._selected_hit_idx is not None and 0 <= self._selected_hit_idx < len(self.hit_records)) else (len(self.hit_records) - 1)
        select_index = max(0, min(len(self.hit_records) - 1, select_index))
        self._selected_hit_idx = select_index
        tree.selection_set(str(select_index))
        tree.see(str(select_index))
        self._update_selected_hit_detail()

    def _update_selected_hit_detail(self) -> None:
        if self._selected_hit_idx is None or not (0 <= self._selected_hit_idx < len(self.hit_records)):
            return
        rec = self.hit_records[self._selected_hit_idx]
        st = str(rec.get("status", "OK"))
        shift = float(rec.get("static_shift_tk", 0.0))
        self.hit_detail_var.set(f"Lượt #{rec['hit_id']} · {rec['plane_label']} · Lệch tĩnh {shift:+.0f} xung: {rec.get('reason', '')}")
        bg, fg = ("#fee2e2", "#991b1b") if st == "RETRY" else (("#f1f5f9", "#475569") if rec.get("excluded", False) else (("#fef9c3", "#854d0e") if st == "WARN" else ("#dcfce7", "#14532d")))
        self.lbl_hit_detail.configure(bg=bg, fg=fg)

    def _on_tree_select(self) -> None:
        sel = self.tree_hits.selection()
        if not sel:
            return
        with suppress(ValueError):
            idx = int(sel[0])
            if 0 <= idx < len(self.hit_records):
                self._selected_hit_idx = idx
                self._update_selected_hit_detail()
                self._render_current_charts()

    def _refresh_summary_and_charts(self, *, live_chunk=None) -> None:
        import numpy as np

        summary = summarize_modal_params(self.hit_records, q0_deg=self.last_pose, compute_vf=True)
        self.last_summary = summary
        self.last_hmi_line = str(summary["hmi_line"])

        if summary["fn1_measured"]:
            self.m1_val_var.set(f"fn1 = {summary['fn1_hz']:.3f} Hz · ζ1 = {summary['zeta1']:.3f}")
            self.m1_st_var.set(f"✓ Đã đo {summary['fn1_count']} lượt")
            self.lbl_m1_st.configure(bg="#dcfce7", fg="#14532d")
        else:
            self.m1_val_var.set(f"fn1 = {PA7_THEORY_HZ[0]:.3f} Hz (tạm) · ζ1 = {PA7_THEORY_ZETA[0]:.3f}")
            self.m1_st_var.set("Chưa đo (gõ Y)")
            self.lbl_m1_st.configure(bg="#fef3c7", fg="#92400e")

        if summary["fn2_measured"]:
            self.m2_val_var.set(f"fn2 = {summary['fn2_hz']:.3f} Hz · ζ2 = {summary['zeta2']:.3f}")
            self.m2_st_var.set(f"✓ Đã đo {summary['fn2_count']} lượt")
            self.lbl_m2_st.configure(bg="#dcfce7", fg="#14532d")
        else:
            self.m2_val_var.set(f"fn2 = {PA7_THEORY_HZ[1]:.3f} Hz (tạm) · ζ2 = {PA7_THEORY_ZETA[1]:.3f}")
            self.m2_st_var.set("Cần gõ Z/X")
            self.lbl_m2_st.configure(bg="#fef3c7", fg="#92400e")

        self.shaper_rec_var.set(str(summary["shaper_name"]))
        self.shaper_delay_var.set(f"{float(summary['delay_ms']):.1f} / 511 ms")
        d_chip, d_lbl = self.chip_delay
        if summary["delay_over_limit"]:
            d_chip.configure(bg="#fee2e2", highlightbackground=CLR_DANGER)
            d_lbl.configure(bg="#fee2e2", fg="#991b1b")
        else:
            d_chip.configure(bg=CLR_BG_HDR, highlightbackground=CLR_BORDER)
            d_lbl.configure(bg=CLR_BG_HDR, fg=CLR_SUCCESS if summary["n_active"] > 0 else CLR_TEXT)
        self.notch_q_var.set(f"{float(summary['notch_q']):.1f}")

        self.last_hits = ([np.asarray(r["t_s"], dtype=np.float64) for r in self.hit_records], [np.asarray(r["enc"], dtype=np.float64) for r in self.hit_records]) if self.hit_records else None
        self._refresh_pose_advisory()
        self._render_current_charts(live_chunk=live_chunk)

    def _render_current_charts(self, *, live_chunk=None) -> None:
        if self.canvas is None or self.fig is None:
            return
        cur_hit = self.hit_records[self._selected_hit_idx] if (self._selected_hit_idx is not None and 0 <= self._selected_hit_idx < len(self.hit_records)) else None
        render_figure_results(self.fig, self.last_res, selected_hit=cur_hit, hit_records=self.hit_records, summary=self.last_summary, live_chunk=live_chunk)
        self.canvas.draw_idle()

    def on_toggle_selected_hit(self) -> None:
        if self._selected_hit_idx is None or not (0 <= self._selected_hit_idx < len(self.hit_records)):
            self._notify_minor("warn", "Hãy chọn 1 dòng trong bảng để bật/tắt đưa vào tính toán.")
            return
        rec = self.hit_records[self._selected_hit_idx]
        rec["excluded"] = not bool(rec.get("excluded", False))
        self._rebuild_hits_tree(select_index=self._selected_hit_idx)
        self._refresh_summary_and_charts()
        self._notify_minor("done", f"Lượt #{rec['hit_id']} {'đã BỎ khỏi' if rec['excluded'] else 'đã DÙNG lại trong'} tính toán.")

    def on_remove_retry_hits(self) -> None:
        before = len(self.hit_records)
        self.hit_records = [r for r in self.hit_records if r.get("status") != "RETRY"]
        removed = before - len(self.hit_records)
        if removed <= 0:
            self._notify_minor("idle", "Không có lượt GÕ LẠI nào để xóa.")
            return
        self._rebuild_hits_tree(select_index=len(self.hit_records) - 1 if self.hit_records else None)
        self._refresh_summary_and_charts()
        self._notify_minor("done", f"Đã xóa {removed} lượt GÕ LẠI khỏi bảng.")

    def on_clear_all(self) -> None:
        self.hit_records.clear()
        self._selected_hit_idx = None
        self.last_hits = None
        self.last_res = None
        self._rebuild_hits_tree()
        if self.canvas is not None:
            self._refresh_summary_and_charts()
        self._notify_minor("idle", "Đã xóa toàn bộ dữ liệu đo.")

    def _display_analysis(self, ht: list, he: list, mode: str, joint: int, q0_deg: tuple[float, ...], tag_msg: str) -> None:
        self.ensure_canvas()
        self.last_pose = tuple(float(x) for x in q0_deg)
        self.last_res = analyze_joint_hits(ht, he, max(0, min(5, joint - 1)), q0_deg=self.last_pose) if mode == "joint" else analyze_system_fdd(ht, he, self.last_pose)
        self.hit_records = list(self.last_res.get("hit_records", []))
        valid_idxs = [i for i, r in enumerate(self.hit_records) if not r.get("excluded", False)]
        best_idx = max(valid_idxs, key=lambda i: float(self.hit_records[i]["dom_p2p_ticks"])) if valid_idxs else (len(self.hit_records) - 1 if self.hit_records else None)
        self._rebuild_hits_tree(select_index=best_idx)
        self._refresh_summary_and_charts()
        sm = self.last_summary or {}
        if sm.get("fn1_measured") and sm.get("fn2_measured"):
            msg_s = f"{tag_msg} Đủ 2 phương: fn1={sm['fn1_hz']:.2f} Hz (Y), fn2={sm['fn2_hz']:.2f} Hz (Z/X)."
        elif sm.get("fn1_measured"):
            msg_s = f"{tag_msg} Đã đo fn1={sm['fn1_hz']:.2f} Hz (Y) — còn thiếu phương Z/X để đo fn2!"
        elif sm.get("fn2_measured"):
            msg_s = f"{tag_msg} Đã đo fn2={sm['fn2_hz']:.2f} Hz (Z/X) — còn thiếu phương Ngang Y để đo fn1!"
        else:
            msg_s = f"{tag_msg} Chưa có cú gõ đạt chuẩn — kiểm tra lại lực gõ!"
        self._set_banner("done" if sm.get("n_active", 0) > 0 else "warn", msg_s, 100.0)

    def load_csv_file(self, path: str) -> dict[str, Any] | None:
        ht, he, q0_csv = load_hits_csv_with_pose(path)
        cfg = self._read_cfg()
        q0_use = q0_csv if q0_csv is not None else cfg["q0"]
        pk = detect_pose_key(q0_use)
        if pk == "home":
            self.pose_var.set(POSE_LABELS[2])
        elif pk == "write":
            self.pose_var.set(POSE_LABELS[1])
        elif pk == "reach":
            self.pose_var.set(POSE_LABELS[3])
        self._display_analysis(ht, he, cfg["mode"], cfg["joint"], q0_use, f"ĐÃ MỞ CSV ({os.path.basename(path)})!")
        return self.last_summary

    def on_run_demo(self) -> dict[str, Any] | None:
        cfg = self._read_cfg()
        ht, he = generate_demo_data(cfg["q0"], 100.0, cfg["dur"], cfg["hits"], mode=cfg["mode"], plane=cfg.get("plane"), joint=cfg.get("joint"))
        self._display_analysis(ht, he, cfg["mode"], cfg["joint"], cfg["q0"], "ĐO XONG (DEMO 100 Hz)!")
        return self.last_summary

    def _file_action(self, act: str) -> None:
        if act == "save_csv":
            if not self.last_hits:
                self._notify_minor("warn", "Chưa có dữ liệu để lưu CSV!")
                return
            fp = filedialog.asksaveasfilename(parent=self.root, title="Lưu CSV đo rung", defaultextension=".csv", filetypes=[("CSV", "*.csv")])
            if fp:
                save_hits_csv(fp, self.last_hits[0], self.last_hits[1], self.last_pose)
                self._notify_minor("done", f"Đã lưu CSV: {os.path.basename(fp)}")
        elif act == "open_csv":
            fp = filedialog.askopenfilename(parent=self.root, title="Mở CSV đo rung", filetypes=[("CSV", "*.csv"), ("All", "*.*")])
            if fp:
                try:
                    self.load_csv_file(fp)
                except Exception as exc:
                    self._set_banner("warn", f"Lỗi đọc CSV: {exc}", 0.0)
        elif act == "save_png":
            if self.fig is None or (not self.hit_records and self.last_res is None):
                self._notify_minor("warn", "Chưa có biểu đồ để lưu PNG!")
                return
            fp = filedialog.asksaveasfilename(parent=self.root, title="Lưu PNG 300 DPI", defaultextension=".png", filetypes=[("PNG", "*.png")])
            if fp:
                self.fig.savefig(fp, dpi=300)
                self._notify_minor("done", f"Đã lưu PNG 300 DPI: {os.path.basename(fp)}")

    def on_copy_hmi(self) -> None:
        if not self.last_hmi_line:
            self._notify_minor("warn", "Chưa có thông số đo đạt chuẩn để chép sang Tab 3.")
            return
        self.root.clipboard_clear()
        self.root.clipboard_append(self.last_hmi_line)
        self._notify_minor("done", f"Đã chép thông số Tab 3: {self.last_hmi_line}")

    def on_apply_to_tab3(self) -> bool:
        """Điền trực tiếp fn1, ζ1, (fn2, ζ2 nếu đã đo), Notch Q vào Tab 3 và gửi ngay CMD 0x32 nếu đang kết nối."""
        sm = self.last_summary
        if not isinstance(sm, dict) or not (sm.get("fn1_measured") or sm.get("fn2_measured")):
            self._notify_minor("warn", "Chưa có kết quả đo đạt chuẩn để áp vào Tab 3 — hãy đo hoặc mở CSV trước.")
            return False
        applied: list[str] = []
        if sm.get("fn1_measured"):
            self.app.vib_fn1_var.set(f"{float(sm['fn1_hz']):.3f}")
            self.app.vib_zeta1_var.set(f"{float(sm['zeta1']):.3f}")
            applied.append(f"fn1={float(sm['fn1_hz']):.3f} Hz, ζ1={float(sm['zeta1']):.3f}")
        if sm.get("fn2_measured"):
            self.app.vib_fn2_var.set(f"{float(sm['fn2_hz']):.3f}")
            self.app.vib_zeta2_var.set(f"{float(sm['zeta2']):.3f}")
            applied.append(f"fn2={float(sm['fn2_hz']):.3f} Hz, ζ2={float(sm['zeta2']):.3f}")
        self.app.vib_notch_q_var.set(f"{float(sm['notch_q']):.1f}")
        applied.append(f"Q={float(sm['notch_q']):.1f}")

        self.app.sanitize_vib_entries(auto_send=True)
        msg = f"Đã áp thẳng vào Tab 3 (Chống rung PA7): {', '.join(applied)}" + (" và gửi CMD 0x32 xuống STM32." if self.app._is_link_open() else " (cục bộ).")
        self.app._log(msg, "CHỐNG RUNG")
        self._notify_minor("done", msg)
        return True


def build_tab_vib_measure(app, parent) -> tk.Frame:
    """Khởi tạo Tab con 4b và gắn toàn bộ hook dùng chung cổng COM vào `app`."""
    ctrl = _VibMeasureController(app, parent)
    app._vib_measure_ctrl = ctrl
    app._vib_measure_is_active = ctrl.is_active
    app._vib_measure_on_status = ctrl.on_status_packet
    app._vib_measure_stop = ctrl.stop_measure
    app._vib_measure_sync_conn = ctrl.sync_connection_state
    app._vib_measure_ensure_canvas = ctrl.ensure_canvas
    app.vib_measure_load_csv = ctrl.load_csv_file
    app.vib_measure_run_demo = ctrl.on_run_demo
    app.vib_measure_apply_to_tab3 = ctrl.on_apply_to_tab3
    return ctrl.outer


__all__ = [
    "POSE_CURRENT_LABEL",
    "POSE_PRESETS",
    "POSE_LABELS",
    "build_tab_vib_measure",
    "analyze_single_hit",
    "summarize_modal_params",
    "load_hits_csv_with_pose",
    "generate_demo_data",
    "evaluate_hit_quality",
]
