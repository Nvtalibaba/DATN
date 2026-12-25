#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Ứng dụng GUI đo tần số riêng từng khớp (J1..J6) & toàn hệ 6-DOF bằng Encoder STM32 (4000 CPR)."""
from __future__ import annotations
import argparse, csv, math, os, queue, sys, threading, time
from contextlib import suppress
import numpy as np
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path: sys.path.insert(0, _THIS_DIR)
from modules import dh_thuan as _dh, thong_so_robot as _tsr
from modules.protocol import Decoder, PING, ROBOT_RESP_VIB_DIAG, STATUS, VIB_DIAG, frame, pack_set_baud, parse_status, parse_vib_diag
ENC_CPR, GEAR_RATIOS, ENC_PER_DEG = 4000.0, tuple(float(g) for g in _tsr.GEAR_RATIOS), tuple(float(x) for x in _tsr.encoder_counts_per_degree())
PA7_THEORY_HZ, PA7_THEORY_ZETA = (12.252, 14.539, 25.790), (0.035, 0.035, 0.040)
POSE_PRESETS = {"write": (0.0, 70.0, -12.0, 0.0, -75.0, 0.0), "home": tuple(float(x) for x in _tsr.Q_HOME_DO)}
POSE_LABELS = ("Tâm viết (0, 70, -12, 0, -75, 0)", "Home (0, 90, 0, 0, -90, 0)")
BAUD_LABELS = ("921600 (100Hz - Khuyên dùng)", "460800 (50Hz)")
_pw = lambda w, **kw: (w.pack(**kw), w)[1]
def parse_pose_arg(raw: str) -> tuple[float, ...]:
    k = str(raw or "write").strip().lower()
    if k in POSE_PRESETS or any(t in k for t in ("home", "viết", "write")): return POSE_PRESETS["home" if "home" in k else "write"]
    pts = [float(x.strip()) for x in k.replace(";", ",").split(",") if x.strip()]
    if len(pts) != 6 or not all(math.isfinite(v) for v in pts): raise ValueError("Tư thế cần 'write', 'home' hoặc 6 góc độ")
    return tuple(pts)
def counts_to_q_and_tcp(enc_counts: np.ndarray, q0_deg: tuple[float, ...]) -> tuple[np.ndarray, np.ndarray]:
    enc = np.asarray(enc_counts, dtype=np.float64)
    qd = np.asarray(q0_deg, dtype=np.float64)[None, :] + (enc - enc[0:1, :]) / np.asarray(ENC_PER_DEG, dtype=np.float64)[None, :]
    return qd, _dh.fk_tcp_batch(np.deg2rad(qd))
def resample_uniform(t_s: np.ndarray, y: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    t, arr = np.asarray(t_s, dtype=np.float64), np.asarray(y, dtype=np.float64)
    arr, idx = (arr[:, None] if arr.ndim == 1 else arr), np.argsort(t)
    t, arr = t[idx], arr[idx]
    keep = np.concatenate(([True], np.diff(t) > 1e-6))
    t, arr = t[keep], arr[keep]
    if len(t) < 16: raise ValueError(f"Quá ít mẫu hợp lệ ({len(t)} < 16)")
    n_u = max(16, int(round((t[-1] - t[0]) / max(float(np.median(np.diff(t))), 1e-4))) + 1)
    tu = np.linspace(t[0], t[-1], n_u, dtype=np.float64)
    return tu - tu[0], np.column_stack([np.interp(tu, t, arr[:, c]) for c in range(arr.shape[1])]), (n_u - 1) / max(tu[-1] - tu[0], 1e-6)
def detrend_linear(y: np.ndarray) -> np.ndarray:
    x, mu = np.linspace(-1.0, 1.0, len(y), dtype=np.float64), float(np.mean(y))
    return y - (mu + float(np.dot(x, y - mu) / max(float(np.dot(x, x)), 1e-12)) * x)
def _impact_win(n: int) -> np.ndarray:
    w, tail = np.ones(n, dtype=np.float64), max(4, n // 6)
    w[n - tail :] = 0.5 * (1.0 + np.cos(np.linspace(0.0, math.pi, tail, dtype=np.float64)))
    return w
def compute_fft_zp(y: np.ndarray, fs: float, zp: int = 16) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    yd, win, nf = detrend_linear(np.asarray(y, dtype=np.float64)), _impact_win(len(y)), 1 << int(math.ceil(math.log2(max(512, len(y) * zp))))
    sp = np.fft.rfft(yd * win, n=nf)
    return np.fft.rfftfreq(nf, d=1.0 / fs), (2.0 / max(float(np.sum(win)), 1e-12)) * np.abs(sp), sp
def parabolic_peak(freqs: np.ndarray, mag: np.ndarray, idx: int) -> tuple[float, float]:
    if not (0 < idx < len(mag) - 1): return float(freqs[idx]), float(mag[idx])
    y0, y1, y2 = float(mag[idx - 1]), float(mag[idx]), float(mag[idx + 1])
    d = max(-0.5, min(0.5, 0.5 * (y0 - y2) / (y0 - 2.0 * y1 + y2) if abs(y0 - 2.0 * y1 + y2) > 1e-18 else 0.0))
    return float(freqs[idx]) + d * float(freqs[1] - freqs[0]), y1 - 0.25 * (y0 - y2) * d
def _hilbert_logdec(sig: np.ndarray, fs: float, fn_hz: float) -> float | None:
    if (n := len(sig)) < 16 or fn_hz <= 0.1: return None
    sf, ff = np.fft.fft(detrend_linear(np.asarray(sig, dtype=np.float64))), np.fft.fftfreq(n, d=1.0 / fs)
    env = np.abs(np.fft.ifft(sf * np.where(ff > 0.0, 2.0, np.where(ff == 0.0, 1.0, 0.0))))
    if (e0 := float(env[i0 := int(np.argmax(env[: max(4, n // 3)]))])) <= 1e-12: return None
    i1 = i0 + (int(b[0]) if len(b := np.flatnonzero(env[i0:] < 0.15 * e0)) else len(env) - i0)
    ts, es = np.arange(i0, i1, dtype=np.float64) / fs, env[i0:i1]
    if int(np.count_nonzero(m := (es <= 0.88 * e0) & (es >= max(0.15 * e0, 1e-12)))) < 6: return None
    return min(0.35, max(0.001, -sl / max(2.0 * math.pi * fn_hz, 1e-6))) if (sl := float(np.polyfit(ts[m], np.log(es[m]), 1)[0])) < 0.0 else None
def estimate_damping(y: np.ndarray, fs: float, freqs: np.ndarray, amp: np.ndarray, idx_pk: int, fn_hz: float) -> tuple[float, float]:
    lvl, lo, hi = float(amp[idx_pk]) / math.sqrt(2.0), idx_pk, idx_pk
    while lo > 0 and amp[lo] > lvl: lo -= 1
    while hi < len(amp) - 1 and amp[hi] > lvl: hi += 1
    f_lo = float(freqs[lo]) + (lvl - amp[lo]) / max(amp[lo + 1] - amp[lo], 1e-18) * (freqs[lo + 1] - freqs[lo]) if lo < idx_pk else float(freqs[lo])
    f_hi = float(freqs[hi - 1]) + (amp[hi - 1] - lvl) / max(amp[hi - 1] - amp[hi], 1e-18) * (freqs[hi] - freqs[hi - 1]) if hi > idx_pk else float(freqs[hi])
    z_hp = min(0.35, max(0.001, max(0.0, f_hi - f_lo) / max(2.0 * fn_hz, 1e-6)))
    return z_hp, (z_ld if (z_ld := _hilbert_logdec(y, fs, fn_hz)) is not None else z_hp)
def _pick_peaks(freqs: np.ndarray, mag: np.ndarray, f_lo: float, f_hi: float, k: int = 3, sep: float = 1.5) -> list[int]:
    if len(idx_all := np.flatnonzero((freqs >= f_lo) & (freqs <= f_hi))) < 3: return []
    sub = mag[idx_all]
    loc = np.flatnonzero((sub[1:-1] > sub[:-2]) & (sub[1:-1] >= sub[2:])) + 1
    cand = idx_all[loc] if len(loc) else np.array([idx_all[int(np.argmax(sub))]])
    out: list[int] = []
    for ci in cand[np.argsort(mag[cand])[::-1]]:
        if all(abs(float(freqs[ci]) - float(freqs[p])) >= sep for p in out): out.append(int(ci))
        if len(out) >= k: break
    return sorted(out)
def analyze_joint_hits(hits_t: list[np.ndarray], hits_enc: list[np.ndarray], j_idx: int, f_min: float = 2.0) -> dict[str, object]:
    amps, ys, fss, p2ps, all_p2p, f_ref = [], [], [], [], [], None
    for t_s, enc in zip(hits_t, hits_enc):
        _, eu, fs = resample_uniform(t_s, enc)
        sc = eu[:, j_idx] - eu[0, j_idx]
        sd = sc / ENC_PER_DEG[j_idx]
        fr, am, _ = compute_fft_zp(sd, fs)
        f_ref = fr if f_ref is None else f_ref
        amps.append(am if len(fr) == len(f_ref) and np.allclose(fr, f_ref) else np.interp(f_ref, fr, am))
        all_p2p.append(np.ptp(eu, axis=0)), p2ps.append(float(np.ptp(sc))), ys.append(sd), fss.append(fs)
    fs_m, amp_avg = float(np.mean(fss)), np.mean(np.vstack(amps), axis=0)
    band = (f_ref >= f_min) & (f_ref <= min(46.0, 0.46 * fs_m))
    if len(b_idx := np.flatnonzero(band)) == 0: raise ValueError(f"Dải tần rỗng (fs={fs_m:.1f} Hz)")
    fn_hz, pk_amp = parabolic_peak(f_ref, amp_avg, int(b_idx[int(np.argmax(amp_avg[b_idx]))]))
    nm = band & (np.abs(f_ref - fn_hz) > 2.0)
    snr_db = 20.0 * math.log10(max(pk_amp, 1e-12) / max(float(np.median(amp_avg[nm])) if np.any(nm) else 1e-9, 1e-12))
    zp = [estimate_damping(sd, fsi, fr_i, am_i, int(np.argmin(np.abs(fr_i - fn_hz))), fn_hz) for sd, fsi in zip(ys, fss) for fr_i, am_i, _ in (compute_fft_zp(sd, fsi),)]
    p2p_c = float(np.mean(p2ps))
    return {"mode_kind": "joint", "joint": j_idx + 1, "hits": len(hits_t), "fs_hz": fs_m, "nyquist_hz": 0.5 * fs_m, "fn_hz": fn_hz, "zeta_hp": float(np.median([z[0] for z in zp])), "zeta_logdec": float(np.median([z[1] for z in zp])), "p2p_counts": p2p_c, "p2p_deg": p2p_c / ENC_PER_DEG[j_idx], "p2p_all_counts": tuple(float(v) for v in np.mean(np.vstack(all_p2p), axis=0)), "snr_db": snr_db, "freqs": f_ref, "amp_avg": amp_avg, "last_t": np.arange(len(ys[-1])) / fss[-1], "last_y": ys[-1]}
def analyze_system_fdd(hits_t: list[np.ndarray], hits_enc: list[np.ndarray], q0_deg: tuple[float, ...], f_min: float = 2.0) -> dict[str, object]:
    q_runs, tcp_runs, ptp_runs, fss = [], [], [], []
    for t_s, enc in zip(hits_t, hits_enc):
        _, eu, fs = resample_uniform(t_s, enc)
        qd, tm = counts_to_q_and_tcp(eu, q0_deg)
        ptp_runs.append(np.ptp(eu, axis=0)), fss.append(fs)
        q_runs.append(np.column_stack([detrend_linear(qd[:, j]) for j in range(6)]))
        tcp_runs.append(np.column_stack([detrend_linear(tm[:, c]) for c in range(3)]))
    fs, n_min = float(np.mean(fss)), min(len(q) for q in q_runs)
    n_fft = 1 << int(math.ceil(math.log2(max(1024, n_min * 16))))
    freqs = np.fft.rfftfreq(n_fft, d=1.0 / fs)
    n_f, n_a = len(freqs), max(len(q_runs), 1)
    G_sum, j_sum, t_sum = np.zeros((n_f, 6, 6), dtype=np.complex128), np.zeros((n_f, 6)), np.zeros((n_f, 3))
    act_j = (np.max(np.vstack(ptp_runs), axis=0) >= 3.0).astype(np.float64)
    if not np.any(act_j): act_j[:] = 1.0
    w0 = _impact_win(n_min)
    win, w_sc = w0[:, None], 2.0 / max(float(np.sum(w0)), 1e-12)
    for q_d, t_d in zip(q_runs, tcp_runs):
        qs = q_d[:n_min] * act_j[None, :]
        Xq = np.fft.rfft((qs / np.maximum(np.std(qs, axis=0, keepdims=True), 0.06)) * win, n=n_fft, axis=0)
        G_sum += Xq[:, :, None] * np.conj(Xq[:, None, :])
        j_sum += w_sc * np.abs(np.fft.rfft(qs * win, n=n_fft, axis=0))
        t_sum += w_sc * np.abs(np.fft.rfft(t_d[:n_min] * win, n=n_fft, axis=0))
    u_all, s_all, _ = np.linalg.svd(G_sum / n_a, full_matrices=False)
    sv1, u1_mat, joint_fft, tcp_fft = s_all[:, 0].real, u_all[:, :, 0], j_sum / n_a, t_sum / n_a
    sv1_amp, f_max, modes = np.sqrt(np.maximum(sv1, 0.0)), min(46.0, 0.46 * fs), []
    for m_i, pi in enumerate(_pick_peaks(freqs, sv1_amp, f_min, f_max), start=1):
        fn_hz, vec = parabolic_peak(freqs, sv1_amp, pi)[0], u1_mat[pi]
        contrib = 100.0 * (pj := np.abs(vec) ** 2) / max(float(np.sum(pj)), 1e-18)
        lo = hi = pi
        while lo > 1 and abs(np.vdot(vec, u1_mat[lo - 1])) ** 2 >= 0.70 and (freqs[pi] - freqs[lo - 1]) < 3.0: lo -= 1
        while hi < n_f - 2 and abs(np.vdot(vec, u1_mat[hi + 1])) ** 2 >= 0.70 and (freqs[hi + 1] - freqs[pi]) < 3.0: hi += 1
        bell = np.zeros(n_f)
        bell[lo : hi + 1] = sv1[lo : hi + 1]
        r_sdof = np.fft.irfft(bell, n=n_fft)[:n_min]
        z_hp, z_ld = estimate_damping(r_sdof, fs, freqs, sv1_amp, pi, fn_hz)
        modes.append({"mode": m_i, "fn_hz": fn_hz, "sv1_pk": float(sv1_amp[pi]), "zeta_hp": z_hp, "zeta_logdec": z_ld, "contrib_pct": tuple(float(x) for x in contrib), "dom_joint": int(np.argmax(contrib)) + 1})
    tcp_pks = [(ax_nm, [parabolic_peak(freqs, tcp_fft[:, ci], i)[0] for i in _pick_peaks(freqs, tcp_fft[:, ci], f_min, f_max)]) for ci, ax_nm in enumerate(("X", "Y", "Z"))]
    return {"mode_kind": "system", "hits": len(hits_t), "fs_hz": fs, "nyquist_hz": 0.5 * fs, "freqs": freqs, "sv1_amp": sv1_amp, "joint_fft": joint_fft, "tcp_fft": tcp_fft, "modes": modes, "tcp_peaks": tcp_pks, "last_t": np.arange(n_min, dtype=np.float64) / fs, "last_q": q_runs[-1][:n_min]}
def generate_demo_data(q0_deg: tuple[float, ...], fs_hz: float = 100.0, dur_s: float = 3.0, n_hits: int = 3) -> tuple[list[np.ndarray], list[np.ndarray]]:
    rng, n = np.random.default_rng(42), int(round(fs_hz * dur_s))
    t, epd = np.arange(n, dtype=np.float64) / fs_hz, np.asarray(ENC_PER_DEG)[None, :]
    shapes = np.array([[0.42, 0.08, 0.04, 0.02, 0.02, 0.01], [0.06, 0.30, 0.24, 0.05, 0.04, 0.02], [0.02, 0.08, 0.22, 0.16, 0.14, 0.06]])
    he = [np.rint(sum(((0.85 + 0.3 * ((h + mi) % 3)) * np.exp(-zt * 2.0 * math.pi * fn * t) * np.sin(2.0 * math.pi * fn * math.sqrt(max(1e-6, 1.0 - zt * zt)) * t + 0.35 * h))[:, None] * shapes[mi][None, :] for mi, (fn, zt) in enumerate(zip(PA7_THEORY_HZ, PA7_THEORY_ZETA))) * epd + rng.normal(0.0, 0.35, size=(n, 6))).astype(np.int64) for h in range(n_hits)]
    return [t.copy() for _ in range(n_hits)], he
def save_hits_csv(path: str, hits_t: list[np.ndarray], hits_enc: list[np.ndarray], q0_deg: tuple[float, ...]) -> None:
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["hit", "uptime_ms", "t_s", *(f"enc{i}" for i in range(1, 7)), *(f"q{i}_deg" for i in range(1, 7)), "x_mm", "y_mm", "z_mm"])
        for hi, (ts, enc) in enumerate(zip(hits_t, hits_enc), start=1):
            qd, tcp = counts_to_q_and_tcp(enc, q0_deg)
            for k in range(len(ts)): w.writerow([hi, int(round(ts[k] * 1000.0)), f"{ts[k]:.6f}", *(int(v) for v in enc[k]), *(f"{v:.5f}" for v in qd[k]), *(f"{v:.4f}" for v in tcp[k])])
def load_hits_csv(path: str) -> tuple[list[np.ndarray], list[np.ndarray]]:
    bh: dict[int, tuple[list[float], list[list[float]]]] = {}
    with open(path, "r", encoding="utf-8-sig") as fh:
        for row in csv.DictReader(fh):
            bh.setdefault(hid := int(float(row.get("hit", 1) or 1)), ([], []))
            bh[hid][0].append(float(row["t_s"]) if row.get("t_s") not in (None, "") else float(row.get("uptime_ms", 0.0)) * 1e-3)
            bh[hid][1].append([float(row[f"enc{i}"]) for i in range(1, 7)])
    return [np.asarray(bh[k][0], dtype=np.float64) - bh[k][0][0] for k in sorted(bh)], [np.asarray(bh[k][1], dtype=np.float64) for k in sorted(bh)]
def format_report_text(res: dict[str, object], gz: dict | None = None) -> tuple[str, str]:
    if res["mode_kind"] == "joint":
        ls = [f"KHỚP J{res['joint']} ({res['hits']} lần | fs={res['fs_hz']:.1f} Hz | Nyq={res['nyquist_hz']:.1f} Hz)", "-" * 48, f"Tần số riêng fn     : {res['fn_hz']:7.3f} Hz", f"Hệ số cản ζ (-3 dB) : {res['zeta_hp']:7.4f}", f"Hệ số cản ζ (LogDec): {res['zeta_logdec']:7.4f}", f"Biên độ đỉnh-đỉnh   : {res['p2p_deg']:7.4f}° ({res['p2p_counts']:.1f} cnt)", f"Tỷ số tín/nhiễu SNR : {res['snr_db']:7.1f} dB"]
        if gz and "peak_freq_hz" in gz: ls.append(f"STM32 Goertzel 0xB3 : {gz['peak_freq_hz'][int(res['joint']) - 1]:7.2f} Hz")
        return "\n".join(ls), ""
    ls = [f"TOÀN HỆ 6-DOF ({res['hits']} lượt | fs={res['fs_hz']:.1f} Hz | Nyq={res['nyquist_hz']:.1f} Hz)", f"{'Mode':<5}{'Đo(Hz)':>8}{'LT(Hz)':>8}{'Lệch':>7}{'ζ_HP':>7}{'ζ_LD':>7}", "-" * 46]
    for m in res["modes"]:
        th = PA7_THEORY_HZ[int(m["mode"]) - 1] if int(m["mode"]) <= len(PA7_THEORY_HZ) else float("nan")
        ls.extend((f"M{m['mode']:<4}{m['fn_hz']:8.3f}{th:8.3f}{float(m['fn_hz']) - th:+7.3f}{m['zeta_hp']:7.4f}{m['zeta_logdec']:7.4f}", "  " + " ".join(f"J{j+1}:{m['contrib_pct'][j]:2.0f}%" for j in range(6))))
    ls.append("TCP(Hz): " + " | ".join(f"{ax}:" + ",".join(f"{f:.1f}" for f in fl) for ax, fl in res["tcp_peaks"]))
    if gz and "peak_freq_hz" in gz: ls.append("0xB3(Hz): " + ", ".join(f"{v:.1f}" for v in gz["peak_freq_hz"]))
    hmi = f"fn1={res['modes'][0]['fn_hz']:.3f}, zeta1={0.5*(res['modes'][0]['zeta_hp']+res['modes'][0]['zeta_logdec']):.3f}, fn2={res['modes'][1]['fn_hz']:.3f}, zeta2={0.5*(res['modes'][1]['zeta_hp']+res['modes'][1]['zeta_logdec']):.3f}" if len(res["modes"]) >= 2 else ""
    if hmi: ls.append(f"HMI Tab 3: {hmi}")
    return "\n".join(ls), hmi
def render_figure_results(fig, res: dict[str, object]) -> None:
    fig.clear()
    axes = fig.subplots(3, 1)
    if res["mode_kind"] == "joint":
        jn, ym = int(res["joint"]), max(float(np.max(res["amp_avg"])) if len(res["amp_avg"]) else 1.0, 1e-6)
        axes[0].plot(res["last_t"], res["last_y"], color="#0f172a", lw=1.2)
        axes[0].set(title=f"1. Dao động tự do khớp J{jn} theo thời gian", xlabel="Thời gian (s)", ylabel="Δq (°)")
        axes[1].plot(res["freqs"], res["amp_avg"], color="#1d4ed8", lw=1.4)
        axes[1].axvline(res["fn_hz"], color="#dc2626", ls="--", lw=1.2)
        axes[1].text(res["fn_hz"] + 0.6, ym * 1.04, f"fn = {res['fn_hz']:.3f} Hz (SNR {res['snr_db']:.1f} dB)", color="#dc2626", fontsize=8.5, fontweight="bold")
        axes[1].set(title=f"2. Phổ FFT trung bình khớp J{jn}", xlabel="Tần số (Hz)", ylabel="Biên độ (°)", xlim=(0, res["nyquist_hz"]), ylim=(0.0, ym * 1.28))
        axes[2].bar([f"J{i+1}" for i in range(6)], res.get("p2p_all_counts", (0.0,) * 6), color=["#15803d" if (i + 1) == jn else "#94a3b8" for i in range(6)], edgecolor="#334155", linewidth=0.7)
        axes[2].set(title="3. Biên độ đỉnh-đỉnh 6 khớp khi gõ (counts)", xlabel="Khớp", ylabel="P2P (counts)")
    else:
        for j in range(6):
            axes[0].plot(res["last_t"], res["last_q"][:, j], lw=1.0, label=f"J{j+1}")
            axes[1].plot(res["freqs"], res["joint_fft"][:, j], lw=0.9, alpha=0.55, label=f"J{j+1}")
        ax1b, ym_s = axes[1].twinx(), max(float(np.max(res["sv1_amp"])) if len(res["sv1_amp"]) else 1.0, 1e-6)
        ax1b.plot(res["freqs"], res["sv1_amp"], color="#0f172a", lw=1.7)
        ax1b.set(ylabel="FDD SV1", ylim=(0.0, ym_s * 1.32))
        for m in res["modes"]:
            mi = int(m["mode"])
            axes[1].axvline(m["fn_hz"], color="#dc2626", ls="--", lw=1.0)
            ax1b.text(m["fn_hz"] + (-0.5 if mi == 1 else 0.5), (ym_s * 1.06 if mi == 1 else (ym_s * 0.88 if mi == 2 else min(ym_s * 0.86, float(m.get("sv1_pk", 0.5 * ym_s)) + ym_s * 0.16))), f"M{mi}={m['fn_hz']:.2f} Hz", ha="right" if mi == 1 else "left", color="#dc2626", fontsize=8, fontweight="bold")
            axes[2].axvline(m["fn_hz"], color="#4b5563", ls=":", lw=1.0)
        for ci, (nm, col) in enumerate((("TCP X", "#dc2626"), ("TCP Y", "#15803d"), ("TCP Z", "#1d4ed8"))): axes[2].plot(res["freqs"], res["tcp_fft"][:, ci], color=col, lw=1.25, label=nm)
        axes[0].set(title="1. Dao động tự do 6 khớp (Encoder 4000 CPR)", xlabel="Thời gian (s)", ylabel="Δq (°)")
        axes[1].set(title="2. Phổ FFT 6 khớp & FDD toàn hệ (SV1)", xlabel="Tần số (Hz)", ylabel="Biên độ (°)", xlim=(0, res["nyquist_hz"]), ylim=(0.0, max(float(np.max(res["joint_fft"])) if res["joint_fft"].size else 1.0, 1e-6) * 1.32))
        axes[2].set(title="3. Phổ rung đầu bút TCP (X / Y / Z mm)", xlabel="Tần số (Hz)", ylabel="Biên độ (mm)", xlim=(0, res["nyquist_hz"]))
        for a, nc in ((axes[0], 6), (axes[1], 6), (axes[2], 3)): a.legend(ncol=nc, fontsize=7.5, loc="upper right", framealpha=0.88)
    for ax in axes:
        ax.grid(True, ls=":", alpha=0.55)
        ax.tick_params(labelsize=8)
        ax.title.set(fontsize=9.5, fontweight="bold")
class _SerialWorker:
    def __init__(self, port: str, want_921: bool, ui_q: queue.Queue):
        self.port_name, self.want_921, self.ui_q, self.base_baud, self.baud, self.boosted = port, bool(want_921), ui_q, 460800, 460800, False
        self.stop_ev, self.cancel_ev, self.meas_lock = threading.Event(), threading.Event(), threading.Lock()
        self.meas_cfg, self.ser, self.dec, self.seq = None, None, Decoder(rx_only=True), 1
        self.thread = threading.Thread(target=self._run, daemon=True)
    def _nseq(self) -> int:
        s, self.seq = self.seq, (self.seq + 1) & 0xFF
        return s
    def set_measure(self, cfg: dict | None) -> None:
        (self.cancel_ev.clear if cfg is not None else self.cancel_ev.set)()
        with self.meas_lock: self.meas_cfg = dict(cfg) if cfg is not None else None
    def stop(self) -> None:
        self.cancel_ev.set(), self.stop_ev.set()
        if self.thread.is_alive(): self.thread.join(timeout=1.2)
    def _open_port(self) -> None:
        import serial
        def _conn(bd):
            s = serial.Serial(self.port_name, bd, timeout=0.02)
            self.dec.reset(), s.write(frame(PING, self._nseq(), b""))
            return s
        self.ser = _conn(self.base_baud)
        if not self.want_921: return
        with suppress(Exception):
            self.ser.write(pack_set_baud(921600, seq=self._nseq())), self.ser.flush(), time.sleep(0.12), self.ser.close()
            self.ser, t_end, got = _conn(921600), time.monotonic() + 1.0, 0
            while time.monotonic() < t_end and got < 3 and not self.stop_ev.is_set():
                ch = self.ser.read(max(64, int(getattr(self.ser, "in_waiting", 0) or 0)))
                got += sum(1 for k, _s, pl in (self.dec.feed(ch) if ch else ()) if k == STATUS and len(pl) in (56, 57))
            if got >= 3:
                self.baud, self.boosted = 921600, True
                return
        with suppress(Exception):
            if self.ser and self.ser.is_open: self.ser.close()
        self.ser, self.baud, self.boosted = _conn(self.base_baud), self.base_baud, False
    def _run(self) -> None:
        try:
            self._open_port(), self.ui_q.put(("conn_ok", self.port_name, self.baud, self.boosted))
        except Exception as exc: return self.ui_q.put(("conn_err", str(exc)))
        last_ui, last_up, fs_est, gz, phase, cfg, hit_i, ht, he = 0.0, None, (100.0 if self.baud == 921600 else 50.0), None, "IDLE", None, 0, [], []
        base_s, base_t0, base_enc, ts_ms, encs, t_trig = [], 0.0, None, [], [], 0.0
        try:
            while not self.stop_ev.is_set():
                if self.cancel_ev.is_set() and phase != "IDLE": phase, cfg = "IDLE", (self.ui_q.put(("meas_stopped",)) and None)
                if phase == "IDLE":
                    with self.meas_lock:
                        if self.meas_cfg is not None: cfg, self.meas_cfg = self.meas_cfg, None
                    if cfg is not None:
                        self.cancel_ev.clear()
                        hit_i, ht, he, gz, phase, base_s, base_t0 = 0, [], [], None, "BASELINE", [], time.monotonic()
                        with suppress(Exception): self.ser.write(frame(VIB_DIAG, self._nseq(), b""))
                        self.ui_q.put(("banner", "warn", f"Đang lấy nền tĩnh (Lần 1/{cfg['hits']}) — giữ yên robot 0.4 s...", 0.0))
                ch = self.ser.read(max(64, int(getattr(self.ser, "in_waiting", 0) or 0)))
                pkts, now = (list(self.dec.feed(ch)) if ch else []), time.monotonic()
                for k, _s, pl in pkts:
                    if k == ROBOT_RESP_VIB_DIAG and len(pl) == 56:
                        with suppress(Exception): gz = parse_vib_diag(pl)
                        continue
                    if k != STATUS or len(pl) not in (56, 57): continue
                    st = parse_status(pl)
                    up_ms, enc_v = int(st["uptime_ms"]), np.asarray(st["encoder"], dtype=np.int64)
                    if last_up is not None and 1 <= (up_ms - last_up) <= 200: fs_est = 0.85 * fs_est + 0.15 * (1000.0 / float(up_ms - last_up))
                    last_up = up_ms
                    if now - last_ui >= 0.05:
                        last_ui = now
                        self.ui_q.put(("live", enc_v.tolist(), fs_est))
                    if phase == "BASELINE":
                        base_s.append(enc_v)
                        if now - base_t0 >= 0.40 and len(base_s) >= 3:
                            base_enc, phase, ts_ms, encs = np.median(np.asarray(base_s, dtype=np.float64), axis=0), "WAIT_TRIG", [], []
                            dl = ("Ngang Y", "Đứng Z", "Dọc X")[hit_i % 3] if cfg["mode"] == "system" else f"Khớp J{cfg['joint']}"
                            self.ui_q.put(("banner", "wait", f"SẴN SÀNG (Lần {hit_i + 1}/{cfg['hits']} · {dl}) — GÕ NHẸ 1 CÁI RỒI RÚT TAY!", 0.0))
                    elif phase == "WAIT_TRIG":
                        ji = cfg["joint"] - 1 if cfg["mode"] == "joint" else None
                        if (abs(float(enc_v[ji]) - float(base_enc[ji])) if ji is not None else float(np.max(np.abs(enc_v - base_enc)))) >= cfg["trig"]:
                            phase, t_trig, ts_ms, encs = "CAPTURING", now, [up_ms], [enc_v]
                            self.ui_q.put(("banner", "run", f"ĐANG THU DAO ĐỘNG (Lần {hit_i + 1}/{cfg['hits']})... GIỮ YÊN ROBOT!", 2.0))
                    elif phase == "CAPTURING":
                        ts_ms.append(up_ms), encs.append(enc_v)
                        if last_ui == now: self.ui_q.put(("prog", min(100.0, 100.0 * (now - t_trig) / max(cfg["dur"], 0.2))))
                        if (now - t_trig) >= cfg["dur"]:
                            ht.append((np.asarray(ts_ms, dtype=np.float64) - float(ts_ms[0])) * 1e-3), he.append(np.vstack(encs))
                            hit_i += 1
                            if hit_i < cfg["hits"]:
                                phase, base_s, base_t0 = "BASELINE", [], now
                                self.ui_q.put(("banner", "warn", f"Xong lần {hit_i}/{cfg['hits']}! Chuẩn bị lần {hit_i + 1} (giữ yên 0.4 s)...", 0.0))
                            else: phase, cfg = "IDLE", (self.ui_q.put(("meas_done", cfg, ht, he, gz)) and None)
                if not pkts: time.sleep(0.005)
        except Exception as exc: self.ui_q.put(("conn_err", f"Mất kết nối COM: {exc}"))
        finally:
            if self.ser is not None:
                if self.boosted and self.ser.is_open:
                    with suppress(Exception): self.ser.write(pack_set_baud(self.base_baud, seq=self._nseq())), self.ser.flush(), time.sleep(0.08)
                with suppress(Exception): self.ser.close()
            self.ui_q.put(("conn_closed",))
class EncoderModalApp:
    def __init__(self, root):
        import tkinter as tk
        from tkinter import ttk
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure
        self.tk, self.ttk, self.root, self.ui_q = tk, ttk, root, queue.Queue()
        self.worker, self.connected, self._after_id, self._closing = None, False, None, False
        self.last_hits, self.last_res, self.last_hmi_line, self.last_pose = None, None, "", POSE_PRESETS["write"]
        root.title("Đo Tần Số Riêng Robot 6-DOF — Encoder STM32 (4000 CPR)"), root.configure(bg="#f8fafc"), root.minsize(1100, 640)
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        w, h = min(max(1180, sw - 40), 1320), min(max(680, sh - 70), 740)
        root.geometry(f"{w}x{h}+{max(0, (sw - w) // 2)}+{max(0, (sh - h) // 2 - 12)}")
        st = ttk.Style(root)
        with suppress(Exception):
            if "clam" in st.theme_names(): st.theme_use("clam")
        for nm, kw in ((".", {"font": ("Segoe UI", 9), "background": "#f8fafc", "foreground": "#0f172a"}), ("TCombobox", {"fieldbackground": "#ffffff", "background": "#f1f5f9", "foreground": "#0f172a"}), ("TEntry", {"fieldbackground": "#ffffff", "foreground": "#0f172a"}), ("Modal.Horizontal.TProgressbar", {"troughcolor": "#e2e8f0", "background": "#1d4ed8", "thickness": 7})): st.configure(nm, **kw)
        self._build_ui(Figure, FigureCanvasTkAgg), self.scan_ports(), root.protocol("WM_DELETE_WINDOW", self.on_close)
        self._after_id = root.after(40, self._poll_queue)
    def _mk_btn(self, parent, text, cmd, *, bg="#f1f5f9", fg="#0f172a", bold=False, padx=7, pady=3):
        return self.tk.Button(parent, text=text, command=cmd, bg=bg, fg=fg, activebackground=bg, activeforeground=fg, font=("Segoe UI", 9, "bold" if bold else "normal"), relief="solid", bd=1, cursor="hand2", padx=padx, pady=pady)
    def _mk_card(self, parent, title):
        outer = self.tk.Frame(parent, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1)
        hdr = _pw(self.tk.Frame(outer, bg="#f1f5f9"), fill="x")
        _pw(self.tk.Label(hdr, text=title, bg="#f1f5f9", fg="#0f172a", font=("Segoe UI", 9, "bold"), anchor="w", padx=8, pady=2), side="left", fill="x", expand=True)
        _pw(self.tk.Frame(outer, bg="#cbd5e1", height=1), fill="x")
        return outer, hdr, _pw(self.tk.Frame(outer, bg="#ffffff", padx=8, pady=5), fill="both", expand=True)
    def _build_ui(self, Figure, FigureCanvasTkAgg) -> None:
        tk, ttk, SVar = self.tk, self.ttk, lambda v="": self.tk.StringVar(master=self.root, value=v)
        top = _pw(tk.Frame(self.root, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1, padx=8, pady=4), fill="x", padx=8, pady=(5, 4))
        r1, r2 = _pw(tk.Frame(top, bg="#ffffff"), fill="x"), _pw(tk.Frame(top, bg="#ffffff"), fill="x", pady=(4, 0))
        self.port_var, self.baud_var, self.conn_badge_var = SVar(), SVar(BAUD_LABELS[0]), SVar("CHƯA KẾT NỐI")
        _pw(tk.Label(r1, text="Cổng COM:", bg="#ffffff", fg="#0f172a", font=("Segoe UI", 9, "bold")), side="left", padx=(0, 4))
        self.cmb_port = _pw(ttk.Combobox(r1, textvariable=self.port_var, width=11, state="readonly"), side="left", padx=(0, 4))
        self.btn_scan = _pw(self._mk_btn(r1, "Quét COM", self.scan_ports, padx=7, pady=2), side="left", padx=(0, 10))
        _pw(tk.Label(r1, text="Tốc độ:", bg="#ffffff", fg="#0f172a", font=("Segoe UI", 9, "bold")), side="left", padx=(0, 4))
        self.cmb_baud = _pw(ttk.Combobox(r1, textvariable=self.baud_var, values=BAUD_LABELS, width=27, state="readonly"), side="left", padx=(0, 10))
        self.btn_conn = _pw(self._mk_btn(r1, "KẾT NỐI", self.toggle_connect, bg="#15803d", fg="#ffffff", bold=True, padx=12, pady=2), side="left", padx=(0, 10))
        self.lbl_conn_badge = _pw(tk.Label(r1, textvariable=self.conn_badge_var, bg="#e2e8f0", fg="#334155", font=("Segoe UI", 9, "bold"), padx=10, pady=2), side="right")
        _pw(tk.Label(r2, text="Encoder sống:", bg="#ffffff", fg="#4b5563", font=("Segoe UI", 9, "bold")), side="left", padx=(0, 6))
        self.live_j_vars = [SVar(f"J{j+1}: --° (0)") for j in range(6)]
        for sv in self.live_j_vars: _pw(tk.Label(r2, textvariable=sv, bg="#f1f5f9", fg="#0f172a", font=("Consolas", 9), relief="solid", bd=1, padx=5, pady=1), side="left", fill="x", expand=True, padx=2)
        main = _pw(tk.Frame(self.root, bg="#f8fafc"), fill="both", expand=True, padx=8, pady=(0, 6))
        left = _pw(tk.Frame(main, bg="#f8fafc", width=455), side="left", fill="y", padx=(0, 8))
        left.pack_propagate(False)
        c1, _, b1 = self._mk_card(left, "BƯỚC 1 · CHỌN KIỂU ĐO & THÔNG SỐ")
        c1.pack(fill="x", pady=(0, 5))
        self.mode_var, self.joint_var, self.pose_var, self.hits_var, self.dur_var, self.trig_var = SVar("system"), tk.IntVar(master=self.root, value=1), SVar(POSE_LABELS[0]), SVar("3"), SVar("3.0"), SVar("2")
        m_row, j_row, p_row, n_row = (_pw(tk.Frame(b1, bg="#ffffff"), fill="x", pady=(0, 4 if i < 3 else 0)) for i in range(4))
        self.mode_btns = {mk: _pw(self._mk_btn(m_row, ml, lambda k=mk: self._set_mode(k), padx=6, pady=3), side="left", fill="x", expand=True, padx=2) for mk, ml in (("system", "Toàn hệ 6-DOF (Mode 1–3)"), ("joint", "Từng khớp (J1..J6)"))}
        _pw(tk.Label(j_row, text="Chọn khớp:", bg="#ffffff", fg="#334155", font=("Segoe UI", 9, "bold")), side="left", padx=(0, 4))
        self.joint_btns = {j: _pw(self._mk_btn(j_row, f"J{j}", lambda jj=j: self._set_joint(jj), padx=5, pady=1), side="left", fill="x", expand=True, padx=1) for j in range(1, 7)}
        _pw(tk.Label(p_row, text="Tư thế đo:", bg="#ffffff", fg="#334155", font=("Segoe UI", 9, "bold")), side="left", padx=(0, 6))
        _pw(ttk.Combobox(p_row, textvariable=self.pose_var, values=POSE_LABELS, state="readonly"), side="left", fill="x", expand=True)
        for lbl, var in (("Số lần gõ:", self.hits_var), ("Thu (giây):", self.dur_var), ("Ngưỡng (cnt):", self.trig_var)):
            _pw(tk.Label(n_row, text=lbl, bg="#ffffff", fg="#334155", font=("Segoe UI", 9)), side="left", padx=(0, 3))
            _pw(ttk.Entry(n_row, textvariable=var, width=5, justify="center"), side="left", padx=(0, 8))
        c2, _, b2 = self._mk_card(left, "BƯỚC 2 · THỰC HIỆN ĐO & DỮ LIỆU")
        c2.pack(fill="x", pady=(0, 5))
        act1, act2 = _pw(tk.Frame(b2, bg="#ffffff"), fill="x", pady=(0, 4)), _pw(tk.Frame(b2, bg="#ffffff"), fill="x", pady=(0, 5))
        self.btn_start = _pw(self._mk_btn(act1, "▶ BẮT ĐẦU ĐO", self.on_start_measure, bg="#15803d", fg="#ffffff", bold=True, padx=8, pady=5), side="left", fill="x", expand=True, padx=(0, 4))
        self.btn_stop = _pw(self._mk_btn(act1, "■ DỪNG", self.on_stop_measure, bg="#dc2626", fg="#ffffff", bold=True, padx=10, pady=5), side="left", padx=(0, 4))
        self.btn_demo = _pw(self._mk_btn(act1, "CHẠY THỬ DEMO", self.on_run_demo, bg="#1d4ed8", fg="#ffffff", bold=True, padx=8, pady=5), side="left", fill="x", expand=True)
        for txt, cmd in (("Lưu CSV", lambda: self._file_action("save_csv")), ("Mở CSV", lambda: self._file_action("open_csv")), ("Lưu ảnh PNG", lambda: self._file_action("save_png"))): _pw(self._mk_btn(act2, txt, cmd, padx=6, pady=2), side="left", fill="x", expand=True, padx=2)
        self.banner_var = SVar("Chọn COM → KẾT NỐI để đo thật, hoặc bấm [CHẠY THỬ DEMO] để xem ngay.")
        self.lbl_banner = _pw(tk.Label(b2, textvariable=self.banner_var, bg="#f1f5f9", fg="#0f172a", font=("Segoe UI", 9, "bold"), wraplength=425, justify="left", anchor="w", padx=8, pady=4, relief="solid", bd=1), fill="x", pady=(0, 3))
        self.prog = _pw(ttk.Progressbar(b2, mode="determinate", maximum=100.0, style="Modal.Horizontal.TProgressbar"), fill="x")
        c3, h3, b3 = self._mk_card(left, "BƯỚC 3 · KẾT QUẢ TẦN SỐ RIÊNG & GỢI Ý HMI")
        c3.pack(fill="both", expand=True)
        _pw(self._mk_btn(h3, "Chép HMI", self.on_copy_hmi, padx=6, pady=1), side="right", padx=4, pady=2)
        self.txt_result = tk.Text(b3, font=("Consolas", 8), bg="#f8fafc", fg="#0f172a", relief="solid", bd=1, wrap="word", padx=6, pady=4, state="disabled")
        self.txt_result.configure(yscrollcommand=_pw(ttk.Scrollbar(b3, orient="vertical", command=self.txt_result.yview), side="right", fill="y").set)
        self.txt_result.pack(side="left", fill="both", expand=True)
        right, _, rb = self._mk_card(main, "BIỂU ĐỒ DAO ĐỘNG & PHỔ TẦN SỐ RIÊNG (FFT / FDD-SVD)")
        right.pack(side="left", fill="both", expand=True)
        self.fig = Figure(figsize=(7.6, 6.2), dpi=100, facecolor="#ffffff", constrained_layout=True)
        ax0 = self.fig.add_subplot(111)
        ax0.axis("off"), ax0.text(0.5, 0.5, "Chưa có dữ liệu đo.\n\n• Đo thật: Chọn cổng COM → KẾT NỐI → BẮT ĐẦU ĐO.\n• Thử nhanh: Bấm [CHẠY THỬ DEMO] bên trái.", ha="center", va="center", fontsize=11, color="#4b5563", family="Segoe UI")
        self.canvas = FigureCanvasTkAgg(self.fig, master=rb)
        self.canvas.get_tk_widget().pack(fill="both", expand=True), self.canvas.draw_idle(), self._set_mode("system")
    def _set_mode(self, mk: str) -> None:
        self.mode_var.set(mk)
        for k, b in self.mode_btns.items(): b.configure(bg="#334155" if k == mk else "#f1f5f9", fg="#ffffff" if k == mk else "#0f172a", font=("Segoe UI", 9, "bold" if k == mk else "normal"))
        self._set_joint(int(self.joint_var.get()))
    def _set_joint(self, j: int) -> None:
        self.joint_var.set(int(j))
        is_j = self.mode_var.get() == "joint"
        for k, b in self.joint_btns.items(): b.configure(bg="#334155" if (is_j and k == int(j)) else "#f1f5f9", fg="#ffffff" if (is_j and k == int(j)) else ("#0f172a" if is_j else "#94a3b8"), state="normal" if is_j else "disabled")
    def _set_banner(self, kind: str, msg: str, prog: float | None = None) -> None:
        bg, fg = {"idle": ("#f1f5f9", "#0f172a"), "wait": ("#c2410c", "#ffffff"), "run": ("#1d4ed8", "#ffffff"), "done": ("#15803d", "#ffffff"), "warn": ("#fef3c7", "#c2410c")}.get(kind, ("#f1f5f9", "#0f172a"))
        self.banner_var.set(msg), self.lbl_banner.configure(bg=bg, fg=fg)
        if prog is not None: self.prog["value"] = float(prog)
    def scan_ports(self) -> None:
        ports = []
        with suppress(Exception):
            from serial.tools import list_ports
            ports = [p.device for p in sorted(list_ports.comports(), key=lambda x: x.device)]
        self.cmb_port["values"] = ports
        self.port_var.set(ports[0] if (ports and self.port_var.get() not in ports) else (self.port_var.get() if ports else ""))
    def toggle_connect(self) -> None:
        if self.worker is not None:
            self._set_banner("idle", "Đang ngắt COM & khôi phục baud 460800...", 0.0)
            w, self.worker = self.worker, None
            return w.stop()
        if not (port := self.port_var.get().strip()): return self._set_banner("warn", "Chưa có cổng COM! Cắm mạch STM32 rồi bấm [Quét COM].", 0.0)
        want_921 = self.baud_var.get().startswith("921600")
        self.btn_conn.configure(state="disabled", text="ĐANG MỞ..."), self._set_banner("run", f"Đang kết nối {port} ({'921600' if want_921 else '460800'} bps)...", 0.0)
        self.worker = _SerialWorker(port, want_921, self.ui_q)
        self.worker.thread.start()
    def _read_cfg(self) -> dict:
        return {"mode": self.mode_var.get(), "joint": int(self.joint_var.get()), "hits": max(1, min(10, int(float(self.hits_var.get() or 3)))), "dur": max(1.0, min(10.0, float(self.dur_var.get() or 3.0))), "trig": max(1, min(500, int(float(self.trig_var.get() or 2)))), "q0": parse_pose_arg(self.pose_var.get())}
    def on_start_measure(self) -> None:
        if not self.connected or self.worker is None: return self._set_banner("warn", "Chưa kết nối STM32! Bấm [KẾT NỐI] ở thanh trên, hoặc bấm [CHẠY THỬ DEMO].", 0.0)
        try: self.worker.set_measure(self._read_cfg())
        except Exception as exc: self._set_banner("warn", f"Thông số không hợp lệ: {exc}", 0.0)
    def on_stop_measure(self) -> None:
        if self.worker is not None: self.worker.set_measure(None)
        self._set_banner("idle", "Đã dừng phiên đo hiện tại.", 0.0)
    def _display_analysis(self, ht, he, mode: str, joint: int, q0_deg: tuple[float, ...], gz=None, tag_msg: str = "ĐO XONG!") -> None:
        self.last_hits, self.last_pose = (ht, he), q0_deg
        self.last_res = analyze_joint_hits(ht, he, max(0, min(5, joint - 1))) if mode == "joint" else analyze_system_fdd(ht, he, q0_deg)
        txt, self.last_hmi_line = format_report_text(self.last_res, gz)
        self.txt_result.configure(state="normal"), self.txt_result.delete("1.0", "end"), self.txt_result.insert("1.0", txt), self.txt_result.configure(state="disabled")
        render_figure_results(self.fig, self.last_res), self.canvas.draw_idle(), self._set_banner("done", f"{tag_msg} Xem kết quả bên dưới và 3 đồ thị bên phải.", 100.0)
    def on_run_demo(self) -> None:
        try: cfg = self._read_cfg()
        except Exception: cfg = {"mode": self.mode_var.get(), "joint": int(self.joint_var.get()), "hits": 3, "dur": 3.0, "q0": POSE_PRESETS["write"]}
        self._display_analysis(*generate_demo_data(cfg["q0"], 100.0, cfg["dur"], cfg["hits"]), cfg["mode"], cfg["joint"], cfg["q0"], None, "ĐO XONG (DEMO 100 Hz)!")
    def _file_action(self, act: str) -> None:
        from tkinter import filedialog
        if act == "save_csv":
            if not self.last_hits: return self._set_banner("warn", "Chưa có dữ liệu để lưu CSV!")
            if fp := filedialog.asksaveasfilename(parent=self.root, title="Lưu CSV", defaultextension=".csv", filetypes=[("CSV", "*.csv")]): save_hits_csv(fp, self.last_hits[0], self.last_hits[1], self.last_pose), self._set_banner("done", f"Đã lưu CSV: {os.path.basename(fp)}")
        elif act == "open_csv":
            if not (fp := filedialog.askopenfilename(parent=self.root, title="Mở CSV", filetypes=[("CSV", "*.csv"), ("All", "*.*")])): return
            try:
                cfg = self._read_cfg()
                self._display_analysis(*load_hits_csv(fp), cfg["mode"], cfg["joint"], cfg["q0"], None, f"ĐÃ MỞ CSV ({os.path.basename(fp)})!")
            except Exception as exc: self._set_banner("warn", f"Lỗi đọc CSV: {exc}", 0.0)
        elif act == "save_png":
            if not self.last_res: return self._set_banner("warn", "Chưa có biểu đồ để lưu PNG!")
            if fp := filedialog.asksaveasfilename(parent=self.root, title="Lưu PNG 300 DPI", defaultextension=".png", filetypes=[("PNG", "*.png")]): self.fig.savefig(fp, dpi=300), self._set_banner("done", f"Đã lưu PNG 300 DPI: {os.path.basename(fp)}")
    def on_copy_hmi(self) -> None:
        if not self.last_hmi_line: return self._set_banner("warn", "Chưa có dòng HMI (hãy đo chế độ Toàn hệ trước).")
        self.root.clipboard_clear(), self.root.clipboard_append(self.last_hmi_line), self._set_banner("done", f"Đã chép Clipboard: {self.last_hmi_line}")
    def _set_disconn_ui(self) -> None:
        self.connected = False
        self.btn_conn.configure(state="normal", text="KẾT NỐI", bg="#15803d", fg="#ffffff"), self.conn_badge_var.set("CHƯA KẾT NỐI"), self.lbl_conn_badge.configure(bg="#e2e8f0", fg="#334155")
    def _poll_queue(self) -> None:
        self._after_id = None
        if self._closing: return
        try:
            for _ in range(32):
                ev = self.ui_q.get_nowait()
                tag = ev[0]
                if tag == "conn_ok":
                    self.connected = True
                    self.btn_conn.configure(state="normal", text="NGẮT", bg="#4b5563", fg="#ffffff"), self.conn_badge_var.set(f"ĐÃ KẾT NỐI · {ev[1]} @ {ev[2]}"), self.lbl_conn_badge.configure(bg="#15803d", fg="#ffffff")
                    self._set_banner("done", f"Kết nối {ev[1]} thành công ({'921600 ~100 Hz' if ev[3] else f'{ev[2]} ~50 Hz'})! Bấm [▶ BẮT ĐẦU ĐO].", 0.0)
                elif tag == "conn_err":
                    self.worker = None
                    self._set_disconn_ui(), self._set_banner("warn", f"Lỗi kết nối COM: {ev[1]}", 0.0)
                elif tag == "conn_closed": self._set_disconn_ui()
                elif tag == "live":
                    self.conn_badge_var.set(f"ĐÃ KẾT NỐI · fs={float(ev[2]):.1f} Hz")
                    for j in range(6): self.live_j_vars[j].set(f"J{j+1}: {ev[1][j] / ENC_PER_DEG[j]:+6.2f}° ({ev[1][j]})")
                elif tag == "banner": self._set_banner(ev[1], ev[2], ev[3])
                elif tag == "prog": self.prog["value"] = float(ev[1])
                elif tag == "meas_stopped": self._set_banner("idle", "Đã dừng phiên đo.", 0.0)
                elif tag == "meas_done": self._display_analysis(ev[2], ev[3], ev[1]["mode"], ev[1]["joint"], ev[1]["q0"], ev[4], "ĐO XONG!")
        except queue.Empty: pass
        except Exception as exc: self._set_banner("warn", f"Lỗi giao diện: {exc}")
        if not self._closing:
            with suppress(Exception): self._after_id = self.root.after(40, self._poll_queue)
    def on_close(self) -> None:
        if self._closing: return
        self._closing = True
        if self._after_id is not None:
            with suppress(Exception): self.root.after_cancel(self._after_id)
            self._after_id = None
        if self.worker is not None:
            w, self.worker = self.worker, None
            w.stop()
        with suppress(Exception):
            import matplotlib.pyplot as plt
            plt.close(self.fig)
        with suppress(Exception): self.root.destroy()
def main(argv: list[str] | None = None) -> int:
    if not (raw := sys.argv[1:] if argv is None else list(argv)):
        import tkinter as tk
        with suppress(Exception):
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        root = tk.Tk()
        EncoderModalApp(root), root.mainloop()
        return 0
    p = argparse.ArgumentParser(description="GUI / CLI đo tần số riêng Robot 6-DOF bằng Encoder STM32.")
    p.add_argument("--mode", choices=("joint", "system"), default="system")
    for fl, kw in (("--joint", {"type": int, "default": 1}), ("--hits", {"type": int, "default": 3}), ("--duration", {"type": float, "default": 3.0}), ("--pose", {"default": "write"}), ("--csv", {"default": None}), ("--save-csv", {"default": None}), ("--demo", {"action": "store_true"}), ("--no-plot", {"action": "store_true"})): p.add_argument(fl, **kw)
    args = p.parse_args(raw)
    q0 = parse_pose_arg(args.pose)
    if args.demo: ht, he = generate_demo_data(q0, 100.0, float(args.duration), max(1, int(args.hits)))
    elif args.csv: ht, he = load_hits_csv(args.csv)
    else: return print("Chạy không tham số để mở GUI, hoặc truyền --demo / --csv <file.csv>.") or 1
    if args.save_csv: save_hits_csv(args.save_csv, ht, he, q0)
    res = analyze_joint_hits(ht, he, max(0, min(5, int(args.joint) - 1))) if args.mode == "joint" else analyze_system_fdd(ht, he, q0)
    print(format_report_text(res, None)[0])
    if not args.no_plot:
        import matplotlib.pyplot as plt
        fig = plt.figure(figsize=(10.5, 8.0), constrained_layout=True)
        render_figure_results(fig, res), plt.show()
    return 0
if __name__ == "__main__": raise SystemExit(main())
