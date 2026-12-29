# -*- coding: utf-8 -*-
"""Làm tròn chuỗi tọa độ theo chiều dài cung (C53) để tay máy chạy êm không giật ở các góc nhỏ."""
from __future__ import annotations

from typing import Any, Dict, List, Tuple

import numpy as np

from .he_truc import rpy_deg_sang_R
from .lam_min_quy_dao import ik_newton
from .quy_dao import QuyDao

SIGMA_XUONG_MM, SIGMA_LEN_MM = 0.6, 2.0
BUOC_XUONG_MM, BUOC_LEN_MM = 0.6, 1.5
MIN_NHON_DO, CUA_SO_NHON_MM = 60.0, 1.5
LUOI_MM = 0.2
DU_AN_MM = 0.008


def _gauss_1d(arr: np.ndarray, sigma: float) -> np.ndarray:
    try:
        from scipy.ndimage import gaussian_filter1d

        return gaussian_filter1d(arr, sigma, axis=0)
    except Exception:
        rad = max(1, int(np.ceil(4.0 * sigma)))
        x = np.arange(-rad, rad + 1, dtype=np.float64)
        k = np.exp(-0.5 * (x / max(sigma, 1e-6)) ** 2)
        k /= k.sum()
        pad = np.vstack([np.repeat(arr[:1], rad, 0), arr, np.repeat(arr[-1:], rad, 0)])
        return np.column_stack([np.convolve(pad[:, c], k, "valid") for c in range(arr.shape[1])])


def _mui_nhon(P: np.ndarray, s: np.ndarray) -> List[int]:
    if s[-1] < 2.0 * CUA_SO_NHON_MM:
        return []
    lay = lambda x: np.column_stack([np.interp(x, s, P[:, k]) for k in range(P.shape[1])])
    truoc = P - lay(np.maximum(s - CUA_SO_NHON_MM, 0.0))
    sau = lay(np.minimum(s + CUA_SO_NHON_MM, s[-1])) - P
    n = np.linalg.norm(truoc, axis=1) * np.linalg.norm(sau, axis=1)
    goc = np.degrees(np.arccos(np.clip(np.sum(truoc * sau, axis=1) / np.maximum(n, 1e-9), -1.0, 1.0)))
    goc[(s < 0.5) | (s > s[-1] - 0.5) | (n < 1e-6)] = 0.0
    ra: List[int] = []
    for i in np.argsort(goc)[::-1]:
        if goc[i] < MIN_NHON_DO:
            break
        if all(abs(s[i] - s[j]) > CUA_SO_NHON_MM for j in ra):
            ra.append(int(i))
    return sorted(ra)


def _tron_doan(s: np.ndarray, X: np.ndarray, sigma: float, buoc: float) -> Tuple[np.ndarray, np.ndarray]:
    dai = float(s[-1] - s[0])
    n = max(2, int(np.ceil(dai / LUOI_MM)) + 1)
    g = np.linspace(s[0], s[-1], n)
    Y = np.column_stack([np.interp(g, s, X[:, k]) for k in range(X.shape[1])])
    sg = min(sigma, dai / 6.0) / max(dai / (n - 1), 1e-9)
    if sg > 0.3:
        nen = Y[0] + (Y[-1] - Y[0]) * np.linspace(0.0, 1.0, n)[:, None]
        m = min(n - 1, int(4 * sg) + 1)
        D = Y - nen
        D = np.vstack([-D[m:0:-1], D, -D[-2 : -m - 2 : -1]])
        Y = nen + _gauss_1d(D, sg)[m : m + n]
        Y[0], Y[-1] = X[0], X[-1]
    k = max(2, int(round(dai / buoc)) + 1)
    t = np.linspace(s[0], s[-1], k)
    return t, np.column_stack([np.interp(t, g, Y[:, c]) for c in range(X.shape[1])])


def lam_tron_net(qd: QuyDao, *, q_min_do=None, q_max_do=None) -> Tuple[QuyDao, Dict[str, Any]]:
    """Trả (QuyDao đã làm tròn, thông tin). Nếu điểm nào không giải được IK thì giữ nguyên QuyDao gốc."""
    if qd.q_deg is None or len(qd) < 4:
        return qd, {"bat": False, "ly_do": "không có q_deg"}
    P, A, t, pd, q = (np.asarray(x) for x in (qd.xyz_mm, qd.rpy_deg, qd.t_s, qd.but_xuong, qd.q_deg))
    A = np.unwrap(np.asarray(A, dtype=np.float64), axis=0, period=360.0)
    buoc = np.sqrt(np.sum(np.diff(P, axis=0) ** 2, axis=1) + (0.15 ** 2) * np.sum(np.diff(A, axis=0) ** 2, axis=1))
    doan_xuong = pd[:-1] & pd[1:]
    moc = [0] + [k for k in range(1, len(P) - 1) if doan_xuong[k] != doan_xuong[k - 1]] + [len(P) - 1]
    ra_t = [t[:1]]
    ra_X = [np.hstack([P[:1], A[:1]])]
    ra_q = [q[:1]]
    ra_pd = [pd[:1]]
    lech = [0.0]
    so_nhon = 0

    for a, b in zip(moc[:-1], moc[1:]):
        xuong = bool(doan_xuong[a])
        s = np.r_[0.0, np.cumsum(buoc[a:b])]
        giu = np.r_[True, np.diff(s) > 1e-9]
        giu[-1] = True
        i = np.flatnonzero(giu) + a
        s = s[giu]
        if len(i) >= 2 and s[-1] - s[-2] <= 1e-9:
            i = np.delete(i, -2)
            s = np.delete(s, -2)
        if len(i) < 2 or s[-1] < 1e-6:
            ra_t.append(t[b : b + 1])
            ra_X.append(np.hstack([P[b : b + 1], A[b : b + 1]]))
            ra_q.append(q[b : b + 1])
            ra_pd.append(pd[b : b + 1])
            continue
        X = np.hstack([P[i], A[i]])
        nhon = _mui_nhon(P[i], s) if xuong else []
        so_nhon += len(nhon)
        cat = [0] + nhon + [len(i) - 1]
        for c0, c1 in zip(cat[:-1], cat[1:]):
            if c1 <= c0:
                continue
            sm, Xm = _tron_doan(
                s[c0 : c1 + 1],
                X[c0 : c1 + 1],
                SIGMA_XUONG_MM if xuong else SIGMA_LEN_MM,
                BUOC_XUONG_MM if xuong else BUOC_LEN_MM,
            )
            Xm[:, 2] = np.maximum(Xm[:, 2], P[a : b + 1, 2].min() + (DU_AN_MM if xuong else 0.0))
            if xuong:
                goc = np.column_stack([np.interp(sm, s, P[i, k]) for k in range(3)])
                lech.append(float(np.linalg.norm(Xm[:, :3] - goc, axis=1).max()))
            ra_t.append(np.interp(sm[1:], s, t[i]))
            ra_X.append(Xm[1:])
            ra_q.append(np.column_stack([np.interp(sm[1:], s, q[i, k]) for k in range(6)]))
            ra_pd.append(np.full(len(sm) - 1, xuong, dtype=bool))
        ra_pd[-1][-1] = pd[b]

    T = np.concatenate(ra_t)
    X = np.vstack(ra_X)
    Q = np.vstack(ra_q)
    K = np.concatenate(ra_pd)
    R = rpy_deg_sang_R(X[:, 3:6])
    X[:, 3:6] = np.where(np.abs(X[:, 3:6]) > 180.0, (X[:, 3:6] + 180.0) % 360.0 - 180.0, X[:, 3:6])
    qmin = None if q_min_do is None else np.asarray(q_min_do, dtype=np.float64)
    qmax = None if q_max_do is None else np.asarray(q_max_do, dtype=np.float64)
    for k in range(len(X)):
        r, ok = ik_newton(X[k, :3], R[k], np.radians(Q[k]))
        r = np.degrees(r)
        if not ok or np.abs(r - Q[k]).max() > 5.0 or (qmin is not None and (np.any(r < qmin - 1e-9) or np.any(r > qmax + 1e-9))):
            return qd, {"bat": False, "ly_do": f"IK không giải được ở điểm {k}"}
        Q[k] = r
    T = np.maximum.accumulate(T) + 1e-7 * np.arange(len(T))
    moi = QuyDao(t_s=T, xyz_mm=X[:, :3], rpy_deg=X[:, 3:6], but_xuong=K, q_deg=Q, meta=dict(qd.meta or {}))
    info = {
        "bat": True,
        "so_diem_truoc": int(len(qd)),
        "so_diem_sau": int(len(T)),
        "so_mui_nhon": int(so_nhon),
        "lech_net_max_mm": round(float(max(lech)), 4),
    }
    moi.meta["lam_tron_net"] = info
    return moi, info


__all__ = ["lam_tron_net"]
