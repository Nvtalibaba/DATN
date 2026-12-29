# -*- coding: utf-8 -*-
"""Làm mịn QuyDao theo đường Descartes (C25) — dùng thông số DH hiện hành từ `modules/thong_so_robot.py`."""
from __future__ import annotations

import math
from typing import Any, Dict, Tuple

import numpy as np

from .he_truc import R_sang_rpy_deg_lien_tuc, goc_lech_do, rpy_deg_sang_R
from .quy_dao import QuyDao

TOL_VI_TRI_XUONG_MM = 0.002
TOL_HUONG_XUONG_DO = 0.02
TOL_VI_TRI_LEN_MM = 0.05
TOL_HUONG_LEN_DO = 0.2
TOL_AN_SAU_MM = 0.0005
SAU_TOI_DA = 6
_F_MAU = np.array([0.25, 0.5, 0.75], dtype=np.float64)


def _dh_params() -> Tuple[Tuple[float, ...], Tuple[float, ...], Tuple[float, ...]]:
    from modules import thong_so_robot as _tsr

    return (
        tuple(float(x) for x in _tsr.A_MM),
        tuple(float(x) for x in _tsr.D_MM),
        tuple(float(x) for x in _tsr.ALPHA_DO),
    )


def fk_dau_but(q_rad: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Tính FK khung 6 trực tiếp từ `modules/dh_thuan.py` (tự khớp d1/lót đế & d6 đang cấu hình trên HMI)."""
    from modules import dh_thuan as _fk

    Rf, Pf = _fk.fk_tcp_batch(np.atleast_2d(np.asarray(q_rad, dtype=np.float64)), return_rot=True)
    return np.asarray(Rf, dtype=np.float64), np.asarray(Pf, dtype=np.float64)


def _fk1(q: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    a_mm, d_mm, alpha_do = _dh_params()
    T = np.eye(4, dtype=np.float64)
    zs = np.empty((6, 3), dtype=np.float64)
    os_ = np.empty((6, 3), dtype=np.float64)
    for j in range(6):
        zs[j] = T[:3, 2]
        os_[j] = T[:3, 3]
        c, s = math.cos(float(q[j])), math.sin(float(q[j]))
        al = math.radians(alpha_do[j])
        ca, sa = math.cos(al), math.sin(al)
        A = np.array(
            [
                [c, -s * ca, s * sa, a_mm[j] * c],
                [s, c * ca, -c * sa, a_mm[j] * s],
                [0.0, sa, ca, d_mm[j]],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        T = T @ A
    return T[:3, :3], T[:3, 3], zs, os_


def _log_so3(R: np.ndarray) -> np.ndarray:
    c = max(-1.0, min(1.0, (float(np.trace(R)) - 1.0) / 2.0))
    th = math.acos(c)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]], dtype=np.float64)
    if th < 1e-9:
        return 0.5 * w
    if math.pi - th < 1e-6:
        k = int(np.argmax(np.diag(R)))
        v = R[:, k] + np.eye(3)[k]
        return th * v / max(float(np.linalg.norm(v)), 1e-12)
    return (th / (2.0 * math.sin(th))) * w


def _exp_so3(w: np.ndarray) -> np.ndarray:
    th = float(np.linalg.norm(w))
    if th < 1e-12:
        return np.eye(3, dtype=np.float64)
    k = w / th
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]], dtype=np.float64)
    return np.eye(3) + math.sin(th) * K + (1.0 - math.cos(th)) * (K @ K)


def slerp_R(Ra: np.ndarray, Rb: np.ndarray, f: float) -> np.ndarray:
    return Ra @ _exp_so3(float(f) * _log_so3(Ra.T @ Rb))


def ik_newton(
    p_dich: np.ndarray,
    R_dich: np.ndarray,
    q0: np.ndarray,
    *,
    so_vong: int = 30,
    tol_p_mm: float = 1e-9,
    tol_r_rad: float = 1e-11,
) -> Tuple[np.ndarray, bool]:
    """IK số Gauss-Newton tinh chỉnh từ q0 gần nghiệm -> giữ nguyên nhánh IK."""
    q = np.asarray(q0, dtype=np.float64).copy()
    for _ in range(so_vong):
        R, p, zs, os_ = _fk1(q)
        ep = p_dich - p
        er = R @ _log_so3(R.T @ R_dich)
        if np.linalg.norm(ep) < tol_p_mm and np.linalg.norm(er) < tol_r_rad:
            return q, True
        J = np.empty((6, 6), dtype=np.float64)
        for j in range(6):
            J[:3, j] = np.cross(zs[j], p - os_[j])
            J[3:, j] = zs[j]
        e = np.concatenate([ep, er * 1000.0])
        Jw = J.copy()
        Jw[3:] *= 1000.0
        dq = np.linalg.lstsq(Jw, e, rcond=None)[0]
        q = q + dq
    R, p, _, _ = _fk1(q)
    ok = np.linalg.norm(p_dich - p) < 1e-6 and np.linalg.norm(_log_so3(R.T @ R_dich)) < 1e-8
    return q, bool(ok)


def lech_doan(q_a, q_b, p_a, p_b, R_a, R_b, f=_F_MAU) -> Tuple[float, float, float]:
    f_arr = np.asarray(f, dtype=np.float64)
    qf = q_a[None, :] + f_arr[:, None] * (q_b - q_a)[None, :]
    Rf, pf = fk_dau_but(qf)
    p_t = p_a[None, :] + f_arr[:, None] * (p_b - p_a)[None, :]
    w = _log_so3(R_a.T @ R_b)
    R_t = np.stack([R_a @ _exp_so3(float(fi) * w) for fi in f_arr])
    return (
        float(np.linalg.norm(pf - p_t, axis=1).max()),
        float(goc_lech_do(Rf, R_t).max()),
        float(pf[:, 2].min()),
    )


def lam_min_quy_dao(
    qd: QuyDao,
    *,
    tol_xuong_mm: float = TOL_VI_TRI_XUONG_MM,
    tol_xuong_do: float = TOL_HUONG_XUONG_DO,
    tol_len_mm: float = TOL_VI_TRI_LEN_MM,
    tol_len_do: float = TOL_HUONG_LEN_DO,
    tol_an_sau_mm: float = TOL_AN_SAU_MM,
    sau_toi_da: int = SAU_TOI_DA,
    q_min_do=None,
    q_max_do=None,
) -> Tuple[QuyDao, Dict[str, Any]]:
    if qd.q_deg is None or len(qd) < 2:
        return qd, {"bat": False, "ly_do": "không có q_deg"}
    q = np.radians(np.asarray(qd.q_deg, dtype=np.float64))
    R_all, p_all = fk_dau_but(q)
    xyz = np.asarray(qd.xyz_mm, dtype=np.float64)
    rpy = np.asarray(qd.rpy_deg, dtype=np.float64)
    t = np.asarray(qd.t_s, dtype=np.float64)
    pd = np.asarray(qd.but_xuong, dtype=bool)
    qmin = None if q_min_do is None else np.radians(np.asarray(q_min_do, dtype=np.float64))
    qmax = None if q_max_do is None else np.radians(np.asarray(q_max_do, dtype=np.float64))

    out_t = [t[0]]
    out_q = [q[0]]
    out_p = [p_all[0]]
    out_R = [R_all[0]]
    out_pd = [pd[0]]
    out_rpy: list[Any] = [rpy[0]]
    moi = [False]
    so_chen = 0
    so_ik_loi = 0

    def _xu_ly(ta, tb, qa, qb, pa, pb, Ra, Rb, pda, pdb, sau):
        nonlocal so_chen, so_ik_loi
        xuong = bool(pda and pdb)
        e_p, e_r, z_f = lech_doan(qa, qb, pa, pb, Ra, Rb)
        tp, tr = (tol_xuong_mm, tol_xuong_do) if xuong else (tol_len_mm, tol_len_do)
        dat = e_p <= tp and e_r <= tr and (not xuong or z_f >= min(pa[2], pb[2]) - tol_an_sau_mm)
        if dat or sau >= sau_toi_da:
            out_t.append(tb); out_q.append(qb); out_p.append(pb); out_R.append(Rb); out_pd.append(pdb)
            out_rpy.append(None); moi.append(False)
            return
        pm = 0.5 * (pa + pb)
        Rm = slerp_R(Ra, Rb, 0.5)
        qm, ok = ik_newton(pm, Rm, 0.5 * (qa + qb))
        if ok and qmin is not None and (np.any(qm < qmin - 1e-9) or np.any(qm > qmax + 1e-9)):
            ok = False
        if not ok or np.max(np.abs(qm - 0.5 * (qa + qb))) > math.radians(5.0):
            so_ik_loi += 1
            out_t.append(tb); out_q.append(qb); out_p.append(pb); out_R.append(Rb); out_pd.append(pdb)
            out_rpy.append(None); moi.append(False)
            return
        tm = 0.5 * (ta + tb)
        so_chen += 1
        _xu_ly(ta, tm, qa, qm, pa, pm, Ra, Rm, pda, xuong, sau + 1)
        out_rpy[-1] = "moi"; moi[-1] = True
        _xu_ly(tm, tb, qm, qb, pm, pb, Rm, Rb, xuong, pdb, sau + 1)

    for k in range(len(q) - 1):
        _xu_ly(t[k], t[k + 1], q[k], q[k + 1], p_all[k], p_all[k + 1], R_all[k], R_all[k + 1], pd[k], pd[k + 1], 0)
        out_rpy[-1] = rpy[k + 1]
        moi[-1] = False

    rpy_out = np.empty((len(out_t), 3), dtype=np.float64)
    for i, r in enumerate(out_rpy):
        rpy_out[i] = r if isinstance(r, np.ndarray) else R_sang_rpy_deg_lien_tuc(out_R[i], truoc=rpy_out[i - 1])
    moi_arr = np.asarray(moi, dtype=bool)
    xyz_out = np.asarray(out_p, dtype=np.float64)
    goc_idx = np.flatnonzero(~moi_arr)
    xyz_out[goc_idx] = xyz
    q_out = np.degrees(np.asarray(out_q, dtype=np.float64))
    q_out[goc_idx] = np.asarray(qd.q_deg, dtype=np.float64)

    meta = dict(qd.meta or {})
    info = {
        "bat": True,
        "so_diem_truoc": int(len(qd)),
        "so_diem_sau": int(len(out_t)),
        "so_diem_chen": int(so_chen),
        "so_ik_loi": int(so_ik_loi),
    }
    meta["lam_min_descartes"] = info
    qd_moi = QuyDao(
        t_s=np.asarray(out_t, dtype=np.float64),
        xyz_mm=xyz_out,
        rpy_deg=rpy_out,
        but_xuong=np.asarray(out_pd, dtype=bool),
        q_deg=q_out,
        meta=meta,
    )
    return qd_moi, info


__all__ = ["fk_dau_but", "slerp_R", "ik_newton", "lech_doan", "lam_min_quy_dao"]
