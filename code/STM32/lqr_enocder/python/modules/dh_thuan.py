# v417
"""Forward kinematics, analytical batch Jacobian, Velocity Ellipsoid Axes & Decoupli..."""
import math
from _struct import Struct as _Struct
from .thong_so_robot import A_MM, D_MM, ALPHA_DO, ALPHA_COS as _CA, ALPHA_SIN as _SA, make_lazy_np

np = make_lazy_np(globals())
_PACK16_INTO = _Struct('=16d').pack_into
_EYE4_BYTES = _Struct('=16d').pack(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
_LAZY_DH_CACHE = {}

def _sync_dh_scalars(a_mm, d_mm):
    global A_MM, D_MM, A, D, _A, _D, _DH_STEP_PARAMS
    global _A1_VAL, _A2_VAL, _D1_VAL, _D4_VAL, _D6_VAL
    global _A1_M, _A2_M, _D1_M, _D4_M, _D6_M, _IS_STD_SPHERICAL_WRIST
    A_MM = A = a_mm
    D_MM = D = d_mm
    _A, _D = tuple(float(v) for v in a_mm), tuple(float(v) for v in d_mm)
    _DH_STEP_PARAMS = tuple(zip(_CA, _SA, _A, _D))
    _A1_VAL, _A2_VAL = _A[0], _A[1]
    _D1_VAL, _D4_VAL, _D6_VAL = _D[0], _D[3], _D[5]
    _A1_M, _A2_M = _A[0] * 1e-03, _A[1] * 1e-03
    _D1_M, _D4_M, _D6_M = _D[0] * 1e-03, _D[3] * 1e-03, _D[5] * 1e-03
    _IS_STD_SPHERICAL_WRIST = (
        tuple(ALPHA_DO) == (90.0, 0.0, 90.0, -90.0, 90.0, 0.0)
        and _A[2:] == (0.0, 0.0, 0.0, 0.0)
        and (_D[1], _D[2], _D[4]) == (0.0, 0.0, 0.0)
    )

_sync_dh_scalars(A_MM, D_MM)

_LAZY_DH_KEYS = ('ALPHA', '_CA_ARR', '_SA_ARR', '_A_ARR', '_D_ARR', '_EYE4', '_Z0_UNIT', '_P0_ZERO')

def _get_lazy_dh_const(name):
    if name not in _LAZY_DH_CACHE:
        consts = {
            'ALPHA': np.radians(ALPHA_DO),
            '_CA_ARR': np.array(_CA, dtype=np.float64), '_SA_ARR': np.array(_SA, dtype=np.float64),
            '_A_ARR': np.array(_A, dtype=np.float64), '_D_ARR': np.array(_D, dtype=np.float64),
            '_EYE4': np.eye(4, dtype=np.float64),
            '_Z0_UNIT': np.array([0.0, 0.0, 1.0], dtype=np.float64),
            '_P0_ZERO': np.array([0.0, 0.0, 0.0], dtype=np.float64),
        }
        for arr in consts.values():
            arr.setflags(write=False)
        _LAZY_DH_CACHE.update(consts)
    return _LAZY_DH_CACHE[name]

def __getattr__(name):
    if name in _LAZY_DH_KEYS:
        val = _get_lazy_dh_const(name)
        globals()[name] = val
        return val
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

def fk_all(q, _cos=math.cos, _sin=math.sin, _pack_into=_PACK16_INTO, _params=_DH_STEP_PARAMS, _eye4_b=_EYE4_BYTES):
    """q[6] rad -> 7 khung T_0^0 .. T_0^6 (mảng (7, 4, 4), mm)."""
    _frombuf, _f64 = np.frombuffer, np.float64
    q0, q1, q2, q3, q4, q5 = q.tolist() if hasattr(q, 'shape') and q.shape == (6,) and hasattr(q, 'tolist') else (float(q[0]), float(q[1]), float(q[2]), float(q[3]), float(q[4]), float(q[5]))
    buf = bytearray(896)
    buf[:128] = _eye4_b
    r00, r01, r02, p0 = (1.0, 0.0, 0.0, 0.0)
    r10, r11, r12, p1 = (0.0, 1.0, 0.0, 0.0)
    r20, r21, r22, p2 = (0.0, 0.0, 1.0, 0.0)
    offset = 128
    for qi, (ca, sa, a, d) in zip((q0, q1, q2, q3, q4, q5), _params):
        c, s = _cos(qi), _sin(qi)
        n00, n10, n20 = r00 * c + r01 * s, r10 * c + r11 * s, r20 * c + r21 * s
        a10, a11, a20, a21, a30, a31 = -s * ca, c * ca, s * sa, -c * sa, a * c, a * s
        n01, n11, n21 = r00 * a10 + r01 * a11 + r02 * sa, r10 * a10 + r11 * a11 + r12 * sa, r20 * a10 + r21 * a11 + r22 * sa
        n02, n12, n22 = r00 * a20 + r01 * a21 + r02 * ca, r10 * a20 + r11 * a21 + r12 * ca, r20 * a20 + r21 * a21 + r22 * ca
        np0, np1, np2 = r00 * a30 + r01 * a31 + r02 * d + p0, r10 * a30 + r11 * a31 + r12 * d + p1, r20 * a30 + r21 * a31 + r22 * d + p2
        _pack_into(buf, offset, n00, n01, n02, np0, n10, n11, n12, np1, n20, n21, n22, np2, 0.0, 0.0, 0.0, 1.0)
        offset += 128
        r00, r01, r02, p0 = (n00, n01, n02, np0)
        r10, r11, r12, p1 = (n10, n11, n12, np1)
        r20, r21, r22, p2 = (n20, n21, n22, np2)
    return _frombuf(buf, dtype=_f64).reshape((7, 4, 4))

def _as_q_rad_2d(Q_rad):
    """Chuẩn hóa đầu vào góc khớp thành mảng 2D float64 (N, 6); chặn sai shape như (N, 7)."""
    _asarray, _f64 = np.asarray, np.float64
    Q_arr = Q_rad if isinstance(Q_rad, np.ndarray) and Q_rad.dtype == _f64 else _asarray(Q_rad, dtype=_f64)
    if Q_arr.ndim == 1:
        if Q_arr.shape[0] != 6:
            raise ValueError(f'Mảng 1D góc khớp phải có đúng 6 phần tử, nhận {Q_arr.shape}')
        return Q_arr[None, :]
    if Q_arr.ndim != 2 or Q_arr.shape[1] != 6:
        hint = ' (cắt bỏ cột thời gian bằng pts[:, 1:7])' if Q_arr.ndim == 2 and Q_arr.shape[1] == 7 else ''
        raise ValueError(f'Mảng góc khớp phải có shape (N, 6), nhận {Q_arr.shape}{hint}')
    return Q_arr

def _resolve_out(out, N, tail_shape, fill_zero=False):
    """Kiểm tra bộ đệm out và trả view zero-copy đúng shape (N, *tail_shape)."""
    if out is None:
        return (np.zeros if fill_zero else np.empty)((N,) + tail_shape, dtype=np.float64)
    if not hasattr(out, 'shape') or out.ndim != 1 + len(tail_shape) or out.shape[1:] != tail_shape or out.shape[0] < N:
        raise ValueError(f'out phải có shape (>={N}, {", ".join(map(str, tail_shape))}), nhận {getattr(out, "shape", type(out))}')
    target = out[:N]
    if fill_zero:
        target[...] = 0.0
    return target

def _spherical_wrist_trig(Q_arr, workspace=None):
    """Tính chung (c1, s1, c2, s2, c23, s23, c4, s4, c5, s5) cho cổ tay cầu, hỗ trợ workspace zero-alloc."""
    N = len(Q_arr)
    if workspace is not None and workspace.get('N', 0) >= N:
        ws = workspace
        q23 = np.add(Q_arr[:, 1], Q_arr[:, 2], out=ws['q23'][:N])
        res = []
        for src, ck, sk in ((Q_arr[:, 0], 'c1', 's1'), (Q_arr[:, 1], 'c2', 's2'), (q23, 'c23', 's23'), (Q_arr[:, 3], 'c4', 's4'), (Q_arr[:, 4], 'c5', 's5')):
            res.append(np.cos(src, out=ws[ck][:N]))
            res.append(np.sin(src, out=ws[sk][:N]))
        return tuple(res)
    qT = np.empty((5, N), dtype=np.float64)
    qT[0], qT[1], qT[2], qT[3] = Q_arr[:, 0], Q_arr[:, 1], Q_arr[:, 3], Q_arr[:, 4]
    np.add(Q_arr[:, 1], Q_arr[:, 2], out=qT[4])
    C, S = np.cos(qT), np.sin(qT)
    return C[0], S[0], C[1], S[1], C[4], S[4], C[2], S[2], C[3], S[3]

def _resolve_d6_override(d6_override_mm):
    if d6_override_mm is None:
        return _D6_VAL
    if isinstance(d6_override_mm, bool):
        raise ValueError(f'd6_override_mm không hợp lệ: {d6_override_mm!r}')
    d6 = float(d6_override_mm)
    if not math.isfinite(d6):
        raise ValueError(f'd6_override_mm phải hữu hạn, nhận {d6_override_mm!r}')
    return d6

def _fill_dh_Ai(Ai, c, s, i, d_override=None):
    """Điền ma trận biến đổi DH tiêu chuẩn A_i cho khâu thứ i vào bộ đệm (N, 4, 4)."""
    ca, sa, a_val, d_val = _DH_STEP_PARAMS[i]
    if d_override is not None:
        d_val = d_override
    Ai[:, 0, 0], Ai[:, 0, 1], Ai[:, 0, 2], Ai[:, 0, 3] = c, -s * ca, s * sa, a_val * c
    Ai[:, 1, 0], Ai[:, 1, 1], Ai[:, 1, 2], Ai[:, 1, 3] = s, c * ca, -c * sa, a_val * s
    Ai[:, 2, 0], Ai[:, 2, 1], Ai[:, 2, 2], Ai[:, 2, 3] = 0.0, sa, ca, d_val

def _dh_chain_batch(Q_arr, *, out_T=None, all_T=None, all_pts=None, zp_buf=None, workspace=None, d6_override_mm=None):
    """Nhân chuỗi 6 ma trận DH tổng quát dùng chung cho FK/Jacobian phi cổ tay cầu & all_links."""
    N = len(Q_arr)
    has_ws = workspace is not None and workspace.get('N', 0) >= N and ('Ai' in workspace)
    Ai = workspace['Ai'][:N] if has_ws else np.zeros((N, 4, 4), dtype=np.float64)
    if has_ws:
        Ai[:, :, :] = 0.0
    Ai[:, 3, 3] = 1.0
    use_ws_t = has_ws and ('T_curr' in workspace) and ('T_next' in workspace)
    if use_ws_t:
        T_curr, T_next = workspace['T_curr'][:N], workspace['T_next'][:N]
        c_buf, s_buf = workspace.get('c'), workspace.get('s')
    else:
        T_curr = out_T if out_T is not None else np.zeros((N, 4, 4), dtype=np.float64)
        T_next = c_buf = s_buf = None
    d6_ov = None if d6_override_mm is None else _resolve_d6_override(d6_override_mm)
    for i in range(6):
        qi = Q_arr[:, i]
        c = np.cos(qi, out=c_buf[:N]) if c_buf is not None else np.cos(qi)
        s = np.sin(qi, out=s_buf[:N]) if s_buf is not None else np.sin(qi)
        _fill_dh_Ai(Ai, c, s, i, d_override=d6_ov if i == 5 else None)
        if i == 0:
            if out_T is not None or use_ws_t:
                T_curr[:] = Ai
            else:
                T_curr = Ai.copy()
        elif T_next is not None:
            np.matmul(T_curr, Ai, out=T_next)
            T_curr[:] = T_next
        elif out_T is not None:
            T_curr[:] = np.matmul(T_curr, Ai)
        else:
            T_curr = np.matmul(T_curr, Ai)
        if all_T is not None:
            all_T[:, i + 1] = T_curr
        if all_pts is not None:
            all_pts[:, i + 1, :] = T_curr[:, :3, 3]
        if zp_buf is not None and i < 5:
            zp_buf[0][i + 1], zp_buf[1][i + 1] = T_curr[:, :3, 2], T_curr[:, :3, 3]
    return T_curr

def _spherical_wrist_geom(Q_arr, a1, a2, d1, d4, d6, workspace=None, *, need_z4=False):
    """Tính chung tọa độ khớp (p2, p4, pe) và trục cổ tay (z3, z4, z5) cho cổ tay cầu chuẩn."""
    c1, s1, c2, s2, c23, s23, c4, s4, c5, s5 = _spherical_wrist_trig(Q_arr, workspace)
    c4s5, s4s5 = c4 * s5, s4 * s5
    m2 = c23 * c4s5 + s23 * c5
    z5_0, z5_1, z5_2 = c1 * m2 + s1 * s4s5, s1 * m2 - c1 * s4s5, s23 * c4s5 - c23 * c5
    r2 = a1 + a2 * c2
    p2_0, p2_1, p2_2 = c1 * r2, s1 * r2, d1 + a2 * s2
    z3_0, z3_1, z3_2 = c1 * s23, s1 * s23, -c23
    p4_0, p4_1, p4_2 = p2_0 + d4 * z3_0, p2_1 + d4 * z3_1, p2_2 + d4 * z3_2
    pe_0, pe_1, pe_2 = p4_0 + d6 * z5_0, p4_1 + d6 * z5_1, p4_2 + d6 * z5_2
    if not need_z4:
        return (c1, s1, c23, s23, c4, s4, c5, s5, p2_0, p2_1, p2_2, p4_0, p4_1, p4_2, pe_0, pe_1, pe_2, z5_0, z5_1, z5_2)
    z4_0, z4_1, z4_2 = c4 * s1 - s4 * (c1 * c23), -c4 * c1 - s4 * (s1 * c23), -s4 * s23
    return (c1, s1, p2_0, p2_1, p2_2, p4_0, p4_1, p4_2, pe_0, pe_1, pe_2, z3_0, z3_1, z3_2, z4_0, z4_1, z4_2, z5_0, z5_1, z5_2)

def fk_batch(Q_rad, return_full=False, out=None, workspace=None, all_links=False, d6_override_mm=None):
    """Tính toán động học thuận TCP đồng thời cho cả chuỗi N điểm góc khớp (Round 18 / Round 26).

    Mặc định ``return_full=False`` trả ``(N, 3)`` tọa độ TCP (mm); ``return_full=True`` trả ``(N, 4, 4)`` T_0^6;
    ``all_links=True`` trả ``(N, 7, 4, 4)`` toàn bộ chuỗi biến đổi thuần nhất ``T_0^0 .. T_0^6``.
    """
    Q_arr = _as_q_rad_2d(Q_rad)
    if all_links:
        return fk_all_joints_batch(Q_arr, out=out, return_transforms=True, d6_override_mm=d6_override_mm)
    N = len(Q_arr)
    a1, a2 = (_A1_VAL, _A2_VAL)
    d1, d4, d6 = (_D1_VAL, _D4_VAL, _resolve_d6_override(d6_override_mm))
    if not return_full:
        p = _resolve_out(out, N, (3,))
        if not _IS_STD_SPHERICAL_WRIST:
            p[:] = _dh_chain_batch(Q_arr, workspace=workspace, d6_override_mm=d6_override_mm)[:, :3, 3]
            return p
        p[:, 0], p[:, 1], p[:, 2] = _spherical_wrist_geom(Q_arr, a1, a2, d1, d4, d6, workspace)[14:17]
        return p
    T = _resolve_out(out, N, (4, 4))
    T[:, 3, :3], T[:, 3, 3] = 0.0, 1.0
    if _IS_STD_SPHERICAL_WRIST:
        c1, s1, c23, s23, c4, s4, c5, s5, _, _, _, _, _, _, pe_0, pe_1, pe_2, z5_0, z5_1, z5_2 = _spherical_wrist_geom(Q_arr, a1, a2, d1, d4, d6, workspace)
        c6, s6, c4c5, s4c5 = np.cos(Q_arr[:, 5]), np.sin(Q_arr[:, 5]), c4 * c5, s4 * c5
        T[:, 0, 2], T[:, 1, 2], T[:, 2, 2] = z5_0, z5_1, z5_2
        T[:, 0, 3], T[:, 1, 3], T[:, 2, 3] = pe_0, pe_1, pe_2
        for col_i, r0, r1, r2 in ((0, c4c5 * c6 - s4 * s6, s4c5 * c6 + c4 * s6, -s5 * c6), (1, -c4c5 * s6 - s4 * c6, -s4c5 * s6 + c4 * c6, s5 * s6)):
            m_i = c23 * r0 + s23 * r2
            T[:, 0, col_i], T[:, 1, col_i], T[:, 2, col_i] = c1 * m_i + s1 * r1, s1 * m_i - c1 * r1, s23 * r0 - c23 * r2
        return T
    return _dh_chain_batch(Q_arr, out_T=T, workspace=workspace, d6_override_mm=d6_override_mm)

def fk_tcp_batch(q_rad_arr, out=None, return_full=False, return_rot=False, workspace=None, d6_override_mm=None):
    """Động học thuận TCP vector hóa C-broadcast (0 vòng lặp qua N điểm, sai số < 1e-15 m).

    - Mặc định ``return_full=False, return_rot=False``: trả ``(N, 3)`` tọa độ TCP ``[X, Y, Z]`` (mm),
      hỗ trợ điền zero-copy vào ``out[:N]`` (luôn trả về đúng shape ``(N, 3)``).
    - ``return_full=True``: trả ``(N, 4, 4)`` ma trận biến đổi thuần nhất ``T_0^6`` (hoặc ``out[:N]``).
    - ``return_rot=True``: trả cặp ``(R_N33, P_N3)`` với ma trận xoay ``SO(3)`` và vị trí TCP (hỗ trợ ``out=(out_R, out_P)``).
    """
    Q_arr = _as_q_rad_2d(q_rad_arr)
    if return_rot:
        N = len(Q_arr)
        T = fk_batch(Q_arr, return_full=True, workspace=workspace, d6_override_mm=d6_override_mm)
        if out is None:
            return (T[:, :3, :3], T[:, :3, 3])
        if not isinstance(out, (tuple, list)) or len(out) != 2:
            raise ValueError('out khi return_rot=True phải là tuple (out_R, out_P)')
        R_out = _resolve_out(out[0], N, (3, 3)) if out[0] is not None else T[:, :3, :3]
        P_out = _resolve_out(out[1], N, (3,)) if out[1] is not None else T[:, :3, 3]
        if out[0] is not None:
            R_out[:] = T[:, :3, :3]
        if out[1] is not None:
            P_out[:] = T[:, :3, 3]
        return (R_out, P_out)
    return fk_batch(Q_arr, return_full=return_full, out=out, workspace=workspace, d6_override_mm=d6_override_mm)

def _jacobian_spherical_wrist_closed(Q_arr, J, *, meters=False):
    """Jacobian hình học đóng cho cổ tay cầu chuẩn alpha=(90,0,90,-90,90,0): không matmul (N,4,4)."""
    N = len(Q_arr)
    a1, a2, d1, d4, d6 = (_A1_M, _A2_M, _D1_M, _D4_M, _D6_M) if meters else (_A1_VAL, _A2_VAL, _D1_VAL, _D4_VAL, _D6_VAL)
    c1, s1, p2_0, p2_1, p2_2, _, _, _, pe_0, pe_1, pe_2, z3_0, z3_1, z3_2, z4_0, z4_1, z4_2, z5_0, z5_1, z5_2 = _spherical_wrist_geom(Q_arr, a1, a2, d1, d4, d6, need_z4=True)
    Jw = np.zeros((6, 6, N), dtype=np.float64)
    Jw[0, 0], Jw[1, 0], Jw[5, 0] = -pe_1, pe_0, 1.0
    Jw[3, 5], Jw[4, 5], Jw[5, 5] = z5_0, z5_1, z5_2
    for col_i, rx, ry, rz in ((1, pe_0 - a1 * c1, pe_1 - a1 * s1, pe_2 - d1), (2, pe_0 - p2_0, pe_1 - p2_1, pe_2 - p2_2)):
        Jw[0, col_i], Jw[1, col_i], Jw[2, col_i], Jw[3, col_i], Jw[4, col_i] = -c1 * rz, -s1 * rz, s1 * ry + c1 * rx, s1, -c1
    for col_i, zx, zy, zz, rx, ry, rz in ((3, z3_0, z3_1, z3_2, pe_0 - p2_0, pe_1 - p2_1, pe_2 - p2_2), (4, z4_0, z4_1, z4_2, d6 * z5_0, d6 * z5_1, d6 * z5_2)):
        Jw[0, col_i], Jw[1, col_i], Jw[2, col_i] = zy * rz - zz * ry, zz * rx - zx * rz, zx * ry - zy * rx
        Jw[3, col_i], Jw[4, col_i], Jw[5, col_i] = zx, zy, zz
    if J is None:
        return np.ascontiguousarray(Jw.transpose(2, 0, 1))
    J[...] = Jw.transpose(2, 0, 1)
    return J

def jacobian_batch(Q_rad, out=None, workspace=None):
    """Tính toán ma trận Jacobian hình học 6x6 J(q) cho chuỗi N tư thế đồng thời (Round..."""
    Q_arr = _as_q_rad_2d(Q_rad)
    N = len(Q_arr)
    out_tgt = _resolve_out(out, N, (6, 6)) if out is not None else None
    if workspace is None and _IS_STD_SPHERICAL_WRIST:
        return _jacobian_spherical_wrist_closed(Q_arr, out_tgt)
    J = out_tgt if out_tgt is not None else np.zeros((N, 6, 6), dtype=np.float64)
    if out_tgt is not None:
        J[...] = 0.0
    has_ws = workspace is not None and workspace.get('N', 0) >= N and ('z' in workspace)
    if has_ws:
        z_buf, p_buf, r_buf = workspace['z'][:, :N, :], workspace['p'][:, :N, :], workspace['r'][:N]
        z_buf[:, :, :], p_buf[:, :, :] = 0.0, 0.0
    else:
        z_buf, p_buf = np.zeros((6, N, 3), dtype=np.float64), np.zeros((6, N, 3), dtype=np.float64)
        r_buf = np.empty((N, 3), dtype=np.float64)
    z_buf[0, :, 2] = 1.0
    p6 = _dh_chain_batch(Q_arr, zp_buf=(z_buf, p_buf), workspace=workspace if has_ws else None)[:, :3, 3]
    for i in range(6):
        zi, pi = z_buf[i], p_buf[i]
        np.subtract(p6, pi, out=r_buf)
        J[:, 0, i] = zi[:, 1] * r_buf[:, 2] - zi[:, 2] * r_buf[:, 1]
        J[:, 1, i] = zi[:, 2] * r_buf[:, 0] - zi[:, 0] * r_buf[:, 2]
        J[:, 2, i] = zi[:, 0] * r_buf[:, 1] - zi[:, 1] * r_buf[:, 0]
        J[:, 3:6, i] = zi
    return J

def yoshikawa_manipulability_batch(Q_rad, J_batch=None, out=None):
    """Tính toán chỉ số khả năng thao tác Yoshikawa w = |det(J)| cho N tư thế (Round 21)."""
    if J_batch is None:
        J_batch = jacobian_batch(Q_rad)
    J_arr = J_batch if (isinstance(J_batch, np.ndarray) and J_batch.dtype == np.float64) else np.asarray(J_batch, dtype=np.float64)
    w = _resolve_out(out, len(J_arr), ())
    if len(J_arr) == 0:
        return w
    fin = np.all(np.isfinite(J_arr), axis=(1, 2))
    w[:] = np.where(fin, np.abs(np.linalg.det(np.where(fin[:, None, None], J_arr, 0.0))), 0.0)
    return w

def fk_all_joints_batch(Q_rad, out=None, return_transforms=False, d6_override_mm=None):
    """Batch Full-Link Chain Kinematics (Round 22)."""
    Q_arr = _as_q_rad_2d(Q_rad)
    N = len(Q_arr)
    d6_val = _resolve_d6_override(d6_override_mm)
    if return_transforms:
        F_all = _resolve_out(out, N, (7, 4, 4), fill_zero=True)
        for k in range(4):
            F_all[:, 0, k, k] = 1.0
        if N > 0:
            _dh_chain_batch(Q_arr, all_T=F_all, d6_override_mm=d6_override_mm)
        return F_all
    pts_all = _resolve_out(out, N, (7, 3), fill_zero=True)
    if N == 0:
        return pts_all
    if _IS_STD_SPHERICAL_WRIST:
        a1, d1 = _A1_VAL, _D1_VAL
        c1, s1, _, _, _, _, _, _, p2_0, p2_1, p2_2, p4_0, p4_1, p4_2, pe_0, pe_1, pe_2, _, _, _ = _spherical_wrist_geom(Q_arr, a1, _A2_VAL, d1, _D4_VAL, d6_val)
        pts_all[:, 1, 0], pts_all[:, 1, 1], pts_all[:, 1, 2] = a1 * c1, a1 * s1, d1
        pts_all[:, 2, 0], pts_all[:, 2, 1], pts_all[:, 2, 2] = p2_0, p2_1, p2_2
        pts_all[:, 3, :] = pts_all[:, 2, :]
        pts_all[:, 4, 0], pts_all[:, 4, 1], pts_all[:, 4, 2] = p4_0, p4_1, p4_2
        pts_all[:, 5, :] = pts_all[:, 4, :]
        pts_all[:, 6, 0], pts_all[:, 6, 1], pts_all[:, 6, 2] = pe_0, pe_1, pe_2
        return pts_all
    _dh_chain_batch(Q_arr, all_pts=pts_all, d6_override_mm=d6_override_mm)
    return pts_all

_COLLISION_SEG_PAIRS = ((0, 1, 2, 4), (0, 1, 4, 6), (1, 2, 4, 6))

def _seg_seg_dist_sq_batch(p1, q1, p2, q2):
    """Vectorized exact 3D segment-to-segment squared distance (Ericson §5.1.9) for (N, 3) batches."""
    _sum, _where, _clip = np.sum, np.where, np.clip
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f, c, b = _sum(d1 * d1, axis=1), _sum(d2 * d2, axis=1), _sum(d2 * r, axis=1), _sum(d1 * r, axis=1), _sum(d1 * d2, axis=1)
    denom, eps = a * e - b * b, 1e-12
    a_ok, e_ok, d_ok = a > eps, e > eps, denom > eps
    a_safe, e_safe = _where(a_ok, a, 1.0), _where(e_ok, e, 1.0)
    s = _where(d_ok, _clip((b * f - c * e) / _where(d_ok, denom, 1.0), 0.0, 1.0), 0.0)
    t_nom = b * s + f
    t_neg, t_gt = t_nom < 0.0, t_nom > e
    t = _where(t_neg, 0.0, _where(t_gt, 1.0, t_nom / e_safe))
    s = _where(a_ok, _where(t_neg, _clip(-c / a_safe, 0.0, 1.0), _where(t_gt, _clip((b - c) / a_safe, 0.0, 1.0), s)), 0.0)
    t = _where(e_ok, _where(a_ok, t, _clip(f / e_safe, 0.0, 1.0)), 0.0)
    s = _where(e_ok, s, _where(a_ok, _clip(-c / a_safe, 0.0, 1.0), 0.0))
    diff = (p1 + s[:, None] * d1) - (p2 + t[:, None] * d2)
    return _sum(diff * diff, axis=1)

def check_workspace_and_self_collision_batch(Q_rad, r_min=150.0, r_max=None, z_min=-15.0, z_max=None, min_link_clearance=60.0, out=None, workspace=None, _pairs=_COLLISION_SEG_PAIRS):
    """Vectorized Workspace Boundary & 6-DOF Segment-to-Segment Inter-Link Self-Collision Checker."""
    if r_max is None or z_max is None:
        from . import thong_so_robot as _tsr
        if r_max is None:
            r_max = math.hypot(float(_tsr.A_MM[0]), float(_tsr.D_MM[0])) + float(_tsr.R_WRIST_MAX_MM) + float(_tsr.D_MM[5]) + 20.0
        if z_max is None:
            z_max = float(_tsr.D_MM[0]) + float(_tsr.R_WRIST_MAX_MM) + float(_tsr.D_MM[5]) + 50.0
    Q_raw = Q_rad if (isinstance(Q_rad, np.ndarray) and Q_rad.dtype == np.float64) else np.asarray(Q_rad, dtype=np.float64)
    is_single = Q_raw.ndim == 1
    Q_arr = Q_raw[None, :] if is_single else Q_raw
    pts_all = fk_all_joints_batch(Q_arr, return_transforms=False)
    p_tcp = pts_all[:, 6, :]
    r_sq = np.sum(p_tcp * p_tcp, axis=1)
    tcp_radius = np.sqrt(np.maximum(r_sq, 0.0))
    in_ws = (r_sq >= float(r_min) ** 2) & (r_sq <= float(r_max) ** 2) & (p_tcp[:, 2] >= float(z_min)) & (p_tcp[:, 2] <= float(z_max))
    d_sq_matrix = np.empty((len(_pairs), len(Q_arr)), dtype=np.float64)
    for idx, pair in enumerate(_pairs):
        if len(pair) == 4:
            a0, a1, b0, b1 = pair
            d_sq_matrix[idx] = _seg_seg_dist_sq_batch(pts_all[:, a0, :], pts_all[:, a1, :], pts_all[:, b0, :], pts_all[:, b1, :])
        else:
            delta = pts_all[:, pair[0], :] - pts_all[:, pair[1], :]
            d_sq_matrix[idx] = np.sum(delta * delta, axis=1)
    min_clearance = np.sqrt(np.maximum(np.min(d_sq_matrix, axis=0), 0.0))
    no_coll = min_clearance >= float(min_link_clearance)
    is_safe = in_ws & no_coll
    res = {'all_is_safe': bool(np.all(is_safe)), 'all_in_workspace': bool(np.all(in_ws)), 'all_no_self_collision': bool(np.all(no_coll))}
    if is_single: res.update(is_safe=bool(is_safe[0]), in_workspace=bool(in_ws[0]), no_self_collision=bool(no_coll[0]), min_clearance_mm=float(min_clearance[0]), tcp_radius_mm=float(tcp_radius[0]))
    else: res.update(is_safe=is_safe, in_workspace=in_ws, no_self_collision=no_coll, min_clearance_mm=min_clearance, tcp_radius_mm=tcp_radius)
    return res

def jacobian_6dof_batch(q_rad_arr, *, degrees=False, out=None):
    """Jacobian hình học giải tích vector hóa đóng dạng lô (N, 6, 6): J_v (m/rad) và J_omega (rad/rad)."""
    Q_in = q_rad_arr if isinstance(q_rad_arr, np.ndarray) and q_rad_arr.dtype == np.float64 else np.asarray(q_rad_arr, dtype=np.float64)
    if degrees:
        Q_in = np.radians(Q_in)
    Q_arr = _as_q_rad_2d(Q_in)
    N = len(Q_arr)
    out_tgt = _resolve_out(out, N, (6, 6)) if out is not None else None
    if N == 0:
        return out_tgt if out_tgt is not None else np.empty((0, 6, 6), dtype=np.float64)
    if not math.isfinite(float(np.sum(Q_arr))) and not bool(np.all(np.isfinite(Q_arr))):
        raise ValueError('q_rad_arr chứa giá trị NaN hoặc Inf không hợp lệ')
    if _IS_STD_SPHERICAL_WRIST:
        return _jacobian_spherical_wrist_closed(Q_arr, out_tgt, meters=True)
    J = jacobian_batch(Q_arr, out=out_tgt)
    J[:, :3, :] *= 1e-03
    return J

def jacobian_6dof(q_rad, *, degrees=False):
    """Jacobian hình học giải tích (6, 6) cho 1 tư thế: J_v (m/rad) và J_omega (rad/rad)."""
    return jacobian_6dof_batch(q_rad, degrees=degrees)[0]

def _refresh_dh_constants():
    """Cập nhật nguyên tử mọi hằng số DH lưu đệm trong dh_thuan khi đổi hồ sơ đầu bút d6."""
    from . import thong_so_robot as _ts
    _sync_dh_scalars(_ts.A_MM, _ts.D_MM)
    _LAZY_DH_CACHE.clear()
    g = globals()
    for k in _LAZY_DH_KEYS:
        g.pop(k, None)
    fk_all.__defaults__ = (math.cos, math.sin, _PACK16_INTO, _DH_STEP_PARAMS, _EYE4_BYTES)

