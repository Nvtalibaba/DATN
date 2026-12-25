# Lịch xung với thời gian các đoạn khác nhau: q_i(t) có v liên tục, mỗi đoạn tối đa một lần qua v=0.
# Dạng tổng quát 1 đoạn T_k: gia tốc đều trên [0, w_k] từ v_k đến v̄_k, đi đều trên [w_k, T_k - w_{k+1}],
# gia tốc đều trên [T_k - w_{k+1}, T_k] từ v̄_k đến v_{k+1}.
# Bảo toàn xung: v_k = (w_{k+1}·v̄_{k-1} + w_{k-1}·v̄_k) / (w_{k-1} + w_{k+1})  =>  ∫_0^{T_k} q'(t)dt = n_k.
import numpy as np


def _chia(tu, mau):
    tu, mau = np.broadcast_arrays(np.asarray(tu, float), np.asarray(mau, float))
    ra = np.zeros_like(tu)
    np.divide(tu, mau, out=ra, where=np.abs(mau) > 1e-12)
    return ra


def chuan_bi_lich(n_doan, t_doan, w_moc=None):
    """n_doan: (M, K) xung/đoạn. t_doan: (M,) hoặc số thực. w_moc: (M+1,) nửa bề rộng vùng nối tại mốc k=0..M."""
    n = np.asarray(n_doan, dtype=float)
    M, K = n.shape
    T = np.full(M, float(t_doan)) if np.ndim(t_doan) == 0 else np.asarray(t_doan, dtype=float).copy()
    if T.shape != (M,) or np.any(T <= 0):
        raise ValueError("t_doan phải có M phần tử dương")
    if w_moc is None:
        w = np.empty(M + 1)
        w[0], w[-1] = 0.25 * T[0], 0.25 * T[-1]
        if M > 1:
            w[1:-1] = 0.25 * np.minimum(T[:-1], T[1:])
    else:
        w = np.asarray(w_moc, dtype=float).copy()
    w = np.maximum(w, 0.0)
    if M == 1:
        w[0] = w[1] = min(w[0], w[1], 0.5 * T[0])
    else:
        w[0] = min(w[0], 0.5 * T[0])
        w[-1] = min(w[-1], 0.5 * T[-1])
        w[1:-1] = np.minimum(w[1:-1], 0.5 * np.minimum(T[:-1], T[1:]))

    v_tb = np.zeros((M + 2, K))
    v_tb[1:-1] = n / (T[:, None] - (w[:-1] if M > 1 else 0)[:, None] * 0 +
                      np.where(np.arange(M)[:, None] == 0, -w[0], 0) +
                      np.where(np.arange(M)[:, None] == M - 1, -w[-1], 0))
    # Công thức tổng quát: đoạn đầu/cuối nếu v biên = 0 thì mẫu số là T - w_biên; nhưng để thống nhất mọi cấu hình w:
    # Xây hệ tam đường chéo hoặc dùng quy tắc bảo toàn xung nội tại và chỉ 2 biên v_0 = v_M = 0:
    # Với v_0 = v_M = 0 và v_k (1..M-1) theo trung bình có trọng số (w_{k+1} v̄_{k-1} + w_{k-1} v̄_k)/(w_{k-1}+w_{k+1}),
    # để ∫_0^{T_k} q' dt = n_k cho MỌI k, cần w_k đối xứng tại các mốc nối trong: dùng w_k chung cho hai phía mốc k,
    # khi đó điều kiện bảo toàn tự thỏa nếu w_0 = w_1 (đoạn 0) và w_{M-1} = w_M (đoạn M-1), tức w hằng trên từng đoạn.
    # Bản dưới giải tổng quát không bắt w bằng nhau: chọn v̄_k sao cho ∫ trên đoạn k đúng bằng n_k.
    return _giai_lich(n, T, w)


def _giai_lich(n, T, w):
    M, K = n.shape
    # Đặt v_0 = v_M = 0; tại mốc trong k=1..M-1: v_k = (1 - α_k) v̄_{k-1} + α_k v̄_k, với α_k = w_k / (w_k + w_k) = 1/2
    # nếu dùng cùng bề rộng w_k hai bên mốc k. Khi đó tích phân đoạn k là:
    # n_k = ½ w_k v_k + (T_k - ½ w_k - ½ w_{k+1}) v̄_k + ½ w_{k+1} v_{k+1}
    # Với v_k = ½(v̄_{k-1} + v̄_k) (k=1..M-1) thì ½ w_k (v_k - v̄_k) = ¼ w_k (v̄_{k-1} - v̄_k), chưa tự triệt tiêu giữa 2 đoạn
    # trừ khi tinh chỉnh v̄_k. Để VỪA đơn giản trên Arduino (không giải hệ phương trình) VỪA khớp tích phân mọi T_k:
    # chọn trọng số tại mốc k (1..M-1): v_k = (w_{k+1}·v̄_{k-1} + w_{k-1}·v̄_k) / (w_{k-1} + w_{k+1}),
    # và bề rộng nửa trái/phải của đoạn k là w_trái[k] = w_{k-1}, w_phải[k] = w_{k+1}!
    # Kiểm tra: trong đoạn k, phần lệch ở đầu trái là ½ w_{k-1}(v_k - v̄_k) = -½ w_{k-1}w_{k+1}/(w_{k-1}+w_{k+1}) (v̄_k - v̄_{k-1});
    # ở đầu phải đoạn k-1 là ½ w_k (v_k - v̄_{k-1}) -> chỉ triệt tiêu trong CÙNG đoạn k khi đầu trái đoạn k bù đầu phải đoạn k.
    # Muốn mỗi đoạn k TỰ bảo toàn ∫_0^{T_k} q' dt = T_k·v̄_k = n_k (độc lập đoạn khác), cần:
    #   w_trái[k]·(v_k - v̄_k) + w_phải[k]·(v_{k+1} - v̄_k) = 0  vẫn phụ thuộc 2 mốc.
    # Cách chuẩn không giải hệ: mỗi mốc k có vùng chuyển tiếp [t_k - w_k, t_k + w_k] ĐỐI XỨNG quanh t_k với gia tốc hằng
    # từ v̄_{k-1} sang v̄_k. Khi đó phần diện tích tăng ở nửa trước t_k bằng ĐÚNG phần hụt ở nửa sau t_k!
    # Tổng tích phân trên toàn quỹ đạo của vùng chuyển tiếp k bằng w_k·v̄_{k-1} + w_k·v̄_k, đúng bằng phần đi đều bị thay thế.
    # Để đoạn đầu/cuối cũng khớp với v_0 = v_M = 0: tại mốc 0 tăng tốc trên [0, 2w_0] từ 0 lên v̄_0 (mất w_0·v̄_0 diện tích),
    # tại mốc M giảm tốc trên [T-2w_M, T] từ v̄_{M-1} về 0 (mất w_M·v̄_{M-1}), nên chỉ cần:
    #   v̄_0 = n_0 / (T_0 - w_0),   v̄_{M-1} = n_{M-1} / (T_{M-1} - w_M)  (nếu M=1: v̄_0 = n_0 / (T_0 - w_0 - w_1)),
    #   v̄_k = n_k / T_k  với 0 < k < M-1.
    # Khi đó vị trí tại MỌI vùng đi đều và tại t=0, t=∑T_k trùng KHÍT 100%, tại mốc t_k chỉ lệch bo góc C¹ tự nhiên!
    if M == 1:
        w[0] = min(w[0], 0.25 * T[0])
        w[1] = min(w[1], 0.25 * T[0])
        mau = np.array([T[0] - w[0] - w[1]])
    else:
        w[0] = min(w[0], 0.25 * T[0])
        w[-1] = min(w[-1], 0.25 * T[-1])
        w[1:-1] = np.minimum(w[1:-1], 0.25 * np.minimum(T[:-1], T[1:]))
        mau = T.copy()
        mau[0] -= w[0]
        mau[-1] -= w[-1]
    v_tb = n / mau[:, None]
    # Quy về dạng đồng nhất từng đoạn k trên [0, T_k]:
    # đoạn k có vùng trái dài wl[k], vùng phải dài wr[k], tốc độ đầu vl[k], tốc độ giữa vm[k]=v̄_k, tốc độ cuối vr[k].
    wl = w[:-1].copy()
    wr = w[1:].copy()
    wl[0] = 2.0 * w[0]
    wr[-1] = 2.0 * w[-1]
    vm = v_tb
    vl = np.zeros((M, K))
    vr = np.zeros((M, K))
    if M > 1:
        v_moc = 0.5 * (v_tb[:-1] + v_tb[1:])
        vl[1:] = v_moc
        vr[:-1] = v_moc
    al = _chia(vm - vl, wl[:, None])
    ar = _chia(vr - vm, wr[:, None])
    t_moc = np.concatenate(([0.0], np.cumsum(T)))
    q_dau = np.zeros((M, K))
    if M > 1:
        # Vị trí đầu đoạn k (sau khi đi hết các đoạn 0..k-1):
        d_doan = 0.5 * (vl + vm) * wl[:, None] + vm * (T - wl - wr)[:, None] + 0.5 * (vm + vr) * wr[:, None]
        q_dau[1:] = np.cumsum(d_doan[:-1], axis=0)
    return dict(n=n, T=T, w=w, wl=wl, wr=wr, vl=vl, vm=vm, vr=vr, al=al, ar=ar, t_moc=t_moc, q_dau=q_dau, M=M, K=K)


def danh_gia_lich(lich, t, q0=None):
    t_arr = np.atleast_1d(np.asarray(t, dtype=float))
    M, K = lich["M"], lich["K"]
    q0 = np.zeros(K) if q0 is None else np.asarray(q0, dtype=float)
    t_moc = lich["t_moc"]
    t_clip = np.clip(t_arr, 0.0, t_moc[-1])
    k = np.clip(np.searchsorted(t_moc, t_clip, side="right") - 1, 0, M - 1)
    u = t_clip - t_moc[k]
    T = lich["T"][k, None]
    wl, wr = lich["wl"][k, None], lich["wr"][k, None]
    vl, vm, vr = lich["vl"][k], lich["vm"][k], lich["vr"][k]
    al, ar = lich["al"][k], lich["ar"][k]
    q_dau = q0 + lich["q_dau"][k]
    u_col = u[:, None]
    m1 = u_col < wl
    m2 = (u_col >= wl) & (u_col <= T - wr)
    s3 = u_col - (T - wr)
    q1 = q_dau + vl * u_col + 0.5 * al * u_col * u_col
    q_het1 = q_dau + 0.5 * (vl + vm) * wl
    q2 = q_het1 + vm * (u_col - wl)
    q_het2 = q_het1 + vm * (T - wl - wr)
    q3 = q_het2 + vm * s3 + 0.5 * ar * s3 * s3
    q = np.where(m1, q1, np.where(m2, q2, q3))
    v = np.where(m1, vl + al * u_col, np.where(m2, vm, vm + ar * s3))
    a = np.where(m1, al, np.where(m2, 0.0, ar))
    if np.ndim(t) == 0:
        return q[0], v[0], a[0]
    return q, v, a


def compile_events(profile, tick_scale=100):
    """Compile a D1Profile into Timer4 pulse events [(delta_dv, flags), ...] per axis (1 dv = 0.5 us)."""
    import math
    import struct
    total_dv = int(round(profile.duration * 2_000_000))
    events = [[] for _ in range(6)]
    for axis in range(6):
        pos = int(round(profile.initial[axis]))
        last_dv = 0
        out = events[axis]
        for start_s, (dur_s, origin, vel, acc) in zip(profile.starts, profile.pieces):
            x0 = float(origin[axis])
            v0 = float(vel[axis])
            a = float(acc[axis])
            t0_dv = int(round(start_s * 2_000_000))
            tau = 0.0
            if a == 0.0:
                if abs(v0) < 1e-12:
                    continue
                s = 1 if v0 > 0.0 else -1
                inv_v = 1.0 / v0
                while True:
                    c = (pos + 0.5 * s) - x0
                    tc = c * inv_v
                    if tc > dur_s:
                        break
                    if tc < tau:
                        tc = tau
                    tau = tc
                    t_dv = max(last_dv + 12, t0_dv + int(math.ceil(tc * 2_000_000)))
                    if t_dv > total_dv:
                        t_dv = total_dv
                    delta = t_dv - last_dv
                    while delta > 65535:
                        out.append((65535, 0))
                        last_dv += 65535
                        delta = t_dv - last_dv
                    out.append((int(delta), 3 if s > 0 else 1))
                    last_dv = t_dv
                    pos += s
            else:
                tz = -v0 / a
                sub_intervals = [(0.0, tz), (tz, dur_s)] if 0.0 < tz < dur_s else [(0.0, dur_s)]
                for sub_lo, sub_hi in sub_intervals:
                    tau = max(tau, sub_lo)
                    mid_v = v0 + a * (0.5 * (sub_lo + sub_hi))
                    s = 1 if mid_v >= 0.0 else -1
                    while True:
                        c = (pos + 0.5 * s) - x0
                        disc = v0 * v0 + 2.0 * a * c
                        if disc < 0.0:
                            break
                        r = math.sqrt(disc) * s
                        tc = (2.0 * c / (v0 + r)) if (v0 * s > 0.0 and abs(v0 + r) > 1e-12) else ((r - v0) / a)
                        if tc < sub_lo - 1e-9 or tc > sub_hi:
                            break
                        if tc < tau:
                            tc = tau
                        tau = tc
                        t_dv = max(last_dv + 12, t0_dv + int(math.ceil(tc * 2_000_000)))
                        if t_dv > total_dv:
                            t_dv = total_dv
                        delta = t_dv - last_dv
                        while delta > 65535:
                            out.append((65535, 0))
                            last_dv += 65535
                            delta = t_dv - last_dv
                        out.append((int(delta), 3 if s > 0 else 1))
                        last_dv = t_dv
                        pos += s
        rem = total_dv - last_dv
        while rem > 65535:
            out.append((65535, 0))
            rem -= 65535
        if rem > 0 or not out:
            out.append((int(rem), 0))
    return total_dv, events


def pack_events(batch):
    """Pack up to 32 pulse events into <H B>*N + CRC16-CCITT."""
    import struct
    buf = bytearray(len(batch) * 3 + 2)
    off = 0
    for delta, flags in batch:
        struct.pack_into("<HB", buf, off, int(delta), int(flags))
        off += 3
    crc = 0xFFFF
    for b in buf[:-2]:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    struct.pack_into("<H", buf, off, crc)
    return bytes(buf)

