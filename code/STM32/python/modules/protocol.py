# v490
from binascii import crc_hqx as _ch
from _struct import Struct as _S
_np = _SD = _LD = _AM = _NC = _DK = None
_ST = {}
def _gnp():
    global _np
    if _np is None: import numpy as _np
    return _np
def _st(f):
    s = _ST.get(f)
    if s is None: s = _ST[f] = _S(f)
    return s
SOF, MAX_PAYLOAD, MAX_FRAME_SIZE, MAX_BUFFER_BYTES = b"\xA5\x5A", 128, 136, 262144
PING, ARM, HOME, MOVE, STOP, STATUS, ACK, NACK = 1, 2, 3, 4, 5, 6, 7, 8
DMA_TEST, DIAGNOSTIC, ENABLE, APP_VERSION_QUERY, APP_VERSION_REPLY, BENCH = 9, 10, 11, 12, 13, 14
PAUSE, RESUME, CLEAR_HELD, BRAKE, BYPASS = 15, 16, 17, 18, 19
CMD_PING, CMD_ARM, CMD_HOME, CMD_MOVE, CMD_STOP, CMD_STATUS, CMD_ACK, CMD_NACK = 1, 2, 3, 4, 5, 6, 7, 8
CMD_PAUSE, CMD_RESUME, CMD_CLEAR_HELD, CMD_BRAKE, CMD_BYPASS = 15, 16, 17, 18, 19
PVT = CMD_PVT = ROBOT_PVT = 0x26
PVT_VEL_SCALE, PVT_SLOT_US = 0.16, 2.5
MIN_PAUSE_APP_VERSION, SUPERVISOR_TIMEOUT_MS, QUEUE_CAP, FIRMWARE_VERSION = 29, 200.0, 16, 10
FAULT_ESTOP_BIT = 0x40
PFR1_MAGIC, PFR2_MAGIC = 0x31524650, 0x32524650
HEADER, _CRC_STRUCT = _S("<BBH"), _S("<H")
_VALID_FRAME_LENS = (
    None,
    (0,),
    (1,),
    (0, 24),
    (16, 28),
    (0,),
    (56, 57),
    (0,),
    (0, 1),
    (0,),
    (120,),
    (1,),
    (0,),
    (2,),
    (1,),
    (0, 24),
    (0,),
    (0,),
    (1,),
    (1,),
)
_HEADER_STRUCT = HEADER
_FMTS = {"PAUSE_CAPS_STRUCT": "<6I", "_BYTE_STRUCT": "<B", "MOVE_STRUCT": "<I6i", "PVT_STRUCT": "<I6i6h6h", "APP_VERSION_STRUCT": "<H", "STATUS_STRUCT": "<IBB6i6iHB", "LEGACY_STATUS_STRUCT": "<IBB6i6iH", "RX_DIAG_STRUCT": "<10I16s16I"}
def crc16(d): return _ch(d, 0xFFFF)
def pack_frame_into(buf, off, kind, seq, payload=b""):
    p = len(payload)
    if not (0 <= kind <= 255 and 0 <= seq <= 255 and p <= 128) or len(buf) < off + 8 + p: raise ValueError("frame")
    buf[off : off + 2] = SOF; HEADER.pack_into(buf, off + 2, kind, seq, p)
    if p: buf[off + 6 : off + 6 + p] = payload
    mv = buf if isinstance(buf, memoryview) else memoryview(buf)
    _CRC_STRUCT.pack_into(buf, off + 6 + p, _ch(mv[off + 2 : off + 6 + p], 0xFFFF))
    return 8 + p
def frame(kind, seq, payload=b"", *, out=None, offset=0):
    if out is not None: return memoryview(out)[offset : offset + pack_frame_into(out, offset, kind, seq, payload)]
    if not (0 <= kind <= 255 and 0 <= seq <= 255 and len(payload) <= 128): raise ValueError("frame")
    b = HEADER.pack(kind, seq, len(payload)) + payload
    return SOF + b + _CRC_STRUCT.pack(_ch(b, 0xFFFF))
pack = pack_frame = frame
class Decoder:
    def __init__(self, max_buffer_bytes=262144, initial_capacity=0, compaction_threshold=4096):
        self.initial_capacity = max(0, int(initial_capacity or 0))
        self.data = bytearray(self.initial_capacity) if self.initial_capacity > 0 else bytearray()
        if self.initial_capacity > 0:
            self.data.clear()
        self.max_buffer_bytes = max(int(max_buffer_bytes), 272)
        self._compaction_threshold = max(64, int(compaction_threshold or 4096))
        self._read_pos = self.bad = self.crc_errors = self.bad_length = self.resync_count = self.reconnect_count = 0
    def reset(self): self.data.clear(); self._read_pos = self.bad = self.crc_errors = self.bad_length = self.resync_count = 0
    def reconnect_reset(self, *, preserve_bad_count=False):
        d = len(self.data) - self._read_pos; self.data.clear(); self._read_pos = 0; self.reconnect_count += 1
        if not preserve_bad_count: self.bad = self.crc_errors = self.bad_length = self.resync_count = 0
        return max(0, d)
    def pending_bytes(self): return max(0, len(self.data) - self._read_pos)
    def feed(self, chunk, *, final=False):
        if not chunk:
            if final:
                rem0 = len(self.data) - self._read_pos
                if rem0 > 0: self.bad += rem0; self.data.clear(); self._read_pos = 0
            return []
        data = self.data; data.extend(chunk); n = len(data); off = self._read_pos
        if n - off < 8:
            if final and n > off: self.bad += n - off; data.clear(); self._read_pos = 0
            return []
        out, dfind, mv = [], data.find, memoryview(data)
        try:
            while n - off >= 8:
                if data[off] != 0xA5 or data[off + 1] != 0x5A:
                    pos = dfind(SOF, off)
                    if pos < 0: k = 1 if data[n - 1] == 0xA5 else 0; self.bad += n - off - k; off = n - k; break
                    self.bad += pos - off; self.resync_count += 1; off = pos
                    if n - off < 8: break
                kind = data[off + 2]
                sz = data[off + 4] | (data[off + 5] << 8)
                v_lens = _VALID_FRAME_LENS[kind] if kind < 20 else ((52,) if kind == 0x26 else None)
                if sz > 128 or v_lens is None or sz not in v_lens:
                    self.bad_length += 1; self.resync_count += 1; nxt = dfind(SOF, off + 1)
                    if nxt >= 0: self.bad, off = self.bad + nxt - off, nxt
                    else: k = 1 if data[n - 1] == 0xA5 else 0; self.bad, off = self.bad + n - off - k, n - k; break
                    continue
                tot = 8 + sz
                if n - off < tot: break
                if _ch(mv[off + 2 : off + 6 + sz], 0xFFFF) == (data[off + 6 + sz] | (data[off + 7 + sz] << 8)):
                    out.append((data[off + 2], data[off + 3], bytes(mv[off + 6 : off + 6 + sz]))); off += tot; continue
                self.crc_errors += 1; self.resync_count += 1; nxt = dfind(SOF, off + 1)
                if nxt >= 0: self.bad, off = self.bad + nxt - off, nxt
                else: k = 1 if data[n - 1] == 0xA5 else 0; self.bad, off = self.bad + n - off - k, n - k; break
        finally: mv.release()
        if final and n > off:
            self.bad += n - off; data.clear(); self._read_pos = 0
            return out
        if off >= self._compaction_threshold or (n - off) > self.max_buffer_bytes:
            del data[:off]; self._read_pos = 0
        else:
            self._read_pos = off
        rem = len(data) - self._read_pos
        if rem > self.max_buffer_bytes:
            dr = rem - 135; self.bad += dr; del data[: self._read_pos + dr]; self._read_pos = 0
        return out
StreamUnpacker = Decoder
_EXT_SRC = '''
def compute_move_window_slots(q_mcu, unacked=0, queue_cap=16, safety_margin=1): return max(0, int(queue_cap) - max(0, int(safety_margin)) - max(0, int(q_mcu)) - max(0, int(unacked)))
def compute_lookahead_queue_pacing_batch(q_mcu, unacked=0, remaining=0, *, queue_cap=16, low_watermark=6, high_watermark=14, max_batch=8):
    rem = max(0, int(remaining))
    if not rem: return 0
    inf = max(0, int(q_mcu)) + max(0, int(unacked))
    if inf >= int(high_watermark): return 0
    tgt = int(high_watermark) if inf <= int(low_watermark) else max(int(low_watermark) + 1, int(high_watermark) - 1)
    return min(rem, max(0, int(max_batch)), max(0, min(int(queue_cap) - 1, tgt) - inf))
def decode_nack_reason(x):
    if x is None or (isinstance(x, (bytes, bytearray, memoryview)) and not x): return "NACK"
    try: c = int(x[0]) if isinstance(x, (bytes, bytearray, memoryview)) else int(x)
    except (TypeError, ValueError): return f"NACK ({x!r})"
    m = __getattr__("NACK_REASON_MESSAGES").get(c)
    return f"Mã {c} — {m}" if m else f"Mã NACK ({c})"
def pause_payload(a):
    if len(a) != 6 or any(not 1 <= v <= 20000 for v in a): raise ValueError("PAUSE")
    return _st("<6I").pack(*(int(v) for v in a))
def pack_pause(seq=0, decel_rates=None): return frame(PAUSE, int(seq) & 0xFF, pause_payload(decel_rates) if decel_rates is not None else b"")
def pack_resume(seq=0): return frame(RESUME, int(seq) & 0xFF, b"")
def _ns(segs, dt_us=None):
    np = _gnp()
    if segs is None: return np.empty((0, 7), dtype=np.int64), None
    if isinstance(segs, np.ndarray) and segs.ndim == 2:
        r, c = segs.shape
        if not r: return np.empty((0, 7), dtype=np.int64), None
        if c >= 7 and dt_us is None: return np.ascontiguousarray(np.rint(segs[:, :7]) if np.issubdtype(segs.dtype, np.floating) else segs[:, :7], dtype=np.int64), None
        if c == 6 and dt_us is not None:
            o = np.empty((r, 7), dtype=np.int64); o[:, 0], o[:, 1:7] = np.rint(dt_us).astype(np.int64), (np.rint(segs) if np.issubdtype(segs.dtype, np.floating) else segs); return o, None
    sl = list(segs)
    if not sl: return np.empty((0, 7), dtype=np.int64), None
    o, sq, da = np.empty((len(sl), 7), dtype=np.int64), None, (None if dt_us is None else np.asarray(dt_us))
    for i, it in enumerate(sl):
        if isinstance(it, dict):
            u, st = it.get("interval_us", it.get("dt_us", it.get("us", 20000))), it.get("steps", it.get("targets", it.get("target", (0,) * 6)))
            if it.get("seq") is not None: sq = sq or [None] * len(sl); sq[i] = int(it["seq"]) & 0xFF
        elif len(it) == 2: u, st = (it[0], it[1]) if (hasattr(it[1], "__len__") and len(it[1]) == 6) else (it[1], it[0])
        elif len(it) == 3:
            sq = sq or [None] * len(sl); sq[i] = int(it[0]) & 0xFF
            st, u = (it[1], it[2]) if (hasattr(it[1], "__len__") and len(it[1]) == 6) else (it[2], it[1])
        elif len(it) == 7: u, st = it[0], it[1:7]
        else: u, st = (float(da) if da.ndim == 0 else float(da[i])), it
        o[i, 0], o[i, 1:7] = int(round(float(u))), [int(round(float(v))) for v in st]
    return o, sq
def segments_array_to_move_payloads(segs, dt_us=None, *, compact_16b=False, as_list=False):
    np = _gnp(); mat, _ = _ns(segs, dt_us); m = len(mat)
    if not m: return [] if as_list else b""
    if np.any((mat[:, 0] < 2000) | (mat[:, 0] > 60000) | ((mat[:, 0] % 10) != 0)): raise ValueError("move dt_us must be in [2000, 60000] step 10")
    if compact_16b:
        if np.any((mat[:, 1:7] < -32768) | (mat[:, 1:7] > 32767)): raise ValueError("step delta exceeds int16 range [-32768, 32767] for compact_16b=True")
        a = np.empty(m, dtype=np.dtype([("s", "<i2", (6,)), ("u", "<u4")], align=False)); a["s"], a["u"] = mat[:, 1:7].astype("<i2"), mat[:, 0].astype("<u4"); raw, sz = a.tobytes(), 16
    else:
        if np.any((mat[:, 1:7] < -2147483648) | (mat[:, 1:7] > 2147483647)): raise ValueError("step target exceeds int32 range")
        raw, sz = np.ascontiguousarray(mat, dtype="<i4").tobytes(), 28
    return [raw[i * sz : (i + 1) * sz] for i in range(m)] if as_list else raw
def pack_move_frames_batch(segs, dt_us=None, *, start_seq=0, compact_16b=False, sof=None, cmd_id=4, as_bytes=False, out_buffer=None, offset=0):
    np = _gnp(); mat, sq = _ns(segs, dt_us); m = len(mat)
    if not m: return b"" if as_bytes else []
    if np.any((mat[:, 0] < 2000) | (mat[:, 0] > 60000) | ((mat[:, 0] % 10) != 0)): raise ValueError("move dt_us must be in [2000, 60000] step 10")
    sb = SOF if sof is None else bytes(sof)
    if compact_16b:
        if np.any((mat[:, 1:7] < -32768) | (mat[:, 1:7] > 32767)): raise ValueError("step delta exceeds int16 range [-32768, 32767] for compact_16b=True")
        plen, pa = 16, np.empty(m, dtype=np.dtype([("s", "<i2", (6,)), ("u", "<u4")], align=False)); pa["s"], pa["u"] = mat[:, 1:7].astype("<i2"), mat[:, 0].astype("<u4"); pu8 = pa.view(np.uint8).reshape(m, 16)
    else:
        if np.any((mat[:, 1:7] < -2147483648) | (mat[:, 1:7] > 2147483647)): raise ValueError("step target exceeds int32 range")
        plen, pu8 = 28, np.ascontiguousarray(mat, dtype="<i4").view(np.uint8).reshape(m, 28)
    fl = 8 + plen
    buf = np.frombuffer(out_buffer, dtype=np.uint8, count=m * fl, offset=offset).reshape(m, fl) if out_buffer is not None else np.empty((m, fl), dtype=np.uint8)
    buf[:, :3] = (sb[0], sb[1], int(cmd_id) & 0xFF)
    if sq and any(s is not None for s in sq):
        cs = int(start_seq) & 0xFF
        for i, s in enumerate(sq):
            cs = (int(s) & 0xFF) if s is not None else cs; buf[i, 3], cs = cs, (cs + 1) & 0xFF
    else: buf[:, 3] = ((np.arange(m, dtype=np.uint32) + (int(start_seq) & 0xFF)) & 0xFF).astype(np.uint8)
    buf[:, 4], buf[:, 5], buf[:, 6 : 6 + plen] = plen & 0xFF, (plen >> 8) & 0xFF, pu8
    mv, bl = memoryview(buf).cast("B"), 4 + plen
    for i in range(m):
        b = i * fl; c = _ch(mv[b + 2 : b + 2 + bl], 0xFFFF); mv[b + 6 + plen], mv[b + 7 + plen] = c & 0xFF, (c >> 8) & 0xFF
    mv.release(); raw = buf.tobytes()
    return raw if as_bytes else [raw[i * fl : (i + 1) * fl] for i in range(m)]
def parse_app_version(p):
    if len(p) != 2 or not (v := _st("<H").unpack_from(p, 0)[0]): raise ValueError("ver")
    return v
def move_payload(iv, targets, *, out=None):
    iv = int(iv)
    if not 2000 <= iv <= 60000 or (iv % 10) != 0 or len(targets) != 6: raise ValueError("move")
    ti = [int(t) for t in targets]
    if any(t < -2147483648 or t > 2147483647 for t in ti): raise ValueError("move")
    s = _st("<I6i")
    if out is not None: s.pack_into(out, 0, iv, *ti); return out
    return s.pack(iv, *ti)
def _clip_vel_q(v):
    iv = int(round(float(v) * PVT_VEL_SCALE))
    return -32768 if iv < -32768 else (32767 if iv > 32767 else iv)
def pvt_payload(dt_slots, dp, v0_step_s, v1_step_s, *, out=None):
    ds = int(round(float(dt_slots)))
    if not 800 <= ds <= 24000 or len(dp) != 6 or len(v0_step_s) != 6 or len(v1_step_s) != 6: raise ValueError("pvt")
    dpi = [int(round(float(x))) for x in dp]
    if any(x < -2147483648 or x > 2147483647 for x in dpi): raise ValueError("pvt")
    v0q = [_clip_vel_q(x) for x in v0_step_s]; v1q = [_clip_vel_q(x) for x in v1_step_s]
    s = _st("<I6i6h6h")
    if out is not None: s.pack_into(out, 0, ds, *dpi, *v0q, *v1q); return out
    return s.pack(ds, *dpi, *v0q, *v1q)
def pack_pvt_frames_batch(pvt_segs, *, start_seq=0, cmd_id=0x26, as_bytes=False, out_buffer=None, offset=0):
    if pvt_segs is None: return b"" if as_bytes else []
    np = _gnp(); sq = None
    if isinstance(pvt_segs, np.ndarray) and pvt_segs.ndim == 2:
        m, nc = pvt_segs.shape
        if not m: return b"" if as_bytes else []
        if nc < 19: raise ValueError("pvt")
        dt_arr = np.rint(pvt_segs[:, 0]).astype(np.int64)
        dp_arr = np.rint(pvt_segs[:, 1:7]).astype(np.int64)
        v0_arr = np.clip(np.rint(pvt_segs[:, 7:13] * PVT_VEL_SCALE), -32768, 32767).astype("<i2")
        v1_arr = np.clip(np.rint(pvt_segs[:, 13:19] * PVT_VEL_SCALE), -32768, 32767).astype("<i2")
    else:
        sl = list(pvt_segs); m = len(sl)
        if not m: return b"" if as_bytes else []
        dt_arr = np.empty(m, dtype=np.int64); dp_arr = np.empty((m, 6), dtype=np.int64)
        v0f = np.empty((m, 6), dtype=np.float64); v1f = np.empty((m, 6), dtype=np.float64)
        for i, it in enumerate(sl):
            if isinstance(it, dict):
                dt_v = it.get("dt_slots", it.get("slots"))
                if dt_v is None and "dt_us" in it: dt_v = float(it["dt_us"]) / PVT_SLOT_US
                dt_arr[i] = int(round(float(dt_v)))
                dp_arr[i] = [int(round(float(x))) for x in it["dp"]]
                v0f[i] = it.get("v0", it.get("v0_step_s", (0.0,) * 6))
                v1f[i] = it.get("v1", it.get("v1_step_s", (0.0,) * 6))
                if it.get("seq") is not None: sq = sq or [None] * m; sq[i] = int(it["seq"]) & 0xFF
            elif len(it) >= 4:
                dt_arr[i] = int(round(float(it[0]))); dp_arr[i] = [int(round(float(x))) for x in it[1]]
                v0f[i] = it[2]; v1f[i] = it[3]
                if len(it) >= 5 and it[4] is not None: sq = sq or [None] * m; sq[i] = int(it[4]) & 0xFF
            else: raise ValueError("pvt")
        v0_arr = np.clip(np.rint(v0f * PVT_VEL_SCALE), -32768, 32767).astype("<i2")
        v1_arr = np.clip(np.rint(v1f * PVT_VEL_SCALE), -32768, 32767).astype("<i2")
    if np.any((dt_arr < 800) | (dt_arr > 24000)): raise ValueError("pvt dt_slots must be in [800, 24000]")
    if np.any((dp_arr < -2147483648) | (dp_arr > 2147483647)): raise ValueError("pvt dp exceeds int32 range")
    pa = np.empty(m, dtype=np.dtype([("dt", "<u4"), ("dp", "<i4", (6,)), ("v0", "<i2", (6,)), ("v1", "<i2", (6,))], align=False))
    pa["dt"], pa["dp"], pa["v0"], pa["v1"] = dt_arr.astype("<u4"), dp_arr.astype("<i4"), v0_arr, v1_arr
    pu8 = pa.view(np.uint8).reshape(m, 52); fl = 60
    buf = np.frombuffer(out_buffer, dtype=np.uint8, count=m * fl, offset=offset).reshape(m, fl) if out_buffer is not None else np.empty((m, fl), dtype=np.uint8)
    buf[:, :3] = (SOF[0], SOF[1], int(cmd_id) & 0xFF)
    if sq and any(s is not None for s in sq):
        cs = int(start_seq) & 0xFF
        for i, s in enumerate(sq): cs = (int(s) & 0xFF) if s is not None else cs; buf[i, 3], cs = cs, (cs + 1) & 0xFF
    else: buf[:, 3] = ((np.arange(m, dtype=np.uint32) + (int(start_seq) & 0xFF)) & 0xFF).astype(np.uint8)
    buf[:, 4], buf[:, 5], buf[:, 6:58] = 52, 0, pu8
    mv = memoryview(buf).cast("B")
    for i in range(m): b = i * fl; c = _ch(mv[b + 2 : b + 58], 0xFFFF); mv[b + 58], mv[b + 59] = c & 0xFF, (c >> 8) & 0xFF
    mv.release(); raw = buf.tobytes()
    return raw if as_bytes else [raw[i * fl : (i + 1) * fl] for i in range(m)]
def unpack_status_from(buf, off=0, record_size=None):
    bl = len(buf) - off
    if record_size == 56 or (record_size is None and bl == 56): r, ver = _st("<IBB6i6iH").unpack_from(buf, off), 0
    elif bl >= 57: r = _st("<IBB6i6iHB").unpack_from(buf, off); ver = r[16]
    elif bl >= 56: r, ver = _st("<IBB6i6iH").unpack_from(buf, off), 0
    else: raise ValueError("status")
    aux = (r[15] >> 8) & 0xFF
    flg, flt = r[1], r[2]; on = bool(flg & 1)
    if ver >= 10:
        q, drv, bm = r[15] & 0x1F, (((r[15] >> 5) & 0x07) | (aux & 0x38)), (aux & 0x03)
    else:
        q, drv, bm = r[15] & 0xFF, ((aux & 0x3B) if ver else 0), ((aux & 0x03) if ver else 0)
    rx_ovf = bool((aux & 0x04) or (ver == 0 and (aux & 0x02) and flg == 0 and flt == 0 and r[0] == 0))
    brk = bool(r[15] & 0x8000) if ver >= 9 else (on if ver >= 1 else (bool(r[15] & 0x8000) or on))
    byp = bool(r[15] & 0x4000) if ver >= 10 else None
    mp = bool(on and brk and (((flg & 0x20) != 0) or (((flg & 0x14) == 0) and ((flt & 0xC0) == 0))))
    return dict(uptime_ms=r[0], flags=flg, faults=flt, alarm_mask=flt & 0x3F, estop_tripped=bool(flt & FAULT_ESTOP_BIT), driver_mask=drv, on_enabled=on, armed=on, encoder=r[3:9], commanded=r[9:15], queued=q, queue=q, bench_output_mode=bm, alarm_bypassed=byp, brake_released=brk, rx_overflow=rx_ovf, motion_permitted=mp, firmware_version=ver)
def unpack_status_payload(p): return parse_status(p)
def parse_status(p):
    if len(p) not in (56, 57): raise ValueError("status")
    return unpack_status_from(p, 0)
def unpack_rx_diagnostics_from(buf, off=0, *, strict_magic=False):
    if len(buf) - off < 120: raise ValueError("diag")
    r = _st("<10I16s16I").unpack_from(buf, off); p1, p2 = (r[13] == PFR1_MAGIC), (r[21] == PFR2_MAGIC)
    if strict_magic and not (p1 and p2): raise ValueError("magic")
    d = dict(zip(__getattr__("_DIAG_KEYS"), r))
    d["tick_ms"], d["system_core_clock_hz"], d["pfr1_valid"], d["pfr2_valid"], d["dma_qualified"], d["run_aborted"], d["run_clean_completion"] = r[14], r[19], p1, p2, (r[11] == 1 and r[12] == 1), (r[26] == 0xFFFFFFFF), (r[25] > 0 and r[26] == 1)
    return d
def parse_rx_diagnostics(p, *, strict_magic=False):
    if len(p) != 120: raise ValueError("diag")
    return unpack_rx_diagnostics_from(p, 0, strict_magic=strict_magic)
def _detect_status_record_size(mv, tl, record_size):
    if record_size in (56, 57): return int(record_size)
    if tl == 57: return 57
    if tl == 56: return 56
    n57 = tl // 57
    v0 = mv[56] if tl >= 57 else 0
    v57_ver = (n57 >= 1) and (1 <= v0 <= 127) and all(mv[k * 57 + 56] == v0 for k in range(1, n57))
    v57_per = (n57 >= 2) and (mv[:57] == mv[57:114]) and (tl < 112 or mv[:56] != mv[56:112])
    is_57 = v57_ver or v57_per
    if tl % 57 == 0 and tl % 56 == 0: return 57 if is_57 else 56
    if tl % 57 == 0: return 57 if is_57 else 56
    if tl % 56 == 0: return 56
    return 57 if (is_57 and (tl % 57) <= (tl % 56)) else 56
def parse_status_batch(buf, offset=0, count=None, as_arrays=False, out=None, record_size=None):
    global _SD, _LD, _AM
    mv = memoryview(buf)[offset:]; tl = len(mv)
    if tl < 56: return {} if as_arrays else []
    isz = _detect_status_record_size(mv, tl, record_size)
    full = (isz == 57); n = (tl // isz) if count is None else min(tl // isz, count)
    if n <= 0: return {} if as_arrays else []
    u = mv[: n * isz]
    if as_arrays:
        np = _gnp()
        if _SD is None:
            _SD = np.dtype([("u", "<u4"), ("fg", "u1"), ("ft", "u1"), ("e", "<i4", (6,)), ("c", "<i4", (6,)), ("rq", "<u2"), ("v", "u1")], align=False)
            _LD = np.dtype([("u", "<u4"), ("fg", "u1"), ("ft", "u1"), ("e", "<i4", (6,)), ("c", "<i4", (6,)), ("rq", "<u2")], align=False)
            _AM = (1 << np.arange(6, dtype=np.uint8)).astype(np.uint8)
        rec = np.frombuffer(u, dtype=_SD if full else _LD, count=n); rq, flt, fg = rec["rq"], rec["ft"], rec["fg"]
        if full:
            ver_arr = rec["v"].astype(np.uint8, copy=False)
            brk = np.where(ver_arr >= 9, (rq & 0x8000) != 0, np.where(ver_arr >= 1, (fg & 1) != 0, ((rq & 0x8000) != 0) | ((fg & 1) != 0)))
        else:
            ver_arr = np.zeros(n, dtype=np.uint8)
            brk = ((rq & 0x8000) != 0) | ((fg & 1) != 0)
        qv = np.where(ver_arr >= 10, rq & 0x1F, rq & 0xFF).astype(np.uint8)
        byp = (rq & 0x4000) != 0
        drv = np.where(ver_arr >= 10, ((rq >> 5) & 0x07) | ((rq >> 8) & 0x38), np.where(ver_arr >= 1, (rq >> 8) & 0x3B, 0)).astype(np.uint8)
        rx_ovf = ((rq & 0x0400) != 0) | ((ver_arr == 0) & ((rq & 0x0200) != 0) & (fg == 0) & (flt == 0) & (rec["u"] == 0))
        return {"uptime_ms": rec["u"], "flags": fg, "faults": flt, "estop_tripped": (flt & FAULT_ESTOP_BIT) != 0, "encoder": rec["e"], "commanded": rec["c"], "queued": qv, "queue": qv, "driver_mask": drv, "bench_output_mode": ((rq >> 8) & 0x03).astype(np.uint8) if full else np.zeros(n, dtype=np.uint8), "alarm_bypassed": byp if full else np.zeros(n, dtype=bool), "brake_released": brk, "rx_overflow": rx_ovf, "axis_alarm": (flt[:, None] & _AM) != 0, "motion_permitted": ((fg & 1) != 0) & brk & (((fg & 0x20) != 0) | (((fg & 0x14) == 0) & ((flt & 0xC0) == 0))), "firmware_version": ver_arr, "count": n}
    class _StatusBatchList(list):
        def __getitem__(self, k):
            if isinstance(k, str): return [d.get(k) for d in self]
            return super().__getitem__(k)
    res = _StatusBatchList(unpack_status_from(u, i * isz, record_size=isz) for i in range(n))
    if isinstance(out, list): out.extend(res); return out
    return res
def pack_command_burst_into(cmds, out_buf, offset=0):
    pos, mv, bs = int(offset), memoryview(out_buf), _st("<B")
    try:
        for c in cmds:
            pl = b"" if len(c) == 2 or c[2] is None else (bs.pack(c[2] & 0xFF) if isinstance(c[2], int) else bytes(c[2]))
            pos += pack_frame_into(mv, pos, c[0], c[1], pl)
    finally: mv.release()
    return pos - int(offset)
'''
_EXT_DONE = False
def __getattr__(k):
    global _NC, _DK, _EXT_DONE
    if k in _FMTS:
        s = _st(_FMTS[k]); globals()[k] = s; return s
    if k in ("NACK_REASON_CODES", "NACK_REASON_MESSAGES"):
        if _NC is None: _NC = dict(enumerate("INVALID_FRAME_OR_PARAM STATE_NOT_PERMITTED_OR_PB14_LOCKED INVALID_INTERVAL_US QUEUE_FULL STEP_RATE_EXCEEDED UNKNOWN_COMMAND ACCEL_LIMIT_EXCEEDED DMA_ENGINE_FAULT UNCOMMISSIONED".split(), 1))
        globals()[k] = _NC; return _NC
    if k == "_DIAG_KEYS":
        if _DK is None: _DK = tuple("uart_rx_total uart_rx_framing uart_rx_noise uart_rx_overrun decoder_bad last_rx_ms usart1_brr usart1_cr1 usart1_cr3 gpioa_afr1 rx_ring_tail_16 dma_route_result dma_engine_result pfr1_magic uptime_ms supervisor_irqs supervisor_cycles supervisor_max_cycles fill_max_cycles system_core_clock supervisor_hz pfr2_magic run_id run_first_accept_ms run_last_drain_ms run_accepted run_drains".split()); globals()[k] = _DK
        return _DK
    if not _EXT_DONE:
        _EXT_DONE = True; exec(_EXT_SRC, globals())
        if k in globals(): return globals()[k]
    raise AttributeError(k)
