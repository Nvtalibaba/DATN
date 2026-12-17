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
SET_BAUD = CMD_SET_BAUD = ROBOT_SET_BAUD = 0x27
FEED_OVERRIDE = CMD_FEED_OVERRIDE = ROBOT_FEED_OVERRIDE = 0x28
PVT_BATCH = CMD_PVT_BATCH = ROBOT_PVT_BATCH = 0x29
PVT_Q46 = CMD_PVT_Q46 = ROBOT_PVT_Q46 = 0x2A
STREAM_SEQ = CMD_STREAM_SEQ = ROBOT_STREAM_SEQ = STREAM_SEQ_LOCK = CMD_STREAM_SEQ_LOCK = ROBOT_STREAM_SEQ_LOCK = 0x2B
CMD_LQR_CONFIG = LQR_CONFIG = ROBOT_LQR_CONFIG = 0x30
CMD_LQR_DIAG = LQR_DIAG = LQR_DIAG_REQ = ROBOT_LQR_DIAG = 0x31
RESP_LQR_DIAG = ROBOT_RESP_LQR_DIAG = 0xB1
LQR_MODE_OFF = LQR_MODE_BYPASS = 0
LQR_MODE_NOENC_MCU = LQR_MODE_NO_ENCODER = 1
LQR_MODE_PC_PRECOMP = 2
LQR_COMP_MLP = LQR_FLAG_MLP = LQR_FLAG_ENABLE_MLP = 0x01
LQR_COMP_TORSION = LQR_FLAG_TORSION = LQR_FLAG_ENABLE_TORSION = 0x02
LQR_COMP_BACKLASH = LQR_FLAG_BACKLASH = LQR_FLAG_ENABLE_BACKLASH = 0x04
LQR_COMP_PREVIEW = LQR_FLAG_PREVIEW = LQR_FLAG_ENABLE_PREVIEW = 0x08
LQR_COMP_ALL = LQR_FLAGS_DEFAULT = 0x0F
LQR_CONFIG_PAYLOAD_SIZE, LQR_DIAG_PAYLOAD_SIZE = 18, 128
NACK_QUEUE_FULL, NACK_UNKNOWN_COMMAND, NACK_OUT_OF_ORDER = 4, 6, 10
PVT_BATCH_RECORD_SIZE, PVT_BATCH_MAX_SEGS, PVT_Q46_PAYLOAD_SIZE = 40, 3, 124
PVT_VEL_SCALE, PVT_SLOT_US = 0.16, 2.5
SUPPORTED_BAUDS = (460800, 921600, 2000000)
MIN_PAUSE_APP_VERSION, SUPERVISOR_TIMEOUT_MS, QUEUE_CAP, FIRMWARE_VERSION = 29, 200.0, 64, 10
FAULT_ESTOP_BIT = 0x40
PFR1_MAGIC, PFR2_MAGIC = 0x31524650, 0x32524650
HEADER, _CRC_STRUCT = _S("<BBH"), _S("<H")
_VALID_FRAME_LENS = (None, (0,), (1,), (0, 24), (16, 28), (0,), (56, 57), (0,), (0, 1), (0,), (120,), (1,), (0,), (2,), (1,), (0, 24), (0,), (0,), (1,), (1,))
_HEADER_STRUCT = HEADER
_FMTS = {"HOME_STRUCT": "<6i", "PAUSE_CAPS_STRUCT": "<6I", "_BYTE_STRUCT": "<B", "MOVE_STRUCT": "<I6i", "PVT_STRUCT": "<I6i6h6h", "PVT_BATCH_STRUCT": "<HH6h6h6h", "PVT_Q46_STRUCT": "<HH6h6h6I6h6I6h6i", "SET_BAUD_STRUCT": "<I", "FEED_OVERRIDE_STRUCT": "<H", "APP_VERSION_STRUCT": "<H", "STATUS_STRUCT": "<IBB6i6iHB", "LEGACY_STATUS_STRUCT": "<IBB6i6iH", "RX_DIAG_STRUCT": "<10I16s16I", "LQR_CONFIG_STRUCT": "<BBf6H", "LQR_DIAG_STRUCT": "<BBHI6f6f6f6f6f"}
def crc16(d): return _ch(d, 0xFFFF)
crc16_ccitt = crc16_ccitt_false = crc16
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
def feed_override_payload(permille: int) -> bytes:
    fp = float(permille)
    if fp != fp or fp == float("inf") or fp == float("-inf"): raise ValueError("FEED_OVERRIDE")
    v = int(round(fp))
    return _CRC_STRUCT.pack(50 if v < 50 else (1500 if v > 1500 else v))
def pack_feed_override(permille: int, seq: int = 0) -> bytes:
    return frame(FEED_OVERRIDE, int(seq) & 0xFF, feed_override_payload(permille))
def stream_seq_payload(enable: int = 1, start_seq: int = 0) -> bytes:
    return bytes((1 if enable else 0, int(start_seq) & 0xFF))
def pack_stream_seq(enable: int = 1, start_seq: int = 0, seq: int = 0) -> bytes:
    return frame(STREAM_SEQ, int(seq) & 0xFF, stream_seq_payload(enable, start_seq))
def stream_seq_lock_payload(start_seq: int = 0, enable: int = 1) -> bytes:
    return bytes((int(start_seq) & 0xFF,)) if enable else b"\x00\x00"
def pack_stream_seq_lock(start_seq: int = 0, seq: int = 0, *, enable: int = 1) -> bytes:
    return frame(STREAM_SEQ_LOCK, int(seq) & 0xFF, stream_seq_lock_payload(start_seq, enable))
_EXT_SRC = '''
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
                v_lens = _VALID_FRAME_LENS[kind] if kind < 20 else ((52,) if kind == 0x26 else ((4,) if kind == 0x27 else ((2,) if kind == 0x28 else ((40, 80, 120) if kind == 0x29 else ((124,) if kind == 0x2A else ((0, 1, 2) if kind == 0x2B else ((2, 4, 6, 18) if kind == 0x30 else ((0,) if kind == 0x31 else ((128,) if kind == 0xB1 else None)))))))))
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
from math import isfinite as _isf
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
def home_payload(origin_steps=None):
    if origin_steps is None: return b""
    if len(origin_steps) != 6: raise ValueError("HOME")
    vals = []
    for x in origin_steps:
        fx = float(x)
        if not _isf(fx): raise ValueError("HOME")
        iv = int(round(fx))
        if iv < -2147483648 or iv > 2147483647: raise ValueError("HOME")
        vals.append(iv)
    return _st("<6i").pack(*vals)
def pack_home(seq=0, origin_steps=None): return frame(HOME, int(seq) & 0xFF, home_payload(origin_steps))
def pause_payload(a):
    if len(a) != 6 or any(not 1 <= v <= 200000 for v in a): raise ValueError("PAUSE")
    return _st("<6I").pack(*(int(v) for v in a))
def pack_pause(seq=0, decel_rates=None): return frame(PAUSE, int(seq) & 0xFF, pause_payload(decel_rates) if decel_rates is not None else b"")
def set_baud_payload(baud):
    b = int(baud)
    if b not in SUPPORTED_BAUDS: raise ValueError("SET_BAUD")
    return _st("<I").pack(b)
def pack_set_baud(baud, seq=0): return frame(SET_BAUD, int(seq) & 0xFF, set_baud_payload(baud))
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
    if m >= 8 and out_buffer is None:
        lut16_sw, _ = _get_q46_vec_tables(np)
        nw = fl >> 1
        u16 = buf.view("<u2").reshape(m, nw)
        crc_sw = np.full(m, 0xFFFF, dtype=np.uint16)
        xor = np.bitwise_xor
        for col in range(1, nw - 1):
            xor(crc_sw, u16[:, col], out=crc_sw)
            crc_sw = lut16_sw[crc_sw]
        u16[:, nw - 1] = (crc_sw >> 8) | (crc_sw << 8)
    else:
        mv, bl = memoryview(buf).cast("B"), 4 + plen
        for i in range(m):
            b = i * fl; c = _ch(mv[b + 2 : b + 2 + bl], 0xFFFF); mv[b + 6 + plen], mv[b + 7 + plen] = c & 0xFF, (c >> 8) & 0xFF
        mv.release()
    raw = buf.tobytes()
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
    fv = float(v)
    if not _isf(fv): raise ValueError("pvt non-finite velocity")
    iv = int(round(fv * PVT_VEL_SCALE))
    return -32000 if iv < -32000 else (32000 if iv > 32000 else iv)
def pvt_payload(dt_slots, dp, v0_step_s, v1_step_s, *, out=None):
    fd = float(dt_slots)
    if not _isf(fd): raise ValueError("pvt non-finite dt_slots")
    ds = int(round(fd))
    if not 800 <= ds <= 24000 or len(dp) != 6 or len(v0_step_s) != 6 or len(v1_step_s) != 6: raise ValueError("pvt")
    dpi = []
    for x in dp:
        fx = float(x)
        if not _isf(fx): raise ValueError("pvt non-finite dp")
        dpi.append(int(round(fx)))
    if any(x < -2147483648 or x > 2147483647 for x in dpi): raise ValueError("pvt")
    v0q = [_clip_vel_q(x) for x in v0_step_s]; v1q = [_clip_vel_q(x) for x in v1_step_s]
    s = _st("<I6i6h6h")
    if out is not None: s.pack_into(out, 0, ds, *dpi, *v0q, *v1q); return out
    return s.pack(ds, *dpi, *v0q, *v1q)
def unpack_pvt_payload(p):
    if len(p) != 52: raise ValueError("pvt")
    r = _st("<I6i6h6h").unpack_from(p, 0)
    inv = 1.0 / PVT_VEL_SCALE
    return {"dt_slots": r[0], "dp": r[1:7], "v0_raw": r[7:13], "v1_raw": r[13:19], "v0_step_s": tuple(v * inv for v in r[7:13]), "v1_step_s": tuple(v * inv for v in r[13:19])}
def _parse_pvt_segs_arrays(pvt_segs):
    np = _gnp(); sq = None
    if isinstance(pvt_segs, np.ndarray) and pvt_segs.ndim == 2:
        m, nc = pvt_segs.shape
        if not m: return 0, None, None, None, None, None
        if nc < 19: raise ValueError("pvt")
        if not bool(np.all(np.isfinite(pvt_segs[:, :19]))): raise ValueError("pvt non-finite")
        dt_arr = np.rint(pvt_segs[:, 0]).astype(np.int64)
        dp_arr = np.rint(pvt_segs[:, 1:7]).astype(np.int64)
        v0_arr = np.clip(np.rint(pvt_segs[:, 7:13] * PVT_VEL_SCALE), -32000, 32000).astype("<i2")
        v1_arr = np.clip(np.rint(pvt_segs[:, 13:19] * PVT_VEL_SCALE), -32000, 32000).astype("<i2")
    else:
        sl = list(pvt_segs); m = len(sl)
        if not m: return 0, None, None, None, None, None
        dt_arr = np.empty(m, dtype=np.int64); dp_arr = np.empty((m, 6), dtype=np.int64)
        v0f = np.empty((m, 6), dtype=np.float64); v1f = np.empty((m, 6), dtype=np.float64)
        for i, it in enumerate(sl):
            vs_in = getattr(it, "_vel_scale", None)
            mul_s = (PVT_VEL_SCALE / float(vs_in)) if (vs_in is not None and float(vs_in) > 0.0) else PVT_VEL_SCALE
            if isinstance(it, dict):
                dt_v = it.get("dt_slots", it.get("slots"))
                if dt_v is None and "dt_us" in it: dt_v = float(it["dt_us"]) / PVT_SLOT_US
                fdt = float(dt_v)
                if not _isf(fdt): raise ValueError("pvt non-finite dt_slots")
                dt_arr[i] = int(round(fdt))
                dp_row = []
                for x in it["dp"]:
                    fx = float(x)
                    if not _isf(fx): raise ValueError("pvt non-finite dp")
                    dp_row.append(int(round(fx)))
                dp_arr[i] = dp_row
                if "v0" in it or "v0_step_s" in it or "v0_raw" not in it:
                    v0_src = [float(x) for x in it.get("v0", it.get("v0_step_s", (0.0,) * 6))]
                    if not all(_isf(x) for x in v0_src): raise ValueError("pvt non-finite velocity")
                    v0f[i] = [x * mul_s for x in v0_src]
                else:
                    v0_src = [float(x) for x in it["v0_raw"]]
                    if not all(_isf(x) for x in v0_src): raise ValueError("pvt non-finite velocity")
                    v0f[i] = v0_src
                if "v1" in it or "v1_step_s" in it or "v1_raw" not in it:
                    v1_src = [float(x) for x in it.get("v1", it.get("v1_step_s", (0.0,) * 6))]
                    if not all(_isf(x) for x in v1_src): raise ValueError("pvt non-finite velocity")
                    v1f[i] = [x * mul_s for x in v1_src]
                else:
                    v1_src = [float(x) for x in it["v1_raw"]]
                    if not all(_isf(x) for x in v1_src): raise ValueError("pvt non-finite velocity")
                    v1f[i] = v1_src
                if it.get("seq") is not None: sq = sq or [None] * m; sq[i] = int(it["seq"]) & 0xFF
            elif len(it) >= 4:
                fdt = float(it[0])
                if not _isf(fdt): raise ValueError("pvt non-finite dt_slots")
                dt_arr[i] = int(round(fdt))
                dp_row = []
                for x in it[1]:
                    fx = float(x)
                    if not _isf(fx): raise ValueError("pvt non-finite dp")
                    dp_row.append(int(round(fx)))
                dp_arr[i] = dp_row
                v0_raw_row = [float(x) for x in it[2]]; v1_raw_row = [float(x) for x in it[3]]
                if not (all(_isf(x) for x in v0_raw_row) and all(_isf(x) for x in v1_raw_row)): raise ValueError("pvt non-finite velocity")
                v0f[i] = [x * mul_s for x in v0_raw_row]; v1f[i] = [x * mul_s for x in v1_raw_row]
                if len(it) >= 5 and it[4] is not None: sq = sq or [None] * m; sq[i] = int(it[4]) & 0xFF
            else: raise ValueError("pvt")
        v0_arr = np.clip(np.rint(v0f), -32000, 32000).astype("<i2")
        v1_arr = np.clip(np.rint(v1f), -32000, 32000).astype("<i2")
    if np.any((dt_arr < 800) | (dt_arr > 24000)): raise ValueError("pvt dt_slots must be in [800, 24000]")
    if np.any((dp_arr < -2147483648) | (dp_arr > 2147483647)): raise ValueError("pvt dp exceeds int32 range")
    return m, dt_arr, dp_arr, v0_arr, v1_arr, sq
def pack_pvt_frames_batch(pvt_segs, *, start_seq=0, cmd_id=0x26, as_bytes=False, out_buffer=None, offset=0):
    if pvt_segs is None: return b"" if as_bytes else []
    np = _gnp()
    m, dt_arr, dp_arr, v0_arr, v1_arr, sq = _parse_pvt_segs_arrays(pvt_segs)
    if not m: return b"" if as_bytes else []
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
    if m >= 8 and out_buffer is None:
        lut16_sw, _ = _get_q46_vec_tables(np)
        u16 = buf.view("<u2").reshape(m, 30)
        crc_sw = np.full(m, 0xFFFF, dtype=np.uint16)
        xor = np.bitwise_xor
        for col in range(1, 29):
            xor(crc_sw, u16[:, col], out=crc_sw)
            crc_sw = lut16_sw[crc_sw]
        u16[:, 29] = (crc_sw >> 8) | (crc_sw << 8)
    else:
        mv = memoryview(buf).cast("B")
        for i in range(m): b = i * fl; c = _ch(mv[b + 2 : b + 58], 0xFFFF); mv[b + 58], mv[b + 59] = c & 0xFF, (c >> 8) & 0xFF
        mv.release()
    raw = buf.tobytes()
    return raw if as_bytes else [raw[i * fl : (i + 1) * fl] for i in range(m)]
def pvt_batch_payload(segs, *, out=None):
    if segs is None: raise ValueError("pvt_batch empty")
    np = _gnp()
    m, dt_arr, dp_arr, v0_arr, v1_arr, _ = _parse_pvt_segs_arrays(segs)
    if not (1 <= m <= 3): raise ValueError("pvt_batch requires 1..3 segments")
    if np.any((dp_arr < -32768) | (dp_arr > 32767)): raise ValueError("pvt_batch dp exceeds int16 range")
    rec = np.empty(m, dtype=np.dtype([("dt", "<u2"), ("flg", "<u2"), ("dp", "<i2", (6,)), ("v0", "<i2", (6,)), ("v1", "<i2", (6,))], align=False))
    rec["dt"], rec["flg"], rec["dp"], rec["v0"], rec["v1"] = dt_arr.astype("<u2"), 0, dp_arr.astype("<i2"), v0_arr, v1_arr
    raw = rec.tobytes()
    if out is not None:
        out[:len(raw)] = raw
        return out
    return raw
def unpack_pvt_batch_payload(p):
    lp = len(p)
    if lp not in (40, 80, 120): raise ValueError("pvt_batch")
    s = _st("<HH6h6h6h"); inv = 1.0 / PVT_VEL_SCALE; out = []
    for off in range(0, lp, 40):
        r = s.unpack_from(p, off)
        out.append({"dt_slots": r[0], "flags": r[1], "dp": r[2:8], "v0_raw": r[8:14], "v1_raw": r[14:20], "v0_step_s": tuple(v * inv for v in r[8:14]), "v1_step_s": tuple(v * inv for v in r[14:20])})
    return out
def pack_pvt_batch_frames(pvt_segs, *, start_seq=0, max_per_frame=3, as_bytes=False, return_counts=False, return_spans=False):
    k_max = int(max_per_frame)
    if not (1 <= k_max <= 3): raise ValueError("max_per_frame must be in 1..3")
    want_raw = bool(as_bytes or return_spans)
    if pvt_segs is None:
        emp = b"" if want_raw else []
        if return_counts and return_spans: return emp, [], []
        if return_spans: return emp, []
        return (emp, []) if return_counts else emp
    np = _gnp()
    m, dt_arr, dp_arr, v0_arr, v1_arr, _ = _parse_pvt_segs_arrays(pvt_segs)
    if not m:
        emp = b"" if want_raw else []
        if return_counts and return_spans: return emp, [], []
        if return_spans: return emp, []
        return (emp, []) if return_counts else emp
    fits_i16 = np.all((dp_arr >= -32768) & (dp_arr <= 32767), axis=1)
    seq = int(start_seq) & 0xFF
    if bool(np.all(fits_i16)):
        rec = np.empty(m, dtype=np.dtype([("dt", "<u2"), ("flg", "<u2"), ("dp", "<i2", (6,)), ("v0", "<i2", (6,)), ("v1", "<i2", (6,))], align=False))
        rec["dt"], rec["flg"], rec["dp"], rec["v0"], rec["v1"] = dt_arr.astype("<u2"), 0, dp_arr.astype("<i2"), v0_arr, v1_arr
        ru8 = rec.view(np.uint8).reshape(m, 40)
        n_full, rem_k = divmod(m, k_max)
        fl_full = 8 + 40 * k_max
        fl_rem = (8 + 40 * rem_k) if rem_k else 0
        slab = np.empty(n_full * fl_full + fl_rem, dtype=np.uint8)
        if n_full:
            bf = slab[: n_full * fl_full].reshape(n_full, fl_full)
            bf[:, 0], bf[:, 1], bf[:, 2] = SOF[0], SOF[1], PVT_BATCH
            bf[:, 3] = ((np.arange(n_full, dtype=np.uint32) + seq) & 0xFF).astype(np.uint8)
            bf[:, 4], bf[:, 5] = 40 * k_max, 0
            bf[:, 6 : 6 + 40 * k_max] = ru8[: n_full * k_max].reshape(n_full, 40 * k_max)
        if rem_k:
            br = slab[n_full * fl_full :]
            br[0], br[1], br[2], br[3], br[4], br[5] = SOF[0], SOF[1], PVT_BATCH, (seq + n_full) & 0xFF, 40 * rem_k, 0
            br[6 : 6 + 40 * rem_k] = ru8[n_full * k_max :].reshape(40 * rem_k)
        mv = memoryview(slab).cast("B")
        dt_l = dt_arr.tolist() if return_spans else None
        spans = [] if return_spans else None
        counts = [] if return_counts else None
        off = 0; idx = 0
        while idx < m:
            k = k_max if (m - idx) >= k_max else (m - idx)
            fl = 8 + 40 * k
            c = _ch(mv[off + 2 : off + fl - 2], 0xFFFF)
            mv[off + fl - 2], mv[off + fl - 1] = c & 0xFF, (c >> 8) & 0xFF
            if counts is not None: counts.append(k)
            if spans is not None: spans.append((off, fl, k, int(sum(dt_l[idx : idx + k]))))
            off += fl; idx += k
        mv.release()
        raw = slab.tobytes()
        res = raw if want_raw else [raw[i * fl_full : (i + 1) * fl_full] for i in range(n_full)] + ([raw[n_full * fl_full :]] if rem_k else [])
    else:
        s52 = _st("<I6i6h6h"); s40 = _st("<HH6h6h6h")
        dt_l = dt_arr.tolist(); dp_l = dp_arr.tolist(); v0_l = v0_arr.tolist(); v1_l = v1_arr.tolist(); fit_l = fits_i16.tolist()
        slab_ba = bytearray(); spans = [] if return_spans else None; counts = [] if return_counts else None; frames = [] if not want_raw else None
        batch_buf = bytearray(); batch_k = 0; batch_dt = 0; off = 0
        for i in range(m):
            dti = int(dt_l[i])
            if fit_l[i]:
                batch_buf.extend(s40.pack(dti, 0, *dp_l[i], *v0_l[i], *v1_l[i]))
                batch_k += 1; batch_dt += dti
                if batch_k == k_max:
                    fr = frame(PVT_BATCH, seq, bytes(batch_buf)); fl = len(fr)
                    if want_raw: slab_ba.extend(fr)
                    else: frames.append(fr)
                    if counts is not None: counts.append(batch_k)
                    if spans is not None: spans.append((off, fl, batch_k, batch_dt))
                    off += fl; seq = (seq + 1) & 0xFF; batch_buf.clear(); batch_k = 0; batch_dt = 0
            else:
                if batch_k > 0:
                    fr = frame(PVT_BATCH, seq, bytes(batch_buf)); fl = len(fr)
                    if want_raw: slab_ba.extend(fr)
                    else: frames.append(fr)
                    if counts is not None: counts.append(batch_k)
                    if spans is not None: spans.append((off, fl, batch_k, batch_dt))
                    off += fl; seq = (seq + 1) & 0xFF; batch_buf.clear(); batch_k = 0; batch_dt = 0
                fr = frame(PVT, seq, s52.pack(dti, *dp_l[i], *v0_l[i], *v1_l[i])); fl = len(fr)
                if want_raw: slab_ba.extend(fr)
                else: frames.append(fr)
                if counts is not None: counts.append(1)
                if spans is not None: spans.append((off, fl, 1, dti))
                off += fl; seq = (seq + 1) & 0xFF
        if batch_k > 0:
            fr = frame(PVT_BATCH, seq, bytes(batch_buf)); fl = len(fr)
            if want_raw: slab_ba.extend(fr)
            else: frames.append(fr)
            if counts is not None: counts.append(batch_k)
            if spans is not None: spans.append((off, fl, batch_k, batch_dt))
        res = bytes(slab_ba) if want_raw else frames
    if return_counts and return_spans: return res, counts, spans
    if return_spans: return res, spans
    return (res, counts) if return_counts else res
def _c_round_i64_arr(np, x):
    ax = np.abs(x) + 0.5
    hi = np.floor(ax * (1.0 / 4294967296.0)).astype(np.uint64)
    lo = np.floor(ax - hi.astype(np.float64) * 4294967296.0).astype(np.uint64)
    mag = (hi << np.uint64(32)) | lo
    return np.where(x >= 0.0, mag.astype(np.int64), np.where(mag == np.uint64(0), np.int64(0), -mag.astype(np.int64)))
def _precompute_q46_from_parsed(np, dt_arr, dp_arr, v0_arr, v1_arr):
    v0_q = v0_arr.astype(np.int64); v1_q = v1_arr.astype(np.int64)
    n_u64 = dt_arr[:, None].astype(np.uint64); n_f = n_u64.astype(np.float64)
    inv_rate = 1.0 / 64000.0
    v0s = v0_q.astype(np.float64) * inv_rate; v1s = v1_q.astype(np.float64) * inv_rate; d_dp = dp_arr.astype(np.float64)
    inv_t = 1.0 / n_f; inv_t2 = inv_t * inv_t; inv_t3 = inv_t2 * inv_t
    a = (v0s + v1s) * inv_t2 - 2.0 * d_dp * inv_t3
    b = 3.0 * d_dp * inv_t2 - (2.0 * v0s + v1s) * inv_t
    q_sc = float(1 << 46)
    v0_i = _c_round_i64_arr(np, (a + b + v0s) * q_sc)
    a0_i = _c_round_i64_arr(np, (6.0 * a + 2.0 * b) * q_sc)
    j0_i = _c_round_i64_arr(np, (6.0 * a) * q_sc)
    c2_u = (n_u64 * (n_u64 - np.uint64(1))) >> np.uint64(1)
    c3_u = (n_u64 * (n_u64 - np.uint64(1)) * (n_u64 - np.uint64(2))) // np.uint64(6)
    sig_u = n_u64 * v0_i.astype(np.uint64) + c2_u * a0_i.astype(np.uint64) + c3_u * j0_i.astype(np.uint64)
    tgt_u = dp_arr.astype(np.uint64) << np.uint64(46)
    err_i = (tgt_u - sig_u).astype(np.int64)
    n_i = n_u64.astype(np.int64); half_n = (n_u64 >> np.uint64(1)).astype(np.int64)
    corr = np.where(err_i >= 0, (err_i + half_n) // n_i, -(((-err_i) + half_n) // n_i))
    zm = (dp_arr == 0) & (v0_q == 0) & (v1_q == 0)
    vel_q46 = np.where(zm, 0, v0_i + corr).astype(np.int64)
    acc_q46 = np.where(zm, 0, a0_i).astype(np.int64)
    jrk_q46 = np.where(zm, 0, j0_i).astype(np.int64)
    dt_s = n_f / 400000.0; v0_hz = v0_q.astype(np.float64) * 6.25; v1_hz = v1_q.astype(np.float64) * 6.25; v_avg = d_dp / dt_s
    pk = np.maximum(np.maximum(np.abs(v0_hz), np.abs(v1_hz)), np.abs(v_avg))
    c2p = 3.0 * v_avg - 2.0 * v0_hz - v1_hz; c3p = v0_hz + v1_hz - 2.0 * v_avg
    c3v = np.abs(c3p) > 1e-9; sc3 = np.where(c3v, c3p, 1.0); us = np.where(c3v, -c2p / (3.0 * sc3), -1.0)
    vext = np.where(c3v & (us > 0.0) & (us < 1.0), np.abs(v0_hz - (c2p * c2p) / (3.0 * sc3)), 0.0)
    pk = np.where(zm, 0.0, np.maximum(pk, vext))
    caps = np.array([[200000.0, 200000.0, 200000.0, 50000.0, 50000.0, 50000.0]], dtype=np.float64)
    spk = np.where((~zm) & (pk > 1.0), pk, 1.0)
    p_ax = np.where((~zm) & (pk > 1.0), np.clip(np.floor((caps * 1000.0) / spk).astype(np.int64), 50, 1500), 1500)
    safe_pm = np.min(p_ax, axis=1).astype(np.int64)
    return safe_pm, vel_q46, acc_q46, jrk_q46
def _split_i48_pair(vals6):
    lo = []; hi = []
    for v in vals6:
        iv = int(v)
        if iv < -(1 << 47) or iv > ((1 << 47) - 1): raise ValueError("pvt_q46 int48 overflow")
        lo.append(iv & 0xFFFFFFFF); hi.append((iv >> 32) & 0xFFFF)
        if hi[-1] >= 0x8000: hi[-1] -= 0x10000
    return lo, hi
def pvt_q46_payload(*args, out=None, **kwargs):
    s = _st("<HH6h6h6I6h6I6h6i")
    if len(args) == 1 and not kwargs:
        seg = args[0]
        if isinstance(seg, dict) and ("vel_q46" in seg or "vel_lo" in seg):
            ds = int(round(float(seg["dt_slots"]))); spm = int(round(float(seg.get("safe_feed_permille", 1000))))
            dpi = [int(round(float(x))) for x in seg["dp"]]
            if "v1_raw" in seg: v1q = [int(round(float(x))) for x in seg["v1_raw"]]
            else: v1q = [_clip_vel_q(x) for x in seg.get("v1", seg.get("v1_step_s", (0.0,) * 6))]
            if "vel_lo" in seg and "vel_hi" in seg: vlo, vhi = [int(x) & 0xFFFFFFFF for x in seg["vel_lo"]], [int(x) for x in seg["vel_hi"]]
            else: vlo, vhi = _split_i48_pair(seg["vel_q46"])
            if "acc_lo" in seg and "acc_hi" in seg: alo, ahi = [int(x) & 0xFFFFFFFF for x in seg["acc_lo"]], [int(x) for x in seg["acc_hi"]]
            else: alo, ahi = _split_i48_pair(seg["acc_q46"])
            jrk = [int(x) for x in seg["jrk_q46"]]
        else:
            np = _gnp(); m, dt_a, dp_a, v0_a, v1_a, _ = _parse_pvt_segs_arrays([seg])
            spm_a, vq_a, aq_a, jq_a = _precompute_q46_from_parsed(np, dt_a, dp_a, v0_a, v1_a)
            ds, spm, dpi, v1q = int(dt_a[0]), int(spm_a[0]), dp_a[0].tolist(), v1_a[0].tolist()
            vlo, vhi = _split_i48_pair(vq_a[0].tolist()); alo, ahi = _split_i48_pair(aq_a[0].tolist()); jrk = jq_a[0].tolist()
    elif len(args) == 7:
        ds, spm, dp_in, v1_in, vq_in, aq_in, jrk_in = args
        ds, spm = int(round(float(ds))), int(round(float(spm)))
        dpi = [int(round(float(x))) for x in dp_in]; v1q = [int(round(float(x))) for x in v1_in]
        vlo, vhi = _split_i48_pair(vq_in); alo, ahi = _split_i48_pair(aq_in); jrk = [int(x) for x in jrk_in]
    elif len(args) == 9:
        ds, spm, dp_in, v1_in, vlo_in, vhi_in, alo_in, ahi_in, jrk_in = args
        ds, spm = int(round(float(ds))), int(round(float(spm)))
        dpi = [int(round(float(x))) for x in dp_in]; v1q = [int(round(float(x))) for x in v1_in]
        vlo = [int(x) & 0xFFFFFFFF for x in vlo_in]; vhi = [int(x) for x in vhi_in]
        alo = [int(x) & 0xFFFFFFFF for x in alo_in]; ahi = [int(x) for x in ahi_in]; jrk = [int(x) for x in jrk_in]
    elif kwargs:
        return pvt_q46_payload(kwargs, out=out)
    else:
        raise ValueError("pvt_q46_payload invalid arguments")
    if not (800 <= ds <= 24000): raise ValueError("pvt_q46 dt_slots must be in [800, 24000]")
    spm = 50 if spm < 50 else (1500 if spm > 1500 else spm)
    if len(dpi) != 6 or any(x < -32768 or x > 32767 for x in dpi): raise ValueError("pvt_q46 dp exceeds int16")
    if len(v1q) != 6 or any(x < -32768 or x > 32767 for x in v1q): raise ValueError("pvt_q46 v1_raw")
    if len(jrk) != 6 or any(x < -2147483648 or x > 2147483647 for x in jrk): raise ValueError("pvt_q46 jrk")
    if out is not None:
        s.pack_into(out, 0, ds, spm, *dpi, *v1q, *vlo, *vhi, *alo, *ahi, *jrk)
        return out
    return s.pack(ds, spm, *dpi, *v1q, *vlo, *vhi, *alo, *ahi, *jrk)
def unpack_pvt_q46_payload(p):
    if len(p) != 124: raise ValueError("pvt_q46")
    r = _st("<HH6h6h6I6h6I6h6i").unpack_from(p, 0)
    vlo, vhi, alo, ahi, jrk = r[14:20], r[20:26], r[26:32], r[32:38], r[38:44]
    vq = tuple(((int(h) << 32) | int(l)) for l, h in zip(vlo, vhi))
    aq = tuple(((int(h) << 32) | int(l)) for l, h in zip(alo, ahi))
    inv = 1.0 / PVT_VEL_SCALE
    return {"dt_slots": r[0], "safe_feed_permille": r[1], "dp": r[2:8], "v1_raw": r[8:14], "v1_step_s": tuple(v * inv for v in r[8:14]), "vel_lo": vlo, "vel_hi": vhi, "acc_lo": alo, "acc_hi": ahi, "vel_q46": vq, "acc_q46": aq, "jrk_q46": jrk}
_Q46_CRC16_SW = _Q46_FR_DT = None
def _get_q46_vec_tables(np):
    global _Q46_CRC16_SW, _Q46_FR_DT
    if _Q46_CRC16_SW is None:
        t8 = np.empty(256, dtype=np.uint16)
        for b in range(256):
            c = b << 8
            for _ in range(8):
                c = ((c << 1) ^ 0x1021) & 0xFFFF if (c & 0x8000) else ((c << 1) & 0xFFFF)
            t8[b] = c
        s_all = np.arange(65536, dtype=np.uint16)
        t_s0 = t8[s_all & 0xFF]
        lut16 = (((t_s0 & 0xFF) << 8) ^ t8[(s_all >> 8) ^ (t_s0 >> 8)]).astype(np.uint16)
        _Q46_CRC16_SW = ((lut16 >> 8) | (lut16 << 8)).astype(np.uint16)
        _Q46_FR_DT = np.dtype([
            ("sof", "<u2"), ("kind", "u1"), ("seq", "u1"), ("plen", "<u2"),
            ("dt", "<u2"), ("spm", "<u2"), ("dp", "<i2", (6,)), ("v1", "<i2", (6,)),
            ("vlo", "<u4", (6,)), ("vhi", "<i2", (6,)), ("alo", "<u4", (6,)), ("ahi", "<i2", (6,)), ("jrk", "<i4", (6,)),
            ("crc", "<u2"),
        ], align=False)
    return _Q46_CRC16_SW, _Q46_FR_DT
def _build_q46_frame_array(np, m, seq_arr_u16, dt_a, spm_a, dp_a, v1_a, vlo_a, vhi_a, alo_a, ahi_a, jq_a):
    lut16_sw, fr_dt = _get_q46_vec_tables(np)
    fr = np.empty(m, dtype=fr_dt)
    u16 = fr.view("<u2").reshape(m, 66)
    u16[:, 0] = 0x5AA5
    u16[:, 1] = 0x2A | (seq_arr_u16 << 8)
    u16[:, 2] = 124
    fr["dt"] = dt_a; fr["spm"] = spm_a; fr["dp"] = dp_a; fr["v1"] = v1_a
    fr["vlo"] = vlo_a; fr["vhi"] = vhi_a; fr["alo"] = alo_a; fr["ahi"] = ahi_a; fr["jrk"] = jq_a
    crc_sw = np.full(m, 0xFFFF, dtype=np.uint16)
    xor = np.bitwise_xor
    for col in range(1, 65):
        xor(crc_sw, u16[:, col], out=crc_sw)
        crc_sw = lut16_sw[crc_sw]
    u16[:, 65] = (crc_sw >> 8) | (crc_sw << 8)
    return fr
def pack_pvt_q46_frames(q46_or_pvt_segs, *, start_seq=0, as_bytes=False, return_counts=False, return_spans=False):
    want_raw = bool(as_bytes or return_spans)
    if q46_or_pvt_segs is None:
        emp = b"" if want_raw else []
        if return_counts and return_spans: return emp, [], []
        if return_spans: return emp, []
        return (emp, []) if return_counts else emp
    np = _gnp()
    from itertools import repeat as _rep
    if isinstance(q46_or_pvt_segs, dict) and "dt_slots" in q46_or_pvt_segs:
        dt_in = q46_or_pvt_segs["dt_slots"]
        dt_arr = dt_in if (isinstance(dt_in, np.ndarray) and np.issubdtype(dt_in.dtype, np.integer)) else np.asarray(dt_in, dtype=np.int64)
        m = int(len(dt_arr))
        if not m:
            emp = b"" if want_raw else []
            if return_counts and return_spans: return emp, [], []
            if return_spans: return emp, []
            return (emp, []) if return_counts else emp
        if int(dt_arr.min()) < 800 or int(dt_arr.max()) > 24000: raise ValueError("pvt_q46 dt_slots must be in [800, 24000]")
        dp_in = q46_or_pvt_segs["dp"]
        dp_arr = dp_in if (isinstance(dp_in, np.ndarray) and np.issubdtype(dp_in.dtype, np.integer)) else np.asarray(dp_in, dtype=np.int64)
        if "safe_feed_permille" in q46_or_pvt_segs:
            spm_in = q46_or_pvt_segs["safe_feed_permille"]
            spm_arr = spm_in if (isinstance(spm_in, np.ndarray) and np.issubdtype(spm_in.dtype, np.integer)) else np.asarray(spm_in, dtype=np.int64)
            if int(spm_arr.min()) < 50 or int(spm_arr.max()) > 1500: spm_arr = np.clip(spm_arr, 50, 1500)
        else:
            spm_arr = np.full(m, 1500, dtype="<u2")
        v1_in = q46_or_pvt_segs["v1_raw"]
        v1_arr = v1_in if (isinstance(v1_in, np.ndarray) and v1_in.dtype == np.int16) else np.asarray(v1_in, dtype=np.int64)
        if int(v1_arr.min()) < -32000 or int(v1_arr.max()) > 32000: v1_arr = np.clip(v1_arr, -32000, 32000).astype("<i2")
        elif v1_arr.dtype != np.dtype("<i2"): v1_arr = v1_arr.astype("<i2")
        v0_arr = None
        jq_in = q46_or_pvt_segs["jrk_q46"]
        jq_arr = jq_in if (isinstance(jq_in, np.ndarray) and np.issubdtype(jq_in.dtype, np.integer)) else np.asarray(jq_in, dtype=np.int64)
        vq_arr = q46_or_pvt_segs.get("vel_q46")
        aq_arr = q46_or_pvt_segs.get("acc_q46")
        has_split = ("vel_lo" in q46_or_pvt_segs and "vel_hi" in q46_or_pvt_segs and "acc_lo" in q46_or_pvt_segs and "acc_hi" in q46_or_pvt_segs)
        if has_split:
            vlo_arr = np.asarray(q46_or_pvt_segs["vel_lo"], dtype="<u4")
            vhi_arr = np.asarray(q46_or_pvt_segs["vel_hi"], dtype="<i2")
            alo_arr = np.asarray(q46_or_pvt_segs["acc_lo"], dtype="<u4")
            ahi_arr = np.asarray(q46_or_pvt_segs["acc_hi"], dtype="<i2")
        else:
            vq_arr = np.asarray(vq_arr, dtype=np.int64)
            aq_arr = np.asarray(aq_arr, dtype=np.int64)
            vlo_arr = vq_arr.astype("<u4")
            vhi_arr = np.clip(vq_arr >> 32, -32768, 32767).astype("<i2")
            alo_arr = aq_arr.astype("<u4")
            ahi_arr = np.clip(aq_arr >> 32, -32768, 32767).astype("<i2")
        fw_in = q46_or_pvt_segs.get("fits_q46_wire")
        if isinstance(fw_in, np.ndarray) and fw_in.dtype == np.bool_ and len(fw_in) == m and has_split:
            fits = fw_in
            all_fit = bool(fits.all())
        else:
            i48_min, i48_max = -(1 << 47), (1 << 47) - 1
            vq_chk = np.asarray(vq_arr, dtype=np.int64) if vq_arr is not None else ((vhi_arr.astype(np.int64) << 32) | vlo_arr.astype(np.int64))
            aq_chk = np.asarray(aq_arr, dtype=np.int64) if aq_arr is not None else ((ahi_arr.astype(np.int64) << 32) | alo_arr.astype(np.int64))
            all_fit = (
                int(dp_arr.min()) >= -32768 and int(dp_arr.max()) <= 32767
                and int(vq_chk.min()) >= i48_min and int(vq_chk.max()) <= i48_max
                and int(aq_chk.min()) >= i48_min and int(aq_chk.max()) <= i48_max
                and int(jq_arr.min()) >= -2147483648 and int(jq_arr.max()) <= 2147483647
            )
            fits = None if all_fit else (
                np.all((dp_arr >= -32768) & (dp_arr <= 32767), axis=1)
                & np.all((vq_chk >= i48_min) & (vq_chk <= i48_max), axis=1)
                & np.all((aq_chk >= i48_min) & (aq_chk <= i48_max), axis=1)
                & np.all((jq_arr >= -2147483648) & (jq_arr <= 2147483647), axis=1)
            )
        if not all_fit and "v0_raw" in q46_or_pvt_segs:
            v0_arr = np.clip(np.asarray(q46_or_pvt_segs["v0_raw"], dtype=np.int64), -32000, 32000).astype("<i2")
    else:
        m, dt_arr, dp_arr, v0_arr, v1_arr, _ = _parse_pvt_segs_arrays(q46_or_pvt_segs)
        if not m:
            emp = b"" if want_raw else []
            if return_counts and return_spans: return emp, [], []
            if return_spans: return emp, []
            return (emp, []) if return_counts else emp
        spm_arr, vq_arr, aq_arr, jq_arr = _precompute_q46_from_parsed(np, dt_arr, dp_arr, v0_arr, v1_arr)
        vlo_arr = vq_arr.astype("<u4")
        vhi_arr = np.clip(vq_arr >> 32, -32768, 32767).astype("<i2")
        alo_arr = aq_arr.astype("<u4")
        ahi_arr = np.clip(aq_arr >> 32, -32768, 32767).astype("<i2")
        i48_min, i48_max = -(1 << 47), (1 << 47) - 1
        all_fit = (
            int(dp_arr.min()) >= -32768 and int(dp_arr.max()) <= 32767
            and int(vq_arr.min()) >= i48_min and int(vq_arr.max()) <= i48_max
            and int(aq_arr.min()) >= i48_min and int(aq_arr.max()) <= i48_max
            and int(jq_arr.min()) >= -2147483648 and int(jq_arr.max()) <= 2147483647
        )
        fits = None if all_fit else (
            np.all((dp_arr >= -32768) & (dp_arr <= 32767), axis=1)
            & np.all((vq_arr >= i48_min) & (vq_arr <= i48_max), axis=1)
            & np.all((aq_arr >= i48_min) & (aq_arr <= i48_max), axis=1)
            & np.all((jq_arr >= -2147483648) & (jq_arr <= 2147483647), axis=1)
        )
    seq = int(start_seq) & 0xFF
    if all_fit:
        seq_u16 = (np.arange(m, dtype=np.uint16) + seq) & 0xFF
        fr = _build_q46_frame_array(np, m, seq_u16, dt_arr, spm_arr, dp_arr, v1_arr, vlo_arr, vhi_arr, alo_arr, ahi_arr, jq_arr)
        fl = 132; raw = fr.tobytes()
        spans = list(zip(range(0, m * fl, fl), _rep(fl, m), _rep(1, m), dt_arr.tolist())) if return_spans else None
        counts = [1] * m if return_counts else None
        res = raw if want_raw else [raw[i * fl : (i + 1) * fl] for i in range(m)]
    else:
        s52 = _st("<I6i6h6h")
        fit_idx = np.flatnonzero(fits)
        n_fit = int(len(fit_idx))
        fit_raw = b""
        if n_fit > 0:
            seq_fit = (fit_idx.astype(np.uint16) + seq) & 0xFF
            fr_fit = _build_q46_frame_array(
                np, n_fit, seq_fit, dt_arr[fit_idx], spm_arr[fit_idx], dp_arr[fit_idx], v1_arr[fit_idx],
                vlo_arr[fit_idx], vhi_arr[fit_idx], alo_arr[fit_idx], ahi_arr[fit_idx], jq_arr[fit_idx]
            )
            fit_raw = fr_fit.tobytes()
        dt_l = dt_arr.tolist(); dp_l = dp_arr.tolist(); v1_l = v1_arr.tolist()
        v0_l = v0_arr.tolist() if v0_arr is not None else None
        vq_l = (np.asarray(vq_arr, dtype=np.int64) if vq_arr is not None else ((vhi_arr.astype(np.int64) << 32) | vlo_arr.astype(np.int64))).tolist()
        aq_l = (np.asarray(aq_arr, dtype=np.int64) if aq_arr is not None else ((ahi_arr.astype(np.int64) << 32) | alo_arr.astype(np.int64))).tolist()
        fit_l = fits.tolist()
        slab_ba = bytearray(); spans = [] if return_spans else None; counts = [1] * m if return_counts else None; frames = [] if not want_raw else None
        off = 0; k_fit = 0
        for i in range(m):
            dti = int(dt_l[i])
            if fit_l[i]:
                fr_b = fit_raw[k_fit * 132 : (k_fit + 1) * 132]; k_fit += 1
            else:
                if v0_l is not None:
                    v0_row = v0_l[i]
                else:
                    v0_row = [max(-32000, min(32000, int(round((vq_l[i][j] - 0.5 * aq_l[i][j]) * (64000.0 / float(1 << 46)))))) for j in range(6)]
                fr_b = frame(PVT, (seq + i) & 0xFF, s52.pack(dti, *dp_l[i], *v0_row, *v1_l[i]))
            fl = len(fr_b)
            if want_raw: slab_ba.extend(fr_b)
            else: frames.append(fr_b)
            if spans is not None: spans.append((off, fl, 1, dti))
            off += fl
        res = bytes(slab_ba) if want_raw else frames
    if return_counts and return_spans: return res, counts, spans
    if return_spans: return res, spans
    return (res, counts) if return_counts else res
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
    brr_raw = r[6]
    d["usart1_brr"] = brr_raw & 0xFFFF
    d["cordic_ok"] = bool(brr_raw & 0x80000000) if (brr_raw & 0xC0000000) else None
    d["fmac_ok"] = bool(brr_raw & 0x20000000) if (brr_raw & 0xC0000000) else None
    d["iocomp_ready"] = bool(brr_raw & 0x10000000) if (brr_raw & 0xC0000000) else None
    d["mcu_temp_c"] = (int((brr_raw >> 20) & 0xFF) - 40) if ((brr_raw >> 20) & 0xFF) else None
    d["vdda_mv"] = (2750 + 50 * int((brr_raw >> 16) & 0x0F)) if ((brr_raw >> 16) & 0x0F) else None
    cr3_raw = r[8]
    d["usart1_cr3"] = cr3_raw & 0x3FFFFFFF
    d["mdma_ok"] = bool(cr3_raw & 0x40000000) if (cr3_raw & 0xC0000000) else None
    sup_raw = r[20]
    sup_cur_hz = sup_raw & 0xFFFF
    sup_max_hz = (sup_raw >> 16) & 0xFFFF
    d["supervisor_hz"] = sup_cur_hz or 1000
    sys_clk = float(r[19] or 550000000)
    sup_hz = float(sup_max_hz or sup_cur_hz or 1000)
    d["supervisor_max_hz"] = int(sup_max_hz) if sup_max_hz else int(sup_hz)
    dma_fill_pct = 100.0 * float(r[18]) / max(1.0, sys_clk * 0.000320)
    sup_pct = 100.0 * float(r[17]) / max(1.0, sys_clk / sup_hz)
    d["tick_ms"], d["system_core_clock_hz"], d["pfr1_valid"], d["pfr2_valid"], d["dma_qualified"], d["run_aborted"], d["run_clean_completion"] = r[14], r[19], p1, p2, (r[11] == 1 and r[12] == 1), (r[26] == 0xFFFFFFFF), (r[25] > 0 and r[26] == 1)
    d["dma_fill_cpu_pct"], d["supervisor_cpu_pct"], d["isr_cpu_pct"] = dma_fill_pct, sup_pct, min(100.0, dma_fill_pct + sup_pct)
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
_DEG2MRAD = 17.453292519943295
_DEG2RAD = 0.017453292519943295
def _norm_6f(seq_val, name="LQR"):
    if isinstance(seq_val, (int, float)):
        fv = float(seq_val)
        if not _isf(fv): raise ValueError(name)
        return (fv, fv, fv, fv, fv, fv)
    vals = tuple(float(x) for x in seq_val)
    if len(vals) != 6 or any(not _isf(x) for x in vals): raise ValueError(name)
    return vals
def lqr_config_payload(lqr_mode=None, comp_flags=LQR_COMP_ALL, gain_scale=1.0, axis_pprs=None, **kw):
    if lqr_mode is None:
        lqr_mode = kw.pop("mode", LQR_MODE_NOENC_MCU)
    else:
        kw.pop("mode", None)
    if axis_pprs is None:
        axis_pprs = kw.pop("motor_ppr", (4000, 4000, 4000, 4000, 4000, 4000))
    else:
        kw.pop("motor_ppr", None)
    if kw:
        raise TypeError(f"Unexpected keyword arguments: {tuple(kw)}")
    m = int(lqr_mode)
    cf = int(comp_flags) & 0xFF
    gs = float(gain_scale)
    if m not in (0, 1, 2) or not _isf(gs) or not (0.05 <= gs <= 4.0):
        raise ValueError("LQR_CONFIG")
    if isinstance(axis_pprs, (int, float)):
        pv = int(round(float(axis_pprs)))
        pprs = (pv, pv, pv, pv, pv, pv)
    else:
        if len(axis_pprs) != 6: raise ValueError("LQR_CONFIG axis_pprs")
        pprs = tuple(int(round(float(x))) for x in axis_pprs)
    if any(p < 0 or p > 65535 for p in pprs):
        raise ValueError("LQR_CONFIG axis_pprs")
    return _st("<BBf6H").pack(m, cf, gs, *pprs)
def pack_lqr_config(seq=0, lqr_mode=None, comp_flags=LQR_COMP_ALL, gain_scale=1.0, axis_pprs=None, **kw):
    return frame(CMD_LQR_CONFIG, int(seq) & 0xFF, lqr_config_payload(lqr_mode=lqr_mode, comp_flags=comp_flags, gain_scale=gain_scale, axis_pprs=axis_pprs, **kw))
def unpack_lqr_config(payload):
    mv = memoryview(payload)
    ln = len(mv)
    if ln == 26 and mv[0] == 0xA5 and mv[1] == 0x5A and mv[2] == CMD_LQR_CONFIG:
        mv = mv[6:24]; ln = 18
    if ln == 18:
        u = _st("<BBf6H").unpack(mv)
        m, cf, gs, pprs = int(u[0]), int(u[1]), float(u[2]), tuple(int(x) for x in u[3:9])
    elif ln == 6:
        m, cf, gs = _st("<BBf").unpack(mv)
        m, cf, gs, pprs = int(m), int(cf), float(gs), (4000, 4000, 4000, 4000, 4000, 4000)
    elif ln == 4:
        m, cf, q8 = _st("<BBH").unpack(mv)
        m, cf, gs, pprs = int(m), int(cf), float(q8) / 256.0, (4000, 4000, 4000, 4000, 4000, 4000)
    elif ln == 2:
        m, cf = int(mv[0]), int(mv[1]); gs = 1.0; pprs = (4000, 4000, 4000, 4000, 4000, 4000)
    else:
        raise ValueError("LQR_CONFIG length")
    return {
        "lqr_mode": m,
        "mode": m,
        "comp_flags": cf,
        "gain_scale": gs,
        "axis_pprs": pprs,
        "enable_mlp": bool(cf & LQR_COMP_MLP),
        "enable_torsion": bool(cf & LQR_COMP_TORSION),
        "enable_backlash": bool(cf & LQR_COMP_BACKLASH),
        "enable_preview": bool(cf & LQR_COMP_PREVIEW),
    }
parse_lqr_config = unpack_lqr_config
def pack_lqr_diag(seq=0):
    return frame(CMD_LQR_DIAG, int(seq) & 0xFF, b"")
def lqr_diag_payload(*, lqr_mode=LQR_MODE_NOENC_MCU, comp_flags=LQR_COMP_ALL, exec_us=0.0, lqr_exec_us_x10=None, tick_count=0, tau_cmd_nm=(0.0,)*6, tau_nn_nm=(0.0,)*6, q_tors_lead_deg=(0.0,)*6, q_bl_lead_deg=(0.0,)*6, cmd_step_hz=(0.0,)*6):
    ex10 = int(round(float(exec_us) * 10.0)) if lqr_exec_us_x10 is None else int(lqr_exec_us_x10)
    ex10 = 0 if ex10 < 0 else (65535 if ex10 > 65535 else ex10)
    tc = _norm_6f(tau_cmd_nm, "tau_cmd_nm")
    tn = _norm_6f(tau_nn_nm, "tau_nn_nm")
    qt = _norm_6f(q_tors_lead_deg, "q_tors_lead_deg")
    qb = _norm_6f(q_bl_lead_deg, "q_bl_lead_deg")
    hz = _norm_6f(cmd_step_hz, "cmd_step_hz")
    return _st("<BBHI6f6f6f6f6f").pack(int(lqr_mode) & 0xFF, int(comp_flags) & 0xFF, ex10, int(tick_count) & 0xFFFFFFFF, *tc, *tn, *qt, *qb, *hz)
def pack_resp_lqr_diag(seq=0, **kwargs):
    return frame(RESP_LQR_DIAG, int(seq) & 0xFF, lqr_diag_payload(**kwargs))
pack_lqr_diag_response = pack_resp_lqr_diag
def unpack_lqr_diag_from(buf, offset=0):
    mv = memoryview(buf)[offset:]
    if len(mv) >= 136 and mv[0] == 0xA5 and mv[1] == 0x5A and mv[2] == RESP_LQR_DIAG:
        crc_exp = _ch(mv[2:134], 0xFFFF)
        crc_got = mv[134] | (mv[135] << 8)
        if crc_exp != crc_got:
            raise ValueError("RESP_LQR_DIAG CRC mismatch")
        mv = mv[6:134]
    if len(mv) < 128:
        raise ValueError("RESP_LQR_DIAG requires 128-byte payload")
    u = _st("<BBHI6f6f6f6f6f").unpack_from(mv, 0)
    m = int(u[0])
    cf = int(u[1])
    ex10 = int(u[2])
    tcnt = int(u[3])
    tau_cmd = tuple(float(x) for x in u[4:10])
    tau_nn = tuple(float(x) for x in u[10:16])
    qt_deg = tuple(float(x) for x in u[16:22])
    qb_deg = tuple(float(x) for x in u[22:28])
    step_hz = tuple(float(x) for x in u[28:34])
    qt_mrad = tuple(x * _DEG2MRAD for x in qt_deg)
    qb_mrad = tuple(x * _DEG2MRAD for x in qb_deg)
    qt_rad = tuple(x * _DEG2RAD for x in qt_deg)
    qb_rad = tuple(x * _DEG2RAD for x in qb_deg)
    qtot_deg = tuple(a + b for a, b in zip(qt_deg, qb_deg))
    qtot_mrad = tuple(a + b for a, b in zip(qt_mrad, qb_mrad))
    return {
        "lqr_mode": m,
        "mode": m,
        "comp_flags": cf,
        "lqr_exec_us_x10": ex10,
        "lqr_exec_us": ex10 * 0.1,
        "exec_us": ex10 * 0.1,
        "tick_count": tcnt,
        "tau_cmd_nm": tau_cmd,
        "tau_nn_nm": tau_nn,
        "q_tors_lead_deg": qt_deg,
        "q_bl_lead_deg": qb_deg,
        "q_tors_lead_mrad": qt_mrad,
        "q_bl_lead_mrad": qb_mrad,
        "q_tors_lead_urad": tuple(x * 1000.0 for x in qt_mrad),
        "q_bl_lead_urad": tuple(x * 1000.0 for x in qb_mrad),
        "q_tors_lead_rad": qt_rad,
        "q_bl_lead_rad": qb_rad,
        "q_total_lead_deg": qtot_deg,
        "q_total_lead_mrad": qtot_mrad,
        "cmd_step_hz": step_hz,
        "enable_mlp": bool(cf & LQR_COMP_MLP),
        "enable_torsion": bool(cf & LQR_COMP_TORSION),
        "enable_backlash": bool(cf & LQR_COMP_BACKLASH),
        "enable_preview": bool(cf & LQR_COMP_PREVIEW),
    }
def unpack_lqr_diag(payload):
    return unpack_lqr_diag_from(payload, 0)
parse_lqr_diag = unpack_lqr_diag
'''
_EXT_DONE = False
def __getattr__(k):
    global _NC, _DK, _EXT_DONE
    if k in _FMTS:
        s = _st(_FMTS[k]); globals()[k] = s; return s
    if k in ("NACK_REASON_CODES", "NACK_REASON_MESSAGES"):
        if _NC is None: _NC = dict(enumerate("INVALID_FRAME_OR_PARAM STATE_NOT_PERMITTED_OR_PB14_LOCKED INVALID_INTERVAL_US QUEUE_FULL STEP_RATE_EXCEEDED UNKNOWN_COMMAND ACCEL_LIMIT_EXCEEDED DMA_ENGINE_FAULT UNCOMMISSIONED OUT_OF_ORDER".split(), 1))
        globals()[k] = _NC; return _NC
    if k == "_DIAG_KEYS":
        if _DK is None: _DK = tuple("uart_rx_total uart_rx_framing uart_rx_noise uart_rx_overrun decoder_bad last_rx_ms usart1_brr usart1_cr1 usart1_cr3 gpioa_afr1 rx_ring_tail_16 dma_route_result dma_engine_result pfr1_magic uptime_ms supervisor_irqs supervisor_cycles supervisor_max_cycles fill_max_cycles system_core_clock supervisor_hz pfr2_magic run_id run_first_accept_ms run_last_drain_ms run_accepted run_drains".split()); globals()[k] = _DK
        return _DK
    if not _EXT_DONE:
        _EXT_DONE = True; exec(_EXT_SRC, globals())
        if k in globals(): return globals()[k]
    raise AttributeError(k)
