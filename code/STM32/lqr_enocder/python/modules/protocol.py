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
GET_DISCONNECT_POSE = CMD_GET_DISCONNECT_POSE = ROBOT_GET_DISCONNECT_POSE = 0x2D
CLEAR_DISCONNECT_POSE = CMD_CLEAR_DISCONNECT_POSE = ROBOT_CLEAR_DISCONNECT_POSE = 0x2E
DISCONNECT_POSE = RESP_DISCONNECT_POSE = ROBOT_DISCONNECT_POSE = 0x95
DISCONNECT_POSE_PAYLOAD_SIZE = 49
CMD_LQR_CONFIG = LQR_CONFIG = ROBOT_LQR_CONFIG = 0x30
CMD_LQR_DIAG = LQR_DIAG = LQR_DIAG_REQ = ROBOT_LQR_DIAG = 0x31
RESP_LQR_DIAG = ROBOT_RESP_LQR_DIAG = 0xB1
CMD_VIB_CONFIG = VIB_CONFIG = ROBOT_VIB_CONFIG = 0x32
CMD_VIB_DIAG = VIB_DIAG = VIB_DIAG_REQ = ROBOT_VIB_DIAG = 0x33
RESP_VIB_DIAG = ROBOT_RESP_VIB_DIAG = 0xB3
LQR_CONFIG_PAYLOAD_SIZE, LQR_DIAG_PAYLOAD_SIZE = 18, 128
VIB_CONFIG_PAYLOAD_SIZE, VIB_DIAG_PAYLOAD_SIZE = 20, 56
LQR_MODE_OFF = LQR_MODE_BYPASS = 0
LQR_MODE_NOENC = LQR_MODE_NOENC_MCU = LQR_MODE_NO_ENCODER = 1
LQR_MODE_PC_PRECOMP = 2
LQR_MODE_LQR_ENC = 3
LQR_MODE_LQR_ENC_VIB = 4
LQR_FLAG_MLP = LQR_COMP_MLP = LQR_FLAG_ENABLE_MLP = 0x01
LQR_FLAG_TORSION = LQR_COMP_TORSION = LQR_FLAG_ENABLE_TORSION = 0x02
LQR_FLAG_BACKLASH = LQR_COMP_BACKLASH = LQR_FLAG_ENABLE_BACKLASH = 0x04
LQR_FLAG_PREVIEW = LQR_COMP_PREVIEW = LQR_FLAG_ENABLE_PREVIEW = 0x08
LQR_FLAG_ENC_FB = LQR_COMP_ENC_FB = LQR_FLAG_ENABLE_ENC_FB = 0x10
LQR_FLAG_NOTCH = LQR_COMP_NOTCH = LQR_FLAG_ENABLE_NOTCH = 0x20
LQR_FLAG_ZVD = LQR_COMP_ZVD = LQR_FLAG_ENABLE_ZVD = 0x40
LQR_FLAG_RES_GUARD = LQR_COMP_RES_GUARD = LQR_FLAG_ENABLE_RES_GUARD = 0x80
LQR_COMP_ALL = 0x0F
LQR_FLAGS_ALL = LQR_FLAGS_DEFAULT = 0xFF
VIB_MODE_OFF = 0
VIB_MODE_ZV = 1
VIB_MODE_ZVD = 2
VIB_MODE_EI = 3
VIB_MODE_2MODE = 4
VIB_MODE_NOTCH = 5
VIB_FLAG_NOTCH = VIB_FLAG_NOTCH_K123 = 0x01
VIB_FLAG_SHAPER = VIB_FLAG_SHAPER_ACTIVE = 0x02
VIB_FLAG_RES_GUARD = 0x04
VIB_FLAG_ADAPTIVE = VIB_FLAG_ADAPTIVE_POSE = 0x08
VIB_FLAGS_DEFAULT = 0x07
NACK_QUEUE_FULL, NACK_UNKNOWN_COMMAND, NACK_OUT_OF_ORDER = 4, 6, 10
PVT_BATCH_RECORD_SIZE, PVT_BATCH_MAX_SEGS, PVT_Q46_PAYLOAD_SIZE = 40, 3, 124
PVT_VEL_SCALE, PVT_SLOT_US = 0.16, 2.5
DEFAULT_BAUD = DEFAULT_BAUDRATE = 460800
SUPPORTED_BAUDS = (460800, 921600, 2000000)
ALL_DRIVERS_MASK = 0x3F
LINK_TEXT_CONNECTED, LINK_TEXT_DISCONNECTED = "CÓ", "CHƯA"
STATUS_FLAG_ON, STATUS_FLAG_HOMED, STATUS_FLAG_ENC_OVERRANGE, STATUS_FLAG_MOVING = 0x01, 0x02, 0x04, 0x08
STATUS_FLAG_UNCOMMISSIONED, STATUS_FLAG_BENCH, STATUS_FLAG_PAUSED, STATUS_FLAG_PAUSING = 0x10, 0x20, 0x40, 0x80
MIN_PAUSE_APP_VERSION, SUPERVISOR_TIMEOUT_MS, QUEUE_CAP, FIRMWARE_VERSION = 29, 200.0, 64, 10
FAULT_ESTOP_BIT = 0x40
PFR1_MAGIC, PFR2_MAGIC = 0x31524650, 0x32524650
HEADER, _CRC_STRUCT = _S("<BBH"), _S("<H")
_VALID_FRAME_LENS = (None, (0,), (1,), (0, 24), (16, 28), (0,), (56, 57), (0,), (0, 1), (0,), (120,), (1,), (0,), (2,), (1,), (0, 24), (0,), (0,), (1,), (1,))
_HEADER_STRUCT = HEADER
_FMTS = {"HOME_STRUCT": "<6i", "PAUSE_CAPS_STRUCT": "<6I", "_BYTE_STRUCT": "<B", "MOVE_STRUCT": "<I6i", "PVT_STRUCT": "<I6i6h6h", "PVT_BATCH_STRUCT": "<HH6h6h6h", "PVT_Q46_STRUCT": "<HH6h6h6I6h6I6h6i", "SET_BAUD_STRUCT": "<I", "FEED_OVERRIDE_STRUCT": "<H", "APP_VERSION_STRUCT": "<H", "STATUS_STRUCT": "<IBB6i6iHB", "LEGACY_STATUS_STRUCT": "<IBB6i6iH", "RX_DIAG_STRUCT": "<10I16s16I", "DISCONNECT_POSE_STRUCT": "<B6i6i", "LQR_CONFIG_STRUCT": "<BBf6H", "LQR_DIAG_STRUCT": "<BBHI6f6f6f6f6f", "VIB_CONFIG_STRUCT": "<BBH4f", "VIB_DIAG_STRUCT": "<BBHI6f6f"}
_EXT_VALID_FRAME_LENS = {0x26: (52,), 0x27: (4,), 0x28: (2,), 0x29: (40, 80, 120), 0x2A: (124,), 0x2B: (0, 1, 2), 0x2D: (0,), 0x2E: (0,), 0x30: (18,), 0x31: (0,), 0x32: (20,), 0x33: (0,), 0x95: (49,), 0xB1: (128,), 0xB3: (56,)}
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
                v_lens = _VALID_FRAME_LENS[kind] if kind < 20 else _EXT_VALID_FRAME_LENS.get(kind)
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

STM32_USB_VID = 0x0483
STM32_USB_PIDS = (0x374B, 0x374E, 0x374F, 0x3752, 0x3753, 0x3754, 0x5740)

def parse_baudrate(raw_baud=DEFAULT_BAUD, *, default=DEFAULT_BAUD):
    if raw_baud is None:
        return int(default)
    if isinstance(raw_baud, bool):
        raise ValueError("Tốc độ baud không hợp lệ")
    s = str(raw_baud).strip() if isinstance(raw_baud, str) else raw_baud
    if s == "":
        raise ValueError("Tốc độ baud không được để trống")
    b = int(s)
    if b <= 0:
        raise ValueError(f"Tốc độ baud phải là số nguyên dương (nhận {raw_baud!r})")
    return b

def scan_com_ports(*, include_details=False, comports_fn=None):
    if comports_fn is None:
        from serial.tools import list_ports as _lp
        comports_fn = _lp.comports
    com_list = list(comports_fn())
    ports = []
    details = []
    descriptions = {}
    preferred = None
    best_score = -1
    for p in com_list:
        pd = p.__dict__ if hasattr(p, "__dict__") else None
        if pd is not None:
            dev = str(pd.get("device", p))
            vid = pd.get("vid")
            pid = pd.get("pid")
            desc = pd.get("description") or ""
        else:
            dev = str(getattr(p, "device", p))
            vid = getattr(p, "vid", None)
            pid = getattr(p, "pid", None)
            desc = getattr(p, "description", "") or ""
        ports.append(dev)
        descriptions[dev] = desc
        dl = desc.lower()
        score = 0
        if vid == STM32_USB_VID:
            score = 100 if pid in STM32_USB_PIDS else 80
        elif "stm32" in dl or "stlink" in dl or "st-link" in dl or "virtual com" in dl:
            score = 70
        elif "cp210" in dl or "ch340" in dl or "ftdi" in dl or "uart" in dl or "serial" in dl:
            score = 50
        elif desc and desc != "n/a":
            score = 10
        if score > best_score:
            best_score = score
            preferred = dev
        details.append(f"{dev} ({desc})" if (desc and desc != dev and desc != "n/a") else dev)
    if include_details:
        return {"ports": ports, "preferred": preferred, "details": details, "descriptions": descriptions}
    return ports

def pick_preferred_com_port(ports_or_info=None, *, current=None, comports_fn=None):
    info = scan_com_ports(include_details=True, comports_fn=comports_fn) if ports_or_info is None else (
        ports_or_info if isinstance(ports_or_info, dict) else {"ports": list(ports_or_info), "preferred": None}
    )
    ports = list(info.get("ports") or ())
    cur = str(current or "").strip()
    if cur and cur in ports:
        return cur
    pref = info.get("preferred")
    if pref and pref in ports:
        return str(pref)
    return str(ports[0]) if ports else ""

def is_serial_port_open(port):
    if port is None:
        return False
    pd = port.__dict__ if hasattr(port, "__dict__") else None
    return bool(pd.get("is_open", getattr(port, "is_open", False)) if pd is not None else getattr(port, "is_open", False))

def format_link_state_text(connected):
    return LINK_TEXT_CONNECTED if bool(connected) else LINK_TEXT_DISCONNECTED

def check_link_alive(*, port_open, now=None, last_rx_at=0.0, last_ping_ack=0.0, timeout_s=2.0, require_rx=False):
    if not port_open:
        return False
    t_last = max(float(last_rx_at or 0.0), float(last_ping_ack or 0.0))
    if t_last <= 0.0:
        return not bool(require_rx)
    if timeout_s is None or float(timeout_s) <= 0.0:
        return True
    if now is None:
        import time as _tm
        now = _tm.monotonic()
    return (float(now) - t_last) <= float(timeout_s)

def pack_ping(seq=0):
    return frame(PING, int(seq) & 0xFF, b"")

def pack_app_version_query(seq=0):
    return frame(APP_VERSION_QUERY, int(seq) & 0xFF, b"")

def pack_stop(seq=0):
    return frame(STOP, int(seq) & 0xFF, b"")

def arm_payload(enabled=True):
    return bytes((1,)) if bool(enabled) else bytes((0,))
on_payload = arm_payload

def pack_arm(enabled=True, seq=0):
    return frame(ARM, int(seq) & 0xFF, arm_payload(enabled))
pack_on = pack_arm

def brake_payload(release=False):
    return bytes((1,)) if bool(release) else bytes((0,))

def pack_brake(release=False, seq=0):
    return frame(BRAKE, int(seq) & 0xFF, brake_payload(release))

def driver_states_to_mask(states):
    if isinstance(states, int) and not isinstance(states, bool):
        if not (0 <= states <= ALL_DRIVERS_MASK):
            raise ValueError(f"driver_mask phải nằm trong 0..0x3F (nhận {states!r})")
        return int(states)
    seq_st = tuple(states)
    if len(seq_st) != 6:
        raise ValueError(f"Cần đủ 6 trạng thái EN1..EN6 (nhận {len(seq_st)})")
    mask = 0
    for i, st in enumerate(seq_st):
        if bool(st):
            mask |= (1 << i)
    return mask

def driver_mask_to_states(mask):
    m = int(mask) & ALL_DRIVERS_MASK
    return tuple(bool((m >> i) & 1) for i in range(6))

def toggle_driver_mask_bit(current_mask, axis_idx, enabled=None):
    idx = int(axis_idx)
    if not (0 <= idx < 6):
        raise ValueError(f"axis_idx phải nằm trong 0..5 cho EN1..EN6 (nhận {axis_idx!r})")
    m = driver_states_to_mask(current_mask)
    bit = 1 << idx
    if enabled is None:
        return (m ^ bit) & ALL_DRIVERS_MASK
    return ((m | bit) if bool(enabled) else (m & ~bit)) & ALL_DRIVERS_MASK

def enable_payload(driver_mask=ALL_DRIVERS_MASK):
    return bytes((driver_states_to_mask(driver_mask),))

def pack_enable(driver_mask=ALL_DRIVERS_MASK, seq=0):
    return frame(ENABLE, int(seq) & 0xFF, enable_payload(driver_mask))

def pack_enable_axis(axis_idx, enabled=None, current_mask=0, *, seq=0):
    new_mask = toggle_driver_mask_bit(current_mask, axis_idx, enabled=enabled)
    return pack_enable(new_mask, seq=seq), new_mask

def bypass_payload(enabled=True):
    return bytes((1,)) if bool(enabled) else bytes((0,))

def pack_bypass(enabled=True, seq=0):
    return frame(BYPASS, int(seq) & 0xFF, bypass_payload(enabled))

def decode_axis_alarms(status_or_faults, *, bypassed=None):
    if isinstance(status_or_faults, (bytes, bytearray, memoryview)):
        st = parse_status(status_or_faults)
        raw_flt = int(st.get("faults", 0))
        eff_byp = bool(st.get("alarm_bypassed", False)) if bypassed is None else bool(bypassed)
    elif isinstance(status_or_faults, dict):
        if "faults" in status_or_faults:
            raw_flt = int(status_or_faults["faults"])
        else:
            raw_flt = int(status_or_faults.get("alarm_mask", 0)) & 0x3F
            if status_or_faults.get("estop_tripped"):
                raw_flt |= FAULT_ESTOP_BIT
        eff_byp = bool(status_or_faults.get("alarm_bypassed", False)) if bypassed is None else bool(bypassed)
    else:
        raw_flt = int(status_or_faults or 0) & 0xFF
        eff_byp = bool(bypassed) if bypassed is not None else False
    mask6 = raw_flt & 0x3F
    raw_6 = tuple(bool((mask6 >> i) & 1) for i in range(6))
    eff_6 = (False, False, False, False, False, False) if eff_byp else raw_6
    axes = tuple(i + 1 for i in range(6) if raw_6[i])
    labels = tuple(f"K{i}" for i in axes)
    estop = bool(raw_flt & FAULT_ESTOP_BIT)
    blocking = bool((raw_flt & ~0x3F) if eff_byp else raw_flt)
    return {
        "faults": raw_flt,
        "alarm_mask": mask6,
        "joint_alarms": raw_6,
        "effective_alarms": eff_6,
        "alarmed_axes": axes,
        "alarm_labels": labels,
        "estop_tripped": estop,
        "bypassed": eff_byp,
        "has_blocking_fault": blocking,
    }

def unpack_joint_alarms(status_or_faults):
    return decode_axis_alarms(status_or_faults)["joint_alarms"]

def _resolve_joint_limits_and_scales(scales=None, *, ppr=None, k6_ppr=None):
    from . import thong_so_robot as _tsr
    q_min = tuple(float(x) for x in _tsr.Q_MIN_DO)
    q_max = tuple(float(x) for x in _tsr.Q_MAX_DO)
    if scales is not None:
        sc = tuple(float(x) for x in scales)
        if len(sc) != 6 or any((not _isf(v) or v <= 0.0) for v in sc):
            raise ValueError("scales phải gồm 6 hệ số steps/deg dương hữu hạn")
    else:
        eff_ppr = ppr
        if k6_ppr is not None:
            base_ppr = float(_tsr.MOTOR_PULSES_PER_REV if ppr is None else ppr)
            eff_ppr = (base_ppr, base_ppr, base_ppr, base_ppr, base_ppr, float(k6_ppr))
        sc = tuple(float(x) for x in _tsr.step_scales(eff_ppr))
    return q_min, q_max, sc, _tsr

def validate_joint_angles_deg(angles_deg, *, check_limits=True):
    try:
        raw_seq = list(angles_deg)
    except TypeError as exc:
        raise ValueError("Danh sách góc phải gồm đủ 6 khớp K1..K6") from exc
    if len(raw_seq) != 6:
        raise ValueError(f"Cần đủ 6 góc khớp K1..K6 (nhận {len(raw_seq)})")
    q_min, q_max, _, _ = _resolve_joint_limits_and_scales()
    out = []
    for i, rv in enumerate(raw_seq):
        if isinstance(rv, bool):
            raise ValueError(f"Góc trục K{i + 1} không hợp lệ ({rv!r})")
        if isinstance(rv, str):
            s = rv.strip().replace(",", ".")
            if not s:
                raise ValueError(f"Ô góc trục K{i + 1} đang để trống")
            try:
                vf = float(s)
            except ValueError as exc:
                raise ValueError(f"Góc trục K{i + 1} không phải số hợp lệ ({rv!r})") from exc
        else:
            try:
                vf = float(rv)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"Góc trục K{i + 1} không hợp lệ ({rv!r})") from exc
        if not _isf(vf):
            raise ValueError(f"Góc trục K{i + 1} không hữu hạn ({rv!r})")
        if check_limits and not (q_min[i] <= vf <= q_max[i]):
            raise ValueError(f"Góc trục K{i + 1} = {vf:.4f}° vượt giới hạn khớp [{q_min[i]:g}°, {q_max[i]:g}°]")
        out.append(vf)
    return tuple(out)

def angles_to_origin_steps(angles_deg, scales=None, *, ppr=None, k6_ppr=None, validate_limits=True):
    q_cur = validate_joint_angles_deg(angles_deg, check_limits=validate_limits)
    _, _, sc, _ = _resolve_joint_limits_and_scales(scales, ppr=ppr, k6_ppr=k6_ppr)
    steps = tuple(int(round(q_cur[i] * sc[i])) for i in range(6))
    return q_cur, steps

def steps_to_angles_deg(steps_6, scales=None, *, ppr=None, k6_ppr=None):
    seq_s = tuple(steps_6)
    if len(seq_s) != 6:
        raise ValueError("Cần đủ 6 giá trị bước khớp K1..K6")
    _, _, sc, _ = _resolve_joint_limits_and_scales(scales, ppr=ppr, k6_ppr=k6_ppr)
    return tuple(float(seq_s[i]) / sc[i] for i in range(6))

def pack_home_angles(angles_deg, *, seq=0, scales=None, ppr=None, k6_ppr=None, validate_limits=True):
    q_cur, origin_steps = angles_to_origin_steps(
        angles_deg, scales=scales, ppr=ppr, k6_ppr=k6_ppr, validate_limits=validate_limits
    )
    return pack_home(seq=int(seq) & 0xFF, origin_steps=origin_steps), origin_steps, q_cur

def step_jog_angles(current_angles_deg, axis_idx, direction, step_deg=1.0, *, clamp_limits=True):
    idx = int(axis_idx)
    if not (0 <= idx < 6):
        raise ValueError(f"axis_idx phải nằm trong 0..5 cho K1..K6 (nhận {axis_idx!r})")
    q_cur = list(validate_joint_angles_deg(current_angles_deg, check_limits=False))
    if isinstance(direction, str):
        d_str = direction.strip()
        if d_str in ("-", "-1", "dec", "down"):
            sgn = -1.0
        elif d_str in ("+", "+1", "1", "inc", "up"):
            sgn = 1.0
        else:
            raise ValueError(f"Hướng jog không hợp lệ ({direction!r})")
    else:
        dv = float(direction)
        if not _isf(dv) or dv == 0.0:
            raise ValueError(f"Hướng jog phải khác 0 (nhận {direction!r})")
        sgn = 1.0 if dv > 0.0 else -1.0
    st = float(str(step_deg).strip().replace(",", ".")) if isinstance(step_deg, str) else float(step_deg)
    if isinstance(step_deg, bool) or not _isf(st) or st <= 0.0:
        raise ValueError(f"Bước jog phải là số dương hữu hạn (nhận {step_deg!r})")
    q_min, q_max, _, _ = _resolve_joint_limits_and_scales()
    nv = q_cur[idx] + sgn * st
    if clamp_limits:
        nv = max(q_min[idx], min(q_max[idx], nv))
    q_cur[idx] = nv
    return validate_joint_angles_deg(q_cur, check_limits=clamp_limits)

def rps_limits_to_joint_and_motor(v_rps, a_rps2, *, motor_ppr=None, use_pvt=False):
    _, _, _, _tsr = _resolve_joint_limits_and_scales(ppr=motor_ppr)
    pprs = _tsr.normalize_motor_ppr(_tsr.MOTOR_PULSES_PER_REV if motor_ppr is None else motor_ppr)
    ratios = tuple(float(x) for x in _tsr.GEAR_RATIOS)
    v_seq = (float(v_rps),) * 6 if isinstance(v_rps, (int, float)) and not isinstance(v_rps, bool) else tuple(
        float(str(x).strip().replace(",", ".")) if isinstance(x, str) else float(x) for x in v_rps
    )
    a_seq = (float(a_rps2),) * 6 if isinstance(a_rps2, (int, float)) and not isinstance(a_rps2, bool) else tuple(
        float(str(x).strip().replace(",", ".")) if isinstance(x, str) else float(x) for x in a_rps2
    )
    if len(v_seq) != 6 or len(a_seq) != 6:
        raise ValueError("Giới hạn v/s và v/s² phải đủ 6 trục K1..K6")
    vmax_deg = []
    amax_deg = []
    rate_steps = []
    accel_steps = []
    for i in range(6):
        vr, ar = v_seq[i], a_seq[i]
        if not (_isf(vr) and vr > 0.0 and _isf(ar) and ar > 0.0):
            raise ValueError(f"Giới hạn v/s, v/s² trục K{i + 1} phải là số dương hữu hạn")
        cap_hz = (200000.0 if i < 3 else 50000.0) if use_pvt else 50000.0
        cap_acc = 200000.0 if use_pvt else 20000.0
        vmax_deg.append(min(360.0, max(1e-3, vr * 360.0 / ratios[i])))
        amax_deg.append(min(1000.0, max(1e-3, ar * 360.0 / ratios[i])))
        rate_steps.append(min(cap_hz, max(1.0, vr * float(pprs[i]))))
        accel_steps.append(min(cap_acc, max(1.0, ar * float(pprs[i]))))
    return {
        "vmax_deg_s": tuple(vmax_deg),
        "amax_deg_s2": tuple(amax_deg),
        "motor_rate_steps": tuple(rate_steps),
        "motor_accel_steps": tuple(accel_steps),
        "axis_pprs": tuple(float(x) for x in pprs),
    }

def plan_and_pack_manual_move(
    current_deg,
    target_deg,
    *,
    v_rps=None,
    a_rps2=None,
    vmax_deg_s=None,
    amax_deg_s2=None,
    scales=None,
    motor_ppr=None,
    start_seq=0,
    use_pvt=False,
):
    from . import manual as _man
    q_start = validate_joint_angles_deg(current_deg, check_limits=True)
    q_end = validate_joint_angles_deg(target_deg, check_limits=True)
    _, _, sc, _tsr = _resolve_joint_limits_and_scales(scales, ppr=motor_ppr)
    pprs = _tsr.normalize_motor_ppr(_tsr.MOTOR_PULSES_PER_REV if motor_ppr is None else motor_ppr)
    ppr_arg = float(pprs[0]) if len(set(pprs)) == 1 else tuple(float(x) for x in pprs)
    if v_rps is not None and a_rps2 is not None:
        lim = rps_limits_to_joint_and_motor(v_rps, a_rps2, motor_ppr=ppr_arg, use_pvt=use_pvt)
        vm = lim["vmax_deg_s"]
        am = lim["amax_deg_s2"]
        mr = lim["motor_rate_steps"]
        ma = lim["motor_accel_steps"]
    else:
        vm = tuple(float(x) for x in (vmax_deg_s if vmax_deg_s is not None else (30.0, 30.0, 30.0, 45.0, 45.0, 60.0)))
        am = tuple(float(x) for x in (amax_deg_s2 if amax_deg_s2 is not None else (120.0, 120.0, 120.0, 180.0, 180.0, 240.0)))
        mr = (200000.0, 200000.0, 200000.0, 50000.0, 50000.0, 50000.0) if use_pvt else (50000.0,) * 6
        ma = (200000.0,) * 6 if use_pvt else (20000.0,) * 6
    target_steps = tuple(int(round(q_end[i] * sc[i])) for i in range(6))
    start_steps = tuple(int(round(q_start[i] * sc[i])) for i in range(6))
    if target_steps == start_steps:
        return {
            "points": [(0.0, *q_end)],
            "segments": [],
            "frames": [],
            "cmd_kind": PVT_Q46 if use_pvt else MOVE,
            "target_deg": q_end,
            "target_steps": target_steps,
            "duration_s": 0.0,
        }
    if use_pvt and hasattr(_man, "plan_manual_pvt"):
        pts, pvt_segs = _man.plan_manual_pvt(
            q_start,
            q_end,
            sc,
            vm,
            am,
            motor_rate_steps=mr,
            motor_accel_steps=ma,
            motor_ppr=ppr_arg,
            dt_s=0.010,
            allow_above_hardware=True,
            enable_zvd=False,
            adaptive_coalesce=False,
        )
        frames = pack_pvt_q46_frames(pvt_segs, start_seq=int(start_seq) & 0xFF, as_bytes=False)
        segs_out = list(pvt_segs)
        cmd_k = PVT_Q46
    else:
        pts, mv_segs = _man.plan_manual(
            q_start,
            q_end,
            sc,
            vm,
            am,
            motor_rate_steps=tuple(min(float(r), 50000.0) for r in mr),
            motor_accel_steps=tuple(min(float(a), 20000.0) for a in ma),
            motor_ppr=ppr_arg,
            allow_above_hardware=False,
            fine_pvt_grid=False,
        )
        frames = pack_move_frames_batch(mv_segs, start_seq=int(start_seq) & 0xFF, as_bytes=False)
        segs_out = list(mv_segs)
        cmd_k = MOVE
    dur = float(pts[-1][0]) if pts else 0.0
    return {
        "points": pts,
        "segments": segs_out,
        "frames": frames,
        "cmd_kind": cmd_k,
        "target_deg": q_end,
        "target_steps": target_steps,
        "duration_s": dur,
    }

class CompactSerialLink:
    """Thread-safe non-blocking serial link for realtime_gon.py using identical STM32 wire protocol."""

    def __init__(
        self,
        serial_factory=None,
        *,
        default_baud=DEFAULT_BAUD,
        ping_interval_s=0.1,
        heartbeat_timeout_s=None,
    ):
        import queue as _q_mod
        import threading as _th_mod

        self._serial_factory = serial_factory
        self.default_baud = int(default_baud)
        self.active_baud = int(default_baud)
        self.port_name = ""
        self.port = None
        self.lock = _th_mod.RLock()
        self.events = _q_mod.Queue(maxsize=4096)
        self.seq = 0
        self.generation = 0
        self._running = False
        self._reader_thread = None
        self._decoder = Decoder()
        self.ping_interval_s = float(ping_interval_s)
        self.heartbeat_timeout_s = None if heartbeat_timeout_s is None else float(heartbeat_timeout_s)
        self.opened_at = 0.0
        self.last_rx_at = 0.0
        self.last_status_at = 0.0
        self.last_ping_ack = 0.0
        self.last_heartbeat_tx = 0.0
        self.two_way_verified = False
        self.app_version = None
        self.firmware_version = None
        self.last_status = None
        self.driver_mask = 0
        self.on_enabled = False
        self.brake_released = False
        self.alarm_bypassed = False
        self.last_disconnect_reason = None
        self._stream_frames = []
        self._stream_idx = 0
        self._stream_unacked = set()
        self._stream_mcu_queued = 0

    @property
    def is_open(self):
        return bool(self._running and is_serial_port_open(self.port))

    @property
    def is_connected(self):
        if not self.is_open:
            return False
        if self.heartbeat_timeout_s is not None and self.heartbeat_timeout_s > 0.0 and self.last_rx_at > 0.0:
            import time as _tm
            if (_tm.monotonic() - self.last_rx_at) > self.heartbeat_timeout_s:
                return False
        return True

    @property
    def status_text(self):
        return format_link_state_text(self.is_connected)

    def _open_port_instance(self, name, baud_int):
        if self._serial_factory is not None:
            return self._serial_factory(name, baud_int)
        import serial as _ser_mod
        ser_cls = _ser_mod.Serial
        if getattr(ser_cls, "__module__", "").startswith("serial"):
            p = ser_cls(None, baud_int, timeout=0.005, write_timeout=0.25, rtscts=False, dsrdtr=False)
            p.port = name
            try:
                p.dtr = False
                p.rts = False
            except Exception:
                pass
            p.open()
            return p
        return ser_cls(name, baud_int, timeout=0.005, write_timeout=0.25)

    def connect(self, port_name, baud=DEFAULT_BAUD):
        import threading as _th_mod
        import time as _tm

        name = str(port_name or "").strip()
        if not name:
            raise ValueError("Chưa chọn cổng COM để kết nối")
        baud_int = parse_baudrate(baud, default=self.default_baud)
        self.disconnect()
        try:
            port = self._open_port_instance(name, baud_int)
        except Exception as exc_open:
            fb_chain = (921600, 460800) if baud_int >= 2000000 else ((460800,) if baud_int > 460800 else ())
            port = None
            for fb in fb_chain:
                try:
                    port = self._open_port_instance(name, fb)
                    baud_int = fb
                    break
                except Exception:
                    continue
            if port is None:
                raise exc_open
        for fn_name in ("reset_input_buffer", "reset_output_buffer"):
            fn = getattr(port, fn_name, None)
            if callable(fn):
                try:
                    fn()
                except Exception:
                    pass
        now = _tm.monotonic()
        with self.lock:
            self._decoder.reconnect_reset()
            self.port = port
            self.port_name = name
            self.active_baud = baud_int
            self._running = True
            self.opened_at = now
            self.last_rx_at = 0.0
            self.last_status_at = 0.0
            self.last_ping_ack = 0.0
            self.last_heartbeat_tx = now
            self.two_way_verified = False
            self.app_version = None
            self.firmware_version = None
            self.last_status = None
            self.driver_mask = 0
            self.on_enabled = False
            self.brake_released = False
            self.alarm_bypassed = False
            self.last_disconnect_reason = None
            self._stream_frames = []
            self._stream_idx = 0
            self._stream_unacked.clear()
            self._stream_mcu_queued = 0
            gen = self.generation
        while not self.events.empty():
            try:
                self.events.get_nowait()
            except Exception:
                break
        t = _th_mod.Thread(target=self._reader_loop, args=(port, gen), daemon=True)
        self._reader_thread = t
        t.start()
        try:
            q_seq = self.send(APP_VERSION_QUERY)
            self.send(PING)
            return q_seq
        except Exception:
            self.disconnect()
            raise

    open = connect

    def disconnect(self, reason="Disconnected"):
        import threading as _th_mod

        with self.lock:
            self.generation += 1
            self._running = False
            port = self.port
            self.port = None
            self._stream_frames = []
            self._stream_idx = 0
            self._stream_unacked.clear()
            self._stream_mcu_queued = 0
            self.on_enabled = False
            self.brake_released = False
            self.driver_mask = 0
            self.alarm_bypassed = False
            self.last_disconnect_reason = str(reason) if reason else "Disconnected"
        if port is not None:
            try:
                port.close()
            except Exception:
                pass
        t = self._reader_thread
        self._reader_thread = None
        if t is not None and t is not _th_mod.current_thread():
            try:
                if t.is_alive():
                    t.join(timeout=0.05)
            except Exception:
                pass
        self._decoder.reconnect_reset()

    close = disconnect

    def cancel_stream(self):
        with self.lock:
            self._stream_frames = []
            self._stream_idx = 0
            self._stream_unacked.clear()

    def _alloc_seq_locked(self):
        for _ in range(256):
            self.seq = (self.seq + 1) & 0xFF
            if self.seq not in self._stream_unacked:
                return self.seq
        self.seq = (self.seq + 1) & 0xFF
        return self.seq

    def _mark_lost_locked(self, port, gen, reason):
        import time as _tm

        if gen != self.generation:
            return
        self._running = False
        self._stream_frames = []
        self._stream_idx = 0
        self._stream_unacked.clear()
        self.on_enabled = False
        self.brake_released = False
        self.driver_mask = 0
        self.alarm_bypassed = False
        self.last_disconnect_reason = str(reason or "Lost connection")
        if self.port is port:
            self.port = None
            if port is not None:
                try:
                    port.close()
                except Exception:
                    pass
        ev = ("disconnect", self.last_disconnect_reason, _tm.monotonic())
        try:
            self.events.put_nowait(ev)
        except Exception:
            try:
                self.events.get_nowait()
                self.events.put_nowait(ev)
            except Exception:
                pass

    def send_frame(self, raw_frame):
        with self.lock:
            port = self.port
            if not self._running or not is_serial_port_open(port):
                raise ConnectionError("Chưa kết nối STM32 (cổng COM đang đóng)")
            gen = self.generation
            data = bytes(raw_frame)
            try:
                written = port.write(data)
            except Exception as exc:
                self._mark_lost_locked(port, gen, str(exc))
                raise ConnectionError(f"Mất kết nối COM khi truyền dữ liệu: {exc}") from exc
            if written is not None and int(written) != len(data):
                self._mark_lost_locked(port, gen, "Ghi thiếu byte ra cổng COM")
                raise ConnectionError("Cổng serial chỉ gửi được một phần gói lệnh")
            return int(data[3]) if len(data) >= 4 else 0

    def send(self, kind, payload=b"", *, seq=None):
        with self.lock:
            port = self.port
            if not self._running or not is_serial_port_open(port):
                raise ConnectionError("Chưa kết nối STM32 (cổng COM đang đóng)")
            sq = (int(seq) & 0xFF) if seq is not None else self._alloc_seq_locked()
            raw = frame(int(kind) & 0xFF, sq, payload)
            self.send_frame(raw)
            return sq

    def try_send(self, kind, payload=b"", *, seq=None):
        if not self.is_open:
            return None
        try:
            return self.send(kind, payload, seq=seq)
        except ConnectionError:
            return None

    def send_on(self, enabled=True):
        return self.send(ARM, arm_payload(enabled))

    def send_stop(self):
        self.cancel_stream()
        return self.send(STOP, b"")

    def send_brake(self, release=False):
        if not release:
            self.cancel_stream()
        return self.send(BRAKE, brake_payload(release))

    def send_driver_mask(self, driver_mask=ALL_DRIVERS_MASK):
        m = driver_states_to_mask(driver_mask)
        return self.send(ENABLE, bytes((m,)))

    def send_all_drivers(self, enabled=True):
        return self.send_driver_mask(ALL_DRIVERS_MASK if enabled else 0)

    def send_driver_axis(self, axis_idx, enabled=None, current_mask=None):
        base_m = self.driver_mask if current_mask is None else driver_states_to_mask(current_mask)
        new_m = toggle_driver_mask_bit(base_m, axis_idx, enabled=enabled)
        sq = self.send(ENABLE, bytes((new_m,)))
        return sq, new_m

    def send_bypass(self, enabled=True):
        return self.send(BYPASS, bypass_payload(enabled))

    def send_home(self, origin_steps=None):
        return self.send(HOME, home_payload(origin_steps))

    def send_home_angles(self, angles_deg, scales=None, *, ppr=None, k6_ppr=None, validate_limits=True):
        q_cur, origin_steps = angles_to_origin_steps(
            angles_deg, scales=scales, ppr=ppr, k6_ppr=k6_ppr, validate_limits=validate_limits
        )
        sq = self.send(HOME, home_payload(origin_steps))
        return sq, origin_steps, q_cur

    def start_move_stream(self, segments_or_frames, *, cmd_kind=MOVE):
        with self.lock:
            if not self.is_open:
                raise ConnectionError("Chưa kết nối STM32 (cổng COM đang đóng)")
            items = list(segments_or_frames)
            if not items:
                self._stream_frames = []
                self._stream_idx = 0
                self._stream_unacked.clear()
                return 0
            if isinstance(items[0], (bytes, bytearray, memoryview)):
                frames = [bytes(x) for x in items]
            elif int(cmd_kind) == PVT_Q46:
                start_sq = (self.seq + 1) & 0xFF
                frames = pack_pvt_q46_frames(items, start_seq=start_sq, as_bytes=False)
            elif int(cmd_kind) == PVT:
                start_sq = (self.seq + 1) & 0xFF
                frames = pack_pvt_frames_batch(items, start_seq=start_sq, as_bytes=False)
            else:
                start_sq = (self.seq + 1) & 0xFF
                frames = pack_move_frames_batch(items, start_seq=start_sq, as_bytes=False)
            self._stream_frames = frames
            self._stream_idx = 0
            self._stream_unacked.clear()
        self.service_stream()
        return len(frames)

    def service_stream(self):
        with self.lock:
            if not self.is_open or not self._stream_frames:
                return 0
            rem = len(self._stream_frames) - self._stream_idx
            if rem <= 0:
                self._stream_frames = []
                self._stream_idx = 0
                return 0
            batch = compute_lookahead_queue_pacing_batch(
                self._stream_mcu_queued,
                len(self._stream_unacked),
                rem,
                queue_cap=QUEUE_CAP,
                low_watermark=6,
                high_watermark=14,
                max_batch=8,
            )
            sent = 0
            for _ in range(batch):
                fr = bytearray(self._stream_frames[self._stream_idx])
                sq = self._alloc_seq_locked()
                fr[3] = sq
                c = _ch(memoryview(fr)[2 : len(fr) - 2], 0xFFFF)
                fr[-2] = c & 0xFF
                fr[-1] = (c >> 8) & 0xFF
                raw_b = bytes(fr)
                self.send_frame(raw_b)
                self._stream_unacked.add(sq)
                self._stream_idx += 1
                sent += 1
            if self._stream_idx >= len(self._stream_frames):
                self._stream_frames = []
                self._stream_idx = 0
            return sent

    def run_manual_joints(
        self,
        current_deg,
        target_deg,
        *,
        v_rps=None,
        a_rps2=None,
        vmax_deg_s=None,
        amax_deg_s2=None,
        scales=None,
        motor_ppr=None,
        use_pvt=False,
    ):
        if not self.is_open:
            raise ConnectionError("Chưa kết nối STM32 (cổng COM đang đóng)")
        plan = plan_and_pack_manual_move(
            current_deg,
            target_deg,
            v_rps=v_rps,
            a_rps2=a_rps2,
            vmax_deg_s=vmax_deg_s,
            amax_deg_s2=amax_deg_s2,
            scales=scales,
            motor_ppr=motor_ppr,
            start_seq=(self.seq + 1) & 0xFF,
            use_pvt=use_pvt,
        )
        if plan["frames"]:
            self.start_move_stream(plan["frames"], cmd_kind=plan["cmd_kind"])
        return plan

    def jog_joint(self, current_deg, axis_idx, direction, step_deg=1.0, **plan_kwargs):
        if not self.is_open:
            raise ConnectionError("Chưa kết nối STM32 (cổng COM đang đóng)")
        next_deg = step_jog_angles(current_deg, axis_idx, direction, step_deg=step_deg, clamp_limits=True)
        return self.run_manual_joints(current_deg, next_deg, **plan_kwargs)

    def _ingest_packet_locked(self, kind, seq, payload, stamp):
        self.last_rx_at = stamp
        if kind == STATUS and len(payload) in (56, 57):
            st = parse_status(payload)
            self.last_status = st
            self.last_status_at = stamp
            self.firmware_version = st.get("firmware_version")
            self.driver_mask = int(st.get("driver_mask", 0))
            self.on_enabled = bool(st.get("on_enabled", False))
            self.brake_released = bool(st.get("brake_released", False))
            if st.get("alarm_bypassed") is not None:
                self.alarm_bypassed = bool(st["alarm_bypassed"])
            self._stream_mcu_queued = int(st.get("queued", 0))
            return ("status", st, stamp)
        if kind == ACK:
            self.two_way_verified = True
            self.last_ping_ack = stamp
            self._stream_unacked.discard(int(seq) & 0xFF)
            return ("ack", int(seq) & 0xFF, payload, stamp)
        if kind == NACK:
            self.two_way_verified = True
            self.last_ping_ack = stamp
            self._stream_unacked.discard(int(seq) & 0xFF)
            return ("nack", int(seq) & 0xFF, decode_nack_reason(payload), payload, stamp)
        if kind == APP_VERSION_REPLY and len(payload) == 2:
            ver = parse_app_version(payload)
            self.app_version = ver
            self.two_way_verified = True
            self.last_ping_ack = stamp
            return ("app_version", ver, stamp)
        if kind == DISCONNECT_POSE and len(payload) == DISCONNECT_POSE_PAYLOAD_SIZE:
            dp_info = decode_disconnect_pose_payload(payload)
            self.last_disconnect_pose = dp_info
            self.two_way_verified = True
            self.last_ping_ack = stamp
            return ("disconnect_pose", dp_info, stamp)
        return ("packet", int(kind), int(seq) & 0xFF, payload, stamp)

    def send_get_disconnect_pose(self):
        return self.send(GET_DISCONNECT_POSE, b"")

    def send_clear_disconnect_pose(self):
        return self.send(CLEAR_DISCONNECT_POSE, b"")

    def feed_rx_bytes(self, chunk, *, stamp=None):
        """Feed raw RX bytes directly (used by background reader thread and unit tests)."""
        import time as _tm

        ts = _tm.monotonic() if stamp is None else float(stamp)
        emitted = []
        with self.lock:
            packets = self._decoder.feed(chunk)
            for kind, seq, payload in packets:
                ev = self._ingest_packet_locked(kind, seq, payload, ts)
                emitted.append(ev)
                try:
                    self.events.put_nowait(ev)
                except Exception:
                    if ev[0] != "status":
                        try:
                            self.events.get_nowait()
                            self.events.put_nowait(ev)
                        except Exception:
                            pass
        if emitted and self._stream_frames:
            try:
                self.service_stream()
            except ConnectionError:
                pass
        return emitted

    def _reader_loop(self, port, gen):
        import time as _tm

        reason = "Port closed"
        try:
            while self._running and gen == self.generation and is_serial_port_open(port):
                in_w = getattr(port, "in_waiting", None)
                if in_w is None:
                    chunk = port.read(128)
                elif in_w <= 0:
                    chunk = port.read(1)
                    if chunk:
                        more = getattr(port, "in_waiting", 0) or 0
                        if more > 0:
                            chunk = chunk + port.read(255 if more >= 255 else more)
                else:
                    chunk = port.read(256 if in_w >= 256 else in_w)
                if gen != self.generation:
                    return
                if chunk:
                    self.feed_rx_bytes(chunk)
                now = _tm.monotonic()
                if self.ping_interval_s > 0.0 and (now - self.last_heartbeat_tx) >= self.ping_interval_s:
                    self.last_heartbeat_tx = now
                    self.send(PING)
                if self._stream_frames:
                    self.service_stream()
                if not chunk:
                    _tm.sleep(0.002)
        except Exception as exc:
            reason = str(exc)
        finally:
            with self.lock:
                self._mark_lost_locked(port, gen, reason)

    def check_watchdog(self, now=None):
        import time as _tm

        with self.lock:
            port = self.port
            if not self._running:
                return False
            if not is_serial_port_open(port):
                self._mark_lost_locked(port, self.generation, "Cổng COM đã đóng")
                return False
            if self.heartbeat_timeout_s is not None and self.heartbeat_timeout_s > 0.0 and self.last_rx_at > 0.0:
                ts = _tm.monotonic() if now is None else float(now)
                if (ts - self.last_rx_at) > self.heartbeat_timeout_s:
                    self._mark_lost_locked(port, self.generation, "Mất phản hồi từ STM32 (timeout)")
                    return False
            return True

    def poll_events(self, max_events=256, *, now=None):
        self.check_watchdog(now=now)
        out = []
        for _ in range(max(1, int(max_events))):
            try:
                out.append(self.events.get_nowait())
            except Exception:
                break
        return out

GonSerialLink = CompactSerialLink

def pack_get_disconnect_pose(seq=0):
    return frame(GET_DISCONNECT_POSE, int(seq) & 0xFF, b"")

def pack_clear_disconnect_pose(seq=0):
    return frame(CLEAR_DISCONNECT_POSE, int(seq) & 0xFF, b"")

def disconnect_pose_payload(valid, steps, enc):
    st_seq = tuple(int(round(float(x))) for x in steps)
    en_seq = tuple(int(round(float(x))) for x in enc)
    if len(st_seq) != 6 or len(en_seq) != 6:
        raise ValueError("DISCONNECT_POSE cần đủ 6 giá trị steps và 6 giá trị enc")
    return _st("<B6i6i").pack(1 if bool(valid) else 0, *st_seq, *en_seq)

def pack_disconnect_pose_reply(valid, steps, enc, *, seq=0):
    return frame(DISCONNECT_POSE, int(seq) & 0xFF, disconnect_pose_payload(valid, steps, enc))

def decode_disconnect_pose_payload(payload, *, scales=None, ppr=None, k6_ppr=None, origin_deg=None):
    mv = memoryview(payload)
    if len(mv) == 57 and mv[0] == 0xA5 and mv[1] == 0x5A and mv[2] == DISCONNECT_POSE:
        crc_exp = _ch(mv[2:55], 0xFFFF)
        crc_got = mv[55] | (mv[56] << 8)
        if crc_exp != crc_got:
            raise ValueError("DISCONNECT_POSE CRC mismatch")
        mv = mv[6:55]
    if len(mv) != DISCONNECT_POSE_PAYLOAD_SIZE:
        raise ValueError(f"DISCONNECT_POSE yêu cầu payload 49 byte <B6i6i> (nhận {len(mv)})")
    u = _st("<B6i6i").unpack_from(mv, 0)
    is_valid = bool(u[0])
    steps_t = tuple(int(x) for x in u[1:7])
    enc_t = tuple(int(x) for x in u[7:13])
    _, _, sc, _tsr = _resolve_joint_limits_and_scales(scales, ppr=ppr, k6_ppr=k6_ppr)
    step_deg = tuple(float(steps_t[i]) / sc[i] for i in range(6))
    org = tuple(float(x) for x in (origin_deg if origin_deg is not None else getattr(_tsr, "Q_HOME_DO", (0.0, 90.0, 0.0, 0.0, -90.0, 0.0))))
    ratios = tuple(float(x) for x in getattr(_tsr, "GEAR_RATIOS", (18.0, 70.0, 100.0, 33.0, 21.0, 1.0)))
    enc_cpr = float(getattr(_tsr, "ENCODER_COUNTS_PER_REV", 4000.0))
    enc_deg = tuple(org[i] + float(enc_t[i]) * 360.0 / (ratios[i] * enc_cpr) for i in range(6))
    return {
        "valid": is_valid,
        "steps": steps_t,
        "enc": enc_t,
        "step_deg": step_deg,
        "enc_deg": enc_deg,
    }

parse_disconnect_pose = unpack_disconnect_pose = decode_disconnect_pose_payload

def _resolve_laptop_disconnect_pose_path(path=None):
    if path is not None:
        return str(path)
    import os as _os_m
    import tempfile as _tf_m
    return _os_m.path.join(_tf_m.gettempdir(), "stm32_robot6dof_laptop_disconnect_pose.json")

def _coerce_6_deg_no_limit(seq_vals, label):
    if seq_vals is None:
        return None
    vals = list(seq_vals)
    if len(vals) != 6:
        raise ValueError(f"{label} cần đủ 6 góc khớp K1..K6 (nhận {len(vals)})")
    out = []
    for i, v in enumerate(vals):
        if isinstance(v, bool):
            raise ValueError(f"{label} trục K{i + 1} không hợp lệ ({v!r})")
        fv = float(str(v).strip().replace(",", ".")) if isinstance(v, str) else float(v)
        if not _isf(fv):
            raise ValueError(f"{label} trục K{i + 1} không hữu hạn ({v!r})")
        out.append(fv)
    return tuple(out)

def save_laptop_disconnect_pose(step_deg, enc_deg=None, path=None):
    import json as _js_m
    import os as _os_m
    import time as _tm_m

    st6 = _coerce_6_deg_no_limit(step_deg, "step_deg")
    if st6 is None:
        raise ValueError("step_deg không được là None")
    en6 = _coerce_6_deg_no_limit(enc_deg, "enc_deg") if enc_deg is not None else None
    dst = _resolve_laptop_disconnect_pose_path(path)
    parent = _os_m.path.dirname(dst)
    if parent:
        _os_m.makedirs(parent, exist_ok=True)
    record = {
        "valid": True,
        "step_deg": list(st6),
        "enc_deg": list(en6) if en6 is not None else None,
        "saved_at": float(_tm_m.time()),
    }
    tmp = f"{dst}.{_os_m.getpid()}.tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        _js_m.dump(record, fh, ensure_ascii=False)
    _os_m.replace(tmp, dst)
    return dst

def load_laptop_disconnect_pose(path=None):
    import json as _js_m
    import os as _os_m

    src = _resolve_laptop_disconnect_pose_path(path)
    if not _os_m.path.isfile(src):
        return None
    try:
        with open(src, "r", encoding="utf-8") as fh:
            data = _js_m.load(fh)
        if not isinstance(data, dict) or not data.get("valid", False):
            return None
        st6 = _coerce_6_deg_no_limit(data.get("step_deg"), "step_deg")
        if st6 is None:
            return None
        raw_en = data.get("enc_deg")
        en6 = _coerce_6_deg_no_limit(raw_en, "enc_deg") if raw_en is not None else None
        return {
            "valid": True,
            "step_deg": st6,
            "enc_deg": en6,
            "saved_at": float(data.get("saved_at", 0.0) or 0.0),
            "path": src,
        }
    except Exception:
        return None

def clear_laptop_disconnect_pose(path=None):
    import os as _os_m

    src = _resolve_laptop_disconnect_pose_path(path)
    try:
        if _os_m.path.exists(src):
            _os_m.remove(src)
            return True
    except OSError:
        return False
    return False

def _norm_6f_lqr(vals, label="vec6"):
    seq = tuple(float(x) for x in vals)
    if len(seq) != 6 or any(not _isf(x) for x in seq):
        raise ValueError(f"{label} yêu cầu 6 số thực hữu hạn")
    return seq

def _unwrap_frame_or_payload(payload, expected_kind, expected_len, label):
    mv = memoryview(payload)
    if len(mv) == expected_len + 8 and mv[0] == 0xA5 and mv[1] == 0x5A and mv[2] == expected_kind:
        crc_exp = _ch(mv[2 : 6 + expected_len], 0xFFFF)
        crc_got = mv[6 + expected_len] | (mv[7 + expected_len] << 8)
        if crc_exp != crc_got:
            raise ValueError(f"{label} CRC mismatch")
        mv = mv[6 : 6 + expected_len]
    if len(mv) != expected_len:
        raise ValueError(f"{label} yêu cầu payload {expected_len} byte (nhận {len(mv)})")
    return mv

def lqr_config_payload(mode=None, flags=None, gain_scale=1.0, axis_kp_milli=None, **kw):
    m = kw.pop("lqr_mode", LQR_MODE_LQR_ENC_VIB) if mode is None else mode
    fl = kw.pop("comp_flags", LQR_FLAGS_DEFAULT) if flags is None else flags
    kp_src = kw.pop("kp_milli", kw.pop("axis_kp", None)) if axis_kp_milli is None else axis_kp_milli
    m_i = int(m)
    fl_i = int(fl)
    gs = float(gain_scale)
    if not (0 <= m_i <= 4):
        raise ValueError(f"LQR_CONFIG mode ngoài dải [0..4]: {m_i}")
    if not (0 <= fl_i <= 0xFF):
        raise ValueError(f"LQR_CONFIG flags ngoài dải [0..255]: {fl_i}")
    if not _isf(gs) or gs < 0.05 or gs > 4.0:
        raise ValueError(f"LQR_CONFIG gain_scale ngoài dải [0.05..4.0]: {gs}")
    if kp_src is None:
        kp6 = (1000, 1000, 1000, 1000, 1000, 1000)
    else:
        raw_kp = list(kp_src)
        if len(raw_kp) != 6:
            raise ValueError(f"LQR_CONFIG axis_kp_milli cần 6 phần tử (nhận {len(raw_kp)})")
        kp6 = tuple(int(round(float(x))) for x in raw_kp)
        if any(v < 0 or v > 4000 for v in kp6):
            raise ValueError(f"LQR_CONFIG axis_kp_milli ngoài dải [0..4000]: {kp6}")
    return _st("<BBf6H").pack(m_i, fl_i, gs, *kp6)

def pack_lqr_config(mode=None, flags=None, gain_scale=1.0, axis_kp_milli=None, *, seq=0, **kw):
    return frame(CMD_LQR_CONFIG, int(seq) & 0xFF, lqr_config_payload(mode, flags, gain_scale, axis_kp_milli, **kw))

def parse_lqr_config(payload):
    mv = _unwrap_frame_or_payload(payload, CMD_LQR_CONFIG, LQR_CONFIG_PAYLOAD_SIZE, "LQR_CONFIG")
    u = _st("<BBf6H").unpack_from(mv, 0)
    m_i, fl_i, gs = int(u[0]), int(u[1]), float(u[2])
    kp6 = tuple(int(x) for x in u[3:9])
    return {
        "mode": m_i,
        "lqr_mode": m_i,
        "flags": fl_i,
        "comp_flags": fl_i,
        "gain_scale": gs,
        "axis_kp_milli": kp6,
        "axis_kp_scale": tuple((v / 1000.0) if v > 0 else 1.0 for v in kp6),
        "enable_mlp": bool(fl_i & LQR_FLAG_MLP),
        "enable_torsion": bool(fl_i & LQR_FLAG_TORSION),
        "enable_backlash": bool(fl_i & LQR_FLAG_BACKLASH),
        "enable_preview": bool(fl_i & LQR_FLAG_PREVIEW),
        "enable_enc_fb": bool(fl_i & LQR_FLAG_ENC_FB),
        "enable_notch": bool(fl_i & LQR_FLAG_NOTCH),
        "enable_zvd": bool(fl_i & LQR_FLAG_ZVD),
        "enable_res_guard": bool(fl_i & LQR_FLAG_RES_GUARD),
    }

unpack_lqr_config = parse_lqr_config

def pack_lqr_diag(seq=0):
    return frame(CMD_LQR_DIAG, int(seq) & 0xFF, b"")

def lqr_diag_payload(
    *,
    mode=0,
    flags=0,
    wcet_us=0,
    tick_count=0,
    tau_nm=(0.0,) * 6,
    d_hat_nm=(0.0,) * 6,
    enc_err_deg=(0.0,) * 6,
    w_trim_deg_s=(0.0,) * 6,
    vib_rms_deg=(0.0,) * 6,
):
    m_i = int(mode) & 0xFF
    fl_i = int(flags) & 0xFF
    wc_i = max(0, min(0xFFFF, int(round(float(wcet_us)))))
    tc_i = int(tick_count) & 0xFFFFFFFF
    t6 = _norm_6f_lqr(tau_nm, "tau_nm")
    d6 = _norm_6f_lqr(d_hat_nm, "d_hat_nm")
    e6 = _norm_6f_lqr(enc_err_deg, "enc_err_deg")
    w6 = _norm_6f_lqr(w_trim_deg_s, "w_trim_deg_s")
    v6 = _norm_6f_lqr(vib_rms_deg, "vib_rms_deg")
    return _st("<BBHI6f6f6f6f6f").pack(m_i, fl_i, wc_i, tc_i, *t6, *d6, *e6, *w6, *v6)

def pack_resp_lqr_diag(seq=0, **kw):
    return frame(RESP_LQR_DIAG, int(seq) & 0xFF, lqr_diag_payload(**kw))

pack_lqr_diag_reply = pack_lqr_diag_response = pack_resp_lqr_diag

def parse_lqr_diag(payload):
    mv = _unwrap_frame_or_payload(payload, RESP_LQR_DIAG, LQR_DIAG_PAYLOAD_SIZE, "RESP_LQR_DIAG")
    u = _st("<BBHI6f6f6f6f6f").unpack_from(mv, 0)
    m_i, fl_i, wc_i, tc_i = int(u[0]), int(u[1]), int(u[2]), int(u[3])
    return {
        "mode": m_i,
        "lqr_mode": m_i,
        "flags": fl_i,
        "comp_flags": fl_i,
        "wcet_us": wc_i,
        "tick_count": tc_i,
        "tau_nm": tuple(float(x) for x in u[4:10]),
        "d_hat_nm": tuple(float(x) for x in u[10:16]),
        "enc_err_deg": tuple(float(x) for x in u[16:22]),
        "w_trim_deg_s": tuple(float(x) for x in u[22:28]),
        "vib_rms_deg": tuple(float(x) for x in u[28:34]),
        "enable_mlp": bool(fl_i & LQR_FLAG_MLP),
        "enable_torsion": bool(fl_i & LQR_FLAG_TORSION),
        "enable_backlash": bool(fl_i & LQR_FLAG_BACKLASH),
        "enable_preview": bool(fl_i & LQR_FLAG_PREVIEW),
        "enable_enc_fb": bool(fl_i & LQR_FLAG_ENC_FB),
        "enable_notch": bool(fl_i & LQR_FLAG_NOTCH),
        "enable_zvd": bool(fl_i & LQR_FLAG_ZVD),
        "enable_res_guard": bool(fl_i & LQR_FLAG_RES_GUARD),
    }

unpack_lqr_diag = parse_lqr_diag

def vib_config_payload(shaper_mode=None, flags=VIB_FLAGS_DEFAULT, reserved=0, fn1_hz=12.252, zeta1=0.035, fn2_hz=14.539, zeta2=0.035, **kw):
    sm = kw.pop("mode", VIB_MODE_EI) if shaper_mode is None else shaper_mode
    sm_i = int(sm)
    fl_i = int(flags)
    res_i = int(reserved)
    f1, z1, f2, z2 = float(fn1_hz), float(zeta1), float(fn2_hz), float(zeta2)
    if not (0 <= sm_i <= 5):
        raise ValueError(f"VIB_CONFIG shaper_mode ngoài dải [0..5]: {sm_i}")
    if not (0 <= fl_i <= 0xFF):
        raise ValueError(f"VIB_CONFIG flags ngoài dải [0..255]: {fl_i}")
    if not (0 <= res_i <= 0xFFFF):
        raise ValueError(f"VIB_CONFIG reserved ngoài dải [0..65535]: {res_i}")
    for nm, fv in (("fn1_hz", f1), ("fn2_hz", f2)):
        if not _isf(fv) or (fv != 0.0 and (fv < 1.5 or fv > 250.0)):
            raise ValueError(f"VIB_CONFIG {nm} ngoài dải 0 hoặc [1.5..250.0]: {fv}")
    for nm, zv in (("zeta1", z1), ("zeta2", z2)):
        if not _isf(zv) or zv < 0.0 or zv > 0.85:
            raise ValueError(f"VIB_CONFIG {nm} ngoài dải [0.0..0.85]: {zv}")
    return _st("<BBH4f").pack(sm_i, fl_i, res_i, f1, z1, f2, z2)

def pack_vib_config(shaper_mode=None, flags=VIB_FLAGS_DEFAULT, reserved=0, fn1_hz=12.252, zeta1=0.035, fn2_hz=14.539, zeta2=0.035, *, seq=0, **kw):
    return frame(CMD_VIB_CONFIG, int(seq) & 0xFF, vib_config_payload(shaper_mode, flags, reserved, fn1_hz, zeta1, fn2_hz, zeta2, **kw))

def parse_vib_config(payload):
    mv = _unwrap_frame_or_payload(payload, CMD_VIB_CONFIG, VIB_CONFIG_PAYLOAD_SIZE, "VIB_CONFIG")
    u = _st("<BBH4f").unpack_from(mv, 0)
    sm_i, fl_i, res_i = int(u[0]), int(u[1]), int(u[2])
    return {
        "shaper_mode": sm_i,
        "mode": sm_i,
        "flags": fl_i,
        "reserved": res_i,
        "fn1_hz": float(u[3]),
        "zeta1": float(u[4]),
        "fn2_hz": float(u[5]),
        "zeta2": float(u[6]),
    }

unpack_vib_config = parse_vib_config

def pack_vib_diag(seq=0):
    return frame(CMD_VIB_DIAG, int(seq) & 0xFF, b"")

def vib_diag_payload(
    *,
    shaper_mode=0,
    flags=0,
    reserved=1000,
    sample_count=0,
    vib_rms_deg=(0.0,) * 6,
    peak_freq_hz=(0.0,) * 6,
):
    sm_i = int(shaper_mode) & 0xFF
    fl_i = int(flags) & 0xFF
    res_i = int(reserved) & 0xFFFF
    sc_i = int(sample_count) & 0xFFFFFFFF
    v6 = _norm_6f_lqr(vib_rms_deg, "vib_rms_deg")
    p6 = _norm_6f_lqr(peak_freq_hz, "peak_freq_hz")
    return _st("<BBHI6f6f").pack(sm_i, fl_i, res_i, sc_i, *v6, *p6)

def pack_resp_vib_diag(seq=0, **kw):
    return frame(RESP_VIB_DIAG, int(seq) & 0xFF, vib_diag_payload(**kw))

pack_vib_diag_reply = pack_vib_diag_response = pack_resp_vib_diag

def parse_vib_diag(payload):
    mv = _unwrap_frame_or_payload(payload, RESP_VIB_DIAG, VIB_DIAG_PAYLOAD_SIZE, "RESP_VIB_DIAG")
    u = _st("<BBHI6f6f").unpack_from(mv, 0)
    sm_i, fl_i, res_i, sc_i = int(u[0]), int(u[1]), int(u[2]), int(u[3])
    return {
        "shaper_mode": sm_i,
        "mode": sm_i,
        "flags": fl_i,
        "reserved": res_i,
        "res_guard_scale_permille": res_i,
        "sample_count": sc_i,
        "vib_rms_deg": tuple(float(x) for x in u[4:10]),
        "peak_freq_hz": tuple(float(x) for x in u[10:16]),
    }

unpack_vib_diag = parse_vib_diag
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
