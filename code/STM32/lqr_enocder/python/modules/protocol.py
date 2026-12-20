# v518
from binascii import crc_hqx as _ch
from _struct import Struct as _S
from _thread import allocate_lock as _allocate_lock
_EXT_LOCK = _allocate_lock()
SOF = b"\xA5\x5A"
HEADER, _CRC_STRUCT = _S("<BBH"), _S("<H")
_CORE_CONST = {
    "MAX_PAYLOAD": 128, "MAX_FRAME_SIZE": 136, "MAX_BUFFER_BYTES": 262144,
    "PING": 1, "ARM": 2, "HOME": 3, "MOVE": 4, "STOP": 5, "STATUS": 6, "ACK": 7, "NACK": 8,
    "DIAGNOSTIC": 10, "ENABLE": 11, "APP_VERSION_QUERY": 12, "APP_VERSION_REPLY": 13,
    "PAUSE": 15, "RESUME": 16, "CLEAR_HELD": 17, "BRAKE": 18, "BYPASS": 19, "ESTOP_BYPASS": 20, "CMD_ESTOP_BYPASS": 20,
    "PVT": 0x26, "SET_BAUD": 0x27, "FEED_OVERRIDE": 0x28, "PVT_BATCH": 0x29, "PVT_Q46": 0x2A, "CMD_STREAM_SEQ_LOCK": 0x2B,
    "GET_DISCONNECT_POSE": 0x2D, "CLEAR_DISCONNECT_POSE": 0x2E, "DISCONNECT_POSE": 0x95,
    "CMD_LQR_CONFIG": 0x30, "CMD_LQR_DIAG": 0x31, "RESP_LQR_DIAG": 0xB1,
    "CMD_VIB_CONFIG": 0x32, "CMD_VIB_DIAG": 0x33, "RESP_VIB_DIAG": 0xB3,
    "CMD_AXIS_SCALE_CONFIG": 0x34, "CMD_AXIS_SCALE_QUERY": 0x35, "RESP_AXIS_SCALE": 0xB5,
    "CMD_SOFT_LIMITS_CONFIG": 0x36, "CMD_SOFT_LIMITS_QUERY": 0x37, "RESP_SOFT_LIMITS": 0xB7,
    "LQR_FLAG_NOTCH": 0x20, "LQR_FLAG_ZVD": 0x40, "VIB_FLAG_NOTCH": 0x01, "VIB_FLAG_SHAPER": 0x02, "VIB_FLAG_ENC_STRICT": 0x80,
    "NACK_QUEUE_FULL": 4, "NACK_OUT_OF_ORDER": 10, "NACK_SOFT_LIMIT": 11,
    "PVT_SLOT_US": 2.5, "DEFAULT_BAUD": 460800, "SUPPORTED_BAUDS": (460800, 921600, 2000000),
    "STATUS_FLAG_PAUSED": 0x40, "STATUS_FLAG_PAUSING": 0x80, "STATUS_FW_ESTOP_BYPASS_BIT": 0x80, "QUEUE_CAP": 64, "FIRMWARE_VERSION": 10,
}
def crc16(d): return _ch(d, 0xFFFF)
def _is_bool_fast(v): t = type(v); return t is bool or (t.__name__ in ("bool", "bool_") and t.__module__.startswith("numpy"))
def pack_frame_into(buf, off, kind, seq, payload=b""):
    p = len(payload)
    if _is_bool_fast(off) or _is_bool_fast(kind) or _is_bool_fast(seq) or off < 0 or not (0 <= kind <= 255 and 0 <= seq <= 255 and p <= 128) or len(buf) < off + 8 + p: raise ValueError("frame")
    buf[off : off + 2] = SOF; HEADER.pack_into(buf, off + 2, kind, seq, p)
    if p: buf[off + 6 : off + 6 + p] = payload
    mv = buf if isinstance(buf, memoryview) else memoryview(buf)
    _CRC_STRUCT.pack_into(buf, off + 6 + p, _ch(mv[off + 2 : off + 6 + p], 0xFFFF))
    return 8 + p
def frame(kind, seq, payload=b"", *, out=None, offset=0):
    if _is_bool_fast(kind) or _is_bool_fast(seq) or _is_bool_fast(offset): raise ValueError("frame")
    if out is not None: return memoryview(out)[offset : offset + pack_frame_into(out, offset, kind, seq, payload)]
    if not (0 <= kind <= 255 and 0 <= seq <= 255 and len(payload) <= 128): raise ValueError("frame")
    b = HEADER.pack(kind, seq, len(payload)) + payload
    return SOF + b + _CRC_STRUCT.pack(_ch(b, 0xFFFF))
_EXT_SRC = r'''
from math import isfinite as _isf
from _thread import get_ident as _get_ident
_np = _SD = _LD = _AM = None; _ST = {}
def _gnp():
    global _np
    if _np is None: import numpy as _np
    return _np
def _st(f):
    s = _ST.get(f)
    if s is None: s = _ST[f] = _S(f)
    return s
DMA_TEST, BENCH, NACK_UNKNOWN_COMMAND, DISCONNECT_POSE_PAYLOAD_SIZE = 9, 14, 6, 49
CMD_PING, CMD_ARM, CMD_HOME, CMD_MOVE, CMD_STOP, CMD_STATUS, CMD_ACK, CMD_NACK = 1, 2, 3, 4, 5, 6, 7, 8
CMD_PAUSE, CMD_RESUME, CMD_CLEAR_HELD, CMD_BRAKE, CMD_BYPASS, ROBOT_ESTOP_BYPASS = 15, 16, 17, 18, 19, 20
CMD_PVT = ROBOT_PVT = 0x26; CMD_SET_BAUD = ROBOT_SET_BAUD = 0x27; CMD_FEED_OVERRIDE = ROBOT_FEED_OVERRIDE = 0x28
CMD_PVT_BATCH = ROBOT_PVT_BATCH = 0x29; CMD_PVT_Q46 = ROBOT_PVT_Q46 = 0x2A
STREAM_SEQ = CMD_STREAM_SEQ = ROBOT_STREAM_SEQ = STREAM_SEQ_LOCK = ROBOT_STREAM_SEQ_LOCK = 0x2B
CMD_GET_DISCONNECT_POSE = ROBOT_GET_DISCONNECT_POSE = 0x2D; CMD_CLEAR_DISCONNECT_POSE = ROBOT_CLEAR_DISCONNECT_POSE = 0x2E; RESP_DISCONNECT_POSE = ROBOT_DISCONNECT_POSE = 0x95
LQR_CONFIG = ROBOT_LQR_CONFIG = 0x30; LQR_DIAG = LQR_DIAG_REQ = ROBOT_LQR_DIAG = 0x31; ROBOT_RESP_LQR_DIAG = 0xB1
VIB_CONFIG = ROBOT_VIB_CONFIG = 0x32; VIB_DIAG = VIB_DIAG_REQ = ROBOT_VIB_DIAG = 0x33; ROBOT_RESP_VIB_DIAG = 0xB3
LQR_CONFIG_PAYLOAD_SIZE, LQR_DIAG_PAYLOAD_SIZE, VIB_CONFIG_PAYLOAD_SIZE, VIB_DIAG_PAYLOAD_SIZE = 18, 128, 20, 56
AXIS_SCALE_CONFIG = ROBOT_AXIS_SCALE_CONFIG = 0x34; AXIS_SCALE_QUERY = ROBOT_AXIS_SCALE_QUERY = 0x35; ROBOT_RESP_AXIS_SCALE = 0xB5
SOFT_LIMITS_CONFIG = ROBOT_SOFT_LIMITS_CONFIG = 0x36; SOFT_LIMITS_QUERY = ROBOT_SOFT_LIMITS_QUERY = 0x37; ROBOT_RESP_SOFT_LIMITS = 0xB7
AXIS_SCALE_CONFIG_PAYLOAD_SIZE, AXIS_SCALE_RESP_PAYLOAD_SIZE, SOFT_LIMITS_CONFIG_PAYLOAD_SIZE, SOFT_LIMITS_RESP_PAYLOAD_SIZE = 28, 52, 56, 60
AXIS_SCALE_WIRE_VERSION, AXIS_SCALE_FLAG_RESET_DEF, SOFT_LIMITS_WIRE_VERSION, SOFT_LIMIT_FLAG_CLEAR_TRIP, SOFT_LIMIT_FLAG_RESET_DEF = 1, 1, 1, 1, 2
LQR_MODE_OFF = LQR_MODE_BYPASS = 0; LQR_MODE_NOENC = LQR_MODE_NOENC_MCU = LQR_MODE_NO_ENCODER = 1; LQR_MODE_PC_PRECOMP, LQR_MODE_LQR_ENC, LQR_MODE_LQR_ENC_VIB = 2, 3, 4
LQR_FLAG_MLP = LQR_COMP_MLP = LQR_FLAG_ENABLE_MLP = 0x01; LQR_FLAG_TORSION = LQR_COMP_TORSION = LQR_FLAG_ENABLE_TORSION = 0x02
LQR_FLAG_BACKLASH = LQR_COMP_BACKLASH = LQR_FLAG_ENABLE_BACKLASH = 0x04; LQR_FLAG_PREVIEW = LQR_COMP_PREVIEW = LQR_FLAG_ENABLE_PREVIEW = 0x08
LQR_FLAG_ENC_FB = LQR_COMP_ENC_FB = LQR_FLAG_ENABLE_ENC_FB = 0x10; LQR_COMP_NOTCH = LQR_FLAG_ENABLE_NOTCH = 0x20
LQR_COMP_ZVD = LQR_FLAG_ENABLE_ZVD = 0x40; LQR_FLAG_RES_GUARD = LQR_COMP_RES_GUARD = LQR_FLAG_ENABLE_RES_GUARD = 0x80
LQR_COMP_ALL = 0x0F; LQR_FLAGS_ALL = LQR_FLAGS_DEFAULT = 0xFF
VIB_MODE_OFF = VIB_MODE_BYPASS = 0; VIB_MODE_ZV, VIB_MODE_ZVD = 1, 2; VIB_MODE_EI = VIB_MODE_EI5 = 3; VIB_MODE_2MODE = VIB_MODE_2MODE_ZVD = 4; VIB_MODE_NOTCH = 5
VIB_FLAG_NOTCH_K123, VIB_FLAG_SHAPER_ACTIVE, VIB_FLAG_RES_GUARD = 0x01, 0x02, 0x04
VIB_FLAG_ADAPTIVE = VIB_FLAG_ADAPTIVE_POSE = 0x08; VIB_FLAG_COMPLIANCE = VIB_FLAG_GRAV_COMP = 0x10; VIB_FLAG_LUGRE_FRIC = VIB_FLAG_LUGRE = 0x20; VIB_FLAG_EKF_VEL = VIB_FLAG_EKF = 0x40
VIB_FLAGS_DEFAULT, VIB_FLAGS_V505_FULL, DEFAULT_BAUDRATE, ALL_DRIVERS_MASK = 0x07, 0x77, 460800, 0x3F
PVT_BATCH_RECORD_SIZE, PVT_BATCH_MAX_SEGS, PVT_Q46_PAYLOAD_SIZE, PVT_VEL_SCALE = 40, 3, 124, 0.16
STATUS_FLAG_ON, STATUS_FLAG_HOMED, STATUS_FLAG_ENC_OVERRANGE, STATUS_FLAG_MOVING, STATUS_FLAG_UNCOMMISSIONED, STATUS_FLAG_BENCH = 0x01, 0x02, 0x04, 0x08, 0x10, 0x20
MIN_PAUSE_APP_VERSION, SUPERVISOR_TIMEOUT_MS, FAULT_ESTOP_BIT, FAULT_ENC_BIT, PFR1_MAGIC, PFR2_MAGIC = 29, 200.0, 0x40, 0x80, 0x31524650, 0x32524650
_VALID_FRAME_LENS = (None, (0,), (1,), (0, 24), (16, 28), (0,), (56, 57), (0,), (0, 1), (0,), (0, 120), (1,), (0,), (2,), (1,), (0, 24), (0,), (0,), (1,), (1,), (1,))
_FMTS = {"HOME_STRUCT": "<6i", "PAUSE_CAPS_STRUCT": "<6I", "_BYTE_STRUCT": "<B", "MOVE_STRUCT": "<I6i", "PVT_STRUCT": "<I6i6h6h", "PVT_BATCH_STRUCT": "<HH6h6h6h", "PVT_Q46_STRUCT": "<HH6h6h6I6h6I6h6i", "SET_BAUD_STRUCT": "<I", "FEED_OVERRIDE_STRUCT": "<H", "APP_VERSION_STRUCT": "<H", "STATUS_STRUCT": "<IBB6i6iHB", "LEGACY_STATUS_STRUCT": "<IBB6i6iH", "RX_DIAG_STRUCT": "<10I16s16I", "DISCONNECT_POSE_STRUCT": "<B6i6i", "LQR_CONFIG_STRUCT": "<BBf6H", "LQR_DIAG_STRUCT": "<BBHI6f6f6f6f6f", "VIB_CONFIG_STRUCT": "<BBH4f", "VIB_DIAG_STRUCT": "<BBHI6f6f", "AXIS_SCALE_CONFIG_STRUCT": "<BBH6H6H", "AXIS_SCALE_RESP_STRUCT": "<BBH6H6H6I", "SOFT_LIMITS_CONFIG_STRUCT": "<BBBBHH6i6i", "SOFT_LIMITS_RESP_STRUCT": "<BBBBHHBBBB6i6i"}
_EXT_VALID_FRAME_LENS = {0x26: (52,), 0x27: (4,), 0x28: (2,), 0x29: (40, 80, 120), 0x2A: (124,), 0x2B: (0, 1, 2), 0x2D: (0,), 0x2E: (0,), 0x30: (18,), 0x31: (0,), 0x32: (20,), 0x33: (0,), 0x34: (28,), 0x35: (0,), 0x36: (56,), 0x37: (0,), 0x95: (49,), 0xB1: (128,), 0xB3: (56,), 0xB5: (52,), 0xB7: (60,)}
_RX_ONLY_KINDS = frozenset((6, 7, 8, 10, 13, 0x95, 0xB1, 0xB3, 0xB5, 0xB7))
NACK_REASON_CODES = NACK_REASON_MESSAGES = dict(enumerate("INVALID_FRAME_OR_PARAM STATE_NOT_PERMITTED_OR_PB14_LOCKED INVALID_INTERVAL_US QUEUE_FULL STEP_RATE_EXCEEDED UNKNOWN_COMMAND ACCEL_LIMIT_EXCEEDED DMA_ENGINE_FAULT UNCOMMISSIONED OUT_OF_ORDER SOFT_LIMIT_EXCEEDED".split(), 1))
_DIAG_KEYS = tuple("uart_rx_total uart_rx_framing uart_rx_noise uart_rx_overrun decoder_bad last_rx_ms usart1_brr usart1_cr1 usart1_cr3 gpioa_afr1 rx_ring_tail_16 dma_route_result dma_engine_result pfr1_magic uptime_ms supervisor_irqs supervisor_cycles supervisor_max_cycles fill_max_cycles system_core_clock supervisor_hz pfr2_magic run_id run_first_accept_ms run_last_drain_ms run_accepted run_drains".split())
class Decoder:
    def __init__(self, max_buffer_bytes=262144, initial_capacity=0, compaction_threshold=4096, rx_only=False, valid_kinds=None):
        self.initial_capacity = max(0, int(initial_capacity or 0))
        self.data = bytearray(self.initial_capacity) if self.initial_capacity > 0 else bytearray()
        if self.initial_capacity > 0: self.data.clear()
        self.max_buffer_bytes = max(int(max_buffer_bytes), 272)
        self._compaction_threshold = max(64, int(compaction_threshold or 4096))
        self.rx_only = bool(rx_only)
        vk = frozenset(_nb_i(k, "valid_kinds") for k in valid_kinds) if valid_kinds is not None else None
        self._valid_kinds = (vk & _RX_ONLY_KINDS) if (self.rx_only and vk is not None) else (_RX_ONLY_KINDS if self.rx_only else vk)
        self._read_pos = self.bad = self.crc_errors = self.bad_length = self.resync_count = self.reconnect_count = 0
    def reset(self): self.data.clear(); self._read_pos = self.bad = self.crc_errors = self.bad_length = self.resync_count = 0
    def reconnect_reset(self, *, preserve_bad_count=False):
        d = len(self.data) - self._read_pos; self.data.clear(); self._read_pos = 0; self.reconnect_count += 1
        if not preserve_bad_count: self.bad = self.crc_errors = self.bad_length = self.resync_count = 0
        return max(0, d)
    def pending_bytes(self): return max(0, len(self.data) - self._read_pos)
    def idle_resync(self):
        data = self.data; n = len(data); off = self._read_pos
        if n <= off: return []
        self.resync_count += 1; nxt = data.find(SOF, off + 1)
        if nxt >= 0: self.bad += nxt - off; off = nxt
        else:
            k = 1 if (n - off > 1 and data[n - 1] == 0xA5) else 0
            self.bad += n - off - k; off = n - k
        if off >= n: data.clear(); self._read_pos = 0; return []
        if off >= self._compaction_threshold or n >= self.max_buffer_bytes: del data[:off]; self._read_pos = 0
        else: self._read_pos = off
        return self.feed(b"")
    def feed(self, chunk, *, final=False):
        if not chunk and not final and (len(self.data) - self._read_pos < 8): return []
        step = 65536 if self.max_buffer_bytes > 65536 else self.max_buffer_bytes
        if chunk and len(chunk) > step and isinstance(chunk, (bytes, bytearray, memoryview)):
            out = []
            with memoryview(chunk) as cmv:
                cl = len(cmv)
                for i in range(0, cl, step):
                    out.extend(self.feed(cmv[i : i + step], final=(final and i + step >= cl)))
            return out
        data = self.data
        if chunk: data.extend(chunk)
        n = len(data); off = self._read_pos
        if n - off < 8:
            if final:
                if n > off: self.bad += n - off
                data.clear(); self._read_pos = 0
            return []
        out, dfind, vk = [], data.find, self._valid_kinds
        with memoryview(data) as mv:
            while n - off >= 8:
                if data[off] != 0xA5 or data[off + 1] != 0x5A:
                    pos = dfind(SOF, off)
                    if pos < 0: k = 1 if (not final and data[n - 1] == 0xA5) else 0; self.bad += n - off - k; off = n - k; break
                    self.bad += pos - off; self.resync_count += 1; off = pos
                    if n - off < 8: break
                kind, sz = data[off + 2], data[off + 4] | (data[off + 5] << 8)
                v_lens = None if (vk is not None and kind not in vk) else (_VALID_FRAME_LENS[kind] if kind < 21 else _EXT_VALID_FRAME_LENS.get(kind))
                if sz > 128 or v_lens is None or sz not in v_lens:
                    self.bad_length += 1
                else:
                    tot = 8 + sz
                    if n - off < tot:
                        if not final: break
                    elif _ch(mv[off + 2 : off + 6 + sz], 0xFFFF) == (data[off + 6 + sz] | (data[off + 7 + sz] << 8)):
                        out.append((kind, data[off + 3], bytes(mv[off + 6 : off + 6 + sz]))); off += tot; continue
                    else:
                        self.crc_errors += 1
                self.resync_count += 1; nxt = dfind(SOF, off + 1)
                if nxt >= 0: self.bad, off = self.bad + nxt - off, nxt
                else: k = 1 if (not final and data[n - 1] == 0xA5) else 0; self.bad, off = self.bad + n - off - k, n - k; break
        if final:
            if n > off: self.bad += n - off
            data.clear(); self._read_pos = 0
        elif off and (off >= self._compaction_threshold or n >= self.max_buffer_bytes):
            del data[:off]; self._read_pos = 0
        else:
            self._read_pos = off
        return out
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
    m = NACK_REASON_MESSAGES.get(c)
    return f"Mã {c} — {m}" if m else f"Mã NACK ({c})"
def _is_bool(v): return _is_bool_fast(v) or (type(v).__name__ == "ndarray" and getattr(v, "ndim", 1) == 0 and getattr(v, "dtype", None) is not None and v.dtype.kind == "b")
def _nb_i(v, lbl="int"):
    if _is_bool(v): raise ValueError(lbl)
    ix = getattr(v, "__index__", None)
    if ix is None: raise ValueError(lbl)
    try: return int(ix())
    except (TypeError, ValueError, OverflowError) as e: raise ValueError(lbl) from e
def _nb_f(v, lbl="float"):
    if _is_bool(v): raise ValueError(lbl)
    return float(v)
def _seq(s): return _nb_i(s, "seq") & 0xFF
def _norm_i6(vals, lbl, lo=None, hi=None, *, sc=1.0, scalar=False, z=False):
    if _is_bool(vals): raise ValueError(lbl)
    if scalar and isinstance(vals, (int, float)): seq = (vals,) * 6
    else:
        try: seq = tuple(vals)
        except TypeError as e: raise ValueError(f"{lbl} len!=6") from e
    if len(seq) != 6: raise ValueError(f"{lbl} len!=6")
    out = []
    for x in seq:
        if _is_bool(x): raise ValueError(lbl)
        try: fx = float(x) * sc
        except (TypeError, ValueError, OverflowError) as e: raise ValueError(lbl) from e
        if not _isf(fx): raise ValueError(lbl)
        iv = int(round(fx))
        if lo is not None and not ((z and iv == 0) or lo <= iv <= hi): raise ValueError(f"{lbl}: {iv}")
        out.append(iv)
    return tuple(out)
def home_payload(origin_steps=None):
    return b"" if origin_steps is None else _st("<6i").pack(*_norm_i6(origin_steps, "HOME", -2147483648, 2147483647))
def pack_home(seq=0, origin_steps=None): return frame(HOME, _seq(seq), home_payload(origin_steps))
def pause_payload(a):
    if a is None or _is_bool(a): raise ValueError("PAUSE")
    try: seq = tuple(a)
    except TypeError as e: raise ValueError("PAUSE") from e
    if len(seq) != 6: raise ValueError("PAUSE")
    vals = [_nb_i(v, "PAUSE") for v in seq]
    if any(not 1 <= v <= 200000 for v in vals): raise ValueError("PAUSE")
    return _st("<6I").pack(*vals)
def pack_pause(seq=0, decel_rates=None):
    if decel_rates is None: raise ValueError("PAUSE requires 6 decel_rates (24B)")
    return frame(PAUSE, _seq(seq), pause_payload(decel_rates))
def set_baud_payload(baud):
    b = _nb_i(baud, "SET_BAUD")
    if b not in SUPPORTED_BAUDS: raise ValueError("SET_BAUD")
    return _st("<I").pack(b)
def pack_set_baud(baud, seq=0): return frame(SET_BAUD, _seq(seq), set_baud_payload(baud))
def pack_resume(seq=0): return frame(RESUME, _seq(seq), b"")
def feed_override_payload(permille: int) -> bytes:
    fp = _nb_f(permille, "FEED_OVERRIDE")
    if not _isf(fp): raise ValueError("FEED_OVERRIDE")
    v = int(round(fp))
    return _CRC_STRUCT.pack(50 if v < 50 else (1500 if v > 1500 else v))
def pack_feed_override(permille: int, seq: int = 0) -> bytes:
    return frame(FEED_OVERRIDE, _seq(seq), feed_override_payload(permille))
def stream_seq_payload(enable: int = 1, start_seq: int = 0) -> bytes:
    return bytes((1 if enable else 0, _nb_i(start_seq, "start_seq") & 0xFF))
def stream_seq_lock_payload(start_seq: int = 0, enable: int = 1) -> bytes:
    ss = _nb_i(start_seq, "start_seq") & 0xFF
    return bytes((ss,)) if enable else b"\x00\x00"
def pack_stream_seq_lock(start_seq: int = 0, seq: int = 0, *, enable: int = 1) -> bytes:
    return frame(STREAM_SEQ_LOCK, _seq(seq), stream_seq_lock_payload(start_seq, enable))
def _ns(segs, dt_us=None):
    np = _gnp()
    if segs is None: return np.empty((0, 7), dtype=np.int64), None
    if isinstance(segs, np.ndarray) and segs.ndim == 2:
        r, c = segs.shape
        if not r: return np.empty((0, 7), dtype=np.int64), None
        if c >= 7 and dt_us is None: return np.ascontiguousarray(_as_i64(np, segs[:, :7]), dtype=np.int64), None
        if c == 6 and dt_us is not None:
            da, s6 = _as_i64(np, dt_us), _as_i64(np, segs)
            o = np.empty((r, 7), dtype=np.int64); o[:, 0], o[:, 1:7] = da, s6; return o, None
    sl = list(segs)
    if not sl: return np.empty((0, 7), dtype=np.int64), None
    o, sq, da = np.empty((len(sl), 7), dtype=np.int64), None, (None if dt_us is None else np.asarray(dt_us))
    for i, it in enumerate(sl):
        if isinstance(it, dict):
            u, st = it.get("interval_us", it.get("dt_us", it.get("us", 20000))), it.get("steps", it.get("targets", it.get("target", (0,) * 6)))
            if it.get("seq") is not None: sq = sq or [None] * len(sl); sq[i] = _seq(it["seq"])
        elif len(it) == 2: u, st = (it[0], it[1]) if (hasattr(it[1], "__len__") and len(it[1]) == 6) else (it[1], it[0])
        elif len(it) == 3:
            sq = sq or [None] * len(sl); sq[i] = _seq(it[0])
            st, u = (it[1], it[2]) if (hasattr(it[1], "__len__") and len(it[1]) == 6) else (it[2], it[1])
        elif len(it) == 7: u, st = it[0], it[1:7]
        elif da is not None: u, st = (da.item() if da.ndim == 0 else da[i]), it
        else: raise ValueError("move missing dt_us")
        fu = _nb_f(u, "move")
        if not _isf(fu) or abs(fu) > 9.0e18: raise ValueError("move non-finite")
        if _is_bool(st): raise ValueError("move")
        fv = [_nb_f(v, "move") for v in st]
        if len(fv) != 6 or any(not _isf(x) or abs(x) > 9.0e18 for x in fv): raise ValueError("move non-finite")
        o[i, 0], o[i, 1:7] = int(round(fu)), [int(round(x)) for x in fv]
    return o, sq
_Q46_CRC16_SW = _Q46_FR_DT = None
def _get_q46_vec_tables(np):
    global _Q46_CRC16_SW, _Q46_FR_DT
    if _Q46_CRC16_SW is None or _Q46_FR_DT is None:
        with _EXT_LOCK:
            if _Q46_CRC16_SW is None or _Q46_FR_DT is None:
                t8 = np.empty(256, dtype=np.uint16)
                for b in range(256):
                    c = b << 8
                    for _ in range(8):
                        c = ((c << 1) ^ 0x1021) & 0xFFFF if (c & 0x8000) else ((c << 1) & 0xFFFF)
                    t8[b] = c
                s_all = np.arange(65536, dtype=np.uint16)
                t_s0 = t8[s_all & 0xFF]
                lut16 = (((t_s0 & 0xFF) << 8) ^ t8[(s_all >> 8) ^ (t_s0 >> 8)]).astype(np.uint16)
                _Q46_FR_DT = np.dtype([
                    ("sof", "<u2"), ("kind", "u1"), ("seq", "u1"), ("plen", "<u2"),
                    ("dt", "<u2"), ("spm", "<u2"), ("dp", "<i2", (6,)), ("v1", "<i2", (6,)),
                    ("vlo", "<u4", (6,)), ("vhi", "<i2", (6,)), ("alo", "<u4", (6,)), ("ahi", "<i2", (6,)), ("jrk", "<i4", (6,)),
                    ("crc", "<u2"),
                ], align=False)
                _Q46_CRC16_SW = ((lut16 >> 8) | (lut16 << 8)).astype(np.uint16)
    return _Q46_CRC16_SW, _Q46_FR_DT
def _vec_crc16_u16(np, u16, lut16_sw=None):
    if lut16_sw is None: lut16_sw, _ = _get_q46_vec_tables(np)
    nw = u16.shape[1]
    crc_sw = np.full(u16.shape[0], 0xFFFF, dtype=np.uint16)
    xor = np.bitwise_xor
    for col in range(1, nw - 1):
        xor(crc_sw, u16[:, col], out=crc_sw)
        crc_sw = lut16_sw[crc_sw]
    u16[:, nw - 1] = (crc_sw >> 8) | (crc_sw << 8)
def _pack_frames_u8(np, pu8, cmd_id, start_seq, sq=None, *, sb=SOF, as_bytes=False, out_buffer=None, offset=0):
    m, plen = pu8.shape; fl = 8 + plen; cid, ss, off = _nb_i(cmd_id, "cmd_id") & 0xFF, _seq(start_seq), _nb_i(offset, "offset")
    buf = np.frombuffer(out_buffer, dtype=np.uint8, count=m * fl, offset=off).reshape(m, fl) if out_buffer is not None else np.empty((m, fl), dtype=np.uint8)
    buf[:, :3] = (sb[0], sb[1], cid)
    if sq and any(s is not None for s in sq):
        cs = ss
        for i, s in enumerate(sq): cs = _seq(s) if s is not None else cs; buf[i, 3], cs = cs, (cs + 1) & 0xFF
    else: buf[:, 3] = ((np.arange(m, dtype=np.uint32) + ss) & 0xFF).astype(np.uint8)
    buf[:, 4], buf[:, 5], buf[:, 6 : 6 + plen] = plen & 0xFF, (plen >> 8) & 0xFF, pu8
    if m >= 8 and out_buffer is None and (fl & 1) == 0:
        _vec_crc16_u16(np, buf.view("<u2").reshape(m, fl >> 1))
    else:
        with memoryview(buf).cast("B") as mv:
            bl = 4 + plen
            for i in range(m):
                b = i * fl; c = _ch(mv[b + 2 : b + 2 + bl], 0xFFFF); mv[b + 6 + plen], mv[b + 7 + plen] = c & 0xFF, (c >> 8) & 0xFF
    raw = buf.tobytes()
    return raw if as_bytes else [raw[i * fl : (i + 1) * fl] for i in range(m)]
def _batch_ret(res, counts, spans, return_counts, return_spans):
    if return_counts and return_spans: return res, counts, spans
    if return_spans: return res, spans
    return (res, counts) if return_counts else res
def _encode_move_u8(np, mat, compact_16b):
    m = len(mat)
    if np.any((mat[:, 0] < 2000) | (mat[:, 0] > 60000) | ((mat[:, 0] % 10) != 0)): raise ValueError("move dt_us must be in [2000, 60000] step 10")
    if compact_16b:
        if np.any((mat[:, 1:7] < -32768) | (mat[:, 1:7] > 32767)): raise ValueError("step delta exceeds int16 range [-32768, 32767] for compact_16b=True")
        pa = np.empty(m, dtype=np.dtype([("s", "<i2", (6,)), ("u", "<u4")], align=False))
        pa["s"], pa["u"] = mat[:, 1:7].astype("<i2"), mat[:, 0].astype("<u4")
        return pa.view(np.uint8).reshape(m, 16), 16
    if np.any((mat[:, 1:7] < -2147483648) | (mat[:, 1:7] > 2147483647)): raise ValueError("step target exceeds int32 range")
    return np.ascontiguousarray(mat, dtype="<i4").view(np.uint8).reshape(m, 28), 28
def segments_array_to_move_payloads(segs, dt_us=None, *, compact_16b=False, as_list=False):
    np = _gnp(); mat, _ = _ns(segs, dt_us); m = len(mat)
    if not m: return [] if as_list else b""
    pu8, sz = _encode_move_u8(np, mat, compact_16b); raw = pu8.tobytes()
    return [raw[i * sz : (i + 1) * sz] for i in range(m)] if as_list else raw
def pack_move_frames_batch(segs, dt_us=None, *, start_seq=0, compact_16b=False, sof=None, cmd_id=4, as_bytes=False, out_buffer=None, offset=0):
    ss, cid, off = _seq(start_seq), _nb_i(cmd_id, "cmd_id") & 0xFF, _nb_i(offset, "offset")
    np = _gnp(); mat, sq = _ns(segs, dt_us)
    if not len(mat): return b"" if as_bytes else []
    pu8, _ = _encode_move_u8(np, mat, compact_16b)
    return _pack_frames_u8(np, pu8, cid, ss, sq, sb=(SOF if sof is None else bytes(sof)), as_bytes=as_bytes, out_buffer=out_buffer, offset=off)
def parse_app_version(p):
    if len(p) != 2 or not (v := _st("<H").unpack_from(p, 0)[0]): raise ValueError("ver")
    return v
def move_payload(iv, targets, *, out=None):
    iv = _nb_i(iv, "move")
    if not 2000 <= iv <= 60000 or (iv % 10) != 0 or _is_bool(targets): raise ValueError("move")
    try: ts = tuple(targets)
    except TypeError as e: raise ValueError("move") from e
    if len(ts) != 6: raise ValueError("move")
    ti = [_nb_i(t, "move") for t in ts]
    if any(t < -2147483648 or t > 2147483647 for t in ti): raise ValueError("move")
    s = _st("<I6i")
    if out is not None: s.pack_into(out, 0, iv, *ti); return out
    return s.pack(iv, *ti)
def _clip_vel_q(v):
    fv = _nb_f(v, "pvt velocity")
    if not _isf(fv): raise ValueError("pvt non-finite velocity")
    iv = int(round(fv * PVT_VEL_SCALE))
    return -32000 if iv < -32000 else (32000 if iv > 32000 else iv)
def _fin_f6(vals, label):
    if _is_bool(vals): raise ValueError(label)
    try: seq = tuple(vals)
    except TypeError as e: raise ValueError(label) from e
    if len(seq) != 6: raise ValueError(label)
    out = [_nb_f(x, label) for x in seq]
    if not all(_isf(x) for x in out): raise ValueError(label)
    return out
def pvt_payload(dt_slots, dp, v0_step_s, v1_step_s, *, out=None):
    fd = _nb_f(dt_slots, "pvt dt_slots")
    if not _isf(fd): raise ValueError("pvt non-finite dt_slots")
    ds = int(round(fd))
    if not 800 <= ds <= 24000: raise ValueError("pvt")
    dpi = [int(round(x)) for x in _fin_f6(dp, "pvt non-finite dp")]
    if any(x < -2147483648 or x > 2147483647 for x in dpi): raise ValueError("pvt")
    v0q = [_clip_vel_q(x) for x in _fin_f6(v0_step_s, "pvt non-finite velocity")]
    v1q = [_clip_vel_q(x) for x in _fin_f6(v1_step_s, "pvt non-finite velocity")]
    s = _st("<I6i6h6h")
    if out is not None: s.pack_into(out, 0, ds, *dpi, *v0q, *v1q); return out
    return s.pack(ds, *dpi, *v0q, *v1q)
def unpack_pvt_payload(p):
    if len(p) != 52: raise ValueError("pvt")
    r = _st("<I6i6h6h").unpack_from(p, 0)
    inv = 1.0 / PVT_VEL_SCALE
    return {"dt_slots": r[0], "dp": r[1:7], "v0_raw": r[7:13], "v1_raw": r[13:19], "v0_step_s": tuple(v * inv for v in r[7:13]), "v1_step_s": tuple(v * inv for v in r[13:19])}
def _check_pvt_strict_caps(np, dt_arr, dp_arr, v0_in=None, v1_in=None, *, vel_is_raw=False):
    cap_hz = np.array((200000, 200000, 200000, 50000, 50000, 50000), dtype=np.int64)
    dp_i64 = dp_arr.astype(np.int64, copy=False)
    dp_lim = (dt_arr[:, None].astype(np.int64, copy=False) * cap_hz) // 400000
    if bool(np.any((dp_i64 < -dp_lim) | (dp_i64 > dp_lim))):
        raise ValueError("pvt strict_caps: |dp|/dt_s exceeds axis cap (K1..K3<=200kHz, K4..K6<=50kHz)")
    cap_v = np.array((32000.0, 32000.0, 32000.0, 8000.0, 8000.0, 8000.0) if vel_is_raw else (200000.0, 200000.0, 200000.0, 50000.0, 50000.0, 50000.0), dtype=np.float64)
    for lbl, v_in in (("v0", v0_in), ("v1", v1_in)):
        if v_in is None: continue
        va = v_in if isinstance(v_in, np.ndarray) else np.asarray(v_in)
        if va.dtype == np.bool_ or va.dtype == object: raise ValueError(f"pvt strict_caps: invalid bool/object {lbl}")
        vf = va.astype(np.float64, copy=False)
        if not bool(np.all(np.isfinite(vf))) or bool(np.any((vf < -cap_v) | (vf > cap_v))):
            raise ValueError(f"pvt strict_caps: |{lbl}| exceeds axis cap (K1..K3<=200kHz, K4..K6<=50kHz)")
def _parse_pvt_segs_arrays(pvt_segs, strict_caps=False):
    np = _gnp(); sq = None
    if isinstance(pvt_segs, np.ndarray) and pvt_segs.ndim == 2:
        if pvt_segs.dtype == np.bool_ or pvt_segs.dtype == object or not (np.issubdtype(pvt_segs.dtype, np.floating) or np.issubdtype(pvt_segs.dtype, np.integer)): raise ValueError("pvt invalid bool/object dtype")
        m, nc = pvt_segs.shape
        if not m: return 0, None, None, None, None, None
        if nc < 19: raise ValueError("pvt")
        if not bool(np.all(np.isfinite(pvt_segs[:, :19]))): raise ValueError("pvt non-finite")
        dt_arr = _as_i64(np, pvt_segs[:, 0]).astype(np.int64, copy=False)
        dp_arr = _as_i64(np, pvt_segs[:, 1:7]).astype(np.int64, copy=False)
        v0_chk, v1_chk, v_raw = pvt_segs[:, 7:13], pvt_segs[:, 13:19], False
        v0_arr = np.clip(np.rint(v0_chk * PVT_VEL_SCALE), -32000, 32000).astype("<i2")
        v1_arr = np.clip(np.rint(v1_chk * PVT_VEL_SCALE), -32000, 32000).astype("<i2")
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
                if dt_v is None and "dt_us" in it: dt_v = _nb_f(it["dt_us"], "pvt dt_us") / PVT_SLOT_US
                dp_src, seq_v = it["dp"], it.get("seq")
                for k0, k1, kr, dst in (("v0", "v0_step_s", "v0_raw", v0f), ("v1", "v1_step_s", "v1_raw", v1f)):
                    raw_only = (k0 not in it and k1 not in it and kr in it)
                    row = _fin_f6(it[kr] if raw_only else it.get(k0, it.get(k1, (0.0,) * 6)), "pvt non-finite velocity")
                    dst[i] = row if raw_only else [x * mul_s for x in row]
            elif len(it) >= 4:
                dt_v, dp_src, seq_v = it[0], it[1], (it[4] if len(it) >= 5 else None)
                v0f[i] = [x * mul_s for x in _fin_f6(it[2], "pvt non-finite velocity")]
                v1f[i] = [x * mul_s for x in _fin_f6(it[3], "pvt non-finite velocity")]
            else: raise ValueError("pvt")
            fdt = _nb_f(dt_v, "pvt dt_slots")
            if not _isf(fdt) or abs(fdt) > 9.0e18: raise ValueError("pvt non-finite dt_slots")
            dt_arr[i] = int(round(fdt))
            dp6 = _fin_f6(dp_src, "pvt non-finite dp")
            if any(abs(x) > 9.0e18 for x in dp6): raise ValueError("pvt dp overflow")
            dp_arr[i] = [int(round(x)) for x in dp6]
            if seq_v is not None: sq = sq or [None] * m; sq[i] = _seq(seq_v)
        v0_chk, v1_chk, v_raw = v0f, v1f, True
        v0_arr = np.clip(np.rint(v0f), -32000, 32000).astype("<i2")
        v1_arr = np.clip(np.rint(v1f), -32000, 32000).astype("<i2")
    if np.any((dt_arr < 800) | (dt_arr > 24000)): raise ValueError("pvt dt_slots must be in [800, 24000]")
    if np.any((dp_arr < -2147483648) | (dp_arr > 2147483647)): raise ValueError("pvt dp exceeds int32 range")
    if strict_caps: _check_pvt_strict_caps(np, dt_arr, dp_arr, v0_chk, v1_chk, vel_is_raw=v_raw)
    return m, dt_arr, dp_arr, v0_arr, v1_arr, sq
def pack_pvt_frames_batch(pvt_segs, *, start_seq=0, cmd_id=0x26, as_bytes=False, out_buffer=None, offset=0, strict_caps: bool = False):
    ss, cid, off = _seq(start_seq), _nb_i(cmd_id, "cmd_id") & 0xFF, _nb_i(offset, "offset")
    if pvt_segs is None: return b"" if as_bytes else []
    np = _gnp(); m, dt_arr, dp_arr, v0_arr, v1_arr, sq = _parse_pvt_segs_arrays(pvt_segs, strict_caps=strict_caps)
    if not m: return b"" if as_bytes else []
    pa = np.empty(m, dtype=np.dtype([("dt", "<u4"), ("dp", "<i4", (6,)), ("v0", "<i2", (6,)), ("v1", "<i2", (6,))], align=False))
    pa["dt"], pa["dp"], pa["v0"], pa["v1"] = dt_arr.astype("<u4"), dp_arr.astype("<i4"), v0_arr, v1_arr
    return _pack_frames_u8(np, pa.view(np.uint8).reshape(m, 52), cid, ss, sq, as_bytes=as_bytes, out_buffer=out_buffer, offset=off)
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
def pack_pvt_batch_frames(pvt_segs, *, start_seq=0, max_per_frame=3, as_bytes=False, return_counts=False, return_spans=False, strict_caps: bool = False):
    k_max, seq = _nb_i(max_per_frame, "max_per_frame"), _seq(start_seq)
    if not (1 <= k_max <= 3): raise ValueError("max_per_frame must be in 1..3")
    want_raw = bool(as_bytes or return_spans)
    if pvt_segs is None: return _batch_ret(b"" if want_raw else [], [], [], return_counts, return_spans)
    np = _gnp(); m, dt_arr, dp_arr, v0_arr, v1_arr, _ = _parse_pvt_segs_arrays(pvt_segs, strict_caps=strict_caps)
    if not m: return _batch_ret(b"" if want_raw else [], [], [], return_counts, return_spans)
    fits_i16 = np.all((dp_arr >= -32768) & (dp_arr <= 32767), axis=1)
    spans = [] if return_spans else None; counts = [] if return_counts else None
    if bool(np.all(fits_i16)):
        rec = np.empty(m, dtype=np.dtype([("dt", "<u2"), ("flg", "<u2"), ("dp", "<i2", (6,)), ("v0", "<i2", (6,)), ("v1", "<i2", (6,))], align=False))
        rec["dt"], rec["flg"], rec["dp"], rec["v0"], rec["v1"] = dt_arr.astype("<u2"), 0, dp_arr.astype("<i2"), v0_arr, v1_arr
        ru8 = rec.view(np.uint8).reshape(m, 40)
        n_full, rem_k = divmod(m, k_max); fl_full = 8 + 40 * k_max; fl_rem = (8 + 40 * rem_k) if rem_k else 0
        slab = np.empty(n_full * fl_full + fl_rem, dtype=np.uint8)
        if n_full:
            bf = slab[: n_full * fl_full].reshape(n_full, fl_full)
            bf[:, :3], bf[:, 4], bf[:, 5] = (SOF[0], SOF[1], PVT_BATCH), 40 * k_max, 0
            bf[:, 3] = ((np.arange(n_full, dtype=np.uint32) + seq) & 0xFF).astype(np.uint8)
            bf[:, 6 : 6 + 40 * k_max] = ru8[: n_full * k_max].reshape(n_full, 40 * k_max)
        if rem_k:
            br = slab[n_full * fl_full :]
            br[:6] = (SOF[0], SOF[1], PVT_BATCH, (seq + n_full) & 0xFF, 40 * rem_k, 0)
            br[6 : 6 + 40 * rem_k] = ru8[n_full * k_max :].reshape(40 * rem_k)
        dt_l = dt_arr.tolist() if return_spans else None
        with memoryview(slab).cast("B") as mv:
            off = idx = 0
            while idx < m:
                k = k_max if (m - idx) >= k_max else (m - idx); fl = 8 + 40 * k
                c = _ch(mv[off + 2 : off + fl - 2], 0xFFFF); mv[off + fl - 2], mv[off + fl - 1] = c & 0xFF, (c >> 8) & 0xFF
                if counts is not None: counts.append(k)
                if spans is not None: spans.append((off, fl, k, int(sum(dt_l[idx : idx + k]))))
                off += fl; idx += k
        raw = slab.tobytes()
        res = raw if want_raw else [raw[i * fl_full : (i + 1) * fl_full] for i in range(n_full)] + ([raw[n_full * fl_full :]] if rem_k else [])
    else:
        s52, s40 = _st("<I6i6h6h"), _st("<HH6h6h6h")
        dt_l, dp_l, v0_l, v1_l, fit_l = dt_arr.tolist(), dp_arr.tolist(), v0_arr.tolist(), v1_arr.tolist(), fits_i16.tolist()
        slab_ba, frames = bytearray(), ([] if not want_raw else None)
        batch_buf, batch_k, batch_dt, off = bytearray(), 0, 0, 0
        def _emit(kind, pl, k, dt_tot):
            nonlocal off, seq
            fr = frame(kind, seq, pl); fl = len(fr)
            if want_raw: slab_ba.extend(fr)
            else: frames.append(fr)
            if counts is not None: counts.append(k)
            if spans is not None: spans.append((off, fl, k, dt_tot))
            off += fl; seq = (seq + 1) & 0xFF
        for i in range(m):
            dti = int(dt_l[i])
            if fit_l[i]:
                batch_buf.extend(s40.pack(dti, 0, *dp_l[i], *v0_l[i], *v1_l[i])); batch_k += 1; batch_dt += dti
                if batch_k == k_max: _emit(PVT_BATCH, bytes(batch_buf), batch_k, batch_dt); batch_buf.clear(); batch_k = batch_dt = 0
            else:
                if batch_k > 0: _emit(PVT_BATCH, bytes(batch_buf), batch_k, batch_dt); batch_buf.clear(); batch_k = batch_dt = 0
                _emit(PVT, s52.pack(dti, *dp_l[i], *v0_l[i], *v1_l[i]), 1, dti)
        if batch_k > 0: _emit(PVT_BATCH, bytes(batch_buf), batch_k, batch_dt)
        res = bytes(slab_ba) if want_raw else frames
    return _batch_ret(res, counts, spans, return_counts, return_spans)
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
    try: seq = tuple(vals6)
    except TypeError as e: raise ValueError("pvt_q46 vel/acc len") from e
    if len(seq) != 6: raise ValueError("pvt_q46 vel/acc len")
    lo = []; hi = []
    for v in seq:
        if _is_bool(v): raise ValueError("pvt_q46 bool")
        iv = _q46_fin_int(v) if (isinstance(v, float) or type(v).__name__.startswith("float")) else int(v)
        if iv < -(1 << 47) or iv > ((1 << 47) - 1): raise ValueError("pvt_q46 int48 overflow")
        lo.append(iv & 0xFFFFFFFF); h = (iv >> 32) & 0xFFFF
        hi.append(h - 0x10000 if h >= 0x8000 else h)
    return lo, hi
def _q46_fin_int(v, label="pvt_q46"):
    if _is_bool(v): raise ValueError(f"{label} bool")
    fv = float(v)
    if not _isf(fv): raise ValueError(f"{label} non-finite")
    return int(round(fv))
def pvt_q46_payload(*args, out=None, strict_caps: bool = False, **kwargs):
    s = _st("<HH6h6h6I6h6I6h6i")
    if not args and kwargs: args, kwargs = (kwargs,), {}
    if len(args) == 1 and not kwargs:
        seg = args[0]
        if isinstance(seg, dict) and ("vel_q46" in seg or "vel_lo" in seg):
            ds_in, spm_in, dp_in, jrk_in = seg["dt_slots"], seg.get("safe_feed_permille", 1000), seg["dp"], seg["jrk_q46"]
            v1q = _norm_i6(seg["v1_raw"], "pvt_q46 v1_raw", -32768, 32767) if "v1_raw" in seg else [_clip_vel_q(x) for x in _fin_f6(seg.get("v1", seg.get("v1_step_s", (0.0,) * 6)), "pvt_q46 v1")]
            vlo, vhi = (_norm_i6(seg["vel_lo"], "vel_lo", 0, 0xFFFFFFFF), _norm_i6(seg["vel_hi"], "vel_hi", -32768, 32767)) if ("vel_lo" in seg and "vel_hi" in seg) else _split_i48_pair(seg["vel_q46"])
            alo, ahi = (_norm_i6(seg["acc_lo"], "acc_lo", 0, 0xFFFFFFFF), _norm_i6(seg["acc_hi"], "acc_hi", -32768, 32767)) if ("acc_lo" in seg and "acc_hi" in seg) else _split_i48_pair(seg["acc_q46"])
        else:
            np = _gnp(); _, dt_a, dp_a, v0_a, v1_a, _ = _parse_pvt_segs_arrays([seg], strict_caps=strict_caps)
            spm_a, vq_a, aq_a, jq_a = _precompute_q46_from_parsed(np, dt_a, dp_a, v0_a, v1_a)
            ds_in, spm_in, dp_in, v1q, jrk_in = int(dt_a[0]), int(spm_a[0]), dp_a[0].tolist(), v1_a[0].tolist(), jq_a[0].tolist()
            vlo, vhi = _split_i48_pair(vq_a[0].tolist()); alo, ahi = _split_i48_pair(aq_a[0].tolist())
    elif len(args) in (7, 9) and not kwargs:
        ds_in, spm_in, dp_in, v1_in = args[:4]
        v1q = _norm_i6(v1_in, "pvt_q46 v1_raw", -32768, 32767)
        if len(args) == 7: vlo, vhi = _split_i48_pair(args[4]); alo, ahi = _split_i48_pair(args[5]); jrk_in = args[6]
        else: vlo, vhi, alo, ahi, jrk_in = _norm_i6(args[4], "vel_lo", 0, 0xFFFFFFFF), _norm_i6(args[5], "vel_hi", -32768, 32767), _norm_i6(args[6], "acc_lo", 0, 0xFFFFFFFF), _norm_i6(args[7], "acc_hi", -32768, 32767), args[8]
    else: raise ValueError("pvt_q46_payload invalid arguments")
    ds, spm = _q46_fin_int(ds_in, "pvt_q46 dt_slots"), _q46_fin_int(spm_in, "pvt_q46 safe_feed_permille")
    if not (800 <= ds <= 24000): raise ValueError("pvt_q46 dt_slots must be in [800, 24000]")
    spm = 50 if spm < 50 else (1500 if spm > 1500 else spm)
    dpi, jrk = _norm_i6(dp_in, "pvt_q46 dp", -32768, 32767), _norm_i6(jrk_in, "jrk_q46", -2147483648, 2147483647)
    if len(v1q) != 6 or any(x < -32768 or x > 32767 for x in v1q): raise ValueError("pvt_q46 v1_raw")
    if any(abs((h << 32) | l) > (1 << 44) for l, h in zip(alo, ahi)): raise ValueError("pvt_q46 acc_q46 exceeds 2^44")
    if strict_caps:
        for i in range(6):
            cap_hz, cap_v1, cap_vq = (200000, 32160, ((1 << 46) * 201) // 400) if i < 3 else (50000, 8040, ((1 << 46) * 202) // 1600)
            if abs(dpi[i]) * 400000 > cap_hz * ds or abs(v1q[i]) > cap_v1 or abs((vhi[i] << 32) | vlo[i]) > cap_vq:
                raise ValueError("pvt_q46 strict_caps exceeded")
    if out is not None: s.pack_into(out, 0, ds, spm, *dpi, *v1q, *vlo, *vhi, *alo, *ahi, *jrk); return out
    return s.pack(ds, spm, *dpi, *v1q, *vlo, *vhi, *alo, *ahi, *jrk)
def unpack_pvt_q46_payload(p):
    if len(p) != 124: raise ValueError("pvt_q46")
    r = _st("<HH6h6h6I6h6I6h6i").unpack_from(p, 0)
    vlo, vhi, alo, ahi, jrk = r[14:20], r[20:26], r[26:32], r[32:38], r[38:44]
    vq = tuple(((int(h) << 32) | int(l)) for l, h in zip(vlo, vhi))
    aq = tuple(((int(h) << 32) | int(l)) for l, h in zip(alo, ahi))
    inv = 1.0 / PVT_VEL_SCALE
    return {"dt_slots": r[0], "safe_feed_permille": r[1], "dp": r[2:8], "v1_raw": r[8:14], "v1_step_s": tuple(v * inv for v in r[8:14]), "vel_lo": vlo, "vel_hi": vhi, "acc_lo": alo, "acc_hi": ahi, "vel_q46": vq, "acc_q46": aq, "jrk_q46": jrk}
def _build_q46_frame_array(np, m, seq_arr_u16, dt_a, spm_a, dp_a, v1_a, vlo_a, vhi_a, alo_a, ahi_a, jq_a):
    lut16_sw, fr_dt = _get_q46_vec_tables(np)
    fr = np.empty(m, dtype=fr_dt); u16 = fr.view("<u2").reshape(m, 66)
    u16[:, 0], u16[:, 1], u16[:, 2] = 0x5AA5, 0x2A | (seq_arr_u16 << 8), 124
    fr["dt"], fr["spm"], fr["dp"], fr["v1"] = dt_a, spm_a, dp_a, v1_a
    fr["vlo"], fr["vhi"], fr["alo"], fr["ahi"], fr["jrk"] = vlo_a, vhi_a, alo_a, ahi_a, jq_a
    _vec_crc16_u16(np, u16, lut16_sw)
    return fr
def _as_i64(np, x):
    a = x if isinstance(x, np.ndarray) else np.asarray(x)
    if a.dtype == np.bool_ or a.dtype == object: raise ValueError("invalid bool/object dtype")
    if np.issubdtype(a.dtype, np.floating):
        if not bool(np.all(np.isfinite(a))) or not bool(np.all(np.abs(a) <= 9.0e18)): raise ValueError("pvt_q46 non-finite")
        return np.rint(a).astype(np.int64)
    if a.dtype == np.uint64:
        if a.size and int(a.max()) > 0x7FFFFFFFFFFFFFFF: raise ValueError("pvt_q46 uint64 overflow")
        return a.astype(np.int64)
    if not np.issubdtype(a.dtype, np.integer): raise ValueError("invalid dtype")
    return a
def _q46_split_u4i2(np, arr):
    a64 = arr.astype(np.int64, copy=False)
    return a64.astype("<u4"), np.clip(a64 >> 32, -32768, 32767).astype("<i2")
def _q46_fit_check(np, dp_a, vq_a, aq_a, jq_a):
    lo48, hi48, lim44 = -(1 << 47), (1 << 47) - 1, (1 << 44)
    ok = (
        int(dp_a.min()) >= -32768 and int(dp_a.max()) <= 32767
        and int(vq_a.min()) >= lo48 and int(vq_a.max()) <= hi48
        and int(aq_a.min()) >= -lim44 and int(aq_a.max()) <= lim44
        and int(jq_a.min()) >= -2147483648 and int(jq_a.max()) <= 2147483647
    )
    if ok: return True, None
    return False, (
        np.all((dp_a >= -32768) & (dp_a <= 32767), axis=1)
        & np.all((vq_a >= lo48) & (vq_a <= hi48), axis=1)
        & np.all((aq_a >= -lim44) & (aq_a <= lim44), axis=1)
        & np.all((jq_a >= -2147483648) & (jq_a <= 2147483647), axis=1)
    )
def pack_pvt_q46_frames(q46_or_pvt_segs, *, start_seq=0, as_bytes=False, return_counts=False, return_spans=False, strict_caps: bool = False):
    seq, want_raw = _seq(start_seq), bool(as_bytes or return_spans)
    if q46_or_pvt_segs is None: return _batch_ret(b"" if want_raw else [], [], [], return_counts, return_spans)
    np = _gnp()
    from itertools import repeat as _rep
    fits = v0_arr = None
    if isinstance(q46_or_pvt_segs, dict) and "dt_slots" in q46_or_pvt_segs:
        d = q46_or_pvt_segs; dt_arr = _as_i64(np, d["dt_slots"])
        if dt_arr.ndim != 1: raise ValueError("pvt_q46 dt_slots shape")
        m = int(len(dt_arr))
        if not m: return _batch_ret(b"" if want_raw else [], [], [], return_counts, return_spans)
        if int(dt_arr.min()) < 800 or int(dt_arr.max()) > 24000: raise ValueError("pvt_q46 dt_slots must be in [800, 24000]")
        dp_arr = _as_i64(np, d["dp"])
        if dp_arr.ndim != 2 or dp_arr.shape != (m, 6): raise ValueError("pvt_q46 dp shape")
        if int(dp_arr.min()) < -2147483648 or int(dp_arr.max()) > 2147483647: raise ValueError("pvt dp exceeds int32 range")
        if "safe_feed_permille" in d:
            spm_arr = _as_i64(np, d["safe_feed_permille"])
            if spm_arr.ndim != 1 or spm_arr.shape != (m,): raise ValueError("pvt_q46 safe_feed_permille shape")
            if int(spm_arr.min()) < 50 or int(spm_arr.max()) > 1500: spm_arr = np.clip(spm_arr, 50, 1500)
        else: spm_arr = np.full(m, 1500, dtype="<u2")
        v0_in = d.get("v0_raw"); v0_i64 = _as_i64(np, v0_in) if v0_in is not None else None
        if v0_i64 is not None and (v0_i64.ndim != 2 or v0_i64.shape != (m, 6)): raise ValueError("pvt_q46 v0_raw shape")
        v1_in = d["v1_raw"]; v1_arr = _as_i64(np, v1_in)
        if v1_arr.ndim != 2 or v1_arr.shape != (m, 6): raise ValueError("pvt_q46 v1_raw shape")
        if strict_caps: _check_pvt_strict_caps(np, dt_arr, dp_arr, v0_in, v1_in, vel_is_raw=True)
        if int(v1_arr.min()) < -32000 or int(v1_arr.max()) > 32000: v1_arr = np.clip(v1_arr, -32000, 32000).astype("<i2")
        elif v1_arr.dtype != np.dtype("<i2"): v1_arr = v1_arr.astype("<i2")
        jq_arr = _as_i64(np, d["jrk_q46"])
        if jq_arr.ndim != 2 or jq_arr.shape != (m, 6): raise ValueError("pvt_q46 jrk_q46 shape")
        vq_arr = d.get("vel_q46"); aq_arr = d.get("acc_q46")
        has_split = all(k in d for k in ("vel_lo", "vel_hi", "acc_lo", "acc_hi"))
        if has_split:
            vlo_a, vhi_a = _as_i64(np, d["vel_lo"]), _as_i64(np, d["vel_hi"])
            alo_a, ahi_a = _as_i64(np, d["acc_lo"]), _as_i64(np, d["acc_hi"])
            if any(a.ndim != 2 or a.shape != (m, 6) for a in (vlo_a, vhi_a, alo_a, ahi_a)): raise ValueError("pvt_q46 split shape")
            if int(vlo_a.min()) < 0 or int(vlo_a.max()) > 0xFFFFFFFF or int(alo_a.min()) < 0 or int(alo_a.max()) > 0xFFFFFFFF: raise ValueError("pvt_q46 lo u32")
            if int(vhi_a.min()) < -32768 or int(vhi_a.max()) > 32767 or int(ahi_a.min()) < -32768 or int(ahi_a.max()) > 32767: raise ValueError("pvt_q46 hi i16")
            vlo_arr, vhi_arr = vlo_a.astype("<u4"), vhi_a.astype("<i2")
            alo_arr, ahi_arr = alo_a.astype("<u4"), ahi_a.astype("<i2")
            if vq_arr is not None:
                vq_arr = _as_i64(np, vq_arr)
                if vq_arr.ndim != 2 or vq_arr.shape != (m, 6): raise ValueError("pvt_q46 vel_q46 shape")
            if aq_arr is not None:
                aq_arr = _as_i64(np, aq_arr)
                if aq_arr.ndim != 2 or aq_arr.shape != (m, 6): raise ValueError("pvt_q46 acc_q46 shape")
        else:
            if vq_arr is None or aq_arr is None: raise ValueError("pvt_q46 missing vel_q46/acc_q46")
            vq_arr, aq_arr = _as_i64(np, vq_arr), _as_i64(np, aq_arr)
            if vq_arr.ndim != 2 or vq_arr.shape != (m, 6) or aq_arr.ndim != 2 or aq_arr.shape != (m, 6): raise ValueError("pvt_q46 vel/acc shape")
            vlo_arr, vhi_arr = _q46_split_u4i2(np, vq_arr); alo_arr, ahi_arr = _q46_split_u4i2(np, aq_arr)
        vq_chk = ((vhi_arr.astype(np.int64) << 32) | vlo_arr.astype(np.int64)) if has_split else np.asarray(vq_arr, dtype=np.int64)
        aq_chk = ((ahi_arr.astype(np.int64) << 32) | alo_arr.astype(np.int64)) if has_split else np.asarray(aq_arr, dtype=np.int64)
        if strict_caps:
            cap_q46 = np.array((((1 << 46) * 201) // 400,) * 3 + (((1 << 46) * 202) // 1600,) * 3, dtype=np.int64)
            if bool(np.any((vq_chk < -cap_q46) | (vq_chk > cap_q46))):
                raise ValueError("pvt strict_caps: |vel_q46| exceeds axis cap (K1..K3<=200kHz, K4..K6<=50kHz)")
        all_fit, fits = _q46_fit_check(np, dp_arr, vq_chk, aq_chk, jq_arr)
        fw_in = d.get("fits_q46_wire")
        if isinstance(fw_in, np.ndarray) and fw_in.dtype == np.bool_ and fw_in.ndim == 1 and len(fw_in) == m:
            if all_fit:
                if not bool(fw_in.all()): all_fit, fits = False, fw_in
            else:
                fits = fits & fw_in; all_fit = bool(fits.all())
        if not all_fit and v0_i64 is not None:
            v0_arr = np.clip(v0_i64, -32000, 32000).astype("<i2")
    else:
        m, dt_arr, dp_arr, v0_arr, v1_arr, _ = _parse_pvt_segs_arrays(q46_or_pvt_segs, strict_caps=strict_caps)
        if not m: return _batch_ret(b"" if want_raw else [], [], [], return_counts, return_spans)
        spm_arr, vq_arr, aq_arr, jq_arr = _precompute_q46_from_parsed(np, dt_arr, dp_arr, v0_arr, v1_arr)
        vlo_arr, vhi_arr = _q46_split_u4i2(np, vq_arr); alo_arr, ahi_arr = _q46_split_u4i2(np, aq_arr)
        all_fit, fits = _q46_fit_check(np, dp_arr, vq_arr, aq_arr, jq_arr)
    counts = [1] * m if return_counts else None
    if all_fit:
        seq_u16 = (np.arange(m, dtype=np.uint16) + seq) & 0xFF
        fr = _build_q46_frame_array(np, m, seq_u16, dt_arr, spm_arr, dp_arr, v1_arr, vlo_arr, vhi_arr, alo_arr, ahi_arr, jq_arr)
        fl = 132; raw = fr.tobytes()
        spans = list(zip(range(0, m * fl, fl), _rep(fl, m), _rep(1, m), dt_arr.tolist())) if return_spans else None
        res = raw if want_raw else [raw[i * fl : (i + 1) * fl] for i in range(m)]
    else:
        s52 = _st("<I6i6h6h"); fit_idx = np.flatnonzero(fits); n_fit = int(len(fit_idx))
        fit_raw = _build_q46_frame_array(np, n_fit, (fit_idx.astype(np.uint16) + seq) & 0xFF, dt_arr[fit_idx], spm_arr[fit_idx], dp_arr[fit_idx], v1_arr[fit_idx], vlo_arr[fit_idx], vhi_arr[fit_idx], alo_arr[fit_idx], ahi_arr[fit_idx], jq_arr[fit_idx]).tobytes() if n_fit > 0 else b""
        dt_l, dp_l, v1_l, fit_l = dt_arr.tolist(), dp_arr.tolist(), v1_arr.tolist(), fits.tolist()
        v0_l = v0_arr.tolist() if v0_arr is not None else None
        vq_l = (np.asarray(vq_arr, dtype=np.int64) if vq_arr is not None else ((vhi_arr.astype(np.int64) << 32) | vlo_arr.astype(np.int64))).tolist()
        aq_l = (np.asarray(aq_arr, dtype=np.int64) if aq_arr is not None else ((ahi_arr.astype(np.int64) << 32) | alo_arr.astype(np.int64))).tolist()
        jq_l = jq_arr.tolist()
        slab_ba, spans, frames = bytearray(), ([] if return_spans else None), ([] if not want_raw else None)
        off = k_fit = 0
        for i in range(m):
            dti = int(dt_l[i])
            if fit_l[i]: fr_b = fit_raw[k_fit * 132 : (k_fit + 1) * 132]; k_fit += 1
            else:
                v0_row = v0_l[i] if v0_l is not None else [max(-32000, min(32000, int(round((vq_l[i][j] - 0.5 * aq_l[i][j] + (1.0 / 3.0) * jq_l[i][j]) * (64000.0 / float(1 << 46)))))) for j in range(6)]
                fr_b = frame(PVT, (seq + i) & 0xFF, s52.pack(dti, *dp_l[i], *v0_row, *v1_l[i]))
            fl = len(fr_b)
            if want_raw: slab_ba.extend(fr_b)
            else: frames.append(fr_b)
            if spans is not None: spans.append((off, fl, 1, dti))
            off += fl
        res = bytes(slab_ba) if want_raw else frames
    return _batch_ret(res, counts, spans, return_counts, return_spans)
def unpack_status_from(buf, off=0, record_size=None):
    if _is_bool(off) or off < 0: raise ValueError("status")
    bl = len(buf) - off
    if record_size not in (None, 56, 57): raise ValueError("status")
    if record_size == 56:
        if bl < 56: raise ValueError("status")
        r, raw_ver = _st("<IBB6i6iH").unpack_from(buf, off), 0
    elif record_size == 57:
        if bl < 57: raise ValueError("status")
        r = _st("<IBB6i6iHB").unpack_from(buf, off); raw_ver = r[16]
    elif bl >= 57: r = _st("<IBB6i6iHB").unpack_from(buf, off); raw_ver = r[16]
    elif bl >= 56: r, raw_ver = _st("<IBB6i6iH").unpack_from(buf, off), 0
    else: raise ValueError("status")
    ver, ebyp = raw_ver & 0x7F, bool(raw_ver & 0x80)
    aux = (r[15] >> 8) & 0xFF
    flg, flt = r[1], r[2]; on = bool(flg & 1)
    if ver >= 10:
        q, drv, bm = r[15] & 0x1F, (((r[15] >> 5) & 0x07) | (aux & 0x38)), (aux & 0x03)
    else:
        q, drv, bm = r[15] & 0xFF, ((aux & 0x3B) if ver else 0), ((aux & 0x03) if ver else 0)
    rx_ovf = bool((aux & 0x04) or (ver == 0 and (aux & 0x02) and flg == 0 and flt == 0 and r[0] == 0))
    brk = bool(r[15] & 0x8000) if ver >= 9 else (on if ver >= 1 else (bool(r[15] & 0x8000) or on))
    byp = bool(r[15] & 0x4000) if ver >= 10 else None
    mp = bool(on and brk and (((flg & 0x20) != 0) or (((flg & 0x14) == 0) and ((flt & 0xC0) == 0) and (bool(byp) or ((flt & 0x3F) == 0)))))
    return dict(uptime_ms=r[0], flags=flg, faults=flt, alarm_mask=flt & 0x3F, estop_tripped=bool(flt & FAULT_ESTOP_BIT), enc_fault_latched=bool(flt & FAULT_ENC_BIT), driver_mask=drv, on_enabled=on, armed=on, encoder=r[3:9], commanded=r[9:15], queued=q, queue=q, bench_output_mode=bm, alarm_bypassed=byp, estop_bypass=ebyp, estop_bypassed=ebyp, brake_released=brk, rx_overflow=rx_ovf, motion_permitted=mp, firmware_version=ver)
def parse_status(p):
    if len(p) not in (56, 57): raise ValueError("status")
    return unpack_status_from(p, 0)
def unpack_rx_diagnostics_from(buf, off=0, *, strict_magic=False):
    if _is_bool(off) or off < 0 or len(buf) - off < 120: raise ValueError("diag")
    r = _st("<10I16s16I").unpack_from(buf, off); p1, p2 = (r[13] == PFR1_MAGIC), (r[21] == PFR2_MAGIC)
    if strict_magic and not (p1 and p2): raise ValueError("magic")
    d = dict(zip(_DIAG_KEYS, r))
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
    d["dma_route_result"] = r[11] & 0xFFFF
    d["dma_engine_result"] = r[12] & 0xFFFF
    d["wcet_last_us"] = d["lqr_wcet_last_us"] = (r[11] >> 16) & 0xFFFF
    d["wcet_max_us"] = d["lqr_wcet_max_us"] = (r[12] >> 16) & 0xFFFF
    d["tick_ms"], d["system_core_clock_hz"], d["pfr1_valid"], d["pfr2_valid"], d["dma_qualified"], d["run_aborted"], d["run_clean_completion"] = r[14], r[19], p1, p2, (d["dma_route_result"] == 1 and d["dma_engine_result"] == 1), (r[26] == 0xFFFFFFFF), (r[25] > 0 and r[26] == 1)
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
    v0 = (mv[56] & 0x7F) if tl >= 57 else 0
    v57_ver = (n57 >= 1) and (1 <= v0 <= 127) and all((mv[k * 57 + 56] & 0x7F) == v0 for k in range(1, n57))
    v57_per = (n57 >= 2) and (mv[:57] == mv[57:114]) and (tl < 112 or mv[:56] != mv[56:112])
    is_57 = v57_ver or v57_per
    if tl % 57 == 0 and tl % 56 == 0: return 57 if is_57 else 56
    if tl % 57 == 0: return 57 if is_57 else 56
    if tl % 56 == 0: return 56
    return 57 if (is_57 and (tl % 57) <= (tl % 56)) else 56
def parse_status_batch(buf, offset=0, count=None, as_arrays=False, out=None, record_size=None):
    global _SD, _LD, _AM
    if _is_bool(offset) or offset < 0: raise ValueError("status")
    mv = memoryview(buf)[offset:]; tl = len(mv)
    if tl < 56: return {} if as_arrays else []
    isz = _detect_status_record_size(mv, tl, record_size)
    full = (isz == 57); n = (tl // isz) if count is None else min(tl // isz, count)
    if n <= 0: return {} if as_arrays else []
    u = mv[: n * isz]
    if as_arrays:
        np = _gnp()
        if _SD is None or _LD is None or _AM is None:
            with _EXT_LOCK:
                if _SD is None or _LD is None or _AM is None:
                    _LD = np.dtype([("u", "<u4"), ("fg", "u1"), ("ft", "u1"), ("e", "<i4", (6,)), ("c", "<i4", (6,)), ("rq", "<u2")], align=False)
                    _AM = (1 << np.arange(6, dtype=np.uint8)).astype(np.uint8)
                    _SD = np.dtype([("u", "<u4"), ("fg", "u1"), ("ft", "u1"), ("e", "<i4", (6,)), ("c", "<i4", (6,)), ("rq", "<u2"), ("v", "u1")], align=False)
        rec = np.frombuffer(u, dtype=_SD if full else _LD, count=n); rq, flt, fg = rec["rq"], rec["ft"], rec["fg"]
        if full:
            raw_v = rec["v"].astype(np.uint8, copy=False)
            ver_arr = (raw_v & 0x7F).astype(np.uint8, copy=False)
            ebyp_arr = (raw_v & 0x80) != 0
            brk = np.where(ver_arr >= 9, (rq & 0x8000) != 0, np.where(ver_arr >= 1, (fg & 1) != 0, ((rq & 0x8000) != 0) | ((fg & 1) != 0)))
        else:
            ver_arr = np.zeros(n, dtype=np.uint8)
            ebyp_arr = np.zeros(n, dtype=bool)
            brk = ((rq & 0x8000) != 0) | ((fg & 1) != 0)
        qv = np.where(ver_arr >= 10, rq & 0x1F, rq & 0xFF).astype(np.uint8)
        byp = (ver_arr >= 10) & ((rq & 0x4000) != 0)
        bm = np.where(ver_arr >= 1, (rq >> 8) & 0x03, 0).astype(np.uint8)
        drv = np.where(ver_arr >= 10, ((rq >> 5) & 0x07) | ((rq >> 8) & 0x38), np.where(ver_arr >= 1, (rq >> 8) & 0x3B, 0)).astype(np.uint8)
        rx_ovf = ((rq & 0x0400) != 0) | ((ver_arr == 0) & ((rq & 0x0200) != 0) & (fg == 0) & (flt == 0) & (rec["u"] == 0))
        return {"uptime_ms": rec["u"], "flags": fg, "faults": flt, "estop_tripped": (flt & FAULT_ESTOP_BIT) != 0, "enc_fault_latched": (flt & FAULT_ENC_BIT) != 0, "encoder": rec["e"], "commanded": rec["c"], "queued": qv, "queue": qv, "driver_mask": drv, "bench_output_mode": bm, "alarm_bypassed": byp, "estop_bypass": ebyp_arr, "estop_bypassed": ebyp_arr, "brake_released": brk, "rx_overflow": rx_ovf, "axis_alarm": (flt[:, None] & _AM) != 0, "motion_permitted": ((fg & 1) != 0) & brk & (((fg & 0x20) != 0) | (((fg & 0x14) == 0) & ((flt & 0xC0) == 0) & (byp | ((flt & 0x3F) == 0)))), "firmware_version": ver_arr, "count": n}
    class _StatusBatchList(list):
        def __getitem__(self, k):
            if isinstance(k, str): return [d.get(k) for d in self]
            return super().__getitem__(k)
    res = _StatusBatchList(unpack_status_from(u, i * isz, record_size=isz) for i in range(n))
    if isinstance(out, list): out.extend(res); return out
    return res

STM32_USB_VID = 0x0483
STM32_USB_PIDS = (0x374B, 0x374E, 0x374F, 0x3752, 0x3753, 0x3754, 0x5740)

def scan_com_ports(*, include_details=False, comports_fn=None):
    if comports_fn is None:
        from serial.tools import list_ports as _lp
        comports_fn = _lp.comports
    ports, details, descriptions, preferred, best_score = [], [], {}, None, -1
    for p in comports_fn():
        dev = str(getattr(p, "device", p))
        vid, pid = getattr(p, "vid", None), getattr(p, "pid", None)
        desc = getattr(p, "description", "") or ""
        ports.append(dev); descriptions[dev] = desc; dl = desc.lower()
        if vid == STM32_USB_VID: score = 100 if pid in STM32_USB_PIDS else 80
        elif any(t in dl for t in ("stm32", "stlink", "st-link", "virtual com")): score = 70
        elif any(t in dl for t in ("cp210", "ch340", "ftdi", "uart", "serial")): score = 50
        elif desc and desc != "n/a": score = 10
        else: score = 0
        if score > best_score: best_score, preferred = score, dev
        details.append(f"{dev} ({desc})" if (desc and desc != dev and desc != "n/a") else dev)
    return {"ports": ports, "preferred": preferred, "details": details, "descriptions": descriptions} if include_details else ports

def pack_ping(seq=0): return frame(PING, _seq(seq), b"")
def pack_app_version_query(seq=0): return frame(APP_VERSION_QUERY, _seq(seq), b"")
def pack_stop(seq=0): return frame(STOP, _seq(seq), b"")
def arm_payload(enabled=True): return b"\x01" if enabled else b"\x00"
def pack_arm(enabled=True, seq=0): return frame(ARM, _seq(seq), arm_payload(enabled))
def brake_payload(release=False): return b"\x01" if release else b"\x00"
def bypass_payload(enabled=True): return b"\x01" if enabled else b"\x00"
def estop_bypass_payload(enabled=True):
    if _is_bool(enabled): return b"\x01" if bool(enabled) else b"\x00"
    iv = _nb_i(enabled, "ESTOP_BYPASS")
    if iv not in (0, 1): raise ValueError("ESTOP_BYPASS")
    return b"\x01" if iv else b"\x00"
def pack_estop_bypass(enabled=True, seq=0): return frame(ESTOP_BYPASS, _seq(seq), estop_bypass_payload(enabled))
def driver_states_to_mask(states):
    if _is_bool(states): raise ValueError("driver_mask")
    if isinstance(states, int) or (hasattr(states, "__index__") and getattr(states, "ndim", 0) == 0):
        m = int(states)
        if not (0 <= m <= ALL_DRIVERS_MASK): raise ValueError(f"driver_mask phải nằm trong 0..0x3F (nhận {states!r})")
        return m
    try: seq_st = tuple(states)
    except TypeError as e: raise ValueError("driver_mask") from e
    if len(seq_st) != 6: raise ValueError(f"Cần đủ 6 trạng thái EN1..EN6 (nhận {len(seq_st)})")
    mask = 0
    for i, st in enumerate(seq_st):
        if bool(st): mask |= (1 << i)
    return mask
def driver_mask_to_states(mask): m = _nb_i(mask, "driver_mask") & ALL_DRIVERS_MASK; return tuple(bool((m >> i) & 1) for i in range(6))
def toggle_driver_mask_bit(current_mask, axis_idx, enabled=None):
    idx = _nb_i(axis_idx, "axis_idx")
    if not (0 <= idx < 6): raise ValueError(f"axis_idx phải nằm trong 0..5 cho EN1..EN6 (nhận {axis_idx!r})")
    m, bit = driver_states_to_mask(current_mask), 1 << idx
    return ((m ^ bit) if enabled is None else ((m | bit) if bool(enabled) else (m & ~bit))) & ALL_DRIVERS_MASK
def enable_payload(driver_mask=ALL_DRIVERS_MASK): return bytes((driver_states_to_mask(driver_mask),))
def pack_enable(driver_mask=ALL_DRIVERS_MASK, seq=0): return frame(ENABLE, _seq(seq), enable_payload(driver_mask))
def pack_enable_axis(axis_idx, enabled=None, current_mask=0, *, seq=0):
    nm = toggle_driver_mask_bit(current_mask, axis_idx, enabled=enabled)
    return pack_enable(nm, seq=seq), nm
def decode_axis_alarms(status_or_faults, *, bypassed=None):
    if isinstance(status_or_faults, (bytes, bytearray, memoryview)):
        st = parse_status(status_or_faults)
        raw_flt = int(st.get("faults", 0))
        eff_byp = bool(st.get("alarm_bypassed", False)) if bypassed is None else bool(bypassed)
    elif isinstance(status_or_faults, dict):
        if "faults" in status_or_faults: raw_flt = int(status_or_faults["faults"])
        else:
            raw_flt = int(status_or_faults.get("alarm_mask", 0)) & 0x3F
            if status_or_faults.get("estop_tripped"): raw_flt |= FAULT_ESTOP_BIT
            if status_or_faults.get("enc_fault_latched"): raw_flt |= FAULT_ENC_BIT
        eff_byp = bool(status_or_faults.get("alarm_bypassed", False)) if bypassed is None else bool(bypassed)
    else:
        raw_flt = int(status_or_faults or 0) & 0xFF
        eff_byp = bool(bypassed) if bypassed is not None else False
    mask6 = raw_flt & 0x3F
    raw_6 = tuple(bool((mask6 >> i) & 1) for i in range(6))
    eff_6 = (False,) * 6 if eff_byp else raw_6
    axes = tuple(i + 1 for i in range(6) if raw_6[i])
    return {
        "faults": raw_flt, "alarm_mask": mask6, "joint_alarms": raw_6, "effective_alarms": eff_6,
        "alarmed_axes": axes, "alarm_labels": tuple(f"K{i}" for i in axes),
        "estop_tripped": bool(raw_flt & FAULT_ESTOP_BIT), "enc_fault_latched": bool(raw_flt & FAULT_ENC_BIT),
        "bypassed": eff_byp, "has_blocking_fault": bool((raw_flt & ~0x3F) if eff_byp else raw_flt),
    }
def _pos_f(v, lbl):
    if _is_bool(v): raise ValueError(lbl)
    try: fv = float(v)
    except (TypeError, ValueError, OverflowError) as e: raise ValueError(lbl) from e
    if not _isf(fv) or fv <= 0.0: raise ValueError(lbl)
    return fv
def _resolve_joint_limits_and_scales(scales=None, *, ppr=None, k6_ppr=None):
    from . import thong_so_robot as _tsr
    q_min, q_max = tuple(float(x) for x in _tsr.Q_MIN_DO), tuple(float(x) for x in _tsr.Q_MAX_DO)
    if scales is not None:
        sc = tuple(_pos_f(x, "scales") for x in scales)
        if len(sc) != 6: raise ValueError("scales phải gồm 6 hệ số steps/deg dương hữu hạn")
    else:
        if ppr is None: ppr6 = (float(_tsr.MOTOR_PULSES_PER_REV),) * 6
        elif isinstance(ppr, (bool, int, float, str)) or _is_bool(ppr): ppr6 = (_pos_f(ppr, "ppr"),) * 6
        else:
            try: raw = tuple(ppr)
            except TypeError: ppr6 = (_pos_f(ppr, "ppr"),) * 6
            else:
                if len(raw) != 6: raise ValueError("ppr phải có 6 phần tử")
                ppr6 = tuple(_pos_f(x, "ppr") for x in raw)
        if k6_ppr is not None: ppr6 = ppr6[:5] + (_pos_f(k6_ppr, "k6_ppr"),)
        sc = tuple(float(x) for x in _tsr.step_scales(ppr6))
    return q_min, q_max, sc, _tsr

def _coerce_6_deg(seq_vals, label, limits=None):
    try: raw_seq = list(seq_vals)
    except TypeError as exc: raise ValueError(f"{label} phải gồm đủ 6 góc khớp K1..K6") from exc
    if len(raw_seq) != 6: raise ValueError(f"{label} cần đủ 6 góc khớp K1..K6 (nhận {len(raw_seq)})")
    out = []
    for i, rv in enumerate(raw_seq):
        if _is_bool(rv): raise ValueError(f"{label} trục K{i + 1} không hợp lệ ({rv!r})")
        if isinstance(rv, str):
            s = rv.strip().replace(",", ".")
            if not s: raise ValueError(f"Ô góc trục K{i + 1} đang để trống")
            try: vf = float(s)
            except ValueError as exc: raise ValueError(f"{label} trục K{i + 1} không phải số hợp lệ ({rv!r})") from exc
        else:
            try: vf = float(rv)
            except (TypeError, ValueError) as exc: raise ValueError(f"{label} trục K{i + 1} không hợp lệ ({rv!r})") from exc
        if not _isf(vf): raise ValueError(f"{label} trục K{i + 1} không hữu hạn ({rv!r})")
        if limits is not None and not (limits[0][i] <= vf <= limits[1][i]):
            raise ValueError(f"Góc trục K{i + 1} = {vf:.4f}° vượt giới hạn khớp [{limits[0][i]:g}°, {limits[1][i]:g}°]")
        out.append(vf)
    return tuple(out)

def validate_joint_angles_deg(angles_deg, *, check_limits=True):
    limits = _resolve_joint_limits_and_scales()[:2] if check_limits else None
    return _coerce_6_deg(angles_deg, "Góc", limits=limits)

def angles_to_origin_steps(angles_deg, scales=None, *, ppr=None, k6_ppr=None, validate_limits=True):
    q_cur = validate_joint_angles_deg(angles_deg, check_limits=validate_limits)
    _, _, sc, _ = _resolve_joint_limits_and_scales(scales, ppr=ppr, k6_ppr=k6_ppr)
    steps = tuple(int(round(q_cur[i] * sc[i])) for i in range(6))
    return q_cur, steps

def pack_home_angles(angles_deg, *, seq=0, scales=None, ppr=None, k6_ppr=None, validate_limits=True):
    q_cur, origin_steps = angles_to_origin_steps(
        angles_deg, scales=scales, ppr=ppr, k6_ppr=k6_ppr, validate_limits=validate_limits
    )
    return pack_home(seq=_seq(seq), origin_steps=origin_steps), origin_steps, q_cur

def _unwrap_and_unpack(payload, expected_kind, expected_len, fmt, label):
    with memoryview(payload) as mv:
        n = len(mv); off = 0
        if n == expected_len + 8 and mv[0] == 0xA5 and mv[1] == 0x5A and mv[2] == expected_kind:
            hdr_len = mv[4] | (mv[5] << 8)
            if hdr_len != expected_len:
                raise ValueError(f"{label} header length mismatch: {hdr_len} != {expected_len}")
            if _ch(mv[2 : 6 + expected_len], 0xFFFF) != (mv[6 + expected_len] | (mv[7 + expected_len] << 8)):
                raise ValueError(f"{label} CRC mismatch")
            off = 6; n = expected_len
        if n != expected_len:
            raise ValueError(f"{label} yêu cầu payload {expected_len} byte (nhận {n})")
        return _st(fmt).unpack_from(mv, off)

def pack_get_disconnect_pose(seq=0): return frame(GET_DISCONNECT_POSE, _seq(seq), b"")
def pack_clear_disconnect_pose(seq=0): return frame(CLEAR_DISCONNECT_POSE, _seq(seq), b"")
def disconnect_pose_payload(valid, steps, enc): return _st("<B6i6i").pack(1 if valid else 0, *_norm_i6(steps, "DISCONNECT_POSE", -2147483648, 2147483647), *_norm_i6(enc, "DISCONNECT_POSE", -2147483648, 2147483647))
def pack_disconnect_pose_reply(valid, steps, enc, *, seq=0): return frame(DISCONNECT_POSE, _seq(seq), disconnect_pose_payload(valid, steps, enc))

def decode_disconnect_pose_payload(payload, *, scales=None, ppr=None, k6_ppr=None, origin_deg=None, enc_cpr=None):
    u = _unwrap_and_unpack(payload, DISCONNECT_POSE, DISCONNECT_POSE_PAYLOAD_SIZE, "<B6i6i", "DISCONNECT_POSE")
    is_valid, steps_t, enc_t = bool(u[0]), tuple(int(x) for x in u[1:7]), tuple(int(x) for x in u[7:13])
    _, _, sc, _tsr = _resolve_joint_limits_and_scales(scales, ppr=ppr, k6_ppr=k6_ppr)
    step_deg = tuple(float(steps_t[i]) / sc[i] for i in range(6))
    org = tuple(float(x) for x in (origin_deg if origin_deg is not None else getattr(_tsr, "Q_HOME_DO", (0.0, 90.0, 0.0, 0.0, -90.0, 0.0))))
    ratios = tuple(float(x) for x in getattr(_tsr, "GEAR_RATIOS", (18.0, 70.0, 100.0, 33.0, 21.0, 1.0)))
    if enc_cpr is None:
        cpr_t = (float(getattr(_tsr, "ENCODER_COUNTS_PER_REV", 4000.0)),) * 6
    elif _is_bool(enc_cpr): raise ValueError("enc_cpr")
    else:
        raw_c = (enc_cpr,) * 6 if isinstance(enc_cpr, (int, float)) else tuple(enc_cpr)
        if len(raw_c) != 6 or any(_is_bool(x) or not _isf(float(x)) or float(x) <= 0.0 for x in raw_c): raise ValueError("enc_cpr")
        cpr_t = tuple(float(x) for x in raw_c)
    enc_deg = tuple(org[i] + float(enc_t[i]) * 360.0 / (ratios[i] * cpr_t[i]) for i in range(6))
    return {"valid": is_valid, "steps": steps_t, "enc": enc_t, "step_deg": step_deg, "enc_deg": enc_deg}

parse_disconnect_pose = decode_disconnect_pose_payload

def _resolve_laptop_disconnect_pose_path(path=None):
    if path is not None: return str(path)
    import os as _os_m, tempfile as _tf_m
    return _os_m.path.join(_tf_m.gettempdir(), "stm32_robot6dof_laptop_disconnect_pose.json")

def save_laptop_disconnect_pose(step_deg, enc_deg=None, path=None, *, encoder_origin_deg=None):
    import json as _js_m, os as _os_m, time as _tm_m
    if step_deg is None: raise ValueError("step_deg không được là None")
    st6 = _coerce_6_deg(step_deg, "step_deg")
    en6 = _coerce_6_deg(enc_deg, "enc_deg") if enc_deg is not None else None
    eo6 = _coerce_6_deg(encoder_origin_deg, "encoder_origin_deg") if encoder_origin_deg is not None else None
    dst = _resolve_laptop_disconnect_pose_path(path)
    parent = _os_m.path.dirname(dst)
    if parent: _os_m.makedirs(parent, exist_ok=True)
    record = {"valid": True, "step_deg": list(st6), "enc_deg": list(en6) if en6 is not None else None, "saved_at": float(_tm_m.time())}
    if eo6 is not None: record["encoder_origin_deg"] = list(eo6)
    tmp = f"{dst}.{_os_m.getpid()}.{_get_ident()}.{_os_m.urandom(4).hex()}.tmp"
    with _EXT_LOCK:
        try:
            with open(tmp, "w", encoding="utf-8") as fh:
                _js_m.dump(record, fh, ensure_ascii=False); fh.flush(); _os_m.fsync(fh.fileno())
            _os_m.replace(tmp, dst)
        except Exception:
            try: _os_m.remove(tmp)
            except OSError: pass
            raise
    return dst

def load_laptop_disconnect_pose(path=None):
    import json as _js_m, os as _os_m
    src = _resolve_laptop_disconnect_pose_path(path)
    if not _os_m.path.isfile(src): return None
    try:
        with _EXT_LOCK:
            with open(src, "r", encoding="utf-8") as fh: data = _js_m.load(fh)
        if not isinstance(data, dict) or not data.get("valid", False): return None
        raw_st = data.get("step_deg")
        if raw_st is None: return None
        st6 = _coerce_6_deg(raw_st, "step_deg")
        raw_en = data.get("enc_deg")
        en6 = _coerce_6_deg(raw_en, "enc_deg") if raw_en is not None else None
        raw_eo = data.get("encoder_origin_deg")
        eo6 = _coerce_6_deg(raw_eo, "encoder_origin_deg") if raw_eo is not None else None
        out = {"valid": True, "step_deg": st6, "enc_deg": en6, "saved_at": float(data.get("saved_at", 0.0) or 0.0), "path": src}
        if eo6 is not None: out["encoder_origin_deg"] = eo6
        return out
    except Exception: return None

def clear_laptop_disconnect_pose(path=None):
    import os as _os_m
    src = _resolve_laptop_disconnect_pose_path(path)
    try:
        if _os_m.path.exists(src): _os_m.remove(src); return True
    except OSError: return False
    return False

def _norm_6f_lqr(vals, label="vec6"):
    if _is_bool(vals): raise ValueError(f"{label} yêu cầu 6 số thực hữu hạn")
    try: seq = tuple(_nb_f(x, label) for x in vals)
    except TypeError as e: raise ValueError(f"{label} yêu cầu 6 số thực hữu hạn") from e
    if len(seq) != 6 or any(not _isf(x) for x in seq): raise ValueError(f"{label} yêu cầu 6 số thực hữu hạn")
    return seq

def _chk_rng(v, lo, hi, label, *, tlo=0.0, thi=0.0, zero_ok=False):
    fv = _nb_f(v, label)
    if zero_ok and fv == 0.0: return 0.0
    if not _isf(fv) or fv < lo - tlo or fv > hi + thi: raise ValueError(f"{label} ngoài dải [{lo}..{hi}]: {fv}")
    return lo if fv < lo else (hi if fv > hi else fv)

_LQR_FLAG_BITS = (("enable_mlp", LQR_FLAG_MLP), ("enable_torsion", LQR_FLAG_TORSION), ("enable_backlash", LQR_FLAG_BACKLASH), ("enable_preview", LQR_FLAG_PREVIEW), ("enable_enc_fb", LQR_FLAG_ENC_FB), ("enable_notch", LQR_FLAG_NOTCH), ("enable_zvd", LQR_FLAG_ZVD), ("enable_res_guard", LQR_FLAG_RES_GUARD))
_VIB_FLAG_BITS = (("enable_notch", VIB_FLAG_NOTCH), ("enable_shaper", VIB_FLAG_SHAPER), ("enable_res_guard", VIB_FLAG_RES_GUARD), ("enable_adaptive", VIB_FLAG_ADAPTIVE), ("enable_compliance", VIB_FLAG_COMPLIANCE), ("enable_lugre_fric", VIB_FLAG_LUGRE_FRIC), ("enable_ekf_vel", VIB_FLAG_EKF_VEL), ("enable_enc_strict", VIB_FLAG_ENC_STRICT))
def _lqr_flags(fl): return {k: bool(fl & b) for k, b in _LQR_FLAG_BITS}
def _vib_flags(fl): return {k: bool(fl & b) for k, b in _VIB_FLAG_BITS}

def lqr_config_payload(mode=None, flags=None, gain_scale=1.0, axis_kp_milli=None, **kw):
    m = kw.pop("lqr_mode", LQR_MODE_LQR_ENC_VIB) if mode is None else mode
    fl = kw.pop("comp_flags", LQR_FLAGS_DEFAULT) if flags is None else flags
    kp_src = kw.pop("kp_milli", kw.pop("axis_kp", None)) if axis_kp_milli is None else axis_kp_milli
    if kw: raise TypeError(f"lqr_config_payload() unexpected keyword argument(s): {', '.join(sorted(kw))}")
    m_i, fl_i = _nb_i(m, "LQR_CONFIG mode"), _nb_i(fl, "LQR_CONFIG flags")
    if not (0 <= m_i <= 4): raise ValueError(f"LQR_CONFIG mode ngoài dải [0..4]: {m_i}")
    if not (0 <= fl_i <= 0xFF): raise ValueError(f"LQR_CONFIG flags ngoài dải [0..255]: {fl_i}")
    gs = _chk_rng(gain_scale, 0.05, 4.0, "LQR_CONFIG gain_scale", tlo=1e-6, thi=1e-6)
    if kp_src is None: kp6 = (1000,) * 6
    else:
        kp6 = tuple(int(round(v)) for v in _norm_6f_lqr(kp_src, "LQR_CONFIG axis_kp_milli"))
        if any(v < 0 or v > 4000 for v in kp6): raise ValueError(f"LQR_CONFIG axis_kp_milli ngoài dải [0..4000]: {kp6}")
    return _st("<BBf6H").pack(m_i, fl_i, gs, *kp6)

def pack_lqr_config(mode=None, flags=None, gain_scale=1.0, axis_kp_milli=None, *, seq=0, **kw): return frame(CMD_LQR_CONFIG, _seq(seq), lqr_config_payload(mode, flags, gain_scale, axis_kp_milli, **kw))
def parse_lqr_config(payload):
    u = _unwrap_and_unpack(payload, CMD_LQR_CONFIG, LQR_CONFIG_PAYLOAD_SIZE, "<BBf6H", "LQR_CONFIG")
    m_i, fl_i, gs, kp6 = int(u[0]), int(u[1]), float(u[2]), tuple(int(x) for x in u[3:9])
    if not (0 <= m_i <= 4): raise ValueError(f"LQR_CONFIG mode ngoài dải [0..4]: {m_i}")
    if not _isf(gs): raise ValueError(f"LQR_CONFIG gain_scale không hữu hạn: {gs}")
    return {"mode": m_i, "lqr_mode": m_i, "flags": fl_i, "comp_flags": fl_i, "gain_scale": gs, "axis_kp_milli": kp6, "axis_kp_scale": tuple((v / 1000.0) if v > 0 else 1.0 for v in kp6), **_lqr_flags(fl_i)}
unpack_lqr_config = parse_lqr_config
def pack_lqr_diag(seq=0): return frame(CMD_LQR_DIAG, _seq(seq), b"")
def lqr_diag_payload(*, mode=0, flags=0, wcet_us=0, tick_count=0, tau_nm=(0.0,) * 6, d_hat_nm=(0.0,) * 6, enc_err_deg=(0.0,) * 6, w_trim_deg_s=(0.0,) * 6, vib_rms_deg=(0.0,) * 6):
    wc_f = _nb_f(wcet_us, "LQR_DIAG wcet_us")
    if not _isf(wc_f): raise ValueError(f"LQR_DIAG wcet_us không hữu hạn: {wcet_us}")
    return _st("<BBHI6f6f6f6f6f").pack(
        _nb_i(mode, "LQR_DIAG mode") & 0xFF, _nb_i(flags, "LQR_DIAG flags") & 0xFF, max(0, min(0xFFFF, int(round(wc_f)))), _nb_i(tick_count, "LQR_DIAG tick_count") & 0xFFFFFFFF,
        *_norm_6f_lqr(tau_nm, "tau_nm"), *_norm_6f_lqr(d_hat_nm, "d_hat_nm"), *_norm_6f_lqr(enc_err_deg, "enc_err_deg"),
        *_norm_6f_lqr(w_trim_deg_s, "w_trim_deg_s"), *_norm_6f_lqr(vib_rms_deg, "vib_rms_deg"),
    )
def pack_resp_lqr_diag(seq=0, **kw): return frame(RESP_LQR_DIAG, _seq(seq), lqr_diag_payload(**kw))
def parse_lqr_diag(payload):
    u = _unwrap_and_unpack(payload, RESP_LQR_DIAG, LQR_DIAG_PAYLOAD_SIZE, "<BBHI6f6f6f6f6f", "RESP_LQR_DIAG")
    if not all(_isf(x) for x in u[4:34]): raise ValueError("RESP_LQR_DIAG non-finite float")
    m_i, fl_i, wc_i, tc_i = int(u[0]), int(u[1]), int(u[2]), int(u[3])
    return {
        "mode": m_i, "lqr_mode": m_i, "flags": fl_i, "comp_flags": fl_i, "wcet_us": wc_i, "wcet_max_us": wc_i, "tick_count": tc_i,
        "tau_nm": tuple(float(x) for x in u[4:10]), "d_hat_nm": tuple(float(x) for x in u[10:16]),
        "enc_err_deg": tuple(float(x) for x in u[16:22]), "w_trim_deg_s": tuple(float(x) for x in u[22:28]),
        "vib_rms_deg": tuple(float(x) for x in u[28:34]), **_lqr_flags(fl_i),
    }
unpack_lqr_diag = parse_lqr_diag
def vib_config_payload(shaper_mode=None, flags=VIB_FLAGS_DEFAULT, reserved=0, fn1_hz=12.252, zeta1=0.035, fn2_hz=14.539, zeta2=0.035, **kw):
    sm = kw.pop("mode", VIB_MODE_EI) if shaper_mode is None else shaper_mode
    notch_q, enc_strict = kw.pop("notch_q", None), kw.pop("enable_enc_strict", None)
    if kw: raise TypeError(f"vib_config_payload() unexpected keyword argument(s): {', '.join(sorted(kw))}")
    sm_i, fl_i, res_i = _nb_i(sm, "VIB_CONFIG shaper_mode"), _nb_i(flags, "VIB_CONFIG flags"), _nb_i(reserved, "VIB_CONFIG reserved")
    if notch_q is not None:
        nq_v = _chk_rng(notch_q, 0.5, 30.0, "VIB_CONFIG notch_q", tlo=1e-6, thi=1e-6)
        if res_i == 0: res_i = int(round(nq_v * 100.0))
    if not (0 <= sm_i <= 5): raise ValueError(f"VIB_CONFIG shaper_mode ngoài dải [0..5]: {sm_i}")
    if not (0 <= fl_i <= 0xFF): raise ValueError(f"VIB_CONFIG flags ngoài dải [0..255]: {fl_i}")
    if enc_strict is not None: fl_i = (fl_i | VIB_FLAG_ENC_STRICT) if enc_strict else (fl_i & ~VIB_FLAG_ENC_STRICT)
    if not (0 <= res_i <= 0xFFFF): raise ValueError(f"VIB_CONFIG reserved ngoài dải [0..65535]: {res_i}")
    f1 = _chk_rng(fn1_hz, 1.5, 250.0, "VIB_CONFIG fn1_hz", tlo=1e-5, thi=1e-4, zero_ok=True)
    f2 = _chk_rng(fn2_hz, 1.5, 250.0, "VIB_CONFIG fn2_hz", tlo=1e-5, thi=1e-4, zero_ok=True)
    z1 = _chk_rng(zeta1, 0.0, 0.85, "VIB_CONFIG zeta1", thi=1e-6)
    z2 = _chk_rng(zeta2, 0.0, 0.85, "VIB_CONFIG zeta2", thi=1e-6)
    if 1 <= sm_i <= 4:
        ef1, ef2 = (f1 if f1 > 0.0 else 12.252), (f2 if f2 > 0.0 else 14.539)
        td1 = 1000.0 / (ef1 * (1.0 - z1 * z1) ** 0.5)
        if sm_i == 1: max_dly = 0.5 * td1
        elif sm_i == 4:
            if ef2 <= ef1: raise ValueError(f"VIB_CONFIG 2MODE eff fn2<=fn1 ({ef2}<={ef1})")
            max_dly = td1 + (1000.0 / (ef2 * (1.0 - z2 * z2) ** 0.5))
        else: max_dly = td1
        if not _isf(max_dly) or max_dly > 511.0:
            raise ValueError(f"VIB_CONFIG max_delay={max_dly:.1f}ms vượt trần 511ms (mode={sm_i}, fn1={f1}, fn2={f2})")
    return _st("<BBH4f").pack(sm_i, fl_i, res_i, f1, z1, f2, z2)
def pack_vib_config(shaper_mode=None, flags=VIB_FLAGS_DEFAULT, reserved=0, fn1_hz=12.252, zeta1=0.035, fn2_hz=14.539, zeta2=0.035, *, seq=0, **kw):
    return frame(CMD_VIB_CONFIG, _seq(seq), vib_config_payload(shaper_mode, flags, reserved, fn1_hz, zeta1, fn2_hz, zeta2, **kw))
def parse_vib_config(payload):
    u = _unwrap_and_unpack(payload, CMD_VIB_CONFIG, VIB_CONFIG_PAYLOAD_SIZE, "<BBH4f", "VIB_CONFIG")
    sm_i, fl_i, res_i = int(u[0]), int(u[1]), int(u[2])
    if not (0 <= sm_i <= 5): raise ValueError(f"VIB_CONFIG shaper_mode ngoài dải [0..5]: {sm_i}")
    f1, z1, f2, z2 = float(u[3]), float(u[4]), float(u[5]), float(u[6])
    if not (_isf(f1) and _isf(z1) and _isf(f2) and _isf(z2)): raise ValueError("VIB_CONFIG non-finite float")
    nq = min(30.0, max(0.5, float(res_i) * 0.01)) if res_i > 0 else 4.5
    return {"shaper_mode": sm_i, "mode": sm_i, "flags": fl_i, "reserved": res_i, "notch_q": nq, "fn1_hz": f1, "zeta1": z1, "fn2_hz": f2, "zeta2": z2, **_vib_flags(fl_i)}
unpack_vib_config = parse_vib_config
def pack_vib_diag(seq=0): return frame(CMD_VIB_DIAG, _seq(seq), b"")
def vib_diag_payload(*, shaper_mode=0, flags=0, reserved=1000, sample_count=0, vib_rms_deg=(0.0,) * 6, peak_freq_hz=(0.0,) * 6):
    return _st("<BBHI6f6f").pack(_nb_i(shaper_mode, "VIB_DIAG shaper_mode") & 0xFF, _nb_i(flags, "VIB_DIAG flags") & 0xFF, _nb_i(reserved, "VIB_DIAG reserved") & 0xFFFF, _nb_i(sample_count, "VIB_DIAG sample_count") & 0xFFFFFFFF, *_norm_6f_lqr(vib_rms_deg, "vib_rms_deg"), *_norm_6f_lqr(peak_freq_hz, "peak_freq_hz"))
def pack_resp_vib_diag(seq=0, **kw): return frame(RESP_VIB_DIAG, _seq(seq), vib_diag_payload(**kw))
def parse_vib_diag(payload):
    u = _unwrap_and_unpack(payload, RESP_VIB_DIAG, VIB_DIAG_PAYLOAD_SIZE, "<BBHI6f6f", "RESP_VIB_DIAG")
    if not all(_isf(x) for x in u[4:16]): raise ValueError("RESP_VIB_DIAG non-finite float")
    sm_i, fl_i, res_i, sc_i = int(u[0]), int(u[1]), int(u[2]), int(u[3])
    return {"shaper_mode": sm_i, "mode": sm_i, "flags": fl_i, "reserved": res_i, "res_guard_scale_permille": res_i, "sample_count": sc_i, "vib_rms_deg": tuple(float(x) for x in u[4:10]), "peak_freq_hz": tuple(float(x) for x in u[10:16]), **_vib_flags(fl_i)}
unpack_vib_diag = parse_vib_diag
_GEAR_RATIOS_I = (18, 70, 100, 33, 21, 1)
_SOFT_LIM_DEF_MIN_MDEG = (-170000, 30000, -60000, -180000, -120000, -360000)
_SOFT_LIM_DEF_MAX_MDEG = (170000, 130000, 90000, 180000, 120000, 360000)
def _chk_soft_limits_hdr_bounds(v, en, am, fl, mg, r, lo, hi, *, chk_i32=False):
    if v != 1 or en not in (0, 1) or not 0 <= am <= 0x3F or (fl & ~3) or r or (mg and not 100 <= mg <= 10000): raise ValueError("SOFT_LIMITS hdr")
    if not (fl & 2):
        if any(lo[i] < -3600000 or hi[i] > 3600000 or lo[i] >= hi[i] for i in range(6)): raise ValueError("SOFT_LIMITS bounds")
    elif chk_i32 and any(x < -2147483648 or x > 2147483647 for x in lo + hi): raise ValueError("SOFT_LIMITS i32")
def axis_scale_config_payload(motor_ppr=None, enc_cpr=None, *, flags=0, version=1, reserved=0, reset_default=False):
    v, r, f = _nb_i(version, "AXIS_SCALE version"), _nb_i(reserved, "AXIS_SCALE reserved"), _nb_i(flags, "AXIS_SCALE flags") | (1 if reset_default else 0)
    if v != 1 or (f & ~1) or r: raise ValueError("AXIS_SCALE hdr")
    mp = (4000,) * 6 if motor_ppr is None else _norm_i6(motor_ppr, "motor_ppr", 0 if (f & 1) else 200, 65535 if (f & 1) else 51200, scalar=True)
    ec = (4000,) * 6 if enc_cpr is None else _norm_i6(enc_cpr, "enc_cpr", 0 if (f & 1) else 400, 65535 if (f & 1) else 51200, scalar=True, z=not (f & 1))
    return _st("<BBH6H6H").pack(v, f, r, *mp, *ec)
def pack_axis_scale_config(motor_ppr=None, enc_cpr=None, *, seq=0, flags=0, version=1, reserved=0, reset_default=False):
    return frame(0x34, _seq(seq), axis_scale_config_payload(motor_ppr, enc_cpr, flags=flags, version=version, reserved=reserved, reset_default=reset_default))
def pack_axis_scale_query(seq=0): return frame(0x35, _seq(seq), b"")
def parse_axis_scale_config(payload):
    u = _unwrap_and_unpack(payload, 0x34, 28, "<BBH6H6H", "AXIS_SCALE_CONFIG")
    v, f, r, mp, ec = int(u[0]), int(u[1]), int(u[2]), tuple(int(x) for x in u[3:9]), tuple(int(x) for x in u[9:15])
    if v != 1 or (f & ~1) or r or (not (f & 1) and (any(not 200 <= x <= 51200 for x in mp) or any(x and not 400 <= x <= 51200 for x in ec))): raise ValueError("AXIS_SCALE")
    return {"version": v, "flags": f, "reset_default": bool(f & 1), "reserved": r, "motor_ppr": mp, "enc_cpr": ec}
unpack_axis_scale_config = parse_axis_scale_config
def axis_scale_resp_payload(*, version=1, flags=0, reserved=0, motor_ppr=(4000,) * 6, enc_cpr=(4000,) * 6, joint_steps_per_rev=None):
    mp, ec = _norm_i6(motor_ppr, "motor_ppr", 200, 51200, scalar=True), _norm_i6(enc_cpr, "enc_cpr", 400, 51200, scalar=True)
    sp = tuple(_GEAR_RATIOS_I[i] * mp[i] for i in range(6)) if joint_steps_per_rev is None else _norm_i6(joint_steps_per_rev, "joint_steps_per_rev", 0, 0xFFFFFFFF)
    return _st("<BBH6H6H6I").pack(_nb_i(version, "version") & 0xFF, _nb_i(flags, "flags") & 0xFF, _nb_i(reserved, "reserved") & 0xFFFF, *mp, *ec, *sp)
def pack_resp_axis_scale(seq=0, **kw): return frame(0xB5, _seq(seq), axis_scale_resp_payload(**kw))
def parse_axis_scale_resp(payload):
    u = _unwrap_and_unpack(payload, 0xB5, 52, "<BBH6H6H6I", "RESP_AXIS_SCALE")
    v, f, r = int(u[0]), int(u[1]), int(u[2])
    mp, ec, sp = tuple(int(x) for x in u[3:9]), tuple(int(x) for x in u[9:15]), tuple(int(x) for x in u[15:21])
    if v != 1 or (f & ~3) or r or any(not 200 <= x <= 51200 for x in mp) or any(not 400 <= x <= 51200 for x in ec) or any(x <= 0 for x in sp): raise ValueError("RESP_AXIS_SCALE")
    return {"version": v, "flags": f, "non_default_ppr": bool(f & 1), "dh_homed_valid": bool(f & 2), "reserved": r, "motor_ppr": mp, "enc_cpr": ec, "joint_steps_per_rev": sp}
unpack_axis_scale_resp = parse_axis_scale_resp
def soft_limits_config_payload(enable=False, min_mdeg=None, max_mdeg=None, *, axis_mask=0x3F, flags=0, margin_mdeg=500, version=1, reserved=0, min_deg=None, max_deg=None, margin_deg=None, clear_trip=False, reset_default=False):
    v, r, am = _nb_i(version, "SOFT_LIMITS version"), _nb_i(reserved, "SOFT_LIMITS reserved"), _nb_i(axis_mask, "SOFT_LIMITS axis_mask")
    en = (1 if enable else 0) if _is_bool(enable) else _nb_i(enable, "SOFT_LIMITS enable")
    fl = _nb_i(flags, "SOFT_LIMITS flags") | (1 if clear_trip else 0) | (2 if reset_default else 0)
    raw_mg, mg_sc = (margin_deg, 1000.0) if margin_deg is not None else (margin_mdeg, 1.0)
    if _is_bool(raw_mg): raise ValueError("SOFT_LIMITS margin")
    try: fmg = float(raw_mg) * mg_sc
    except (TypeError, ValueError, OverflowError) as e: raise ValueError("SOFT_LIMITS margin") from e
    if not _isf(fmg): raise ValueError("SOFT_LIMITS margin")
    mg = int(round(fmg))
    lo = _SOFT_LIM_DEF_MIN_MDEG if (min_mdeg is None and min_deg is None) else _norm_i6(min_mdeg if min_mdeg is not None else min_deg, "min_mdeg", sc=(1.0 if min_mdeg is not None else 1000.0))
    hi = _SOFT_LIM_DEF_MAX_MDEG if (max_mdeg is None and max_deg is None) else _norm_i6(max_mdeg if max_mdeg is not None else max_deg, "max_mdeg", sc=(1.0 if max_mdeg is not None else 1000.0))
    _chk_soft_limits_hdr_bounds(v, en, am, fl, mg, r, lo, hi, chk_i32=True)
    return _st("<BBBBHH6i6i").pack(v, en, am, fl, mg, r, *lo, *hi)
def pack_soft_limits_config(enable=False, min_mdeg=None, max_mdeg=None, *, seq=0, axis_mask=0x3F, flags=0, margin_mdeg=500, version=1, reserved=0, min_deg=None, max_deg=None, margin_deg=None, clear_trip=False, reset_default=False):
    return frame(0x36, _seq(seq), soft_limits_config_payload(enable, min_mdeg, max_mdeg, axis_mask=axis_mask, flags=flags, margin_mdeg=margin_mdeg, version=version, reserved=reserved, min_deg=min_deg, max_deg=max_deg, margin_deg=margin_deg, clear_trip=clear_trip, reset_default=reset_default))
def pack_soft_limits_query(seq=0): return frame(0x37, _seq(seq), b"")
def parse_soft_limits_config(payload):
    u = _unwrap_and_unpack(payload, 0x36, 56, "<BBBBHH6i6i", "SOFT_LIMITS_CONFIG")
    v, en, am, fl, mg, r = (int(u[k]) for k in range(6))
    lo, hi = tuple(int(x) for x in u[6:12]), tuple(int(x) for x in u[12:18])
    _chk_soft_limits_hdr_bounds(v, en, am, fl, mg, r, lo, hi)
    return {"version": v, "enable": bool(en), "enabled": bool(en), "axis_mask": am, "flags": fl, "clear_trip": bool(fl & 1), "reset_default": bool(fl & 2), "margin_mdeg": mg, "margin_deg": (mg or 500) * 0.001, "reserved": r, "min_mdeg": lo, "max_mdeg": hi, "min_deg": tuple(x * 0.001 for x in lo), "max_deg": tuple(x * 0.001 for x in hi)}
unpack_soft_limits_config = parse_soft_limits_config
def soft_limits_resp_payload(*, version=1, enabled=False, axis_mask=0x3F, effective_active=False, margin_mdeg=500, reserved=0, dh_homed_valid=False, tripped_mask=0, last_reject_axis=0xFF, bypass_reason=0, min_mdeg=_SOFT_LIM_DEF_MIN_MDEG, max_mdeg=_SOFT_LIM_DEF_MAX_MDEG):
    return _st("<BBBBHHBBBB6i6i").pack(_nb_i(version, "version") & 0xFF, int(bool(enabled)), _nb_i(axis_mask, "axis_mask") & 0x3F, int(bool(effective_active)), _nb_i(margin_mdeg, "margin_mdeg") & 0xFFFF, _nb_i(reserved, "reserved") & 0xFFFF, int(bool(dh_homed_valid)), _nb_i(tripped_mask, "tripped_mask") & 0x3F, _nb_i(last_reject_axis, "last_reject_axis") & 0xFF, _nb_i(bypass_reason, "bypass_reason") & 0xFF, *_norm_i6(min_mdeg, "min", -2147483648, 2147483647), *_norm_i6(max_mdeg, "max", -2147483648, 2147483647))
def pack_resp_soft_limits(seq=0, **kw): return frame(0xB7, _seq(seq), soft_limits_resp_payload(**kw))
def parse_soft_limits_resp(payload):
    u = _unwrap_and_unpack(payload, 0xB7, 60, "<BBBBHHBBBB6i6i", "RESP_SOFT_LIMITS")
    v, en, am, ea, mg, r, dh, tm, lra, br = (int(u[k]) for k in range(10))
    lo, hi = tuple(int(x) for x in u[10:16]), tuple(int(x) for x in u[16:22])
    if v != 1 or en not in (0, 1) or am > 0x3F or ea not in (0, 1) or (mg and not 100 <= mg <= 10000) or r or dh not in (0, 1) or tm > 0x3F or not (lra < 6 or lra == 0xFF) or (br & ~7) or any(lo[i] < -3600000 or hi[i] > 3600000 or lo[i] >= hi[i] for i in range(6)): raise ValueError("RESP_SOFT_LIMITS")
    return {"version": v, "enabled": bool(en), "axis_mask": am, "effective_active": bool(ea), "margin_mdeg": mg, "margin_deg": mg * 0.001, "reserved": r, "dh_homed_valid": bool(dh), "tripped_mask": tm, "last_reject_axis": lra, "bypass_reason": br, "bypass_not_enabled": bool(br & 1), "bypass_bench_active": bool(br & 2), "bypass_not_homed": bool(br & 4), "min_mdeg": lo, "max_mdeg": hi, "min_deg": tuple(x * 0.001 for x in lo), "max_deg": tuple(x * 0.001 for x in hi)}
unpack_soft_limits_resp = parse_soft_limits_resp
'''
_EXT_DONE = False
def _ensure_ext():
    global _EXT_DONE
    if _EXT_DONE: return
    with _EXT_LOCK:
        if _EXT_DONE: return
        tmp = {}
        tmp.update(_CORE_CONST)
        exec(compile(_EXT_SRC, __file__, "exec"), globals(), tmp)
        globals().update(tmp)
        _EXT_DONE = True
def __getattr__(k):
    if k in _CORE_CONST:
        v = _CORE_CONST[k]; globals()[k] = v; return v
    _ensure_ext()
    g = globals()
    if k in g: return g[k]
    if k in _FMTS:
        s = _st(_FMTS[k]); g[k] = s; return s
    raise AttributeError(k)
def __dir__():
    _ensure_ext()
    return sorted(set(globals()) | set(_FMTS))
