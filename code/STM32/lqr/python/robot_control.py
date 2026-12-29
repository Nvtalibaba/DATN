# -*- coding: utf-8 -*-
"""Giao diện điều khiển gọn cho Robot 6-DOF STM32H723 (tái sử dụng modules/)."""
import math
import os
import sys
import time
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path: sys.path.insert(0, _THIS_DIR)
from modules import protocol as _proto
from modules import thong_so_robot as _tsr
from modules.thong_so_robot import (ALPHA_DO, LazyMod, Q_HOME_DO, Q_MAX_DO, Q_MIN_DO, SAFE_MOTOR_ACCEL_RPS2_45V, SAFE_MOTOR_RPS_45V, encoder_counts_per_degree, step_scales, suppress,)
tk, ttk, queue, threading, struct, re, _hmi, _hah = (LazyMod(n) for n in ("tkinter", "tkinter.ttk", "queue", "threading", "struct", "re", "modules.hmi_lqr_vib_panels", "modules.hmi_app_helpers"))
_pg = lambda n, d: getattr(_proto, n, d)
PING, ARM, HOME, MOVE, STOP, STATUS, ACK, NACK, ENABLE = _proto.PING, _proto.ARM, _proto.HOME, _proto.MOVE, _proto.STOP, _proto.STATUS, _proto.ACK, _proto.NACK, _proto.ENABLE
APP_VERSION_QUERY, APP_VERSION_REPLY, BRAKE, BYPASS = _proto.APP_VERSION_QUERY, _proto.APP_VERSION_REPLY, _proto.BRAKE, _proto.BYPASS
ESTOP_BYPASS = int(_pg("ESTOP_BYPASS", _pg("CMD_ESTOP_BYPASS", 20)))
DIAGNOSTIC, PAUSE, RESUME, CLEAR_HELD = _pg("DIAGNOSTIC", 10), _pg("PAUSE", 15), _pg("RESUME", 16), _pg("CLEAR_HELD", 17)
PVT, PVT_BATCH, PVT_Q46, PVT_SLOT_US = _pg("PVT", 0x26), _pg("PVT_BATCH", 0x29), _pg("PVT_Q46", 0x2A), float(_pg("PVT_SLOT_US", 2.5))
_MOTION_STREAM_KINDS = (MOVE, PVT, PVT_BATCH, PVT_Q46)
STREAM_SEQ_LOCK = CMD_STREAM_SEQ_LOCK = int(_pg("CMD_STREAM_SEQ_LOCK", 0x2B))
NACK_QUEUE_FULL, NACK_OUT_OF_ORDER, NACK_SOFT_LIMIT, CMD_HOME = int(_pg("NACK_QUEUE_FULL", 4)), int(_pg("NACK_OUT_OF_ORDER", 10)), int(_pg("NACK_SOFT_LIMIT", 11)), HOME
SET_BAUD, FEED_OVERRIDE = int(_pg("SET_BAUD", 0x27)), _pg("FEED_OVERRIDE", 0x28)
GET_DISCONNECT_POSE, CLEAR_DISCONNECT_POSE, DISCONNECT_POSE = _pg("GET_DISCONNECT_POSE", 0x2D), _pg("CLEAR_DISCONNECT_POSE", 0x2E), _pg("DISCONNECT_POSE", 0x95)
CMD_LQR_CONFIG, CMD_LQR_DIAG, RESP_LQR_DIAG = int(_pg("CMD_LQR_CONFIG", 0x30)), int(_pg("CMD_LQR_DIAG", 0x31)), int(_pg("RESP_LQR_DIAG", 0xB1))
CMD_VIB_CONFIG, CMD_VIB_DIAG, RESP_VIB_DIAG = int(_pg("CMD_VIB_CONFIG", 0x32)), int(_pg("CMD_VIB_DIAG", 0x33)), int(_pg("RESP_VIB_DIAG", 0xB3))
CMD_AXIS_SCALE_CONFIG, CMD_AXIS_SCALE_QUERY, RESP_AXIS_SCALE = int(_pg("CMD_AXIS_SCALE_CONFIG", 0x34)), int(_pg("CMD_AXIS_SCALE_QUERY", 0x35)), int(_pg("RESP_AXIS_SCALE", 0xB5))
CMD_SOFT_LIMITS_CONFIG, CMD_SOFT_LIMITS_QUERY, RESP_SOFT_LIMITS = int(_pg("CMD_SOFT_LIMITS_CONFIG", 0x36)), int(_pg("CMD_SOFT_LIMITS_QUERY", 0x37)), int(_pg("RESP_SOFT_LIMITS", 0xB7))
VIB_FLAG_NOTCH, VIB_FLAG_SHAPER, VIB_FLAG_ENC_STRICT = int(_pg("VIB_FLAG_NOTCH", 0x01)), int(_pg("VIB_FLAG_SHAPER", 0x02)), int(_pg("VIB_FLAG_ENC_STRICT", 0x80))
LQR_FLAG_NOTCH, LQR_FLAG_ZVD = int(_pg("LQR_FLAG_NOTCH", 0x20)), int(_pg("LQR_FLAG_ZVD", 0x40))
_RETRYABLE_CTRL_KINDS = frozenset((CMD_LQR_CONFIG, CMD_VIB_CONFIG, CMD_LQR_DIAG, CMD_VIB_DIAG, DIAGNOSTIC, CMD_AXIS_SCALE_CONFIG, CMD_AXIS_SCALE_QUERY, CMD_SOFT_LIMITS_CONFIG, CMD_SOFT_LIMITS_QUERY, HOME, FEED_OVERRIDE, GET_DISCONNECT_POSE, CLEAR_DISCONNECT_POSE, STREAM_SEQ_LOCK))
STATUS_FLAG_PAUSED, STATUS_FLAG_PAUSING = int(_pg("STATUS_FLAG_PAUSED", 0x40)), int(_pg("STATUS_FLAG_PAUSING", 0x80))
FIRMWARE_VERSION, SUPPORTED_BAUDS = _proto.FIRMWARE_VERSION, _pg("SUPPORTED_BAUDS", (460800, 921600, 2000000))
HMI_APP_VERSION = _hmi.HMI_APP_VERSION
DEFAULT_BAUD, QUEUE_CAP = int(_pg("DEFAULT_BAUD", SUPPORTED_BAUDS[0])), int(_pg("QUEUE_CAP", 64))
HOME_ANGLE, DEFAULT_MOTOR_PPR = tuple(float(x) for x in Q_HOME_DO), 4000
DEFAULT_SCALES = tuple(float(x) for x in step_scales(float(DEFAULT_MOTOR_PPR)))
DEFAULT_ENC_SCALES = tuple(float(x) for x in encoder_counts_per_degree())
DEFAULT_SAFE_V_RPS, DEFAULT_SAFE_A_RPS2 = (4.5, 11.7, 13.9, 2.2, 11.7, 1.5), (6.0, 25.0, 30.0, 12.0, 29.0, 4.0)
PPR_CHOICES = ("400", "800", "1000", "1600", "3200", "4000", "6400")
K6_PPR_CHOICES = ("Theo chung",) + PPR_CHOICES
PVT_PERIOD_CHOICES = ("Tự động", "4 ms (250 Hz)", "5 ms (200 Hz)", "10 ms (100 Hz)", "20 ms (50 Hz)")
SHAPER_CHOICES = ("Tắt", "ZV (2 xung)", "ZVD (3 xung)", "EI 5% (PA7 chuẩn)", "2-Mode ZVD", "Biquad Notch", "ZVD (16.6 Hz)")
CORNER_BLEND_CHOICES, COMPLIANCE_CHOICES = ("0.0 (Gốc)", "0.2", "0.5", "1.0"), ("Tắt (0%)", "50%", "100%", "125%")
_get_file_default_d6_mm = lambda: float(getattr(_tsr, "get_file_default_d6_mm", lambda: float(_tsr.D_MM[5]))())
_format_d6_mm = lambda val: f"{float(val):.4f}".rstrip("0").rstrip(".") or "0"
_get_dh_d6_choices = lambda: (f"Mặc định {_format_d6_mm(_get_file_default_d6_mm())} mm",)
# Chuẩn màu công nghiệp ISA-101 (tối giản 12 hex, 0 xanh dương/tím)
CLR_BG_APP, CLR_SAFE_OFF, CLR_ACTIVE_ON = "#f1f5f9", "#4b5563", "#15803d"
CLR_BTN_NEUTRAL, CLR_ACCENT_BLUE, CLR_BYPASS_BG, CLR_ESTOP_BYPASS_BG = "#334155", "#334155", "#c2410c", "#c2410c"
CLR_BADGE_OFF_BG, CLR_BADGE_OFF_FG, CLR_BADGE_ON_BG, CLR_BADGE_ON_FG = "#f8fafc", "#4b5563", "#15803d", "#ffffff"
CLR_ALM_BG, CLR_ALM_FG = "#c2410c", "#ffffff"
_CTRL_COLORS = {"on": CLR_ACTIVE_ON, "off": CLR_SAFE_OFF, "neu": CLR_BTN_NEUTRAL, "byp": CLR_BYPASS_BG, "ebyp": CLR_ESTOP_BYPASS_BG, "acc": CLR_ACCENT_BLUE}
_SERIAL_MOD, _LIST_PORTS_MOD, _MEMORY_LAPTOP_DISCONNECT_POSE = LazyMod("serial"), LazyMod("serial.tools.list_ports"), None
_get_serial_module = lambda: _SERIAL_MOD
_get_list_ports_module = lambda: _LIST_PORTS_MOD
_format_operator_error_vi = lambda exc, context = "": _hah.format_operator_error_vi(exc, context)
_parse_status_payload = lambda payload: _proto.parse_status(payload)
_parse_disconnect_pose_payload = lambda payload, scales=DEFAULT_SCALES, enc_origin=HOME_ANGLE, enc_scales=DEFAULT_ENC_SCALES, enc_cpr=None: _hah.parse_disconnect_pose_payload(payload, scales, enc_origin, enc_scales, _proto, enc_cpr=enc_cpr)
def _discard_link_ctrl_seqs(link, *seqs):
    if (valid := tuple(int(s) for s in seqs if s is not None)) and link is not None:
        if callable(fn := getattr(link, "discard_pending_ctrl_seqs", None)): return fn(*valid)
        with (getattr(link, "lock", None) or suppress()):
            for attr in ("_pending_ctrl_seqs", "_ctrl_kind_by_seq"):
                if isinstance(mp := getattr(link, attr, None), dict):
                    for s_i in valid: mp.pop(s_i, None)
def _decode_nack_text(payload):
    if callable(fn := getattr(_proto, "decode_nack_reason", None)):
        with suppress(Exception): return str(fn(payload))
    return f"Mã NACK ({int(payload[0])})" if payload else "NACK"
_FK_CA = tuple({0.0: 1.0, 90.0: 0.0, 180.0: -1.0, 270.0: 0.0}.get(float(a) % 360.0, math.cos(math.radians(float(a)))) for a in ALPHA_DO)
_FK_SA = tuple({0.0: 0.0, 90.0: 1.0, 180.0: 0.0, 270.0: -1.0}.get(float(a) % 360.0, math.sin(math.radians(float(a)))) for a in ALPHA_DO)
GOC_ROW_KEYS = ("K1", "K2", "K3", "K4", "K5", "K6", "R", "P", "Y", "x", "y", "z")
def _set_attrs(obj, val, names):
    for n in names.split(): setattr(obj, n, val)
def _win_alive(w):
    if w is not None:
        with suppress(Exception): return bool(w.winfo_exists())
    return False
def _destroy_widget_safe(w):
    if _win_alive(w):
        with suppress(Exception): w.destroy()
def _close_window_via_wm_delete(win):
    if _win_alive(win):
        with suppress(Exception):
            if cb := str(win.protocol("WM_DELETE_WINDOW") or "").strip(): win.tk.call(cb)
        _destroy_widget_safe(win)
def _log_ret(app, msg, source = "HỆ THỐNG", ret = False):
    app._log(msg, source)
    return ret
def _wrap_rpy_near(rpy_raw, prev):
    ang = tuple(rpy_raw[i] + 360.0 * round((prev[i] - rpy_raw[i]) / 360.0) for i in range(3))
    return ang, sum((ang[i] - prev[i]) ** 2 for i in range(3))
def _compute_fk_xyz_rpy_deg(q_deg, *, d6_override_mm = None, prev_rpy_deg = None):
    """Tính động học thuận 6-DOF thuần Python (< 5 µs, 0 phụ thuộc NumPy) -> ((X, Y, Z) mm, (R, P, Y) độ)."""
    a_mm, d_mm = _tsr.A_MM, _tsr.D_MM
    r00, r01, r02, p0, r10, r11, r12, p1, r20, r21, r22, p2 = 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0
    for idx in range(6):
        qi, ca, sa, a = math.radians(float(q_deg[idx])), _FK_CA[idx], _FK_SA[idx], float(a_mm[idx])
        d = float(d6_override_mm) if (idx == 5 and d6_override_mm is not None) else float(d_mm[idx])
        c, s = math.cos(qi), math.sin(qi)
        a10, a11, a20, a21, a30, a31 = -s * ca, c * ca, s * sa, -c * sa, a * c, a * s
        r00, r01, r02, p0 = r00 * c + r01 * s, r00 * a10 + r01 * a11 + r02 * sa, r00 * a20 + r01 * a21 + r02 * ca, r00 * a30 + r01 * a31 + r02 * d + p0
        r10, r11, r12, p1 = r10 * c + r11 * s, r10 * a10 + r11 * a11 + r12 * sa, r10 * a20 + r11 * a21 + r12 * ca, r10 * a30 + r11 * a31 + r12 * d + p1
        r20, r21, r22, p2 = r20 * c + r21 * s, r20 * a10 + r21 * a11 + r22 * sa, r20 * a20 + r21 * a21 + r22 * ca, r20 * a30 + r21 * a31 + r22 * d + p2
    sy, cy = -r20, math.hypot(r00, r10)
    rz = 0.0 if cy < 1e-13 else math.atan2(r10, r00)
    if cy < 1e-6:
        if prev_rpy_deg is not None and len(prev_rpy_deg) == 3 and math.isfinite(float(prev_rpy_deg[2])): rz = math.radians(float(prev_rpy_deg[2]))
        ds = math.atan2(r01 if sy >= 0.0 else -r01, r11)
        rx = (rz + ds) if sy >= 0.0 else (ds - rz)
    else: rx = math.atan2(r21, r22)
    r_d, p_d, y_d = math.degrees(rx), math.degrees(math.atan2(sy, cy)), math.degrees(rz)
    rpy = (180.0 if abs(r_d + 180.0) < 1e-9 else r_d, p_d, 180.0 if abs(y_d + 180.0) < 1e-9 else y_d)
    if prev_rpy_deg is not None and len(prev_rpy_deg) == 3:
        prev3 = tuple(float(prev_rpy_deg[i]) for i in range(3))
        c1, d1 = _wrap_rpy_near(rpy, prev3)
        c2, d2 = _wrap_rpy_near((rpy[0] + 180.0, (180.0 - p_d) if p_d >= 0.0 else (-180.0 - p_d), rpy[2] + 180.0), prev3)
        rpy = c1 if d1 <= d2 else c2
    return (p0, p1, p2), rpy
class _BufferedTelemetryCsvWriter:
    """Bộ ghi CSV telemetry đệm (F11/F08): mở 1 lần, RLock, giới hạn max_bytes, rollback pos0 khi OSError/ENOSPC."""
    HEADER = "uptime_ms,q1_step_deg,q2_step_deg,q3_step_deg,q4_step_deg,q5_step_deg,q6_step_deg,q1_enc_deg,q2_enc_deg,q3_enc_deg,q4_enc_deg,q5_enc_deg,q6_enc_deg,rms_err_deg,max_err_deg,lqr_mode,lqr_wcet_us,lqr_tau_j3_nm,vib_mode,vib_resguard_pm,vib_max_rms_deg\n"
    def __init__(self, path, *, flush_rows = 32, flush_interval_s = 0.5, max_bytes = 50 * 1024 * 1024):
        self.path, self._flush_rows, self._flush_interval_s = str(path), max(1, int(flush_rows)), max(0.05, float(flush_interval_s))
        self._max_bytes, self._lock = max(4096, int(max_bytes)), threading.RLock()
        self._fh, self._buf, self._buf_bytes, self._last_flush_ts, self._bytes_written = None, [], 0, time.monotonic(), 0
        self.last_error, self.failed, self.cap_reached = None, False, False
    def __enter__(self):
        self.open()
        return self
    def __exit__(self, *_exc):
        self.close(fsync=True)
        return False
    def __del__(self):
        with suppress(Exception): self.close(fsync=False)
    @staticmethod
    def _write_all_bytes(fh, raw):
        view = memoryview(raw)
        while len(view):
            try:
                written = fh.write(view)
            except TypeError: written = fh.write(bytes(view))
            if written is None or written <= 0: raise OSError("Ghi đĩa không hoàn tất (None)" if written is None else "Ghi đĩa không hoàn tất (0 byte)")
            view = view[written:]
    @staticmethod
    def _rollback_pos(fh, pos0):
        with suppress(OSError, AttributeError):
            fd = fh.fileno() if hasattr(fh, "fileno") else None
            os.ftruncate(fd, pos0) if fd is not None else fh.truncate(pos0)
            fh.seek(pos0)
    def _clear_buf(self):
        self._buf.clear()
        self._buf_bytes = 0
    def _fail_locked(self, msg, *, cap_reached = False):
        self.failed, self.last_error, self.cap_reached = True, msg, bool(cap_reached)
        self._clear_buf()
        self.close(fsync=False)
        return False
    def open(self):
        with self._lock:
            if self._fh is not None and not self._fh.closed: return True
            try:
                if parent := os.path.dirname(self.path): os.makedirs(parent, exist_ok=True)
                cur_sz = os.path.getsize(self.path) if os.path.isfile(self.path) else 0
                if cur_sz >= self._max_bytes: return self._fail_locked(f"Đạt giới hạn dung lượng Telemetry CSV ({self._max_bytes} B)", cap_reached=True)
                self._fh = open(self.path, "ab", buffering=0)
                if cur_sz == 0:
                    self._write_all_bytes(self._fh, self.HEADER.encode("utf-8"))
                    cur_sz = self._fh.tell()
                self._bytes_written, self._last_flush_ts, self.failed, self.last_error, self.cap_reached = int(cur_sz), time.monotonic(), False, None, False
                return True
            except OSError as exc: return self._fail_locked(str(exc))
    def write_row(self, line, now_s = None):
        with self._lock:
            if self.failed or ((self._fh is None or self._fh.closed) and not self.open()): return False
            line_b = len(line.encode("utf-8"))
            if self._bytes_written + self._buf_bytes + line_b > self._max_bytes:
                if self._buf: self.flush(fsync=False, now_s=now_s)
                if self.failed or self._bytes_written + line_b > self._max_bytes: return self._fail_locked(f"Đạt giới hạn dung lượng Telemetry CSV ({self._max_bytes} B)", cap_reached=(not self.failed))
            self._buf.append(line)
            self._buf_bytes += line_b
            t_now = time.monotonic() if now_s is None else float(now_s)
            return self.flush(now_s=t_now) if (len(self._buf) >= self._flush_rows or (t_now - self._last_flush_ts) >= self._flush_interval_s) else True
    def flush(self, *, fsync = False, now_s = None):
        with self._lock:
            if (fh := self._fh) is None or fh.closed: return not self.failed
            pos0 = None
            try:
                if self._buf:
                    with suppress(OSError): pos0 = int(fh.tell())
                    self._write_all_bytes(fh, "".join(self._buf).encode("utf-8"))
                    self._clear_buf()
                fh.flush()
                with suppress(OSError): self._bytes_written = int(fh.tell())
                if fsync:
                    with suppress(AttributeError): os.fsync(fh.fileno())
                self._last_flush_ts = time.monotonic() if now_s is None else float(now_s)
                return True
            except OSError as exc:
                if pos0 is not None: self._rollback_pos(fh, pos0)
                return self._fail_locked(str(exc))
    def close(self, *, fsync = True):
        with self._lock:
            if (fh := self._fh) is None: return self._clear_buf()
            self.flush(fsync=fsync) if not self.failed else self._clear_buf()
            self._fh = None
            with suppress(OSError): fh.close()
class CompactSerialLink:
    """Kênh truyền UART nhị phân CRC16/CCITT-FALSE (0x29B1) không nghẽn giao diện (F03 Go-Back-N & FT232R pacing)."""
    MAX_INFLIGHT_FRAMES, ACK_TIMEOUT_S, MAX_STREAM_RETRIES = 16, 0.075, 5
    TX_CHUNK_MAX_BYTES, TX_CHUNK_PACING_S, CTRL_RETRY_TIMEOUT_S, CTRL_MAX_RETRIES = 136, 0.0010, 0.15, 3
    def __init__(self, events, serial_factory=None):
        self.events, self._serial_factory = events, serial_factory
        self.port = self._reader_thread = self._stream_segments = self._stream_pvt_arr = self._stream_seq_lock_seq = self._stream_aborted_reason = None
        self.lock, self._stream_lock, self._pump_tx_lock, self._urgent_stop_event = threading.RLock(), threading.RLock(), threading.RLock(), threading.Event()
        self.seq = self._motion_seq = self._ctrl_seq = self._stream_idx = self._gbn_retransmit_count = 0
        self.running = self._stream_seq_locked = self._stream_paused = self._stream_completed_bg = self._queue_full_retry_pending = False
        self._stream_seq_lock_acked, self.active_baud, self._stream_cmd_kind, self._stream_start_seq = True, DEFAULT_BAUD, MOVE, 1
        self._decoder, self._unacked_move_seqs, self._gbn_suppress_seqs, self._inflight = _proto.Decoder(), set(), set(), []
        self._stream_unacked_counts, self._ctrl_inflight, self._pending_ctrl_seqs, self._ctrl_kind_by_seq, self._aborted_stream_nacks = {}, {}, {}, {}, {}
        self.max_inflight, self.ack_timeout_s, self.max_retries = self.MAX_INFLIGHT_FRAMES, self.ACK_TIMEOUT_S, self.MAX_STREAM_RETRIES
        self.tx_chunk_max_bytes, self.tx_chunk_pacing_s, self.ctrl_retry_timeout_s, self.ctrl_max_retries = self.TX_CHUNK_MAX_BYTES, self.TX_CHUNK_PACING_S, self.CTRL_RETRY_TIMEOUT_S, self.CTRL_MAX_RETRIES
        self.is_usb_cdc, self.transport_kind, self.active_port_device = False, "UART", ""
        self._saved_uart_tx_params = None
        self._queue_full_backoff_until = self._last_tx_ts = self.last_rx_ts = self.last_ping_tx_ts = 0.0
        self._queue_full_backoff_s, self._bg_heartbeat_interval_s = 0.040, 0.060
        self._mcu_queued_bg = self._conn_id = self._urgent_stop_gen = self._dropped_status_events = self._urgent_stop_depth = 0
        self._urgent_stop_lock = threading.Lock()
        self._timer_boost_active, self._saved_switch_interval = False, None
        self._win_k32 = self._win_mm = self._win_hires_timer = self._win_stop_evt = self._win_wait_arr = None
        self._diag_recorder = None
        if sys.platform == "win32": self._init_win_hires_pacing()
    def _init_win_hires_pacing(self):
        with suppress(Exception):
            import ctypes
            k32, wmm = ctypes.windll.kernel32, ctypes.windll.winmm
            ht = k32.CreateWaitableTimerExW(None, None, 0x00000002, 0x001F0003)
            if not ht: ht = k32.CreateWaitableTimerW(None, True, None)
            he = k32.CreateEventW(None, True, False, None)
            if ht and he:
                self._win_k32, self._win_mm, self._win_hires_timer, self._win_stop_evt = k32, wmm, ht, he
                self._win_wait_arr = (ctypes.c_void_p * 2)(he, ht)
            else:
                if ht: k32.CloseHandle(ht)
                if he: k32.CloseHandle(he)
    def _close_win_hires_pacing(self):
        self._set_stream_timer_boost(False)
        k32, ht, he = self._win_k32, self._win_hires_timer, self._win_stop_evt
        self._win_hires_timer = self._win_stop_evt = self._win_wait_arr = None
        if k32 is not None:
            for h in (ht, he):
                if h:
                    with suppress(Exception): k32.CloseHandle(h)
    def _set_stream_timer_boost(self, active):
        want = bool(active) and float(getattr(self, "tx_chunk_pacing_s", 0.0) or 0.0) > 0.0
        if want == self._timer_boost_active: return
        self._timer_boost_active = want
        if want:
            if self._win_mm is not None:
                with suppress(Exception): self._win_mm.timeBeginPeriod(1)
            with suppress(Exception):
                self._saved_switch_interval = float(sys.getswitchinterval())
                if self._saved_switch_interval > 0.001: sys.setswitchinterval(0.001)
        else:
            if self._win_mm is not None:
                with suppress(Exception): self._win_mm.timeEndPeriod(1)
            if self._saved_switch_interval is not None:
                prev_sw, self._saved_switch_interval = self._saved_switch_interval, None
                with suppress(Exception): sys.setswitchinterval(prev_sw)
    def _enter_urgent_stop(self):
        with self._urgent_stop_lock:
            self._urgent_stop_gen += 1
            self._urgent_stop_depth += 1
            self._urgent_stop_event.set()
            if self._win_k32 is not None and self._win_stop_evt:
                with suppress(Exception): self._win_k32.SetEvent(self._win_stop_evt)
    def _leave_urgent_stop(self, *, force_clear = False):
        with self._urgent_stop_lock:
            self._urgent_stop_depth = 0 if force_clear else max(0, self._urgent_stop_depth - 1)
            if self._urgent_stop_depth == 0:
                self._urgent_stop_event.clear()
                if self._win_k32 is not None and self._win_stop_evt:
                    with suppress(Exception): self._win_k32.ResetEvent(self._win_stop_evt)
    def _put_event_nonblock(self, ev):
        """Đưa sự kiện vào hàng đợi không chặn _reader_loop (F11/C7): khi đầy chỉ bỏ gói STATUS cũ nhất."""
        q = self.events
        with suppress(Exception):
            q.put_nowait(ev)
            return True
        is_st = len(ev) >= 2 and ev[0] == "packet" and int(ev[1]) == STATUS
        self._dropped_status_events += 1
        if (mtx := getattr(q, "mutex", None)) is not None and (dq := getattr(q, "queue", None)) is not None:
            with mtx:
                drop_i = next((i for i, it in enumerate(dq) if len(it) >= 2 and it[0] == "packet" and int(it[1]) == STATUS), -1)
                if drop_i < 0 and not is_st and dq: drop_i = next((i for i, it in enumerate(dq) if it[0] not in ("disconnect", "stream_abort", "stream_nack")), -1)
                if drop_i >= 0:
                    del dq[drop_i]
                    dq.append(ev)
                    if (ne := getattr(q, "not_empty", None)) is not None: ne.notify()
                    return True
                if is_st: return False
        if not is_st:
            with suppress(Exception):
                q.get_nowait()
                q.put_nowait(ev)
                return True
        return False
    def _drain_events(self):
        with suppress(Exception):
            while True: self.events.get_nowait()
    @property
    def is_open(self):
        return bool((p := self.port) is not None and getattr(p, "is_open", False))
    @property
    def is_streaming(self):
        with self._stream_lock: return bool(self._stream_segments is not None or self._inflight)
    def _alive_port_locked(self):
        return p if (self.running and (p := self.port) is not None and getattr(p, "is_open", False)) else None
    def _reset_link_counters_locked(self):
        for _d in (self._ctrl_inflight, self._pending_ctrl_seqs, self._ctrl_kind_by_seq): _d.clear()
        self._last_tx_ts = self.last_rx_ts = self.last_ping_tx_ts = 0.0
        self._mcu_queued_bg = 0
        self._leave_urgent_stop(force_clear=True)
    def _reset_stream_state_locked(self):
        self._stream_idx = self._mcu_queued_bg = 0
        for col in (self._unacked_move_seqs, self._stream_unacked_counts, self._inflight, self._gbn_suppress_seqs): col.clear()
        self._stream_paused = self._stream_completed_bg = self._stream_seq_locked = self._queue_full_retry_pending = False
        self._stream_seq_lock_seq, self._stream_seq_lock_acked, self._queue_full_backoff_until = None, True, 0.0
    def _queue_full_watermark(self):
        cap = min(QUEUE_CAP, max(24, int(self.max_inflight))) if (int(self._stream_cmd_kind) == PVT_Q46 and int(self.max_inflight) >= 16) else min(QUEUE_CAP, max(8, int(self.max_inflight)))
        return max(0, cap - 4)
    def _arm_queue_full_backoff_locked(self, seq):
        bo_s, wm = max(0.030, min(0.050, float(getattr(self, "_queue_full_backoff_s", 0.040)))), self._queue_full_watermark()
        self._queue_full_backoff_until, self._queue_full_retry_pending = max(float(self._queue_full_backoff_until), time.monotonic() + bo_s), True
        self._mcu_queued_bg = max(int(self._mcu_queued_bg), wm + 1)
        self._put_event_nonblock(("stream_retry", f"STM32 QUEUE_FULL (NACK=4 seq {int(seq)}): tạm giãn {int(round(bo_s * 1000.0))} ms chờ đệm <= {wm}", self._conn_id))
        return True
    def _pace_wait(self, p_s, stop_gen0 = None):
        ev = self._urgent_stop_event
        aborted = lambda: ev.is_set() or (stop_gen0 is not None and self._urgent_stop_gen != stop_gen0)
        if p_s <= 0.0 or aborted(): return aborted()
        now = time.perf_counter()
        deadline = (self._last_tx_ts + p_s) if self._last_tx_ts > 0.0 else (now + p_s)
        if (rem := deadline - now) <= 0.0: return aborted()
        if self._win_k32 is not None and self._win_hires_timer and self._win_wait_arr is not None:
            import ctypes
            due = ctypes.c_longlong(-max(1, int(rem * 10_000_000.0)))
            if self._win_k32.SetWaitableTimer(self._win_hires_timer, ctypes.byref(due), 0, None, None, False):
                res = self._win_k32.WaitForMultipleObjects(2, self._win_wait_arr, False, max(2, int(rem * 1000.0) + 50))
                if res == 0: return True
                return aborted()
        if rem > 0.020 and ev.wait(rem - 0.016): return True
        while time.perf_counter() < deadline:
            if aborted(): return True
            time.sleep(0)
        return aborted()
    def _next_motion_seq(self):
        self.seq = self._motion_seq = (self._motion_seq + 1) & 0xFF
        return self._motion_seq
    def _next_ctrl_seq(self, busy_motion_seqs = None):
        now_t = time.monotonic()
        busy = (set(busy_motion_seqs) if busy_motion_seqs else set()) | set(self._pending_ctrl_seqs.keys()) | set(self._ctrl_inflight.keys()) | {k for k, v in self._ctrl_kind_by_seq.items() if v[0] == PING and (now_t - v[1]) < 1.5}
        for _ in range(256):
            self._ctrl_seq = ((self._ctrl_seq + 1) & 0xFF) or 1
            if self._ctrl_seq not in busy: break
        self.seq = self._ctrl_seq
        return self._ctrl_seq
    def _snapshot_busy_motion_seqs(self):
        with self._stream_lock:
            busy = set(self._unacked_move_seqs)
            if self._stream_segments is not None: busy.update((self._motion_seq + k) & 0xFF for k in range(1, 160))
            return busy
    def _write_chunked(self, port_obj, data, *, chunk_size = None, pacing_s = None, urgent = False, pace_before_first = False, stop_gen0 = None):
        """Ghi trọn khung UART (<= 136 B trong 1 lần write, không cắt đôi giữa khung); pacing chỉ giữa các khung/chunk > c_max; STOP ngắt tức thì."""
        if not (raw := bytes(data)): return 0
        if urgent:
            port_obj.write(raw)
            self._last_tx_ts = time.perf_counter()
            return len(raw)
        c_max, p_s, n = max(1, min(256, int(self.tx_chunk_max_bytes if chunk_size is None else chunk_size))), float(self.tx_chunk_pacing_s if pacing_s is None else pacing_s), len(raw)
        for off in range(0, n, c_max):
            if self._urgent_stop_event.is_set() or (stop_gen0 is not None and self._urgent_stop_gen != stop_gen0): return off
            if (off > 0 or (pace_before_first and (n > c_max or self._last_tx_ts > 0.0))) and self._pace_wait(p_s, stop_gen0): return off
            if self._urgent_stop_event.is_set() or (stop_gen0 is not None and self._urgent_stop_gen != stop_gen0): return off
            port_obj.write(raw[off : off + c_max])
            self._last_tx_ts = time.perf_counter()
        return n
    def _open_port_obj(self, port_name, baud, *, is_usb_cdc = False):
        p_s = _hah.extract_com_device(port_name) or str(port_name or "").strip()
        b_i, usb_mode, kw = int(baud), bool(is_usb_cdc), {"timeout": 0.015, "write_timeout": 0.08}
        if (factory := self._serial_factory) is not None:
            try:
                p = factory(port=p_s, baudrate=b_i, **kw)
            except TypeError:
                p = factory(p_s, b_i)
            with suppress(Exception):
                p.dtr = usb_mode
                p.rts = usb_mode
            return p
        ser_cls = _get_serial_module().Serial
        if not getattr(ser_cls, "__module__", "").startswith("serial"):
            p = ser_cls(port=p_s, baudrate=b_i, **kw)
            with suppress(Exception):
                p.dtr = usb_mode
                p.rts = usb_mode
            return p
        p = ser_cls(None, b_i, rtscts=False, dsrdtr=False, **kw)
        p.port = p_s
        with suppress(Exception):
            p.dtr = usb_mode
            p.rts = usb_mode
        p.open()
        if usb_mode:
            with suppress(Exception):
                p.dtr = True
                p.rts = True
        return p
    def open(self, port_name, baud, *, is_usb_cdc = None):
        self.close()
        usb_mode = ("[USB-C" in str(port_name or "").upper()) if is_usb_cdc is None else bool(is_usb_cdc)
        dev_name = _hah.extract_com_device(port_name) or str(port_name or "").strip()
        if usb_mode:
            if self._saved_uart_tx_params is None:
                self._saved_uart_tx_params = (int(self.tx_chunk_max_bytes), float(self.tx_chunk_pacing_s))
            self.tx_chunk_max_bytes = 256
            self.tx_chunk_pacing_s = 0.0
        elif self._saved_uart_tx_params is not None:
            self.tx_chunk_max_bytes, self.tx_chunk_pacing_s = self._saved_uart_tx_params
            self._saved_uart_tx_params = None
        self.is_usb_cdc = usb_mode
        self.transport_kind = "USB-C" if usb_mode else "UART"
        self.active_port_device = dev_name
        if sys.platform == "win32" and self._win_hires_timer is None: self._init_win_hires_pacing()
        p = self._open_port_obj(dev_name, baud, is_usb_cdc=usb_mode)
        with self.lock:
            self._conn_id += 1
            conn_id, self.port, self.active_baud, self.running = self._conn_id, p, int(baud), True
            self._decoder.reconnect_reset()
            self._reset_link_counters_locked()
        self._drain_events()
        self.cancel_stream(send_unlock=False)
        self._reader_thread = threading.Thread(target=self._reader_loop, args=(p, conn_id), daemon=True)
        self._reader_thread.start()
        try:
            ver_seq = self.send(APP_VERSION_QUERY, b"")
            self.send(PING, b"")
        except Exception:
            self.close()
            raise
        return ver_seq if ver_seq is not None else 0
    def close(self):
        self._enter_urgent_stop()
        self._set_stream_timer_boost(False)
        try:
            self.cancel_stream(send_unlock=False)
            with self.lock:
                self._conn_id += 1
                self.running, p, self.port, th, self._reader_thread = False, self.port, None, self._reader_thread, None
                self._reset_link_counters_locked()
            if p is not None:
                for fn_nm in ("cancel_read", "cancel_write", "close"):
                    if callable(fn := getattr(p, fn_nm, None)):
                        with suppress(Exception): fn()
            if th is not None and th is not threading.current_thread() and th.is_alive():
                with suppress(Exception): th.join(timeout=0.5)
            with self._stream_lock: self._aborted_stream_nacks.clear()
            self._drain_events()
        finally:
            self._leave_urgent_stop(force_clear=True)
            self._close_win_hires_pacing()
    def _drop_ctrl_seq_locked(self, sq, *, drop_inflight = False):
        if drop_inflight: self._ctrl_inflight.pop(sq, None)
        self._pending_ctrl_seqs.pop(sq, None)
        self._ctrl_kind_by_seq.pop(sq, None)
    def discard_pending_ctrl_seqs(self, *seqs):
        if valid := tuple(int(s) for s in seqs if s is not None):
            with self.lock:
                for s_i in valid: self._drop_ctrl_seq_locked(s_i)
    def pop_ctrl_kind(self, seq):
        with self.lock: return self._ctrl_kind_by_seq.pop(int(seq), None)
    def pop_aborted_stream_nack(self, seq):
        with self._stream_lock: return self._aborted_stream_nacks.pop(int(seq), None)
    def _purge_ctrl_kind_locked(self, kind):
        for k_old in [k for k, v in self._ctrl_inflight.items() if v[0] == kind]: self._ctrl_inflight.pop(k_old, None)
    def _track_ctrl_tx_locked(self, seq_now, kind, pl_b, raw, now_t, *, track_retry):
        self._ctrl_kind_by_seq[seq_now] = (kind, now_t)
        if kind != PING:
            self._pending_ctrl_seqs[seq_now] = now_t
            if len(self._pending_ctrl_seqs) > 32:
                cutoff = now_t - 2.0
                for k_old in [k for k, ts in self._pending_ctrl_seqs.items() if ts < cutoff]: self._drop_ctrl_seq_locked(k_old)
                while len(self._pending_ctrl_seqs) > 32: self._drop_ctrl_seq_locked(next(iter(self._pending_ctrl_seqs)))
        if len(self._ctrl_kind_by_seq) > 64:
            for k_old in [k for k in list(self._ctrl_kind_by_seq.keys())[:len(self._ctrl_kind_by_seq) - 64] if k not in self._pending_ctrl_seqs]: self._ctrl_kind_by_seq.pop(k_old, None)
        if kind == STOP: self._ctrl_inflight.clear()
        elif track_retry and kind in _RETRYABLE_CTRL_KINDS:
            self._purge_ctrl_kind_locked(kind)
            self._ctrl_inflight[seq_now] = [kind, pl_b, raw, now_t, 0]
    def _send_stream_seq_lock_locked(self, *, enable, start_seq = 0):
        """Gửi CMD_STREAM_SEQ_LOCK (0x2B) bằng _ctrl_seq (được gọi bên trong _stream_lock)."""
        busy = set(self._unacked_move_seqs) | ({int(start_seq) & 0xFF} if enable else set())
        with self.lock:
            if (p := self._alive_port_locked()) is None:
                self._stream_seq_locked, self._stream_seq_lock_seq, self._stream_seq_lock_acked = False, None, True
                return None
            seq_now = self._next_ctrl_seq(busy)
            raw = _proto.pack_stream_seq_lock(int(start_seq) & 0xFF, seq_now, enable=1 if enable else 0)
            self._write_chunked(p, raw, urgent=False)
            self._purge_ctrl_kind_locked(STREAM_SEQ_LOCK)
            self._track_ctrl_tx_locked(seq_now, STREAM_SEQ_LOCK, raw[6:-2], raw, time.monotonic(), track_retry=bool(enable))
            self._stream_seq_locked, self._stream_seq_lock_seq, self._stream_seq_lock_acked = (True, int(seq_now), False) if enable else (False, None, True)
            return seq_now
    def send(self, kind, payload = b"", *, track_retry = True, expected_conn_id = None):
        """Chỉ gửi khung UART khi cổng COM thực sự đang mở; tuyệt đối không phát UART khi offline."""
        k_int, pl_b = int(kind), bytes(payload)
        is_stop, is_motion = (k_int == STOP), (k_int in _MOTION_STREAM_KINDS)
        if is_stop:
            self._enter_urgent_stop()
            ms = int(self._motion_seq)
            busy = {(ms - k) & 0xFF for k in range(-2, max(16, int(self.max_inflight)) + 1)}
        else: busy = None if is_motion else self._snapshot_busy_motion_seqs()
        try:
            with self.lock:
                if (expected_conn_id is not None and self._conn_id != int(expected_conn_id)) or (p := self._alive_port_locked()) is None: return None
                seq_now = self._next_motion_seq() if is_motion else self._next_ctrl_seq(busy)
                raw = _proto.frame(k_int, seq_now, pl_b)
                self._write_chunked(p, raw, urgent=is_stop)
                now_t = time.monotonic()
                if k_int == PING: self.last_ping_tx_ts = now_t
                if not is_motion: self._track_ctrl_tx_locked(seq_now, k_int, pl_b, raw, now_t, track_retry=track_retry)
                return seq_now
        finally:
            if is_stop: self._leave_urgent_stop()
    def _abort_seq_lock_stream_locked(self, abort_msg):
        had_stream = self._stream_segments is not None or bool(self._inflight)
        cid = self._conn_id
        self._stream_seq_locked, self._stream_seq_lock_seq, self._stream_seq_lock_acked = False, None, True
        if had_stream:
            self._stream_aborted_reason = abort_msg
            self.cancel_stream(send_unlock=False)
            self._put_event_nonblock(("stream_abort", abort_msg, cid))
    def _check_queue_full_backoff_locked(self, now_t, mcu_queued):
        """Trả về (was_pending, resent_gbn): tạm giãn tới khi đệm <= watermark hoặc hết 30–50 ms rồi GBN."""
        if not self._queue_full_retry_pending: return False, False
        if int(mcu_queued) > self._queue_full_watermark() and now_t < float(self._queue_full_backoff_until): return True, False
        self._queue_full_retry_pending, self._queue_full_backoff_until = False, 0.0
        resent = bool(self._handle_go_back_n_locked(trigger_seq=self._inflight[0][0], reason="NACK=4 QUEUE_FULL (sau giãn đệm)", now_s=now_t)) if self._inflight else False
        return True, resent
    def _handle_move_nack_locked(self, seq, rc):
        if rc == NACK_OUT_OF_ORDER and self._inflight: return self._handle_go_back_n_locked(trigger_seq=int(seq), reason=f"NACK=10 (seq {int(seq)})")
        if rc == NACK_QUEUE_FULL and self._inflight: return self._arm_queue_full_backoff_locked(int(seq))
        self.cancel_stream(send_unlock=True)
        return False
    def ack_ctrl(self, seq, *, resp_kind = None, if_pending = False):
        s_int, was_seq_lock = int(seq), False
        with self.lock:
            if if_pending and s_int not in self._ctrl_inflight and s_int not in self._pending_ctrl_seqs and s_int not in self._ctrl_kind_by_seq: return False
            entry = self._ctrl_inflight.pop(s_int, None)
            self._pending_ctrl_seqs.pop(s_int, None)
            if resp_kind is not None and int(resp_kind) not in (ACK, NACK): self._ctrl_kind_by_seq.pop(s_int, None)
            if (entry is not None and int(entry[0]) == STREAM_SEQ_LOCK) or (self._stream_seq_lock_seq is not None and s_int == int(self._stream_seq_lock_seq)):
                was_seq_lock = True
                self._purge_ctrl_kind_locked(STREAM_SEQ_LOCK)
            if resp_kind is not None and (clear_kind := {RESP_LQR_DIAG: CMD_LQR_DIAG, RESP_VIB_DIAG: CMD_VIB_DIAG, DIAGNOSTIC: DIAGNOSTIC, DISCONNECT_POSE: GET_DISCONNECT_POSE, RESP_AXIS_SCALE: CMD_AXIS_SCALE_QUERY, RESP_SOFT_LIMITS: CMD_SOFT_LIMITS_QUERY}.get(int(resp_kind))) is not None:
                self._purge_ctrl_kind_locked(clear_kind)
        if was_seq_lock:
            with self._stream_lock:
                if resp_kind is not None and int(resp_kind) == NACK:
                    self._abort_seq_lock_stream_locked(f"Dừng luồng chuyển động an toàn: STM32 NACK lệnh STREAM_SEQ_LOCK (0x2B seq {s_int})")
                    return False
                self._stream_seq_lock_seq, self._stream_seq_lock_acked = None, True
        return was_seq_lock
    def _consume_internal_ctrl_seq(self, seq):
        with self.lock:
            ent = self._ctrl_kind_by_seq.get(int(seq))
            return (self._ctrl_kind_by_seq.pop(int(seq), None) is not None) if (ent is not None and int(ent[0]) in (PING, STREAM_SEQ_LOCK)) else False
    def check_ctrl_retries(self, now_s = None, *, expected_conn_id = None):
        """Gửi lại <= 3 lần (timeout 150 ms) cho lệnh cấu hình/chẩn đoán quan trọng khi chưa có ACK."""
        resent, exhausted, seq_lock_exhausted = 0, [], False
        with self.lock:
            if (expected_conn_id is not None and self._conn_id != int(expected_conn_id)) or not self._ctrl_inflight: return 0
            if (p := self._alive_port_locked()) is None: return self._ctrl_inflight.clear() or 0
            now_t, timeout_s, max_ret, cid = (time.monotonic() if now_s is None else float(now_s)), float(self.ctrl_retry_timeout_s), int(self.ctrl_max_retries), self._conn_id
            for sq, entry in list(self._ctrl_inflight.items()):
                if (now_t - float(entry[3])) < timeout_s: continue
                if int(entry[4]) < max_ret:
                    self._write_chunked(p, entry[2], urgent=False)
                    entry[3], entry[4], resent = now_t, int(entry[4]) + 1, resent + 1
                else:
                    self._drop_ctrl_seq_locked(sq, drop_inflight=True)
                    seq_lock_exhausted |= (int(entry[0]) == STREAM_SEQ_LOCK)
                    if int(entry[0]) not in (CMD_LQR_DIAG, CMD_VIB_DIAG): exhausted.append((int(entry[0]), int(sq), int(entry[4]), cid))
        if seq_lock_exhausted:
            with self._stream_lock: self._abort_seq_lock_stream_locked(f"Dừng luồng chuyển động an toàn: quá hạn ACK STREAM_SEQ_LOCK (0x2B) sau {int(self.ctrl_max_retries)} lần thử lại")
        for ex_t in exhausted: self._put_event_nonblock(("ctrl_retry_exhausted", *ex_t))
        return resent
    @staticmethod
    def _build_pvt_fast_array(segments):
        raw_t, n_seg = getattr(segments, "_pvt_raw", None), len(segments)
        if not (isinstance(raw_t, tuple) and len(raw_t) == 5 and n_seg > 0 and len(raw_t[0]) == n_seg and float(raw_t[4]) > 0.0): return None
        with suppress(Exception):
            import numpy as np
            dt_slots, dp, v0_raw, v1_raw, vscale = raw_t
            inv_vs, arr = 1.0 / float(vscale), np.empty((n_seg, 19), dtype=np.float64)
            arr[:, 0], arr[:, 1:7], arr[:, 7:13], arr[:, 13:19] = dt_slots, dp, v0_raw * inv_vs, v1_raw * inv_vs
            return arr
        return None
    def start_move_stream(self, segments, *, cmd_kind = MOVE):
        with self._stream_lock:
            has_raw = bool(segments) and getattr(segments, "_pvt_raw", None) is not None
            self._stream_segments, self._stream_cmd_kind = (segments if has_raw else (list(segments) if segments else None)), int(cmd_kind)
            self._stream_pvt_arr = self._build_pvt_fast_array(self._stream_segments) if (has_raw and int(cmd_kind) in (PVT, PVT_BATCH, PVT_Q46)) else None
            self._reset_stream_state_locked()
            self._stream_aborted_reason = None
            if self._stream_segments:
                self._set_stream_timer_boost(True)
                next_s = (self._motion_seq + 1) & 0xFF
                if next_s == 0: self._motion_seq, next_s = 0, 1
                self._stream_start_seq = next_s
                if self.is_open: self._send_stream_seq_lock_locked(enable=True, start_seq=next_s)
                if (rec := getattr(self, "_diag_recorder", None)) is not None and rec.active: rec.on_event("STREAM_START", f"segs={len(self._stream_segments)} kind=0x{int(cmd_kind):02X} start_seq={next_s}")
            else: self._set_stream_timer_boost(False)
    def cancel_stream(self, *, send_unlock = True):
        self._set_stream_timer_boost(False)
        with self._stream_lock:
            was_active = self._stream_segments is not None
            was_locked, self._stream_segments, self._stream_pvt_arr, self._stream_cmd_kind = bool(self._stream_seq_locked), None, None, MOVE
            self._reset_stream_state_locked()
            with self.lock: self._purge_ctrl_kind_locked(STREAM_SEQ_LOCK)
            if send_unlock and was_locked and self.is_open:
                with suppress(Exception): self._send_stream_seq_lock_locked(enable=False, start_seq=0)
            if was_active and (rec := getattr(self, "_diag_recorder", None)) is not None and rec.active:
                rec.on_event("STREAM_CANCEL", f"send_unlock={int(bool(send_unlock))}")
    def consume_bg_stream_done(self):
        with self._stream_lock:
            done, self._stream_completed_bg = bool(self._stream_completed_bg), False
            return done
    def set_paused(self, paused):
        with self._stream_lock:
            self._stream_paused = bool(paused)
            if not self._stream_paused and self._inflight:
                now_t = time.monotonic()
                self._inflight = [(s, idx, fb, now_t, r) for (s, idx, fb, _ts, r) in self._inflight]
    def remaining_cushion_ms(self, feed_pct = 100.0):
        with self._stream_lock:
            if not (segs := self._stream_segments): return 0.0
            n_if = sum(self._stream_unacked_counts.values()) if self._stream_unacked_counts else len(self._unacked_move_seqs)
            unit_us = PVT_SLOT_US if self._stream_cmd_kind in (PVT, PVT_BATCH, PVT_Q46) else 1.0
            us_sum = sum((float(it.get("dt_slots", it.get("slots", 0.0))) * PVT_SLOT_US if ("dt_slots" in it or "slots" in it) else float(it.get("dt_us", 0.0))) if isinstance(it, dict) else float(it[0]) * unit_us for it in segs[max(0, self._stream_idx - n_if) : min(len(segs), self._stream_idx)])
        return (us_sum * 0.001) / max(0.10, float(feed_pct) / 100.0)
    def _stop_aborted(self, stop_gen0):
        return self._urgent_stop_event.is_set() or self._urgent_stop_gen != stop_gen0
    def _send_motion_frame_locked(self, cmd_kind, payload, stream_idx, seg_count, *, pace_before_first = False):
        """Đóng gói và gửi 1 khung chuyển động bằng _motion_seq, lưu vào cửa sổ _inflight."""
        stop_gen0 = self._urgent_stop_gen
        if self._stop_aborted(stop_gen0) or (pace_before_first and self._last_tx_ts > 0.0 and self._pace_wait(float(self.tx_chunk_pacing_s), stop_gen0)) or self._stop_aborted(stop_gen0): return None
        with self.lock:
            if self._stop_aborted(stop_gen0) or (p := self._alive_port_locked()) is None: return None
            seq_now = self._next_motion_seq()
            raw = _proto.frame(int(cmd_kind), seq_now, bytes(payload))
            if self._write_chunked(p, raw, urgent=False, pace_before_first=False, stop_gen0=stop_gen0) < len(raw): return None
            sent_ts = time.monotonic()
        self._inflight.append((int(seq_now), int(stream_idx), raw, sent_ts, 0))
        self._unacked_move_seqs.add(int(seq_now))
        self._stream_unacked_counts[int(seq_now)] = int(seg_count)
        return int(seq_now)
    def _handle_go_back_n_locked(self, *, trigger_seq = None, reason = "", now_s = None):
        """Go-Back-N: gửi lại từng khung trong _inflight, khóa self.lock theo từng khung & STOP < 0.5 ms."""
        if self._stream_paused or self._stream_segments is None or not self._inflight or not self.is_open: return False
        if trigger_seq is not None and int(trigger_seq) in self._gbn_suppress_seqs and "NACK" in reason:
            self._gbn_suppress_seqs.discard(int(trigger_seq))
            return True
        h_seq, h_idx, _hb, _ht, h_retries = self._inflight[0]
        next_retries, cid = int(h_retries) + 1, self._conn_id
        if next_retries > int(self.max_retries):
            self._stream_aborted_reason = f"Dừng luồng chuyển động an toàn: vượt quá {self.max_retries} lần Go-Back-N từ seq {h_seq} (idx={h_idx}, {reason})"
            self.cancel_stream(send_unlock=True)
            self._put_event_nonblock(("stream_abort", self._stream_aborted_reason, cid))
            return False
        if trigger_seq is not None and "NACK" in reason and (trig_pos := next((i for i, e in enumerate(self._inflight) if e[0] == int(trigger_seq)), -1)) >= 0: self._gbn_suppress_seqs.update(int(e[0]) for e in self._inflight[trig_pos + 1 :])
        self._gbn_retransmit_count += 1
        if h_idx == 0 and self._stream_seq_locked and not self._stream_seq_lock_acked and "NACK" in reason: self._send_stream_seq_lock_locked(enable=True, start_seq=h_seq)
        stop_gen0, p_s, new_inflight = self._urgent_stop_gen, float(self.tx_chunk_pacing_s), []
        for i, (e_seq, e_idx, e_bytes, _e_ts, e_ret) in enumerate(self._inflight):
            if self._stream_segments is None or self._stop_aborted(stop_gen0) or ((i > 0 or len(e_bytes) > self.tx_chunk_max_bytes) and self._last_tx_ts > 0.0 and self._pace_wait(p_s, stop_gen0)) or self._stream_segments is None or self._stop_aborted(stop_gen0): return False
            with self.lock:
                if self._stream_segments is None or self._stop_aborted(stop_gen0) or (p := self._alive_port_locked()) is None: return False
                if self._write_chunked(p, e_bytes, urgent=False, pace_before_first=False, stop_gen0=stop_gen0) < len(e_bytes): return False
                t_now = time.monotonic() if now_s is None else float(now_s)
            new_inflight.append((e_seq, e_idx, e_bytes, t_now, next_retries if i == 0 else max(int(e_ret), next_retries)))
        self._inflight = new_inflight
        self._put_event_nonblock(("stream_retry", f"Go-Back-N lần {next_retries}/{self.max_retries}: gửi lại {len(new_inflight)} khung từ seq {h_seq} (idx={h_idx}, {reason})", cid))
        return True
    def check_inflight_timeouts(self, now_s = None, *, expected_conn_id = None):
        with self._pump_tx_lock:
            with self._stream_lock:
                if (expected_conn_id is not None and int(self._conn_id) != int(expected_conn_id)) or self._stream_paused or not self._inflight or not self.is_open: return False
                now_t = time.monotonic() if now_s is None else float(now_s)
                was_bo, resent_bo = self._check_queue_full_backoff_locked(now_t, self._mcu_queued_bg)
                if was_bo: return resent_bo
                head = self._inflight[0]
                return bool(self._handle_go_back_n_locked(trigger_seq=head[0], reason=f"Quá hạn ACK {int(round((now_t - float(head[3])) * 1000.0))} ms", now_s=now_t)) if (now_t - float(head[3])) >= float(self.ack_timeout_s) else False
    def on_move_nack(self, seq, reason_code = -1):
        with self._pump_tx_lock:
            with self._stream_lock: return self._handle_move_nack_locked(int(seq), int(reason_code))
    def on_move_ack(self, seq, accepted, *, nack_reason = None):
        s_int = int(seq)
        if not accepted:
            with self._pump_tx_lock:
                with self._stream_lock:
                    self._handle_move_nack_locked(s_int, -1 if nack_reason is None else int(nack_reason))
                    return False
        with self._stream_lock:
            self._unacked_move_seqs.discard(s_int)
            self._mcu_queued_bg = min(QUEUE_CAP, int(self._mcu_queued_bg) + int(self._stream_unacked_counts.pop(s_int, 1) or 1))
            self._gbn_suppress_seqs.discard(s_int)
            if self._stream_seq_lock_seq is not None or not self._stream_seq_lock_acked:
                self._stream_seq_lock_seq, self._stream_seq_lock_acked = None, True
                with self.lock: self._purge_ctrl_kind_locked(STREAM_SEQ_LOCK)
            if self._inflight: self._inflight = [e for e in self._inflight if e[0] != s_int]
            if self._stream_paused: return False
            done = bool(self._stream_segments is not None and self._stream_idx >= len(self._stream_segments) and not self._inflight and not self._unacked_move_seqs)
            if done:
                total_segs = len(self._stream_segments)
                self._stream_segments = self._stream_pvt_arr = None
                self._set_stream_timer_boost(False)
                if self._stream_seq_locked and self.is_open: self._send_stream_seq_lock_locked(enable=False, start_seq=0)
                if (rec := getattr(self, "_diag_recorder", None)) is not None and rec.active:
                    rec.on_event("STREAM_DONE", f"segs={total_segs} last_seq={s_int}")
            return done
    def pump_move_stream(self, mcu_queued):
        if not self.is_open: return self.cancel_stream(send_unlock=False) or 0
        if not self._pump_tx_lock.acquire(blocking=False): return 0
        try:
            self.check_inflight_timeouts()
            staged, p_s, stop_gen0 = [], float(self.tx_chunk_pacing_s), self._urgent_stop_gen
            with self._stream_lock:
                self._mcu_queued_bg = int(mcu_queued)
                was_bo, resent_bo = self._check_queue_full_backoff_locked(time.monotonic(), int(mcu_queued))
                if (was_bo and (not resent_bo or self._inflight)) or self._stream_paused or (self._stream_seq_locked and not self._stream_seq_lock_acked) or not (segs := self._stream_segments): return 0
                pvt_arr, rem, cmd_k = self._stream_pvt_arr, len(segs) - self._stream_idx, int(self._stream_cmd_kind)
                if cmd_k == PVT_Q46:
                    mcu_cap = min(QUEUE_CAP, max(24, int(self.max_inflight))) if int(self.max_inflight) >= 16 else max(1, int(self.max_inflight))
                    wire_cap, lo_wm, hi_wm = min(mcu_cap, 12), min(10, max(1, mcu_cap - 4)), min(22, mcu_cap)
                else:
                    mcu_cap = max(1, min(int(self.max_inflight), 16))
                    wire_cap, lo_wm, hi_wm = mcu_cap, min(6, max(1, mcu_cap - 2)), min(14, mcu_cap)
                if rem <= 0 or (frame_budget := max(0, wire_cap - len(self._inflight))) <= 0: return 0
                in_flight_slots = sum(self._stream_unacked_counts.values()) if self._stream_unacked_counts else len(self._inflight)
                pacing_fn = getattr(_proto, "compute_lookahead_queue_pacing_batch", None)
                n_send = pacing_fn(int(mcu_queued), int(in_flight_slots), rem, queue_cap=min(QUEUE_CAP, mcu_cap), low_watermark=lo_wm, high_watermark=hi_wm, max_batch=min(8, frame_budget)) if callable(pacing_fn) else min(rem, 8, max(0, mcu_cap - int(mcu_queued) - int(in_flight_slots)))
                if (n_send := min(int(n_send), max(0, mcu_cap - int(mcu_queued) - int(in_flight_slots)))) <= 0: return 0
                items = []
                if cmd_k == MOVE: items = [(MOVE, struct.pack("<I6i", int(dt_us), *(int(x) for x in dp)), 1) for dt_us, dp in segs[self._stream_idx : self._stream_idx + min(n_send, frame_budget)]]
                elif cmd_k == PVT_BATCH:
                    left, src_seq, pack_b, pack_s, cur_i = n_send, (pvt_arr if pvt_arr is not None else segs), getattr(_proto, "pack_pvt_batch_frames", None), getattr(_proto, "pack_pvt_frames_batch", None), self._stream_idx
                    while left > 0 and len(items) < frame_budget and cur_i < len(segs):
                        grp, frames_out, counts_out = src_seq[cur_i : cur_i + min(3, left, len(segs) - cur_i)], None, None
                        if callable(pack_b):
                            with suppress(ValueError): frames_out, counts_out = pack_b(grp, start_seq=0, max_per_frame=3, as_bytes=False, return_counts=True)
                        if not frames_out and callable(pack_s): frames_out, counts_out = pack_s(grp, start_seq=0, as_bytes=False), None
                        if not frames_out: break
                        counts_out = counts_out or ([1] * len(frames_out))
                        for fr, ci in zip(frames_out, counts_out):
                            if len(items) >= frame_budget: break
                            items.append((int(fr[2]), bytes(fr[6:-2]), int(ci)))
                            cur_i += int(ci)
                            left -= int(ci)
                elif callable(pack_fn := (getattr(_proto, "pack_pvt_q46_frames", None) if cmd_k == PVT_Q46 else None) or getattr(_proto, "pack_pvt_frames_batch", None)):
                    items = [(int(fr[2]), bytes(fr[6:-2]), 1) for fr in pack_fn((pvt_arr if pvt_arr is not None else segs)[self._stream_idx : self._stream_idx + min(n_send, frame_budget)], start_seq=0, as_bytes=False)]
                t_reg = time.monotonic()
                for k_c, pl_b, cnt_i in items[:frame_budget]:
                    if self._stop_aborted(stop_gen0): break
                    seq_now = self._next_motion_seq()
                    raw = _proto.frame(int(k_c), seq_now, bytes(pl_b))
                    s_idx = int(self._stream_idx)
                    self._inflight.append((int(seq_now), s_idx, raw, t_reg, 0))
                    self._unacked_move_seqs.add(int(seq_now))
                    self._stream_unacked_counts[int(seq_now)] = int(cnt_i)
                    self._stream_idx += int(cnt_i)
                    staged.append((int(seq_now), s_idx, raw, int(cnt_i)))
            sent_cnt = 0
            for fi, (seq_now, s_idx, raw, cnt_i) in enumerate(staged):
                ok_tx = False
                if not self._stop_aborted(stop_gen0) and not (fi > 0 and self._last_tx_ts > 0.0 and self._pace_wait(p_s, stop_gen0)) and not self._stop_aborted(stop_gen0):
                    with self.lock:
                        if not self._stop_aborted(stop_gen0) and (p := self._alive_port_locked()) is not None:
                            ok_tx = self._write_chunked(p, raw, urgent=False, pace_before_first=False, stop_gen0=stop_gen0) >= len(raw)
                            sent_ts = time.monotonic()
                if ok_tx:
                    with self._stream_lock:
                        for idx_e, ent in enumerate(self._inflight):
                            if ent[0] == seq_now:
                                self._inflight[idx_e] = (ent[0], ent[1], ent[2], sent_ts, ent[4])
                                break
                    sent_cnt += cnt_i
                else:
                    rem_roll = staged[fi:]
                    with self._stream_lock:
                        if self._stream_segments is not None:
                            roll_seqs = {x[0] for x in rem_roll}
                            self._inflight = [e for e in self._inflight if e[0] not in roll_seqs]
                            for rs in roll_seqs:
                                self._unacked_move_seqs.discard(rs)
                                self._stream_unacked_counts.pop(rs, None)
                            self._stream_idx = min(self._stream_idx, rem_roll[0][1])
                            self._motion_seq = (rem_roll[0][0] - 1) & 0xFF
                    break
            if sent_cnt > 0 and staged and (rec := getattr(self, "_diag_recorder", None)) is not None and rec.active:
                rec.on_stream_pump(staged[0][0], staged[min(len(staged), sent_cnt) - 1][0], sent_cnt, int(mcu_queued), len(self._inflight))
            return sent_cnt
        finally:
            self._pump_tx_lock.release()
    def _handle_reader_ack_nack(self, k_int, s_int, pl, now_s, cid, maybe_pump):
        with self._stream_lock: is_stream_pkt, last_k = (s_int in self._unacked_move_seqs), int(self._stream_cmd_kind)
        if is_stream_pkt:
            if k_int == ACK:
                if self.on_move_ack(s_int, True):
                    with self._stream_lock: self._stream_completed_bg = True
                else: maybe_pump()
                self._put_event_nonblock(("motion_ack", k_int, s_int, pl, now_s, cid))
            elif (nc := (int(pl[0]) if pl else -1)) in (NACK_OUT_OF_ORDER, NACK_QUEUE_FULL): self.on_move_nack(s_int, nc)
            else:
                self.cancel_stream(send_unlock=True)
                with self._stream_lock:
                    if len(self._aborted_stream_nacks) >= 32: self._aborted_stream_nacks.clear()
                    self._aborted_stream_nacks[s_int] = last_k
                self._put_event_nonblock(("stream_nack", k_int, s_int, pl, now_s, cid, last_k))
            return True
        if self.ack_ctrl(s_int, resp_kind=k_int) and k_int == ACK: maybe_pump()
        return self._consume_internal_ctrl_seq(s_int)
    def _reader_loop(self, port_obj, conn_id = None):
        ev_put, hb_interval = self._put_event_nonblock, float(getattr(self, "_bg_heartbeat_interval_s", 0.060))
        cid, local_decoder = (self._conn_id if conn_id is None else int(conn_id)), _proto.Decoder()
        with self.lock:
            if self._conn_id == cid: self._decoder = local_decoder
        _alive = lambda: self.running and self.port is port_obj and self._conn_id == cid
        def _maybe_ping(ts):
            if (ts - self.last_ping_tx_ts) >= hb_interval:
                self.last_ping_tx_ts = ts
                self.send(PING, b"", expected_conn_id=cid)
        _maybe_pump = lambda: self.pump_move_stream(self._mcu_queued_bg) if (self._stream_segments is not None and not self._stream_paused) else 0
        while _alive():
            try:
                if not getattr(port_obj, "is_open", False):
                    raise OSError("Cổng USB-C/COM đã bị đóng đột ngột")
                now_s = time.monotonic()
                _maybe_ping(now_s)
                chunk = port_obj.read(max(64, int(getattr(port_obj, "in_waiting", 0) or 0)))
                if not _alive(): break
                now_s = time.monotonic()
                if not chunk:
                    _maybe_ping(now_s)
                    if self._conn_id == cid:
                        self.check_inflight_timeouts(now_s, expected_conn_id=cid)
                        self.check_ctrl_retries(now_s, expected_conn_id=cid)
                    time.sleep(0.004)
                    continue
                if not (decoded := list(local_decoder.feed(chunk))) or not _alive():
                    if not _alive(): break
                    continue
                self.last_rx_ts = now_s
                for kind, seq, pl in decoded:
                    if not _alive(): break
                    k_int, s_int = int(kind), int(seq)
                    if k_int == STATUS and len(pl) >= 57:
                        q_mcu, flg, flt = int(pl[54] & 0x1F), int(pl[4]), int(pl[5])
                        abort_msg = None
                        with self._stream_lock:
                            self._mcu_queued_bg = q_mcu
                            has_stream = self._stream_segments is not None
                            if has_stream:
                                on_en, brk_rel, byp_al, bench_m = bool(flg & 0x01), bool(pl[55] & 0x80), bool(pl[55] & 0x40), bool(flg & 0x20)
                                flt_blk = (not bench_m) and (bool(flt & 0xC0) or ((not byp_al) and bool(flt & 0x3F)))
                                mcu_stop = (not on_en or not brk_rel) and not (flg & 0x08) and q_mcu == 0 and (bool(self._inflight) or self._stream_idx > 0 or self._stream_seq_lock_acked)
                                if flt_blk or mcu_stop:
                                    why = "STM32 đã kích E-STOP" if (flt & 0x40) else ("STM32 dừng động cơ do LỖI ENC (giữ nguyên ON/PHANH/EN1..6 — bấm [Xóa lỗi Encoder] để chạy tiếp)" if (flt & 0x80) else ("STM32 báo cảnh báo trục" if flt_blk else "STM32 đã tắt ON/khóa PHANH"))
                                    abort_msg = self._stream_aborted_reason = f"Dừng luồng: {why} (flags=0x{flg:02X}, faults=0x{flt:02X})"
                                    self.cancel_stream(send_unlock=False)
                        if abort_msg is not None: ev_put(("stream_abort", abort_msg, cid))
                        elif has_stream: _maybe_pump()
                    elif k_int in (ACK, NACK) and self._handle_reader_ack_nack(k_int, s_int, pl, now_s, cid, _maybe_pump): continue
                    elif k_int in (APP_VERSION_REPLY, RESP_LQR_DIAG, RESP_VIB_DIAG, DIAGNOSTIC, DISCONNECT_POSE, RESP_AXIS_SCALE, RESP_SOFT_LIMITS): self.ack_ctrl(s_int, resp_kind=k_int)
                    ev_put(("packet", k_int, s_int, pl, now_s, cid))
                if _alive() and self._conn_id == cid:
                    self.check_inflight_timeouts(now_s, expected_conn_id=cid)
                    self.check_ctrl_retries(now_s, expected_conn_id=cid)
            except Exception as exc:
                if _alive(): ev_put(("disconnect", str(exc), cid))
                break
class RealtimeGonApp:
    """Ứng dụng giao diện gọn 8 khung đóng/mở linh hoạt theo mockup Book1.xlsx (Mục 21 & 21.3)."""
    BRAKE_PRELOAD_MS, BRAKE_RELEASE_SETTLE_MS = 35.0, 50.0
    PRESET_DEFINITIONS = (("TỐI ƯU (NEMA 23)", "btn_preset_nema23", "NEMA23_45V", True), ("CHẬM AN TOÀN", "btn_preset_safe", "SAFE_SLOW", False))
    def __init__(self, root, *, serial_factory=None, auto_scan = True):
        from collections import deque as _deque
        self.root, self._auto_scan = root, bool(auto_scan)
        _set_attrs(self, False, "_k6_speed_active _wrote_temp_disconnect_pose _theta_dirty _theta_from_enc_unmodified _suppress_feed_scale_cb _closed _closing_charts_win _d6_edit_unlocked _awaiting_reconnect_pose_dialog _pending_home_clear_disconnect_pose _has_pending_disconnect_pose_clear _pending_home_is_origin _mcu_shaper_suppressed_for_pc_traj _user_dragged_log_sash _live_chart_ring_checked _ppr_rehome_required _post_connect_resync_pending _v515_scale_limits_queried _v515_resync_awaiting_ver _lqr_resync_awaiting_ver _deferred_resync_after_enc_fault _soft_limits_sync_pending _pending_home_after_clear_held _pending_home_clear_acked _soft_limits_opt_in_enabled _axis_scale_nacked _axis_scale_auto_pushed _soft_limits_auto_pushed _soft_limits_nacked _log_expanded _syncing_gain_slider _bg_job_active _clear_held_for_estop _wrote_temp_last_com _lqr_cfg_dirty _vib_cfg_dirty connected on brake_released bypass_warnings estop_bypass homed running paused pausing firmware_moving commissioning_locked")
        self._dpi_scale = max(1.0, min(1.5, float(root.winfo_fpixels("1i")) / 96.0))
        self._compact_dpi = bool(self._dpi_scale >= 1.15)
        self.root.title(f"Điều Khiển Robot 6-DOF STM32H723 — LQR & Chống Rung ({HMI_APP_VERSION})")
        self.root.configure(bg=CLR_BG_APP)
        self.root.minsize(960, 580) if self._compact_dpi else self.root.minsize(1020, 620)
        self.events = queue.Queue(maxsize=2048)
        self.link = CompactSerialLink(self.events, serial_factory=serial_factory)
        self.driver_states, self.alarm_states, self.scales, self.enc_cpr, self.enc_scales = [False] * 6, [False] * 6, DEFAULT_SCALES, (4000,) * 6, DEFAULT_ENC_SCALES
        self.commanded, self._last_enc_raw, self._encoder_origin_deg = tuple(int(round(HOME_ANGLE[i] * self.scales[i])) for i in range(6)), (0,) * 6, HOME_ANGLE
        _set_attrs(self, 0, "queue_estimate faults _watchdog_miss_count _mcu_paused_total_ms _bg_job_gen _last_soft_limits_tripped_mask _estop_retry_left _telemetry_csv_part_idx")
        _set_attrs(self, 0.0, "_pause_latched_until _pause_cleared_until _estop_guard_until _clear_held_sent_ts _arm_sent_ts _pause_sent_ts _resume_sent_ts _bypass_sent_ts _estop_bypass_sent_ts last_status_ts last_ping_ack_ts _last_ping_tx_ts _connected_at_ts _live_chart_paused_total_s _last_valid_base_pad_mm _last_diag_poll_ts _last_diag_0a_poll_ts _last_feed_warn_ts")
        self._link_watchdog_timeout_s, self.jog_step_deg, self._pending_motion_cmd_kind = 0.58, 5.0, MOVE
        self._active_motion_mode, self.theta_sync_source, self.last_note, self._bg_job_label, self._last_connected_port, self._dropped_com_port = "idle", "STEP", "", "", "", ""
        self._saved_uart_baud = str(DEFAULT_BAUD)
        _set_attrs(self, None, "_temp_telemetry_csv_created _telemetry_csv_base_path _raw_disconnect_pose_payload _estop_pending_seq _estop_retry_after_id _lqr_resync_fallback_after_id _lqr_autosend_after_id _vib_autosend_after_id _diag_recorder _last_diag_zip_path _ena_all_acked_at _brake_released_acked_at _motion_defer_after_id _deferred_motion_payload firmware_version app_version last_diagnostic last_target last_actual _last_known_pose_deg _pending_jog_tcp_angles _esc_bind_id laptop_disconnect_pose stm32_disconnect_pose disconnect_pose_dialog _prev_encoder_origin_before_home on_pending_seq on_pending brake_pending driver_pending bypass_pending estop_bypass_pending set_home_seq _pending_home_steps _pending_home_angles arm_seq _pending_motion_segments _active_motion_points _last_computed_use_pvt pause_seq resume_seq clear_held_seq _planned_home_from_steps _last_mcu_uptime_ms _mcu_t0_ms _host_t0_s _mcu_pause_started_ms _bg_job_thread _bg_job_after_id excel_path raw_d2 checked_points points segments pvt_segments durations trajectory_info _planned_fk_cache telemetry_csv_path _csv_writer _last_tracking_rms_deg _last_tracking_max_deg _live_chart_t0 _live_chart_pause_started_s _charts_win _charts_state _log_flush_after_id _feed_send_after_id _last_feed_warn_sig _lqr_vib_ring _vib_monitor _last_lqr_diag _last_vib_diag _last_resonance_check _lqr_cfg_pending_seq _vib_cfg_pending_seq _flash_proc _pending_home_args _pending_status_ui_uptime _pending_status_live_stamp _axis_scale_cfg_pending_seq _soft_limits_cfg_pending_seq _last_axis_scale_resp _last_soft_limits_resp _soft_limits_ui_cfg _ppr_before_change _last_confirmed_mcu_ppr")
        self.telemetry_rows, self._live_chart_history, self._temp_telemetry_csv_paths = [], [], []
        for _da in "pending disconnect_pose_buttons _bg_job_callbacks cart_jog_buttons _brake_pending_by_seq _on_pending_by_seq _driver_pending_by_seq lbl_goc_step lbl_goc_enc _goc_cell_style_cache collapsible_frames section_toggle_buttons section_bodies section_open_vars _port_meta_by_dev".split(): setattr(self, _da, {})
        self._bg_job_queue, self._log_queue, self._dh_d6_choices = queue.Queue(), _deque(maxlen=2000), _get_dh_d6_choices()
        self._default_dh_label = self._last_valid_dh_profile = self._dh_d6_choices[0]
        self._last_offline_lqr_sig = (4, 0xFF, 1.00, (1000,) * 6)
        self._last_vib_shaper_sig = (4, True, round(_hmi.PA7_FN1_HZ, 3), round(_hmi.PA7_ZETA1, 3), round(_hmi.PA7_FN2_HZ, 3), round(_hmi.PA7_ZETA2, 3), round(_hmi.PA7_NOTCH_Q, 1), False)
        str_init = {
            "_bg_job_status_var": "", "singularity_hud_var": "", "theta_sync_source_var": "STEP", "conn_status_var": "CHƯA", "port_var": "", "baud_var": str(DEFAULT_BAUD), "step_mm_var": "2", "seg_times_var": "",
            "motor_ppr_var": "4000", "k6_ppr_var": "Theo chung", "brush_lag_var": "0.0", "pvt_dt_var": "Tự động", "shaper_mode_var": "2-Mode ZVD", "corner_blend_var": "0.5", "compliance_ff_var": "Tắt (0%)", "dh_profile_var": self._default_dh_label,
            "base_pad_mm_var": "0.0", "feed_pct_label_var": "100%", "tracking_rms_var": "Δq RMS: — / Max: —", "mcu_cushion_var": "Đệm MCU: 0 ms", "hw_status_var": f"H723 @ 550MHz | DMA fill: 0.0 µs | ISR CPU: 0.0% | UART: {DEFAULT_BAUD} bps | --°C | --V | HW: offline | Q46",
            "jog_step_deg_var": "5.0", "cart_jog_step_mm_var": "2.0", "cart_jog_step_deg_var": "2.0", "hdr_lqr_pill_var": "LQR: BẬT", "hdr_wcet_pill_var": "WCET: — µs", "hdr_vib_pill_var": "Chống rung: BẬT", "hdr_fw_pill_var": "FW: —", "quick_compose_text_var": "VIỆT NAM",
            "test_sample_file_var": "", "test_samples_count_label_var": "Mẫu (0):", "lqr_mode_label_var": _hmi.LQR_MODE_CHOICES[4], "lqr_gain_scale_var": "1.00", "flash_btn_label_var": f"NẠP {HMI_APP_VERSION}",
            "lqr_diag_mode_var": "Chưa kết nối", "lqr_diag_wcet_var": "— µs", "lqr_enc_rms_var": "—°", "vib_mode_label_var": _hmi.VIB_MODE_CHOICES[4],
            "vib_fn1_var": f"{_hmi.PA7_FN1_HZ:.3f}", "vib_zeta1_var": f"{_hmi.PA7_ZETA1:.3f}", "vib_fn2_var": f"{_hmi.PA7_FN2_HZ:.3f}", "vib_zeta2_var": f"{_hmi.PA7_ZETA2:.3f}", "vib_notch_q_var": f"{_hmi.PA7_NOTCH_Q:.1f}", "vib_resguard_scale_var": "100%", "vib_dom_peak_var": "— Hz", "vib_rms_max_var": "—°", "res_safe_feed_var": "100%", "vib_summary_kpi_var": "Mẫu FFT: 0  |  RMS lớn nhất: —°  |  Tần số đỉnh: — Hz", "res_warning_badge_var": "Campbell: Chưa phân tích",
        }
        for attr, val in str_init.items(): setattr(self, attr, tk.StringVar(master=root, value=val))
        for attr, val in (("manual_time_var", False), ("use_pvt_var", True), ("use_adaptive_pvt_var", True), ("use_host_q46_var", True), ("use_zvd_var", True), ("use_toppra_var", True), ("telemetry_csv_var", False), ("soft_limits_var", False), ("lqr_autopoll_var", True), ("auto_scroll_var", True), ("lqr_enabled_var", True), ("vib_enabled_var", True), ("diag_record_var", False)):
            setattr(self, attr, tk.BooleanVar(master=root, value=val))
        self.driver_delay_vars = [tk.StringVar(master=root, value="0") for _ in range(6)]
        self.ppr_k6_var = self.k6_ppr_var
        self._tooltips = {}
        self.root._app_tooltips = self._tooltips
        self._last_motor_ppr_val, self._last_k6_ppr_val = str(self.motor_ppr_var.get()), str(self.k6_ppr_var.get())
        self.feed_override_var, self.lqr_gain_slider_var, self.joint_jog_step_deg_var = tk.IntVar(master=root, value=100), tk.DoubleVar(master=root, value=1.00), self.jog_step_deg_var
        self.goc_step_vars, self.goc_enc_vars = ({k: tk.StringVar(master=root, value="0.00 mm" if k in ("x", "y", "z") else "0.00°") for k in GOC_ROW_KEYS} for _ in range(2))
        self.last_step_xyz_mm, self.last_enc_xyz_mm, self.last_step_rpy, self.last_enc_rpy = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (180.0, 0.0, 0.0), (180.0, 0.0, 0.0)
        self.lqr_flag_vars = {k: tk.BooleanVar(master=root, value=True) for k in ("mlp", "torsion", "backlash", "preview", "enc_fb", "notch", "zvd", "res_guard")}
        self.lqr_kp_vars = [tk.StringVar(master=root, value="1.00") for _ in range(6)]
        self.lqr_diag_vars = {k: [tk.StringVar(master=root, value="—") for _ in range(6)] for k in ("tau", "d_hat", "enc_err", "w_trim", "vib_rms", "peak_hz")}
        self.vib_flag_vars = {k: tk.BooleanVar(master=root, value=(k not in ("adaptive", "enc_strict"))) for k in ("notch", "shaper", "res_guard", "adaptive", "compliance", "lugre", "ekf", "enc_strict")}
        self.vib_diag_vars = {"rms": self.lqr_diag_vars["vib_rms"], "peak_hz": self.lqr_diag_vars["peak_hz"], "state": [tk.StringVar(master=root, value="—") for _ in range(6)]}
        self._configure_styles()
        self._build_ui()
        self.root.report_callback_exception = lambda et, ev, tb: self._log(f"LỖI nút bấm: {et.__name__}: {ev}", "HỆ THỐNG")
        self._sync_connection_ui(False)
        self._sync_alarm_leds_ui(None)
        self._sync_control_buttons_ui()
        self._update_feed_buttons_ui(100)
        self._apply_base_pad_and_d6(base_pad_mm=0.0, d6_mm=_get_file_default_d6_mm())
        self._update_goc_table_ui(HOME_ANGLE, HOME_ANGLE)
        self._esc_bind_id = self.root.bind_all("<Escape>", self._on_global_escape, add="+")
        if auto_scan: self.scan_ports(silent=True)
        self._poll_after_id = self.root.after(40, self._poll_loop)
        self.root.bind("<Destroy>", self._on_root_destroy, add="+")
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
    def _on_root_destroy(self, ev = None):
        if ev is None or ev.widget is self.root:
            self._closed = True
            self._cancel_after("_poll_after_id")
    def _run_deferred_init(self, attr, fn):
        setattr(self, attr, None)
        if not getattr(self, "_closed", False): fn()
    def _cancel_after(self, attr_name, widget=None):
        if (aid := getattr(self, attr_name, None)) is not None:
            setattr(self, attr_name, None)
            with suppress(Exception): (widget if widget is not None else self.root).after_cancel(aid)
    def clear_log(self):
        self._cancel_after("_log_flush_after_id")
        if getattr(self, "_log_queue", None) is not None: self._log_queue.clear()
        self.last_note = ""
        with suppress(Exception):
            if (nv := getattr(self, "status_note_var", None)) is not None: nv.set("")
            if (txt := getattr(self, "txt_log", None)) is not None:
                txt.delete("1.0", "end")
    def copy_log_selection(self):
        self._flush_log_queue()
        content = ""
        with suppress(Exception):
            if (txt := getattr(self, "txt_log", None)) is not None and txt.tag_ranges("sel"):
                content = txt.get("sel.first", "sel.last")
                self.root.clipboard_clear()
                self.root.clipboard_append(content)
                self.root.update_idletasks()
        return content
    def copy_log(self):
        self._flush_log_queue()
        content = ""
        with suppress(Exception):
            content = txt.get("1.0", "end-1c") if (txt := getattr(self, "txt_log", None)) is not None else ""
            self.root.clipboard_clear()
            self.root.clipboard_append(content)
            self.root.update_idletasks()
        return content
    def _scroll_log_units(self, units):
        with suppress(Exception): self.txt_log.yview_scroll(int(units), "units")
        return "break"
    def _on_log_mousewheel(self, event):
        if (delta := int(getattr(event, "delta", 0) or 0)) != 0: self._scroll_log_units((-1 if delta > 0 else 1) * max(1, abs(delta) // 120) * 2)
        return "break"
    def _get_current_robot_angles_deg(self):
        for src in (self.last_actual, self.last_target, self._last_known_pose_deg, HOME_ANGLE):
            if isinstance(src, (tuple, list)) and len(src) == 6 and all(math.isfinite(float(x)) for x in src):
                return tuple(float(x) for x in src)
        return tuple(float(x) for x in HOME_ANGLE)
    def _is_motion_busy(self):
        return bool(self.running or self.paused or self.pausing or self.firmware_moving or bool(getattr(self, "_k6_speed_active", False)) or int(self.queue_estimate or 0) > 0 or self.clear_held_seq is not None or bool(getattr(self, "_pending_home_after_clear_held", False)))
    _format_operator_error_vi = staticmethod(_format_operator_error_vi)
    @staticmethod
    def _parse_and_clamp_float(raw_val, default, lo, hi):
        s = str("" if raw_val is None else raw_val).strip().replace(",", ".")
        try:
            v = float(s) if s else float("nan")
        except (TypeError, ValueError): return (float(default), "invalid")
        if not math.isfinite(v): return (float(default), "invalid")
        c = max(float(lo), min(float(hi), v))
        return (c, "clamped" if abs(v - c) > 1e-6 else "ok")
    def _sanitize_var_specs(self, specs, log_prefix, tag):
        vals, notes = [], []
        for lbl_n, var_n, dflt, lo, hi, fmt in specs:
            raw_s = str(var_n.get() or "").strip()
            val, status = self._parse_and_clamp_float(raw_s, dflt, lo, hi)
            disp = fmt(val) if callable(fmt) else format(val, fmt)
            var_n.set(disp)
            vals.append(val)
            if status != "ok": notes.append(f"{lbl_n}: {raw_s!r}→{disp}")
        if notes and log_prefix: self._log(f"{log_prefix}: {', '.join(notes)}", tag)
        return vals, notes
    def sanitize_brush_lag_entry(self):
        _fmt = lambda v: (f"{v:.2f}".rstrip("0").rstrip(".") if abs(v - round(v, 1)) > 1e-6 else f"{v:.1f}") or "0.0"
        return self._sanitize_var_specs((("Bù trễ bút (mm)", self.brush_lag_var, 0.0, 0.0, 6.0, _fmt),), "Đã chuẩn hóa Bù trễ bút [0.0, 6.0] mm", "CẤU HÌNH")[0][0]
    def sanitize_driver_delay_entries(self):
        _fmt = lambda v: "0" if abs(v) < 1e-6 else (f"{v:.1f}".rstrip("0").rstrip(".") or "0")
        specs = tuple((f"Trễ pha K{i + 1} (ms)", self.driver_delay_vars[i], 0.0, -100.0, 100.0, _fmt) for i in range(6))
        vals, _ = self._sanitize_var_specs(specs, "Đã chuẩn hóa Bù trễ pha driver [-100, 100] ms", "CHỐNG RUNG")
        return tuple(float(x) for x in vals)
    def _check_enc_step_divergence(self, cur_q, action_lbl, threshold = 0.25):
        return _log_ret(self, f"CHẶN {action_lbl} (TT/ENC: ENC): Góc ENCODER lệch Tính toán {max_diff:.2f}° (> {threshold:g}°) — hãy bấm LƯU GÓC để đồng bộ mốc trước khi chạy!", "CHẠY TAY") if (getattr(self, "theta_sync_source", "STEP") == "ENCODER" and self._is_link_open() and isinstance(self.last_actual, (tuple, list)) and len(self.last_actual) == 6 and (max_diff := max(abs(float(cur_q[i]) - float(self.last_actual[i])) for i in range(6))) > float(threshold)) else True
    def _enforce_lqr_enc_ppr_guard(self, axis_pprs):
        if len(axis_pprs) == 6 and all(abs(float(p) - 4000.0) < 1e-6 for p in axis_pprs): return True
        if not (self._is_link_open() and 0 < int(self.app_version or 0) < 515): return True
        if "enc_fb" in getattr(self, "lqr_flag_vars", {}) and bool(self.lqr_flag_vars["enc_fb"].get()):
            self.lqr_flag_vars["enc_fb"].set(False)
            self._enc_fb_disabled_by_legacy_ppr_guard = True
            self.on_lqr_ui_changed()
        fw_tag = _hmi.format_app_version(self.app_version)
        return _log_ret(self, f"CẢNH BÁO: Firmware LQR Encoder {fw_tag} (< v515) cố định 4000 PPR (hiện tại {axis_pprs}) — đã tắt LQR_FLAG_ENC_FB (0x10)!", "CẤU HÌNH")
    def _send_cfg_cmd(self, cmd, payload, pending_attr, off_msg, ok_fmt, tag):
        if not self._is_link_open(): return _log_ret(self, off_msg, tag) if off_msg else False
        if (seq := self._send_packet(cmd, payload)) is None: return False
        setattr(self, pending_attr, int(seq))
        return _log_ret(self, ok_fmt.format(seq), tag, True)
    def send_axis_scale_config(self, axis_pprs=None, enc_cpr=None, *, reset_default = False):
        if not self._is_link_open() or int(self.app_version or 0) < 515: return False
        if self.on or self.brake_released or self._is_motion_busy(): return _log_ret(self, "CHẶN CMD_AXIS_SCALE_CONFIG (0x34): Hãy tắt ON, khóa PHANH PB14 và dừng robot trước!", "CẤU HÌNH")
        mp = tuple(int(round(float(x))) for x in (axis_pprs if axis_pprs is not None else self.get_advanced_ui_config()["axis_pprs"]))
        ec = tuple(int(round(float(x))) for x in (enc_cpr if enc_cpr is not None else getattr(self, "enc_cpr", (4000,) * 6)))
        if ok := self._send_cfg_cmd(CMD_AXIS_SCALE_CONFIG, _proto.pack_axis_scale_config(mp, ec, seq=0, reset_default=reset_default)[6:-2], "_axis_scale_cfg_pending_seq", "", f"Đã gửi CMD_AXIS_SCALE_CONFIG (0x34 seq {{}}): PPR={mp}, CPR={ec}", "CẤU HÌNH"): self._raw_disconnect_pose_payload = None
        return ok
    def send_soft_limits_config(self, *, enable = None, min_deg=None, max_deg=None, axis_mask = 0x3F, margin_deg = 0.5, clear_trip = False, reset_default = False):
        if not self._is_link_open() or int(self.app_version or 0) < 515 or self._is_motion_busy(): return False
        en, lo_d, hi_d = bool(self._soft_limits_opt_in_enabled if enable is None else enable), tuple(float(x) for x in (Q_MIN_DO if min_deg is None else min_deg)), tuple(float(x) for x in (Q_MAX_DO if max_deg is None else max_deg))
        am, mg_f = int(axis_mask) & 0x3F, float(margin_deg)
        pl = _proto.pack_soft_limits_config(en, min_deg=lo_d, max_deg=hi_d, seq=0, axis_mask=am, margin_deg=mg_f, clear_trip=clear_trip, reset_default=reset_default)[6:-2]
        if ok := self._send_cfg_cmd(CMD_SOFT_LIMITS_CONFIG, pl, "_soft_limits_cfg_pending_seq", "", f"Đã gửi CMD_SOFT_LIMITS_CONFIG (0x36 seq {{}}): enable={en}, mask=0x{am:02X}, margin={mg_f:.2f}°", "CẤU HÌNH"):
            self._soft_limits_sync_pending = False
            self._soft_limits_opt_in_enabled, self._soft_limits_ui_cfg = en, {"enable": en, "axis_mask": am, "margin_deg": mg_f, "min_deg": lo_d, "max_deg": hi_d}
            if (sv := getattr(self, "soft_limits_var", None)) is not None and bool(sv.get()) != en: sv.set(en)
        return ok
    def _on_soft_limits_toggled(self):
        en = bool(self.soft_limits_var.get())
        self._soft_limits_opt_in_enabled, self._soft_limits_ui_cfg = en, {"enable": en, "axis_mask": 0x3F, "margin_deg": 0.5, "min_deg": Q_MIN_DO, "max_deg": Q_MAX_DO}
        if self._is_link_open() and int(self.app_version or 0) >= 515:
            if not self.send_soft_limits_config(enable=en):
                self._soft_limits_sync_pending = True
                self._log("Chưa gửi được CMD 0x36 Soft-Limits (robot đang bận) — sẽ đồng bộ khi rảnh", "CẤU HÌNH")
        else:
            self._soft_limits_sync_pending = False
            self._log(f"Đã {'BẬT' if en else 'TẮT'} Soft-Limits MCU (cục bộ — đồng bộ khi kết nối FW >= v515)", "CẤU HÌNH")
    def clear_soft_limits_trip(self):
        return True if self.send_soft_limits_config(enable=bool(self._soft_limits_opt_in_enabled), clear_trip=True) else _log_ret(self, "Không thể gửi lệnh Xóa chốt Soft-Limits (0x36) lúc này", "AN TOÀN")
    def _restore_ppr_vars(self, msg):
        for var, prev in ((self.motor_ppr_var, str(getattr(self, "_last_motor_ppr_val", "4000"))), (self.k6_ppr_var, str(getattr(self, "_last_k6_ppr_val", "Theo chung")))):
            if str(var.get()) != prev: var.set(prev)
        return _log_ret(self, msg, "CẤU HÌNH")
    def _on_ppr_changed(self):
        if self._is_motion_busy() or getattr(self, "_bg_job_active", False) or _hah._BG_COMPUTE_LOCK.locked(): return self._restore_ppr_vars("Không thể thay đổi Vi bước (PPR) khi robot đang chạy, tạm dừng hoặc đang tính nền — đã khôi phục giá trị cũ")
        if self._is_link_open() and (self.on or self.brake_released): return self._restore_ppr_vars("CHẶN đổi Vi bước (PPR) khi đang bật ON hoặc mở PHANH PB14 — hãy tắt ON và khóa PHANH PB14 trước rồi đổi PPR!")
        cfg = self.get_advanced_ui_config()
        new_scales = tuple(float(x) for x in step_scales(cfg["axis_pprs"]))
        self._last_motor_ppr_val, self._last_k6_ppr_val = str(self.motor_ppr_var.get()), str(self.k6_ppr_var.get())
        if len(self.scales) == 6 and all(abs(new_scales[i] - float(self.scales[i])) <= 1e-9 for i in range(6)): return True
        self._ppr_before_change = tuple(int(round(float(self.scales[i]) * 360.0 / float(_tsr.GEAR_RATIOS[i]))) for i in range(6))
        self.scales, self._axis_scale_nacked, self._axis_scale_auto_pushed = new_scales, False, False
        _set_attrs(self, None, "segments pvt_segments trajectory_info _last_computed_use_pvt _planned_fk_cache")
        if self._is_link_open():
            self._ppr_rehome_required = True
            if self.homed:
                self.homed = False
                self._sync_control_buttons_ui()
                self._log("CẢNH BÁO: Đổi Vi bước PPR khi đang kết nối — đã hạ homed=False & xóa quỹ đạo cũ, hãy ĐẶT GỐC / LƯU GÓC và TÍNH lại!", "CẤU HÌNH")
            self.send_axis_scale_config(cfg["axis_pprs"]) if int(self.app_version or 0) >= 515 else self._enforce_lqr_enc_ppr_guard(cfg["axis_pprs"])
        else:
            q_ref = self.last_target or self._last_known_pose_deg or HOME_ANGLE
            self.commanded = tuple(int(round(float(q_ref[i]) * float(self.scales[i]))) for i in range(6))
            self._update_goc_table_ui(q_ref, self.last_actual)
        return _log_ret(self, f"Đã cập nhật Vi bước PPR = {cfg['axis_pprs']} -> STEP/° = ({', '.join(f'{s:.3f}' for s in self.scales)}) (đã xóa bộ đệm quỹ đạo cũ)", "CẤU HÌNH", True)
    def set_k6_ppr(self, k6_value):
        if self._is_motion_busy() or getattr(self, "_bg_job_active", False) or _hah._BG_COMPUTE_LOCK.locked(): return bool(self._on_ppr_changed()) and False
        self.k6_ppr_var.set(str(k6_value))
        return bool(self._on_ppr_changed())
    def _on_shaper_check_toggled(self):
        self.shaper_mode_var.set(("EI 5% (PA7 chuẩn)" if self.shaper_mode_var.get() == "Tắt" else self.shaper_mode_var.get()) if self.use_zvd_var.get() else "Tắt")
    def _on_shaper_combo_selected(self):
        raw = str(self.shaper_mode_var.get() or "")
        self.use_zvd_var.set(raw != "Tắt")
        if "16.6" in raw: self.vib_fn1_var.set("16.600")
        elif "12.25" in raw: self.vib_fn1_var.set(f"{_hmi.PA7_FN1_HZ:.3f}")
    def _close_telemetry_csv_writer(self, *, fsync = True):
        if (w := getattr(self, "_csv_writer", None)) is not None:
            self._csv_writer = None
            w.close(fsync=fsync)
    def _rotate_telemetry_csv_path(self):
        base_p = self._telemetry_csv_base_path or self.telemetry_csv_path
        if not base_p or int(getattr(self, "_telemetry_csv_part_idx", 0)) >= 7: return None
        self._telemetry_csv_part_idx = int(getattr(self, "_telemetry_csv_part_idx", 0)) + 1
        stem, ext = os.path.splitext(base_p)
        self.telemetry_csv_path = new_p = f"{stem}_part{self._telemetry_csv_part_idx}{ext or '.csv'}"
        if getattr(self, "_temp_telemetry_csv_created", None) is not None and new_p not in self._temp_telemetry_csv_paths: self._temp_telemetry_csv_paths.append(new_p)
        return new_p
    def _ensure_telemetry_csv_file(self, *, max_bytes = None):
        import tempfile
        if not (path := self.telemetry_csv_path):
            path = self.telemetry_csv_path = self._temp_telemetry_csv_created = self._telemetry_csv_base_path = os.path.join(tempfile.gettempdir(), f"stm32_gon_telemetry_{os.getpid()}.csv")
            self._telemetry_csv_part_idx = 0
            if path not in self._temp_telemetry_csv_paths: self._temp_telemetry_csv_paths.append(path)
        elif self._telemetry_csv_base_path is None: self._telemetry_csv_base_path, self._telemetry_csv_part_idx = path, 0
        w = getattr(self, "_csv_writer", None)
        mb_eff = int(max_bytes) if max_bytes is not None else (int(w._max_bytes) if w is not None else 50 * 1024 * 1024)
        while True:
            if w is None or w.path != path or w.failed:
                if w is not None: w.close(fsync=False)
                w = self._csv_writer = _BufferedTelemetryCsvWriter(path, max_bytes=mb_eff)
            if w.open(): return path
            if getattr(w, "cap_reached", False) and (path := self._rotate_telemetry_csv_path()) is not None: continue
            err_s = w.last_error or "Lỗi ghi đĩa"
            self._close_telemetry_csv_writer(fsync=False)
            with suppress(Exception): self.telemetry_csv_var.set(False)
            return _log_ret(self, f"CẢNH BÁO: Không mở được tệp Telemetry CSV ({path}): {err_s} — đã tự tắt ghi CSV", "CẤU HÌNH", None)
    def _on_telemetry_csv_toggled(self):
        if not bool(self.telemetry_csv_var.get()):
            self._close_telemetry_csv_writer(fsync=True)
            self._log("Đã tắt và xả bộ đệm ghi Telemetry (CSV)", "CẤU HÌNH")
        elif (dst := self._ensure_telemetry_csv_file()): self._log(f"Đã bật chế độ Lưu Telemetry (CSV đệm) -> {dst}", "CẤU HÌNH")
    def _update_feed_buttons_ui(self, active_pct):
        if (seg := getattr(self, "_seg_feed", None)) is not None:
            with suppress(Exception):
                if int(self.feed_override_var.get()) != int(active_pct): self.feed_override_var.set(int(active_pct))
                seg.sync_visual()
            return
        for pct, btn in getattr(self, "feed_preset_button_map", {}).items():
            with suppress(Exception): btn.configure(style="UI.SegActiveCompact.TButton" if int(pct) == int(active_pct) else "UI.SegIdleCompact.TButton")
    def _cancel_feed_send_timer(self):
        self._cancel_after("_feed_send_after_id")
    def _get_trajectory_safe_feed_max_pct(self):
        v = self.trajectory_info.get("safe_feed_override_max_pct") if isinstance(getattr(self, "trajectory_info", None), dict) else None
        return float(v) if (isinstance(v, (int, float)) and math.isfinite(float(v)) and float(v) > 0.0) else None
    def _log_feed_warn_dedup(self, sig, msg):
        now_s = time.monotonic()
        if getattr(self, "_last_feed_warn_sig", None) == sig and (now_s - float(getattr(self, "_last_feed_warn_ts", 0.0) or 0.0)) < 2.0: return
        self._last_feed_warn_sig, self._last_feed_warn_ts = sig, now_s
        self._log(msg, "ĐIỀU KHIỂN")
    def _apply_feed_safety_policy(self, pct_i):
        safe_pct = self._get_trajectory_safe_feed_max_pct()
        if safe_pct is not None and pct_i > safe_pct:
            if getattr(self, "use_toppra_var", None) and self.use_toppra_var.get():
                clamped = max(10, min(150, int(math.floor(safe_pct))))
                self._log_feed_warn_dedup(("toppra_clamp", clamped, round(safe_pct, 1)), f"CẢNH BÁO TOPP-RA (45V): Kẹp Feed Override {pct_i}% -> {clamped}% (trần gia tốc 45V α² = {safe_pct:.1f}%)")
                return clamped
            self._log_feed_warn_dedup(("toppra_open", int(pct_i), round(safe_pct, 1)), f"CẢNH BÁO: Feed Override = {pct_i}% vượt trần gia tốc 45V (α² = {safe_pct:.1f}%) — giữ mở (bật TOPP-RA 45V để kẹp cứng)")
        elif pct_i > 100: self._log_feed_warn_dedup(("over100", int(pct_i), 100.0), f"CẢNH BÁO: Feed Override = {pct_i}% (> 100%, gia tốc tăng theo α²)")
        return pct_i
    def _update_feed_label_style(self, pct_i):
        if (lbl := getattr(self, "lbl_feed_pct", None)) is not None:
            safe_pct = self._get_trajectory_safe_feed_max_pct()
            warn = (int(pct_i) > 100) or (safe_pct is not None and float(pct_i) > safe_pct)
            with suppress(Exception): lbl.configure(bg="#fef3c7" if warn else "#f1f5f9", fg="#c2410c" if warn else "#0f172a")
    def _send_feed_override_packet(self, pct_i):
        if not self._is_link_open(): return False
        pl_fn, permille = getattr(_proto, "feed_override_payload", None), int(pct_i) * 10
        return _log_ret(self, f"Đã đặt Feed Override = {int(pct_i)}% ({permille}‰, seq {seq})", "ĐIỀU KHIỂN", True) if (seq := self._send_packet(FEED_OVERRIDE, pl_fn(permille) if callable(pl_fn) else struct.pack("<H", permille))) is not None else False
    def _set_feed_ui_silent(self, pct_i, *, update_scale = True):
        self._suppress_feed_scale_cb = True
        try:
            with suppress(Exception):
                self.feed_override_var.set(pct_i)
                self.feed_pct_label_var.set(f"{pct_i}%")
                self._update_feed_label_style(pct_i)
                if update_scale and hasattr(self, "scl_feed"): self.scl_feed.set(pct_i)
                self._update_feed_buttons_ui(pct_i)
        finally: self._suppress_feed_scale_cb = False
    def _sync_feed_reset_on_mcu_stop(self, *, log_msg = True):
        self._cancel_feed_send_timer()
        prev_feed = 100
        with suppress(Exception): prev_feed = int(self.feed_override_var.get())
        if prev_feed != 100:
            self._set_feed_ui_silent(100, update_scale=True)
            if log_msg: self._log("STM32 đã đưa Feed Override về 100% sau khi dừng", "ĐIỀU KHIỂN")
            return True
        return False
    def _on_feed_scale_drag(self, raw_val):
        if getattr(self, "_suppress_feed_scale_cb", False) or (val := self._parse_float_safe(raw_val, -1.0, 10.0, 150.0)) < 10.0: return
        pct = max(10, min(150, int(round(val))))
        if int(self.feed_override_var.get()) == pct: return self._update_feed_label_style(pct)
        pct_eff = self._apply_feed_safety_policy(pct)
        self._set_feed_ui_silent(pct_eff, update_scale=(pct_eff != pct))
        self._cancel_feed_send_timer()
        try:
            self._feed_send_after_id = self.root.after(40, lambda p=pct_eff: (setattr(self, "_feed_send_after_id", None), self._send_feed_override_packet(int(p))))
        except Exception:
            self._feed_send_after_id = None
            self._send_feed_override_packet(pct_eff)
    def set_feed_override(self, pct, *, from_scale = False):
        self._cancel_feed_send_timer()
        pct_i = self._apply_feed_safety_policy(max(10, min(150, int(round(self._parse_float_safe(pct, 100.0, 10.0, 150.0))))))
        self._set_feed_ui_silent(pct_i, update_scale=(not from_scale))
        return self._send_feed_override_packet(pct_i)
    def toggle_theta_sync_source(self, source = None):
        nxt = ("ENCODER" if str(source).strip().upper() in ("ENC", "ENCODER") else "STEP") if source is not None else ("ENCODER" if self.theta_sync_source == "STEP" else "STEP")
        self.theta_sync_source = nxt
        self.theta_sync_source_var.set(nxt)
        if hasattr(self, "btn_st_enc"): self.btn_st_enc.configure(text=f"TT/ENC: {'ENC' if nxt == 'ENCODER' else 'TT'}")
        self._sync_theta_entries_from_live(force=True)
        self._log(f"Đã chọn nguồn đồng bộ góc CHẠY TAY: {'ENCODER' if nxt == 'ENCODER' else 'TÍNH TOÁN'}", "CHẠY TAY")
        return nxt
    def _is_theta_entry_focused(self):
        foc = None
        with suppress(Exception): foc = self.root.focus_get()
        return foc in getattr(self, "ent_theta", ())
    def _sync_theta_entries_from_live(self, *, force = False):
        if self._is_theta_entry_focused() or (not force and (self._active_motion_mode == "manual" or (self._active_motion_mode == "idle" and self._theta_dirty))): return False
        calc_pose = _hah._resolve_calculated_pose_deg(self, HOME_ANGLE)
        src_pose = (self.last_actual if self.theta_sync_source == "ENCODER" else calc_pose) or calc_pose or self.last_actual
        if not (isinstance(src_pose, (tuple, list)) and len(src_pose) == 6): return False
        updated = False
        for idx, ent in enumerate(self.ent_theta):
            if ent.get().strip() != (fmt := f"{float(src_pose[idx]):.4f}"):
                ent.delete(0, tk.END)
                ent.insert(0, fmt)
                updated = True
        if self.theta_sync_source == "ENCODER" and src_pose is self.last_actual: self._theta_from_enc_unmodified = True
        elif self.theta_sync_source == "STEP": self._theta_from_enc_unmodified = False
        return updated
    def _close_disconnect_pose_dialog(self):
        dlg, self.disconnect_pose_dialog = self.disconnect_pose_dialog, None
        self.disconnect_pose_buttons.clear()
        _destroy_widget_safe(dlg)
    def _clear_saved_disconnect_snapshots(self):
        global _MEMORY_LAPTOP_DISCONNECT_POSE
        self.stm32_disconnect_pose = self.laptop_disconnect_pose = self._raw_disconnect_pose_payload = _MEMORY_LAPTOP_DISCONNECT_POSE = None
        self._awaiting_reconnect_pose_dialog = False
        if callable(clr_fn := getattr(_proto, "clear_laptop_disconnect_pose", None)):
            with suppress(Exception): clr_fn()
    def _flush_log_queue(self):
        self._cancel_after("_log_flush_after_id")
        if not (q_log := getattr(self, "_log_queue", None)): return
        batch = list(q_log)
        q_log.clear()
        if (txt := getattr(self, "txt_log", None)) is None: return
        with suppress(Exception):
            i, n = 0, len(batch)
            while i < n:
                tag_i, chunks = batch[i][1], [batch[i][0]]
                i += 1
                while i < n and batch[i][1] == tag_i:
                    chunks.append(batch[i][0])
                    i += 1
                txt.insert("end", "".join(chunks), tag_i)
            if (line_cnt := int(txt.index("end-1c").split(".")[0])) > 400: txt.delete("1.0", f"{line_cnt - 300}.0")
            if (auto_var := getattr(self, "auto_scroll_var", None)) is None or bool(auto_var.get()):
                txt.see("end")
                txt.yview_moveto(1.0)
    def _log(self, message, source = "HỆ THỐNG"):
        msg_s = self.last_note = str(message)
        if (rec := getattr(self, "_diag_recorder", None)) is not None and rec.active:
            with suppress(Exception): rec.on_event(f"LOG:{source}", msg_s)
        if (note_var := getattr(self, "status_note_var", None)) is not None:
            with suppress(Exception): note_var.set(msg_s)
        if getattr(self, "txt_log", None) is None: return
        line = f"[{time.strftime('%H:%M:%S')}] [{source}] {msg_s}\n"
        up_m = line.upper()
        tag = ("error" if any(k in up_m for k in ("LỖI", "NACK", "STOP KHẨN", "CHẶN", "TỪ CHỐI", "MẤT KẾT NỐI")) else ("warning" if any(k in up_m for k in ("CẢNH BÁO", "CỘNG HƯỞNG", "CHƯA KẾT NỐI", "TẠM DỪNG")) else ("success" if any(k in up_m for k in ("ĐẠT", "HOÀN TẤT", "ACK", "ĐÃ KẾT NỐI", "ĐỒNG BỘ")) else "info")))
        self._log_queue.append((line, tag))
        if self._log_flush_after_id is None:
            try:
                self._log_flush_after_id = self.root.after(40, self._flush_log_queue)
            except Exception: self._flush_log_queue()
    def _sync_connection_ui(self, is_connected):
        self.connected = bool(is_connected)
        if not self.connected: self._lqr_cfg_dirty = self._vib_cfg_dirty = False
        self._ctrl_ui_sig = self._alarm_ui_sig = None
        status_txt = ("USB-C" if getattr(getattr(self, "link", None), "is_usb_cdc", False) else "CÓ") if self.connected else "CHƯA"
        with suppress(Exception):
            self.conn_status_var.set(status_txt)
            if (bc := getattr(self, "btn_connect", None)) is not None: bc.configure(text="NGẮT" if self.connected else "KẾT NỐI")
            if (lbl := getattr(self, "lbl_conn_status", None)) is not None: lbl.configure(text=status_txt, bg=CLR_BADGE_ON_BG if self.connected else CLR_BADGE_OFF_BG, fg=CLR_BADGE_ON_FG if self.connected else CLR_BADGE_OFF_FG, highlightbackground=CLR_BADGE_ON_BG if self.connected else "#e2e8f0")
            for attr, st_on, st_off in (("cmb_port", "disabled", "readonly"), ("btn_scan", "disabled", "normal")):
                if (w := getattr(self, attr, None)) is not None: w.configure(state=st_on if self.connected else st_off)
            _hah.sync_baud_entry_for_port(self, sys.modules[__name__])
            if callable(fn_vmc := getattr(self, "_vib_measure_sync_conn", None)): fn_vmc(self.connected)
            if callable(fn_k6c := getattr(self, "_k6_speed_sync_conn", None)): fn_k6c(self.connected)
    def _sync_alarm_leds_ui(self, fault_mask, *, force = False):
        sig = (None if fault_mask is None else int(fault_mask), bool(self.bypass_warnings))
        if not force and getattr(self, "_alarm_ui_sig", None) == sig: return
        self._alarm_ui_sig = sig
        dec_fn = getattr(_proto, "decode_axis_alarms", None)
        joint_alms = dec_fn(int(fault_mask), bypassed=self.bypass_warnings)["joint_alarms"] if (fault_mask is not None and callable(dec_fn)) else None
        for idx, led in enumerate(getattr(self, "alarm_leds", ())):
            is_alm = False if fault_mask is None else (joint_alms[idx] if joint_alms is not None else bool(int(fault_mask) & (1 << idx)))
            self.alarm_states[idx] = is_alm
            bg_c, fg_c = (CLR_BADGE_OFF_BG, CLR_BADGE_OFF_FG) if fault_mask is None else ((CLR_ALM_BG, CLR_ALM_FG) if is_alm else (CLR_BADGE_ON_BG, CLR_BADGE_ON_FG))
            with suppress(Exception): led.configure(text=f"K{idx + 1}", bg=bg_c, fg=fg_c)
    def _cancel_deferred_motion_timer(self):
        self._cancel_after("_motion_defer_after_id")
        self._deferred_motion_payload = None
    def _brake_release_remaining_ms(self):
        br_ts = getattr(self, "_brake_released_acked_at", None)
        return 0.0 if br_ts is None else max(0.0, float(self.BRAKE_RELEASE_SETTLE_MS) - (time.monotonic() - float(br_ts)) * 1000.0)
    def _launch_motion_stream_guarded(self, segs_to_run, cmd_kind_to_run):
        try:
            if (rec := getattr(self, "_diag_recorder", None)) is not None and rec.active:
                with suppress(Exception): rec.on_segments(segs_to_run, self._motion_kind_label(cmd_kind_to_run), source_tag=f"stream_{self._active_motion_mode}")
            self.link.start_move_stream(segs_to_run, cmd_kind=cmd_kind_to_run)
            self._pump_move_stream_safe(self.queue_estimate)
            self._sync_control_buttons_ui()
            return True
        except Exception as exc:
            if isinstance(exc, OSError) or type(exc).__name__ in ("SerialException", "SerialTimeoutException"): self._handle_link_drop(f"Lỗi mở luồng phát xung UART: {self._format_operator_error_vi(exc, 'phát xung cổng COM')}")
            else:
                self._clear_motion_and_pause_state(send_unlock=False)
                self._sync_control_buttons_ui()
                self._log(f"LỖI mở luồng phát xung: {self._format_operator_error_vi(exc, 'mở luồng phát xung')}", "AN TOÀN")
            return False
    def _start_or_defer_motion_stream(self, segs_to_run, cmd_kind_to_run):
        self._cancel_deferred_motion_timer()
        rem_ms, kept_segs = self._brake_release_remaining_ms(), (segs_to_run if getattr(segs_to_run, "_pvt_raw", None) is not None else list(segs_to_run))
        if rem_ms <= 0.5: return self._launch_motion_stream_guarded(kept_segs, int(cmd_kind_to_run))
        delay_ms, self._deferred_motion_payload = max(1, int(math.ceil(rem_ms))), (kept_segs, int(cmd_kind_to_run))
        self._log(f"Hoãn phát xung {delay_ms} ms chờ nhả cơ khí PHANH PB14 ({int(self.BRAKE_RELEASE_SETTLE_MS)} ms settle)...", "AN TOÀN")
        def _launch_deferred():
            self._motion_defer_after_id, payload_def, self._deferred_motion_payload = None, self._deferred_motion_payload, None
            if payload_def is None or not (self._is_link_open() and self.running and self.on and self.brake_released and not self.paused and not self.pausing):
                if not (self.link is not None and self.link.is_streaming) and not self.firmware_moving:
                    self.running, self._active_motion_mode, self._active_motion_points = False, "idle", None
                    self._sync_control_buttons_ui()
                return
            (self._start_or_defer_motion_stream if self._brake_release_remaining_ms() > 0.5 else self._launch_motion_stream_guarded)(*payload_def)
        self._motion_defer_after_id = self.root.after(delay_ms, _launch_deferred)
        self._sync_control_buttons_ui()
        return False
    def _clear_motion_and_pause_state(self, *, send_unlock = True):
        self._cancel_deferred_motion_timer()
        if getattr(self, "link", None) is not None: self.link.cancel_stream(send_unlock=send_unlock)
        self.running = self.paused = self.pausing = self.firmware_moving = False
        self._pending_home_after_clear_held = self._pending_home_clear_acked = False
        self._active_motion_mode, self.queue_estimate, self._pending_motion_cmd_kind = "idle", 0, MOVE
        drop_seqs = [int(_sq) for _sq in (self.arm_seq, self.pause_seq, self.resume_seq, None if getattr(self, "_clear_held_for_estop", False) else self.clear_held_seq) if _sq is not None]
        for _sq in drop_seqs: self.pending.pop(_sq, None)
        _discard_link_ctrl_seqs(getattr(self, "link", None), *drop_seqs)
        self.arm_seq = self._pending_motion_segments = self._active_motion_points = self.pause_seq = self.resume_seq = self._planned_home_from_steps = self._pending_jog_tcp_angles = self._pending_home_args = None
        if not getattr(self, "_clear_held_for_estop", False): self.clear_held_seq, self._clear_held_sent_ts = None, 0.0
        self._arm_sent_ts = self._pause_sent_ts = self._resume_sent_ts = self._pause_latched_until = 0.0
    def _preserve_pose_on_disconnect(self, *, persist_to_disk = True):
        snap = self._capture_laptop_disconnect_snapshot(persist_to_disk=persist_to_disk)
        pose = (snap["step_deg"] if self.theta_sync_source == "STEP" else snap["enc_deg"]) if snap is not None else (tuple(float(x) for x in self._last_known_pose_deg) if (isinstance(self._last_known_pose_deg, (tuple, list)) and len(self._last_known_pose_deg) == 6) else None)
        if pose is not None and not self._theta_dirty and len(self.ent_theta) == 6:
            with suppress(Exception):
                if not self._is_theta_entry_focused(): _hah._set_theta_entries(self, pose, ".4f", dirty=False)
    def _cancel_estop_retry(self):
        self._cancel_after("_estop_retry_after_id")
        self._estop_retry_left = 0
    def _schedule_estop_retry(self):
        self._cancel_estop_retry()
        self._estop_retry_left = 3
        def _tick():
            self._estop_retry_after_id = None
            if getattr(self, "_closed", False) or self._estop_pending_seq is None or self.on or self.brake_released or not self._is_link_open() or self._estop_retry_left <= 0:
                self._estop_retry_left = 0
                return
            self._estop_retry_left -= 1
            with suppress(Exception):
                if (sq := self._send_packet(STOP, b"")) is not None: self._estop_pending_seq = int(sq)
                if self._estop_retry_left > 0 and self._estop_pending_seq is not None and self._is_link_open(): self._estop_retry_after_id = self.root.after(60, _tick)
        with suppress(Exception): self._estop_retry_after_id = self.root.after(60, _tick)
    def _clear_pending_ctrl_maps(self, *, clear_link_all = False, restore_origin = True):
        """Dọn đồng bộ pending ctrl maps/seqs/timers dùng chung cho E-STOP, failsafe reset và MCU reboot."""
        maps = tuple(mp for a in ("_brake_pending_by_seq", "_on_pending_by_seq", "_driver_pending_by_seq") if isinstance(mp := getattr(self, a, None), dict))
        bp, ebp = getattr(self, "bypass_pending", None), getattr(self, "estop_bypass_pending", None)
        bp_sq, ebp_sq = (bp[0] if (isinstance(bp, tuple) and bp) else None), (ebp[0] if (isinstance(ebp, tuple) and ebp) else None)
        seq_attrs = ("clear_held_seq", "on_pending_seq", "set_home_seq", "_lqr_cfg_pending_seq", "_vib_cfg_pending_seq", "_axis_scale_cfg_pending_seq", "_soft_limits_cfg_pending_seq")
        drop_seqs = [int(k) for mp in maps for k in mp.keys()] + [int(sq) for sq in (*(getattr(self, a, None) for a in seq_attrs), bp_sq, ebp_sq) if sq is not None]
        for mp in maps: mp.clear()
        pend = getattr(self, "pending", None)
        if clear_link_all:
            if isinstance(pend, dict): pend.clear()
            if (lk := getattr(self, "link", None)) is not None:
                with (getattr(lk, "lock", None) or suppress()):
                    for da in ("_ctrl_inflight", "_pending_ctrl_seqs", "_ctrl_kind_by_seq"):
                        if isinstance(d := getattr(lk, da, None), dict): d.clear()
        else:
            if isinstance(pend, dict):
                for sq in drop_seqs: pend.pop(sq, None)
            _discard_link_ctrl_seqs(getattr(self, "link", None), *drop_seqs)
        if restore_origin and (prev_org := getattr(self, "_prev_encoder_origin_before_home", None)) is not None: self._encoder_origin_deg = prev_org
        _set_attrs(self, None, "on_pending on_pending_seq brake_pending driver_pending clear_held_seq bypass_pending estop_bypass_pending set_home_seq _pending_home_steps _pending_home_angles _pending_home_args _prev_encoder_origin_before_home _lqr_cfg_pending_seq _vib_cfg_pending_seq _axis_scale_cfg_pending_seq _soft_limits_cfg_pending_seq _ena_all_acked_at _brake_released_acked_at")
        _set_attrs(self, False, "_clear_held_for_estop _pending_home_is_origin _pending_home_clear_disconnect_pose _brake_pending_tracked _on_pending_tracked _driver_pending_tracked")
        self._clear_held_sent_ts = self._bypass_sent_ts = self._estop_bypass_sent_ts = 0.0
    def _reset_failsafe_state(self):
        self._cancel_estop_retry()
        self._cancel_after("_lqr_resync_fallback_after_id")
        self._clear_motion_and_pause_state(send_unlock=False)
        self._clear_pending_ctrl_maps(clear_link_all=True, restore_origin=False)
        _set_attrs(self, False, "on brake_released bypass_warnings estop_bypass homed _has_pending_disconnect_pose_clear _ppr_rehome_required _post_connect_resync_pending _v515_scale_limits_queried _v515_resync_awaiting_ver _lqr_resync_awaiting_ver _deferred_resync_after_enc_fault _soft_limits_sync_pending _axis_scale_nacked _axis_scale_auto_pushed _soft_limits_auto_pushed _soft_limits_nacked _mcu_shaper_suppressed_for_pc_traj")
        self.driver_states, self.enc_cpr, self.enc_scales = [False] * 6, (4000,) * 6, DEFAULT_ENC_SCALES
        _set_attrs(self, 0, "faults _watchdog_miss_count _last_soft_limits_tripped_mask")
        _set_attrs(self, 0.0, "_pause_cleared_until _estop_guard_until _last_diag_poll_ts last_status_ts last_ping_ack_ts _connected_at_ts")
        _set_attrs(self, None, "_estop_pending_seq _raw_disconnect_pose_payload firmware_version app_version _last_lqr_diag _last_vib_diag _last_axis_scale_resp _last_soft_limits_resp last_diagnostic _pending_status_ui_uptime _pending_status_live_stamp _ppr_before_change _last_confirmed_mcu_ppr")
        with suppress(Exception):
            self.mcu_cushion_var.set("Đệm MCU: 0 ms")
            self.tracking_rms_var.set("Δq RMS: — / Max: —")
            if (b_sl := getattr(self, "btn_clear_soft_limits", None)) is not None and b_sl.winfo_manager(): b_sl.pack_forget()
        _hmi.app_reset_diag_ui_offline(self)
        self._sync_connection_ui(False)
        self._sync_alarm_leds_ui(None)
        self._sync_control_buttons_ui()
        self._update_hw_status_line(None)
    def _is_link_open(self):
        return bool(self.connected and self.link is not None and self.link.is_open)
    def _send_packet(self, kind, payload = b""):
        if not self._is_link_open(): return None
        if int(kind) in (ENABLE, BRAKE, ARM, CLEAR_HELD):
            self._cancel_estop_retry()
            self._estop_guard_until, self._estop_pending_seq = 0.0, None
        try:
            seq, now_t = self.link.send(kind, payload), time.monotonic()
            if self.pending and len(self.pending) > 32:
                for k in [k for k, (_kd, ts) in self.pending.items() if (now_t - ts) > 5.0]: self.pending.pop(k, None)
            if seq is not None and int(kind) != PING: self.pending[int(seq)] = (int(kind), now_t)
            if seq is not None and (rec := getattr(self, "_diag_recorder", None)) is not None and rec.active and int(kind) in (CMD_LQR_CONFIG, CMD_VIB_CONFIG, FEED_OVERRIDE, PAUSE, RESUME, STOP, ARM, HOME, CLEAR_HELD):
                rec.on_event("TX_CMD", f"kind=0x{int(kind):02X} seq={seq} len={len(payload)}")
            return seq
        except Exception as exc:
            tr_nm = getattr(getattr(self, "link", None), "transport_kind", "UART")
            self._handle_link_drop(f"Lỗi truyền {tr_nm}: {self._format_operator_error_vi(exc, f'truyền {tr_nm} cổng COM')}")
            return None
    def _pump_move_stream_safe(self, queue_est):
        if not self._is_link_open(): return 0
        try:
            return int(self.link.pump_move_stream(queue_est) or 0)
        except Exception as exc:
            tr_nm = getattr(getattr(self, "link", None), "transport_kind", "UART")
            self._handle_link_drop(f"Lỗi bơm luồng xung {tr_nm}: {self._format_operator_error_vi(exc, f'bơm luồng xung {tr_nm}')}")
            return 0
    def toggle_connection(self):
        if self._is_link_open() or self.connected:
            self.disconnect(silent=False)
            return False
        return self.connect()
    def _on_manual_time_toggled(self):
        mode = "nhập thời gian tay d1 / d2 / d3 (bỏ trống sẽ tự tính)" if self.manual_time_var.get() else "tự động tính thời gian tối ưu"
        self._log(f"Chế độ T(s): {mode}", "QUỸ ĐẠO")
    @staticmethod
    def _read_bounded_float(raw, empty_msg, nan_msg, rng_msg, lo, hi, *, strict_lo = False):
        s = str(raw or "").strip().replace(",", ".")
        if not s: raise ValueError(empty_msg)
        try:
            v = float(s)
        except ValueError as exc: raise ValueError(nan_msg.format(s)) from exc
        if not math.isfinite(v) or (v <= lo if strict_lo else v < lo) or v > hi: raise ValueError(rng_msg.format(s))
        return v
    def _read_step_mm(self):
        return self._read_bounded_float(self.ent_step_mm.get(), "Ô (4) bước d (mm) đang để trống — hãy nhập số thực trong [0.05, 50.0] mm", "Bước d (mm) không phải số hợp lệ ({!r}) — hãy nhập số thực trong [0.05, 50.0] mm", "Bước d (mm) = {!r} vượt giới hạn an toàn [0.05, 50.0] mm (tránh tràn bộ nhớ/quỹ đạo thô)", 0.05, 50.0)
    def _read_motor_limits_steps(self):
        v_rps, a_rps2 = [], []
        for idx in range(6):
            for raw_s, lbl_u, unit, dst in ((self.ent_v[idx].get(), "Vận tốc", "v/s", v_rps), (self.ent_a[idx].get(), "Gia tốc", "v/s²", a_rps2)):
                dst.append(self._read_bounded_float(raw_s, f"Thông số v/s hoặc v/s² trục K{idx + 1} đang để trống", f"{lbl_u} trục K{idx + 1} không phải số hợp lệ ({{!r}}) — cần số thực trong [0.05, 200.0] {unit}", f"{lbl_u} trục K{idx + 1} = {{!r}} vượt giới hạn vật lý [0.05, 200.0] {unit}", 0.05, 200.0))
        pprs = self.get_advanced_ui_config()["axis_pprs"]
        return tuple(v_rps), tuple(a_rps2), tuple(v_rps[i] * float(pprs[i]) for i in range(6)), tuple(a_rps2[i] * float(pprs[i]) for i in range(6))
    @staticmethod
    def _load_raw_d2_file(file_path):
        return _hah.app_load_raw_d2_file(file_path)
    def _resolve_trajectory_stream_cmd_kind(self):
        return (PVT_Q46 if bool(self.use_host_q46_var.get()) else (PVT_BATCH if bool(self.use_adaptive_pvt_var.get()) else PVT)) if (bool(self.use_pvt_var.get()) and self.pvt_segments) else MOVE
    @staticmethod
    def _motion_kind_label(cmd_kind):
        return {PVT_Q46: "PVT Q46 (0x2A)", PVT_BATCH: "PVT BATCH (0x29)", PVT: "PVT (0x26)"}.get(int(cmd_kind), "MOVE (0x04)")
    def clear_trajectory(self):
        if self._is_motion_busy(): return _log_ret(self, "Không thể XÓA quỹ đạo khi robot đang chạy hoặc đang tạm dừng", "QUỸ ĐẠO")
        self._invalidate_bg_jobs("clear")
        _set_attrs(self, None, "excel_path raw_d2 checked_points points segments pvt_segments durations trajectory_info _planned_fk_cache")
        self.seg_times_var.set("")
        return _log_ret(self, "Đã xóa dữ liệu quỹ đạo khỏi bộ nhớ", "QUỸ ĐẠO", True)
    def toggle_bypass(self):
        if self._is_motion_busy(): return _log_ret(self, "Đợi robot dừng hẳn (thoát chạy/tạm dừng) trước khi đổi chế độ BỎ QUA cảnh báo", "CẢNH BÁO")
        if not self._is_link_open(): return _log_ret(self, "Chưa kết nối COM: không gửi lệnh BỎ QUA cảnh báo", "CẢNH BÁO")
        requested = not self.bypass_warnings
        if (seq := self._send_packet(BYPASS, b"\x01" if requested else b"\x00")) is None: return False
        self.bypass_pending, self._bypass_sent_ts = (int(seq), bool(requested), bool(self.bypass_warnings)), time.monotonic()
        return _log_ret(self, f"Đã gửi lệnh {'BỎ QUA' if requested else 'KHÔI PHỤC'} cảnh báo ALM (seq {seq})", "CẢNH BÁO", True)
    def toggle_estop_bypass(self, *, confirm = None):
        if not self._is_link_open(): return _log_ret(self, "Chưa kết nối COM: không gửi lệnh BỎ QUA E-STOP", "AN TOÀN")
        requested = not bool(getattr(self, "estop_bypass", False))
        if requested and self._is_motion_busy(): return _log_ret(self, "Đợi robot dừng hẳn (thoát chạy/tạm dừng) trước khi bật BỎ QUA E-STOP", "AN TOÀN")
        if requested:
            if confirm is None:
                from tkinter import messagebox as _mb
                ok_cfm = bool(_mb.askyesno("Xác nhận BỎ QUA E-STOP", "CẢNH BÁO AN TOÀN: Bỏ qua E-STOP (PC0) chỉ dùng để test bàn không tải.\n\nBạn chắc chắn muốn BẬT chế độ BỎ QUA E-STOP?", parent=self.root))
            else: ok_cfm = bool(confirm)
            if not ok_cfm: return False
        pl_fn = getattr(_proto, "estop_bypass_payload", None)
        pl = pl_fn(requested) if callable(pl_fn) else (b"\x01" if requested else b"\x00")
        if (seq := self._send_packet(ESTOP_BYPASS, pl)) is None: return False
        self.estop_bypass_pending, self._estop_bypass_sent_ts = (int(seq), bool(requested), bool(self.estop_bypass)), time.monotonic()
        return _log_ret(self, f"Đã gửi lệnh {'BỎ QUA' if requested else 'KHÔI PHỤC'} E-STOP (seq {seq})", "AN TOÀN", True)
    def _pack_pause_caps_payload(self):
        try:
            _, _, _, accels = self._read_motor_limits_steps()
        except Exception: accels = (4000.0,) * 6
        cur_kind, pend_kind = int(getattr(self.link, "_stream_cmd_kind", MOVE)), int(getattr(self, "_pending_motion_cmd_kind", MOVE))
        is_pvt_run = cur_kind in (PVT, PVT_BATCH, PVT_Q46) or pend_kind in (PVT, PVT_BATCH, PVT_Q46)
        axis_caps = (200000, 200000, 200000, 50000, 50000, 50000) if is_pvt_run else (20000,) * 6
        return _proto.pause_payload(tuple(min(axis_caps[i], max(1, int(round(float(accels[i]))))) for i in range(6)))
    def copy_k1_limits(self):
        if self._is_motion_busy(): return _log_ret(self, "Không sao chép thông số khi robot đang chạy hoặc tạm dừng", "THÔNG SỐ")
        v1, a1 = self.ent_v[0].get().strip().replace(",", "."), self.ent_a[0].get().strip().replace(",", ".")
        try:
            _tsr.copy_k1_limits(v1, a1)
        except Exception: return _log_ret(self, "Hãy nhập v/s và v/s² dương hợp lệ cho trục K1 trước khi bấm CHÉP K1->6", "THÔNG SỐ")
        for idx in range(1, 6):
            for ent, val in ((self.ent_v[idx], v1), (self.ent_a[idx], a1)):
                ent.delete(0, tk.END)
                ent.insert(0, val)
        return _log_ret(self, f"Đã sao chép K1 (v={v1} v/s, a={a1} v/s²) sang K2..K6", "THÔNG SỐ", True)
    def _parse_theta_entries(self, angles_deg=None):
        seq_in = list(angles_deg) if angles_deg is not None else [e.get().strip().replace(",", ".") for e in self.ent_theta]
        if len(seq_in) != 6: raise ValueError(f"Cần đủ 6 góc khớp K1..K6 (nhận {len(seq_in)})")
        vals = []
        for idx, item in enumerate(seq_in):
            if isinstance(item, bool) or (angles_deg is None and not item): raise ValueError(f"Ô góc θ trục K{idx + 1} đang để trống" if (angles_deg is None and not item) else f"Góc trục K{idx + 1} không hợp lệ ({item!r})")
            try:
                fv = float(str(item).strip().replace(",", ".")) if isinstance(item, str) else float(item)
            except ValueError as exc: raise ValueError(f"Ô góc θ trục K{idx + 1} không hợp lệ ({item!r})") from exc
            lo, hi, tol = float(Q_MIN_DO[idx]), float(Q_MAX_DO[idx]), min(0.05, 0.55 / max(1.0, float(self.scales[idx])))
            if not math.isfinite(fv) or not (lo - tol <= fv <= hi + tol): raise ValueError(f"Góc trục K{idx + 1} không hữu hạn ({fv!r})" if not math.isfinite(fv) else f"Góc trục K{idx + 1} = {fv:.4f}° vượt giới hạn [{lo:g}°, {hi:g}°]")
            vals.append(max(lo, min(hi, fv)))
        return tuple(vals)
    def _read_joint_jog_step_deg(self):
        ent = getattr(self, "ent_jog_step_deg", None)
        self.jog_step_deg = self._read_bounded_float(ent.get() if ent is not None else self.jog_step_deg_var.get(), "Ô bước nhảy góc (°) phía trên cột -/+ đang để trống", "Bước nhảy góc (°) không hợp lệ ({!r})", "Bước nhảy góc (°) phải là số thực dương trong (0, 360] (nhận {!r})", 0.0, 360.0, strict_lo=True)
        return self.jog_step_deg
    def _get_current_robot_angles_deg(self):
        return _hah._compute_cur_q_deg(self, HOME_ANGLE)
    def jog_joint_step(self, axis_idx, direction):
        if not (0 <= int(axis_idx) < 6): return False
        try:
            step_deg = self._read_joint_jog_step_deg()
        except ValueError as exc: return _log_ret(self, f"Không thể Jog khớp K{int(axis_idx) + 1}: {exc}", "CHẠY TAY")
        cur_q = self._get_current_robot_angles_deg()
        if not self._check_enc_step_divergence(cur_q, f"Jog khớp K{int(axis_idx) + 1}", 0.25): return False
        delta = step_deg if float(direction) >= 0.0 else -step_deg
        new_ki = max(float(Q_MIN_DO[axis_idx]), min(float(Q_MAX_DO[axis_idx]), float(cur_q[axis_idx]) + delta))
        return self.run_manual_angles(target_angles=tuple(new_ki if i == axis_idx else max(float(Q_MIN_DO[i]), min(float(Q_MAX_DO[i]), float(cur_q[i]))) for i in range(6)))
    def _resolve_jog_seed_angles_deg(self):
        if self._is_link_open() and isinstance(self.commanded, (tuple, list)) and len(self.commanded) == 6: return self._get_current_robot_angles_deg()
        if isinstance(self.last_target, (tuple, list)) and len(self.last_target) == 6: return tuple(float(x) for x in self.last_target)
        try:
            return self._parse_theta_entries()
        except ValueError: return HOME_ANGLE
    def jog_tcp(self, axis_name, sign = 1.0):
        ax, sgn = str(axis_name).strip().lower(), (1.0 if float(sign) >= 0.0 else -1.0)
        try:
            if ax in ("x", "y", "z"):
                step = self._read_bounded_float(self.cart_jog_step_mm_var.get(), "Bước Jog Δmm trống", "Bước Jog Δmm không hợp lệ ({!r})", "Bước Jog Δmm phải nằm trong [0.05, 50.0] mm", 0.05, 50.0)
                return self.jog_cartesian_openloop(**{f"d{ax}_mm": sgn * step})
            if ax in ("roll", "pitch", "yaw", "r", "p", "yw"):
                step = self._read_bounded_float(self.cart_jog_step_deg_var.get(), "Bước Jog Δ° trống", "Bước Jog Δ° không hợp lệ ({!r})", "Bước Jog Δ° phải nằm trong [0.1, 30.0] độ", 0.1, 30.0)
                return self.jog_cartesian_openloop(**{f"d{({'r': 'roll', 'p': 'pitch', 'yw': 'yaw'}.get(ax, ax))}_deg": sgn * step})
            raise ValueError(f"Trục Jog TCP không hợp lệ: {axis_name!r}")
        except Exception as exc: return _log_ret(self, f"Không thể Jog TCP/Bút: {exc}", "CHẠY TAY")
    def _reset_telemetry_rings_on_reboot_or_start(self, *, clear_live_chart = True):
        """E09/Q21-14: Xóa ring telemetry & reset last_*_rpy khi MCU reboot (uptime_ms nhảy lùi) — KHÔNG gọi khi disconnect."""
        for obj in (self._lqr_vib_ring, self._vib_monitor):
            if obj is not None:
                with suppress(Exception): obj.clear()
        self._mcu_t0_ms = self._host_t0_s = self._mcu_pause_started_ms = self.last_step_rpy = self.last_enc_rpy = None
        self._mcu_paused_total_ms = 0
        if clear_live_chart:
            self._live_chart_history.clear()
            self._live_chart_t0 = self._live_chart_pause_started_s = None
            self._live_chart_paused_total_s = 0.0
    def _update_tracking_cushion_ui(self, uptime_ms):
        feed_pct = float(self.feed_override_var.get() or 100.0)
        tot_ms = int(round(self.link.remaining_cushion_ms(feed_pct) + (float(self.queue_estimate) * 15.0) / max(0.10, feed_pct / 100.0)))
        self.mcu_cushion_var.set(f"Đệm MCU: {tot_ms} ms")
        if self._last_tracking_rms_deg is not None and self._last_tracking_max_deg is not None: self.tracking_rms_var.set(f"Δq RMS: {self._last_tracking_rms_deg:.2f}° / Max: {self._last_tracking_max_deg:.2f}°")
    def _update_tracking_and_cushion(self, uptime_ms):
        self._record_tracking_sample(uptime_ms)
        self._update_tracking_cushion_ui(uptime_ms)
    def _flush_status_ui_once(self, uptime_ms):
        """Gộp vẽ Tk UI & tính FK đúng 1 lần/tick cho gói STATUS mới nhất (F11/M21B-04)."""
        self._sync_alarm_leds_ui(self.faults)
        self._sync_control_buttons_ui()
        self._update_tracking_cushion_ui(uptime_ms)
        self._update_goc_table_ui(None, self.last_actual)
        self._sync_theta_entries_from_live(force=False)
        if (live_st := getattr(self, "_pending_status_live_stamp", None)) is not None:
            self._pending_status_live_stamp = None
            self._record_live_chart_sample(float(live_st))
    def _poll_loop(self):
        self._poll_after_id = None
        try:
            self._poll_once()
        except Exception as exc:
            if (now_e := time.monotonic()) - float(getattr(self, "_poll_err_log_ts", 0.0) or 0.0) >= 2.0:
                self._poll_err_log_ts = now_e
                with suppress(Exception): self._log(f"LỖI xử lý gói/giao diện: {type(exc).__name__}: {exc}", "HỆ THỐNG")
        if not getattr(self, "_closed", False) and _win_alive(self.root):
            with suppress(Exception): self._poll_after_id = self.root.after(25 if self.connected else 60, self._poll_loop)
    CHART_MODES = ("Góc 6 khớp (°)", "Vận tốc góc (°/s)", "Gia tốc góc (°/s²)", "Sai số bám (°)", "Vị trí TCP (mm)", "Vận tốc TCP (mm/s)", "Gia tốc TCP (mm/s²)", "Góc R-P-Y (°)", "Quỹ đạo 3D", "Mô-men & Trim LQR (N·m)", "Sai số Encoder & DOB (°)", "Phổ Dao động FFT (Hz)")
    _CHART_CHANNEL_SPECS = {"Vị trí TCP (mm)": ("tcp3", "Trục:", ("X", "Y", "Z")), "Vận tốc TCP (mm/s)": ("tcp4v", "Trục:", ("X", "Y", "Z", "|V|")), "Gia tốc TCP (mm/s²)": ("tcp4a", "Trục:", ("X", "Y", "Z", "|A|")), "Góc R-P-Y (°)": ("rpy", "Góc:", ("R", "P", "Y")), "Quỹ đạo 3D": ("none", "", ())}
    @classmethod
    def _chart_channel_spec(cls, mode):
        return cls._CHART_CHANNEL_SPECS.get(mode, ("joint", "Khớp:", ("K1", "K2", "K3", "K4", "K5", "K6")) if mode in cls.CHART_MODES else ("none", "", ()))
    def _ensure_live_chart_ring(self):
        if self._live_chart_history is None or (not self._live_chart_ring_checked and isinstance(self._live_chart_history, list) and not self._live_chart_history):
            self._live_chart_ring_checked = True
            with suppress(Exception):
                from modules import plot_data as _pd
                if callable(ring_cls := getattr(_pd, "LiveChartRing", None)): self._live_chart_history = ring_cls(capacity=30000)
            if self._live_chart_history is None: self._live_chart_history = []
        return self._live_chart_history
    def _record_live_chart_sample(self, stamp_s):
        if not (isinstance(self.last_target, (tuple, list)) and len(self.last_target) == 6): return
        now_t = float(stamp_s)
        if bool(self.paused):
            if self._live_chart_t0 is not None and self._live_chart_pause_started_s is None: self._live_chart_pause_started_s = now_t
            return
        if self._live_chart_pause_started_s is not None: self._live_chart_paused_total_s, self._live_chart_pause_started_s = self._live_chart_paused_total_s + max(0.0, now_t - float(self._live_chart_pause_started_s)), None
        if self._live_chart_t0 is None: self._live_chart_t0, self._live_chart_paused_total_s = now_t, 0.0
        hist, t_rel, q_step = self._ensure_live_chart_ring(), max(0.0, (now_t - float(self._live_chart_t0)) - float(self._live_chart_paused_total_s)), tuple(float(x) for x in self.last_target)
        q_enc = tuple(float(x) for x in self.last_actual) if (isinstance(self.last_actual, (tuple, list)) and len(self.last_actual) == 6) else q_step
        _t3 = lambda v, fb: tuple(float(x) for x in v) if v is not None else fb
        s_xyz, s_rpy = _t3(self.last_step_xyz_mm, (0.0, 0.0, 0.0)), _t3(self.last_step_rpy, (0.0, 0.0, 0.0))
        row_data = (t_rel, q_step, q_enc, s_xyz, s_rpy, _t3(self.last_enc_xyz_mm, s_xyz), _t3(self.last_enc_rpy, s_rpy))
        if callable(push_fn := getattr(hist, "push", None)): push_fn(*row_data)
        else:
            hist.append(row_data)
            if isinstance(hist, list) and len(hist) > 30000: del hist[:2000]
    def _register_child_chart_window(self, child_win):
        if child_win is None: return
        lst = self._child_chart_windows if isinstance(getattr(self, "_child_chart_windows", None), list) else []
        self._child_chart_windows = lst
        lst[:] = [w for w in lst if _win_alive(w)]
        if child_win not in lst: lst.append(child_win)
        with suppress(Exception): child_win.bind("<Destroy>", lambda ev, wr=child_win: (self._child_chart_windows.remove(wr) if (getattr(ev, "widget", None) is wr and wr in self._child_chart_windows) else None), add="+")
    def _invalidate_and_render_charts(self, st):
        if callable(inv_fn := st.get("invalidate_blit")): inv_fn()
        self._render_charts_window(force=True)
    def _clear_live_chart_history(self):
        self._live_chart_history.clear()
        self._live_chart_t0 = self._live_chart_pause_started_s = self._mcu_pause_started_ms = None
        self._live_chart_paused_total_s, self._mcu_paused_total_ms = 0.0, 0
        if isinstance(st := self._charts_state, dict):
            if isinstance(pins := st.get("pinned_records"), list): st["pinned_records"] = [r for r in pins if r.get("series_key") == "plan"]
            return self._invalidate_and_render_charts(st)
        self._render_charts_window(force=True)
    def open_charts_window(self, initial_mode = "Góc 6 khớp (°)"):
        win = __import__("modules.views", fromlist=["_app_open_charts_window"])._app_open_charts_window(self, initial_mode)
        if win is not None and not hasattr(win, "_orig_destroy"): win._orig_destroy, win.destroy = win.destroy, self._close_charts_window
        return win
    def _toggle_chart_channel(self, group_key, idx):
        if isinstance(st := self._charts_state, dict) and (flags := st["chan_state"].get(group_key)) is not None and 0 <= idx < len(flags):
            flags[idx] = not flags[idx]
            self._sync_chart_channel_bar()
            self._render_charts_window(force=True)
    def _set_all_chart_channels(self, enabled):
        if isinstance(st := self._charts_state, dict) and (grp_spec := self._chart_channel_spec(st["mode_var"].get()))[0] in st["chan_state"]:
            st["chan_state"][grp_spec[0]] = [bool(enabled)] * len(grp_spec[2])
            self._sync_chart_channel_bar()
            self._render_charts_window(force=True)
    def _clear_chart_pins(self):
        if isinstance(st := self._charts_state, dict):
            st["pinned_records"] = []
            self._invalidate_and_render_charts(st)
    def _ensure_lazy_obj(self, attr, mod_name, cls_name, **kw):
        if (val := getattr(self, attr, None)) is None:
            with suppress(Exception):
                cls = getattr(__import__(mod_name, fromlist=[cls_name]), cls_name, None)
                val = cls(**kw) if callable(cls) else None
            setattr(self, attr, val)
        return val
    def emergency_stop(self):
        """STOP KHẨN (IEC 60204-1 Cat-0): gửi STOP trước khi hủy stream (F03 < 5 ms), hủy job nền & Dry-Run, reset Feed=100% không xả 0x28/0x32."""
        if callable(fn_k6s := getattr(self, "_k6_speed_force_stop", None)):
            with suppress(Exception): fn_k6s(send_stop=False, restore_cfg=False)
        if callable(fn_vms := getattr(self, "_vib_measure_stop", None)):
            with suppress(Exception): fn_vms(reason="Đã dừng đo do STOP KHẨN.")
        self._cancel_feed_send_timer()
        self._cancel_after("_lqr_autosend_after_id")
        self._cancel_after("_vib_autosend_after_id")
        self._cancel_estop_retry()
        self._estop_guard_until = self._pause_cleared_until = time.monotonic() + 0.8
        stop_sq = None
        if self._is_link_open():
            with suppress(Exception): stop_sq = self._send_packet(STOP, b"")
        self._estop_pending_seq = int(stop_sq) if stop_sq is not None else None
        if self._estop_pending_seq is not None: self._schedule_estop_retry()
        self._invalidate_bg_jobs("estop")
        for w in list(getattr(self, "_child_chart_windows", ()) or ()):
            if callable(cb := getattr(w, "_cancel_dry_run_cb", None)):
                with suppress(Exception): cb()
        self._clear_motion_and_pause_state(send_unlock=False)
        if not self._sync_feed_reset_on_mcu_stop(log_msg=True):
            self._set_feed_ui_silent(100, update_scale=True)
            self._cancel_feed_send_timer()
        self._clear_pending_ctrl_maps(clear_link_all=False, restore_origin=True)
        self.brake_released = self.on = self.homed = False
        self.driver_states = [False] * 6
        self._sync_control_buttons_ui()
        self._log("STOP KHẨN: Đã gửi lệnh dừng khẩn cấp & khóa phanh cơ khí PB14!", "AN TOÀN")
        self._flush_log_queue()
        return True
    def pause_or_cancel_motion(self):
        """DỪNG LỆNH mềm (Cat-1/2, A01 PL d): hủy job nền & chuyển động; CẤM gửi CLEAR_HELD khi đang chốt E-STOP/Encoder (0xC0)."""
        if bool(getattr(self, "_k6_speed_active", False)) and callable(fn_k6soft := getattr(self, "_k6_speed_soft_stop", None)):
            fn_k6soft()
            self._log("DỪNG LỆNH mềm: Đã gửi lệnh giảm tốc êm K6 về 0 vòng/s", "K6")
            return True
        if callable(fn_va := getattr(self, "_vib_measure_is_active", None)) and fn_va() and callable(fn_vs := getattr(self, "_vib_measure_stop", None)):
            fn_vs(reason="Đã dừng đo theo lệnh DỪNG LỆNH.")
            self._log("DỪNG LỆNH mềm: Đã dừng phiên đo gõ xung Tab 4b", "CHỐNG RUNG")
            return True
        self._invalidate_bg_jobs("soft_stop")
        estop_latched = bool((int(self.faults) & 0xC0) or getattr(self, "_estop_latched", False))
        if self._is_link_open() and not estop_latched and (self.running or self.firmware_moving) and not self.paused and not self.pausing: return self.pause_motion()
        was_paused_or_held = bool(self.paused or self.pausing or self.pause_seq is not None or self.resume_seq is not None or int(self.queue_estimate or 0) > 0)
        self._clear_motion_and_pause_state(send_unlock=False)
        self._pause_cleared_until = time.monotonic() + 0.6
        if not estop_latched: _hah._restore_mcu_vib_shaper_if_suppressed(self, sys.modules[__name__])
        if self._is_link_open() and not estop_latched and was_paused_or_held:
            with suppress(Exception):
                if (seq_ch := self._send_packet(CLEAR_HELD, b"")) is not None: self.clear_held_seq, self._clear_held_for_estop, self._clear_held_sent_ts = int(seq_ch), False, time.monotonic()
        self._sync_control_buttons_ui()
        self._log("DỪNG LỆNH mềm: Đã dừng luồng lệnh" + (" (giữ nguyên chốt E-STOP/Encoder)" if estop_latched else ", giữ nguyên trạng thái ON & PHANH"), "ĐIỀU KHIỂN")
        return True
    def _toggle_expand_log(self):
        self._log_expanded = not bool(self._log_expanded)
        with suppress(Exception):
            self.txt_log.configure(height=9 if self._log_expanded else 3)
            if hasattr(self, "btn_expand_log"): self.btn_expand_log.configure(text="▼ THU GỌN" if self._log_expanded else "▲ MỞ RỘNG")
            mp = getattr(self, "main_paned", None)
            if mp is not None and mp.winfo_ismapped() and (h_p := int(mp.winfo_height())) > 460:
                tgt_h = min(240, max(160, int(h_p * 0.28))) if self._log_expanded else (min(210, max(125, int(h_p * 0.18))) if (h_p > 740 and not getattr(self, "_user_dragged_log_sash", False)) else 84)
                mp.sash_place(0, 0, max(360, h_p - tgt_h))
    def _du_lieu_test_dir(self):
        return os.path.join(_THIS_DIR, "du_lieu_test")
    def _list_du_lieu_test_files(self):
        if not os.path.isdir(d := self._du_lieu_test_dir()): return ()
        with suppress(OSError): return tuple(sorted((fn for fn in os.listdir(d) if fn.lower().endswith(".xlsx") and not fn.startswith("~$")), key=getattr(_hmi, "natural_filename_sort_key", lambda s: s.lower())))
        return ()
    def _list_du_lieu_test_display_items(self):
        fmt_fn, label_by_fn, disp_map, out = getattr(_hmi, "format_du_lieu_test_label", None), dict(getattr(_hmi, "CALLIGRAPHY_TEST_SAMPLES", ())), {}, []
        for fn in self._list_du_lieu_test_files():
            lbl = fmt_fn(fn) if callable(fmt_fn) else label_by_fn.get(fn, fn)
            disp_map[lbl] = disp_map[fn] = fn
            out.append(lbl)
        self._test_sample_display_map = disp_map
        if hasattr(self, "test_samples_count_label_var"): self.test_samples_count_label_var.set(f"Mẫu ({len(out)}):")
        return tuple(out)
    def refresh_test_samples_list(self, *, silent = True):
        items = self._list_du_lieu_test_display_items()
        if (cmb := getattr(self, "cmb_test_samples", None)) is not None: cmb.configure(values=items)
        if items and self.test_sample_file_var.get() not in items: self.test_sample_file_var.set(items[0])
        elif not items: self.test_sample_file_var.set("")
        if not silent: self._log(f"Đã làm mới danh sách mẫu quỹ đạo: tìm thấy {len(items)} tệp *.xlsx trong du_lieu_test\\", "QUỸ ĐẠO")
        return items
    def _parse_float_safe(self, raw_val, default, lo, hi):
        return self._parse_and_clamp_float(raw_val, default, lo, hi)[0]
    def _is_diag_recording(self):
        return bool((r := getattr(self, "_diag_recorder", None)) is not None and r.active)
    def start_diag_recording(self):
        if self._is_diag_recording(): return True
        from modules.blackbox_diag import BlackBoxRecorder
        rec = self._diag_recorder if isinstance(getattr(self, "_diag_recorder", None), BlackBoxRecorder) else BlackBoxRecorder()
        self._diag_recorder = rec
        rec.start(self)
        if getattr(self, "link", None) is not None: self.link._diag_recorder = rec
        if hasattr(self, "diag_record_var") and not bool(self.diag_record_var.get()): self.diag_record_var.set(True)
        self._last_diag_0a_poll_ts = time.monotonic()
        if self._is_link_open():
            with suppress(Exception):
                self._send_packet(DIAGNOSTIC, b"")
                self._send_packet(CMD_LQR_DIAG, b"")
                self._send_packet(CMD_VIB_DIAG, b"")
        self._log("Đang GHI LOG HỘP ĐEN (telemetry 100 Hz, đệm MCU, UART, PVT, LQR/rung) — bấm [● LƯU LOG] khi chạy xong để xuất .zip", "HỆ THỐNG")
        return True
    def stop_diag_recording(self, *, out_dir=None, copy_clipboard = True):
        rec = getattr(self, "_diag_recorder", None)
        if getattr(self, "link", None) is not None: self.link._diag_recorder = None
        if hasattr(self, "diag_record_var") and bool(self.diag_record_var.get()): self.diag_record_var.set(False)
        if rec is None or not rec.active: return None
        try:
            zip_path, anom = rec.stop_and_save(self, out_dir or _THIS_DIR)
        except Exception as exc:
            self._log(f"LỖI lưu log hộp đen: {self._format_operator_error_vi(exc, 'lưu log hộp đen')}", "HỆ THỐNG")
            return None
        self._last_diag_zip_path = zip_path
        copied = False
        if copy_clipboard and zip_path and not getattr(self, "_closed", False) and _win_alive(getattr(self, "root", None)):
            with suppress(Exception):
                self.root.clipboard_clear()
                self.root.clipboard_append(zip_path)
                self.root.update_idletasks()
                copied = True
        if isinstance(anom, dict):
            u_dl = anom.get("uart_err_delta", {})
            u_tot = int(u_dl.get("total", 0)) if isinstance(u_dl, dict) else int(u_dl or 0)
            self._log(f"HOÀN TẤT LƯU LOG HỘP ĐEN: {zip_path}{' (đã chép đường dẫn vào Clipboard)' if copied else ''} | {anom.get('status_frames', 0)} STATUS · {anom.get('pvt_segments_logged', 0)} PVT · lỗi UART Δ={u_tot} · underrun={anom.get('underrun_frames_while_moving', 0)} · max_dt_mcu={anom.get('max_dt_mcu_ms', 0.0):.1f} ms", "HỆ THỐNG")
        return zip_path
    def _on_diag_record_toggled(self):
        return self.start_diag_recording() if bool(self.diag_record_var.get()) else self.stop_diag_recording()
    def toggle_diag_recording(self, enable=None, *, out_dir=None):
        want = (not self._is_diag_recording()) if enable is None else bool(enable)
        return self.start_diag_recording() if want else self.stop_diag_recording(out_dir=out_dir)
    def toggle_pause_resume(self):
        return self.resume_motion() if (self.paused or self.pausing) else self.pause_motion()
    def _schedule_auto_send_lqr(self, delay_ms = 0):
        self._cancel_after("_lqr_autosend_after_id")
        if getattr(self, "_closed", False) or not self._is_link_open(): return False
        if int(delay_ms) <= 0: return bool(self.send_lqr_config())
        try:
            self._lqr_autosend_after_id = self.root.after(int(delay_ms), lambda: (setattr(self, "_lqr_autosend_after_id", None), self.send_lqr_config() if (not getattr(self, "_closed", False) and self._is_link_open()) else None))
            return True
        except Exception:
            self._lqr_autosend_after_id = None
            return bool(self.send_lqr_config())
    def _schedule_auto_send_vib(self, delay_ms = 0):
        self._cancel_after("_vib_autosend_after_id")
        if getattr(self, "_closed", False) or not self._is_link_open(): return False
        if int(delay_ms) <= 0: return bool(self.send_vib_config())
        try:
            self._vib_autosend_after_id = self.root.after(int(delay_ms), lambda: (setattr(self, "_vib_autosend_after_id", None), self.send_vib_config() if (not getattr(self, "_closed", False) and self._is_link_open()) else None))
            return True
        except Exception:
            self._vib_autosend_after_id = None
            return bool(self.send_vib_config())
    def _log_offline_lqr_if_changed(self, cfg=None):
        c = cfg if isinstance(cfg, dict) else self.get_lqr_config_params()
        sig = (int(c["mode"]), int(c["flags"]), round(float(c["gain_scale"]), 2), tuple(int(x) for x in c["axis_kp_milli"]))
        prev = getattr(self, "_last_offline_lqr_sig", None)
        self._last_offline_lqr_sig = sig
        if prev is not None and sig != prev:
            kp_str = ",".join(f"{float(m) * 0.001:.2f}" for m in c["axis_kp_milli"])
            self._log(f"Cập nhật LQR cục bộ: Mode={c['mode']}, flags=0x{c['flags']:02X}, gain={c['gain_scale']:.2f}, Kp=[{kp_str}]", "LQR")
    def on_compliance_ff_changed(self):
        val = str(self.compliance_ff_var.get() or "Tắt (0%)")
        self._log(f"Đã chọn Bù đàn hồi quỹ đạo = {val} — bấm [TÍNH] ở Tab 1 để áp dụng vào quỹ đạo mới", "CẤU HÌNH")
        return val
    def on_lqr_autopoll_toggled(self):
        en = bool(self.lqr_autopoll_var.get())
        self._log(f"Đã {'BẬT' if en else 'TẮT'} chế độ tự đọc chẩn đoán LQR/Rung 4 Hz (0x31/0x33)", "CẤU HÌNH")
        return en
    def sanitize_lqr_entries(self, *, auto_send = False):
        self.sync_lqr_gain_from_entry(auto_send=False)
        self._sanitize_var_specs(tuple((f"K{i + 1}", self.lqr_kp_vars[i], 1.0, 0.0, 4.0, ".2f") for i in range(6)), "Đã chuẩn hóa tỷ lệ Kp LQR [0.00, 4.00]", "LQR")
        self.on_lqr_ui_changed()
        cfg = self.get_lqr_config_params()
        if auto_send:
            if self._is_link_open(): self._schedule_auto_send_lqr(0)
            else: self._log_offline_lqr_if_changed(cfg)
        return cfg
    def sanitize_vib_entries(self, *, auto_send = False):
        self._sanitize_var_specs((("fn1", self.vib_fn1_var, _hmi.PA7_FN1_HZ, 1.5, 250.0, ".3f"), ("ζ1", self.vib_zeta1_var, _hmi.PA7_ZETA1, 0.0, 0.85, ".3f"), ("fn2", self.vib_fn2_var, _hmi.PA7_FN2_HZ, 1.5, 250.0, ".3f"), ("ζ2", self.vib_zeta2_var, _hmi.PA7_ZETA2, 0.0, 0.85, ".3f"), ("Notch Q", self.vib_notch_q_var, _hmi.PA7_NOTCH_Q, 1.0, 20.0, ".1f")), "Đã chuẩn hóa tham số chống rung vượt biên/không hợp lệ", "CHỐNG RUNG")
        vp = self.get_vib_config_params()
        self.on_vib_ui_changed(auto_send=auto_send)
        return vp
    def on_lqr_toggle_changed(self):
        return _hah.app_sync_lqr_vib_independent_state(self, send_if_open=True, source="LQR")
    def on_vib_toggle_changed(self):
        return _hah.app_sync_lqr_vib_independent_state(self, send_if_open=True, source="Chống rung")
    def send_lqr_vib_config(self):
        ok30, ok32 = bool(self.send_lqr_config()), bool(self.send_vib_config())
        if ok30 and ok32: self._lqr_cfg_dirty = self._vib_cfg_dirty = False
        self._sync_control_buttons_ui()
        return ok30 and ok32
    def request_lqr_vib_diag(self, *, silent = False):
        if not self._is_link_open():
            if not silent: self._log("Chưa kết nối COM: không thể đọc chẩn đoán LQR & Rung từ STM32 (0x31/0x33)", "LQR")
            return False
        ok31, ok33 = bool(self.request_lqr_diag(silent=silent)), bool(self.request_vib_diag(silent=silent))
        return ok31 or ok33
    def on_lqr_ui_changed(self, *, mark_dirty = True):
        cfg = self.get_lqr_config_params()
        self.hdr_lqr_pill_var.set("LQR: BẬT" if int(cfg["mode"]) > 0 else "LQR: TẮT")
        if mark_dirty and self._is_link_open():
            self._lqr_cfg_dirty = True
            self._sync_control_buttons_ui()
    def _run_with_gain_sync(self, fn):
        if getattr(self, "_syncing_gain_slider", False): return
        self._syncing_gain_slider = True
        try:
            fn()
            self.on_lqr_ui_changed()
        finally: self._syncing_gain_slider = False
    def on_lqr_gain_slider_changed(self, raw_val=None):
        if getattr(self, "_syncing_gain_slider", False): return
        self._run_with_gain_sync(lambda: self.lqr_gain_scale_var.set(f"{self._parse_float_safe(raw_val if raw_val is not None else self.lqr_gain_slider_var.get(), 1.0, 0.05, 4.0):.2f}"))
        if self._is_link_open(): self._schedule_auto_send_lqr(120)
        else:
            self._cancel_after("_lqr_autosend_after_id")
            try: self._lqr_autosend_after_id = self.root.after(180, lambda: (setattr(self, "_lqr_autosend_after_id", None), self._log_offline_lqr_if_changed() if not getattr(self, "_closed", False) else None))
            except Exception: self._log_offline_lqr_if_changed()
    def sync_lqr_gain_from_entry(self, *, auto_send = False):
        def _sync():
            vals, _ = self._sanitize_var_specs((("Hệ số LQR Gain", self.lqr_gain_scale_var, 1.0, 0.05, 4.0, ".2f"),), "Đã chuẩn hóa Hệ số LQR Gain [0.05, 4.00]", "LQR")
            if hasattr(self, "lqr_gain_slider_var"): self.lqr_gain_slider_var.set(min(2.0, max(0.05, vals[0])))
        self._run_with_gain_sync(_sync)
        if auto_send:
            if self._is_link_open(): self._schedule_auto_send_lqr(0)
            else: self._log_offline_lqr_if_changed()
    def send_lqr_config(self):
        self._cancel_after("_lqr_autosend_after_id")
        cfg = self.sanitize_lqr_entries(auto_send=False)
        if (cfg["flags"] & 0x10) and self._is_link_open() and 0 < int(self.app_version or 0) < 515 and not self._enforce_lqr_enc_ppr_guard(self.get_advanced_ui_config().get("axis_pprs", (4000.0,) * 6)): cfg["flags"] = int(cfg["flags"]) & ~0x10
        pl = self._pack_lqr_config_safe(cfg["mode"], cfg["flags"], cfg["gain_scale"], cfg["axis_kp_milli"])
        self._last_offline_lqr_sig = (int(cfg["mode"]), int(cfg["flags"]), round(float(cfg["gain_scale"]), 2), tuple(int(x) for x in cfg["axis_kp_milli"]))
        kp_str = ",".join(f"{float(m) * 0.001:.2f}" for m in cfg["axis_kp_milli"])
        desc = f"Mode={cfg['mode']}, flags=0x{cfg['flags']:02X}, gain={cfg['gain_scale']:.2f}, Kp=[{kp_str}]"
        ok = self._send_cfg_cmd(CMD_LQR_CONFIG, pl, "_lqr_cfg_pending_seq", f"Chưa kết nối COM — đã lưu cấu hình LQR cục bộ ({desc})", f"Đã gửi CMD_LQR_CONFIG (0x30 seq {{}}): {desc}", "LQR")
        if ok:
            self._lqr_cfg_dirty = False
            self._sync_control_buttons_ui()
        return ok
    def _request_diag_cmd(self, cmd, offline_msg, ok_fmt, tag, *, silent = False, min_ver = 0):
        if not self._is_link_open() or (min_ver and int(self.app_version or 0) < min_ver):
            if not silent and offline_msg: self._log(offline_msg, tag)
            return False
        if (seq := self._send_packet(cmd, b"")) is not None and not silent: self._log(ok_fmt.format(seq), tag)
        return seq is not None
    @staticmethod
    def _estimate_shaper_max_delay_ms(vp, *, check_flag = False):
        sm = int(vp.get("shaper_mode", 0))
        if sm not in (1, 2, 3, 4) or (check_flag and not (int(vp.get("flags", 0)) & VIB_FLAG_SHAPER)): return 0.0
        _td = lambda f_k, z_k, f_d, z_d: 1000.0 / (max(1e-3, float(vp.get(f_k, f_d))) * math.sqrt(max(1e-6, 1.0 - max(0.0, min(0.95, float(vp.get(z_k, z_d)))) ** 2)))
        td1 = _td("fn1_hz", "zeta1", _hmi.PA7_FN1_HZ, _hmi.PA7_ZETA1)
        return (0.5 * td1) if sm == 1 else (td1 if sm in (2, 3) else td1 + _td("fn2_hz", "zeta2", _hmi.PA7_FN2_HZ, _hmi.PA7_ZETA2))
    def send_vib_config(self):
        self._cancel_after("_vib_autosend_after_id")
        vp = self.sanitize_vib_entries(auto_send=False)
        sm, fn1, fn2 = int(vp["shaper_mode"]), float(vp["fn1_hz"]), float(vp["fn2_hz"])
        if sm == 4 and fn2 <= fn1: return _log_ret(self, f"CẢNH BÁO CHẶN 0x32: Chế độ 2-Mode yêu cầu fn2 ({fn2:.3f} Hz) > fn1 ({fn1:.3f} Hz)!", "CHỐNG RUNG")
        if (max_d_ms := self._estimate_shaper_max_delay_ms(vp)) > 511.0: return _log_ret(self, f"CẢNH BÁO CHẶN 0x32: Tổng độ trễ Input Shaper = {max_d_ms:.1f} ms vượt giới hạn vòng đệm STM32 (511 ms) — hãy tăng fn1/fn2 hoặc chọn ZV/EI!", "CHỐNG RUNG")
        keep_sup = bool(getattr(self, "_mcu_shaper_suppressed_for_pc_traj", False) and self._is_motion_busy())
        eff_fl = (int(vp["flags"]) & (~VIB_FLAG_SHAPER & 0xFF)) if keep_sup else int(vp["flags"])
        try:
            pl = self._pack_vib_config_safe(sm, eff_fl, vp["reserved"], fn1, vp["zeta1"], fn2, vp["zeta2"])
        except ValueError as exc: return _log_ret(self, f"CẢNH BÁO CHẶN 0x32: Tham số chống rung không hợp lệ ({exc})", "CHỐNG RUNG")
        if not keep_sup: self._mcu_shaper_suppressed_for_pc_traj = False
        desc = f"Mode={sm}, flags=0x{eff_fl:02X}, fn1={fn1:.3f}, z1={float(vp['zeta1']):.3f}, fn2={fn2:.3f}, z2={float(vp['zeta2']):.3f}, Q={float(vp['notch_q']):.1f}" + (" (giữ tắt Shaper chống double-shaping)" if keep_sup else "")
        ok = self._send_cfg_cmd(CMD_VIB_CONFIG, pl, "_vib_cfg_pending_seq", f"Chưa kết nối COM — đã lưu cấu hình PA7/Hybrid cục bộ ({desc})", f"Đã gửi CMD_VIB_CONFIG (0x32 seq {{}}): {desc}", "CHỐNG RUNG")
        if ok:
            self._vib_cfg_dirty = False
            self._sync_control_buttons_ui()
        return ok
    def estimate_pose_vibration_freqs(self):
        try:
            from modules import vibration_shaper as _vs
            f1, f2 = _vs.estimate_pose_modal_freqs(self.last_target or self.last_actual or HOME_ANGLE, d6_mm=self._active_d6_mm())
            self.vib_fn1_var.set(f"{f1:.3f}")
            self.vib_fn2_var.set(f"{f2:.3f}")
            self.on_vib_ui_changed()
            if self._is_link_open(): self._schedule_auto_send_vib(0)
            return _log_ret(self, f"Ước lượng tần số riêng theo tư thế hiện tại: fn1={f1:.3f} Hz, fn2={f2:.3f} Hz", "CHỐNG RUNG", (float(f1), float(f2)))
        except Exception as exc: return _log_ret(self, f"LỖI ước lượng tần số tư thế: {self._format_operator_error_vi(exc, 'ước lượng tần số tư thế')}", "CHỐNG RUNG", (_hmi.PA7_FN1_HZ, _hmi.PA7_FN2_HZ))
    def apply_safe_resonance_feed(self):
        rep = self._last_resonance_check if isinstance(self._last_resonance_check, dict) else (self.run_trajectory_resonance_analysis(silent=True) if (self.points or self.checked_points) else None)
        if not isinstance(rep, dict) or not rep: return _log_ret(self, "Chưa có quỹ đạo để tính Feed an toàn — hãy NHẬP & TÍNH quỹ đạo trước", "CHỐNG RUNG")
        pct = max(25, min(120, int(round(self._parse_float_safe(rep.get("safe_feed_scale", 1.0), 1.0, 0.25, 1.20) * 100.0))))
        self.set_feed_override(pct)
        return _log_ret(self, f"Đã áp dụng Feed an toàn tránh cộng hưởng Campbell: {pct}%", "CHỐNG RUNG", True)
    def _unbind_global_escape(self):
        if not (fid := getattr(self, "_esc_bind_id", None)): return
        self._esc_bind_id = None
        with suppress(Exception):
            if fid in (cur := str(self.root.bind_all("<Escape>") or "")): self.root.bind_all("<Escape>", "\n".join(ln for ln in cur.splitlines() if fid not in ln))
            self.root.deletecommand(fid)
            if isinstance(cmds := getattr(self.root, "_tclCommands", None), list) and fid in cmds: cmds.remove(fid)
    def _on_close(self):
        global _MEMORY_LAPTOP_DISCONNECT_POSE
        if self._is_diag_recording():
            with suppress(Exception): self.stop_diag_recording(copy_clipboard=False)
        self._closed = True
        if callable(fn_k6cl := getattr(self, "_k6_speed_close", None)):
            with suppress(Exception): fn_k6cl()
        if callable(fn_vmst := getattr(self, "_vib_measure_stop", None)):
            with suppress(Exception): fn_vmst(reason="Đóng ứng dụng.")
        self._invalidate_bg_jobs("close")
        self._unbind_global_escape()
        for aid_attr in ("_log_flush_after_id", "_poll_after_id", "_bg_job_after_id", "_bg_dh_unlock_after_id", "_feed_send_after_id", "_estop_retry_after_id", "_lqr_resync_fallback_after_id", "_lqr_autosend_after_id", "_vib_autosend_after_id"): self._cancel_after(aid_attr)
        self._cancel_deferred_motion_timer()
        if getattr(self, "_log_queue", None) is not None: self._log_queue.clear()
        self._close_charts_window()
        if getattr(self, "_gc_fig", None) is not None:
            with suppress(Exception):
                import matplotlib.pyplot as _plt
                _plt.close(self._gc_fig)
            self._gc_fig = self._gc_canvas = self._gc_axes = None
        if callable(fn_t2cl := getattr(self, "_tab2_cleanup", None)):
            with suppress(Exception): fn_t2cl()
        if callable(fn_t4cl := getattr(self, "_tab4a_cleanup", None)):
            with suppress(Exception): fn_t4cl()
        if (vm_ctrl := getattr(self, "_vib_measure_ctrl", None)) is not None and callable(getattr(vm_ctrl, "close_canvas", None)):
            with suppress(Exception): vm_ctrl.close_canvas()
        elif getattr(self, "_vm_fig", None) is not None:
            with suppress(Exception):
                import matplotlib.pyplot as _plt
                _plt.close(self._vm_fig)
            self._vm_fig = None
        children = list(getattr(self, "_child_chart_windows", ()) or ())
        if isinstance(getattr(self, "_child_chart_windows", None), list): self._child_chart_windows.clear()
        for cw in children: _close_window_via_wm_delete(cw)
        self._close_disconnect_pose_dialog()
        self._close_telemetry_csv_writer(fsync=True)
        self.disconnect(silent=True, save_disconnect_pose=False)
        _MEMORY_LAPTOP_DISCONNECT_POSE = None
        if not getattr(self, "_auto_scan", True):
            if getattr(self, "_wrote_temp_disconnect_pose", False) and callable(clr_fn := getattr(_proto, "clear_laptop_disconnect_pose", None)):
                with suppress(Exception): clr_fn()
            for tmp_p in (getattr(self, "_temp_telemetry_csv_created", None), *getattr(self, "_temp_telemetry_csv_paths", ()), _hah._last_com_temp_path() if getattr(self, "_wrote_temp_last_com", False) else None):
                if tmp_p and os.path.isfile(tmp_p):
                    with suppress(OSError): os.remove(tmp_p)
        _destroy_widget_safe(self.root)
def _bind_app_delegates(cls):
    """Gắn bảng ủy quyền khai báo cho RealtimeGonApp (đồng bộ _APP_HELPER_EXPORTS, 0 wrapper lặp)."""
    rg_mod = sys.modules[__name__]
    adv_choices = {"ppr": PPR_CHOICES, "k6_ppr": K6_PPR_CHOICES, "pvt_dt": PVT_PERIOD_CHOICES, "compliance": COMPLIANCE_CHOICES, "corner_blend": CORNER_BLEND_CHOICES, "shaper": SHAPER_CHOICES}
    def _set(mod, meth, pref=(), tail=()):
        fn = (lambda self, *a, _m=mod, _f=f"app{meth}" if meth[0] == "_" else f"app_{meth}", _p=pref, _t=tail, **kw: getattr(_m, _f)(self, *_p, *a, *_t, **kw))
        fn.__name__ = meth
        setattr(cls, meth, fn)
    for mod, names in (
        (_hah, "_on_global_escape _create_collapsible_section toggle_section _build_ui _build_frame_ket_noi _build_frame_quy_dao _build_frame_canh_bao _build_feed_and_hw_strip toggle_edit_d6 show_disconnect_pose_dialog import_trajectory simulate_trajectory jog_cartesian_openloop _record_tracking_sample _close_charts_window _open_views_joint_window _open_views_cartesian_window _reset_all_charts_zoom _sync_chart_channel_bar _schedule_charts_refresh load_selected_test_sample compose_quick_vietnamese_text get_lqr_config_params reset_lqr_defaults reset_lqr_only_defaults reset_vib_defaults get_vib_config_params on_vib_ui_changed _get_lqr_plot_snapshot _get_live_or_sim_fft open_lqr_live_window open_vibration_fft_window _set_bg_job_ui _invalidate_bg_jobs _poll_bg_jobs _run_bg_job"),
        (_hmi, "_build_frame_dieu_khien _build_frame_chay_tay _build_frame_thong_bao _apply_lqr_diag_dict _apply_vib_diag_dict _apply_resonance_report run_trajectory_resonance_analysis"),
    ):
        for meth in names.split(): _set(mod, meth)
    for meth in "_capture_laptop_disconnect_snapshot _load_saved_laptop_snapshot connect disconnect _handle_link_drop set_home_origin _sync_mcu_vib_shaper_for_pc_stream run_trajectory pause_motion resume_motion save_current_angle_as_origin _update_hw_status_line _handle_packet _poll_once _update_goc_table_ui _apply_base_pad_and_d6 scan_ports apply_disconnect_pose_choice apply_preset run_manual_angles _compute_planned_xyz_rpy_cached".split():
        _set(_hah, meth, pref=(rg_mod,))
    for mod, meth, pref, tail in (
        (_hah, "toggle_brake", (BRAKE,), ()), (_hah, "toggle_on", (ARM, CLEAR_HELD), ()), (_hah, "clear_estop_latch", (CLEAR_HELD,), ()), (_hah, "toggle_driver", (ENABLE,), ()), (_hah, "toggle_all_drivers", (ENABLE,), ()),
        (_hah, "check_trajectory", (Q_HOME_DO,), ()), (_hah, "compute_trajectory", (step_scales, MOVE), ()), (_hah, "return_home", (HOME_ANGLE, ARM, MOVE, CLEAR_HELD), ()),
        (_hah, "_sync_control_buttons_ui", (_CTRL_COLORS,), ()), (_hah, "_on_base_pad_changed", (_tsr, _format_d6_mm), ()), (_hah, "_on_dh_d6_changed", (_tsr, _get_file_default_d6_mm, _format_d6_mm), ()),
        (_hah, "get_advanced_ui_config", (VIB_FLAG_NOTCH, LQR_FLAG_NOTCH), ()), (_hah, "open_3d_robot_window", (HOME_ANGLE,), ()),
        (_hmi, "flash_stm32_latest", (_THIS_DIR,), ()),
        (_hah, "_build_frame_thong_so", (), (DEFAULT_SAFE_V_RPS, DEFAULT_SAFE_A_RPS2)), (_hmi, "_build_frame_goc", (), (GOC_ROW_KEYS,)), (_hmi, "_build_frame_cau_hinh_nang_cao", (), (adv_choices,)),
    ):
        _set(mod, meth, pref=pref, tail=tail)
    for meth, fn in (
        ("_configure_styles", lambda self: _hmi.configure_isa101_styles(self.root, compact_dpi=bool(getattr(self, "_compact_dpi", False)))),
        ("_active_d6_mm", lambda self: float(_tsr.D_MM[5])),
        ("_open_single_chart_window", lambda self, mode, ch_id=0: __import__("modules.views", fromlist=["_app_open_single_chart_window"])._app_open_single_chart_window(self, mode, ch_id)),
        ("_render_charts_window", lambda self, *, force=False: __import__("modules.views", fromlist=["_app_render_charts_window"])._app_render_charts_window(self, force=force, fk_fn=_compute_fk_xyz_rpy_deg)),
        ("_ensure_lqr_vib_ring", lambda self: self._ensure_lazy_obj("_lqr_vib_ring", "modules.plot_data", "LqrVibTelemetryRing", capacity=8192, step_enc_capacity=2048)),
        ("_ensure_vib_monitor", lambda self: self._ensure_lazy_obj("_vib_monitor", "modules.vibration_shaper", "RealtimeVibrationMonitor", maxlen=512)),
        ("_pack_lqr_config_safe", lambda self, mode, flags, gain_scale, axis_kp_milli: _proto.lqr_config_payload(mode=mode, flags=flags, gain_scale=gain_scale, axis_kp_milli=axis_kp_milli)),
        ("_parse_lqr_diag_safe", lambda self, payload: _proto.parse_lqr_diag(payload)),
        ("request_lqr_diag", lambda self, *, silent=False: self._request_diag_cmd(CMD_LQR_DIAG, "Chưa kết nối COM: không thể đọc gói chẩn đoán LQR (0x31)", "Đã gửi yêu cầu chẩn đoán LQR (0x31 seq {})", "LQR", silent=silent)),
        ("_pack_vib_config_safe", lambda self, shaper_mode, flags, reserved, fn1_hz, zeta1, fn2_hz, zeta2: _proto.vib_config_payload(shaper_mode=shaper_mode, flags=flags, reserved=reserved, fn1_hz=fn1_hz, zeta1=zeta1, fn2_hz=fn2_hz, zeta2=zeta2)),
        ("_parse_vib_diag_safe", lambda self, payload: _proto.parse_vib_diag(payload)),
        ("request_vib_diag", lambda self, *, silent=False: self._request_diag_cmd(CMD_VIB_DIAG, "Chưa kết nối COM: không thể đọc chẩn đoán chống rung (0x33)", "Đã gửi yêu cầu chẩn đoán rung động (0x33 seq {})", "CHỐNG RUNG", silent=silent)),
        ("query_axis_scale", lambda self, *, silent=True: self._request_diag_cmd(CMD_AXIS_SCALE_QUERY, "", "Đã gửi yêu cầu đọc tỉ số bước trục (0x35 seq {})", "CẤU HÌNH", silent=silent, min_ver=515)),
        ("query_soft_limits", lambda self, *, silent=True: self._request_diag_cmd(CMD_SOFT_LIMITS_QUERY, "", "Đã gửi yêu cầu đọc giới hạn mềm MCU (0x37 seq {})", "CẤU HÌNH", silent=silent, min_ver=515)),
    ):
        fn.__name__ = meth
        setattr(cls, meth, fn)
    cls.flash_stm32_v503 = cls.flash_stm32_latest
_bind_app_delegates(RealtimeGonApp)
def _enable_dpi_awareness():
    if sys.platform == "win32":
        with suppress(Exception):
            import ctypes
            for fn, need_ok in ((lambda: ctypes.windll.user32.SetProcessDpiAwarenessContext(ctypes.c_void_p(-4)), True), (lambda: ctypes.windll.shcore.SetProcessDpiAwareness(2), False), (lambda: ctypes.windll.user32.SetProcessDPIAware(), False)):
                with suppress(Exception):
                    if (not need_ok) or fn(): return
def _get_taskbar_workarea(root):
    if sys.platform == "win32":
        with suppress(Exception):
            import ctypes, ctypes.wintypes as _wt
            rc = _wt.RECT()
            if ctypes.windll.user32.SystemParametersInfoW(0x0030, 0, ctypes.byref(rc), 0): return (int(rc.left), int(rc.top), max(800, int(rc.right - rc.left)), max(560, int(rc.bottom - rc.top)))
    return (0, 0, int(root.winfo_screenwidth()), max(560, int(root.winfo_screenheight()) - 48))
def main(argv=None):
    _enable_dpi_awareness()
    root = tk.Tk()
    dpi_scale, (wx, wy, avail_w, avail_h) = max(1.0, min(1.5, float(root.winfo_fpixels("1i")) / 96.0)), _get_taskbar_workarea(root)
    win_w, win_h = min(int(round(1340 * dpi_scale)), max(1020, avail_w - 16)), min(int(round(780 * dpi_scale)), max(620, avail_h - 32))
    root.geometry(f"{win_w}x{win_h}+{wx + max(0, (avail_w - win_w) // 2)}+{wy + max(0, (avail_h - win_h) // 2)}")
    RealtimeGonApp(root)
    root.update_idletasks()
    req_w, req_h = int(root.winfo_reqwidth()), int(root.winfo_reqheight())
    with suppress(Exception):
        root.minsize(min(req_w, max(900, avail_w - 24)), min(req_h, max(560, avail_h - 48)))
        if req_w >= avail_w - 24 or req_h >= avail_h - 48: root.state("zoomed")
    root.mainloop()
    return 0
if __name__ == "__main__": raise SystemExit(main(sys.argv[1:]))
