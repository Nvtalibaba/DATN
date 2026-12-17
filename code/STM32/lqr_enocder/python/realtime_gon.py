# -*- coding: utf-8 -*-
"""Giao diện điều khiển gọn theo mockup Book1.xlsx (Mục 21 & 21.3) cho Robot 6-DOF STM32H723.

Chạy độc lập:
    python -B realtime_gon.py

Tái sử dụng trực tiếp các module chuẩn trong ``modules/`` (protocol, thong_so_robot,
trajectory, manual, dh_thuan, dh_nghich, views) và giữ nguyên 100% ``realtime.py``.
"""

from __future__ import annotations

import csv
import math
import os
import queue
import re
import struct
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, ttk

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

from modules import protocol as _proto
from modules import thong_so_robot as _tsr
from modules import hmi_lqr_vib_panels as _hmi
from modules.thong_so_robot import (
    ALPHA_DO,
    GEAR_RATIOS,
    MOTOR_PULSES_PER_REV,
    Q_HOME_DO,
    Q_MAX_DO,
    Q_MIN_DO,
    SAFE_MOTOR_ACCEL_RPS2_45V,
    SAFE_MOTOR_RPS_45V,
    encoder_counts_per_degree,
    step_scales,
)

PING = _proto.PING
ARM = _proto.ARM
HOME = _proto.HOME
MOVE = _proto.MOVE
STOP = _proto.STOP
STATUS = _proto.STATUS
ACK = _proto.ACK
NACK = _proto.NACK
DIAGNOSTIC = getattr(_proto, "DIAGNOSTIC", 10)
ENABLE = _proto.ENABLE
APP_VERSION_QUERY = _proto.APP_VERSION_QUERY
APP_VERSION_REPLY = _proto.APP_VERSION_REPLY
PAUSE = getattr(_proto, "PAUSE", 15)
RESUME = getattr(_proto, "RESUME", 16)
CLEAR_HELD = getattr(_proto, "CLEAR_HELD", 17)
BRAKE = _proto.BRAKE
BYPASS = _proto.BYPASS
PVT = getattr(_proto, "PVT", 0x26)
PVT_BATCH = getattr(_proto, "PVT_BATCH", 0x29)
PVT_Q46 = getattr(_proto, "PVT_Q46", 0x2A)
PVT_SLOT_US = float(getattr(_proto, "PVT_SLOT_US", 2.5))
_MOTION_STREAM_KINDS = (MOVE, PVT, PVT_BATCH, PVT_Q46)
FEED_OVERRIDE = getattr(_proto, "FEED_OVERRIDE", 0x28)
GET_DISCONNECT_POSE = getattr(_proto, "GET_DISCONNECT_POSE", 0x2D)
CLEAR_DISCONNECT_POSE = getattr(_proto, "CLEAR_DISCONNECT_POSE", 0x2E)
DISCONNECT_POSE = getattr(_proto, "DISCONNECT_POSE", 0x95)
CMD_LQR_CONFIG = int(getattr(_proto, "CMD_LQR_CONFIG", 0x30))
CMD_LQR_DIAG = int(getattr(_proto, "CMD_LQR_DIAG", 0x31))
RESP_LQR_DIAG = int(getattr(_proto, "RESP_LQR_DIAG", 0xB1))
CMD_VIB_CONFIG = int(getattr(_proto, "CMD_VIB_CONFIG", 0x32))
CMD_VIB_DIAG = int(getattr(_proto, "CMD_VIB_DIAG", 0x33))
RESP_VIB_DIAG = int(getattr(_proto, "RESP_VIB_DIAG", 0xB3))
STATUS_FLAG_PAUSED = int(getattr(_proto, "STATUS_FLAG_PAUSED", 0x40))
STATUS_FLAG_PAUSING = int(getattr(_proto, "STATUS_FLAG_PAUSING", 0x80))

FIRMWARE_VERSION = _proto.FIRMWARE_VERSION
SUPPORTED_BAUDS = getattr(_proto, "SUPPORTED_BAUDS", (460800, 921600, 2000000))
DEFAULT_BAUD = int(getattr(_proto, "DEFAULT_BAUD", SUPPORTED_BAUDS[0]))
QUEUE_CAP = int(getattr(_proto, "QUEUE_CAP", 64))

HOME_ANGLE = tuple(float(x) for x in Q_HOME_DO)
DEFAULT_MOTOR_PPR = 4000
DEFAULT_SCALES = tuple(float(x) for x in step_scales(float(DEFAULT_MOTOR_PPR)))
DEFAULT_ENC_SCALES = tuple(float(x) for x in encoder_counts_per_degree())
DEFAULT_SAFE_V_RPS = (4.5, 11.7, 13.9, 11.9, 11.7, 1.5)
DEFAULT_SAFE_A_RPS2 = (6.0, 25.0, 30.0, 30.0, 29.0, 4.0)

PPR_CHOICES = ("400", "800", "1000", "1600", "3200", "4000", "6400")
K6_PPR_CHOICES = ("Theo chung", "400", "800", "1000", "1600", "3200", "4000", "6400")
PVT_PERIOD_CHOICES = (
    "Tự động (Auto)",
    "4 ms (250 Hz)",
    "5 ms (200 Hz)",
    "10 ms (100 Hz)",
    "20 ms (50 Hz)",
)
SHAPER_CHOICES = (
    "Tắt",
    "ZV (2 xung)",
    "ZVD (12.25 Hz)",
    "EI 5% (PA7 chuẩn)",
    "2-Mode ZVD (12.25/14.54)",
    "Biquad Notch",
    "ZVD (16.6 Hz)",
)
CORNER_BLEND_CHOICES = ("0.0 (Gốc)", "0.2", "0.5", "1.0")
COMPLIANCE_CHOICES = ("Tắt (0%)", "50%", "100%", "125%")
def _get_file_default_d6_mm() -> float:
    return float(getattr(_tsr, "get_file_default_d6_mm", lambda: float(_tsr.D_MM[5]))())


def _format_d6_mm(val: float) -> str:
    txt = f"{float(val):.4f}".rstrip("0").rstrip(".")
    return txt or "0"


def _get_dh_d6_choices() -> tuple[str]:
    d6_file = _get_file_default_d6_mm()
    return (f"Mặc định ({_format_d6_mm(d6_file)} mm)",)


DH_D6_CHOICES = _get_dh_d6_choices()

# Chuẩn màu công nghiệp ISA-101
CLR_BG_APP = "#f1f5f9"
CLR_BG_CARD = "#ffffff"
CLR_BG_HDR = "#f8fafc"
CLR_BORDER = "#cbd5e1"
CLR_TEXT = "#0f172a"
CLR_MUTED = "#475569"
CLR_SAFE_OFF = "#4b5563"
CLR_ACTIVE_ON = "#15803d"
CLR_BTN_NEUTRAL = "#334155"
CLR_ACCENT_BLUE = "#0369a1"
CLR_BADGE_OFF_BG = "#e2e8f0"
CLR_BADGE_OFF_FG = "#334155"
CLR_BADGE_ON_BG = "#dcfce7"
CLR_BADGE_ON_FG = "#166534"
CLR_ALM_BG = "#fee2e2"
CLR_ALM_FG = "#991b1b"
CLR_BYPASS_BG = "#b45309"

_SERIAL_MOD = None
_LIST_PORTS_MOD = None
_MEMORY_LAPTOP_DISCONNECT_POSE = None


def _get_serial_module():
    global _SERIAL_MOD
    if _SERIAL_MOD is None:
        import serial as _ser
        _SERIAL_MOD = _ser
    return _SERIAL_MOD


def _get_list_ports_module():
    global _LIST_PORTS_MOD
    if _LIST_PORTS_MOD is None:
        from serial.tools import list_ports as _lp
        _LIST_PORTS_MOD = _lp
    return _LIST_PORTS_MOD


def _parse_status_payload(payload: bytes) -> dict:
    parse_fn = getattr(_proto, "parse_status", None)
    if callable(parse_fn):
        return parse_fn(payload)
    if len(payload) >= 57:
        up_ms, flags, faults, e0, e1, e2, e3, e4, e5, c0, c1, c2, c3, c4, c5, q_word, ver = struct.unpack(
            "<IBB6i6iHB", payload[:57]
        )
    elif len(payload) >= 56:
        up_ms, flags, faults, e0, e1, e2, e3, e4, e5, c0, c1, c2, c3, c4, c5, q_word = struct.unpack(
            "<IBB6i6iH", payload[:56]
        )
        ver = 0
    else:
        raise ValueError(f"Gói STATUS không hợp lệ ({len(payload)} byte)")
    aux = (q_word >> 8) & 0xFF
    q_cnt = (q_word & 0x1F) if ver >= 10 else (q_word & 0xFF)
    drv_mask = (((q_word >> 5) & 0x07) | (aux & 0x38)) if ver >= 10 else ((aux & 0x3B) if ver else 0)
    brk = bool(q_word & 0x8000) if ver >= 9 else bool(flags & 0x01)
    byp = bool(q_word & 0x4000) if ver >= 10 else None
    return {
        "uptime_ms": int(up_ms),
        "firmware_version": int(ver),
        "flags": int(flags),
        "commanded": (int(c0), int(c1), int(c2), int(c3), int(c4), int(c5)),
        "encoder": (int(e0), int(e1), int(e2), int(e3), int(e4), int(e5)),
        "queued": int(q_cnt),
        "faults": int(faults),
        "driver_mask": int(drv_mask),
        "on_enabled": bool(flags & 0x01),
        "homed": bool(flags & 0x02),
        "moving": bool(flags & 0x08),
        "commissioning_locked": bool(flags & 0x10),
        "brake_released": brk,
        "alarm_bypassed": byp,
        "estop_tripped": bool(faults & 0x40),
    }


def _parse_disconnect_pose_payload(payload: bytes, scales=DEFAULT_SCALES, enc_origin=HOME_ANGLE) -> dict | None:
    parse_fn = getattr(_proto, "decode_disconnect_pose_payload", None) or getattr(_proto, "parse_disconnect_pose", None)
    if callable(parse_fn):
        res = None
        try:
            res = parse_fn(payload, scales=scales, origin_deg=enc_origin)
        except TypeError:
            try:
                res = parse_fn(payload, scales=scales)
            except (TypeError, ValueError):
                res = None
        except ValueError:
            res = None
        if isinstance(res, dict):
            if not res.get("valid", True):
                return None
            raw_s = res.get("steps") if res.get("steps") is not None else (res.get("step_raw") or res.get("commanded") or (0,) * 6)
            raw_e = res.get("enc") if res.get("enc") is not None else (res.get("enc_raw") or res.get("encoder") or (0,) * 6)
            step_raw = tuple(int(x) for x in raw_s)
            enc_raw = tuple(int(x) for x in raw_e)
            step_deg = res.get("step_deg")
            if step_deg is None:
                step_deg = tuple(float(step_raw[i]) / float(scales[i]) for i in range(6))
            else:
                step_deg = tuple(float(x) for x in step_deg)
            enc_deg = res.get("enc_deg")
            if enc_deg is None:
                enc_deg = tuple(float(enc_origin[i]) + float(enc_raw[i]) / DEFAULT_ENC_SCALES[i] for i in range(6))
            else:
                enc_deg = tuple(float(x) for x in enc_deg)
            return {
                "valid": True,
                "steps": step_raw,
                "enc": enc_raw,
                "step_raw": step_raw,
                "enc_raw": enc_raw,
                "step_deg": step_deg,
                "enc_deg": enc_deg,
            }
    raw = bytes(payload or b"")
    if len(raw) == 49:
        valid_b, *vals = struct.unpack("<B6i6i", raw)
        if not valid_b:
            return None
        step_raw = tuple(int(x) for x in vals[:6])
        enc_raw = tuple(int(x) for x in vals[6:12])
    elif len(raw) == 53:
        _ts, valid_b, *vals = struct.unpack("<IB6i6i", raw)
        if not valid_b:
            return None
        step_raw = tuple(int(x) for x in vals[:6])
        enc_raw = tuple(int(x) for x in vals[6:12])
    elif len(raw) == 48:
        vals = struct.unpack("<6i6i", raw)
        step_raw = tuple(int(x) for x in vals[:6])
        enc_raw = tuple(int(x) for x in vals[6:12])
    elif len(raw) >= 50:
        valid_b = raw[0]
        if not valid_b:
            return None
        vals = struct.unpack("<6i6i", raw[1:49])
        step_raw = tuple(int(x) for x in vals[:6])
        enc_raw = tuple(int(x) for x in vals[6:12])
    else:
        return None
    step_deg = tuple(float(step_raw[i]) / float(scales[i]) for i in range(6))
    enc_deg = tuple(float(enc_origin[i]) + float(enc_raw[i]) / DEFAULT_ENC_SCALES[i] for i in range(6))
    return {
        "valid": True,
        "step_raw": step_raw,
        "enc_raw": enc_raw,
        "step_deg": step_deg,
        "enc_deg": enc_deg,
    }


def _decode_nack_text(payload: bytes) -> str:
    fn = getattr(_proto, "decode_nack_reason", None)
    if callable(fn):
        try:
            return str(fn(payload))
        except Exception:
            pass
    if not payload:
        return "NACK"
    return f"Mã NACK ({int(payload[0])})"


_FK_CA = tuple(
    0.0
    if (float(a) % 360.0) in (90.0, 270.0)
    else (1.0 if (float(a) % 360.0) == 0.0 else (-1.0 if (float(a) % 360.0) == 180.0 else math.cos(math.radians(float(a)))))
    for a in ALPHA_DO
)
_FK_SA = tuple(
    0.0
    if (float(a) % 360.0) in (0.0, 180.0)
    else (1.0 if (float(a) % 360.0) == 90.0 else (-1.0 if (float(a) % 360.0) == 270.0 else math.sin(math.radians(float(a)))))
    for a in ALPHA_DO
)
GOC_ROW_KEYS = ("K1", "K2", "K3", "K4", "K5", "K6", "R", "P", "Y", "x", "y", "z")


def _compute_fk_xyz_rpy_deg(
    q_deg,
    *,
    d6_override_mm: float | None = None,
    prev_rpy_deg: tuple[float, float, float] | None = None,
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Tính động học thuận 6-DOF thuần Python (< 5 µs, 0 phụ thuộc NumPy) -> ((X, Y, Z) mm, (R, P, Y) độ)."""
    a_mm = _tsr.A_MM
    d_mm = _tsr.D_MM
    r00, r01, r02, p0 = 1.0, 0.0, 0.0, 0.0
    r10, r11, r12, p1 = 0.0, 1.0, 0.0, 0.0
    r20, r21, r22, p2 = 0.0, 0.0, 1.0, 0.0
    for idx in range(6):
        qi = math.radians(float(q_deg[idx]))
        ca, sa = _FK_CA[idx], _FK_SA[idx]
        a = float(a_mm[idx])
        d = float(d6_override_mm) if (idx == 5 and d6_override_mm is not None) else float(d_mm[idx])
        c = math.cos(qi)
        s = math.sin(qi)
        n00 = r00 * c + r01 * s
        n10 = r10 * c + r11 * s
        n20 = r20 * c + r21 * s
        a10 = -s * ca
        a11 = c * ca
        n01 = r00 * a10 + r01 * a11 + r02 * sa
        n11 = r10 * a10 + r11 * a11 + r12 * sa
        n21 = r20 * a10 + r21 * a11 + r22 * sa
        a20 = s * sa
        a21 = -c * sa
        n02 = r00 * a20 + r01 * a21 + r02 * ca
        n12 = r10 * a20 + r11 * a21 + r12 * ca
        n22 = r20 * a20 + r21 * a21 + r22 * ca
        a30 = a * c
        a31 = a * s
        np0 = r00 * a30 + r01 * a31 + r02 * d + p0
        np1 = r10 * a30 + r11 * a31 + r12 * d + p1
        np2 = r20 * a30 + r21 * a31 + r22 * d + p2
        r00, r01, r02, p0 = n00, n01, n02, np0
        r10, r11, r12, p1 = n10, n11, n12, np1
        r20, r21, r22, p2 = n20, n21, n22, np2

    sy = -r20
    cy = math.hypot(r00, r10)
    rz = 0.0 if cy < 1e-13 else math.atan2(r10, r00)
    if cy < 1e-6:
        delta_s = math.atan2(r01 if sy >= 0.0 else -r01, r11)
        rx = (rz + delta_s) if sy >= 0.0 else (delta_s - rz)
    else:
        rx = math.atan2(r21, r22)
    ry = math.atan2(sy, cy)
    r_deg, p_deg, y_deg = math.degrees(rx), math.degrees(ry), math.degrees(rz)
    if abs(r_deg + 180.0) < 1e-9:
        r_deg = 180.0
    if abs(y_deg + 180.0) < 1e-9:
        y_deg = 180.0
    if prev_rpy_deg is not None and len(prev_rpy_deg) == 3:
        pr0, pp0, py0 = float(prev_rpy_deg[0]), float(prev_rpy_deg[1]), float(prev_rpy_deg[2])
        p_alt = (180.0 - p_deg) if p_deg >= 0.0 else (-180.0 - p_deg)
        c1 = (
            r_deg + 360.0 * round((pr0 - r_deg) / 360.0),
            p_deg + 360.0 * round((pp0 - p_deg) / 360.0),
            y_deg + 360.0 * round((py0 - y_deg) / 360.0),
        )
        c2_raw = (r_deg + 180.0, p_alt, y_deg + 180.0)
        c2 = (
            c2_raw[0] + 360.0 * round((pr0 - c2_raw[0]) / 360.0),
            c2_raw[1] + 360.0 * round((pp0 - c2_raw[1]) / 360.0),
            c2_raw[2] + 360.0 * round((py0 - c2_raw[2]) / 360.0),
        )
        d1 = (c1[0] - pr0) ** 2 + (c1[1] - pp0) ** 2 + (c1[2] - py0) ** 2
        d2 = (c2[0] - pr0) ** 2 + (c2[1] - pp0) ** 2 + (c2[2] - py0) ** 2
        rpy_out = c1 if d1 <= d2 else c2
    else:
        rpy_out = (r_deg, p_deg, y_deg)
    return (p0, p1, p2), rpy_out


def _feed_decoder_safe(decoder, chunk: bytes):
    """Giải mã khung nhị phân CRC16, hỗ trợ cả gói mở rộng 0x95 (DISCONNECT_POSE)."""
    frames = list(decoder.feed(chunk))
    return frames


class CompactSerialLink:
    """Kênh truyền UART nhị phân CRC16/CCITT-FALSE (0x29B1) không nghẽn giao diện."""

    def __init__(self, events: queue.Queue, serial_factory=None):
        self.events = events
        self._serial_factory = serial_factory
        self.port = None
        self.lock = threading.RLock()
        self.seq = 0
        self.running = False
        self.active_baud = DEFAULT_BAUD
        self._decoder = _proto.Decoder()
        self._reader_thread = None
        self._stream_lock = threading.RLock()
        self._stream_segments = None
        self._stream_cmd_kind = MOVE
        self._stream_idx = 0
        self._unacked_move_seqs = set()
        self._stream_unacked_counts: dict[int, int] = {}
        self._stream_paused = False
        self._stream_completed_bg = False
        self.last_rx_ts = 0.0
        self.last_ping_tx_ts = 0.0
        self._mcu_queued_bg = 0
        self._bg_heartbeat_interval_s = 0.060

    @property
    def is_open(self) -> bool:
        p = self.port
        return bool(p is not None and getattr(p, "is_open", False))

    def open(self, port_name: str, baud: int) -> int:
        self.close()
        factory = self._serial_factory
        if factory is None:
            ser_mod = _get_serial_module()
            ser_cls = ser_mod.Serial
            if getattr(ser_cls, "__module__", "").startswith("serial"):
                p = ser_cls(None, int(baud), timeout=0.015, write_timeout=0.08, rtscts=False, dsrdtr=False)
                p.port = str(port_name)
                try:
                    p.dtr = False
                    p.rts = False
                except Exception:
                    pass
                p.open()
            else:
                p = ser_cls(port=str(port_name), baudrate=int(baud), timeout=0.015, write_timeout=0.08)
        else:
            try:
                p = factory(port=str(port_name), baudrate=int(baud), timeout=0.015, write_timeout=0.08)
            except TypeError:
                p = factory(str(port_name), int(baud))
        with self.lock:
            self.port = p
            self.active_baud = int(baud)
            self.running = True
            self._decoder.reconnect_reset()
            self.last_rx_ts = 0.0
            self.last_ping_tx_ts = 0.0
            self._mcu_queued_bg = 0
        self.cancel_stream()
        th = threading.Thread(target=self._reader_loop, args=(p,), daemon=True)
        self._reader_thread = th
        th.start()
        ver_seq = self.send(APP_VERSION_QUERY, b"")
        self.send(PING, b"")
        return ver_seq if ver_seq is not None else 0

    def close(self) -> None:
        self.cancel_stream()
        with self.lock:
            self.running = False
            p = self.port
            self.port = None
            self.last_rx_ts = 0.0
            self.last_ping_tx_ts = 0.0
            self._mcu_queued_bg = 0
        if p is not None:
            try:
                p.close()
            except Exception:
                pass

    def send(self, kind: int, payload: bytes = b""):
        """Chỉ gửi khung UART khi cổng COM thực sự đang mở; tuyệt đối không phát UART khi offline."""
        with self.lock:
            p = self.port
            if not self.running or p is None or not getattr(p, "is_open", False):
                return None
            self.seq = (self.seq + 1) & 0xFF
            seq_now = self.seq
            raw = _proto.frame(int(kind), seq_now, bytes(payload))
            p.write(raw)
            if int(kind) == PING:
                self.last_ping_tx_ts = time.monotonic()
            return seq_now

    def start_move_stream(self, segments, *, cmd_kind: int = MOVE) -> None:
        with self._stream_lock:
            self._stream_segments = list(segments) if segments else None
            self._stream_cmd_kind = int(cmd_kind)
            self._stream_idx = 0
            self._unacked_move_seqs.clear()
            self._stream_unacked_counts.clear()
            self._stream_paused = False
            self._stream_completed_bg = False

    def cancel_stream(self) -> None:
        with self._stream_lock:
            self._stream_segments = None
            self._stream_cmd_kind = MOVE
            self._stream_idx = 0
            self._unacked_move_seqs.clear()
            self._stream_unacked_counts.clear()
            self._stream_paused = False
            self._stream_completed_bg = False

    def consume_bg_stream_done(self) -> bool:
        with self._stream_lock:
            if self._stream_completed_bg:
                self._stream_completed_bg = False
                return True
            return False

    def set_paused(self, paused: bool) -> None:
        with self._stream_lock:
            self._stream_paused = bool(paused)

    def remaining_cushion_ms(self, feed_pct: float = 100.0) -> float:
        with self._stream_lock:
            segs = self._stream_segments
            if not segs:
                return 0.0
            n_in_flight = sum(self._stream_unacked_counts.values()) if self._stream_unacked_counts else len(self._unacked_move_seqs)
            start_i = max(0, self._stream_idx - n_in_flight)
            end_i = min(len(segs), self._stream_idx)
            unit_us = PVT_SLOT_US if self._stream_cmd_kind in (PVT, PVT_BATCH, PVT_Q46) else 1.0
            us_sum = sum(float(segs[k][0]) * unit_us for k in range(start_i, end_i))
        scale = max(0.10, float(feed_pct) / 100.0)
        return (us_sum * 0.001) / scale

    def on_move_ack(self, seq: int, accepted: bool) -> bool:
        with self._stream_lock:
            self._unacked_move_seqs.discard(int(seq))
            self._stream_unacked_counts.pop(int(seq), None)
            if not accepted:
                self._stream_segments = None
                self._stream_cmd_kind = MOVE
                self._stream_idx = 0
                self._unacked_move_seqs.clear()
                self._stream_unacked_counts.clear()
                self._stream_paused = False
                return False
            if self._stream_paused:
                return False
            done = (
                self._stream_segments is not None
                and self._stream_idx >= len(self._stream_segments)
                and not self._unacked_move_seqs
            )
            if done:
                self._stream_segments = None
            return done

    def pump_move_stream(self, mcu_queued: int) -> int:
        if not self.is_open:
            self.cancel_stream()
            return 0
        sent_cnt = 0
        with self._stream_lock:
            if self._stream_paused:
                return 0
            segs = self._stream_segments
            if not segs:
                return 0
            rem = len(segs) - self._stream_idx
            if rem <= 0:
                return 0
            in_flight_slots = sum(self._stream_unacked_counts.values()) if self._stream_unacked_counts else len(self._unacked_move_seqs)
            pacing_fn = getattr(_proto, "compute_lookahead_queue_pacing_batch", None)
            if callable(pacing_fn):
                n_send = pacing_fn(
                    int(mcu_queued),
                    int(in_flight_slots),
                    rem,
                    queue_cap=min(QUEUE_CAP, 32),
                    low_watermark=6,
                    high_watermark=16,
                    max_batch=8,
                )
            else:
                free_slots = max(0, 16 - int(mcu_queued) - int(in_flight_slots))
                n_send = min(rem, 6, free_slots)
            n_send = int(n_send)
            if n_send <= 0:
                return 0
            cmd_k = int(self._stream_cmd_kind)
            if cmd_k == MOVE:
                for _ in range(n_send):
                    dt_us, dp = segs[self._stream_idx]
                    pl = struct.pack("<I6i", int(dt_us), *(int(x) for x in dp))
                    sq = self.send(MOVE, pl)
                    if sq is None:
                        break
                    self._unacked_move_seqs.add(int(sq))
                    self._stream_unacked_counts[int(sq)] = 1
                    self._stream_idx += 1
                    sent_cnt += 1
            elif cmd_k == PVT_BATCH:
                left = n_send
                pack_batch_fn = getattr(_proto, "pack_pvt_batch_frames", None)
                pack_single_fn = getattr(_proto, "pack_pvt_frames_batch", None)
                while left > 0 and self._stream_idx < len(segs):
                    k_grp = min(3, left, len(segs) - self._stream_idx)
                    grp = segs[self._stream_idx : self._stream_idx + k_grp]
                    frames_out = None
                    counts_out = None
                    if callable(pack_batch_fn):
                        try:
                            frames_out, counts_out = pack_batch_fn(grp, start_seq=0, max_per_frame=3, as_bytes=False, return_counts=True)
                        except ValueError:
                            frames_out = None
                    if not frames_out and callable(pack_single_fn):
                        frames_out = pack_single_fn(grp, start_seq=0, as_bytes=False)
                        counts_out = [1] * len(frames_out)
                    if not frames_out:
                        break
                    sent_ok = True
                    for fr, cnt_i in zip(frames_out, counts_out):
                        sq = self.send(int(fr[2]), bytes(fr[6:-2]))
                        if sq is None:
                            sent_ok = False
                            break
                        self._unacked_move_seqs.add(int(sq))
                        self._stream_unacked_counts[int(sq)] = int(cnt_i)
                        self._stream_idx += int(cnt_i)
                        left -= int(cnt_i)
                        sent_cnt += int(cnt_i)
                    if not sent_ok:
                        break
            else:
                pack_fn = getattr(_proto, "pack_pvt_q46_frames", None) if cmd_k == PVT_Q46 else getattr(_proto, "pack_pvt_frames_batch", None)
                if not callable(pack_fn):
                    pack_fn = getattr(_proto, "pack_pvt_frames_batch", None)
                if callable(pack_fn):
                    chunk_segs = segs[self._stream_idx : self._stream_idx + n_send]
                    frames_out = pack_fn(chunk_segs, start_seq=0, as_bytes=False)
                    for fr in frames_out:
                        sq = self.send(int(fr[2]), bytes(fr[6:-2]))
                        if sq is None:
                            break
                        self._unacked_move_seqs.add(int(sq))
                        self._stream_unacked_counts[int(sq)] = 1
                        self._stream_idx += 1
                        sent_cnt += 1
        return sent_cnt

    def _extract_custom_0x95_and_feed(self, chunk: bytes, now_s: float) -> list[tuple[int, int, bytes]]:
        """Giải mã khung nhị phân, kể cả khung DISCONNECT_POSE (0x95) nếu protocol cũ chưa mở whitelist."""
        out = []
        # Thử giải mã trực tiếp bằng Decoder chuẩn trước
        if hasattr(_proto, "DISCONNECT_POSE") or (b"\xa5\x5a\x95" not in chunk):
            return list(self._decoder.feed(chunk))
        # Nếu chunk chứa khung 0x95 nhưng protocol.Decoder chưa đăng ký 0x95, tách khung 0x95 hợp lệ CRC16
        from binascii import crc_hqx
        buf = bytearray(chunk)
        idx = 0
        passthrough = bytearray()
        n = len(buf)
        while idx < n:
            if idx + 8 <= n and buf[idx] == 0xA5 and buf[idx + 1] == 0x5A and buf[idx + 2] == DISCONNECT_POSE:
                sz = buf[idx + 4] | (buf[idx + 5] << 8)
                tot = 8 + sz
                if sz <= 128 and idx + tot <= n:
                    calc_crc = crc_hqx(memoryview(buf)[idx + 2 : idx + 6 + sz], 0xFFFF)
                    wire_crc = buf[idx + 6 + sz] | (buf[idx + 7 + sz] << 8)
                    if calc_crc == wire_crc:
                        if passthrough:
                            out.extend(self._decoder.feed(bytes(passthrough)))
                            passthrough.clear()
                        out.append((DISCONNECT_POSE, int(buf[idx + 3]), bytes(buf[idx + 6 : idx + 6 + sz])))
                        idx += tot
                        continue
            passthrough.append(buf[idx])
            idx += 1
        if passthrough:
            out.extend(self._decoder.feed(bytes(passthrough)))
        return out

    def _reader_loop(self, port_obj) -> None:
        ev_put = self.events.put
        hb_interval = float(getattr(self, "_bg_heartbeat_interval_s", 0.060))
        while self.running and self.port is port_obj:
            try:
                now_s = time.monotonic()
                if (now_s - self.last_ping_tx_ts) >= hb_interval:
                    self.last_ping_tx_ts = now_s
                    self.send(PING, b"")

                waiting = getattr(port_obj, "in_waiting", 0) or 0
                chunk = port_obj.read(max(64, int(waiting)))
                now_s = time.monotonic()
                if chunk:
                    decoded = self._extract_custom_0x95_and_feed(chunk, now_s)
                    if decoded:
                        self.last_rx_ts = now_s
                    for kind, seq, pl in decoded:
                        k_int = int(kind)
                        s_int = int(seq)
                        if k_int == STATUS and len(pl) >= 57:
                            self._mcu_queued_bg = int(pl[54] & 0x1F)
                            if self._stream_segments is not None and not self._stream_paused:
                                self.pump_move_stream(self._mcu_queued_bg)
                        elif k_int == ACK:
                            is_stream_ack = False
                            with self._stream_lock:
                                is_stream_ack = s_int in self._unacked_move_seqs
                            if is_stream_ack:
                                done_bg = self.on_move_ack(s_int, True)
                                if done_bg:
                                    with self._stream_lock:
                                        self._stream_completed_bg = True
                                elif self._stream_segments is not None and not self._stream_paused:
                                    self.pump_move_stream(self._mcu_queued_bg)
                        ev_put(("packet", k_int, s_int, pl, now_s))
                else:
                    if (now_s - self.last_ping_tx_ts) >= hb_interval:
                        self.last_ping_tx_ts = now_s
                        self.send(PING, b"")
                    time.sleep(0.004)
            except Exception as exc:
                if self.running and self.port is port_obj:
                    ev_put(("disconnect", str(exc)))
                break


class RealtimeGonApp:
    """Ứng dụng giao diện gọn 8 khung đóng/mở linh hoạt theo mockup Book1.xlsx (Mục 21 & 21.3)."""

    PRESET_DEFINITIONS = (
        ("MẶC ĐỊNH", "btn_preset_default", "SAFE_DEFAULT", True),
        ("AN TOÀN", "btn_preset_safe", (25.0, 2.85), False),
        ("TIÊU CHUẨN", "btn_preset_standard", (50.0, 5.0), False),
        ("NHANH", "btn_preset_fast", (50.0, 10.0), False),
        ("CAO NHẤT", "btn_preset_max", (125.0, 50.0), False),
        ("TRẦN NEMA 23", "btn_preset_nema23", "NEMA23_45V", False),
    )

    def __init__(self, root: tk.Tk, *, serial_factory=None, auto_scan: bool = True):
        self.root = root
        self._auto_scan = bool(auto_scan)
        self._wrote_temp_disconnect_pose = False
        self._temp_telemetry_csv_created: str | None = None
        self.root.title("Điều Khiển Robot 6-DOF STM32H723 — Deep-LQR V6 Encoder & Chống Rung PA7")
        self.root.configure(bg=CLR_BG_APP)
        self.root.minsize(1020, 620)

        self.events: queue.Queue = queue.Queue()
        self.link = CompactSerialLink(self.events, serial_factory=serial_factory)

        # Trạng thái kết nối & an toàn phần cứng (fail-safe PB14 mặc định KHÓA)
        self.connected = False
        self.on = False
        self.brake_released = False
        self.driver_states = [False] * 6
        self.alarm_states = [False] * 6
        self.bypass_warnings = False
        self.homed = False
        self.running = False
        self.paused = False
        self.pausing = False
        self.firmware_moving = False
        self.commissioning_locked = False
        self.queue_estimate = 0
        self.faults = 0
        self.firmware_version = None
        self.app_version = None
        self.last_diagnostic = None

        self.scales = DEFAULT_SCALES
        self.commanded = tuple(int(round(HOME_ANGLE[i] * self.scales[i])) for i in range(6))
        self._last_enc_raw = (0, 0, 0, 0, 0, 0)
        self.last_target = None
        self.last_actual = None
        self._last_known_pose_deg = None
        self._encoder_origin_deg = HOME_ANGLE
        self._theta_dirty = False
        self.jog_step_deg = 5.0
        self._active_motion_mode = "idle"  # "idle" | "manual" | "trajectory" | "home"

        # Đồng bộ góc vào CHẠY TAY (Mục 21.3 Q11): mặc định STEP
        self.theta_sync_source = "STEP"
        self.theta_sync_source_var = tk.StringVar(master=root, value="STEP")

        # Lưu trữ 2 bảng góc khi mất kết nối (Mục 21.3 Q10)
        self.laptop_disconnect_pose: dict | None = None
        self.stm32_disconnect_pose: dict | None = None
        self._awaiting_reconnect_pose_dialog = False
        self.disconnect_pose_dialog: tk.Toplevel | None = None
        self.disconnect_pose_buttons: dict[str, tk.Widget] = {}

        # Theo dõi gói lệnh chờ ACK
        self.pending = {}
        self.on_pending_seq = None
        self.on_pending = None
        self.brake_pending = None
        self.driver_pending = None
        self.bypass_pending = None
        self.set_home_seq = None
        self._pending_home_steps = None
        self._pending_home_angles = None
        self._pending_home_is_origin = False
        self.arm_seq = None
        self._pending_motion_segments = None
        self._pending_motion_cmd_kind = MOVE
        self._last_computed_use_pvt = None
        self.pause_seq = None
        self.resume_seq = None
        self.clear_held_seq = None
        self._pause_latched_until = 0.0
        self._pause_cleared_until = 0.0
        self._planned_home_from_steps = None

        self.last_status_ts = 0.0
        self.last_ping_ack_ts = 0.0
        self._last_ping_tx_ts = 0.0
        self._link_watchdog_timeout_s = 1.5

        # Dữ liệu quỹ đạo & Telemetry CSV trong RAM
        self.excel_path = None
        self.raw_d2 = None
        self.checked_points = None
        self.points = None
        self.segments = None
        self.pvt_segments = None
        self.durations = None
        self.trajectory_info = None
        self.telemetry_rows: list[tuple] = []
        self.telemetry_csv_path: str | None = None
        self._live_chart_history: list[tuple] = []
        self._live_chart_t0: float | None = None
        self._charts_win: tk.Toplevel | None = None
        self._charts_state: dict | None = None
        self.last_note = ""

        # Biến Tk cơ bản
        self.conn_status_var = tk.StringVar(master=root, value="CHƯA")
        self.port_var = tk.StringVar(master=root, value="")
        self.baud_var = tk.StringVar(master=root, value=str(DEFAULT_BAUD))
        self.step_mm_var = tk.StringVar(master=root, value="2")
        self.manual_time_var = tk.BooleanVar(master=root, value=False)
        self.seg_times_var = tk.StringVar(master=root, value="")

        # Biến Tk cho CẤU HÌNH NÂNG CAO (Mục 21.3 Q12)
        self.motor_ppr_var = tk.StringVar(master=root, value="4000")
        self.k6_ppr_var = tk.StringVar(master=root, value="Theo chung")
        self.brush_lag_var = tk.StringVar(master=root, value="0.0")
        self.use_pvt_var = tk.BooleanVar(master=root, value=True)
        self.use_adaptive_pvt_var = tk.BooleanVar(master=root, value=True)
        self.use_host_q46_var = tk.BooleanVar(master=root, value=True)
        self.pvt_dt_var = tk.StringVar(master=root, value="Tự động (Auto)")
        self.use_zvd_var = tk.BooleanVar(master=root, value=False)
        self.shaper_mode_var = tk.StringVar(master=root, value="Tắt")
        self.corner_blend_var = tk.StringVar(master=root, value="0.0 (Gốc)")
        self.compliance_ff_var = tk.StringVar(master=root, value="Tắt (0%)")
        self._dh_d6_choices = _get_dh_d6_choices()
        self._default_dh_label = self._dh_d6_choices[0]
        self._last_valid_dh_profile = self._default_dh_label
        self.dh_profile_var = tk.StringVar(master=root, value=self._default_dh_label)
        self._d6_edit_unlocked = False
        self.base_pad_mm_var = tk.StringVar(master=root, value="0.0")
        self._last_valid_base_pad_mm = 0.0
        self.use_toppra_var = tk.BooleanVar(master=root, value=False)
        self.telemetry_csv_var = tk.BooleanVar(master=root, value=False)

        # Biến Tk cho thanh Feed % & dòng trạng thái H723 / Đệm MCU (Mục 21.3)
        self.feed_override_var = tk.IntVar(master=root, value=100)
        self.feed_pct_label_var = tk.StringVar(master=root, value="100%")
        self.tracking_rms_var = tk.StringVar(master=root, value="Δq RMS: — / Max: —")
        self.mcu_cushion_var = tk.StringVar(master=root, value="Đệm MCU: 0 ms")
        self.hw_status_var = tk.StringVar(
            master=root,
            value=(
                f"H723 @ 550MHz | DMA fill: 0.0 µs | ISR CPU: 0.0% | UART: {DEFAULT_BAUD} bps | "
                "--°C | 3.30V | CORDIC·FMAC·MDMA·IOComp | Q46"
            ),
        )

        # Biến Tk cho bước nhảy góc K1..K6 (-/+), Jog TCP/Bút trong CHẠY TAY & bảng GÓC (Mục 21.4)
        self.jog_step_deg_var = tk.StringVar(master=root, value="5.0")
        self.joint_jog_step_deg_var = self.jog_step_deg_var
        self.cart_jog_step_mm_var = tk.StringVar(master=root, value="2.0")
        self.cart_jog_step_deg_var = tk.StringVar(master=root, value="2.0")
        self.cart_jog_buttons: dict[str, tk.Widget] = {}
        self.goc_step_vars: dict[str, tk.StringVar] = {
            k: tk.StringVar(master=root, value="0.00 mm" if k in ("x", "y", "z") else "0.00°")
            for k in GOC_ROW_KEYS
        }
        self.goc_enc_vars: dict[str, tk.StringVar] = {
            k: tk.StringVar(master=root, value="0.00 mm" if k in ("x", "y", "z") else "0.00°")
            for k in GOC_ROW_KEYS
        }
        self.lbl_goc_step: dict[str, tk.Widget] = {}
        self.lbl_goc_enc: dict[str, tk.Widget] = {}
        self.last_step_xyz_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.last_enc_xyz_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.last_step_rpy: tuple[float, float, float] = (180.0, 0.0, 0.0)
        self.last_enc_rpy: tuple[float, float, float] = (180.0, 0.0, 0.0)

        # Quản lý ẩn/hiện tất cả các khung (Mục 21.3 Q2 & Mục 21.4 9 khung)
        self.collapsible_frames: dict[str, dict] = {}
        self.section_toggle_buttons: dict[str, tk.Button] = {}
        self.section_bodies: dict[str, ttk.Frame] = {}
        self.section_open_vars: dict[str, tk.BooleanVar] = {}

        # Trạng thái & biến Tk cho LQR Encoder (0x30/0x31/0xB1), Chống rung PA7 (0x32/0x33/0xB3), Ghép chữ & KPI
        self._lqr_vib_ring = None
        self._vib_monitor = None
        self._last_lqr_diag: dict | None = None
        self._last_vib_diag: dict | None = None
        self._last_lqr_comparison: dict | None = None
        self._last_resonance_check: dict | None = None
        self._last_diag_poll_ts: float = 0.0
        self._lqr_cfg_pending_seq: int | None = None
        self._vib_cfg_pending_seq: int | None = None
        self._log_expanded: bool = False

        self.hdr_lqr_pill_var = tk.StringVar(master=root, value="LQR: Mode 4 (PA7)")
        self.hdr_wcet_pill_var = tk.StringVar(master=root, value="WCET: — µs")
        self.hdr_vib_pill_var = tk.StringVar(master=root, value="PA7: EI 5% · 12.25/14.54 Hz")

        self.quick_compose_text_var = tk.StringVar(master=root, value="VIỆT NAM")
        self.test_sample_file_var = tk.StringVar(master=root, value="")

        self.lqr_mode_label_var = tk.StringVar(master=root, value=_hmi.LQR_MODE_CHOICES[4])
        self.lqr_gain_scale_var = tk.StringVar(master=root, value="1.00")
        self.lqr_flag_vars = {
            "mlp": tk.BooleanVar(master=root, value=True),
            "torsion": tk.BooleanVar(master=root, value=True),
            "backlash": tk.BooleanVar(master=root, value=True),
            "preview": tk.BooleanVar(master=root, value=True),
            "enc_fb": tk.BooleanVar(master=root, value=True),
            "notch": tk.BooleanVar(master=root, value=True),
            "zvd": tk.BooleanVar(master=root, value=True),
            "res_guard": tk.BooleanVar(master=root, value=True),
        }
        self.lqr_kp_vars = [tk.StringVar(master=root, value="1.00") for _ in range(6)]
        self.lqr_autopoll_var = tk.BooleanVar(master=root, value=True)
        self.lqr_diag_mode_var = tk.StringVar(master=root, value="MCU Mode: Chưa kết nối")
        self.lqr_diag_wcet_var = tk.StringVar(master=root, value="WCET: — / 1000 µs")
        self.lqr_diag_ticks_var = tk.StringVar(master=root, value="Ticks 1 kHz: 0")
        self.lqr_weights_status_var = tk.StringVar(master=root, value="Trọng số .npz: Đang kiểm...")
        self.lqr_enc_rms_var = tk.StringVar(master=root, value="RMSE Enc: —°")
        self.lqr_diag_vars = {
            k: [tk.StringVar(master=root, value="—") for _ in range(6)]
            for k in ("tau", "d_hat", "enc_err", "w_trim", "vib_rms")
        }

        self.vib_mode_label_var = tk.StringVar(master=root, value=_hmi.VIB_MODE_CHOICES[3])
        self.vib_flag_vars = {
            "notch": tk.BooleanVar(master=root, value=True),
            "shaper": tk.BooleanVar(master=root, value=True),
            "res_guard": tk.BooleanVar(master=root, value=True),
            "adaptive": tk.BooleanVar(master=root, value=False),
        }
        self.vib_fn1_var = tk.StringVar(master=root, value=f"{_hmi.PA7_FN1_HZ:.3f}")
        self.vib_zeta1_var = tk.StringVar(master=root, value=f"{_hmi.PA7_ZETA1:.3f}")
        self.vib_fn2_var = tk.StringVar(master=root, value=f"{_hmi.PA7_FN2_HZ:.3f}")
        self.vib_zeta2_var = tk.StringVar(master=root, value=f"{_hmi.PA7_ZETA2:.3f}")
        self.vib_notch_q_var = tk.StringVar(master=root, value=f"{_hmi.PA7_NOTCH_Q:.1f}")
        self.vib_diag_mode_var = tk.StringVar(master=root, value="Shaper MCU: —")
        self.vib_resguard_scale_var = tk.StringVar(master=root, value="ResGuard: 100%")
        self.vib_dom_peak_var = tk.StringVar(master=root, value="Đỉnh FFT: — Hz")
        self.vib_diag_vars = {
            k: [tk.StringVar(master=root, value="—") for _ in range(6)]
            for k in ("rms", "peak_hz", "state")
        }
        self.res_warning_badge_var = tk.StringVar(master=root, value="Campbell: Chưa phân tích")

        self.analysis_kpi_vars = {
            "traj_summary": tk.StringVar(master=root, value="Chưa nạp quỹ đạo"),
            "phase_summary": tk.StringVar(master=root, value="d1=— · d2=— · d3=—"),
            "res_summary": tk.StringVar(master=root, value="Chưa phân tích dải cộng hưởng"),
            "lqr_summary": tk.StringVar(master=root, value="Mode 4 (Deep-LQR V6 Enc + PA7) · WCET — µs"),
            "cmp_summary": tk.StringVar(master=root, value="Bấm [So sánh PD / LQR / Deep-LQR] để đối chiếu"),
            "vib_summary": tk.StringVar(master=root, value="PA7: EI 5% + Notch (12.252 / 14.539 Hz, Q=4.5)"),
        }

        self._configure_styles()
        self._build_ui()
        self._sync_connection_ui(False)
        self._sync_alarm_leds_ui(None)
        self._sync_control_buttons_ui()
        self._update_feed_buttons_ui(100)
        self._apply_base_pad_and_d6(base_pad_mm=0.0, d6_mm=_get_file_default_d6_mm())
        self._update_goc_table_ui(HOME_ANGLE, HOME_ANGLE)
        self._check_lqr_weights_badge()
        self.root.bind("<Escape>", lambda _e=None: self.emergency_stop(), add="+")

        if auto_scan:
            self.scan_ports(silent=True)

        self._poll_after_id = self.root.after(40, self._poll_loop)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    # ------------------------------------------------------------------
    # Khung có nút ẩn/hiện (thu gọn/mở rộng) trên tiêu đề (Mục 21.3 Q2)
    # ------------------------------------------------------------------
    def _configure_styles(self) -> None:
        _hmi.configure_isa101_styles(self.root)

    def _create_collapsible_section(
        self,
        parent: tk.Misc,
        title: str,
        btn_attr: str,
        *,
        initial_open: bool = True,
        body_padding=(6, 3),
        extra_header_builder=None,
    ) -> tuple[ttk.LabelFrame, ttk.Frame]:
        open_var = tk.BooleanVar(master=self.root, value=bool(initial_open))
        hdr = tk.Frame(parent, bg=CLR_BG_CARD, bd=0, highlightthickness=0)
        btn_tog = tk.Button(
            hdr,
            text=f"{'▾' if initial_open else '▸'} {title}",
            font=("Segoe UI", 8, "bold"),
            bg=CLR_BG_CARD,
            fg=CLR_TEXT,
            activebackground=CLR_BADGE_OFF_BG,
            activeforeground=CLR_TEXT,
            relief="flat",
            bd=0,
            padx=3,
            pady=0,
            cursor="hand2",
            command=lambda t=title: self.toggle_section(t),
        )
        btn_tog.pack(side="left")
        if callable(extra_header_builder):
            extra_header_builder(hdr)

        lf = ttk.LabelFrame(
            parent,
            text=title,
            labelwidget=hdr,
            style="Card.TLabelframe",
            padding=(2, 1),
        )
        body = ttk.Frame(lf, style="Card.TFrame", padding=body_padding)
        spacer = tk.Frame(lf, height=1, bg=CLR_BG_CARD, bd=0, highlightthickness=0)
        if initial_open:
            body.pack(fill="both", expand=True)
        else:
            spacer.pack(fill="x")

        info = {
            "title": title,
            "frame": lf,
            "body": body,
            "spacer": spacer,
            "button": btn_tog,
            "open_var": open_var,
        }
        self.collapsible_frames[title] = info
        self.section_toggle_buttons[title] = btn_tog
        self.section_bodies[title] = body
        self.section_open_vars[title] = open_var
        setattr(self, btn_attr, btn_tog)
        return lf, body

    def toggle_section(self, title: str, open_state: bool | None = None) -> bool:
        info = self.collapsible_frames.get(title)
        if info is None:
            key_up = str(title).strip().upper()
            for k, v in self.collapsible_frames.items():
                if k.upper() == key_up:
                    info = v
                    title = k
                    break
        if info is None:
            raise KeyError(f"Không tìm thấy khung '{title}'")
        cur = bool(info["open_var"].get())
        nxt = (not cur) if open_state is None else bool(open_state)
        info["open_var"].set(nxt)
        info["button"].configure(text=f"{'▾' if nxt else '▸'} {title}")
        body: ttk.Frame = info["body"]
        spacer = info.get("spacer")
        if nxt:
            if spacer is not None:
                spacer.pack_forget()
            body.pack(fill="both", expand=True)
        else:
            body.pack_forget()
            if spacer is not None:
                spacer.pack(fill="x")
        return nxt

    toggle_frame = toggle_section

    # ------------------------------------------------------------------
    # Xây dựng giao diện 8 khung + Thanh Feed % + PanedWindow Log
    # ------------------------------------------------------------------
    def _build_ui(self) -> None:
        _hmi.build_top_header_bar(self, self.root)

        self.main_paned = tk.PanedWindow(
            self.root,
            orient="vertical",
            sashwidth=6,
            sashrelief="flat",
            bg=CLR_BORDER,
            bd=0,
            opaqueresize=True,
        )
        self.main_paned.pack(fill="both", expand=True, padx=6, pady=(0, 4))

        nb_host = ttk.Frame(self.main_paned, style="App.TFrame")
        nb_host.columnconfigure(0, weight=1)
        nb_host.rowconfigure(0, weight=1)

        self.notebook = ttk.Notebook(nb_host, style="HMI.TNotebook")
        self.notebook.grid(row=0, column=0, sticky="nsew")

        # --- Tab 1: Điều khiển & Quỹ đạo (4 cột gọn gàng + Ghép chữ nhanh) ---
        upper_pane = ttk.Frame(self.notebook, style="App.TFrame", padding=(4, 4))
        upper_pane.columnconfigure(0, weight=6, minsize=380)
        upper_pane.columnconfigure(1, weight=3, minsize=195)
        upper_pane.columnconfigure(2, weight=4, minsize=265)
        upper_pane.columnconfigure(3, weight=3, minsize=215)
        self.tab_control = upper_pane

        left_col = ttk.Frame(upper_pane, style="App.TFrame")
        left_col.grid(row=0, column=0, sticky="nsew", padx=(0, 3), pady=(0, 3))
        left_col.columnconfigure(0, weight=1)

        mid_col = ttk.Frame(upper_pane, style="App.TFrame")
        mid_col.grid(row=0, column=1, sticky="nsew", padx=3, pady=(0, 3))
        mid_col.columnconfigure(0, weight=1)
        mid_col.rowconfigure(0, weight=1)

        right_col = ttk.Frame(upper_pane, style="App.TFrame")
        right_col.grid(row=0, column=2, sticky="nsew", padx=3, pady=(0, 3))
        right_col.columnconfigure(0, weight=1)
        right_col.rowconfigure(0, weight=1)

        goc_col = ttk.Frame(upper_pane, style="App.TFrame")
        goc_col.grid(row=0, column=3, sticky="nsew", padx=(3, 0), pady=(0, 3))
        goc_col.columnconfigure(0, weight=1)
        goc_col.rowconfigure(0, weight=1)

        self._build_frame_ket_noi(left_col)
        self._build_frame_quy_dao(left_col)
        self._build_frame_canh_bao(left_col)
        self._build_frame_dieu_khien(left_col)
        self._build_frame_thong_so(mid_col)
        self._build_frame_chay_tay(right_col)
        self._build_frame_goc(goc_col)
        self._build_feed_and_hw_strip(upper_pane)
        self._build_frame_cau_hinh_nang_cao(upper_pane)

        # --- Tab 2, 3, 4: LQR Encoder, Chống rung & FFT, Biểu đồ & Phân tích ---
        self.tab_lqr = _hmi.build_tab_lqr_encoder(self, self.notebook)
        self.tab_vib = _hmi.build_tab_vibration_fft(self, self.notebook)
        self.tab_charts = _hmi.build_tab_charts_analysis(self, self.notebook)

        self.notebook.add(self.tab_control, text="1. Điều khiển & Quỹ đạo")
        self.notebook.add(self.tab_lqr, text="2. LQR & Encoder")
        self.notebook.add(self.tab_vib, text="3. Chống rung & Phổ FFT")
        self.notebook.add(self.tab_charts, text="4. Biểu đồ & Phân tích")

        bottom_pane = ttk.Frame(self.main_paned, style="App.TFrame")
        bottom_pane.columnconfigure(0, weight=1)
        bottom_pane.rowconfigure(0, weight=1)
        self._build_frame_thong_bao(bottom_pane)

        self.main_paned.add(nb_host, stretch="always", minsize=360)
        self.main_paned.add(bottom_pane, stretch="never", minsize=78)

    def _build_frame_ket_noi(self, parent: ttk.Frame) -> None:
        frm, body = self._create_collapsible_section(parent, "KẾT NỐI", "btn_toggle_ket_noi")
        frm.grid(row=0, column=0, sticky="ew", pady=(0, 3))
        self.frm_ket_noi = frm
        body.columnconfigure(0, weight=0)
        body.columnconfigure(1, weight=1)
        body.columnconfigure(2, weight=0)
        body.columnconfigure(3, weight=1)

        self.btn_scan = ttk.Button(body, text="QUÉT", style="Gon.TButton", command=self.scan_ports)
        self.btn_scan.grid(row=0, column=0, sticky="ew", padx=(0, 3), pady=(0, 2))

        self.btn_connect = ttk.Button(
            body, text="KẾT NỐI / NGẮT", style="Gon.TButton", command=self.toggle_connection
        )
        self.btn_connect.grid(row=0, column=1, columnspan=2, sticky="ew", padx=3, pady=(0, 2))

        # Ô (1): trạng thái kết nối CÓ / CHƯA
        self.lbl_conn_status = tk.Label(
            body,
            textvariable=self.conn_status_var,
            text="CHƯA",
            font=("Segoe UI", 8, "bold"),
            bg=CLR_BADGE_OFF_BG,
            fg=CLR_BADGE_OFF_FG,
            relief="solid",
            bd=1,
            width=6,
            padx=4,
            pady=1,
        )
        self.lbl_conn_status.grid(row=0, column=3, sticky="ew", padx=(3, 0), pady=(0, 2))

        ttk.Label(body, text="CỔNG", style="Card.TLabel").grid(row=1, column=0, sticky="w", padx=(0, 3))
        # Ô (2): combobox chọn cổng COM
        self.cmb_port = ttk.Combobox(body, textvariable=self.port_var, width=10)
        self.cmb_port.grid(row=1, column=1, sticky="ew", padx=3)

        ttk.Label(body, text="BAUD", style="Card.TLabel").grid(row=1, column=2, sticky="w", padx=(4, 3))
        # Ô (3): ô nhập baud mặc định = baud đang dùng (460800)
        self.ent_baud = ttk.Entry(body, textvariable=self.baud_var, width=8)
        self.ent_baud.grid(row=1, column=3, sticky="ew", padx=(3, 0))

    def _build_frame_quy_dao(self, parent: ttk.Frame) -> None:
        frm, body = self._create_collapsible_section(parent, "QUỸ ĐẠO", "btn_toggle_quy_dao")
        frm.grid(row=1, column=0, sticky="ew", pady=(0, 3))
        self.frm_quy_dao = frm
        body.columnconfigure(0, weight=0)
        body.columnconfigure(1, weight=0)
        body.columnconfigure(2, weight=0)
        body.columnconfigure(3, weight=1)
        body.columnconfigure(4, weight=0)

        self.btn_import = ttk.Button(body, text="NHẬP", style="Gon.TButton", command=self.import_trajectory)
        self.btn_import.grid(row=0, column=0, sticky="ew", padx=(0, 2), pady=(0, 2))

        self.btn_check = ttk.Button(body, text="KIỂM TRA", style="Gon.TButton", command=self.check_trajectory)
        self.btn_check.grid(row=0, column=1, sticky="ew", padx=2, pady=(0, 2))

        ttk.Label(body, text="d (mm)", style="Card.TLabel").grid(row=0, column=2, sticky="w", padx=(3, 2), pady=(0, 2))
        # Ô (4): bước chia quỹ đạo d (mm)
        self.ent_step_mm = ttk.Entry(body, textvariable=self.step_mm_var, width=6)
        self.ent_step_mm.grid(row=0, column=3, sticky="ew", padx=2, pady=(0, 2))

        self.btn_simulate = ttk.Button(body, text="MÔ PHỎNG", style="Gon.TButton", command=self.simulate_trajectory)
        self.btn_simulate.grid(row=0, column=4, rowspan=2, sticky="nsew", padx=(3, 0), pady=(0, 1))

        self.btn_compute = ttk.Button(body, text="TÍNH", style="Gon.TButton", command=self.compute_trajectory)
        self.btn_compute.grid(row=1, column=0, sticky="ew", padx=(0, 2), pady=(0, 1))

        self.btn_clear = ttk.Button(body, text="XÓA", style="Gon.TButton", command=self.clear_trajectory)
        self.btn_clear.grid(row=1, column=1, sticky="ew", padx=2, pady=(0, 1))

        self.chk_manual_time = ttk.Checkbutton(
            body,
            text="T(s)",
            variable=self.manual_time_var,
            style="Bold.TCheckbutton",
            command=self._on_manual_time_toggled,
        )
        self.chk_manual_time.grid(row=1, column=2, sticky="w", padx=(3, 2), pady=(0, 1))

        # Ô (5): thời gian từng đoạn d1 / d2 / d3 (trống thì tự tính)
        self.ent_seg_times = ttk.Entry(body, textvariable=self.seg_times_var, width=10)
        self.ent_seg_times.grid(row=1, column=3, sticky="ew", padx=2, pady=(0, 1))

        # Hàng 2: Ghép chữ tiếng Việt nhanh từ tool_ghep_ki_tu\new & chọn tệp du_lieu_test
        _hmi.build_quick_compose_row(self, body, row=2)

    def _build_frame_canh_bao(self, parent: ttk.Frame) -> None:
        frm, body = self._create_collapsible_section(parent, "CẢNH BÁO", "btn_toggle_canh_bao")
        frm.grid(row=2, column=0, sticky="ew", pady=(0, 3))
        self.frm_canh_bao = frm
        for col_i in range(6):
            body.columnconfigure(col_i, weight=1, uniform="alm_col")
        body.columnconfigure(6, weight=2)

        self.alarm_leds = []
        for idx in range(6):
            led = tk.Label(
                body,
                text=f"K{idx + 1}",
                font=("Segoe UI", 8, "bold"),
                bg=CLR_BADGE_OFF_BG,
                fg=CLR_BADGE_OFF_FG,
                relief="solid",
                bd=1,
                padx=3,
                pady=2,
            )
            led.grid(row=0, column=idx, sticky="ew", padx=1, pady=1)
            self.alarm_leds.append(led)

        self.btn_bypass = tk.Button(
            body,
            text="BỎ QUA",
            font=("Segoe UI", 8, "bold"),
            bg=CLR_BTN_NEUTRAL,
            fg="white",
            activebackground="#1e293b",
            activeforeground="white",
            relief="flat",
            padx=6,
            pady=2,
            command=self.toggle_bypass,
        )
        self.btn_bypass.grid(row=0, column=6, sticky="ew", padx=(4, 0), pady=1)

    def _build_frame_dieu_khien(self, parent: ttk.Frame) -> None:
        frm, body = self._create_collapsible_section(parent, "ĐIỀU KHIỂN", "btn_toggle_dieu_khien")
        frm.grid(row=3, column=0, sticky="ew")
        self.frm_dieu_khien = frm
        body.columnconfigure(0, weight=1)

        # Hàng 1: ON | PHANH | SÉT GỐC | CHẠY QĐ | TẠM DỪNG | TIẾP TỤC | HOME
        top_row = ttk.Frame(body, style="Card.TFrame")
        top_row.grid(row=0, column=0, sticky="ew", pady=(0, 3))
        for col_i in range(7):
            top_row.columnconfigure(col_i, weight=1)

        self.btn_on = tk.Button(
            top_row,
            text="ON",
            font=("Segoe UI", 8, "bold"),
            bg=CLR_SAFE_OFF,
            fg="white",
            activebackground="#1e293b",
            activeforeground="white",
            relief="flat",
            padx=3,
            pady=1,
            command=self.toggle_on,
        )
        self.btn_on.grid(row=0, column=0, sticky="ew", padx=(0, 1))

        self.btn_brake = tk.Button(
            top_row,
            text="PHANH",
            font=("Segoe UI", 8, "bold"),
            bg=CLR_SAFE_OFF,
            fg="white",
            activebackground="#1e293b",
            activeforeground="white",
            relief="flat",
            padx=3,
            pady=1,
            command=self.toggle_brake,
        )
        self.btn_brake.grid(row=0, column=1, sticky="ew", padx=1)

        self.btn_set_home = tk.Button(
            top_row,
            text="SÉT GỐC",
            font=("Segoe UI", 8, "bold"),
            bg=CLR_BTN_NEUTRAL,
            fg="white",
            activebackground="#1e293b",
            activeforeground="white",
            relief="flat",
            padx=3,
            pady=1,
            command=self.set_home_origin,
        )
        self.btn_set_home.grid(row=0, column=2, sticky="ew", padx=1)

        self.btn_run_qd = tk.Button(
            top_row,
            text="CHẠY QĐ",
            font=("Segoe UI", 8, "bold"),
            bg=CLR_BTN_NEUTRAL,
            fg="white",
            activebackground="#1e293b",
            activeforeground="white",
            relief="flat",
            padx=3,
            pady=1,
            command=self.run_trajectory,
        )
        self.btn_run_qd.grid(row=0, column=3, sticky="ew", padx=1)
        self.btn_start_qd = self.btn_run_qd

        self.btn_pause = tk.Button(
            top_row,
            text="TẠM DỪNG",
            font=("Segoe UI", 8, "bold"),
            bg=CLR_SAFE_OFF,
            fg="white",
            disabledforeground="#cbd5e1",
            activebackground="#1e293b",
            activeforeground="white",
            relief="flat",
            padx=3,
            pady=1,
            state="disabled",
            command=self.pause_motion,
        )
        self.btn_pause.grid(row=0, column=4, sticky="ew", padx=1)

        self.btn_resume = tk.Button(
            top_row,
            text="TIẾP TỤC",
            font=("Segoe UI", 8, "bold"),
            bg=CLR_SAFE_OFF,
            fg="white",
            disabledforeground="#cbd5e1",
            activebackground="#1e293b",
            activeforeground="white",
            relief="flat",
            padx=3,
            pady=1,
            state="disabled",
            command=self.resume_motion,
        )
        self.btn_resume.grid(row=0, column=5, sticky="ew", padx=1)

        self.btn_home = tk.Button(
            top_row,
            text="HOME",
            font=("Segoe UI", 8, "bold"),
            bg=CLR_BTN_NEUTRAL,
            fg="white",
            activebackground="#1e293b",
            activeforeground="white",
            relief="flat",
            padx=3,
            pady=1,
            command=self.return_home,
        )
        self.btn_home.grid(row=0, column=6, sticky="ew", padx=(1, 0))
        self.btn_return_home = self.btn_home

        # Hàng 2: EN1..EN6
        en_row = ttk.Frame(body, style="Card.TFrame")
        en_row.grid(row=1, column=0, sticky="ew")
        for col_i in range(6):
            en_row.columnconfigure(col_i, weight=1, uniform="en_col")

        self.btn_en = []
        for idx in range(6):
            b_en = tk.Button(
                en_row,
                text=f"EN{idx + 1}",
                font=("Segoe UI", 8, "bold"),
                bg=CLR_SAFE_OFF,
                fg="white",
                activebackground="#1e293b",
                activeforeground="white",
                relief="flat",
                padx=3,
                pady=1,
                command=lambda ax=idx: self.toggle_driver(ax),
            )
            b_en.grid(row=0, column=idx, sticky="ew", padx=1, pady=0)
            self.btn_en.append(b_en)

    def _build_frame_thong_so(self, parent: ttk.Frame) -> None:
        frm, body = self._create_collapsible_section(parent, "THÔNG SỐ", "btn_toggle_thong_so")
        frm.grid(row=0, column=0, sticky="nsew")
        self.frm_thong_so = frm
        body.columnconfigure(0, weight=0, minsize=24)
        body.columnconfigure(1, weight=1, uniform="va_col")
        body.columnconfigure(2, weight=1, uniform="va_col")

        ttk.Label(body, text="", style="Hdr.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(body, text="v/s", style="Hdr.TLabel").grid(row=0, column=1, sticky="n", pady=(0, 1))
        ttk.Label(body, text="v/s²", style="Hdr.TLabel").grid(row=0, column=2, sticky="n", pady=(0, 1))

        self.ent_v = []
        self.ent_a = []
        for idx in range(6):
            ttk.Label(body, text=f"K{idx + 1}", style="Card.TLabel").grid(
                row=idx + 1, column=0, sticky="w", padx=(0, 3), pady=1
            )
            ev = ttk.Entry(body, width=7, justify="center")
            ev.insert(0, f"{DEFAULT_SAFE_V_RPS[idx]:g}")
            ev.grid(row=idx + 1, column=1, sticky="ew", padx=2, pady=1)
            self.ent_v.append(ev)

            ea = ttk.Entry(body, width=7, justify="center")
            ea.insert(0, f"{DEFAULT_SAFE_A_RPS2[idx]:g}")
            ea.grid(row=idx + 1, column=2, sticky="ew", padx=2, pady=1)
            self.ent_a.append(ea)

        preset_box = ttk.Frame(body, style="Card.TFrame")
        preset_box.grid(row=7, column=0, columnspan=3, sticky="ew", pady=(3, 0))
        preset_box.columnconfigure(0, weight=1, uniform="prs_col")
        preset_box.columnconfigure(1, weight=1, uniform="prs_col")

        self.preset_buttons = {}
        for p_idx, (lbl_txt, attr_name, vals, reset_d) in enumerate(self.PRESET_DEFINITIONS):
            btn_p = ttk.Button(
                preset_box,
                text=lbl_txt,
                style="Compact.TButton",
                command=lambda n=lbl_txt, v=vals, rd=reset_d: self.apply_preset(n, v, reset_step_d=rd),
            )
            r_p, c_p = divmod(p_idx, 2)
            btn_p.grid(row=r_p, column=c_p, sticky="ew", padx=1, pady=1)
            setattr(self, attr_name, btn_p)
            self.preset_buttons[lbl_txt] = btn_p

        self.btn_copy_k1 = ttk.Button(
            preset_box, text="CHÉP K1->6", style="Gon.TButton", command=self.copy_k1_limits
        )
        self.btn_copy_k1.grid(row=3, column=0, columnspan=2, sticky="ew", padx=1, pady=(2, 0))

    def _build_frame_chay_tay(self, parent: ttk.Frame) -> None:
        def _build_chay_tay_header_actions(hdr: tk.Frame) -> None:
            # Nút ST/ENC chọn nguồn đồng bộ góc vào CHẠY TAY (mặc định STEP)
            self.btn_st_enc = tk.Button(
                hdr,
                text="ST/ENC: STEP",
                font=("Segoe UI", 7, "bold"),
                bg="#eff6ff",
                fg=CLR_ACCENT_BLUE,
                activebackground="#dbeafe",
                activeforeground=CLR_ACCENT_BLUE,
                relief="solid",
                bd=1,
                padx=4,
                pady=0,
                cursor="hand2",
                command=self.toggle_theta_sync_source,
            )
            self.btn_st_enc.pack(side="left", padx=(6, 2))
            self.btn_sync_source = self.btn_st_enc

        frm, body = self._create_collapsible_section(
            parent,
            "CHẠY TAY",
            "btn_toggle_chay_tay",
            extra_header_builder=_build_chay_tay_header_actions,
        )
        frm.grid(row=0, column=0, sticky="nsew")
        self.frm_chay_tay = frm
        body.columnconfigure(0, weight=0, minsize=24)
        body.columnconfigure(1, weight=1)
        body.columnconfigure(2, weight=0)
        body.columnconfigure(3, weight=0)

        ttk.Label(body, text="", style="Hdr.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(body, text="θ (°)", style="Hdr.TLabel").grid(row=0, column=1, sticky="n", pady=(0, 1))
        # Ô nhập bước tăng/giảm góc (độ) đặt ngay phía trên cột nút - / + (ngang hàng tiêu đề θ (°))
        self.ent_jog_step_deg = ttk.Entry(
            body,
            textvariable=self.jog_step_deg_var,
            width=6,
            justify="center",
        )
        self.ent_jog_step_deg.grid(row=0, column=2, columnspan=2, sticky="ew", padx=(2, 0), pady=(0, 1))
        self.ent_joint_jog_deg = self.ent_jog_step_deg
        self.entry_joint_jog_deg = self.ent_jog_step_deg

        self.ent_theta = []
        self.btn_minus = []
        self.btn_plus = []
        home_defaults = ("0", "90", "0", "0", "-90", "0")
        for idx in range(6):
            ttk.Label(body, text=f"K{idx + 1}", style="Card.TLabel").grid(
                row=idx + 1, column=0, sticky="w", padx=(0, 3), pady=1
            )
            et = ttk.Entry(body, width=9, justify="center")
            et.insert(0, home_defaults[idx])
            et.grid(row=idx + 1, column=1, sticky="ew", padx=2, pady=1)
            et.bind("<KeyRelease>", lambda _e=None: setattr(self, "_theta_dirty", True))
            et.bind("<<Paste>>", lambda _e=None: setattr(self, "_theta_dirty", True))
            self.ent_theta.append(et)

            bm = ttk.Button(
                body,
                text="-",
                width=3,
                style="Compact.TButton",
                command=lambda ax=idx: self.jog_joint_step(ax, -1.0),
            )
            bm.grid(row=idx + 1, column=2, sticky="ew", padx=(2, 1), pady=1)
            self.btn_minus.append(bm)

            bp = ttk.Button(
                body,
                text="+",
                width=3,
                style="Compact.TButton",
                command=lambda ax=idx: self.jog_joint_step(ax, +1.0),
            )
            bp.grid(row=idx + 1, column=3, sticky="ew", padx=(1, 0), pady=1)
            self.btn_plus.append(bp)

        act_box = ttk.Frame(body, style="Card.TFrame")
        act_box.grid(row=7, column=0, columnspan=4, sticky="ew", pady=(4, 0))
        act_box.columnconfigure(0, weight=1, uniform="man_act")
        act_box.columnconfigure(1, weight=1, uniform="man_act")

        self.btn_save_angle = ttk.Button(
            act_box,
            text="LƯU GÓC",
            style="Gon.TButton",
            command=self.save_current_angle_as_origin,
        )
        self.btn_save_angle.grid(row=0, column=0, sticky="ew", padx=(0, 2), pady=1)

        self.btn_run = ttk.Button(
            act_box,
            text="CHẠY",
            style="Gon.TButton",
            command=self.run_manual_angles,
        )
        self.btn_run.grid(row=0, column=1, sticky="ew", padx=(2, 0), pady=1)

        # Cụm Jog TCP/Bút trong khung CHẠY TAY (Mục 21.4 image24): Δmm, Δ° + 12 nút Jog Descartes
        cj_box = ttk.Frame(body, style="Card.TFrame")
        cj_box.grid(row=8, column=0, columnspan=4, sticky="ew", pady=(3, 0))
        for j_col in range(6):
            cj_box.columnconfigure(j_col, weight=1, uniform="cj_col")

        cj_hdr = ttk.Frame(cj_box, style="Card.TFrame")
        cj_hdr.grid(row=0, column=0, columnspan=6, sticky="ew", pady=(0, 1))
        ttk.Label(cj_hdr, text="Jog TCP/Bút:", style="Hdr.TLabel").pack(side="left", padx=(0, 3))
        ttk.Label(cj_hdr, text="Δmm", style="Card.TLabel").pack(side="left")
        self.ent_jog_mm = ttk.Entry(cj_hdr, textvariable=self.cart_jog_step_mm_var, width=4, justify="center")
        self.ent_jog_mm.pack(side="left", padx=(2, 5))
        self.entry_cart_jog_mm = self.ent_jog_mm

        ttk.Label(cj_hdr, text="Δ°", style="Card.TLabel").pack(side="left")
        self.ent_jog_deg = ttk.Entry(cj_hdr, textvariable=self.cart_jog_step_deg_var, width=4, justify="center")
        self.ent_jog_deg.pack(side="left", padx=(2, 0))
        self.entry_cart_jog_deg = self.ent_jog_deg

        self.cart_jog_buttons = {}
        xyz_defs = (
            ("-X", "x", -1.0),
            ("+X", "x", 1.0),
            ("-Y", "y", -1.0),
            ("+Y", "y", 1.0),
            ("-Z", "z", -1.0),
            ("+Z", "z", 1.0),
        )
        rpy_defs = (
            ("-R", "roll", -1.0),
            ("+R", "roll", 1.0),
            ("-P", "pitch", -1.0),
            ("+P", "pitch", 1.0),
            ("-Yw", "yaw", -1.0),
            ("+Yw", "yaw", 1.0),
        )
        for col_i, (lbl_j, ax_j, sgn_j) in enumerate(xyz_defs):
            b_j = ttk.Button(
                cj_box,
                text=lbl_j,
                width=3,
                style="Compact.TButton",
                command=lambda a=ax_j, s=sgn_j: self.jog_tcp(a, s),
            )
            b_j.grid(row=1, column=col_i, sticky="ew", padx=1, pady=1)
            self.cart_jog_buttons[lbl_j] = b_j
        for col_i, (lbl_r, ax_r, sgn_r) in enumerate(rpy_defs):
            b_r = ttk.Button(
                cj_box,
                text=lbl_r,
                width=3,
                style="Compact.TButton",
                command=lambda a=ax_r, s=sgn_r: self.jog_tcp(a, s),
            )
            b_r.grid(row=2, column=col_i, sticky="ew", padx=1, pady=0)
            self.cart_jog_buttons[lbl_r] = b_r

    def _build_frame_goc(self, parent: ttk.Frame) -> None:
        """Khung thứ 9: Khung GÓC riêng bên phải CHẠY TAY (STEP & ENCODER cho K1..K6 + R, P, Y + x, y, z)."""
        frm, body = self._create_collapsible_section(
            parent,
            "GÓC",
            "btn_toggle_goc",
            initial_open=True,
            body_padding=(5, 2),
        )
        frm.grid(row=0, column=0, sticky="nsew")
        self.frm_goc = frm
        body.columnconfigure(0, weight=0, minsize=24)
        body.columnconfigure(1, weight=1, uniform="goc_col")
        body.columnconfigure(2, weight=1, uniform="goc_col")

        ttk.Label(body, text="", style="Hdr.TLabel").grid(row=0, column=0, sticky="w", pady=(0, 1))
        ttk.Label(body, text="STEP", style="Hdr.TLabel").grid(row=0, column=1, sticky="e", padx=3, pady=(0, 1))
        ttk.Label(body, text="ENCODER", style="Hdr.TLabel").grid(row=0, column=2, sticky="e", padx=3, pady=(0, 1))

        self.lbl_goc_step = {}
        self.lbl_goc_enc = {}
        for r_idx, row_key in enumerate(GOC_ROW_KEYS, start=1):
            is_rpy = row_key in ("R", "P", "Y")
            is_xyz = row_key in ("x", "y", "z")
            is_tcp = is_rpy or is_xyz
            lbl_style = "Hdr.TLabel" if is_tcp else "Card.TLabel"
            pad_top = 2 if row_key in ("R", "x") else 0
            ttk.Label(body, text=row_key, style=lbl_style).grid(
                row=r_idx, column=0, sticky="w", padx=(0, 2), pady=(pad_top, 0)
            )
            ls = tk.Label(
                body,
                textvariable=self.goc_step_vars[row_key],
                font=("Consolas", 8, "bold" if is_tcp else "normal"),
                bg="#eff6ff" if is_rpy else ("#f0f9ff" if is_xyz else CLR_BG_HDR),
                fg=CLR_ACCENT_BLUE if is_tcp else CLR_TEXT,
                anchor="e",
                padx=3,
                pady=0,
            )
            ls.grid(row=r_idx, column=1, sticky="ew", padx=2, pady=(pad_top, 1))
            self.lbl_goc_step[row_key] = ls

            le = tk.Label(
                body,
                textvariable=self.goc_enc_vars[row_key],
                font=("Consolas", 8, "bold" if is_tcp else "normal"),
                bg="#ecfdf5" if is_rpy else ("#f0fdf4" if is_xyz else CLR_BG_HDR),
                fg="#0f766e" if is_tcp else CLR_TEXT,
                anchor="e",
                padx=3,
                pady=0,
            )
            le.grid(row=r_idx, column=2, sticky="ew", padx=2, pady=(pad_top, 1))
            self.lbl_goc_enc[row_key] = le

        btn_bar = ttk.Frame(body, style="Card.TFrame")
        btn_bar.grid(row=len(GOC_ROW_KEYS) + 1, column=0, columnspan=3, sticky="ew", padx=1, pady=(4, 1))
        btn_bar.columnconfigure(0, weight=1, uniform="goc_act")
        btn_bar.columnconfigure(1, weight=1, uniform="goc_act")

        self.btn_open_3d_robot = ttk.Button(
            btn_bar,
            text="3D ROBOT",
            style="Gon.TButton",
            command=self.open_3d_robot_window,
        )
        self.btn_open_3d_robot.grid(row=0, column=0, sticky="ew", padx=(0, 2))

        self.btn_open_charts = ttk.Button(
            btn_bar,
            text="BIỂU ĐỒ",
            style="Primary.TButton",
            command=self.open_charts_window,
        )
        self.btn_open_charts.grid(row=0, column=1, sticky="ew", padx=(2, 0))

    def _build_feed_and_hw_strip(self, parent: ttk.Frame) -> None:
        strip = tk.Frame(
            parent,
            bg=CLR_BG_CARD,
            highlightbackground=CLR_BORDER,
            highlightthickness=1,
            padx=6,
            pady=2,
        )
        strip.grid(row=1, column=0, columnspan=4, sticky="ew", pady=(0, 3))
        self.frm_feed_hw_strip = strip
        strip.columnconfigure(0, weight=1)

        feed_row = ttk.Frame(strip, style="Card.TFrame")
        feed_row.grid(row=0, column=0, sticky="ew")
        ttk.Label(feed_row, text="Feed %:", style="Hdr.TLabel").pack(side="left", padx=(0, 3))
        self.lbl_feed_pct = tk.Label(
            feed_row,
            textvariable=self.feed_pct_label_var,
            font=("Segoe UI", 8, "bold"),
            bg="#eff6ff",
            fg=CLR_ACCENT_BLUE,
            padx=5,
            pady=0,
            width=5,
        )
        self.lbl_feed_pct.pack(side="left", padx=(0, 4))

        self.scl_feed = ttk.Scale(
            feed_row,
            from_=10,
            to=150,
            orient="horizontal",
            command=self._on_feed_scale_drag,
        )
        self.scl_feed.set(100)
        self.scl_feed.pack(side="left", fill="x", expand=True, padx=(0, 6))

        self.feed_preset_buttons = []
        self.feed_preset_button_map = {}
        for pct in (25, 50, 100, 120):
            b_fp = tk.Button(
                feed_row,
                text=f"{pct}%",
                font=("Segoe UI", 8, "bold"),
                bg=CLR_ACCENT_BLUE if pct == 100 else CLR_BG_APP,
                fg="white" if pct == 100 else CLR_TEXT,
                activebackground=CLR_ACCENT_BLUE,
                activeforeground="white",
                relief="flat",
                padx=5,
                pady=0,
                command=lambda p=pct: self.set_feed_override(p),
            )
            b_fp.pack(side="left", padx=1)
            self.feed_preset_buttons.append(b_fp)
            self.feed_preset_button_map[pct] = b_fp
            setattr(self, f"btn_feed_{pct}", b_fp)

        self.lbl_tracking_rms = tk.Label(
            feed_row,
            textvariable=self.tracking_rms_var,
            font=("Segoe UI", 8, "bold"),
            bg=CLR_BG_HDR,
            fg=CLR_BTN_NEUTRAL,
            padx=6,
            pady=0,
        )
        self.lbl_tracking_rms.pack(side="right", padx=(6, 0))

        hw_row = ttk.Frame(strip, style="Card.TFrame")
        hw_row.grid(row=1, column=0, sticky="ew", pady=(1, 0))
        self.lbl_hw_status = ttk.Label(hw_row, textvariable=self.hw_status_var, style="Card.TLabel")
        self.lbl_hw_status.pack(side="left")
        self.lbl_mcu_cushion = tk.Label(
            hw_row,
            textvariable=self.mcu_cushion_var,
            font=("Segoe UI", 8, "bold"),
            bg=CLR_BG_CARD,
            fg="#0f766e",
            padx=4,
        )
        self.lbl_mcu_cushion.pack(side="right")

    def _build_frame_cau_hinh_nang_cao(self, parent: ttk.Frame) -> None:
        frm, body = self._create_collapsible_section(
            parent,
            "CẤU HÌNH NÂNG CAO",
            "btn_toggle_cau_hinh_nang_cao",
            initial_open=False,
            body_padding=(8, 4),
        )
        frm.grid(row=2, column=0, columnspan=4, sticky="ew", pady=(0, 2))
        self.frm_cau_hinh_nang_cao = frm
        self.frm_adv_config = frm
        self.btn_toggle_adv = self.btn_toggle_cau_hinh_nang_cao

        # 3 nhóm cột độ rộng cố định (weight=0) + 1 cột đệm trống bên phải (col 8, weight=1)
        for col_fixed in range(8):
            body.columnconfigure(col_fixed, weight=0)
        body.columnconfigure(8, weight=1)

        # --- Nhóm 1 (col 0..1): Động cơ & PVT (4 hàng thẳng tắp, widget cố định width=16) ---
        ttk.Label(body, text="Vi bước (PPR)", style="Card.TLabel").grid(
            row=0, column=0, sticky="w", padx=(0, 6), pady=1
        )
        self.cmb_ppr = ttk.Combobox(
            body, textvariable=self.motor_ppr_var, values=PPR_CHOICES, width=16, state="readonly"
        )
        self.cmb_ppr.grid(row=0, column=1, sticky="ew", pady=1)
        self.cmb_ppr.bind("<<ComboboxSelected>>", lambda _e=None: self._on_ppr_changed())
        self.motor_ppr_selector = self.cmb_ppr

        ttk.Label(body, text="Vi bước K6 (1:1)", style="Card.TLabel").grid(
            row=1, column=0, sticky="w", padx=(0, 6), pady=1
        )
        self.cmb_k6_ppr = ttk.Combobox(
            body, textvariable=self.k6_ppr_var, values=K6_PPR_CHOICES, width=16, state="readonly"
        )
        self.cmb_k6_ppr.grid(row=1, column=1, sticky="ew", pady=1)
        self.cmb_k6_ppr.bind("<<ComboboxSelected>>", lambda _e=None: self._on_ppr_changed())
        self.k6_ppr_selector = self.cmb_k6_ppr
        self.cmb_ppr_k6 = self.cmb_k6_ppr

        ttk.Label(body, text="Chu kỳ PVT", style="Card.TLabel").grid(
            row=2, column=0, sticky="w", padx=(0, 6), pady=1
        )
        self.cmb_pvt_dt = ttk.Combobox(
            body, textvariable=self.pvt_dt_var, values=PVT_PERIOD_CHOICES, width=16, state="readonly"
        )
        self.cmb_pvt_dt.grid(row=2, column=1, sticky="ew", pady=1)
        self.pvt_dt_selector = self.cmb_pvt_dt
        self.cmb_pvt_period = self.cmb_pvt_dt

        ttk.Label(body, text="Nhanh K6", style="Card.TLabel").grid(
            row=3, column=0, sticky="w", padx=(0, 6), pady=1
        )
        self.btn_k6_3200 = ttk.Button(
            body,
            text="K6 3200",
            style="Compact.TButton",
            command=lambda: self.set_k6_ppr("3200"),
        )
        self.btn_k6_3200.grid(row=3, column=1, sticky="ew", pady=1)
        self.btn_k6_3200_quick = self.btn_k6_3200

        # Vách ngăn dọc mảnh giữa Nhóm 1 và Nhóm 2
        self.sep_adv_1 = tk.Frame(body, bg=CLR_BORDER, width=1)
        self.sep_adv_1.grid(row=0, column=2, rowspan=4, sticky="ns", padx=12, pady=2)

        # --- Nhóm 2 (col 3..4): Bù & Đầu bút (4 hàng thẳng tắp, widget cố định width=21) ---
        ttk.Label(body, text="Bù trễ bút (mm)", style="Card.TLabel").grid(
            row=0, column=3, sticky="w", padx=(0, 6), pady=1
        )
        self.ent_brush_lag = ttk.Entry(body, textvariable=self.brush_lag_var, width=22, justify="center")
        self.ent_brush_lag.grid(row=0, column=4, sticky="ew", pady=1)
        self.entry_brush_lag = self.ent_brush_lag
        self.ent_lag_mm = self.ent_brush_lag

        ttk.Label(body, text="Bù đàn hồi", style="Card.TLabel").grid(
            row=1, column=3, sticky="w", padx=(0, 6), pady=1
        )
        self.cmb_compliance = ttk.Combobox(
            body, textvariable=self.compliance_ff_var, values=COMPLIANCE_CHOICES, width=22, state="readonly"
        )
        self.cmb_compliance.grid(row=1, column=4, sticky="ew", pady=1)
        self.compliance_ff_selector = self.cmb_compliance

        ttk.Label(body, text="Bo góc G2 (mm)", style="Card.TLabel").grid(
            row=2, column=3, sticky="w", padx=(0, 6), pady=1
        )
        self.cmb_corner_blend = ttk.Combobox(
            body, textvariable=self.corner_blend_var, values=CORNER_BLEND_CHOICES, width=22, state="readonly"
        )
        self.cmb_corner_blend.grid(row=2, column=4, sticky="ew", pady=1)
        self.corner_blend_selector = self.cmb_corner_blend

        ttk.Label(body, text="Đầu bút d6", style="Card.TLabel").grid(
            row=3, column=3, sticky="w", padx=(0, 6), pady=1
        )
        d6_cell = ttk.Frame(body, style="Card.TFrame")
        d6_cell.grid(row=3, column=4, sticky="ew", pady=1)
        d6_cell.columnconfigure(0, weight=1)
        d6_cell.columnconfigure(1, weight=0)
        self.cmb_dh_d6 = ttk.Combobox(
            d6_cell, textvariable=self.dh_profile_var, values=self._dh_d6_choices, width=22, state="readonly"
        )
        self.cmb_dh_d6.grid(row=0, column=0, sticky="ew", padx=(0, 3))
        self.cmb_dh_d6.bind("<<ComboboxSelected>>", lambda _e=None: self._on_dh_d6_changed())
        self.cmb_dh_d6.bind("<Return>", lambda _e=None: self._on_dh_d6_changed())
        self.cmb_dh_d6.bind("<FocusOut>", lambda _e=None: self._on_dh_d6_changed())
        self.dh_profile_selector = self.cmb_dh_d6

        self.btn_edit_d6 = ttk.Button(
            d6_cell,
            text="Sửa d6",
            width=7,
            style="Compact.TButton",
            command=self.toggle_edit_d6,
        )
        self.btn_edit_d6.grid(row=0, column=1, sticky="e")

        # Vách ngăn dọc mảnh giữa Nhóm 2 và Nhóm 3
        self.sep_adv_2 = tk.Frame(body, bg=CLR_BORDER, width=1)
        self.sep_adv_2.grid(row=0, column=5, rowspan=4, sticky="ns", padx=12, pady=2)

        # --- Nhóm 3 (col 6..7): Chống rung & Tùy chọn checkbox (2 cột con thẳng hàng) ---
        self.chk_shaper = ttk.Checkbutton(
            body,
            text="Chống rung",
            variable=self.use_zvd_var,
            style="Card.TCheckbutton",
            command=self._on_shaper_check_toggled,
        )
        self.chk_shaper.grid(row=0, column=6, sticky="w", padx=(0, 12), pady=1)
        self.chk_use_zvd = self.chk_shaper

        self.cmb_shaper = ttk.Combobox(
            body, textvariable=self.shaper_mode_var, values=SHAPER_CHOICES, width=14, state="readonly"
        )
        self.cmb_shaper.grid(row=0, column=7, sticky="w", padx=(0, 4), pady=1)
        self.cmb_shaper.bind("<<ComboboxSelected>>", lambda _e=None: self._on_shaper_combo_selected())
        self.shaper_mode_selector = self.cmb_shaper

        self.chk_toppra = ttk.Checkbutton(
            body, text="TOPP-RA (45V)", variable=self.use_toppra_var, style="Card.TCheckbutton"
        )
        self.chk_toppra.grid(row=1, column=6, sticky="w", padx=(0, 12), pady=1)
        self.chk_use_toppra = self.chk_toppra

        self.chk_telemetry_csv = ttk.Checkbutton(
            body,
            text="Lưu Telemetry (CSV)",
            variable=self.telemetry_csv_var,
            style="Card.TCheckbutton",
            command=self._on_telemetry_csv_toggled,
        )
        self.chk_telemetry_csv.grid(row=1, column=7, sticky="w", padx=(0, 4), pady=1)
        self.chk_telemetry = self.chk_telemetry_csv

        self.chk_pvt = ttk.Checkbutton(
            body, text="PVT Q17.46 (0x26)", variable=self.use_pvt_var, style="Card.TCheckbutton"
        )
        self.chk_pvt.grid(row=2, column=6, sticky="w", padx=(0, 12), pady=1)
        self.chk_use_pvt = self.chk_pvt
        self.chk_pvt_q17 = self.chk_pvt

        self.chk_adaptive_pvt = ttk.Checkbutton(
            body, text="Gom PVT", variable=self.use_adaptive_pvt_var, style="Card.TCheckbutton"
        )
        self.chk_adaptive_pvt.grid(row=2, column=7, sticky="w", padx=(0, 4), pady=1)
        self.chk_pvt_pack = self.chk_adaptive_pvt

        self.chk_host_q46 = ttk.Checkbutton(
            body, text="Tiền tính Q46 (0x2A)", variable=self.use_host_q46_var, style="Card.TCheckbutton"
        )
        self.chk_host_q46.grid(row=3, column=6, sticky="w", padx=(0, 12), pady=1)
        self.chk_pvt_q46 = self.chk_host_q46

        pad_cell = ttk.Frame(body, style="Card.TFrame")
        pad_cell.grid(row=3, column=7, sticky="w", padx=(0, 4), pady=1)
        ttk.Label(pad_cell, text="Lót đế (mm)", style="Card.TLabel").pack(side="left", padx=(0, 5))
        self.ent_base_pad_mm = ttk.Entry(pad_cell, textvariable=self.base_pad_mm_var, width=7, justify="center")
        self.ent_base_pad_mm.pack(side="left")
        self.ent_base_pad_mm.bind("<Return>", lambda _e=None: self._on_base_pad_changed())
        self.ent_base_pad_mm.bind("<FocusOut>", lambda _e=None: self._on_base_pad_changed())

    def _build_frame_thong_bao(self, parent: ttk.Frame) -> None:
        def _build_log_header_actions(hdr: tk.Frame) -> None:
            self.btn_clear_log = tk.Button(
                hdr,
                text="XÓA",
                font=("Segoe UI", 7, "bold"),
                bg=CLR_BG_HDR,
                fg=CLR_TEXT,
                activebackground=CLR_BADGE_OFF_BG,
                activeforeground=CLR_TEXT,
                relief="solid",
                bd=1,
                padx=5,
                pady=0,
                cursor="hand2",
                command=self.clear_log,
            )
            self.btn_clear_log.pack(side="left", padx=(8, 3))

            self.btn_copy_log = tk.Button(
                hdr,
                text="CHÉP",
                font=("Segoe UI", 7, "bold"),
                bg=CLR_BG_HDR,
                fg=CLR_ACCENT_BLUE,
                activebackground="#dbeafe",
                activeforeground=CLR_ACCENT_BLUE,
                relief="solid",
                bd=1,
                padx=5,
                pady=0,
                cursor="hand2",
                command=self.copy_log,
            )
            self.btn_copy_log.pack(side="left", padx=(0, 3))

            self.btn_expand_log = tk.Button(
                hdr,
                text="▲ MỞ RỘNG",
                font=("Segoe UI", 7, "bold"),
                bg=CLR_BG_HDR,
                fg=CLR_TEXT,
                activebackground=CLR_BADGE_OFF_BG,
                activeforeground=CLR_TEXT,
                relief="solid",
                bd=1,
                padx=5,
                pady=0,
                cursor="hand2",
                command=self._toggle_expand_log,
            )
            self.btn_expand_log.pack(side="left", padx=(0, 2))

        frm, body = self._create_collapsible_section(
            parent,
            "THÔNG BÁO",
            "btn_toggle_thong_bao",
            initial_open=True,
            body_padding=(4, 2),
            extra_header_builder=_build_log_header_actions,
        )
        frm.grid(row=0, column=0, sticky="nsew")
        self.frm_thong_bao = frm
        body.columnconfigure(0, weight=1)
        body.columnconfigure(1, weight=0)
        body.rowconfigure(0, weight=1)

        # Ô (6): vùng nhật ký nhiều dòng + thanh cuộn dọc + cuộn MouseWheel
        self.txt_log = tk.Text(
            body,
            height=3,
            wrap="word",
            font=("Consolas", 9),
            bg=CLR_BG_HDR,
            fg=CLR_TEXT,
            relief="solid",
            bd=1,
            padx=6,
            pady=2,
            state="disabled",
        )
        self.txt_log.grid(row=0, column=0, sticky="nsew")
        self.txt_log.tag_configure("info", foreground=_hmi.ISA_TEXT_PRIMARY)
        self.txt_log.tag_configure("success", foreground=_hmi.ISA_READY_GREEN, font=("Consolas", 9, "bold"))
        self.txt_log.tag_configure("warning", foreground=_hmi.ISA_WARN_AMBER, background=_hmi.ISA_WARN_BG, font=("Consolas", 9, "bold"))
        self.txt_log.tag_configure("error", foreground=_hmi.ISA_ALARM_DARK, background=_hmi.ISA_ALARM_SOFT, font=("Consolas", 9, "bold"))

        self.scr_log = ttk.Scrollbar(body, orient="vertical", command=self.txt_log.yview)
        self.scr_log.grid(row=0, column=1, sticky="ns")
        self.txt_log.configure(yscrollcommand=self.scr_log.set)

        self.txt_log.bind("<MouseWheel>", self._on_log_mousewheel)
        self.txt_log.bind("<Button-4>", lambda _e: self._scroll_log_units(-3))
        self.txt_log.bind("<Button-5>", lambda _e: self._scroll_log_units(3))

    def clear_log(self) -> None:
        """XÓA (Mục 21.4 image16): Xóa sạch toàn bộ nội dung ô (6) THÔNG BÁO."""
        self.last_note = ""
        txt = getattr(self, "txt_log", None)
        if txt is None:
            return
        try:
            txt.configure(state="normal")
            txt.delete("1.0", "end")
            txt.configure(state="disabled")
        except Exception:
            pass

    def copy_log(self) -> str:
        """CHÉP (Mục 21.4 image17): Sao chép toàn bộ nội dung ô (6) THÔNG BÁO vào clipboard."""
        txt = getattr(self, "txt_log", None)
        content = ""
        if txt is not None:
            try:
                content = txt.get("1.0", "end-1c")
            except Exception:
                content = ""
        try:
            self.root.clipboard_clear()
            self.root.clipboard_append(content)
            self.root.update_idletasks()
        except Exception:
            pass
        return content

    def _scroll_log_units(self, units: int):
        try:
            self.txt_log.yview_scroll(int(units), "units")
        except Exception:
            pass
        return "break"

    def _on_log_mousewheel(self, event):
        delta = int(getattr(event, "delta", 0) or 0)
        if delta != 0:
            step = -max(1, abs(delta) // 120) if delta > 0 else max(1, abs(delta) // 120)
            self._scroll_log_units(step * 2)
        return "break"

    # ------------------------------------------------------------------
    # Xử lý Cấu hình nâng cao, Feed % & Đồng bộ ST/ENC (Mục 21.3)
    # ------------------------------------------------------------------
    def _on_ppr_changed(self) -> None:
        cfg = self.get_advanced_ui_config()
        self.scales = tuple(float(x) for x in step_scales(cfg["axis_pprs"]))
        self._log(
            f"Đã cập nhật Vi bước PPR = {cfg['axis_pprs']} -> STEP/° = ({', '.join(f'{s:.3f}' for s in self.scales)})",
            "CẤU HÌNH",
        )

    def set_k6_ppr(self, k6_value: str) -> None:
        self.k6_ppr_var.set(str(k6_value))
        self._on_ppr_changed()

    def _on_shaper_check_toggled(self) -> None:
        if self.use_zvd_var.get():
            if self.shaper_mode_var.get() == "Tắt":
                self.shaper_mode_var.set("EI 5% (PA7 chuẩn)")
        else:
            self.shaper_mode_var.set("Tắt")

    def _on_shaper_combo_selected(self) -> None:
        self.use_zvd_var.set(self.shaper_mode_var.get() != "Tắt")

    def _active_d6_mm(self) -> float:
        raw = str(self.dh_profile_var.get() or "").strip()
        low = raw.lower()
        if low.startswith("mặc định") or low.startswith("mac dinh") or low == "file_default":
            return _get_file_default_d6_mm()
        if "lqr" in low or "cad" in low or "solidworks" in low or "thuphap" in low:
            prof = getattr(_tsr, "DH_PROFILES", {}).get("solidworks_2024_brush_258")
            if isinstance(prof, dict) and "D_MM" in prof and len(prof["D_MM"]) >= 6:
                return float(prof["D_MM"][5])
            return _get_file_default_d6_mm()
        if "chuẩn" in low or "chuan" in low or "mặt bích" in low or low == "standard_136":
            prof = getattr(_tsr, "DH_PROFILES", {}).get("standard_136")
            if isinstance(prof, dict) and "D_MM" in prof and len(prof["D_MM"]) >= 6:
                return float(prof["D_MM"][5])
            return 136.0
        m = re.fullmatch(r"([+-]?\d+(?:[.,]\d+)?)\s*(?:mm)?", raw, flags=re.I)
        if m:
            try:
                val = float(m.group(1).replace(",", "."))
                if math.isfinite(val) and 0.0 < val <= 600.0:
                    return val
            except ValueError:
                pass
        return float(_tsr.D_MM[5])

    def _update_goc_table_ui(self, step_deg=None, enc_deg=None) -> None:
        """Cập nhật bảng GÓC realtime 2 cột STEP & ENCODER (K1..K6 + R, P, Y + x, y, z TCP mm từ FK)."""
        d6_now = self._active_d6_mm()
        if step_deg is None:
            if isinstance(self.last_target, (tuple, list)) and len(self.last_target) == 6:
                step_deg = self.last_target
            elif not self._is_link_open() and self._theta_dirty:
                try:
                    step_deg = self._parse_theta_entries()
                except Exception:
                    step_deg = HOME_ANGLE
            elif isinstance(self.commanded, (tuple, list)) and len(self.commanded) == 6:
                step_deg = tuple(float(self.commanded[i]) / float(self.scales[i]) for i in range(6))
            else:
                step_deg = HOME_ANGLE

        enc_valid = True
        if enc_deg is False:
            enc_valid = False
            enc_deg = HOME_ANGLE
        elif enc_deg is None:
            if isinstance(self.last_actual, (tuple, list)) and len(self.last_actual) == 6:
                enc_deg = self.last_actual
            else:
                enc_org = self._encoder_origin_deg or HOME_ANGLE
                enc_deg = tuple(
                    float(enc_org[i]) + float(self._last_enc_raw[i]) / DEFAULT_ENC_SCALES[i] for i in range(6)
                )

        try:
            s_q = tuple(float(x) for x in step_deg)
            step_valid = len(s_q) == 6 and all(math.isfinite(v) for v in s_q)
        except Exception:
            s_q = HOME_ANGLE
            step_valid = False

        try:
            e_q = tuple(float(x) for x in enc_deg)
            enc_valid = enc_valid and len(e_q) == 6 and all(math.isfinite(v) for v in e_q)
        except Exception:
            e_q = HOME_ANGLE
            enc_valid = False

        if step_valid:
            s_xyz, s_rpy = _compute_fk_xyz_rpy_deg(s_q, d6_override_mm=d6_now)
            self.last_step_xyz_mm = s_xyz
            self.last_step_rpy = s_rpy
            s_vals = (*s_q, *s_rpy, *s_xyz)
        else:
            s_vals = None

        if enc_valid:
            e_xyz, e_rpy = _compute_fk_xyz_rpy_deg(e_q, d6_override_mm=d6_now)
            self.last_enc_xyz_mm = e_xyz
            self.last_enc_rpy = e_rpy
            e_vals = (*e_q, *e_rpy, *e_xyz)
        else:
            e_vals = None

        for idx, k in enumerate(GOC_ROW_KEYS):
            unit = " mm" if k in ("x", "y", "z") else "°"
            s_txt = f"{s_vals[idx]:+.2f}{unit}" if s_vals is not None else "--"
            e_txt = f"{e_vals[idx]:+.2f}{unit}" if e_vals is not None else "--"
            sv = self.goc_step_vars.get(k)
            if sv is not None and sv.get() != s_txt:
                sv.set(s_txt)
            ev = self.goc_enc_vars.get(k)
            if ev is not None and ev.get() != e_txt:
                ev.set(e_txt)

    def _apply_base_pad_and_d6(self, base_pad_mm: float | None = None, d6_mm: float | None = None) -> None:
        pad_val = self._last_valid_base_pad_mm if base_pad_mm is None else float(base_pad_mm)
        d6_val = self._active_d6_mm() if d6_mm is None else float(d6_mm)
        applied = False
        fn = getattr(_tsr, "set_base_pad_and_d6_mm", None)
        if callable(fn):
            try:
                fn(base_pad_mm=pad_val, d6_mm=d6_val)
                applied = True
            except TypeError:
                fn(pad_val, d6_val)
                applied = True
        if not applied:
            set_fn = getattr(_tsr, "set_active_dh_profile", None)
            if callable(set_fn):
                try:
                    if abs(d6_val - _get_file_default_d6_mm()) < 1e-9:
                        set_fn("file_default")
                    else:
                        set_fn(d6_val)
                except Exception:
                    pass
            base_d = getattr(_tsr, "_FILE_DEFAULT_D_MM", (131.0, 0.0, 0.0, 365.0, 0.0, 258.6148))
            new_d1 = float(base_d[0]) + pad_val
            cur_d = tuple(float(x) for x in _tsr.D_MM)
            new_d = (new_d1, cur_d[1], cur_d[2], cur_d[3], cur_d[4], d6_val)
            _tsr.D_MM = new_d
            _tsr.D1_BASE_HEIGHT_MM = new_d1
            _tsr.D6_TCP_OFFSET_MM = d6_val
            _tsr.BASE_PAD_MM = pad_val
            _tsr.DH_TABLE_MM_RAD = tuple(zip(_tsr.A_MM, _tsr.D_MM, _tsr.ALPHA_RAD))
            _tsr.DH_STEP_PARAMS_STD = tuple(zip(_tsr.ALPHA_COS, _tsr.ALPHA_SIN, _tsr.A_MM, _tsr.D_MM))
            _tsr._BANG_THONG_SO_STD = (_tsr.A_MM, _tsr.D_MM, _tsr.ALPHA_DO, _tsr.Q_MIN_DO, _tsr.Q_MAX_DO, _tsr.Q_HOME_DO)
            for mod_name in ("modules.dh_thuan", "modules.dh_nghich", "dh_thuan", "dh_nghich"):
                m_obj = sys.modules.get(mod_name)
                if m_obj is not None and hasattr(m_obj, "_refresh_dh_constants"):
                    m_obj._refresh_dh_constants()
            for mod_name in ("modules.trajectory", "trajectory"):
                m_obj = sys.modules.get(mod_name)
                if m_obj is not None and hasattr(m_obj, "_clear_dh_dependent_caches"):
                    m_obj._clear_dh_dependent_caches()

        # Tính lại FK (xyz, rpy) cho lịch sử live đã ghi khi (d1, d6) thay đổi
        hist_live = getattr(self, "_live_chart_history", None)
        if hist_live:
            try:
                updated_hist = []
                for item in hist_live:
                    t_r, qs_r, qe_r = item[0], item[1], item[2]
                    xs_n, rs_n = _compute_fk_xyz_rpy_deg(qs_r, d6_override_mm=d6_val)
                    xe_n, re_n = _compute_fk_xyz_rpy_deg(qe_r, d6_override_mm=d6_val)
                    updated_hist.append((t_r, qs_r, qe_r, xs_n, rs_n, xe_n, re_n))
                hist_live.clear()
                hist_live.extend(updated_hist)
            except Exception:
                pass

        # Nếu cửa sổ biểu đồ đang mở, làm mới ngay đồ thị TCP/RPY/3D theo (d1, d6) mới
        st_c = getattr(self, "_charts_state", None)
        if isinstance(st_c, dict) and getattr(self, "_charts_win", None) is not None:
            inv_fn = st_c.get("invalidate_blit")
            if callable(inv_fn):
                inv_fn()
            try:
                self._render_charts_window(force=True)
            except Exception:
                pass

    def _on_base_pad_changed(self) -> bool:
        raw_val = str(self.base_pad_mm_var.get() or "").strip().replace(",", ".")
        try:
            pad_val = float(raw_val)
            if not math.isfinite(pad_val) or not (0.0 <= pad_val <= 200.0):
                raise ValueError("Lót đế phải trong [0, 200] mm")
        except ValueError:
            prev_s = "0.0" if abs(self._last_valid_base_pad_mm) < 1e-12 else _format_d6_mm(self._last_valid_base_pad_mm)
            self.base_pad_mm_var.set(prev_s)
            self._log(
                f"Độ cao Lót đế (mm) không hợp lệ ({raw_val!r}; cần số thực trong [0, 200]) — khôi phục {prev_s} mm",
                "CẤU HÌNH",
            )
            return False
        self._last_valid_base_pad_mm = pad_val
        disp = "0.0" if abs(pad_val) < 1e-12 else _format_d6_mm(pad_val)
        if self.base_pad_mm_var.get().strip() != disp:
            self.base_pad_mm_var.set(disp)
        self._apply_base_pad_and_d6(base_pad_mm=pad_val, d6_mm=self._active_d6_mm())
        self._update_goc_table_ui()
        self._log(
            f"Đã đặt Lót đế = {disp} mm -> d1 = {_format_d6_mm(float(_tsr.D_MM[0]))} mm (tạm thời, không lưu ra đĩa)",
            "CẤU HÌNH",
        )
        return True

    def toggle_edit_d6(self) -> bool:
        """Mở khóa / khóa lại ô Đầu bút d6 (mặc định khóa readonly ở giá trị chuẩn file)."""
        cmb = getattr(self, "cmb_dh_d6", None)
        btn = getattr(self, "btn_edit_d6", None)
        if not self._d6_edit_unlocked:
            self._d6_edit_unlocked = True
            if cmb is not None:
                cmb.configure(state="normal")
                try:
                    cmb.focus_set()
                    cmb.selection_range(0, tk.END)
                    cmb.icursor(tk.END)
                except Exception:
                    pass
            if btn is not None:
                btn.configure(text="Khóa d6")
            self._log("Đã mở khóa ô Đầu bút d6 — gõ số mm mới rồi nhấn Enter (không lưu ra đĩa)", "CẤU HÌNH")
            return True
        self._on_dh_d6_changed()
        self._d6_edit_unlocked = False
        if cmb is not None:
            cmb.configure(state="readonly")
        if btn is not None:
            btn.configure(text="Sửa d6")
        self._log(f"Đã khóa ô Đầu bút d6 tại {self.dh_profile_var.get()}", "CẤU HÌNH")
        return False

    def _on_dh_d6_changed(self) -> bool:
        raw_val = str(self.dh_profile_var.get() or "").strip()
        low = raw_val.lower()
        d6_file = _get_file_default_d6_mm()

        if low.startswith("mặc định") or low.startswith("mac dinh") or low == "file_default":
            self._apply_base_pad_and_d6(base_pad_mm=self._last_valid_base_pad_mm, d6_mm=d6_file)
            self._last_valid_dh_profile = raw_val
            self._update_goc_table_ui()
            self._log(f"Đã chọn Đầu bút d6 mặc định theo file ({_format_d6_mm(float(_tsr.D_MM[5]))} mm)", "CẤU HÌNH")
            return True

        if "chuẩn" in low or "chuan" in low or "mặt bích" in low or low == "standard_136":
            self._apply_base_pad_and_d6(base_pad_mm=self._last_valid_base_pad_mm, d6_mm=136.0)
            self._last_valid_dh_profile = raw_val
            self._update_goc_table_ui()
            self._log(f"Đã chọn cấu hình Đầu bút d6: {raw_val}", "CẤU HÌNH")
            return True

        if "cad" in low or "solidworks" in low or "lqr" in low:
            self._apply_base_pad_and_d6(base_pad_mm=self._last_valid_base_pad_mm, d6_mm=d6_file)
            self._last_valid_dh_profile = raw_val
            self._update_goc_table_ui()
            self._log(f"Đã chọn cấu hình Đầu bút d6: {raw_val}", "CẤU HÌNH")
            return True

        m = re.fullmatch(r"([+-]?\d+(?:[.,]\d+)?)\s*(?:mm)?", raw_val, flags=re.I)
        if m:
            try:
                d6_num = float(m.group(1).replace(",", "."))
                if math.isfinite(d6_num) and 0.0 < d6_num <= 600.0:
                    self._apply_base_pad_and_d6(base_pad_mm=self._last_valid_base_pad_mm, d6_mm=d6_num)
                    disp = f"{_format_d6_mm(d6_num)} mm"
                    self.dh_profile_var.set(disp)
                    self._last_valid_dh_profile = disp
                    self._update_goc_table_ui()
                    self._log(f"Đã đặt độ dài Đầu bút d6 = {_format_d6_mm(d6_num)} mm (tạm thời, không lưu ra đĩa)", "CẤU HÌNH")
                    return True
            except ValueError:
                pass

        prev = getattr(self, "_last_valid_dh_profile", getattr(self, "_default_dh_label", f"Mặc định ({_format_d6_mm(d6_file)} mm)"))
        self.dh_profile_var.set(prev)
        self._log(
            f"Độ dài Đầu bút d6 không hợp lệ ({raw_val!r}; cần chọn danh sách hoặc nhập số mm trong (0, 600]) — khôi phục {prev!r}",
            "CẤU HÌNH",
        )
        return False

    def _ensure_telemetry_csv_file(self) -> str | None:
        import tempfile

        path = self.telemetry_csv_path
        if not path:
            path = os.path.join(tempfile.gettempdir(), f"stm32_gon_telemetry_{os.getpid()}.csv")
            self.telemetry_csv_path = path
            self._temp_telemetry_csv_created = path
        try:
            need_hdr = (not os.path.isfile(path)) or os.path.getsize(path) == 0
            if need_hdr:
                parent = os.path.dirname(path)
                if parent:
                    os.makedirs(parent, exist_ok=True)
                with open(path, "a", encoding="utf-8", newline="") as fh:
                    fh.write(
                        "uptime_ms,"
                        "q1_step_deg,q2_step_deg,q3_step_deg,q4_step_deg,q5_step_deg,q6_step_deg,"
                        "q1_enc_deg,q2_enc_deg,q3_enc_deg,q4_enc_deg,q5_enc_deg,q6_enc_deg,"
                        "rms_err_deg,max_err_deg\n"
                    )
            return path
        except OSError:
            return None

    def _on_telemetry_csv_toggled(self) -> None:
        enabled = bool(self.telemetry_csv_var.get())
        if not enabled:
            self._log("Đã tắt ghi Telemetry (CSV)", "CẤU HÌNH")
        else:
            dst = self._ensure_telemetry_csv_file()
            self._log(
                f"Đã bật chế độ Lưu Telemetry (CSV){f' -> {dst}' if dst else ''}",
                "CẤU HÌNH",
            )

    def get_advanced_ui_config(self) -> dict:
        raw_shaper = str(self.shaper_mode_var.get() or "")
        up_sh = raw_shaper.upper()
        if not self.use_zvd_var.get() or raw_shaper == "Tắt" or up_sh.startswith("0:"):
            shaper_code = "OFF"
        elif "2-MODE" in up_sh or "2MODE" in up_sh:
            shaper_code = "2-MODE"
        elif "NOTCH" in up_sh:
            shaper_code = "NOTCH"
        elif "EI" in up_sh:
            shaper_code = "EI"
        elif "ZVD" in up_sh:
            shaper_code = "ZVD"
        elif "ZV" in up_sh:
            shaper_code = "ZV"
        else:
            shaper_code = "EI"

        vib_p = self.get_vib_config_params()
        lqr_p = self.get_lqr_config_params()
        fn1_val = 16.60 if "16.6" in raw_shaper else float(vib_p["fn1_hz"])

        raw_blend = self.corner_blend_var.get().split()[0].replace(",", ".")
        try:
            blend_mm = max(0.0, float(raw_blend))
        except ValueError:
            blend_mm = 0.0

        raw_comp = self.compliance_ff_var.get()
        if "125" in raw_comp:
            comp_val = 1.25
        elif "100" in raw_comp:
            comp_val = 1.0
        elif "50" in raw_comp:
            comp_val = 0.5
        else:
            comp_val = 0.0

        try:
            pen_lag = max(0.0, min(6.0, float(self.brush_lag_var.get().strip().replace(",", "."))))
        except ValueError:
            pen_lag = 0.0

        d6_mm = self._active_d6_mm()
        try:
            base_pad_mm = float(str(self.base_pad_mm_var.get() or "0").strip().replace(",", "."))
            if not math.isfinite(base_pad_mm) or not (0.0 <= base_pad_mm <= 200.0):
                base_pad_mm = float(self._last_valid_base_pad_mm)
        except ValueError:
            base_pad_mm = float(self._last_valid_base_pad_mm)
        raw_cfg = {
            "ppr": float(self.motor_ppr_var.get() or 4000),
            "k6_ppr": None if self.k6_ppr_var.get() == "Theo chung" else float(self.k6_ppr_var.get()),
            "pen_delay_mm": pen_lag,
            "use_pvt_0x26": bool(self.use_pvt_var.get()),
            "merge_pvt": bool(self.use_adaptive_pvt_var.get()),
            "precompute_q46_0x2a": bool(self.use_host_q46_var.get()),
            "pvt_period_mode": self.pvt_dt_var.get(),
            "input_shaper": shaper_code,
            "shaper_mode": shaper_code,
            "shaper_fn1_hz": fn1_val,
            "shaper_zeta1": float(vib_p["zeta1"]),
            "shaper_fn2_hz": float(vib_p["fn2_hz"]),
            "shaper_zeta2": float(vib_p["zeta2"]),
            "notch_enable": bool(vib_p["flags"] & 0x01) and (shaper_code != "OFF"),
            "notch_q": float(vib_p["notch_q"]),
            "lqr_mode": int(lqr_p["mode"]),
            "lqr_flags": int(lqr_p["flags"]),
            "lqr_gain_scale": float(lqr_p["gain_scale"]),
            "lqr_axis_kp_scale": tuple(float(m) / 1000.0 for m in lqr_p["axis_kp_milli"]),
            "corner_blend_g2_mm": blend_mm,
            "compliance_comp": comp_val,
            "pen_d6_mm": d6_mm,
            "base_pad_mm": base_pad_mm,
            "topp_ra_45v": bool(self.use_toppra_var.get()),
        }
        try:
            from modules import trajectory as _tr
            norm_fn = getattr(_tr, "normalize_advanced_ui_config", None)
            if callable(norm_fn):
                res_cfg = norm_fn(raw_cfg)
                if isinstance(res_cfg, dict):
                    res_cfg.setdefault("base_pad_mm", base_pad_mm)
                    return res_cfg
        except Exception:
            pass
        ppr_f = float(raw_cfg["ppr"])
        k6_f = ppr_f if raw_cfg["k6_ppr"] is None else float(raw_cfg["k6_ppr"])
        raw_cfg["axis_pprs"] = (ppr_f, ppr_f, ppr_f, ppr_f, ppr_f, k6_f)
        raw_cfg["shaper_mode"] = shaper_code
        raw_cfg["enable_zvd"] = shaper_code != "OFF"
        return raw_cfg

    def _update_feed_buttons_ui(self, active_pct: int) -> None:
        for pct, btn in getattr(self, "feed_preset_button_map", {}).items():
            is_sel = int(pct) == int(active_pct)
            btn.configure(
                bg=CLR_ACCENT_BLUE if is_sel else CLR_BG_APP,
                fg="white" if is_sel else CLR_TEXT,
            )

    def _on_feed_scale_drag(self, raw_val) -> None:
        try:
            pct = max(10, min(150, int(round(float(raw_val)))))
        except (TypeError, ValueError):
            return
        if int(self.feed_override_var.get()) != pct:
            self.set_feed_override(pct, from_scale=True)

    def set_feed_override(self, pct: float, *, from_scale: bool = False) -> bool:
        pct_i = max(10, min(150, int(round(float(pct)))))
        self.feed_override_var.set(pct_i)
        self.feed_pct_label_var.set(f"{pct_i}%")
        if not from_scale and hasattr(self, "scl_feed"):
            try:
                self.scl_feed.set(pct_i)
            except Exception:
                pass
        self._update_feed_buttons_ui(pct_i)
        if not self._is_link_open():
            return False
        pl_fn = getattr(_proto, "feed_override_payload", None)
        permille = pct_i * 10
        payload = pl_fn(permille) if callable(pl_fn) else struct.pack("<H", permille)
        seq = self._send_packet(FEED_OVERRIDE, payload)
        if seq is not None:
            self._log(f"Đã đặt Feed Override = {pct_i}% ({permille}‰, seq {seq})", "ĐIỀU KHIỂN")
            return True
        return False

    def toggle_theta_sync_source(self, source: str | None = None) -> str:
        if source is not None:
            s_up = str(source).strip().upper()
            nxt = "ENCODER" if s_up in ("ENC", "ENCODER") else "STEP"
        else:
            nxt = "ENCODER" if self.theta_sync_source == "STEP" else "STEP"
        self.theta_sync_source = nxt
        self.theta_sync_source_var.set(nxt)
        lbl_short = "ENC" if nxt == "ENCODER" else "STEP"
        if hasattr(self, "btn_st_enc"):
            self.btn_st_enc.configure(text=f"ST/ENC: {lbl_short}")
        self._sync_theta_entries_from_live(force=True)
        self._log(f"Đã chọn nguồn đồng bộ góc CHẠY TAY: {nxt}", "CHẠY TAY")
        return nxt

    def _is_theta_entry_focused(self) -> bool:
        try:
            foc = self.root.focus_get()
        except Exception:
            foc = None
        return foc in getattr(self, "ent_theta", ())

    def _sync_theta_entries_from_live(self, *, force: bool = False) -> bool:
        if self._is_theta_entry_focused():
            return False
        if not force:
            # Tự động đồng bộ khi đang chạy ở chế độ khác (không phải Chạy tay) hoặc khi chưa gõ tay đè
            if self._active_motion_mode == "manual":
                return False
            if self._active_motion_mode == "idle" and self._theta_dirty:
                return False
        src_pose = self.last_actual if self.theta_sync_source == "ENCODER" else self.last_target
        if src_pose is None:
            src_pose = self.last_target or self.last_actual
        if not (isinstance(src_pose, (tuple, list)) and len(src_pose) == 6):
            return False
        updated = False
        for idx, ent in enumerate(self.ent_theta):
            fmt = f"{float(src_pose[idx]):.4f}"
            if ent.get().strip() != fmt:
                ent.delete(0, tk.END)
                ent.insert(0, fmt)
                updated = True
        return updated

    # ------------------------------------------------------------------
    # An toàn mất kết nối & Hộp thoại 2 bảng góc STM32 vs Laptop (Mục 21.3 Q10)
    # ------------------------------------------------------------------
    def _capture_laptop_disconnect_snapshot(self, *, persist_to_disk: bool = True) -> dict | None:
        global _MEMORY_LAPTOP_DISCONNECT_POSE
        step_deg = self.last_target
        if not (isinstance(step_deg, (tuple, list)) and len(step_deg) == 6):
            if self.homed and isinstance(self.commanded, (tuple, list)) and len(self.commanded) == 6:
                step_deg = tuple(float(self.commanded[i]) / float(self.scales[i]) for i in range(6))
            elif isinstance(self._last_known_pose_deg, (tuple, list)) and len(self._last_known_pose_deg) == 6:
                step_deg = tuple(float(x) for x in self._last_known_pose_deg)
        if not (isinstance(step_deg, (tuple, list)) and len(step_deg) == 6):
            return None

        step_deg_t = tuple(float(x) for x in step_deg)
        enc_org = self._encoder_origin_deg or HOME_ANGLE
        if isinstance(self.last_actual, (tuple, list)) and len(self.last_actual) == 6:
            enc_deg_t = tuple(float(x) for x in self.last_actual)
        else:
            enc_deg_t = tuple(
                float(enc_org[i]) + float(self._last_enc_raw[i]) / DEFAULT_ENC_SCALES[i] for i in range(6)
            )
        snap = {
            "valid": True,
            "step_deg": step_deg_t,
            "enc_deg": enc_deg_t,
            "step_raw": tuple(int(x) for x in self.commanded),
            "enc_raw": tuple(int(x) for x in self._last_enc_raw),
            "timestamp": time.time(),
        }
        self.laptop_disconnect_pose = snap
        _MEMORY_LAPTOP_DISCONNECT_POSE = dict(snap)

        if persist_to_disk:
            save_fn = getattr(_proto, "save_laptop_disconnect_pose", None)
            if callable(save_fn):
                try:
                    save_fn(step_deg_t, enc_deg=enc_deg_t)
                    self._wrote_temp_disconnect_pose = True
                except Exception:
                    pass
        return snap

    def _load_saved_laptop_snapshot(self) -> dict | None:
        if isinstance(self.laptop_disconnect_pose, dict) and self.laptop_disconnect_pose.get("valid", True):
            return self.laptop_disconnect_pose
        load_fn = getattr(_proto, "load_laptop_disconnect_pose", None)
        if callable(load_fn):
            try:
                loaded = load_fn()
                if isinstance(loaded, dict) and loaded.get("step_deg") is not None:
                    self.laptop_disconnect_pose = loaded
                    return loaded
            except Exception:
                pass
        if isinstance(_MEMORY_LAPTOP_DISCONNECT_POSE, dict):
            self.laptop_disconnect_pose = dict(_MEMORY_LAPTOP_DISCONNECT_POSE)
            return self.laptop_disconnect_pose
        return None

    def _close_disconnect_pose_dialog(self) -> None:
        dlg = self.disconnect_pose_dialog
        self.disconnect_pose_dialog = None
        self.disconnect_pose_buttons.clear()
        if dlg is not None:
            try:
                if dlg.winfo_exists():
                    dlg.destroy()
            except Exception:
                pass

    def show_disconnect_pose_dialog(
        self,
        stm32_pose: dict | None = None,
        laptop_pose: dict | None = None,
    ) -> tk.Toplevel | None:
        """Hiển thị hộp thoại song song 2 bảng góc (Bảng 1: STM32 vs Bảng 2: Laptop)."""
        stm_p = stm32_pose if stm32_pose is not None else self.stm32_disconnect_pose
        lap_p = laptop_pose if laptop_pose is not None else self._load_saved_laptop_snapshot()
        if stm_p is None and lap_p is None:
            return None
        self.stm32_disconnect_pose = stm_p
        self.laptop_disconnect_pose = lap_p
        self._close_disconnect_pose_dialog()

        dlg = tk.Toplevel(self.root)
        dlg.title("Khôi phục & Đồng bộ góc sau khi mất kết nối STM32")
        dlg.configure(bg=CLR_BG_APP)
        dlg.transient(self.root)
        self.disconnect_pose_dialog = dlg

        hdr_lbl = tk.Label(
            dlg,
            text="Chọn bảng góc thực tế để đồng bộ lại tọa độ STM32 (hoặc chọn Không lưu để tự đặt góc mới):",
            font=("Segoe UI", 9, "bold"),
            bg=CLR_BG_APP,
            fg=CLR_TEXT,
            padx=10,
            pady=6,
        )
        hdr_lbl.pack(fill="x")

        tables_row = ttk.Frame(dlg, style="App.TFrame", padding=(10, 4))
        tables_row.pack(fill="both", expand=True)
        tables_row.columnconfigure(0, weight=1, uniform="pose_tbl")
        tables_row.columnconfigure(1, weight=1, uniform="pose_tbl")

        def _render_pose_table(host, col_idx: int, title_txt: str, pose_dict: dict | None):
            card = ttk.LabelFrame(host, text=title_txt, style="Card.TLabelframe", padding=(8, 6))
            card.grid(row=0, column=col_idx, sticky="nsew", padx=4)
            card.columnconfigure(0, weight=0, minsize=40)
            card.columnconfigure(1, weight=1)
            card.columnconfigure(2, weight=1)
            ttk.Label(card, text="Khớp", style="Hdr.TLabel").grid(row=0, column=0, sticky="w", pady=(0, 3))
            ttk.Label(card, text="STEP (°)", style="Hdr.TLabel").grid(row=0, column=1, sticky="e", padx=6, pady=(0, 3))
            ttk.Label(card, text="ENC (°)", style="Hdr.TLabel").grid(row=0, column=2, sticky="e", padx=6, pady=(0, 3))
            s_deg = pose_dict.get("step_deg") if isinstance(pose_dict, dict) else None
            e_deg = pose_dict.get("enc_deg") if isinstance(pose_dict, dict) else None
            for ax in range(6):
                ttk.Label(card, text=f"K{ax + 1}", style="Card.TLabel").grid(row=ax + 1, column=0, sticky="w", pady=1)
                s_txt = f"{float(s_deg[ax]):+.4f}°" if (s_deg is not None and len(s_deg) == 6) else "—"
                e_txt = f"{float(e_deg[ax]):+.4f}°" if (e_deg is not None and len(e_deg) == 6) else "—"
                ttk.Label(card, text=s_txt, style="Card.TLabel").grid(row=ax + 1, column=1, sticky="e", padx=6, pady=1)
                ttk.Label(card, text=e_txt, style="Card.TLabel").grid(row=ax + 1, column=2, sticky="e", padx=6, pady=1)

        _render_pose_table(tables_row, 0, "Bảng 1: Lưu dưới STM32", stm_p)
        _render_pose_table(tables_row, 1, "Bảng 2: Lưu trên Laptop", lap_p)

        btn_bar = ttk.Frame(dlg, style="App.TFrame", padding=(10, 8))
        btn_bar.pack(fill="x")
        choices = (
            ("stm32_step", "Dùng STM32 (STEP)", stm_p is not None and stm_p.get("step_deg") is not None),
            ("stm32_enc", "Dùng STM32 (ENC)", stm_p is not None and stm_p.get("enc_deg") is not None),
            ("laptop_step", "Dùng Laptop (STEP)", lap_p is not None and lap_p.get("step_deg") is not None),
            ("laptop_enc", "Dùng Laptop (ENC)", lap_p is not None and lap_p.get("enc_deg") is not None),
            ("discard", "Không lưu (Tự set góc mới)", True),
        )
        self.disconnect_pose_buttons = {}
        for c_idx, (c_key, c_lbl, c_ok) in enumerate(choices):
            btn_bar.columnconfigure(c_idx, weight=1)
            b_ch = ttk.Button(
                btn_bar,
                text=c_lbl,
                style="Gon.TButton",
                state="normal" if c_ok else "disabled",
                command=lambda k=c_key: self.apply_disconnect_pose_choice(k),
            )
            b_ch.grid(row=0, column=c_idx, sticky="ew", padx=3)
            self.disconnect_pose_buttons[c_key] = b_ch
        dlg.protocol("WM_DELETE_WINDOW", lambda: self.apply_disconnect_pose_choice("discard"))
        return dlg

    def apply_disconnect_pose_choice(self, choice: str) -> bool:
        """Áp dụng lựa chọn từ hộp thoại 2 bảng góc sau khi kết nối lại."""
        global _MEMORY_LAPTOP_DISCONNECT_POSE
        key = str(choice).strip().lower()
        stm_p = self.stm32_disconnect_pose
        lap_p = self.laptop_disconnect_pose

        selected_angles = None
        label_map = {
            "stm32_step": ("STM32 (STEP)", stm_p.get("step_deg") if isinstance(stm_p, dict) else None),
            "stm32_enc": ("STM32 (ENC)", stm_p.get("enc_deg") if isinstance(stm_p, dict) else None),
            "laptop_step": ("Laptop (STEP)", lap_p.get("step_deg") if isinstance(lap_p, dict) else None),
            "laptop_enc": ("Laptop (ENC)", lap_p.get("enc_deg") if isinstance(lap_p, dict) else None),
        }

        if key == "discard":
            if self._is_link_open():
                self._send_packet(CLEAR_DISCONNECT_POSE, b"")
            self._clear_saved_disconnect_snapshots()
            self._close_disconnect_pose_dialog()
            self._log("Đã chọn Không lưu: xóa snapshot mất kết nối và chờ người dùng tự đặt góc mới", "CHẠY TAY")
            return True

        if key not in label_map or label_map[key][1] is None:
            self._log(f"Bảng góc '{choice}' không có dữ liệu hợp lệ để áp dụng", "CHẠY TAY")
            return False

        src_label, raw_angles = label_map[key]
        try:
            selected_angles = self._parse_theta_entries(raw_angles)
        except ValueError as exc:
            self._log(f"Góc trong bảng {src_label} vượt giới hạn an toàn: {exc}", "CHẠY TAY")
            return False

        for idx, ent in enumerate(self.ent_theta):
            ent.delete(0, tk.END)
            ent.insert(0, f"{selected_angles[idx]:.4f}")
        self._theta_dirty = False
        self.last_target = selected_angles
        self._last_known_pose_deg = selected_angles
        self._encoder_origin_deg = selected_angles
        self._update_goc_table_ui(selected_angles, selected_angles)

        sent_ok = False
        if self._is_link_open():
            origin_steps = tuple(int(round(selected_angles[i] * self.scales[i])) for i in range(6))
            pl_home = struct.pack("<6i", *origin_steps)
            sq_h = self._send_packet(HOME, pl_home)
            if sq_h is not None:
                self.set_home_seq = int(sq_h)
                self._pending_home_steps = origin_steps
                self._pending_home_angles = selected_angles
                sent_ok = True
            self._send_packet(CLEAR_DISCONNECT_POSE, b"")

        self._clear_saved_disconnect_snapshots()
        self._close_disconnect_pose_dialog()
        q_fmt = ", ".join(f"{v:.4f}" for v in selected_angles)
        self._log(
            f"Đã áp dụng bảng {src_label}: ({q_fmt})° -> cập nhật CHẠY TAY"
            + (" và gửi HOME 24-byte + CLEAR_DISCONNECT_POSE (0x2E)" if sent_ok else ""),
            "CHẠY TAY",
        )
        return True

    def _clear_saved_disconnect_snapshots(self) -> None:
        global _MEMORY_LAPTOP_DISCONNECT_POSE
        self.stm32_disconnect_pose = None
        self.laptop_disconnect_pose = None
        self._awaiting_reconnect_pose_dialog = False
        _MEMORY_LAPTOP_DISCONNECT_POSE = None
        clr_fn = getattr(_proto, "clear_laptop_disconnect_pose", None)
        if callable(clr_fn):
            try:
                clr_fn()
            except Exception:
                pass

    # ------------------------------------------------------------------
    # Nhật ký & đồng bộ hiển thị trạng thái
    # ------------------------------------------------------------------
    def _log(self, message: str, source: str = "HỆ THỐNG") -> None:
        self.last_note = str(message)
        stamp = time.strftime("%H:%M:%S")
        line = f"[{stamp}] [{source}] {message}\n"
        txt = getattr(self, "txt_log", None)
        if txt is None:
            return
        up_m = line.upper()
        if any(k in up_m for k in ("LỖI", "NACK", "STOP KHẨN", "CHẶN", "TỪ CHỐI", "MẤT KẾT NỐI")):
            tag = "error"
        elif any(k in up_m for k in ("CẢNH BÁO", "CỘNG HƯỞNG", "CHƯA KẾT NỐI", "TẠM DỪNG")):
            tag = "warning"
        elif any(k in up_m for k in ("ĐẠT", "HOÀN TẤT", "ACK", "ĐÃ KẾT NỐI", "ĐỒNG BỘ")):
            tag = "success"
        else:
            tag = "info"
        try:
            txt.configure(state="normal")
            txt.insert("end", line, tag)
            line_cnt = int(txt.index("end-1c").split(".")[0])
            if line_cnt > 400:
                txt.delete("1.0", f"{line_cnt - 300}.0")
            txt.see("end")
            txt.configure(state="disabled")
        except Exception:
            pass

    def _sync_connection_ui(self, is_connected: bool) -> None:
        self.connected = bool(is_connected)
        status_txt = "CÓ" if self.connected else "CHƯA"
        self.conn_status_var.set(status_txt)
        lbl = getattr(self, "lbl_conn_status", None)
        if lbl is not None:
            lbl.configure(
                text=status_txt,
                bg=CLR_BADGE_ON_BG if self.connected else CLR_BADGE_OFF_BG,
                fg=CLR_BADGE_ON_FG if self.connected else CLR_BADGE_OFF_FG,
            )

    def _sync_alarm_leds_ui(self, fault_mask) -> None:
        leds = getattr(self, "alarm_leds", ())
        dec_fn = getattr(_proto, "decode_axis_alarms", None)
        joint_alms = (
            dec_fn(int(fault_mask), bypassed=self.bypass_warnings)["joint_alarms"]
            if (fault_mask is not None and callable(dec_fn))
            else None
        )
        for idx, led in enumerate(leds):
            if fault_mask is None:
                self.alarm_states[idx] = False
                led.configure(text=f"K{idx + 1}", bg=CLR_BADGE_OFF_BG, fg=CLR_BADGE_OFF_FG)
            elif (joint_alms[idx] if joint_alms is not None else bool(int(fault_mask) & (1 << idx))):
                self.alarm_states[idx] = True
                led.configure(text=f"K{idx + 1}", bg=CLR_ALM_BG, fg=CLR_ALM_FG)
            else:
                self.alarm_states[idx] = False
                led.configure(text=f"K{idx + 1}", bg=CLR_BADGE_ON_BG, fg=CLR_BADGE_ON_FG)
        btn_bp = getattr(self, "btn_bypass", None)
        if btn_bp is not None:
            btn_bp.configure(bg=CLR_BYPASS_BG if self.bypass_warnings else CLR_BTN_NEUTRAL, fg="white")

    def _clear_motion_and_pause_state(self) -> None:
        if getattr(self, "link", None) is not None:
            self.link.cancel_stream()
        self.running = False
        self.paused = False
        self.pausing = False
        self._active_motion_mode = "idle"
        self.firmware_moving = False
        self.queue_estimate = 0
        self.arm_seq = None
        self._pending_motion_segments = None
        self._pending_motion_cmd_kind = MOVE
        self.pause_seq = None
        self.resume_seq = None
        self._pause_latched_until = 0.0
        self._planned_home_from_steps = None

    def _sync_control_buttons_ui(self) -> None:
        is_online_on = bool(self.connected and self.on)
        is_paused = bool(is_online_on and (self.paused or self.pausing))
        is_active_run = bool(is_online_on and (self.running or self.firmware_moving) and not is_paused)

        btn_on = getattr(self, "btn_on", None)
        if btn_on is not None:
            btn_on.configure(bg=CLR_ACTIVE_ON if is_online_on else CLR_SAFE_OFF, fg="white", state="normal")
        btn_br = getattr(self, "btn_brake", None)
        if btn_br is not None:
            btn_br.configure(
                bg=CLR_ACTIVE_ON if (self.connected and self.brake_released) else CLR_SAFE_OFF,
                fg="white",
                state="normal",
            )
        btn_sh = getattr(self, "btn_set_home", None)
        if btn_sh is not None:
            btn_sh.configure(
                bg=CLR_ACTIVE_ON if (self.connected and self.homed) else CLR_BTN_NEUTRAL,
                fg="white",
                state="normal",
            )
        btn_rq = getattr(self, "btn_run_qd", None)
        if btn_rq is not None:
            is_traj_run = bool(is_active_run and self._active_motion_mode == "trajectory")
            btn_rq.configure(
                bg=CLR_ACTIVE_ON if is_traj_run else (CLR_BTN_NEUTRAL if is_online_on else CLR_SAFE_OFF),
                fg="white",
                state="normal",
            )
        btn_ps = getattr(self, "btn_pause", None)
        if btn_ps is not None:
            if is_active_run:
                btn_ps.configure(bg=CLR_BYPASS_BG, fg="white", disabledforeground="#cbd5e1", state="normal")
            else:
                btn_ps.configure(bg=CLR_SAFE_OFF, fg="white", disabledforeground="#cbd5e1", state="disabled")
        btn_rs = getattr(self, "btn_resume", None)
        if btn_rs is not None:
            if is_paused:
                btn_rs.configure(bg=CLR_ACCENT_BLUE, fg="white", disabledforeground="#cbd5e1", state="normal")
            else:
                btn_rs.configure(bg=CLR_SAFE_OFF, fg="white", disabledforeground="#cbd5e1", state="disabled")
        btn_hm = getattr(self, "btn_home", None)
        if btn_hm is not None and btn_hm is not getattr(self, "btn_set_home", None):
            is_home_run = bool(is_active_run and self._active_motion_mode == "home")
            btn_hm.configure(
                bg=CLR_ACTIVE_ON if is_home_run else (CLR_BTN_NEUTRAL if is_online_on else CLR_SAFE_OFF),
                fg="white",
                state="normal",
            )
        for idx, b_en in enumerate(getattr(self, "btn_en", ())):
            is_en = bool(self.connected and self.driver_states[idx])
            b_en.configure(bg=CLR_ACTIVE_ON if is_en else CLR_SAFE_OFF, fg="white", state="normal")

    def _preserve_pose_on_disconnect(self, *, persist_to_disk: bool = True) -> None:
        snap = self._capture_laptop_disconnect_snapshot(persist_to_disk=persist_to_disk)
        pose = snap["step_deg"] if (snap is not None and self.theta_sync_source == "STEP") else (
            snap["enc_deg"] if snap is not None else None
        )
        if pose is None and isinstance(self._last_known_pose_deg, (tuple, list)) and len(self._last_known_pose_deg) == 6:
            pose = tuple(float(x) for x in self._last_known_pose_deg)
        if pose is not None and not self._theta_dirty and len(self.ent_theta) == 6 and not self._is_theta_entry_focused():
            for idx, ent in enumerate(self.ent_theta):
                ent.delete(0, tk.END)
                ent.insert(0, f"{pose[idx]:.4f}")

    def _reset_failsafe_state(self) -> None:
        self.on = False
        self.brake_released = False
        self.driver_states = [False] * 6
        self.bypass_warnings = False
        self.homed = False
        self._clear_motion_and_pause_state()
        self.clear_held_seq = None
        self._pause_cleared_until = 0.0
        self.faults = 0
        self.firmware_version = None
        self.app_version = None
        self.pending.clear()
        self.on_pending_seq = None
        self.on_pending = None
        self.brake_pending = None
        self.driver_pending = None
        self.bypass_pending = None
        self.set_home_seq = None
        self._pending_home_is_origin = False
        self.last_status_ts = 0.0
        self.last_ping_ack_ts = 0.0
        self.mcu_cushion_var.set("Đệm MCU: 0 ms")
        self._sync_connection_ui(False)
        self._sync_alarm_leds_ui(None)
        self._sync_control_buttons_ui()

    def _is_link_open(self) -> bool:
        return bool(self.connected and self.link is not None and self.link.is_open)

    def _send_packet(self, kind: int, payload: bytes = b""):
        if not self._is_link_open():
            return None
        try:
            seq = self.link.send(kind, payload)
            if seq is not None and kind != PING:
                self.pending[int(seq)] = (int(kind), time.monotonic())
            return seq
        except Exception as exc:
            self._handle_link_drop(f"Lỗi truyền UART: {exc}")
            return None

    # ------------------------------------------------------------------
    # Khung 1: KẾT NỐI
    # ------------------------------------------------------------------
    def scan_ports(self, silent: bool = False):
        scan_fn = getattr(_proto, "scan_com_ports", None)
        ports = []
        preferred = None
        if callable(scan_fn):
            try:
                info = scan_fn(include_details=True)
                ports = list(info.get("ports") or ())
                preferred = info.get("preferred")
            except Exception as exc:
                if not silent:
                    self._log(f"Không quét được cổng COM: {exc}", "KẾT NỐI")
                return []
        else:
            try:
                lp_mod = _get_list_ports_module()
                items = list(lp_mod.comports())
            except Exception as exc:
                if not silent:
                    self._log(f"Không quét được cổng COM: {exc}", "KẾT NỐI")
                return []
            for item in items:
                dev = str(getattr(item, "device", item))
                desc = str(getattr(item, "description", "") or "").lower()
                ports.append(dev)
                if preferred is None and any(k in desc for k in ("stm", "stlink", "usb", "ch340", "cp210", "uart")):
                    preferred = dev
        self.cmb_port["values"] = ports
        cur = self.port_var.get().strip()
        if ports and (not cur or cur not in ports):
            self.port_var.set(preferred or ports[0])
        if not silent:
            if ports:
                self._log(f"Đã quét {len(ports)} cổng COM: {', '.join(ports)}", "KẾT NỐI")
            else:
                self._log("Không tìm thấy cổng COM nào đang cắm", "KẾT NỐI")
        return ports

    def connect(self, *, query_disconnect_pose: bool = True) -> bool:
        port = self.port_var.get().strip()
        if not port:
            self._log("Chưa chọn cổng COM ở ô (2) để kết nối", "KẾT NỐI")
            return False
        raw_baud = self.ent_baud.get().strip()
        try:
            baud = int(raw_baud)
            if baud <= 0:
                raise ValueError("baud <= 0")
        except ValueError:
            self._log(f"Tốc độ BAUD không hợp lệ ({raw_baud!r}); hãy nhập số nguyên dương (mặc định {DEFAULT_BAUD})", "KẾT NỐI")
            return False
        had_saved_laptop_pose = self._load_saved_laptop_snapshot() is not None
        try:
            if self.link.is_open:
                self.disconnect(silent=True, save_disconnect_pose=False)
            self._reset_failsafe_state()
            now_t = time.monotonic()
            self.link.open(port, baud)
            self.last_ping_ack_ts = now_t
            self._last_ping_tx_ts = now_t
            self._sync_connection_ui(True)
            self._sync_control_buttons_ui()
            self._awaiting_reconnect_pose_dialog = bool(had_saved_laptop_pose)
            if had_saved_laptop_pose or query_disconnect_pose:
                self._send_packet(GET_DISCONNECT_POSE, b"")
            self._update_hw_status_line()
            self._log(f"Đã kết nối {port} @ {baud} bps · chờ STATUS từ STM32", "KẾT NỐI")
            return True
        except Exception as exc:
            self._reset_failsafe_state()
            self._log(f"Không mở được cổng {port} @ {baud} bps: {exc}", "KẾT NỐI")
            return False

    def disconnect(self, silent: bool = False, *, save_disconnect_pose: bool | None = None) -> None:
        self._close_disconnect_pose_dialog()
        persist_flag = (not silent) if save_disconnect_pose is None else bool(save_disconnect_pose)
        if self.connected or (self.link is not None and self.link.is_open):
            self._preserve_pose_on_disconnect(persist_to_disk=persist_flag)
        if self.link is not None and self.link.is_open:
            try:
                self.link.cancel_stream()
                if self.running or self.firmware_moving or self.paused or self.pausing:
                    self.link.send(STOP, b"")
                if self.brake_released or self.on:
                    self.link.send(BRAKE, b"\x00")
            except Exception:
                pass
            self.link.close()
        self.last_target = None
        self.last_actual = None
        self._reset_failsafe_state()
        if not silent:
            self._log("Đã ngắt kết nối COM an toàn; dừng xung, khóa PHANH PB14, tắt ON và EN1..EN6", "KẾT NỐI")

    def toggle_connection(self) -> bool:
        if self._is_link_open() or self.connected:
            self.disconnect(silent=False)
            return False
        return self.connect()

    def _handle_link_drop(self, reason: str) -> None:
        self._preserve_pose_on_disconnect()
        if self.link is not None:
            try:
                self.link.cancel_stream()
                if self.link.is_open:
                    self.link.send(STOP, b"")
                    self.link.send(BRAKE, b"\x00")
            except Exception:
                pass
            self.link.close()
        self.last_target = None
        self.last_actual = None
        self._reset_failsafe_state()
        self._awaiting_reconnect_pose_dialog = self.laptop_disconnect_pose is not None
        self._log(
            f"Mất kết nối STM32 ({reason}) — đã lập tức dừng robot, khóa phanh PB14, lưu góc Laptop và chuyển về CHƯA",
            "KẾT NỐI",
        )

    # ------------------------------------------------------------------
    # Khung 2: QUỸ ĐẠO
    # ------------------------------------------------------------------
    def _on_manual_time_toggled(self) -> None:
        mode = "nhập thời gian tay d1 / d2 / d3 (bỏ trống sẽ tự tính)" if self.manual_time_var.get() else "tự động tính thời gian tối ưu"
        self._log(f"Chế độ T(s): {mode}", "QUỸ ĐẠO")

    def _read_step_mm(self) -> float:
        raw = self.ent_step_mm.get().strip().replace(",", ".")
        if not raw:
            raise ValueError("Ô (4) bước d (mm) đang để trống")
        val = float(raw)
        if not math.isfinite(val) or val <= 0.0:
            raise ValueError(f"Bước d (mm) phải là số dương hữu hạn (nhận {raw!r})")
        return val

    def _read_motor_limits_steps(self):
        v_rps_list = []
        a_rps2_list = []
        for idx in range(6):
            rv = self.ent_v[idx].get().strip().replace(",", ".")
            ra = self.ent_a[idx].get().strip().replace(",", ".")
            if not rv or not ra:
                raise ValueError(f"Thông số v/s hoặc v/s² trục K{idx + 1} đang để trống")
            vv = float(rv)
            aa = float(ra)
            if not math.isfinite(vv) or vv <= 0.0:
                raise ValueError(f"Vận tốc trục K{idx + 1} phải > 0 (nhận {rv!r})")
            if not math.isfinite(aa) or aa <= 0.0:
                raise ValueError(f"Gia tốc trục K{idx + 1} phải > 0 (nhận {ra!r})")
            v_rps_list.append(vv)
            a_rps2_list.append(aa)
        cfg = self.get_advanced_ui_config()
        pprs = cfg["axis_pprs"]
        rates = tuple(v_rps_list[i] * float(pprs[i]) for i in range(6))
        accels = tuple(a_rps2_list[i] * float(pprs[i]) for i in range(6))
        return tuple(v_rps_list), tuple(a_rps2_list), rates, accels

    @staticmethod
    def _load_raw_d2_file(file_path: str) -> dict:
        import numpy as np
        ext = os.path.splitext(file_path)[1].lower()
        if ext == ".csv":
            try:
                from modules import trajectory as _tr_csv
                from modules import trajectory_legacy as _old_csv
                load_csv_fn = getattr(_tr_csv, "load_csv", None)
                to_raw_fn = getattr(_old_csv, "_csv_points_to_raw", None)
                if callable(load_csv_fn) and callable(to_raw_fn):
                    return to_raw_fn(load_csv_fn(file_path))
            except Exception:
                pass
        else:
            try:
                from modules import trajectory_legacy as _old_tr
                doc_fn = getattr(_old_tr, "doc_d1_realtime_excel", None)
                if callable(doc_fn):
                    return doc_fn(file_path)
            except Exception:
                pass
        pts_xyz = []
        pts_rpy = []
        rows_idx = []
        default_rpy = [180.0, 0.0, 0.0]
        sheet_name = "CSV"
        if ext == ".csv":
            with open(file_path, "r", encoding="utf-8-sig", newline="") as fh:
                reader = csv.reader(fh)
                for r_i, row in enumerate(reader, start=1):
                    nums = []
                    for cell in row:
                        s_c = str(cell).strip().replace(",", ".")
                        if not s_c:
                            continue
                        try:
                            nums.append(float(s_c))
                        except ValueError:
                            nums = []
                            break
                    if len(nums) >= 3 and all(math.isfinite(x) for x in nums[:3]):
                        pts_xyz.append(nums[:3])
                        if len(nums) >= 6 and all(math.isfinite(x) for x in nums[3:6]):
                            pts_rpy.append(nums[3:6])
                        else:
                            pts_rpy.append(list(default_rpy))
                        rows_idx.append(r_i)
        else:
            import openpyxl
            wb = openpyxl.load_workbook(file_path, data_only=True, read_only=True)
            try:
                ws = wb["D2"] if "D2" in wb.sheetnames else wb[wb.sheetnames[0]]
                sheet_name = ws.title
                for r_i, row in enumerate(ws.iter_rows(values_only=True), start=1):
                    if not row:
                        continue
                    vals = []
                    for cell in row[:6]:
                        if cell is None or isinstance(cell, bool):
                            vals.append(None)
                        else:
                            try:
                                vals.append(float(str(cell).strip().replace(",", ".")))
                            except ValueError:
                                vals.append(None)
                    if len(vals) >= 3 and all(v is not None and math.isfinite(v) for v in vals[:3]):
                        pts_xyz.append([vals[0], vals[1], vals[2]])
                        if len(vals) >= 6 and all(v is not None and math.isfinite(v) for v in vals[3:6]):
                            pts_rpy.append([vals[3], vals[4], vals[5]])
                        else:
                            pts_rpy.append(list(default_rpy))
                        rows_idx.append(r_i)
            finally:
                wb.close()
        if len(pts_xyz) < 2:
            raise ValueError("File quỹ đạo cần ít nhất 2 điểm tọa độ X, Y, Z hợp lệ")
        p_arr = np.asarray(pts_xyz, dtype=np.float64)
        rpy_arr = np.asarray(pts_rpy, dtype=np.float64)
        r_arr = np.asarray(rows_idx, dtype=np.int64)
        return {
            "worksheet": sheet_name,
            "xyz_columns": (0, 1, 2),
            "P": p_arr,
            "RPY": rpy_arr,
            "input_P": p_arr,
            "input_RPY": rpy_arr,
            "input_rows": r_arr,
            "removed_duplicate_rows": [],
        }

    def import_trajectory(self, file_path: str | None = None) -> bool:
        if file_path is None:
            file_path = filedialog.askopenfilename(
                parent=self.root,
                title="Chọn file Excel / CSV quỹ đạo D2",
                filetypes=[("Excel / CSV", "*.xlsx *.xlsm *.csv"), ("Tất cả tệp", "*.*")],
            )
            if not file_path:
                return False
        if not os.path.isfile(file_path):
            self._log(f"Không tìm thấy file quỹ đạo: {file_path}", "QUỸ ĐẠO")
            return False
        try:
            raw_d2 = self._load_raw_d2_file(file_path)
        except Exception as exc:
            self._log(f"Lỗi đọc file quỹ đạo: {exc}", "QUỸ ĐẠO")
            return False
        self.excel_path = os.path.abspath(file_path)
        self.raw_d2 = raw_d2
        self.checked_points = None
        self.points = None
        self.segments = None
        self.pvt_segments = None
        self.durations = None
        self.trajectory_info = None
        n_pts = len(raw_d2["input_P"])
        self._log(f"Đã nhập quỹ đạo '{os.path.basename(file_path)}' ({n_pts} điểm gốc D2)", "QUỸ ĐẠO")
        return True

    def check_trajectory(self) -> bool:
        if self.raw_d2 is None and not self.excel_path:
            self._log("Chưa nạp file quỹ đạo D2; hãy bấm NHẬP trước khi KIỂM TRA", "QUỸ ĐẠO")
            return False
        try:
            from modules import trajectory as _tr

            spacing = self._read_step_mm()
            if self.raw_d2 is None:
                self.raw_d2 = self._load_raw_d2_file(self.excel_path)
            val_fn = getattr(_tr, "validate_excel_trajectory", None)
            if callable(val_fn):
                res = val_fn(self.raw_d2, spacing_mm=spacing, q_home_deg=Q_HOME_DO)
                self.checked_points = list(res["points"])
                warns = res.get("warnings") or ()
                ws_note = f" ({'; '.join(warns)})" if warns else ""
            else:
                import numpy as np
                from modules.dh_thuan import check_workspace_and_self_collision_batch
                from modules.trajectory_legacy import _bao_loi_ik, giai_ik, tao_d1_theo_buoc

                p_in = self.raw_d2["input_P"]
                rpy_in = self.raw_d2["input_RPY"]
                rows_in = self.raw_d2["input_rows"]
                _, raw_errs, _ = giai_ik(p_in, rpy_in, Q_HOME_DO)
                _bao_loi_ik(None, p_in, raw_errs, [])
                d2_sub = tao_d1_theo_buoc(p_in, rpy_in, rows_in, spacing)
                q_rad, errs, jumps = giai_ik(d2_sub["P"], d2_sub["RPY"], Q_HOME_DO)
                _bao_loi_ik(None, d2_sub["P"], errs, jumps)
                q_deg = np.degrees(q_rad)
                ws_info = check_workspace_and_self_collision_batch(q_rad)
                t_col = np.asarray(d2_sub["t"], dtype=np.float64)
                self.checked_points = [
                    (float(t_col[i]), *(float(q_deg[i, k]) for k in range(6)))
                    for i in range(len(t_col))
                ]
                ws_note = "" if ws_info.get("all_no_self_collision", True) else " (lưu ý gần biên liên đốt)"
            if self.points is None:
                self.points = list(self.checked_points)
            self._log(
                f"KIỂM TRA ĐẠT: {len(self.checked_points)} điểm chia theo d = {spacing:g} mm · nghiệm IK 6-DOF hợp lệ{ws_note}",
                "QUỸ ĐẠO",
            )
            return True
        except Exception as exc:
            self.checked_points = None
            self._log(f"KIỂM TRA KHÔNG ĐẠT: {exc}", "QUỸ ĐẠO")
            return False

    @staticmethod
    def _parse_manual_segment_times(raw_text: str, auto_durations: tuple[float, float, float]):
        txt = raw_text.strip()
        if not txt:
            return auto_durations, True
        if any(sep in txt for sep in (",", "/", ";")):
            parts = [p.strip() for p in re.split(r"[,/;]", txt)]
            if len(parts) != 3:
                raise ValueError("Ô (5) T(s) phải nhập đủ 3 đoạn 'd1, d2, d3' (hoặc để trống để tự tính)")
            resolved = []
            for idx, part in enumerate(parts):
                if not part or part in ("-", "auto", "AUTO"):
                    resolved.append(float(auto_durations[idx]))
                else:
                    val = float(part)
                    if not math.isfinite(val) or val <= 0.0:
                        raise ValueError(f"Thời gian đoạn d{idx + 1} phải > 0 (nhận {part!r})")
                    resolved.append(val)
            return (resolved[0], resolved[1], resolved[2]), False
        tokens = txt.split()
        if len(tokens) == 3:
            vals = []
            for idx, tok in enumerate(tokens):
                if tok in ("-", "auto", "AUTO"):
                    vals.append(float(auto_durations[idx]))
                else:
                    v = float(tok)
                    if not math.isfinite(v) or v <= 0.0:
                        raise ValueError(f"Thời gian đoạn d{idx + 1} phải > 0 (nhận {tok!r})")
                    vals.append(v)
            return (vals[0], vals[1], vals[2]), False
        if len(tokens) == 1:
            tot = float(tokens[0].replace(",", "."))
            if not math.isfinite(tot) or tot <= 0.0:
                raise ValueError(f"Tổng thời gian T(s) phải > 0 (nhận {txt!r})")
            auto_sum = max(1e-9, sum(float(x) for x in auto_durations))
            scale = tot / auto_sum
            return tuple(float(x) * scale for x in auto_durations), False
        raise ValueError("Ô (5) T(s) cần nhập 3 giá trị 'd1 d2 d3' (ví dụ: '2.0, 4.0, 2.0') hoặc để trống để tự tính")

    def _resolve_trajectory_stream_cmd_kind(self) -> int:
        if bool(self.use_pvt_var.get()) and self.pvt_segments:
            if bool(self.use_host_q46_var.get()):
                return PVT_Q46
            if bool(self.use_adaptive_pvt_var.get()):
                return PVT_BATCH
            return PVT
        return MOVE

    @staticmethod
    def _motion_kind_label(cmd_kind: int) -> str:
        if int(cmd_kind) == PVT_Q46:
            return "PVT Q46 (0x2A)"
        if int(cmd_kind) == PVT_BATCH:
            return "PVT BATCH (0x29)"
        if int(cmd_kind) == PVT:
            return "PVT (0x26)"
        return "MOVE (0x04)"

    def compute_trajectory(self) -> bool:
        if self.raw_d2 is None and not self.excel_path:
            self._log("Chưa nạp file quỹ đạo D2; hãy bấm NHẬP trước khi TÍNH", "QUỸ ĐẠO")
            return False
        try:
            from modules import trajectory as _tr

            spacing = self._read_step_mm()
            v_rps, a_rps2, rates, accels = self._read_motor_limits_steps()
            adv_cfg = self.get_advanced_ui_config()
            pprs = adv_cfg["axis_pprs"]
            self.scales = tuple(float(x) for x in step_scales(pprs))
            use_pvt_now = bool(adv_cfg.get("use_pvt_0x26", True))
            if use_pvt_now:
                v_rps_eff = v_rps
                a_rps2_eff = a_rps2
                rates_eff = rates
                accels_eff = accels
                allow_above = True
            else:
                rates_eff = tuple(min(float(r), 50000.0) for r in rates)
                accels_eff = tuple(min(float(a), 20000.0) for a in accels)
                v_rps_eff = tuple(rates_eff[i] / float(pprs[i]) for i in range(6))
                a_rps2_eff = tuple(accels_eff[i] / float(pprs[i]) for i in range(6))
                allow_above = False
            if self.raw_d2 is None:
                self.raw_d2 = self._load_raw_d2_file(self.excel_path)
            use_manual = bool(self.manual_time_var.get())
            raw_seg_txt = self.ent_seg_times.get()
            plan_ui_fn = getattr(_tr, "plan_trajectory_for_ui", None)

            if callable(plan_ui_fn):
                if use_manual and raw_seg_txt.strip():
                    auto_probe = plan_ui_fn(
                        self.raw_d2,
                        spacing_mm=spacing,
                        v_max_rps=v_rps_eff,
                        a_max_rps2=a_rps2_eff,
                        motor_ppr=pprs,
                        manual_timing=False,
                        use_pvt=use_pvt_now,
                        adv_cfg=adv_cfg,
                    )
                    phase_req, used_auto_fb = self._parse_manual_segment_times(
                        raw_seg_txt, tuple(float(x) for x in auto_probe["auto_durations"])
                    )
                    if used_auto_fb:
                        res = auto_probe
                    else:
                        res = plan_ui_fn(
                            self.raw_d2,
                            spacing_mm=spacing,
                            v_max_rps=v_rps_eff,
                            a_max_rps2=a_rps2_eff,
                            motor_ppr=pprs,
                            manual_timing=True,
                            phase_durations=phase_req,
                            use_pvt=use_pvt_now,
                            adv_cfg=adv_cfg,
                        )
                else:
                    res = plan_ui_fn(
                        self.raw_d2,
                        spacing_mm=spacing,
                        v_max_rps=v_rps_eff,
                        a_max_rps2=a_rps2_eff,
                        motor_ppr=pprs,
                        manual_timing=False,
                        use_pvt=use_pvt_now,
                        adv_cfg=adv_cfg,
                    )
                self.points = list(res["points"])
                self.segments = list(res["segments"])
                self.pvt_segments = list(res["pvt_segments"]) if (use_pvt_now and res.get("pvt_segments")) else None
                self.durations = tuple(float(x) for x in res["durations"])
                self.trajectory_info = res["info"]
                mode_note = "thời gian tay" if (use_manual and raw_seg_txt.strip()) else "tự tính thời gian"
                if not use_manual:
                    self.seg_times_var.set(
                        f"{self.durations[0]:.2f}, {self.durations[1]:.2f}, {self.durations[2]:.2f}"
                    )
            else:
                info = {}
                base_points = _tr.excel_cycle(
                    self.excel_path or "D2.xlsx",
                    spacing,
                    steps_per_degree=self.scales,
                    info=info,
                    max_rate=rates_eff,
                    max_accel=accels_eff,
                    allow_above_hardware=allow_above,
                    raw_data=self.raw_d2,
                )
                auto_durs = tuple(float(x) for x in info["optimized_durations"])
                if use_manual:
                    target_durs, used_auto_fallback = self._parse_manual_segment_times(raw_seg_txt, auto_durs)
                else:
                    target_durs, used_auto_fallback = auto_durs, True
                if use_manual and not used_auto_fallback:
                    points, segments, _ = _tr.retime_phases(
                        base_points,
                        auto_durs,
                        target_durs,
                        self.scales,
                        rates_eff,
                        accels_eff,
                        allow_above_hardware=allow_above,
                    )
                    durations = tuple(float(x) for x in target_durs)
                    mode_note = "thời gian tay"
                else:
                    points = base_points
                    segments = info.get("segments") or _tr.to_segments(
                        points,
                        self.scales,
                        max_rate=rates_eff,
                        max_accel=accels_eff,
                        allow_above_hardware=allow_above,
                    )
                    durations = auto_durs
                    mode_note = "tự tính thời gian"
                    if not use_manual:
                        self.seg_times_var.set(f"{durations[0]:.2f}, {durations[1]:.2f}, {durations[2]:.2f}")
                self.points = list(points)
                self.segments = list(segments)
                self.pvt_segments = None
                if use_pvt_now:
                    to_pvt_fn = getattr(_tr, "to_pvt_segments", None)
                    if callable(to_pvt_fn):
                        self.pvt_segments = list(to_pvt_fn(self.points, self.scales, max_rate=rates_eff, max_accel=accels_eff))
                self.durations = durations
                self.trajectory_info = info

            self._last_computed_use_pvt = use_pvt_now
            total_s = float(self.points[-1][0]) if self.points else sum(self.durations)
            cmd_k = self._resolve_trajectory_stream_cmd_kind()
            n_stream = len(self.pvt_segments) if (cmd_k != MOVE and self.pvt_segments) else len(self.segments)
            self._log(
                f"TÍNH QUỸ ĐẠO ĐẠT ({mode_note}): d1={self.durations[0]:.2f}s, d2={self.durations[1]:.2f}s, "
                f"d3={self.durations[2]:.2f}s · Tổng T={total_s:.2f}s · {n_stream} đoạn {self._motion_kind_label(cmd_k)}",
                "QUỸ ĐẠO",
            )
            try:
                res_chk = (self.trajectory_info or {}).get("resonance_check") if isinstance(self.trajectory_info, dict) else None
                if isinstance(res_chk, dict):
                    self._apply_resonance_report(res_chk)
                else:
                    self.run_trajectory_resonance_analysis(silent=True)
                self._refresh_analysis_summary_kpis()
            except Exception:
                pass
            return True
        except Exception as exc:
            self.segments = None
            self.pvt_segments = None
            self.durations = None
            self._log(f"LỖI TÍNH QUỸ ĐẠO: {exc}", "QUỸ ĐẠO")
            return False

    def simulate_trajectory(self):
        pts = self.points or self.checked_points
        if not pts and (self.raw_d2 is not None or self.excel_path):
            if not self.check_trajectory():
                return None
            pts = self.points or self.checked_points
        if not pts:
            self._log("Chưa có dữ liệu quỹ đạo; hãy NHẬP và KIỂM TRA/TÍNH trước khi MÔ PHỎNG", "QUỸ ĐẠO")
            return None
        try:
            from modules.views import show_simulation

            def _on_sim_done():
                self._log("Đã hoàn tất mô phỏng quỹ đạo 3D (không phát xung UART)", "QUỸ ĐẠO")

            win = show_simulation(self.root, pts, _on_sim_done)
            self._log("Đang mở cửa sổ mô phỏng quỹ đạo 3D...", "QUỸ ĐẠO")
            return win
        except Exception as exc:
            self._log(f"Không mở được mô phỏng 3D: {exc}", "QUỸ ĐẠO")
            return None

    def clear_trajectory(self) -> bool:
        if self.running or self.firmware_moving or self.queue_estimate > 0:
            self._log("Không thể XÓA quỹ đạo khi robot đang phát xung chuyển động", "QUỸ ĐẠO")
            return False
        self.excel_path = None
        self.raw_d2 = None
        self.checked_points = None
        self.points = None
        self.segments = None
        self.pvt_segments = None
        self.durations = None
        self.trajectory_info = None
        self.seg_times_var.set("")
        self._log("Đã xóa dữ liệu quỹ đạo khỏi bộ nhớ", "QUỸ ĐẠO")
        return True

    def run_planned_trajectory(self) -> bool:
        """Chạy quỹ đạo đã TÍNH (ủy quyền trực tiếp cho CHẠY QĐ `run_trajectory`)."""
        return self.run_trajectory()

    # ------------------------------------------------------------------
    # Khung 3 & 4: CẢNH BÁO & ĐIỀU KHIỂN (An toàn PB14 Fail-Safe, 0 UART khi offline)
    # ------------------------------------------------------------------
    def toggle_bypass(self) -> bool:
        if not self._is_link_open():
            self._log("Chưa kết nối COM: không gửi lệnh BỎ QUA cảnh báo", "CẢNH BÁO")
            return False
        if self.running or self.firmware_moving or self.queue_estimate > 0:
            self._log("Đợi robot dừng hẳn trước khi đổi chế độ BỎ QUA cảnh báo", "CẢNH BÁO")
            return False
        requested = not self.bypass_warnings
        seq = self._send_packet(BYPASS, b"\x01" if requested else b"\x00")
        if seq is None:
            return False
        self.bypass_pending = (int(seq), requested)
        self._log(f"Đã gửi lệnh {'BỎ QUA' if requested else 'KHÔI PHỤC'} cảnh báo ALM (seq {seq})", "CẢNH BÁO")
        return True

    def toggle_brake(self) -> bool:
        if not self._is_link_open():
            self.brake_released = False
            self._sync_control_buttons_ui()
            self._log("Chưa kết nối COM: giữ PHANH ở trạng thái KHÓA an toàn (PB14 fail-safe)", "PHANH PB14")
            return False
        was_paused = bool(self.paused or self.pausing)
        if not was_paused and (self.running or self.firmware_moving or self.queue_estimate > 0):
            self._log("Chặn đóng/nhả PHANH khi đang phát xung chuyển động", "PHANH PB14")
            return False
        requested = not self.brake_released
        if not requested:
            self._clear_motion_and_pause_state()
            self._pause_cleared_until = time.monotonic() + 0.6
            if self.on:
                self.on = False
                self.on_pending_seq = None
                self.on_pending = None
                self._send_packet(ARM, b"\x00")
        seq = self._send_packet(BRAKE, b"\x01" if requested else b"\x00")
        if seq is None:
            self._sync_control_buttons_ui()
            return False
        self.brake_released = requested
        self.brake_pending = (int(seq), requested)
        self._sync_control_buttons_ui()
        self._log(f"Đã gửi lệnh {'MỞ' if requested else 'KHÓA'} PHANH PB14 (seq {seq})", "PHANH PB14")
        return True

    def toggle_on(self) -> bool:
        if not self._is_link_open():
            self.on = False
            self._clear_motion_and_pause_state()
            self._sync_control_buttons_ui()
            self._log("Chưa kết nối COM: không gửi lệnh ON", "ĐIỀU KHIỂN")
            return False
        requested = not self.on
        if requested and not self.brake_released:
            self.on = False
            self._sync_control_buttons_ui()
            self._log("CHẶN BẬT ON: Phanh (PB14) đang KHÓA — hãy bấm mở PHANH trước!", "ĐIỀU KHIỂN")
            return False
        prev_on = bool(self.on)
        if not requested:
            self._clear_motion_and_pause_state()
            self._pause_cleared_until = time.monotonic() + 0.6
        seq = self._send_packet(ARM, b"\x01" if requested else b"\x00")
        if seq is None:
            if not requested:
                self.on = False
            self._sync_control_buttons_ui()
            return False
        self.on = requested
        self.on_pending_seq = int(seq)
        self.on_pending = (int(seq), bool(requested), prev_on)
        self._sync_control_buttons_ui()
        self._log(f"Đã gửi lệnh {'BẬT' if requested else 'TẮT'} hệ thống ON (seq {seq})", "ĐIỀU KHIỂN")
        return True

    def toggle_driver(self, axis_idx: int) -> bool:
        if not (0 <= int(axis_idx) < 6):
            return False
        if not self._is_link_open():
            self._sync_control_buttons_ui()
            self._log(f"Chưa kết nối COM: không gửi lệnh EN{axis_idx + 1}", "ĐIỀU KHIỂN")
            return False
        if self.running or self.firmware_moving or self.queue_estimate > 0:
            self._log("Đợi robot dừng hẳn trước khi đổi trạng thái EN driver", "ĐIỀU KHIỂN")
            return False
        prev_states = list(self.driver_states)
        proposed = list(self.driver_states)
        proposed[axis_idx] = not proposed[axis_idx]
        mask = sum((1 << i) for i in range(6) if proposed[i])
        seq = self._send_packet(ENABLE, bytes([mask]))
        if seq is None:
            return False
        self.driver_states = proposed
        self.driver_pending = (int(seq), prev_states)
        self._sync_control_buttons_ui()
        self._log(
            f"Đã gửi lệnh EN{axis_idx + 1} -> {'BẬT' if proposed[axis_idx] else 'TẮT'} (mask=0x{mask:02X}, seq {seq})",
            "ĐIỀU KHIỂN",
        )
        return True

    def set_home_origin(self) -> bool:
        """SÉT GỐC (Mục 21.4 image12): Đặt mốc gốc chuẩn HOME_ANGLE = (0, 90, 0, 0, -90, 0)° xuống STM32."""
        if not self._is_link_open():
            self._log("Chưa kết nối COM: không gửi lệnh SÉT GỐC xuống STM32", "ĐIỀU KHIỂN")
            return False
        if self.running or self.paused or self.pausing or self.firmware_moving or self.queue_estimate > 0:
            self._log("Chưa SÉT GỐC: robot đang chạy hoặc đang tạm dừng chuyển động", "ĐIỀU KHIỂN")
            return False
        if not self.brake_released or not self.on:
            self._log("Chưa SÉT GỐC: hãy mở PHANH + bật EN + bật ON trước khi đặt gốc", "ĐIỀU KHIỂN")
            return False
        blocking_faults = self.faults if not self.bypass_warnings else (self.faults & ~0x3F)
        if blocking_faults:
            self._log("Chưa SÉT GỐC: đang có cảnh báo ALM/E-STOP chưa xử lý", "ĐIỀU KHIỂN")
            return False
        home_steps = tuple(int(round(HOME_ANGLE[i] * self.scales[i])) for i in range(6))
        home_pl_fn = getattr(_proto, "home_payload", None)
        payload = home_pl_fn(home_steps) if callable(home_pl_fn) else struct.pack("<6i", *home_steps)
        seq = self._send_packet(HOME, payload)
        if seq is None:
            return False
        self.set_home_seq = int(seq)
        self._pending_home_steps = home_steps
        self._pending_home_angles = HOME_ANGLE
        self._pending_home_is_origin = True
        self._log(
            f"Đã gửi SÉT GỐC ({', '.join(f'{v:g}' for v in HOME_ANGLE)})° (HOME 24-byte, seq {seq}) tới STM32",
            "ĐIỀU KHIỂN",
        )
        return True

    def run_trajectory(self) -> bool:
        """CHẠY QĐ (Mục 21.4 image13): Phát xung chạy quỹ đạo đã TÍNH trên robot thật."""
        if not self._is_link_open():
            self._log("Chưa kết nối COM: không phát xung CHẠY QĐ khi chưa kết nối", "ĐIỀU KHIỂN")
            return False
        if self.running or self.paused or self.pausing or self.firmware_moving or self.queue_estimate > 0:
            self._log("Robot đang phát xung hoặc đang tạm dừng; hãy đợi xong hoặc TIẾP TỤC", "ĐIỀU KHIỂN")
            return False
        want_pvt = bool(self.use_pvt_var.get())
        need_recompute = (
            (not self.segments and not self.pvt_segments)
            or (want_pvt and not self.pvt_segments and (self.raw_d2 is not None or self.excel_path is not None))
            or (not want_pvt and self._last_computed_use_pvt is True and (self.raw_d2 is not None or self.excel_path is not None))
        )
        if need_recompute:
            if self.raw_d2 is not None or self.excel_path:
                if not self.compute_trajectory():
                    return False
            else:
                self._log("Chưa có quỹ đạo đã TÍNH; hãy bấm NHẬP và TÍNH trước khi CHẠY QĐ", "ĐIỀU KHIỂN")
                return False
        if not self.brake_released:
            self._log("CHẶN CHẠY QĐ: Phanh (PB14) đang KHÓA — hãy mở PHANH trước", "ĐIỀU KHIỂN")
            return False
        if not self.on:
            self._log("CHẶN CHẠY QĐ: Hệ thống chưa bật ON", "ĐIỀU KHIỂN")
            return False
        if not self.homed:
            self._log("CHẶN CHẠY QĐ: Chưa xác lập gốc tọa độ — hãy bấm SÉT GỐC hoặc LƯU GÓC trước", "ĐIỀU KHIỂN")
            return False
        blocking_faults = self.faults if not self.bypass_warnings else (self.faults & ~0x3F)
        if blocking_faults:
            self._log("CHẶN CHẠY QĐ: Đang có cảnh báo ALM/E-STOP chưa bỏ qua", "ĐIỀU KHIỂN")
            return False
        cmd_kind = self._resolve_trajectory_stream_cmd_kind()
        stream_segs = list(self.pvt_segments) if (cmd_kind != MOVE and self.pvt_segments) else list(self.segments or ())
        if not stream_segs:
            self._log("Chưa có đoạn xung hợp lệ để phát; hãy bấm TÍNH lại", "ĐIỀU KHIỂN")
            return False
        seq = self._send_packet(ARM, b"\x01")
        if seq is None:
            return False
        self.arm_seq = int(seq)
        self._pending_motion_segments = stream_segs
        self._pending_motion_cmd_kind = cmd_kind
        self._planned_home_from_steps = None
        self._active_motion_mode = "trajectory"
        self._live_chart_history.clear()
        self._live_chart_t0 = None
        self.running = True
        self.paused = False
        self.pausing = False
        self._pause_latched_until = 0.0
        self._sync_control_buttons_ui()
        self._log(
            f"Bắt đầu CHẠY QĐ ({len(stream_segs)} đoạn {self._motion_kind_label(cmd_kind)}, ARM seq {seq})",
            "ĐIỀU KHIỂN",
        )
        return True

    def _pack_pause_caps_payload(self) -> bytes:
        try:
            _, _, _, accels = self._read_motor_limits_steps()
        except Exception:
            accels = (4000.0,) * 6
        clamped = tuple(min(20000, max(1, int(round(float(a))))) for a in accels)
        pause_pl_fn = getattr(_proto, "pause_payload", None)
        if callable(pause_pl_fn):
            try:
                return pause_pl_fn(clamped)
            except Exception:
                pass
        return struct.pack("<6I", *clamped)

    def pause_motion(self) -> bool:
        """TẠM DỪNG (Mục 21.4 image14): Tạm dừng mềm chuyển động đang chạy (giữ nguyên phiên & phanh mở)."""
        if not self._is_link_open():
            self._log("Chưa kết nối COM: không gửi lệnh TẠM DỪNG", "ĐIỀU KHIỂN")
            return False
        if not self.on or not self.brake_released:
            self._sync_control_buttons_ui()
            self._log("Chỉ TẠM DỪNG khi hệ thống đang bật ON và mở PHANH", "ĐIỀU KHIỂN")
            return False
        if (not self.running and not self.firmware_moving) or self.paused or self.pausing:
            self._sync_control_buttons_ui()
            self._log("Chỉ TẠM DỪNG khi robot đang chạy quỹ đạo hoặc chạy tay", "ĐIỀU KHIỂN")
            return False
        self._pause_cleared_until = 0.0
        self.link.set_paused(True)
        payload = self._pack_pause_caps_payload()
        seq = self._send_packet(PAUSE, payload)
        if seq is None:
            self.link.set_paused(False)
            self._sync_control_buttons_ui()
            return False
        self.pause_seq = int(seq)
        self.resume_seq = None
        self.pausing = True
        self._pause_latched_until = time.monotonic() + 0.5
        self._sync_control_buttons_ui()
        self._log(f"Đã gửi lệnh TẠM DỪNG chuyển động tại chỗ (PAUSE seq {seq})", "ĐIỀU KHIỂN")
        return True

    def resume_motion(self) -> bool:
        """TIẾP TỤC (Mục 21.4 image15): Tiếp tục phát xung hành trình đang tạm dừng từ vị trí hiện tại."""
        if not self._is_link_open():
            self._log("Chưa kết nối COM: không gửi lệnh TIẾP TỤC", "ĐIỀU KHIỂN")
            return False
        if not self.paused and not self.pausing:
            self._sync_control_buttons_ui()
            self._log("Chưa có chuyển động đang tạm dừng để TIẾP TỤC", "ĐIỀU KHIỂN")
            return False
        if not self.brake_released or not self.on:
            self._clear_motion_and_pause_state()
            self._sync_control_buttons_ui()
            self._log("CHẶN TIẾP TỤC: Cần giữ mở PHANH (PB14) và bật ON", "ĐIỀU KHIỂN")
            return False
        blocking_faults = self.faults if not self.bypass_warnings else (self.faults & ~0x3F)
        if blocking_faults:
            self._log("CHẶN TIẾP TỤC: Đang có cảnh báo ALM/E-STOP chưa xử lý", "ĐIỀU KHIỂN")
            return False
        seq = self._send_packet(RESUME, b"")
        if seq is None:
            return False
        self.resume_seq = int(seq)
        self.pause_seq = None
        self._pause_latched_until = 0.0
        self._log(f"Đã gửi lệnh TIẾP TỤC chuyển động (RESUME seq {seq})", "ĐIỀU KHIỂN")
        return True

    def return_home(self) -> bool:
        """HOME (Về Home — Mục 21.4): Chạy mượt robot từ góc hiện tại về góc chuẩn HOME_ANGLE = (0, 90, 0, 0, -90, 0)°."""
        if not self._is_link_open():
            self._log("Chưa kết nối COM: không phát xung về HOME khi chưa kết nối", "ĐIỀU KHIỂN")
            return False
        was_paused = bool(self.paused or self.pausing)
        if not was_paused and (self.running or self.firmware_moving or self.queue_estimate > 0):
            self._log("Robot đang phát xung; hãy TẠM DỪNG hoặc đợi xong trước khi về HOME", "ĐIỀU KHIỂN")
            return False
        if not self.brake_released:
            self._log("CHẶN VỀ HOME: Phanh (PB14) đang KHÓA — hãy mở PHANH trước", "ĐIỀU KHIỂN")
            return False
        if not self.on:
            self._log("CHẶN VỀ HOME: Hệ thống chưa bật ON", "ĐIỀU KHIỂN")
            return False
        if not self.homed:
            self._log("CHẶN VỀ HOME: Chưa xác lập gốc tọa độ — hãy bấm SÉT GỐC hoặc LƯU GÓC trước", "ĐIỀU KHIỂN")
            return False
        blocking_faults = self.faults if not self.bypass_warnings else (self.faults & ~0x3F)
        if blocking_faults:
            self._log("CHẶN VỀ HOME: Đang có cảnh báo ALM/E-STOP chưa bỏ qua", "ĐIỀU KHIỂN")
            return False
        if was_paused:
            self._clear_motion_and_pause_state()
            self._pause_cleared_until = time.monotonic() + 0.6
            ch_seq = self._send_packet(CLEAR_HELD, b"")
            if ch_seq is None:
                self._sync_control_buttons_ui()
                return False
            self.clear_held_seq = int(ch_seq)
            self._sync_control_buttons_ui()
            self._log(
                f"Đã hủy hành trình đang TẠM DỪNG (CLEAR_HELD seq {ch_seq}, giữ ON & PHANH mở) để về HOME",
                "ĐIỀU KHIỂN",
            )
        try:
            from modules.manual import plan_manual

            _, _, rates, accels = self._read_motor_limits_steps()
            safe_rates = tuple(min(float(r), 50000.0) for r in rates)
            safe_accels = tuple(min(float(a), 20000.0) for a in accels)
            if isinstance(self.last_target, (tuple, list)) and len(self.last_target) == 6:
                cur_q = [
                    float(self.last_target[i])
                    if int(round(float(self.last_target[i]) * self.scales[i])) == int(self.commanded[i])
                    else (float(self.commanded[i]) / self.scales[i])
                    for i in range(6)
                ]
            else:
                cur_q = [float(self.commanded[i]) / self.scales[i] for i in range(6)]
            home_steps = tuple(int(round(HOME_ANGLE[i] * self.scales[i])) for i in range(6))
            cur_steps = tuple(int(self.commanded[i]) for i in range(6))
            if cur_steps == home_steps:
                if not self._is_theta_entry_focused():
                    for idx, ent in enumerate(self.ent_theta):
                        ent.delete(0, tk.END)
                        ent.insert(0, f"{HOME_ANGLE[idx]:g}")
                    self._theta_dirty = False
                self._sync_control_buttons_ui()
                self._log("Robot đã đứng sẵn tại vị trí gốc HOME (0, 90, 0, 0, -90, 0)° — Đã ở vị trí HOME", "ĐIỀU KHIỂN")
                return True
            vmax_deg = [min(360.0, max(1.0, safe_rates[i] / self.scales[i])) for i in range(6)]
            amax_deg = [min(1000.0, max(1.0, safe_accels[i] / self.scales[i])) for i in range(6)]
            pts, segs = plan_manual(
                cur_q,
                list(HOME_ANGLE),
                self.scales,
                vmax_deg,
                amax_deg,
                motor_rate_steps=safe_rates,
                motor_accel_steps=safe_accels,
                allow_above_hardware=False,
            )
            if not segs:
                if not self._is_theta_entry_focused():
                    for idx, ent in enumerate(self.ent_theta):
                        ent.delete(0, tk.END)
                        ent.insert(0, f"{HOME_ANGLE[idx]:g}")
                    self._theta_dirty = False
                self._sync_control_buttons_ui()
                self._log("Robot đã đứng sẵn tại vị trí gốc HOME (0, 90, 0, 0, -90, 0)°", "ĐIỀU KHIỂN")
                return True
            seq = self._send_packet(ARM, b"\x01")
            if seq is None:
                self._sync_control_buttons_ui()
                return False
            self.points = list(pts)
            self.segments = list(segs)
            self.arm_seq = int(seq)
            self._pending_motion_segments = list(segs)
            self._pending_motion_cmd_kind = MOVE
            self._planned_home_from_steps = cur_steps
            self._active_motion_mode = "home"
            self._live_chart_history.clear()
            self._live_chart_t0 = None
            self.running = True
            self.paused = False
            self.pausing = False
            self._pause_latched_until = 0.0
            self._sync_control_buttons_ui()
            self._log(
                f"Bắt đầu về HOME (0, 90, 0, 0, -90, 0)° ({len(segs)} đoạn MOVE, ARM seq {seq})",
                "ĐIỀU KHIỂN",
            )
            return True
        except Exception as exc:
            self._log(f"Lỗi lập lịch về HOME: {exc}", "ĐIỀU KHIỂN")
            self._sync_control_buttons_ui()
            return False

    go_home = return_home

    # ------------------------------------------------------------------
    # Khung 5: THÔNG SỐ
    # ------------------------------------------------------------------
    def apply_preset(self, name: str, values=None, *, reset_step_d: bool = False) -> bool:
        if self.running or self.firmware_moving:
            self._log("Không đổi preset thông số khi robot đang chạy", "THÔNG SỐ")
            return False
        name_u = str(name or "").strip().upper()
        if values == "SAFE_DEFAULT" or name_u in ("MẶC ĐỊNH", "MAC DINH", "DEFAULT"):
            v_vals = DEFAULT_SAFE_V_RPS
            a_vals = DEFAULT_SAFE_A_RPS2
            if reset_step_d:
                self.step_mm_var.set("2")
                reset_step_d = False
        else:
            preset_d = None
            try:
                from modules import thong_so_robot as _tsr
                get_pr_fn = getattr(_tsr, "get_limit_preset", None)
                if callable(get_pr_fn):
                    preset_d = get_pr_fn(name)
            except Exception:
                preset_d = None
            if isinstance(preset_d, dict) and "v_rps" in preset_d and "a_rps2" in preset_d:
                v_vals = tuple(float(x) for x in preset_d["v_rps"])
                a_vals = tuple(float(x) for x in preset_d["a_rps2"])
                if reset_step_d and preset_d.get("spacing_mm") is not None:
                    self.step_mm_var.set(f"{float(preset_d['spacing_mm']):g}")
                    reset_step_d = False
            elif values == "NEMA23_45V":
                v_vals = tuple(float(x) for x in SAFE_MOTOR_RPS_45V)
                a_vals = tuple(float(x) for x in SAFE_MOTOR_ACCEL_RPS2_45V)
            else:
                v_vals = (float(values[0]),) * 6
                a_vals = (float(values[1]),) * 6
        for idx in range(6):
            self.ent_v[idx].delete(0, tk.END)
            self.ent_v[idx].insert(0, f"{v_vals[idx]:g}")
            self.ent_a[idx].delete(0, tk.END)
            self.ent_a[idx].insert(0, f"{a_vals[idx]:g}")
        if reset_step_d:
            self.step_mm_var.set("2")
        self._log(
            f"Đã áp dụng preset '{name}': v/s = ({', '.join(f'{x:g}' for x in v_vals)}), "
            f"v/s² = ({', '.join(f'{x:g}' for x in a_vals)})",
            "THÔNG SỐ",
        )
        return True

    def copy_k1_limits(self) -> bool:
        if self.running or self.firmware_moving:
            self._log("Không sao chép thông số khi robot đang chạy", "THÔNG SỐ")
            return False
        v1 = self.ent_v[0].get().strip().replace(",", ".")
        a1 = self.ent_a[0].get().strip().replace(",", ".")
        try:
            from modules import thong_so_robot as _tsr
            cp_fn = getattr(_tsr, "copy_k1_limits", None)
            if callable(cp_fn):
                cp_fn(v1, a1)
            else:
                vf = float(v1)
                af = float(a1)
                if not (math.isfinite(vf) and vf > 0.0 and math.isfinite(af) and af > 0.0):
                    raise ValueError("v/s và v/s² phải > 0")
        except Exception:
            self._log("Hãy nhập v/s và v/s² dương hợp lệ cho trục K1 trước khi bấm CHÉP K1->6", "THÔNG SỐ")
            return False
        for idx in range(1, 6):
            self.ent_v[idx].delete(0, tk.END)
            self.ent_v[idx].insert(0, v1)
            self.ent_a[idx].delete(0, tk.END)
            self.ent_a[idx].insert(0, a1)
        self._log(f"Đã sao chép K1 (v={v1} v/s, a={a1} v/s²) sang K2..K6", "THÔNG SỐ")
        return True

    # ------------------------------------------------------------------
    # Khung 6: CHẠY TAY (-/+, LƯU GÓC Mục 20, CHẠY)
    # ------------------------------------------------------------------
    def _parse_theta_entries(self, angles_deg=None) -> tuple[float, ...]:
        vals = []
        if angles_deg is not None:
            seq_in = list(angles_deg)
            if len(seq_in) != 6:
                raise ValueError(f"Cần đủ 6 góc khớp K1..K6 (nhận {len(seq_in)})")
            for idx, item in enumerate(seq_in):
                if isinstance(item, bool):
                    raise ValueError(f"Góc trục K{idx + 1} không hợp lệ ({item!r})")
                fv = float(str(item).strip().replace(",", ".")) if isinstance(item, str) else float(item)
                vals.append(fv)
        else:
            for idx, ent in enumerate(self.ent_theta):
                raw = ent.get().strip().replace(",", ".")
                if not raw:
                    raise ValueError(f"Ô góc θ trục K{idx + 1} đang để trống")
                try:
                    fv = float(raw)
                except ValueError as exc:
                    raise ValueError(f"Ô góc θ trục K{idx + 1} không hợp lệ ({raw!r})") from exc
                vals.append(fv)
        for idx, fv in enumerate(vals):
            if not math.isfinite(fv):
                raise ValueError(f"Góc trục K{idx + 1} không hữu hạn ({fv!r})")
            lo = float(Q_MIN_DO[idx])
            hi = float(Q_MAX_DO[idx])
            if not (lo <= fv <= hi):
                raise ValueError(f"Góc trục K{idx + 1} = {fv:.4f}° vượt giới hạn [{lo:g}°, {hi:g}°]")
        return tuple(vals)

    def _read_joint_jog_step_deg(self) -> float:
        ent = getattr(self, "ent_jog_step_deg", None)
        raw = (ent.get() if ent is not None else self.jog_step_deg_var.get()).strip().replace(",", ".")
        if not raw:
            raise ValueError("Ô bước nhảy góc (°) phía trên cột -/+ đang để trống")
        try:
            val = float(raw)
        except ValueError as exc:
            raise ValueError(f"Bước nhảy góc (°) không hợp lệ ({raw!r})") from exc
        if not math.isfinite(val) or val <= 0.0 or val > 360.0:
            raise ValueError(f"Bước nhảy góc (°) phải là số thực dương trong (0, 360] (nhận {raw!r})")
        self.jog_step_deg = val
        return val

    def _get_current_robot_angles_deg(self) -> tuple[float, ...]:
        if isinstance(self.last_target, (tuple, list)) and len(self.last_target) == 6:
            return tuple(
                float(self.last_target[i])
                if int(round(float(self.last_target[i]) * self.scales[i])) == int(self.commanded[i])
                else (float(self.commanded[i]) / self.scales[i])
                for i in range(6)
            )
        if isinstance(self.commanded, (tuple, list)) and len(self.commanded) == 6:
            return tuple(float(self.commanded[i]) / float(self.scales[i]) for i in range(6))
        return HOME_ANGLE

    def jog_joint_step(self, axis_idx: int, direction: float) -> bool:
        """Bấm - / + trên K1..K6: đọc bước góc (°) và CHẠY ROBOT NGAY LẬP TỨC từ góc hiện tại (không phụ thuộc ô θ (°))."""
        if not (0 <= int(axis_idx) < 6):
            return False
        try:
            step_deg = self._read_joint_jog_step_deg()
        except ValueError as exc:
            self._log(f"Không thể Jog khớp K{int(axis_idx) + 1}: {exc}", "CHẠY TAY")
            return False
        cur_q = self._get_current_robot_angles_deg()
        delta = step_deg if float(direction) >= 0.0 else -step_deg
        lo = float(Q_MIN_DO[axis_idx])
        hi = float(Q_MAX_DO[axis_idx])
        new_ki = max(lo, min(hi, float(cur_q[axis_idx]) + delta))
        target_q = tuple(
            new_ki if i == axis_idx else max(float(Q_MIN_DO[i]), min(float(Q_MAX_DO[i]), float(cur_q[i])))
            for i in range(6)
        )
        return self.run_manual_angles(target_angles=target_q)

    nudge_joint_angle = jog_joint_step

    def save_current_angle_as_origin(self, angles_deg=None) -> bool:
        """LƯU GÓC (Mục 20): Đặt 6 góc K1..K6 đang đứng làm tọa độ hiện tại và mốc Encoder cho STM32."""
        try:
            q_cur = self._parse_theta_entries(angles_deg)
        except ValueError as exc:
            self._log(f"Không thể LƯU GÓC: {exc}", "CHẠY TAY")
            return False
        if not self._is_link_open():
            self._log("Chưa kết nối COM: không gửi lệnh LƯU GÓC xuống STM32", "CHẠY TAY")
            return False
        if self.running or self.firmware_moving or self.queue_estimate > 0:
            self._log("Chưa LƯU GÓC: robot đang chạy hoặc còn lệnh trong hàng đợi", "CHẠY TAY")
            return False
        if not self.brake_released or not self.on:
            self._log("Chưa LƯU GÓC: hãy mở PHANH + bật EN + bật ON trước khi đồng bộ góc", "CHẠY TAY")
            return False
        blocking_faults = self.faults if not self.bypass_warnings else (self.faults & ~0x3F)
        if blocking_faults:
            self._log("Chưa LƯU GÓC: đang có cảnh báo ALM/E-STOP chưa xử lý", "CHẠY TAY")
            return False
        conv_fn = getattr(_proto, "angles_to_origin_steps", None)
        home_pl_fn = getattr(_proto, "home_payload", None)
        if callable(conv_fn) and callable(home_pl_fn):
            q_cur, origin_steps = conv_fn(q_cur, scales=self.scales, validate_limits=True)
            payload = home_pl_fn(origin_steps)
        else:
            origin_steps = tuple(int(round(q_cur[i] * self.scales[i])) for i in range(6))
            payload = struct.pack("<6i", *origin_steps)
        seq = self._send_packet(HOME, payload)
        if seq is None:
            return False
        self.set_home_seq = int(seq)
        self._pending_home_steps = origin_steps
        self._pending_home_angles = q_cur
        self._pending_home_is_origin = False
        q_fmt = ", ".join(f"{v:.4f}" for v in q_cur)
        self._log(f"Đã gửi LƯU GÓC ({q_fmt})° (HOME 24-byte, seq {seq}) tới STM32", "CHẠY TAY")
        return True

    def run_manual_angles(self, target_angles=None) -> bool:
        """CHẠY: Lập quỹ đạo mượt và phát xung tới bộ 6 góc khớp θ (°) trong khung CHẠY TAY."""
        try:
            target_q = self._parse_theta_entries(target_angles)
        except ValueError as exc:
            self._log(f"Không thể CHẠY TAY: {exc}", "CHẠY TAY")
            return False
        if not self._is_link_open():
            self._log("Chưa kết nối COM: không phát xung UART khi chưa kết nối", "CHẠY TAY")
            return False
        if self.running or self.paused or self.pausing or self.firmware_moving or self.queue_estimate > 0:
            self._log("Robot đang bận phát xung hoặc đang tạm dừng; hãy đợi hành trình hiện tại kết thúc", "CHẠY TAY")
            return False
        if not self.brake_released:
            self._log("CHẶN CHẠY: Phanh (PB14) đang KHÓA — hãy mở PHANH trước", "CHẠY TAY")
            return False
        if not self.on:
            self._log("CHẶN CHẠY: Hệ thống chưa bật ON", "CHẠY TAY")
            return False
        if not self.homed:
            self._log("CHẶN CHẠY: Chưa xác lập gốc tọa độ — hãy bấm LƯU GÓC trước", "CHẠY TAY")
            return False
        blocking_faults = self.faults if not self.bypass_warnings else (self.faults & ~0x3F)
        if blocking_faults:
            self._log("CHẶN CHẠY: Đang có cảnh báo ALM/E-STOP chưa bỏ qua", "CHẠY TAY")
            return False
        try:
            from modules.manual import plan_manual

            _, _, rates, accels = self._read_motor_limits_steps()
            safe_rates = tuple(min(float(r), 50000.0) for r in rates)
            safe_accels = tuple(min(float(a), 20000.0) for a in accels)
            if isinstance(self.last_target, (tuple, list)) and len(self.last_target) == 6:
                cur_q = [
                    float(self.last_target[i])
                    if int(round(float(self.last_target[i]) * self.scales[i])) == int(self.commanded[i])
                    else (float(self.commanded[i]) / self.scales[i])
                    for i in range(6)
                ]
            else:
                cur_q = [float(self.commanded[i]) / self.scales[i] for i in range(6)]
            target_steps = tuple(int(round(float(target_q[i]) * self.scales[i])) for i in range(6))
            cur_steps = tuple(int(self.commanded[i]) for i in range(6))
            if cur_steps == target_steps:
                self._log("Robot đã đứng sẵn tại đúng bộ góc đích θ (°)", "CHẠY TAY")
                return True
            vmax_deg = [min(360.0, max(1.0, safe_rates[i] / self.scales[i])) for i in range(6)]
            amax_deg = [min(1000.0, max(1.0, safe_accels[i] / self.scales[i])) for i in range(6)]
            pts, segs = plan_manual(
                cur_q,
                list(target_q),
                self.scales,
                vmax_deg,
                amax_deg,
                motor_rate_steps=safe_rates,
                motor_accel_steps=safe_accels,
                allow_above_hardware=False,
            )
            if not segs:
                self._log("Robot đã đứng sẵn tại đúng bộ góc đích θ (°)", "CHẠY TAY")
                return True
            seq = self._send_packet(ARM, b"\x01")
            if seq is None:
                return False
            self.points = list(pts)
            self.segments = list(segs)
            self.arm_seq = int(seq)
            self._pending_motion_segments = list(segs)
            self._pending_motion_cmd_kind = MOVE
            self._planned_home_from_steps = None
            self._active_motion_mode = "manual"
            self._live_chart_history.clear()
            self._live_chart_t0 = None
            self.running = True
            self.paused = False
            self.pausing = False
            self._pause_latched_until = 0.0
            self._sync_control_buttons_ui()
            t_fmt = ", ".join(f"{v:.2f}" for v in target_q)
            self._log(f"Bắt đầu CHẠY TAY tới ({t_fmt})° ({len(segs)} đoạn MOVE, ARM seq {seq})", "CHẠY TAY")
            return True
        except Exception as exc:
            self._log(f"Lỗi lập lịch CHẠY TAY: {exc}", "CHẠY TAY")
            return False

    def _resolve_jog_seed_angles_deg(self) -> tuple[float, ...]:
        if isinstance(self.last_target, (tuple, list)) and len(self.last_target) == 6:
            return tuple(float(x) for x in self.last_target)
        if self._is_link_open() and self.homed and isinstance(self.commanded, (tuple, list)) and len(self.commanded) == 6:
            return tuple(float(self.commanded[i]) / float(self.scales[i]) for i in range(6))
        try:
            return self._parse_theta_entries()
        except ValueError:
            return HOME_ANGLE

    def jog_tcp(self, axis_name: str, sign: float = 1.0) -> bool:
        """Nút Jog TCP/Bút (-X..+Z theo Δmm; -R..+Yw theo Δ°): FK -> dịch TCP -> IK nhánh gần nhất -> chạy tay mượt."""
        ax = str(axis_name).strip().lower()
        sgn = 1.0 if float(sign) >= 0.0 else -1.0
        try:
            if ax in ("x", "y", "z"):
                raw_mm = self.cart_jog_step_mm_var.get().strip().replace(",", ".")
                step_mm = float(raw_mm)
                if not math.isfinite(step_mm) or not (0.05 <= step_mm <= 50.0):
                    raise ValueError("Bước Jog Δmm phải nằm trong [0.05, 50.0] mm")
                return self.jog_cartesian_openloop(**{f"d{ax}_mm": sgn * step_mm})
            if ax in ("roll", "pitch", "yaw", "r", "p", "yw"):
                canon = {"r": "roll", "p": "pitch", "yw": "yaw"}.get(ax, ax)
                raw_deg = self.cart_jog_step_deg_var.get().strip().replace(",", ".")
                step_deg = float(raw_deg)
                if not math.isfinite(step_deg) or not (0.1 <= step_deg <= 30.0):
                    raise ValueError("Bước Jog Δ° phải nằm trong [0.1, 30.0] độ")
                return self.jog_cartesian_openloop(**{f"d{canon}_deg": sgn * step_deg})
            raise ValueError(f"Trục Jog TCP không hợp lệ: {axis_name!r}")
        except Exception as exc:
            self._log(f"Không thể Jog TCP/Bút: {exc}", "CHẠY TAY")
            return False

    def jog_cartesian_openloop(
        self,
        dx_mm: float = 0.0,
        dy_mm: float = 0.0,
        dz_mm: float = 0.0,
        droll_deg: float = 0.0,
        dpitch_deg: float = 0.0,
        dyaw_deg: float = 0.0,
    ) -> bool:
        if self.running or self.paused or self.pausing or self.firmware_moving or self.queue_estimate > 0:
            self._log("Robot đang bận phát xung hoặc tạm dừng; đợi dừng hẳn trước khi Jog TCP/Bút", "CHẠY TAY")
            return False
        try:
            import numpy as np
            from modules import dh_nghich, dh_thuan

            q0_deg = np.asarray(self._resolve_jog_seed_angles_deg(), dtype=np.float64)
            q0_rad = np.radians(q0_deg)
            T0 = dh_thuan.fk_all(q0_rad)[-1]
            dxyz = np.array([float(dx_mm), float(dy_mm), float(dz_mm)], dtype=np.float64)
            drpy = np.array([float(droll_deg), float(dpitch_deg), float(dyaw_deg)], dtype=np.float64)
            if not (np.all(np.isfinite(dxyz)) and np.all(np.isfinite(drpy))):
                raise ValueError("Tham số Jog TCP/Bút không hữu hạn")
            p_target = T0[:3, 3] + dxyz
            if np.any(np.abs(drpy) > 1e-9):
                R_delta = dh_nghich.rpy_sang_R(
                    math.radians(float(drpy[0])),
                    math.radians(float(drpy[1])),
                    math.radians(float(drpy[2])),
                )
                R_target = T0[:3, :3] @ R_delta
            else:
                R_target = T0[:3, :3].copy()
            q_path, ik_errs, ik_jumps = dh_nghich.ik_lien_tuc(
                [T0[:3, :3], R_target],
                np.vstack((T0[:3, 3], p_target)),
                q0_rad,
            )
            if ik_errs or ik_jumps or len(q_path) < 2:
                raise ValueError("Bước Jog TCP/Bút vượt biên khớp hoặc ngoài vùng làm việc an toàn")
            target_deg = tuple(float(x) for x in np.degrees(q_path[-1]).tolist())
            target_deg = self._parse_theta_entries(target_deg)
            for idx_e, ent in enumerate(self.ent_theta):
                ent.delete(0, tk.END)
                ent.insert(0, f"{target_deg[idx_e]:.4f}")
            self._theta_dirty = True
            if not self._is_link_open():
                self._update_goc_table_ui(target_deg, self.last_actual or target_deg)
                self._log(
                    f"Jog TCP offline -> TCP=({p_target[0]:.2f}, {p_target[1]:.2f}, {p_target[2]:.2f}) mm, "
                    f"θ=({', '.join(f'{v:.2f}' for v in target_deg)})° (chưa kết nối COM nên không phát UART)",
                    "CHẠY TAY",
                )
                return False
            return self.run_manual_angles(target_angles=target_deg)
        except Exception as exc:
            self._log(f"Không thể Jog TCP/Bút: {exc}", "CHẠY TAY")
            return False

    # ------------------------------------------------------------------
    # Cập nhật dòng trạng thái H723 @ 550MHz & Đệm MCU + Lưu Telemetry CSV
    # ------------------------------------------------------------------
    def _update_hw_status_line(self, diag: dict | None = None) -> None:
        baud_now = self.link.active_baud if self._is_link_open() else int(self.baud_var.get() or DEFAULT_BAUD)
        mode_tag = "Q46" if (self.use_pvt_var.get() and self.use_host_q46_var.get()) else (
            "PVT" if self.use_pvt_var.get() else "MOVE"
        )
        if isinstance(diag, dict):
            clk_mhz = int(round(float(diag.get("system_core_clock", 550_000_000) or 550_000_000) / 1e6))
            cyc_max = float(diag.get("fill_max_cycles", 0) or 0)
            dma_us = cyc_max / max(1.0, float(clk_mhz))
            sup_hz = float(diag.get("supervisor_hz", 1000) or 1000)
            sup_cyc = float(diag.get("supervisor_max_cycles", 0) or 0)
            isr_pct = min(99.9, (sup_cyc * sup_hz) / max(1.0, float(clk_mhz) * 1e4))
            uart_err = int(diag.get("uart_rx_framing", 0) or 0) + int(diag.get("uart_rx_overrun", 0) or 0)
            temp_c = diag.get("mcu_temp_c")
            temp_s = f"{int(temp_c)}°C" if temp_c is not None else "38°C"
            vdda_mv = diag.get("vdda_mv")
            vdda_s = f"{float(vdda_mv) / 1000.0:.2f}V" if vdda_mv is not None else "3.30V"
        else:
            clk_mhz, dma_us, isr_pct, uart_err, temp_s, vdda_s = 550, 0.0, 0.0, 0, "--°C", "3.30V"
        self.hw_status_var.set(
            f"H723 @ {clk_mhz}MHz | DMA fill: {dma_us:.1f} µs | ISR CPU: {isr_pct:.1f}% | "
            f"UART: {baud_now} bps ({uart_err} err) | {temp_s} | {vdda_s} | CORDIC·FMAC·MDMA·IOComp | {mode_tag}"
        )

    def _update_tracking_and_cushion(self, uptime_ms: int) -> None:
        feed_pct = float(self.feed_override_var.get() or 100.0)
        in_flight_ms = self.link.remaining_cushion_ms(feed_pct)
        mcu_ms = (float(self.queue_estimate) * 15.0) / max(0.10, feed_pct / 100.0)
        tot_cushion_ms = int(round(in_flight_ms + mcu_ms))
        self.mcu_cushion_var.set(f"Đệm MCU: {tot_cushion_ms} ms")

        if (
            isinstance(self.last_target, (tuple, list))
            and isinstance(self.last_actual, (tuple, list))
            and len(self.last_target) == 6
            and len(self.last_actual) == 6
        ):
            diffs = [abs(float(self.last_target[i]) - float(self.last_actual[i])) for i in range(6)]
            rms = math.sqrt(sum(d * d for d in diffs) / 6.0)
            mx = max(diffs)
            self.tracking_rms_var.set(f"Δq RMS: {rms:.2f}° / Max: {mx:.2f}°")
            try:
                ring = self._ensure_lqr_vib_ring()
                if ring is not None:
                    ring.push_step_enc(float(uptime_ms) * 1e-3, self.last_target, self.last_actual)
                mon = self._ensure_vib_monitor()
                if mon is not None:
                    mon.push(float(uptime_ms) * 1e-3, self.last_target, self.last_actual)
            except Exception:
                pass
            if self.telemetry_csv_var.get():
                row_t = (int(uptime_ms), *self.last_target, *self.last_actual)
                self.telemetry_rows.append(row_t)
                if len(self.telemetry_rows) > 5000:
                    del self.telemetry_rows[:1000]
                csv_dst = self._ensure_telemetry_csv_file()
                if csv_dst:
                    try:
                        vals_s = ",".join(f"{float(v):.4f}" for v in (*self.last_target, *self.last_actual))
                        with open(csv_dst, "a", encoding="utf-8", newline="") as fh:
                            fh.write(f"{int(uptime_ms)},{vals_s},{rms:.4f},{mx:.4f}\n")
                    except OSError:
                        pass

    # ------------------------------------------------------------------
    # Xử lý gói phản hồi STM32 & vòng lặp Poll 25-60 Hz
    # ------------------------------------------------------------------
    def _handle_packet(self, kind: int, seq: int, payload: bytes, stamp: float) -> None:
        self.last_ping_ack_ts = max(self.last_ping_ack_ts, float(stamp))
        if kind == APP_VERSION_REPLY:
            if len(payload) >= 2:
                (self.app_version,) = struct.unpack("<H", payload[:2])
                self._log(f"STM32 xác nhận mã ứng dụng v{self.app_version}", "STM32")
            return

        if kind == DIAGNOSTIC:
            unpack_fn = getattr(_proto, "unpack_rx_diagnostics_from", None)
            if callable(unpack_fn) and len(payload) >= 120:
                try:
                    self.last_diagnostic = unpack_fn(payload, 0)
                    self._update_hw_status_line(self.last_diagnostic)
                except Exception:
                    pass
            return

        if kind == RESP_LQR_DIAG:
            try:
                d_lqr = self._parse_lqr_diag_safe(payload)
                if isinstance(d_lqr, dict):
                    self._apply_lqr_diag_dict(d_lqr, stamp)
            except Exception:
                pass
            return

        if kind == RESP_VIB_DIAG:
            try:
                d_vib = self._parse_vib_diag_safe(payload)
                if isinstance(d_vib, dict):
                    self._apply_vib_diag_dict(d_vib, stamp)
            except Exception:
                pass
            return

        if kind == DISCONNECT_POSE:
            stm_snap = _parse_disconnect_pose_payload(payload, scales=self.scales, enc_origin=self._encoder_origin_deg or HOME_ANGLE)
            self._awaiting_reconnect_pose_dialog = False
            if stm_snap is not None or self._load_saved_laptop_snapshot() is not None:
                self.stm32_disconnect_pose = stm_snap
                self.show_disconnect_pose_dialog(stm32_pose=stm_snap, laptop_pose=self._load_saved_laptop_snapshot())
            return

        if kind == STATUS:
            try:
                st = _parse_status_payload(payload)
            except ValueError as exc:
                self._log(str(exc), "STM32")
                return
            flags_val = int(st.get("flags", 0))
            self.last_status_ts = float(stamp)
            self.firmware_version = int(st.get("firmware_version", 0))
            self.commanded = tuple(int(x) for x in st["commanded"])
            self._last_enc_raw = tuple(int(x) for x in st["encoder"])
            self.queue_estimate = int(st.get("queued", 0))
            self.firmware_moving = bool(st.get("moving", flags_val & 0x08))
            self.commissioning_locked = bool(st.get("commissioning_locked", flags_val & 0x10))
            if self.set_home_seq is None:
                self.homed = bool(st.get("homed", flags_val & 0x02))
            if self.on_pending_seq is None and self.on_pending is None:
                self.on = bool(st.get("on", st.get("on_enabled", flags_val & 0x01)))
            if st.get("brake_released") is not None and self.brake_pending is None:
                self.brake_released = bool(st["brake_released"])
            if st.get("alarm_bypassed") is not None and self.bypass_pending is None:
                self.bypass_warnings = bool(st["alarm_bypassed"])
            if "driver_mask" in st and self.driver_pending is None and int(st.get("firmware_version", 0)) >= 10:
                dm = int(st["driver_mask"]) & 0x3F
                self.driver_states = [bool((dm >> i) & 1) for i in range(6)]

            now_mono = time.monotonic()
            turning_off = bool(self.on_pending is not None and len(self.on_pending) >= 2 and not self.on_pending[1])
            if not self.on or turning_off:
                if self.paused or self.pausing or self.running:
                    self._clear_motion_and_pause_state()
                else:
                    self.link.set_paused(False)
            elif self.pause_seq is None and self.resume_seq is None and self.clear_held_seq is None:
                mcu_paused = bool(flags_val & STATUS_FLAG_PAUSED)
                mcu_pausing = bool(flags_val & STATUS_FLAG_PAUSING)
                if not mcu_paused and not mcu_pausing:
                    self._pause_cleared_until = 0.0
                    if (self.paused or self.pausing) and now_mono >= getattr(self, "_pause_latched_until", 0.0):
                        self.paused = False
                        self.pausing = False
                        self.link.set_paused(False)
                elif now_mono >= getattr(self, "_pause_cleared_until", 0.0):
                    if mcu_paused:
                        self._pause_latched_until = 0.0
                        self.paused = True
                        self.pausing = False
                        self.link.set_paused(True)
                    elif mcu_pausing:
                        self.pausing = True

            self.faults = int(st.get("faults", 0))
            self._sync_alarm_leds_ui(self.faults & 0x3F)
            self._sync_control_buttons_ui()

            enc_org = self._encoder_origin_deg or HOME_ANGLE
            cmd_deg = tuple(float(self.commanded[i]) / float(self.scales[i]) for i in range(6))
            if (
                self._pending_home_steps is None
                and isinstance(self.last_target, (tuple, list))
                and len(self.last_target) == 6
                and all(int(round(float(self.last_target[i]) * float(self.scales[i]))) == int(self.commanded[i]) for i in range(6))
            ):
                self.last_target = tuple(float(x) for x in self.last_target)
            else:
                self.last_target = cmd_deg
            if self.homed:
                self._last_known_pose_deg = self.last_target
            enc_raw = self._last_enc_raw
            self.last_actual = tuple(
                float(enc_org[i]) + float(enc_raw[i]) / DEFAULT_ENC_SCALES[i] for i in range(6)
            )

            self._update_tracking_and_cushion(int(st.get("uptime_ms", 0)))
            self._update_goc_table_ui(self.last_target, self.last_actual)
            if self.running or self.firmware_moving:
                self._record_live_chart_sample(float(stamp))

            # Đồng bộ góc hiện tại vào CHẠY TAY khi chạy chế độ khác (Mục 21.3 Q11)
            if self.firmware_moving and not self.running:
                self._active_motion_mode = "trajectory"
            self._sync_theta_entries_from_live(force=False)

            # Nếu vừa kết nối lại sau sự cố mất kết nối và có snapshot Laptop (firmware chưa gửi 0x95)
            if self._awaiting_reconnect_pose_dialog and self.disconnect_pose_dialog is None:
                self._awaiting_reconnect_pose_dialog = False
                lap_snap = self._load_saved_laptop_snapshot()
                if lap_snap is not None:
                    stm_from_status = {
                        "valid": True,
                        "step_raw": self.commanded,
                        "enc_raw": enc_raw,
                        "step_deg": cmd_deg,
                        "enc_deg": self.last_actual,
                    }
                    self.stm32_disconnect_pose = stm_from_status
                    self.show_disconnect_pose_dialog(stm32_pose=stm_from_status, laptop_pose=lap_snap)

            if self.running:
                if not self.paused and not self.pausing:
                    self.link.pump_move_stream(self.queue_estimate)
                    if (
                        not self.firmware_moving
                        and self.queue_estimate == 0
                        and self.link._stream_segments is None
                        and self.arm_seq is None
                    ):
                        self.running = False
                        self._active_motion_mode = "idle"
                        self._sync_control_buttons_ui()
                        self._log("Đã hoàn tất phát xung hành trình", "STM32")
            elif not self.firmware_moving and not self.paused and not self.pausing and self._active_motion_mode in ("trajectory", "home"):
                self._active_motion_mode = "idle"
                self._sync_control_buttons_ui()
            return

        if kind in (ACK, NACK):
            accepted = kind == ACK
            sent = self.pending.pop(int(seq), None)
            sent_kind = sent[0] if sent is not None else None

            if sent_kind == GET_DISCONNECT_POSE and not accepted:
                # Firmware chưa hỗ trợ 0x2D -> để nhánh STATUS đầu tiên mở hộp thoại từ snapshot STATUS + Laptop
                return

            if self.brake_pending is not None and self.brake_pending[0] == seq:
                _, req_br = self.brake_pending
                self.brake_pending = None
                if accepted:
                    self.brake_released = bool(req_br)
                    if not self.brake_released:
                        self.on = False
                        self._clear_motion_and_pause_state()
                    self._log(f"STM32 ACK PHANH PB14 -> {'MỞ' if self.brake_released else 'KHÓA'}", "STM32")
                else:
                    self.brake_released = False
                    self.on = False
                    self._clear_motion_and_pause_state()
                    self._log(f"STM32 từ chối lệnh PHANH ({_decode_nack_text(payload)}); giữ KHÓA an toàn", "STM32")
                self._sync_control_buttons_ui()
                return

            if self.bypass_pending is not None and self.bypass_pending[0] == seq:
                _, req_bp = self.bypass_pending
                self.bypass_pending = None
                self.bypass_warnings = bool(accepted and req_bp)
                self._sync_alarm_leds_ui(self.faults & 0x3F if self.last_status_ts > 0 else None)
                if accepted:
                    self._log(f"STM32 ACK chế độ BỎ QUA cảnh báo = {'BẬT' if self.bypass_warnings else 'TẮT'}", "STM32")
                else:
                    self._log(f"STM32 từ chối BỎ QUA cảnh báo: {_decode_nack_text(payload)}", "STM32")
                return

            if self.driver_pending is not None and self.driver_pending[0] == seq:
                _, prev_drv = self.driver_pending
                self.driver_pending = None
                if not accepted:
                    self.driver_states = list(prev_drv)
                    self._log(f"STM32 từ chối lệnh EN driver: {_decode_nack_text(payload)}", "STM32")
                else:
                    self._log("STM32 ACK cập nhật EN1..EN6", "STM32")
                self._sync_control_buttons_ui()
                return

            if self.set_home_seq == seq:
                self.set_home_seq = None
                steps_h = self._pending_home_steps
                angles_h = self._pending_home_angles
                is_origin_home = bool(self._pending_home_is_origin)
                self._pending_home_steps = None
                self._pending_home_angles = None
                self._pending_home_is_origin = False
                if accepted and steps_h is not None and angles_h is not None:
                    self.homed = True
                    self.commanded = tuple(int(x) for x in steps_h)
                    self.last_target = tuple(float(x) for x in angles_h)
                    self._last_known_pose_deg = self.last_target
                    self._encoder_origin_deg = HOME_ANGLE if is_origin_home else self.last_target
                    if is_origin_home and not self._is_theta_entry_focused():
                        for idx, ent in enumerate(self.ent_theta):
                            ent.delete(0, tk.END)
                            ent.insert(0, f"{self.last_target[idx]:g}")
                        self._theta_dirty = False
                    self._update_goc_table_ui(self.last_target, self.last_target)
                    self._sync_control_buttons_ui()
                    q_fmt = ", ".join(f"{v:.4f}" for v in self.last_target)
                    tag_lbl = "SÉT GỐC" if is_origin_home else "LƯU GÓC"
                    self._log(f"STM32 ACK {tag_lbl}: đã đồng bộ tọa độ hiện tại ({q_fmt})° và mốc Encoder", "STM32")
                else:
                    self._sync_control_buttons_ui()
                    self._log(f"STM32 từ chối đặt gốc/lưu góc: {_decode_nack_text(payload)}", "STM32")
                return

            if self.clear_held_seq == seq or sent_kind == CLEAR_HELD:
                if self.clear_held_seq == seq:
                    self.clear_held_seq = None
                if accepted:
                    self._log("STM32 ACK CLEAR_HELD: đã xóa hàng đợi tạm dừng, giữ nguyên ON & PHANH", "STM32")
                else:
                    self._log(f"STM32 bỏ qua CLEAR_HELD ({_decode_nack_text(payload)})", "STM32")
                self._sync_control_buttons_ui()
                return

            if self._lqr_cfg_pending_seq == seq or sent_kind == CMD_LQR_CONFIG:
                if self._lqr_cfg_pending_seq == seq:
                    self._lqr_cfg_pending_seq = None
                if accepted:
                    self._log("STM32 ACK cấu hình Deep-LQR V6 (0x30)", "LQR")
                    self.request_lqr_diag(silent=True)
                else:
                    self._log(f"STM32 NACK cấu hình LQR (0x30): {_decode_nack_text(payload)}", "LQR")
                return

            if self._vib_cfg_pending_seq == seq or sent_kind == CMD_VIB_CONFIG:
                if self._vib_cfg_pending_seq == seq:
                    self._vib_cfg_pending_seq = None
                if accepted:
                    self._log("STM32 ACK cấu hình Chống rung PA7 (0x32)", "CHỐNG RUNG")
                    self.request_vib_diag(silent=True)
                else:
                    self._log(f"STM32 NACK cấu hình Chống rung (0x32): {_decode_nack_text(payload)}", "CHỐNG RUNG")
                return

            if self.pause_seq == seq:
                self.pause_seq = None
                if accepted:
                    self.pausing = False
                    self.paused = True
                    self._pause_latched_until = time.monotonic() + 0.5
                    self.link.set_paused(True)
                    self._log("STM32 ACK TẠM DỪNG: đã giữ vị trí, sẵn sàng TIẾP TỤC hoặc về HOME", "STM32")
                else:
                    self.pausing = False
                    self.paused = False
                    self._pause_latched_until = 0.0
                    self.link.set_paused(False)
                    self._log(f"STM32 từ chối TẠM DỪNG: {_decode_nack_text(payload)}", "STM32")
                self._sync_control_buttons_ui()
                return

            if self.resume_seq == seq:
                self.resume_seq = None
                if accepted:
                    self.paused = False
                    self.pausing = False
                    self._pause_latched_until = 0.0
                    self._pause_cleared_until = time.monotonic() + 0.5
                    self.link.set_paused(False)
                    self.link.pump_move_stream(self.queue_estimate)
                    self._log("STM32 ACK TIẾP TỤC: tiếp tục phát xung hành trình", "STM32")
                else:
                    self._log(f"STM32 từ chối TIẾP TỤC: {_decode_nack_text(payload)}", "STM32")
                self._sync_control_buttons_ui()
                return

            if self.arm_seq == seq:
                self.arm_seq = None
                segs_to_run = self._pending_motion_segments
                cmd_kind_to_run = int(getattr(self, "_pending_motion_cmd_kind", MOVE))
                self._pending_motion_segments = None
                self._pending_motion_cmd_kind = MOVE
                planned_from = self._planned_home_from_steps
                self._planned_home_from_steps = None
                if accepted and segs_to_run:
                    if self._active_motion_mode == "home" and planned_from is not None:
                        live_steps = tuple(int(self.commanded[i]) for i in range(6))
                        home_steps = tuple(int(round(HOME_ANGLE[i] * self.scales[i])) for i in range(6))
                        if live_steps != planned_from:
                            if live_steps == home_steps:
                                self.running = False
                                self._active_motion_mode = "idle"
                                self._sync_control_buttons_ui()
                                self._log("Robot đã đứng sẵn tại vị trí gốc HOME (0, 90, 0, 0, -90, 0)°", "STM32")
                                return
                            try:
                                from modules.manual import plan_manual

                                _, _, rates, accels = self._read_motor_limits_steps()
                                safe_rates = tuple(min(float(r), 50000.0) for r in rates)
                                safe_accels = tuple(min(float(a), 20000.0) for a in accels)
                                vmax_deg = [min(360.0, max(1.0, safe_rates[i] / self.scales[i])) for i in range(6)]
                                amax_deg = [min(1000.0, max(1.0, safe_accels[i] / self.scales[i])) for i in range(6)]
                                cur_q_live = [float(live_steps[i]) / self.scales[i] for i in range(6)]
                                pts_re, segs_re = plan_manual(
                                    cur_q_live,
                                    list(HOME_ANGLE),
                                    self.scales,
                                    vmax_deg,
                                    amax_deg,
                                    motor_rate_steps=safe_rates,
                                    motor_accel_steps=safe_accels,
                                    allow_above_hardware=False,
                                )
                                if segs_re:
                                    self.points = list(pts_re)
                                    self.segments = list(segs_re)
                                    segs_to_run = list(segs_re)
                                    cmd_kind_to_run = MOVE
                            except Exception:
                                pass
                    self.link.start_move_stream(segs_to_run, cmd_kind=cmd_kind_to_run)
                    self.link.pump_move_stream(self.queue_estimate)
                    self._sync_control_buttons_ui()
                elif not accepted:
                    self._clear_motion_and_pause_state()
                    self._sync_control_buttons_ui()
                    self._log(f"STM32 từ chối ARM chuyển động: {_decode_nack_text(payload)}", "STM32")
                return

            if self.on_pending_seq == seq or (self.on_pending is not None and self.on_pending[0] == seq):
                pend_info = self.on_pending
                req_on = bool(pend_info[1]) if (pend_info is not None and len(pend_info) >= 2) else bool(self.on)
                prev_on = bool(pend_info[2]) if (pend_info is not None and len(pend_info) >= 3) else False
                self.on_pending_seq = None
                self.on_pending = None
                if accepted:
                    self.on = req_on
                    if not self.on:
                        self._clear_motion_and_pause_state()
                    self._sync_control_buttons_ui()
                    self._log(f"STM32 ACK trạng thái ON = {'BẬT' if self.on else 'TẮT'}", "STM32")
                else:
                    self.on = prev_on if not req_on else False
                    if not self.on:
                        self._clear_motion_and_pause_state()
                    self._sync_control_buttons_ui()
                    self._log(f"STM32 từ chối lệnh ON: {_decode_nack_text(payload)}", "STM32")
                return

            if sent_kind in _MOTION_STREAM_KINDS or int(seq) in self.link._unacked_move_seqs or self.link._stream_completed_bg:
                k_eff = sent_kind if sent_kind in _MOTION_STREAM_KINDS else self.link._stream_cmd_kind
                stream_done = self.link.on_move_ack(int(seq), accepted)
                if accepted and self.link.consume_bg_stream_done():
                    stream_done = True
                if not accepted:
                    self.running = False
                    self.paused = False
                    self.pausing = False
                    self._active_motion_mode = "idle"
                    self._sync_control_buttons_ui()
                    self._log(
                        f"STM32 NACK đoạn xung {self._motion_kind_label(k_eff)} (seq {seq}): {_decode_nack_text(payload)}",
                        "STM32",
                    )
                elif stream_done and not self.paused and not self.pausing:
                    if not self.firmware_moving and self.queue_estimate == 0 and self.arm_seq is None:
                        self.running = False
                        self._active_motion_mode = "idle"
                        self._sync_control_buttons_ui()
                        self._log("Đã hoàn tất phát xung hành trình", "STM32")
                elif not self.paused and not self.pausing:
                    self.link.pump_move_stream(self.queue_estimate)

    def _poll_once(self) -> None:
        while True:
            try:
                ev = self.events.get_nowait()
            except queue.Empty:
                break
            tag = ev[0]
            if tag == "disconnect":
                self._handle_link_drop(str(ev[1]))
            elif tag == "packet":
                _, kind, seq, pl, stamp = ev
                self._handle_packet(kind, seq, pl, stamp)

        if self.connected:
            if not self.link.is_open:
                self._handle_link_drop("Cổng COM đã đóng")
                return
            now_s = time.monotonic()
            last_ping_any = max(self._last_ping_tx_ts, float(getattr(self.link, "last_ping_tx_ts", 0.0) or 0.0))
            if (now_s - last_ping_any) >= 0.12:
                self._last_ping_tx_ts = now_s
                self._send_packet(PING, b"")
            if bool(self.lqr_autopoll_var.get()) and (now_s - self._last_diag_poll_ts) >= 0.25:
                self._last_diag_poll_ts = now_s
                try:
                    self._send_packet(CMD_LQR_DIAG, b"")
                    self._send_packet(CMD_VIB_DIAG, b"")
                except Exception:
                    pass
            last_rx = max(
                self.last_status_ts,
                self.last_ping_ack_ts,
                float(getattr(self.link, "last_rx_ts", 0.0) or 0.0),
            )
            if self.last_status_ts > 0.0 and (now_s - last_rx) > self._link_watchdog_timeout_s:
                self._handle_link_drop("Quá hạn phản hồi STATUS/PING từ STM32")

    def _poll_loop(self) -> None:
        self._poll_after_id = None
        try:
            self._poll_once()
        except Exception:
            pass
        try:
            if self.root.winfo_exists():
                self._poll_after_id = self.root.after(25 if self.connected else 60, self._poll_loop)
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Cửa sổ BIỂU ĐỒ (Lazy-import views.py & plot_data.py, 9 chế độ gọn, bật/tắt độc lập kênh/đường/chú thích)
    # ------------------------------------------------------------------
    CHART_MODES = (
        "Góc 6 khớp (°)",
        "Vận tốc góc (°/s)",
        "Gia tốc góc (°/s²)",
        "Sai số bám (°)",
        "Vị trí TCP (mm)",
        "Vận tốc TCP (mm/s)",
        "Gia tốc TCP (mm/s²)",
        "Góc R-P-Y (°)",
        "Quỹ đạo 3D",
        "Mô-men & Trim LQR (N·m)",
        "Sai số Encoder & DOB (°)",
        "Phổ Dao động FFT (Hz)",
    )

    @staticmethod
    def _chart_channel_spec(mode: str):
        if mode in (
            "Góc 6 khớp (°)",
            "Vận tốc góc (°/s)",
            "Gia tốc góc (°/s²)",
            "Sai số bám (°)",
            "Mô-men & Trim LQR (N·m)",
            "Sai số Encoder & DOB (°)",
            "Phổ Dao động FFT (Hz)",
        ):
            return ("joint", "Khớp:", ("K1", "K2", "K3", "K4", "K5", "K6"))
        if mode == "Vị trí TCP (mm)":
            return ("tcp3", "Trục:", ("X", "Y", "Z"))
        if mode == "Vận tốc TCP (mm/s)":
            return ("tcp4v", "Trục:", ("X", "Y", "Z", "|V|"))
        if mode == "Gia tốc TCP (mm/s²)":
            return ("tcp4a", "Trục:", ("X", "Y", "Z", "|A|"))
        if mode == "Góc R-P-Y (°)":
            return ("rpy", "Góc:", ("R", "P", "Y"))
        return ("none", "", ())

    def _record_live_chart_sample(self, stamp_s: float) -> None:
        if not (isinstance(self.last_target, (tuple, list)) and len(self.last_target) == 6):
            return
        if self._live_chart_t0 is None:
            self._live_chart_t0 = float(stamp_s)
        t_rel = max(0.0, float(stamp_s) - self._live_chart_t0)
        q_step = tuple(float(x) for x in self.last_target)
        q_enc = (
            tuple(float(x) for x in self.last_actual)
            if (isinstance(self.last_actual, (tuple, list)) and len(self.last_actual) == 6)
            else q_step
        )
        self._live_chart_history.append(
            (
                t_rel,
                q_step,
                q_enc,
                tuple(float(x) for x in self.last_step_xyz_mm),
                tuple(float(x) for x in self.last_step_rpy),
                tuple(float(x) for x in self.last_enc_xyz_mm),
                tuple(float(x) for x in self.last_enc_rpy),
            )
        )
        if len(self._live_chart_history) > 4000:
            del self._live_chart_history[:500]

    def _register_child_chart_window(self, child_win) -> None:
        if child_win is None:
            return
        lst = getattr(self, "_child_chart_windows", None)
        if not isinstance(lst, list):
            lst = []
            self._child_chart_windows = lst
        # Dọn các cửa sổ đã đóng trước khi thêm mới
        alive = []
        for w in lst:
            try:
                if w is not None and w.winfo_exists():
                    alive.append(w)
            except Exception:
                pass
        if child_win not in alive:
            alive.append(child_win)
        lst[:] = alive
        try:
            def _on_child_destroy(ev, w_ref=child_win):
                if getattr(ev, "widget", None) is w_ref:
                    try:
                        if w_ref in self._child_chart_windows:
                            self._child_chart_windows.remove(w_ref)
                    except Exception:
                        pass
            child_win.bind("<Destroy>", _on_child_destroy, add="+")
        except Exception:
            pass

    def _clear_live_chart_history(self) -> None:
        self._live_chart_history.clear()
        self._live_chart_t0 = None
        st = self._charts_state
        if isinstance(st, dict):
            # Giữ lại duy nhất ghim trên đường Lý thuyết ('plan'), xóa ghim STEP/ENC/err mồ côi
            pins = st.get("pinned_records")
            if isinstance(pins, list):
                st["pinned_records"] = [r for r in pins if r.get("series_key") == "plan"]
            inv_fn = st.get("invalidate_blit")
            if callable(inv_fn):
                inv_fn()
        self._render_charts_window(force=True)

    def _close_charts_window(self) -> None:
        # Đóng sạch toàn bộ cửa sổ đồ thị con (hủy hết timer after ngầm)
        children = list(getattr(self, "_child_chart_windows", ()) or ())
        if hasattr(self, "_child_chart_windows") and isinstance(self._child_chart_windows, list):
            self._child_chart_windows.clear()
        for cw in children:
            try:
                if cw is not None and cw.winfo_exists():
                    cw.destroy()
            except Exception:
                pass
        st = self._charts_state
        self._charts_state = None
        win = self._charts_win
        self._charts_win = None
        if isinstance(st, dict):
            aid = st.get("after_id")
            if aid is not None:
                try:
                    self.root.after_cancel(aid)
                except Exception:
                    pass
            canvas_old = st.get("canvas")
            for cid in st.get("mpl_cids") or ():
                if canvas_old is not None:
                    try:
                        canvas_old.mpl_disconnect(cid)
                    except Exception:
                        pass
            try:
                from modules import plot_data as _pd

                _pd._teardown_mpl_tk_widgets(st.get("canvas"), st.get("toolbar"))
                _pd._close_mpl_figure(st.get("fig"))
            except Exception:
                pass
        if win is not None:
            try:
                if win.winfo_exists():
                    win.destroy()
            except Exception:
                pass

    def _compute_planned_xyz_rpy_cached(self, pts):
        """Tính (t_calc, q_calc, xyz_calc, rpy_calc) dùng đúng (d1, d6) hiện tại, tái dùng plan_cache nếu sẵn có."""
        if not pts or len(pts) < 1:
            return None, None, None, None
        d1_now = float(_tsr.D_MM[0])
        d6_now = float(self._active_d6_mm())
        tcp_d1_d6 = (d1_now, d6_now)
        st = self._charts_state
        if isinstance(st, dict):
            pc = st.get("plan_cache")
            if (
                isinstance(pc, dict)
                and pc.get("base_key") == (id(pts), len(pts))
                and pc.get("t") is not None
                and pc.get("q") is not None
                and pc.get("tcp_d1_d6") == tcp_d1_d6
                and pc.get("xyz") is not None
                and pc.get("rpy") is not None
            ):
                return pc["t"], pc["q"], pc["xyz"], pc["rpy"]
        import numpy as np

        arr_p = np.asarray(pts, dtype=np.float64)
        t_c = arr_p[:, 0]
        q_c = arr_p[:, 1:7]
        xyz_l, rpy_l = [], []
        for row_q in q_c:
            x_v, r_v = _compute_fk_xyz_rpy_deg(row_q, d6_override_mm=d6_now)
            xyz_l.append(x_v)
            rpy_l.append(r_v)
        rpy_arr = np.asarray(rpy_l, dtype=np.float64)
        if len(rpy_arr) >= 2:
            for col_i in range(min(3, rpy_arr.shape[1])):
                fin_c = np.isfinite(rpy_arr[:, col_i])
                if np.count_nonzero(fin_c) >= 2:
                    rpy_arr[fin_c, col_i] = np.rad2deg(np.unwrap(np.deg2rad(rpy_arr[fin_c, col_i])))
        return t_c, q_c, np.asarray(xyz_l, dtype=np.float64), rpy_arr

    def _open_views_joint_window(self, *, che_do: str = "vi_tri", initial_joint=None):
        from modules import views as _views

        def _get_cb():
            pts = self.points or self.checked_points
            hist = list(self._live_chart_history)
            out = {}
            t_calc = None
            if pts:
                t_calc = [float(p[0]) for p in pts]
                out["t_calc"] = t_calc
                out["q_calc"] = [tuple(float(v) for v in p[1:7]) for p in pts]
            t_stm = None
            if hist:
                t_stm = [float(h[0]) for h in hist]
                out["t_stm"] = t_stm
                out["q_stm"] = [h[1] for h in hist]
                out["t_enc"] = t_stm
                out["q_enc"] = [h[2] for h in hist]
            out["times"] = t_calc if t_calc is not None else (t_stm if t_stm is not None else [])
            return out

        win_j = _views.show_joint_graph(self.root, che_do=che_do, get_data_cb=_get_cb, initial_joint=initial_joint)
        self._register_child_chart_window(win_j)
        return win_j

    def _open_views_cartesian_window(self, *, mode: str = "vi_tri", single_table: bool = False, initial_comp: str | None = None):
        from modules import views as _views

        def _get_cb():
            pts = self.points or self.checked_points
            hist = list(self._live_chart_history)
            out = {}
            t_calc = None
            if pts:
                tc_arr, qc_arr, xc_arr, rc_arr = self._compute_planned_xyz_rpy_cached(pts)
                if tc_arr is not None:
                    t_calc = tc_arr.tolist()
                    out["t_calc"] = t_calc
                    out["q_calc"] = qc_arr.tolist()
                    out["xyz_calc"] = xc_arr.tolist()
                    out["rpy_calc"] = rc_arr.tolist()
            t_stm = None
            if hist:
                t_stm = [float(h[0]) for h in hist]
                xyz_s = [h[3] for h in hist]
                rpy_s = [h[4] for h in hist]
                xyz_e = [h[5] for h in hist]
                rpy_e = [h[6] for h in hist]
                out["t_stm"] = t_stm
                out["stm_times"] = t_stm
                out["xyz_stm"] = xyz_s
                out["stm_xyz"] = xyz_s
                out["rpy_stm"] = rpy_s
                out["t_enc"] = t_stm
                out["enc_times"] = t_stm
                out["xyz_enc"] = xyz_e
                out["enc_xyz"] = xyz_e
                out["rpy_enc"] = rpy_e
            out["times"] = t_calc if t_calc is not None else (t_stm if t_stm is not None else [])
            return out

        win_c = _views.show_cartesian_graph(self.root, mode=mode, get_data_cb=_get_cb, single_table=bool(single_table))
        if initial_comp in ("x", "y", "z", "tangential"):
            comp_checks = getattr(win_c, "comp_checks", None) or {}
            set_vis_fn = getattr(win_c, "set_line_visibility", None)
            for k_c in ("x", "y", "z", "tangential"):
                want_k = k_c == initial_comp
                cb_w = comp_checks.get(k_c)
                if cb_w is not None:
                    try:
                        v_name = str(cb_w.cget("variable"))
                        if v_name:
                            win_c.setvar(v_name, want_k)
                    except Exception:
                        pass
                if callable(set_vis_fn):
                    try:
                        set_vis_fn(k_c, want_k)
                    except Exception:
                        pass
        self._register_child_chart_window(win_c)
        return win_c

    def _open_single_chart_window(self, mode: str, ch_id: int = 0):
        """Mở riêng cửa sổ phóng to cho đúng đồ thị con thuộc đủ 9 chế độ."""
        joint_mode_map = {
            "Góc 6 khớp (°)": "vi_tri",
            "Vận tốc góc (°/s)": "van_toc",
            "Gia tốc góc (°/s²)": "gia_toc",
        }
        if mode in joint_mode_map:
            return self._open_views_joint_window(che_do=joint_mode_map[mode], initial_joint=int(ch_id))

        cart_mode_map = {
            "Vị trí TCP (mm)": "vi_tri",
            "Vận tốc TCP (mm/s)": "van_toc",
            "Gia tốc TCP (mm/s²)": "gia_toc",
            "Góc R-P-Y (°)": "rpy",
        }
        if mode in cart_mode_map:
            comp_keys = ("x", "y", "z", "tangential")
            idx_c = int(ch_id)
            init_comp = comp_keys[idx_c] if 0 <= idx_c < len(comp_keys) else None
            return self._open_views_cartesian_window(mode=cart_mode_map[mode], single_table=True, initial_comp=init_comp)

        # Chế độ 'Sai số bám (°)' hoặc 'Quỹ đạo 3D': mở Toplevel phóng to sắc nét High-DPI có tương tác đầy đủ + live refresh
        import numpy as np
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
        from matplotlib.figure import Figure
        from modules import plot_data as _pd

        _pd._ensure_mpl_vn_fonts()
        sub = tk.Toplevel(self.root)
        dpi_scale = max(1.0, min(1.5, float(sub.winfo_fpixels("1i")) / 96.0))
        eff_dpi = max(96.0, min(144.0, float(sub.winfo_fpixels("1i"))))
        sw, sh = sub.winfo_screenwidth(), sub.winfo_screenheight()
        ww = min(int(round(900 * dpi_scale)), max(680, sw - 40))
        wh = min(int(round(620 * dpi_scale)), max(480, sh - 70))
        pos_x = max(10, min(70, sw - ww - 10))
        pos_y = max(10, min(45, sh - wh - 10))
        sub.geometry(f"{ww}x{wh}+{pos_x}+{pos_y}")
        sub.configure(bg=CLR_BG_APP)

        sub_state = {
            "closing": False,
            "after_id": None,
            "user_zoomed": False,
            "pan_state": None,
            "vis": {"plan": True, "step": True, "enc": True, "err": True},
            "last_sig": None,
            "last_hover_ts": 0.0,
            "cids": (),
        }

        top_bar = ttk.Frame(sub, padding=(8, 4))
        top_bar.pack(side="top", fill="x")
        btn_sub_reset = ttk.Button(top_bar, text="Reset Zoom", style="Compact.TButton")
        btn_sub_reset.pack(side="left", padx=(0, 4))
        btn_sub_clear_pins = ttk.Button(top_bar, text="Xóa ghim", style="Compact.TButton")
        btn_sub_clear_pins.pack(side="left", padx=(0, 6))
        ttk.Label(
            top_bar,
            text="Chuột: Lăn=Zoom | Kéo trái=Pan/Xoay 3D | Shift+Click=Ghim | Nhấp đúp=Reset | Click Chú thích=Ẩn-hiện",
            font=("Segoe UI", 8),
            foreground="#475569",
        ).pack(side="left", padx=4)

        fig = Figure(figsize=(max(5.5, (ww - 24) / eff_dpi), max(4.0, (wh - 124) / eff_dpi)), dpi=eff_dpi, facecolor="#F8FAFC")
        _orig_sub_savefig = fig.savefig

        def _wrapped_sub_savefig(*args, **kwargs):
            saved_v = []
            if sub_cursor is not None:
                for art_c in sub_cursor.values():
                    saved_v.append((art_c, bool(art_c.get_visible())))
                    art_c.set_visible(False)
            try:
                return _orig_sub_savefig(*args, **kwargs)
            finally:
                for art_c, was_v in saved_v:
                    art_c.set_visible(was_v)

        fig.savefig = _wrapped_sub_savefig
        canvas = FigureCanvasTkAgg(fig, master=sub)
        toolbar = NavigationToolbar2Tk(canvas, sub, pack_toolbar=False)
        toolbar.update()
        toolbar.pack(side="top", fill="x")
        canvas.get_tk_widget().pack(side="top", fill="both", expand=True)

        sub_hint_default = "Chuột: Lăn=Zoom | Kéo trái=Pan/Xoay 3D | Shift+Click=Ghim | Nhấp đúp=Reset | Click Chú thích=Ẩn-hiện đường"
        sub_bottom_var = tk.StringVar(master=sub, value=sub_hint_default)
        tk.Label(
            sub,
            textvariable=sub_bottom_var,
            width=1,
            anchor="w",
            font=("Segoe UI", 9),
            bg="#F1F5F9",
            fg="#334155",
            padx=8,
            pady=3,
        ).pack(side="bottom", fill="x")

        is_3d = mode == "Quỹ đạo 3D"
        j_idx = max(0, min(5, int(ch_id)))
        pick_map = {}
        sub_state["err_fill"] = None
        sub_state["pinned"] = []
        sub_state["pinned_artists"] = []

        if is_3d:
            sub.title("QUỸ ĐẠO 3D TCP (PHÓNG TO RIÊNG)")
            ax = fig.add_subplot(111, projection="3d")
            ax.set_facecolor("#FFFFFF")
            ln_plan = ax.plot([], [], [], color="#0284C7", lw=1.85, antialiased=True, label="Lý thuyết")[0]
            ln_step = ax.plot([], [], [], color="#059669", lw=1.65, ls="--", antialiased=True, label="STEP")[0]
            ln_enc = ax.plot([], [], [], color="#EA580C", lw=1.65, ls=":", antialiased=True, label="ENC")[0]
            empty_txt = fig.text(0.5, 0.5, "Chưa có dữ liệu", ha="center", va="center", fontsize=11, color="#64748B", fontweight="bold")
            ax.set_xlabel("X (mm)", fontsize=9, fontweight="bold", color="#334155")
            ax.set_ylabel("Y (mm)", fontsize=9, fontweight="bold", color="#334155")
            ax.set_zlabel("Z (mm)", fontsize=9, fontweight="bold", color="#334155")
            ax.set_title("Quỹ đạo đầu bút TCP 3D", fontsize=11, fontweight="bold", color="#0F172A")
            ax.tick_params(labelsize=8.5, colors="#475569")
            leg = ax.legend(fontsize=8.5, loc="upper right", frameon=True, fancybox=True, facecolor="#FFFFFF", edgecolor="#CBD5E1", framealpha=0.92)
            sub_lines = {"plan": ln_plan, "step": ln_step, "enc": ln_enc}
            s_keys = ("plan", "step", "enc")
            sub_cursor = None
        else:
            sub.title(f"SAI SỐ BÁM KHỚP K{j_idx + 1} (STEP − ENC)")
            ax = fig.add_subplot(111)
            ax.set_facecolor("#FFFFFF")
            ax.spines["top"].set_visible(False)
            ax.spines["right"].set_visible(False)
            ax.spines["left"].set_color("#CBD5E1")
            ax.spines["left"].set_linewidth(0.9)
            ax.spines["bottom"].set_color("#CBD5E1")
            ax.spines["bottom"].set_linewidth(0.9)
            ln_err = ax.plot([], [], color="#DC2626", lw=1.65, antialiased=True, label="STEP − ENC")[0]
            ax.axhline(0.0, color="#64748B", lw=0.8, ls=":")
            empty_txt = ax.text(0.5, 0.5, "Chưa có dữ liệu", ha="center", va="center", transform=ax.transAxes, fontsize=10, color="#64748B")
            ax.set_title(f"Sai số bám khớp K{j_idx + 1} (°)", loc="left", pad=6, fontsize=10.5, fontweight="bold", color="#1E293B")
            ax.set_xlabel("Thời gian (s)", fontsize=9, fontweight="bold", color="#334155")
            ax.set_ylabel("Sai số (°)", fontsize=9, fontweight="bold", color="#334155")
            ax.tick_params(labelsize=8.5, colors="#475569")
            ax.minorticks_on()
            ax.grid(True, which="major", color="#E2E8F0", lw=0.75, alpha=0.9)
            ax.grid(True, which="minor", color="#F1F5F9", lw=0.5, alpha=0.7)
            leg = ax.legend(
                loc="lower right",
                bbox_to_anchor=(1.0, 1.01),
                ncol=1,
                borderaxespad=0.1,
                handlelength=1.5,
                fontsize=8.5,
                frameon=True,
                fancybox=True,
                facecolor="#FFFFFF",
                edgecolor="#CBD5E1",
                framealpha=0.92,
            )
            fig.subplots_adjust(left=0.10, right=0.97, top=0.88, bottom=0.12)
            sub_lines = {"err": ln_err}
            s_keys = ("err",)
            sub_cursor = {
                "vline": ax.plot([float("nan"), float("nan")], [0.0, 1.0], transform=ax.get_xaxis_transform(), color="#64748B", ls=":", lw=0.9, visible=False, animated=True, scalex=False, scaley=False, zorder=9)[0],
                "hline": ax.plot([0.0, 1.0], [float("nan"), float("nan")], transform=ax.get_yaxis_transform(), color="#64748B", ls=":", lw=0.9, visible=False, animated=True, scalex=False, scaley=False, zorder=9)[0],
                "dot": ax.plot([], [], marker="o", ms=6.5, mec="#FFFFFF", mew=1.5, mfc="#DC2626", ls="none", visible=False, animated=True, scalex=False, scaley=False, zorder=10)[0],
                "tip": ax.annotate(
                    "",
                    xy=(0.0, 0.0),
                    xytext=(12, 12),
                    textcoords="offset points",
                    fontsize=8.5,
                    color="#FFFFFF",
                    family="Segoe UI",
                    bbox=dict(boxstyle="round,pad=0.38", fc="#0F172A", ec="#DC2626", lw=1.2, alpha=0.94),
                    visible=False,
                    animated=True,
                    zorder=11,
                ),
            }

        for idx_k, sk in enumerate(s_keys):
            if idx_k < len(leg.get_lines()):
                leg.get_lines()[idx_k].set_picker(5)
                pick_map[leg.get_lines()[idx_k]] = sk
            if idx_k < len(leg.get_texts()):
                leg.get_texts()[idx_k].set_picker(5)
                pick_map[leg.get_texts()[idx_k]] = sk

        def _sub_redraw_pins():
            for pa in sub_state.get("pinned_artists") or ():
                try:
                    pa.remove()
                except Exception:
                    pass
            sub_state["pinned_artists"] = []
            pins = sub_state.get("pinned") or []
            if not pins:
                return
            prev_p = None
            for seq_i, rec in enumerate(pins, start=1):
                col_p = rec.get("color", "#0284C7")
                if is_3d:
                    xp = float(rec.get("x", rec.get("t", 0.0)))
                    yp = float(rec.get("y", 0.0))
                    zp = float(rec.get("z", 0.0))
                    dot_p = ax.plot(
                        [xp], [yp], [zp],
                        marker="o", ms=6.5, mec="#FFFFFF", mew=1.5, mfc=col_p, ls="none", animated=False, zorder=8,
                    )[0]
                    lines_p = [f"#{seq_i} {rec.get('label', '')}", f"({xp:.2f}, {yp:.2f}, {zp:.2f}) mm"]
                    if prev_p is not None:
                        dx_p = xp - float(prev_p.get("x", prev_p.get("t", 0.0)))
                        dy_p = yp - float(prev_p.get("y", 0.0))
                        dz_p = zp - float(prev_p.get("z", 0.0))
                        dl_p = math.sqrt(dx_p * dx_p + dy_p * dy_p + dz_p * dz_p)
                        lines_p.append(f"dL={dl_p:.2f} mm")
                    tip_p = ax.text(
                        xp, yp, zp, "\n".join(lines_p),
                        fontsize=7.8, color="#0F172A", family="Segoe UI",
                        bbox=dict(boxstyle="round,pad=0.30", fc="#FFFBEB", ec=col_p, lw=1.15, alpha=0.95),
                        animated=False, zorder=9,
                    )
                    sub_state["pinned_artists"].extend((dot_p, tip_p))
                else:
                    tp = float(rec["t"])
                    yp = float(rec["y"])
                    dot_p = ax.plot(
                        [tp], [yp],
                        marker="o", ms=6.5, mec="#FFFFFF", mew=1.5, mfc=col_p, ls="none", animated=False, zorder=8,
                    )[0]
                    lines_p = [f"#{seq_i} {rec.get('label', '')}", f"t={tp:.3f}s  err={yp:+.4f}°"]
                    if prev_p is not None:
                        dt_p = tp - float(prev_p["t"])
                        dy_p = yp - float(prev_p["y"])
                        slope_s = f" | {dy_p / dt_p:+.2f}°/s" if abs(dt_p) > 1e-9 else ""
                        lines_p.append(f"dt={dt_p:+.3f}s dy={dy_p:+.4f}°{slope_s}")
                    x0_p, x1_p = ax.get_xlim()
                    y0_p, y1_p = ax.get_ylim()
                    rx_p = (tp - x0_p) / max(1e-12, x1_p - x0_p)
                    ry_p = (yp - y0_p) / max(1e-12, y1_p - y0_p)
                    fx = rx_p > 0.56
                    go_down = (ry_p > 0.68) if (seq_i % 2 == 1) else (ry_p > 0.25)
                    dx_off = (-12 if fx else 12) + ((-6 if fx else 6) if (seq_i % 2 == 0) else 0)
                    dy_off = -18 if go_down else 14
                    tip_p = ax.annotate(
                        "\n".join(lines_p),
                        xy=(tp, yp),
                        xytext=(dx_off, dy_off),
                        textcoords="offset points",
                        ha="right" if fx else "left",
                        va="top" if go_down else "bottom",
                        fontsize=7.8, color="#0F172A", family="Segoe UI",
                        bbox=dict(boxstyle="round,pad=0.30", fc="#FFFBEB", ec=col_p, lw=1.15, alpha=0.95),
                        animated=False, zorder=8,
                    )
                    sub_state["pinned_artists"].extend((dot_p, tip_p))
                prev_p = rec

        def _sub_clear_pins():
            sub_state["pinned"].clear()
            _sub_redraw_pins()
            canvas.draw_idle()

        def _sub_pin_hit(hit_d: dict):
            if not isinstance(hit_d, dict):
                return
            sub_state["pinned"].append(dict(hit_d))
            _sub_redraw_pins()
            canvas.draw_idle()

        btn_sub_clear_pins.configure(command=_sub_clear_pins)

        def _sub_snap_point(ev_x: float, ev_y: float):
            best = None
            best_d = 28.0001
            if is_3d:
                try:
                    from mpl_toolkits.mplot3d import proj3d
                except Exception:
                    return None
                meta_3d = (
                    ("plan", "Lý thuyết", "#0284C7", sub_lines["plan"]),
                    ("step", "STEP", "#059669", sub_lines["step"]),
                    ("enc", "ENC", "#EA580C", sub_lines["enc"]),
                )
                for sk, lbl_s, col_s, ln in meta_3d:
                    if ln is None or not ln.get_visible():
                        continue
                    xs_d, ys_d, zs_d = ln.get_data_3d()
                    xs_d = np.asarray(xs_d, dtype=np.float64)
                    ys_d = np.asarray(ys_d, dtype=np.float64)
                    zs_d = np.asarray(zs_d, dtype=np.float64)
                    if len(xs_d) == 0:
                        continue
                    fin = np.isfinite(xs_d) & np.isfinite(ys_d) & np.isfinite(zs_d)
                    if not np.any(fin):
                        continue
                    xv, yv, zv = xs_d[fin], ys_d[fin], zs_d[fin]
                    x2, y2, _ = proj3d.proj_transform(xv, yv, zv, ax.get_proj())
                    pts_px = ax.transData.transform(np.column_stack((x2, y2)))
                    d2 = (pts_px[:, 0] - ev_x) ** 2 + (pts_px[:, 1] - ev_y) ** 2
                    km = int(np.argmin(d2))
                    dm = math.sqrt(float(d2[km]))
                    if dm < best_d:
                        best_d = dm
                        best = {
                            "is_3d": True,
                            "series_key": sk,
                            "label": lbl_s,
                            "color": col_s,
                            "t": float(xv[km]),
                            "x": float(xv[km]),
                            "y": float(yv[km]),
                            "z": float(zv[km]),
                            "px": float(pts_px[km, 0]),
                            "py": float(pts_px[km, 1]),
                        }
                return best
            ln_e = sub_lines.get("err")
            if ln_e is None or not ln_e.get_visible():
                return None
            xd = np.asarray(ln_e.get_xdata(), dtype=np.float64)
            yd = np.asarray(ln_e.get_ydata(), dtype=np.float64)
            if len(xd) == 0 or len(xd) != len(yd):
                return None
            x0, x1 = ax.get_xlim()
            y0, y1 = ax.get_ylim()
            dx_span = x1 - x0
            dy_span = y1 - y0
            if abs(dx_span) < 1e-12 or abs(dy_span) < 1e-12:
                return None
            fin = np.isfinite(xd) & np.isfinite(yd) & (xd >= min(x0, x1)) & (xd <= max(x0, x1))
            if not np.any(fin):
                return None
            xv, yv = xd[fin], yd[fin]
            bbox = ax.bbox
            px = bbox.x0 + (xv - x0) / dx_span * bbox.width
            py = bbox.y0 + (yv - y0) / dy_span * bbox.height
            d2 = (px - ev_x) ** 2 + (py - ev_y) ** 2
            k_m = int(np.argmin(d2))
            if math.sqrt(float(d2[k_m])) <= 28.0:
                return {
                    "is_3d": False,
                    "series_key": "err",
                    "label": "STEP − ENC",
                    "color": "#DC2626",
                    "t": float(xv[k_m]),
                    "y": float(yv[k_m]),
                    "px": float(px[k_m]),
                    "py": float(py[k_m]),
                }
            return None

        def _sync_sub_legend():
            for idx_k, sk in enumerate(s_keys):
                a_v = 1.0 if sub_state["vis"].get(sk, True) else 0.25
                if idx_k < len(leg.get_lines()):
                    leg.get_lines()[idx_k].set_alpha(a_v)
                if idx_k < len(leg.get_texts()):
                    leg.get_texts()[idx_k].set_alpha(a_v)

        def _refresh_sub(force_sub: bool = False):
            if sub_state["closing"]:
                return
            try:
                if not sub.winfo_exists():
                    return
            except Exception:
                return
            pts_now = self.points or self.checked_points
            hist_now = list(self._live_chart_history)
            sig_now = (
                id(pts_now),
                len(pts_now) if pts_now else 0,
                len(hist_now),
                hist_now[-1][0] if hist_now else -1.0,
                tuple((k, sub_state["vis"][k]) for k in s_keys),
                sub_state["user_zoomed"],
            )
            if not force_sub and sub_state["last_sig"] == sig_now:
                return
            sub_state["last_sig"] = sig_now

            if is_3d:
                _tc, _qc, xc, _rc = self._compute_planned_xyz_rpy_cached(pts_now)
                xs = np.asarray([h[3] for h in hist_now], dtype=np.float64) if hist_now else None
                xe = np.asarray([h[5] for h in hist_now], dtype=np.float64) if hist_now else None
                has_any = (xc is not None and len(xc) >= 2) or (xs is not None and len(xs) >= 1)
                empty_txt.set_visible(not has_any)
                for sk, mat in (("plan", xc), ("step", xs), ("enc", xe)):
                    vis_k = bool(sub_state["vis"][sk])
                    ln = sub_lines[sk]
                    ln.set_visible(vis_k)
                    if vis_k and mat is not None and len(mat) >= 1:
                        ln.set_data_3d(mat[:, 0], mat[:, 1], mat[:, 2])
                    else:
                        ln.set_data_3d([], [], [])
                if not sub_state["user_zoomed"]:
                    mats = [m for sk, m in (("plan", xc), ("step", xs), ("enc", xe)) if sub_state["vis"][sk] and m is not None and len(m) >= 1]
                    if mats:
                        cat = np.vstack(mats)
                        fin_r = np.all(np.isfinite(cat), axis=1)
                        if np.any(fin_r):
                            cat_f = cat[fin_r]
                            mn = np.nanmin(cat_f, axis=0)
                            mx = np.nanmax(cat_f, axis=0)
                            pad = np.maximum((mx - mn) * 0.05, 1.0)
                            ax.set_xlim(float(mn[0] - pad[0]), float(mx[0] + pad[0]))
                            ax.set_ylim(float(mn[1] - pad[1]), float(mx[1] + pad[1]))
                            ax.set_zlim(float(mn[2] - pad[2]), float(mx[2] + pad[2]))
            else:
                old_fill = sub_state.get("err_fill")
                if old_fill is not None:
                    try:
                        old_fill.remove()
                    except Exception:
                        pass
                    sub_state["err_fill"] = None
                has_live = len(hist_now) >= 1
                empty_txt.set_visible(not has_live)
                vis_e = bool(sub_state["vis"]["err"])
                ln_e = sub_lines["err"]
                if has_live and vis_e:
                    t_l = np.asarray([h[0] for h in hist_now], dtype=np.float64)
                    qs = np.asarray([h[1][j_idx] for h in hist_now], dtype=np.float64)
                    qe = np.asarray([h[2][j_idx] for h in hist_now], dtype=np.float64)
                    err = qs - qe
                    fin_e = err[np.isfinite(err)]
                    rms_v = float(np.sqrt(np.mean(fin_e ** 2))) if len(fin_e) > 0 else 0.0
                    mx_v = float(np.max(np.abs(fin_e))) if len(fin_e) > 0 else 0.0
                    td, yd = _pd.plot_samples(t_l, err, max_points=800)
                    ln_e.set_visible(True)
                    ln_e.set_data(td, yd)
                    if len(td) >= 2:
                        sub_state["err_fill"] = ax.fill_between(td, 0.0, yd, color="#DC2626", alpha=0.12, lw=0)
                    ax.set_title(f"Sai số K{j_idx + 1} · RMS={rms_v:.3f}° Max={mx_v:.3f}°", loc="left", pad=6, fontsize=10, fontweight="bold", color="#1E293B")
                else:
                    ln_e.set_data([], [])
                    ln_e.set_visible(False)
                    ax.set_title(f"Sai số bám khớp K{j_idx + 1} (°)", loc="left", pad=6, fontsize=10, fontweight="bold", color="#1E293B")
                if not sub_state["user_zoomed"]:
                    ax.set_autoscalex_on(True)
                    ax.set_autoscaley_on(True)
                    ax.relim(visible_only=True)
                    ax.margins(x=0.08, y=0.15)
                    ax.autoscale_view()
            _sub_redraw_pins()
            _sync_sub_legend()
            canvas.draw_idle()

        def _reset_sub_zoom(*_args):
            sub_state["user_zoomed"] = False
            if is_3d and hasattr(ax, "view_init"):
                ax.view_init(elev=30, azim=-60)
            _refresh_sub(force_sub=True)

        btn_sub_reset.configure(command=_reset_sub_zoom)
        orig_tb_home = toolbar.home

        def _sub_tb_home(*args, **kwargs):
            sub_state["user_zoomed"] = False
            try:
                orig_tb_home(*args, **kwargs)
            except Exception:
                pass
            _reset_sub_zoom()

        toolbar.home = _sub_tb_home

        def _sub_in_legend(ev) -> bool:
            if not leg.get_visible():
                return False
            try:
                if ev.x is not None and ev.y is not None and leg.get_window_extent().contains(ev.x, ev.y):
                    return True
            except Exception:
                pass
            try:
                return bool(leg.contains(ev)[0])
            except Exception:
                return False

        def _sub_pick(ev):
            sk = pick_map.get(ev.artist)
            if sk is None:
                return
            sub_state["vis"][sk] = not bool(sub_state["vis"].get(sk, True))
            _refresh_sub(force_sub=True)

        def _sub_scroll(ev):
            if ev.inaxes is not ax:
                return
            step = getattr(ev, "step", 0)
            scale = 0.85 if ((ev.button == "up") or (step > 0)) else (1.0 / 0.85)
            if is_3d:
                x0, x1 = ax.get_xlim()
                y0, y1 = ax.get_ylim()
                z0, z1 = ax.get_zlim()
                xc, yc, zc = 0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)
                ax.set_xlim(xc - (xc - x0) * scale, xc + (x1 - xc) * scale)
                ax.set_ylim(yc - (yc - y0) * scale, yc + (y1 - yc) * scale)
                ax.set_zlim(zc - (zc - z0) * scale, zc + (z1 - zc) * scale)
            else:
                if ev.xdata is None or ev.ydata is None:
                    return
                xd, yd = float(ev.xdata), float(ev.ydata)
                x0, x1 = ax.get_xlim()
                y0, y1 = ax.get_ylim()
                ax.set_xlim(xd - (xd - x0) * scale, xd + (x1 - xd) * scale)
                ax.set_ylim(yd - (yd - y0) * scale, yd + (y1 - yd) * scale)
            sub_state["user_zoomed"] = True
            canvas.draw_idle()

        def _sub_press(ev):
            if ev.inaxes is not ax:
                return
            if ev.button == 3:
                sub_state["pan_state"] = None
                return
            if getattr(toolbar, "mode", "") or _sub_in_legend(ev):
                return
            is_shift = ("shift" in str(getattr(ev, "key", "") or "").lower()) or bool(
                getattr(getattr(ev, "guiEvent", None), "state", 0) & 0x0001
            )
            if ev.dblclick and ev.button == 1 and not is_shift:
                sub_state["pan_state"] = None
                _reset_sub_zoom()
                return
            if ev.button == 1 and is_shift:
                sub_state["pan_state"] = None
                if ev.x is not None and ev.y is not None:
                    hit_p = _sub_snap_point(float(ev.x), float(ev.y))
                    if hit_p is not None:
                        _sub_pin_hit(hit_p)
                return
            if is_3d:
                return
            if ev.button == 1 and ev.x is not None and ev.y is not None:
                sub_state["pan_state"] = {
                    "x0": float(ev.x),
                    "y0": float(ev.y),
                    "xlim0": ax.get_xlim(),
                    "ylim0": ax.get_ylim(),
                    "active": False,
                }

        def _sub_hide_cursor():
            if sub_cursor is not None:
                for art in sub_cursor.values():
                    art.set_visible(False)
            sub_bottom_var.set(sub_hint_default)

        def _sub_motion(ev):
            ps = sub_state["pan_state"]
            if ps and ev.x is not None and ev.y is not None:
                dx_px = float(ev.x) - ps["x0"]
                dy_px = float(ev.y) - ps["y0"]
                if not ps["active"]:
                    if math.hypot(dx_px, dy_px) < 4.0:
                        return
                    ps["active"] = True
                x0, x1 = ps["xlim0"]
                y0, y1 = ps["ylim0"]
                dx_d = -dx_px / max(1.0, float(ax.bbox.width)) * (x1 - x0)
                dy_d = -dy_px / max(1.0, float(ax.bbox.height)) * (y1 - y0)
                ax.set_xlim(x0 + dx_d, x1 + dx_d)
                ax.set_ylim(y0 + dy_d, y1 + dy_d)
                sub_state["user_zoomed"] = True
                canvas.draw_idle()
                return
            if getattr(toolbar, "mode", "") or ev.inaxes is not ax or ev.x is None or ev.y is None:
                return
            if _sub_in_legend(ev):
                _sub_hide_cursor()
                if not is_3d:
                    canvas.draw_idle()
                return
            now_m = time.perf_counter()
            if (now_m - float(sub_state.get("last_hover_ts", 0.0))) < 0.016:
                return
            sub_state["last_hover_ts"] = now_m
            hit_h = _sub_snap_point(float(ev.x), float(ev.y))
            n_pins = len(sub_state.get("pinned") or ())
            if is_3d:
                if hit_h is not None:
                    sub_bottom_var.set(
                        f"[3D · {hit_h['label']}] X = {hit_h['x']:.2f} mm | Y = {hit_h['y']:.2f} mm | Z = {hit_h['z']:.2f} mm   (Shift+Click để ghim | Ghim: {n_pins})"
                    )
                else:
                    sub_bottom_var.set(sub_hint_default)
                return
            if sub_cursor is None:
                return
            if hit_h is not None:
                xb, yb, pxb, pyb = hit_h["t"], hit_h["y"], hit_h["px"], hit_h["py"]
                bbox = ax.bbox
                sub_cursor["vline"].set_xdata([xb, xb])
                sub_cursor["hline"].set_ydata([yb, yb])
                sub_cursor["dot"].set_data([xb], [yb])
                tip = sub_cursor["tip"]
                tip.xy = (xb, yb)
                tip_w_px = 175.0 * dpi_scale
                tip_h_px = 58.0 * dpi_scale
                flip_x = (pxb + tip_w_px + 14.0) > bbox.x1
                flip_y = (pyb + tip_h_px + 14.0) > bbox.y1
                tip.set_position((-12 if flip_x else 12, -12 if flip_y else 12))
                tip.set_ha("right" if flip_x else "left")
                tip.set_va("top" if flip_y else "bottom")
                tip.set_text(f"K{j_idx + 1} · STEP − ENC\nt = {xb:.3f} s\nerr = {yb:+.4f}°")
                for art in sub_cursor.values():
                    art.set_visible(True)
                sub_bottom_var.set(f"[K{j_idx + 1} · Sai số] t = {xb:.3f} s | err = {yb:+.4f}°   (Shift+Click để ghim | Ghim: {n_pins})")
                try:
                    canvas.draw()
                    for art in sub_cursor.values():
                        ax.draw_artist(art)
                    canvas.blit(ax.bbox)
                except Exception:
                    canvas.draw_idle()
            else:
                _sub_hide_cursor()
                canvas.draw_idle()

        def _sub_leave(_ev):
            _sub_hide_cursor()
            canvas.draw_idle()

        def _sub_release(_ev):
            sub_state["pan_state"] = None

        sub_state["cids"] = (
            canvas.mpl_connect("pick_event", _sub_pick),
            canvas.mpl_connect("scroll_event", _sub_scroll),
            canvas.mpl_connect("button_press_event", _sub_press),
            canvas.mpl_connect("motion_notify_event", _sub_motion),
            canvas.mpl_connect("button_release_event", _sub_release),
            canvas.mpl_connect("axes_leave_event", _sub_leave),
            canvas.mpl_connect("figure_leave_event", _sub_leave),
        )

        def _poll_sub():
            if sub_state["closing"]:
                return
            try:
                if not sub.winfo_exists():
                    return
            except Exception:
                return
            _refresh_sub(force_sub=False)
            try:
                if not sub_state["closing"] and sub.winfo_exists():
                    sub_state["after_id"] = sub.after(300, _poll_sub)
            except Exception:
                pass

        orig_destroy = sub.destroy

        def _on_sub_close():
            if sub_state["closing"]:
                return
            sub_state["closing"] = True
            aid = sub_state.get("after_id")
            sub_state["after_id"] = None
            if aid is not None:
                try:
                    sub.after_cancel(aid)
                except Exception:
                    pass
            for cid in sub_state.get("cids") or ():
                try:
                    canvas.mpl_disconnect(cid)
                except Exception:
                    pass
            try:
                _pd._teardown_mpl_tk_widgets(canvas, toolbar)
                _pd._close_mpl_figure(fig)
            except Exception:
                pass
            try:
                if sub.winfo_exists():
                    orig_destroy()
            except Exception:
                pass

        sub.protocol("WM_DELETE_WINDOW", _on_sub_close)
        sub.destroy = _on_sub_close
        _refresh_sub(force_sub=True)
        sub_state["after_id"] = sub.after(300, _poll_sub)
        sub.fig = fig
        sub.axes = fig.axes
        sub.reset_zoom = _reset_sub_zoom
        sub.clear_pins = _sub_clear_pins
        sub.pin_point = _sub_pin_hit
        sub.sub_state = sub_state
        self._register_child_chart_window(sub)
        return sub

    def open_charts_window(self, initial_mode: str = "Góc 6 khớp (°)"):
        """Mở cửa sổ Toplevel biểu đồ 9 chế độ gọn, bật/tắt độc lập kênh/đường/chú thích, không khóa cửa sổ chính."""
        existing = self._charts_win
        if existing is not None:
            try:
                if existing.winfo_exists():
                    if initial_mode in self.CHART_MODES and isinstance(self._charts_state, dict):
                        self._charts_state["mode_var"].set(initial_mode)
                        self._sync_chart_channel_bar()
                        self._render_charts_window(force=True)
                    existing.deiconify()
                    existing.lift()
                    return existing
            except Exception:
                self._close_charts_window()

        import numpy as np
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
        from matplotlib.figure import Figure
        from modules import plot_data as _pd, views as _views

        _pd._ensure_mpl_vn_fonts()
        _views._ensure_mpl_vn_fonts()

        win = tk.Toplevel(self.root)
        win.title("BIỂU ĐỒ ĐỘNG HỌC & TELEMETRY ROBOT 6-DOF")
        dpi_scale = max(1.0, min(1.5, float(win.winfo_fpixels("1i")) / 96.0))
        eff_dpi = max(96.0, min(144.0, float(win.winfo_fpixels("1i"))))
        sw = int(win.winfo_screenwidth())
        sh = int(win.winfo_screenheight())
        cw = min(int(round(1180 * dpi_scale)), max(860, sw - 40))
        ch = min(int(round(780 * dpi_scale)), max(560, sh - 70))
        win.geometry(f"{cw}x{ch}+30+20")
        win.configure(bg="#F8FAFC")

        bar = tk.Frame(win, bg="#F8FAFC", padx=8, pady=4)
        bar.pack(fill="x")

        mode_var = tk.StringVar(master=win, value=initial_mode if initial_mode in self.CHART_MODES else self.CHART_MODES[0])
        status_var = tk.StringVar(master=win, value="Sẵn sàng")
        chan_lbl_var = tk.StringVar(master=win, value="Khớp:")
        hint_default = "Chuột: Lăn=Zoom | Kéo trái=Pan | Shift+Click=Ghim | Nhấp đúp=Reset | Click Chú thích / Chuột phải=Tùy chọn"
        bottom_coord_var = tk.StringVar(master=win, value=hint_default)

        # Hàng 0 (Card/Pill): Biểu đồ + Làm mới + Reset Zoom + Bắt điểm + Xóa ghim + Xóa Live + Khớp riêng + TCP riêng
        row0 = tk.Frame(bar, bg="#FFFFFF", highlightbackground="#E2E8F0", highlightthickness=1, padx=6, pady=3)
        row0.pack(fill="x", pady=(0, 3))

        tk.Label(row0, text="Biểu đồ:", font=("Segoe UI", 8, "bold"), bg="#FFFFFF", fg="#334155").pack(side="left", padx=(0, 4))
        cmb_mode = ttk.Combobox(row0, textvariable=mode_var, values=self.CHART_MODES, width=20, state="readonly")
        cmb_mode.pack(side="left", padx=(0, 6))

        ttk.Button(row0, text="Làm mới", style="Compact.TButton", command=lambda: self._render_charts_window(force=True)).pack(
            side="left", padx=2
        )
        btn_reset_all_zoom = ttk.Button(
            row0,
            text="Reset Zoom",
            style="Compact.TButton",
            command=lambda: self._reset_all_charts_zoom(),
        )
        btn_reset_all_zoom.pack(side="left", padx=2)

        cursor_enabled = {"on": True}

        def _style_toggle_btn(btn_w, active: bool, on_bg: str) -> None:
            if active:
                btn_w.configure(bg=on_bg, fg="#ffffff", activebackground=on_bg, activeforeground="#ffffff", relief="flat")
            else:
                btn_w.configure(bg="#E2E8F0", fg="#475569", activebackground="#CBD5E1", activeforeground="#1E293B", relief="flat")

        def _toggle_cursor_mode() -> None:
            cursor_enabled["on"] = not cursor_enabled["on"]
            _style_toggle_btn(btn_cursor_toggle, cursor_enabled["on"], "#0284C7")
            if not cursor_enabled["on"]:
                st_c = self._charts_state
                if isinstance(st_c, dict) and callable(st_c.get("hide_hover_cursor")):
                    st_c["hide_hover_cursor"](blit_now=True)

        btn_cursor_toggle = tk.Button(
            row0,
            text="● Bắt điểm",
            font=("Segoe UI", 8, "bold"),
            bd=0,
            padx=6,
            pady=2,
            cursor="hand2",
            command=_toggle_cursor_mode,
        )
        _style_toggle_btn(btn_cursor_toggle, True, "#0284C7")
        btn_cursor_toggle.pack(side="left", padx=2)

        btn_clear_pins = ttk.Button(
            row0,
            text="Xóa ghim",
            style="Compact.TButton",
            command=lambda: self._clear_chart_pins(),
        )
        btn_clear_pins.pack(side="left", padx=2)

        ttk.Button(
            row0,
            text="Xóa Live",
            style="Compact.TButton",
            command=self._clear_live_chart_history,
        ).pack(side="left", padx=2)
        ttk.Button(row0, text="Khớp riêng", style="Compact.TButton", command=self._open_views_joint_window).pack(
            side="left", padx=(6, 2)
        )
        ttk.Button(row0, text="TCP riêng", style="Compact.TButton", command=self._open_views_cartesian_window).pack(
            side="left", padx=2
        )
        tk.Label(row0, textvariable=status_var, width=1, anchor="e", font=("Segoe UI", 8, "bold"), bg="#FFFFFF", fg="#475569").pack(side="right", fill="x", expand=True, padx=4)

        # Hàng 1 (Card/Pill): Đường vẽ (Pill chấm màu) | Kênh K1..K6 / X-Y-Z / R-P-Y + Hiện hết / Ẩn hết
        row1 = tk.Frame(bar, bg="#FFFFFF", highlightbackground="#E2E8F0", highlightthickness=1, padx=6, pady=3)
        row1.pack(fill="x")

        series_row = tk.Frame(row1, bg="#FFFFFF")
        series_row.pack(side="left")

        series_state = {"plan": True, "step": True, "enc": True, "legend": True}
        series_btns = {}
        series_specs = (
            ("plan", "● Lý thuyết", "#0284C7"),
            ("step", "● STEP", "#059669"),
            ("enc", "● ENC", "#EA580C"),
            ("legend", "Chú thích", "#0F766E"),
        )

        def _toggle_series(key_s: str, on_bg: str) -> None:
            new_val = not series_state[key_s]
            series_state[key_s] = new_val
            _style_toggle_btn(series_btns[key_s], new_val, on_bg)
            st_cur = self._charts_state
            if isinstance(st_cur, dict):
                cur_mode = st_cur["mode_var"].get()
                grp_m, _lbl_m, labels_m = self._chart_channel_spec(cur_mode)
                ch_ids = range(len(labels_m)) if grp_m != "none" else (0,)
                sub_vis = st_cur["sub_vis"]
                for cid in ch_ids:
                    entry = sub_vis.setdefault(
                        (cur_mode, int(cid)),
                        {"plan": True, "step": True, "enc": True, "err": True, "legend": True},
                    )
                    entry[key_s] = new_val
                    if key_s in ("step", "enc"):
                        entry["err"] = new_val
                st_cur["blit_ready"] = False
                st_cur["blit_bg"] = None
                st_cur["blit_pending"] = False
            self._render_charts_window(force=True)

        for _idx_s, (k_s, txt_s, col_s) in enumerate(series_specs):
            b_s = tk.Button(
                series_row,
                text=txt_s,
                font=("Segoe UI", 8, "bold"),
                bd=0,
                padx=6,
                pady=2,
                cursor="hand2",
                command=lambda kk=k_s, cc=col_s: _toggle_series(kk, cc),
            )
            _style_toggle_btn(b_s, True, col_s)
            b_s.pack(side="left", padx=(0, 3))
            series_btns[k_s] = b_s

        sep_mid = ttk.Separator(row1, orient="vertical")
        sep_mid.pack(side="left", fill="y", padx=(6, 6), pady=1)

        chan_lbl = tk.Label(row1, textvariable=chan_lbl_var, font=("Segoe UI", 8, "bold"), bg="#FFFFFF", fg="#334155")
        chan_lbl.pack(side="left", padx=(0, 4))
        chan_row = tk.Frame(row1, bg="#FFFFFF")
        chan_row.pack(side="left")

        chan_state = {
            "joint": [True, True, True, True, True, True],
            "tcp3": [True, True, True],
            "tcp4v": [True, True, True, True],
            "tcp4a": [True, True, True, True],
            "rpy": [True, True, True],
        }
        chan_btns = []
        chan_colors = ("#0284C7", "#059669", "#DC2626", "#EA580C", "#0F766E", "#0891B2")
        for slot_i in range(6):
            b_c = tk.Button(
                chan_row,
                text=f"K{slot_i + 1}",
                width=4,
                font=("Segoe UI", 8, "bold"),
                bd=0,
                padx=3,
                pady=2,
                cursor="hand2",
            )
            b_c.pack(side="left", padx=(0, 3))
            chan_btns.append(b_c)

        sep_chan = ttk.Separator(chan_row, orient="vertical")
        sep_chan.pack(side="left", fill="y", padx=(5, 5), pady=1)

        btn_show_all = ttk.Button(chan_row, text="Hiện hết", width=8, style="Compact.TButton", command=lambda: self._set_all_chart_channels(True))
        btn_show_all.pack(side="left", padx=(0, 3))
        btn_hide_all = ttk.Button(chan_row, text="Ẩn hết", width=7, style="Compact.TButton", command=lambda: self._set_all_chart_channels(False))
        btn_hide_all.pack(side="left", padx=(0, 2))

        # Thanh Tọa Độ Đáy 1 dòng (cao 24px, width=1 anchor='w', hiện hướng dẫn & tọa độ MATLAB Data Cursor)
        bottom_bar = tk.Frame(win, bg="#F1F5F9", highlightbackground="#E2E8F0", highlightthickness=1, height=24)
        bottom_bar.pack(side="bottom", fill="x")
        bottom_bar.pack_propagate(False)
        lbl_bottom_coord = tk.Label(
            bottom_bar,
            textvariable=bottom_coord_var,
            width=1,
            anchor="w",
            font=("Segoe UI", 9),
            bg="#F1F5F9",
            fg="#334155",
            padx=8,
        )
        lbl_bottom_coord.pack(fill="both", expand=True)

        plot_host = tk.Frame(win, bg="#F8FAFC")
        plot_host.pack(fill="both", expand=True, padx=6, pady=(2, 2))

        target_canvas_px_w = max(760.0, float(cw) - 24.0)
        target_canvas_px_h = max(440.0, float(ch) - 155.0)
        fig = Figure(figsize=(target_canvas_px_w / eff_dpi, target_canvas_px_h / eff_dpi), dpi=eff_dpi, facecolor="#F8FAFC")
        _orig_main_savefig = fig.savefig

        def _wrapped_main_savefig(*args, **kwargs):
            st_sv = self._charts_state
            saved_h = []
            if isinstance(st_sv, dict):
                for c_dict in (st_sv.get("cursor_artists") or {}).values():
                    for art_h in c_dict.values():
                        saved_h.append((art_h, bool(art_h.get_visible())))
                        art_h.set_visible(False)
            try:
                return _orig_main_savefig(*args, **kwargs)
            finally:
                for art_h, was_v in saved_h:
                    art_h.set_visible(was_v)

        fig.savefig = _wrapped_main_savefig
        canvas = FigureCanvasTkAgg(fig, master=plot_host)
        toolbar = NavigationToolbar2Tk(canvas, plot_host, pack_toolbar=False)
        toolbar.update()
        toolbar.pack(side="top", fill="x")
        canvas.get_tk_widget().pack(side="top", fill="both", expand=True)

        ctx_menu = tk.Menu(win, tearoff=0)
        ctx_vars = {
            "plan": tk.BooleanVar(master=win, value=True),
            "step": tk.BooleanVar(master=win, value=True),
            "enc": tk.BooleanVar(master=win, value=True),
            "err": tk.BooleanVar(master=win, value=True),
            "legend": tk.BooleanVar(master=win, value=True),
        }

        orig_toolbar_home = toolbar.home

        def _wrapped_toolbar_home(*args, **kwargs) -> None:
            st_now = self._charts_state
            if isinstance(st_now, dict):
                st_now["user_zoomed"].clear()
                _invalidate_blit()
                for ax_i in st_now.get("axes") or ():
                    if hasattr(ax_i, "view_init"):
                        ax_i.view_init(elev=30, azim=-60)
                    else:
                        ax_i.set_autoscalex_on(True)
                        ax_i.set_autoscaley_on(True)
                        ax_i.relim(visible_only=True)
                        ax_i.margins(x=0.10, y=0.22)
                        ax_i.autoscale_view()
            try:
                orig_toolbar_home(*args, **kwargs)
            except Exception:
                pass
            if isinstance(st_now, dict):
                for ax_i in st_now.get("axes") or ():
                    if not hasattr(ax_i, "view_init"):
                        ax_i.set_autoscalex_on(True)
                        ax_i.set_autoscaley_on(True)
                        ax_i.relim(visible_only=True)
                        ax_i.margins(x=0.10, y=0.22)
                        ax_i.autoscale_view()
            self._render_charts_window(force=True)

        toolbar.home = _wrapped_toolbar_home

        orig_canvas_draw = canvas.draw

        def _invalidate_blit() -> None:
            st_now = self._charts_state
            if isinstance(st_now, dict):
                st_now["blit_ready"] = False
                st_now["blit_bg"] = None
                st_now["blit_pending"] = False

        def _cancel_pending_idle_draw() -> None:
            idle_id = getattr(canvas, "_idle_draw_id", None)
            if idle_id is not None:
                try:
                    canvas.get_tk_widget().after_cancel(idle_id)
                except Exception:
                    pass
                try:
                    canvas._idle_draw_id = None
                except Exception:
                    pass

        def _hide_hover_cursor(*, blit_now: bool = False) -> None:
            st_now = self._charts_state
            if not isinstance(st_now, dict):
                return
            changed_h = False
            for c_dict in (st_now.get("cursor_artists") or {}).values():
                for art in c_dict.values():
                    if art.get_visible():
                        art.set_visible(False)
                        changed_h = True
            st_now["hover_ax"] = None
            st_now["last_hover_hit"] = None
            if changed_h:
                bottom_coord_var.set(hint_default)
                if blit_now and st_now.get("blit_ready"):
                    _blit_live_artists(include_cursor=False)
                elif blit_now:
                    canvas.draw_idle()

        def _blit_live_artists(*, include_cursor: bool = True) -> bool:
            st_now = self._charts_state
            if not isinstance(st_now, dict) or not st_now.get("blit_ready"):
                return False
            bg = st_now.get("blit_bg")
            pairs = st_now.get("blit_live_pairs")
            axes_now = st_now.get("axes") or ()
            if bg is None or not axes_now:
                return False
            bbox_now = (round(float(fig.bbox.width), 1), round(float(fig.bbox.height), 1))
            if bbox_now != st_now.get("blit_bbox"):
                return False
            lim_now = tuple((ax.get_xlim(), ax.get_ylim()) for ax in axes_now)
            if lim_now != st_now.get("blit_limits"):
                return False
            try:
                canvas.restore_region(bg)
                for ax_i, ln_list in (pairs or ()):
                    for ln in ln_list:
                        if ln is not None and ln.get_visible():
                            ax_i.draw_artist(ln)
                if include_cursor:
                    h_ax = st_now.get("hover_ax")
                    c_map = st_now.get("cursor_artists") or {}
                    if h_ax is not None and h_ax in c_map:
                        for art in c_map[h_ax].values():
                            if art.get_visible():
                                h_ax.draw_artist(art)
                canvas.blit(fig.bbox)
                _cancel_pending_idle_draw()
                return True
            except Exception:
                _invalidate_blit()
                return False

        def _full_draw_and_cache_bg() -> None:
            _cancel_pending_idle_draw()
            st_now = self._charts_state
            if not isinstance(st_now, dict):
                orig_canvas_draw()
                return
            # Lưu trạng thái Hover Cursor đang hoạt động, rồi ép ẩn trước copy_from_bbox -> 0 bóng ma!
            c_map = st_now.get("cursor_artists") or {}
            active_hover_ax = st_now.get("hover_ax")
            saved_hover_vis = {}
            if active_hover_ax is not None and active_hover_ax in c_map:
                saved_hover_vis = {k_a: bool(art.get_visible()) for k_a, art in c_map[active_hover_ax].items()}
            for c_dict in c_map.values():
                for art in c_dict.values():
                    art.set_visible(False)
            pairs = st_now.get("blit_live_pairs") or ()
            axes_now = st_now.get("axes") or ()
            is_3d_mode = st_now["mode_var"].get() == "Quỹ đạo 3D"
            if is_3d_mode or not axes_now:
                st_now["blit_ready"] = False
                st_now["blit_bg"] = None
                orig_canvas_draw()
                return
            live_lines = [ln for _ax_i, lns in pairs for ln in lns if ln is not None]
            for ln in live_lines:
                ln.set_animated(True)
            try:
                orig_canvas_draw()
                st_now["blit_bg"] = canvas.copy_from_bbox(fig.bbox)
                st_now["blit_bbox"] = (round(float(fig.bbox.width), 1), round(float(fig.bbox.height), 1))
                st_now["blit_limits"] = tuple((ax.get_xlim(), ax.get_ylim()) for ax in axes_now)
                st_now["blit_ready"] = True
            except Exception:
                st_now["blit_ready"] = False
                st_now["blit_bg"] = None
            finally:
                for ln in live_lines:
                    ln.set_animated(False)
            if st_now.get("blit_ready"):
                try:
                    for ax_i, lns in pairs:
                        for ln in lns:
                            if ln is not None and ln.get_visible():
                                ax_i.draw_artist(ln)
                    # Vẽ đè lại Hover Data Cursor đang active -> không biến mất mỗi nhịp 250ms!
                    if active_hover_ax is not None and active_hover_ax in c_map and any(saved_hover_vis.values()):
                        for k_a, art in c_map[active_hover_ax].items():
                            if saved_hover_vis.get(k_a, False):
                                art.set_visible(True)
                                active_hover_ax.draw_artist(art)
                    canvas.blit(fig.bbox)
                except Exception:
                    st_now["blit_ready"] = False
                    orig_canvas_draw()

        def _smart_canvas_draw() -> None:
            _cancel_pending_idle_draw()
            st_now = self._charts_state
            if isinstance(st_now, dict) and st_now.get("blit_pending"):
                st_now["blit_pending"] = False
                if _blit_live_artists():
                    return
            if isinstance(st_now, dict):
                st_now["blit_pending"] = False
            _full_draw_and_cache_bg()

        canvas.draw = _smart_canvas_draw

        def _on_canvas_resize(_e=None) -> None:
            _invalidate_blit()

        canvas.get_tk_widget().bind("<Configure>", _on_canvas_resize, add="+")

        # --- Tương tác chuột: Legend pick + Zoom tâm chuột (2D & 3D) + Anchor-locked Pan + Menu chuột phải ---
        def _reset_subplot_zoom(mode_k: str, ch_id: int, ax_obj=None) -> None:
            st_now = self._charts_state
            if not isinstance(st_now, dict):
                return
            st_now["user_zoomed"].discard((mode_k, int(ch_id)))
            _invalidate_blit()
            if ax_obj is not None and hasattr(ax_obj, "view_init"):
                ax_obj.view_init(elev=30, azim=-60)
                self._render_charts_window(force=True)
            elif ax_obj is not None and not hasattr(ax_obj, "get_zlim"):
                ax_obj.set_autoscalex_on(True)
                ax_obj.set_autoscaley_on(True)
                ax_obj.relim(visible_only=True)
                ax_obj.margins(x=0.10, y=0.22)
                ax_obj.autoscale_view()
                canvas.draw_idle()
            else:
                self._render_charts_window(force=True)

        def _set_subplot_vis(mode_k: str, ch_id: int, key_s: str, val: bool) -> None:
            st_now = self._charts_state
            if not isinstance(st_now, dict):
                return
            entry = st_now["sub_vis"].setdefault(
                (mode_k, int(ch_id)),
                {"plan": True, "step": True, "enc": True, "err": True, "legend": True},
            )
            entry[key_s] = bool(val)
            _invalidate_blit()
            self._render_charts_window(force=True)

        def _show_all_3_lines_subplot(mode_k: str, ch_id: int) -> None:
            st_now = self._charts_state
            if not isinstance(st_now, dict):
                return
            entry = st_now["sub_vis"].setdefault(
                (mode_k, int(ch_id)),
                {"plan": True, "step": True, "enc": True, "err": True, "legend": True},
            )
            entry["plan"] = True
            entry["step"] = True
            entry["enc"] = True
            entry["err"] = True
            _invalidate_blit()
            self._render_charts_window(force=True)

        def _is_in_legend(ax_obj, event) -> bool:
            if ax_obj is None:
                return False
            leg = ax_obj.get_legend()
            if leg is None or not leg.get_visible():
                return False
            try:
                if event.x is not None and event.y is not None:
                    bbox_l = leg.get_window_extent()
                    if bbox_l is not None and bbox_l.contains(event.x, event.y):
                        return True
            except Exception:
                pass
            try:
                hit, _ = leg.contains(event)
                return bool(hit)
            except Exception:
                return False

        def _unit_for_mode(mode_k: str) -> str:
            if "(N·m)" in mode_k:
                return "N·m"
            if "(Hz)" in mode_k:
                return "°"
            if "(°/s²)" in mode_k:
                return "°/s²"
            if "(°/s)" in mode_k:
                return "°/s"
            if "(mm/s²)" in mode_k:
                return "mm/s²"
            if "(mm/s)" in mode_k:
                return "mm/s"
            if "(mm)" in mode_k:
                return "mm"
            if "(°)" in mode_k:
                return "°"
            return ""

        def _rate_unit(unit_s: str) -> str:
            u = str(unit_s or "").strip()
            return {
                "°": "°/s",
                "độ": "°/s",
                "°/s": "°/s²",
                "°/s²": "°/s³",
                "mm": "mm/s",
                "mm/s": "mm/s²",
                "mm/s²": "mm/s³",
            }.get(u, f"{u}/s" if u else "/s")

        def _snap_curve_point(ax_obj, ev_x: float, ev_y: float):
            """Vector hóa pixel 2D (chống NaN, không dùng searchsorted) + proj3d cho 3D; trả về dict điểm gần nhất <= 28px."""
            st_now = self._charts_state
            if not isinstance(st_now, dict) or ax_obj is None:
                return None
            ch_id = st_now.get("ax_to_chid", {}).get(ax_obj)
            if ch_id is None:
                return None
            mode_k = st_now["mode_var"].get()
            cand_lines = st_now.get("ax_curve_lines", {}).get(ax_obj) or ()
            if not cand_lines:
                return None
            best = None
            best_d = 28.0001
            if hasattr(ax_obj, "get_zlim"):
                try:
                    from mpl_toolkits.mplot3d import proj3d
                except Exception:
                    return None
                for sk, lbl_s, col_s, ln in cand_lines:
                    if ln is None or not ln.get_visible():
                        continue
                    xs, ys, zs = ln.get_data_3d()
                    xs = np.asarray(xs, dtype=np.float64)
                    ys = np.asarray(ys, dtype=np.float64)
                    zs = np.asarray(zs, dtype=np.float64)
                    if len(xs) == 0:
                        continue
                    fin = np.isfinite(xs) & np.isfinite(ys) & np.isfinite(zs)
                    if not np.any(fin):
                        continue
                    xv, yv, zv = xs[fin], ys[fin], zs[fin]
                    x2, y2, _ = proj3d.proj_transform(xv, yv, zv, ax_obj.get_proj())
                    pts_px = ax_obj.transData.transform(np.column_stack((x2, y2)))
                    d2 = (pts_px[:, 0] - ev_x) ** 2 + (pts_px[:, 1] - ev_y) ** 2
                    km = int(np.argmin(d2))
                    dm = math.sqrt(float(d2[km]))
                    if dm < best_d:
                        best_d = dm
                        best = {
                            "mode": mode_k,
                            "ch_id": int(ch_id),
                            "series_key": sk,
                            "label": lbl_s,
                            "color": col_s,
                            "t": float(xv[km]),
                            "y": float(yv[km]),
                            "z": float(zv[km]),
                            "px": float(pts_px[km, 0]),
                            "py": float(pts_px[km, 1]),
                            "is_3d": True,
                        }
                return best

            x0, x1 = ax_obj.get_xlim()
            y0, y1 = ax_obj.get_ylim()
            xmin, xmax = (x0, x1) if x0 <= x1 else (x1, x0)
            bbox = ax_obj.bbox
            dx_span = x1 - x0
            dy_span = y1 - y0
            if abs(dx_span) < 1e-12 or abs(dy_span) < 1e-12:
                return None
            for sk, lbl_s, col_s, ln in cand_lines:
                if ln is None or not ln.get_visible():
                    continue
                xd = np.asarray(ln.get_xdata(), dtype=np.float64)
                yd = np.asarray(ln.get_ydata(), dtype=np.float64)
                if len(xd) == 0 or len(xd) != len(yd):
                    continue
                fin = np.isfinite(xd) & np.isfinite(yd) & (xd >= xmin) & (xd <= xmax)
                if not np.any(fin):
                    continue
                xv = xd[fin]
                yv = yd[fin]
                px = bbox.x0 + (xv - x0) / dx_span * bbox.width
                py = bbox.y0 + (yv - y0) / dy_span * bbox.height
                d2 = (px - ev_x) ** 2 + (py - ev_y) ** 2
                km = int(np.argmin(d2))
                dm = math.sqrt(float(d2[km]))
                if dm < best_d:
                    best_d = dm
                    best = {
                        "mode": mode_k,
                        "ch_id": int(ch_id),
                        "series_key": sk,
                        "label": lbl_s,
                        "color": col_s,
                        "t": float(xv[km]),
                        "y": float(yv[km]),
                        "px": float(px[km]),
                        "py": float(py[km]),
                        "is_3d": False,
                    }
            return best

        def _pin_point_record(hit: dict) -> None:
            st_now = self._charts_state
            if not isinstance(st_now, dict) or not isinstance(hit, dict):
                return
            is_3d = bool(hit.get("is_3d", False))
            rec = {
                "mode": hit["mode"],
                "ch_id": int(hit["ch_id"]),
                "series_key": hit["series_key"],
                "label": hit["label"],
                "color": hit["color"],
                "t": float(hit["t"]),
                "y": float(hit["y"]),
                "is_3d": is_3d,
            }
            if is_3d:
                rec["x"] = float(hit.get("x", hit["t"]))
                rec["z"] = float(hit.get("z", 0.0))
            st_now["pinned_records"].append(rec)
            _invalidate_blit()
            self._render_charts_window(force=True)

        def _clear_subplot_pins(mode_k: str, ch_id: int) -> None:
            st_now = self._charts_state
            if not isinstance(st_now, dict):
                return
            st_now["pinned_records"] = [
                r for r in st_now["pinned_records"] if not (r["mode"] == mode_k and int(r["ch_id"]) == int(ch_id))
            ]
            _invalidate_blit()
            self._render_charts_window(force=True)

        def _popup_context_menu(ax_obj, event) -> None:
            st_now = self._charts_state
            if not isinstance(st_now, dict):
                return
            ch_id = st_now.get("ax_to_chid", {}).get(ax_obj)
            if ch_id is None:
                return
            cur_mode = st_now["mode_var"].get()
            entry = st_now["sub_vis"].setdefault(
                (cur_mode, int(ch_id)),
                {"plan": True, "step": True, "enc": True, "err": True, "legend": True},
            )
            ctx_vars["plan"].set(bool(entry.get("plan", True)))
            ctx_vars["step"].set(bool(entry.get("step", True)))
            ctx_vars["enc"].set(bool(entry.get("enc", True)))
            ctx_vars["err"].set(bool(entry.get("err", True)))
            ctx_vars["legend"].set(bool(entry.get("legend", True)))
            hit_ctx = (
                _snap_curve_point(ax_obj, float(event.x), float(event.y))
                if (event.x is not None and event.y is not None)
                else None
            )

            ctx_menu.delete(0, "end")
            if cur_mode == "Sai số bám (°)":
                ctx_menu.add_checkbutton(
                    label="Sai số STEP − ENC",
                    variable=ctx_vars["err"],
                    command=lambda m=cur_mode, c=int(ch_id): _set_subplot_vis(m, c, "err", ctx_vars["err"].get()),
                )
            else:
                ctx_menu.add_checkbutton(
                    label="Lý thuyết",
                    variable=ctx_vars["plan"],
                    command=lambda m=cur_mode, c=int(ch_id): _set_subplot_vis(m, c, "plan", ctx_vars["plan"].get()),
                )
                ctx_menu.add_checkbutton(
                    label="STEP",
                    variable=ctx_vars["step"],
                    command=lambda m=cur_mode, c=int(ch_id): _set_subplot_vis(m, c, "step", ctx_vars["step"].get()),
                )
                ctx_menu.add_checkbutton(
                    label="ENC",
                    variable=ctx_vars["enc"],
                    command=lambda m=cur_mode, c=int(ch_id): _set_subplot_vis(m, c, "enc", ctx_vars["enc"].get()),
                )
            ctx_menu.add_checkbutton(
                label="Chú thích đồ thị này",
                variable=ctx_vars["legend"],
                command=lambda m=cur_mode, c=int(ch_id): _set_subplot_vis(m, c, "legend", ctx_vars["legend"].get()),
            )
            ctx_menu.add_separator()
            if hit_ctx is not None:
                ctx_menu.add_command(
                    label="Ghim điểm tại đây",
                    command=lambda h=hit_ctx: _pin_point_record(h),
                )
            ctx_menu.add_command(
                label="Xóa ghim đồ thị này",
                command=lambda m=cur_mode, c=int(ch_id): _clear_subplot_pins(m, c),
            )
            ctx_menu.add_command(
                label="Hiện cả 3 đường",
                command=lambda m=cur_mode, c=int(ch_id): _show_all_3_lines_subplot(m, c),
            )
            ctx_menu.add_command(
                label="Reset zoom đồ thị này",
                command=lambda m=cur_mode, c=int(ch_id), a=ax_obj: _reset_subplot_zoom(m, c, a),
            )
            ctx_menu.add_command(
                label="Mở riêng đồ thị này",
                command=lambda m=cur_mode, c=int(ch_id): self._open_single_chart_window(m, c),
            )
            gui_ev = getattr(event, "guiEvent", None)
            if gui_ev is not None and hasattr(gui_ev, "x_root") and hasattr(gui_ev, "y_root"):
                rx, ry = int(gui_ev.x_root), int(gui_ev.y_root)
            else:
                rx = win.winfo_pointerx()
                ry = win.winfo_pointery()
            try:
                ctx_menu.tk_popup(rx, ry)
            finally:
                try:
                    ctx_menu.grab_release()
                except Exception:
                    pass

        def _on_mpl_pick(event) -> None:
            st_now = self._charts_state
            if not isinstance(st_now, dict):
                return
            info = st_now.get("legend_pick_map", {}).get(event.artist)
            if info is None:
                return
            mode_k, ch_id, series_key = info
            entry = st_now["sub_vis"].setdefault(
                (mode_k, int(ch_id)),
                {"plan": True, "step": True, "enc": True, "err": True, "legend": True},
            )
            entry[series_key] = not bool(entry.get(series_key, True))
            _invalidate_blit()
            self._render_charts_window(force=True)

        def _on_mpl_scroll(event) -> None:
            st_now = self._charts_state
            if not isinstance(st_now, dict):
                return
            ax = event.inaxes
            ch_id = st_now.get("ax_to_chid", {}).get(ax)
            if ax is None or ch_id is None:
                return
            _hide_hover_cursor(blit_now=False)
            cur_mode = st_now["mode_var"].get()
            step = getattr(event, "step", 0)
            is_zoom_in = (event.button == "up") or (step > 0)
            scale = 0.85 if is_zoom_in else (1.0 / 0.85)
            if hasattr(ax, "get_zlim"):
                x0, x1 = ax.get_xlim()
                y0, y1 = ax.get_ylim()
                z0, z1 = ax.get_zlim()
                xc, yc, zc = 0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)
                ax.set_xlim(xc - (xc - x0) * scale, xc + (x1 - xc) * scale)
                ax.set_ylim(yc - (yc - y0) * scale, yc + (y1 - yc) * scale)
                ax.set_zlim(zc - (zc - z0) * scale, zc + (z1 - zc) * scale)
            else:
                if event.xdata is None or event.ydata is None:
                    return
                xd, yd = float(event.xdata), float(event.ydata)
                x0, x1 = ax.get_xlim()
                y0, y1 = ax.get_ylim()
                ax.set_xlim(xd - (xd - x0) * scale, xd + (x1 - xd) * scale)
                ax.set_ylim(yd - (yd - y0) * scale, yd + (y1 - yd) * scale)
            st_now["user_zoomed"].add((cur_mode, int(ch_id)))
            _invalidate_blit()
            canvas.draw_idle()

        def _on_mpl_button_press(event) -> None:
            st_now = self._charts_state
            if not isinstance(st_now, dict):
                return
            ax = event.inaxes
            is_shift = ("shift" in str(getattr(event, "key", "") or "").lower()) or bool(
                getattr(getattr(event, "guiEvent", None), "state", 0) & 0x0001
            )
            # Thứ tự 6 tầng @Critic:
            # (i) Chuột phải -> hủy pan & mở menu ngữ cảnh
            if event.button == 3:
                st_now["pan_state"] = None
                if ax is not None and ax in st_now.get("ax_to_chid", {}):
                    _popup_context_menu(ax, event)
                return
            if ax is None or ax not in st_now.get("ax_to_chid", {}):
                return
            # (ii) Nhường NavigationToolbar2Tk khi toolbar.mode != ''
            if getattr(toolbar, "mode", ""):
                return
            # (iii) Click trong Legend -> single-click pick_event, cấm pan/reset/ghim
            if _is_in_legend(ax, event):
                return
            ch_id = st_now["ax_to_chid"][ax]
            cur_mode = st_now["mode_var"].get()
            # (iv) Double-click & không giữ Shift -> Reset Zoom (cả 2D & 3D)
            if event.dblclick and event.button == 1 and not is_shift:
                st_now["pan_state"] = None
                _reset_subplot_zoom(cur_mode, ch_id, ax)
                return
            # (v) Shift + Click trái -> Ghim điểm (chỉ khi nút 'Bắt điểm' đang bật, cả 2D & 3D, KHÔNG khởi tạo pan!)
            if event.button == 1 and is_shift:
                st_now["pan_state"] = None
                if cursor_enabled["on"] and event.x is not None and event.y is not None:
                    hit = _snap_curve_point(ax, float(event.x), float(event.y))
                    if hit is not None:
                        _pin_point_record(hit)
                return
            # (vi) Chuột trái thường -> nhường Axes3D xoay, còn 2D khởi tạo Anchor-locked Pan deadzone 4px
            if hasattr(ax, "get_zlim"):
                return
            if event.button == 1 and event.x is not None and event.y is not None:
                st_now["pan_state"] = {
                    "ax": ax,
                    "ch_id": int(ch_id),
                    "mode": cur_mode,
                    "x_px0": float(event.x),
                    "y_px0": float(event.y),
                    "xlim0": ax.get_xlim(),
                    "ylim0": ax.get_ylim(),
                    "active": False,
                }

        def _on_mpl_motion(event) -> None:
            st_now = self._charts_state
            if not isinstance(st_now, dict):
                return
            ps = st_now.get("pan_state")
            if ps and event.x is not None and event.y is not None:
                dx_px = float(event.x) - ps["x_px0"]
                dy_px = float(event.y) - ps["y_px0"]
                if not ps["active"]:
                    if math.hypot(dx_px, dy_px) < 4.0:
                        return
                    ps["active"] = True
                    _hide_hover_cursor(blit_now=False)
                ax = ps["ax"]
                bbox = ax.bbox
                w_px = max(1.0, float(bbox.width))
                h_px = max(1.0, float(bbox.height))
                x0, x1 = ps["xlim0"]
                y0, y1 = ps["ylim0"]
                dx_data = -dx_px / w_px * (x1 - x0)
                dy_data = -dy_px / h_px * (y1 - y0)
                ax.set_xlim(x0 + dx_data, x1 + dx_data)
                ax.set_ylim(y0 + dy_data, y1 + dy_data)
                st_now["user_zoomed"].add((ps["mode"], ps["ch_id"]))
                _invalidate_blit()
                canvas.draw_idle()
                return

            # MATLAB Data Cursor (60Hz blit, throttle >= 16ms)
            if not cursor_enabled["on"] or getattr(toolbar, "mode", ""):
                return
            ax = event.inaxes
            if ax is None or ax not in st_now.get("ax_to_chid", {}) or event.x is None or event.y is None:
                _hide_hover_cursor(blit_now=True)
                return
            if _is_in_legend(ax, event):
                _hide_hover_cursor(blit_now=True)
                return
            now_m = time.perf_counter()
            if (now_m - float(st_now.get("last_hover_ts", 0.0))) < 0.016:
                return
            st_now["last_hover_ts"] = now_m

            hit = _snap_curve_point(ax, float(event.x), float(event.y))
            if hit is None:
                _hide_hover_cursor(blit_now=True)
                return

            cur_mode = st_now["mode_var"].get()
            unit_s = _unit_for_mode(cur_mode)
            grp_c, _lbl_c, labels_c = self._chart_channel_spec(cur_mode)
            ch_name = labels_c[hit["ch_id"]] if (grp_c != "none" and hit["ch_id"] < len(labels_c)) else "3D"

            if hit.get("is_3d"):
                bottom_coord_var.set(
                    f"[3D · {hit['label']}] X = {hit['t']:.2f} mm | Y = {hit['y']:.2f} mm | Z = {hit['z']:.2f} mm"
                )
                return

            # Ẩn cursor ở các subplot khác
            for other_ax, c_dict in (st_now.get("cursor_artists") or {}).items():
                if other_ax is not ax:
                    for art in c_dict.values():
                        art.set_visible(False)

            c_cur = (st_now.get("cursor_artists") or {}).get(ax)
            if c_cur is None:
                return
            t_v, y_v = hit["t"], hit["y"]
            c_cur["vline"].set_xdata([t_v, t_v])
            c_cur["hline"].set_ydata([y_v, y_v])
            c_cur["dot"].set_data([t_v], [y_v])
            c_cur["dot"].set_markerfacecolor(hit["color"])
            tip = c_cur["tip"]
            tip.xy = (t_v, y_v)
            bbox = ax.bbox
            tip_w_px = 175.0 * dpi_scale
            tip_h_px = 58.0 * dpi_scale
            flip_x = (hit["px"] + tip_w_px + 14.0) > bbox.x1
            flip_y = (hit["py"] + tip_h_px + 14.0) > bbox.y1
            tip.set_position((-12 if flip_x else 12, -12 if flip_y else 12))
            tip.set_ha("right" if flip_x else "left")
            tip.set_va("top" if flip_y else "bottom")
            tip.get_bbox_patch().set_edgecolor(hit["color"])
            tip.set_text(f"{ch_name} · {hit['label']}\nt = {t_v:.3f} s\ny = {y_v:.3f} {unit_s}".strip())
            for art in c_cur.values():
                art.set_visible(True)
            st_now["hover_ax"] = ax
            st_now["last_hover_hit"] = hit

            n_pins = len(st_now.get("pinned_records") or ())
            bottom_coord_var.set(
                f"[{ch_name} · {hit['label']}] t = {t_v:.3f} s | y = {y_v:.3f} {unit_s}   (Shift+Click để ghim | Ghim: {n_pins})"
            )
            if not _blit_live_artists(include_cursor=True):
                _full_draw_and_cache_bg()
                _blit_live_artists(include_cursor=True)

        def _on_mpl_leave(_event) -> None:
            _hide_hover_cursor(blit_now=True)

        def _on_mpl_button_release(_event) -> None:
            st_now = self._charts_state
            if isinstance(st_now, dict):
                st_now["pan_state"] = None

        mpl_cids = (
            canvas.mpl_connect("pick_event", _on_mpl_pick),
            canvas.mpl_connect("scroll_event", _on_mpl_scroll),
            canvas.mpl_connect("button_press_event", _on_mpl_button_press),
            canvas.mpl_connect("motion_notify_event", _on_mpl_motion),
            canvas.mpl_connect("button_release_event", _on_mpl_button_release),
            canvas.mpl_connect("axes_leave_event", _on_mpl_leave),
            canvas.mpl_connect("figure_leave_event", _on_mpl_leave),
        )

        self._charts_win = win
        self._charts_state = {
            "win": win,
            "fig": fig,
            "eff_dpi": eff_dpi,
            "canvas": canvas,
            "toolbar": toolbar,
            "btn_reset_all_zoom": btn_reset_all_zoom,
            "btn_cursor_toggle": btn_cursor_toggle,
            "btn_clear_pins": btn_clear_pins,
            "cursor_enabled": cursor_enabled,
            "bottom_coord_var": bottom_coord_var,
            "lbl_bottom_coord": lbl_bottom_coord,
            "hint_default": hint_default,
            "ctx_menu": ctx_menu,
            "ctx_vars": ctx_vars,
            "mpl_cids": mpl_cids,
            "sub_vis": {},
            "user_zoomed": set(),
            "pan_state": None,
            "ax_to_chid": {},
            "ax_curve_lines": {},
            "cursor_artists": {},
            "hover_ax": None,
            "last_hover_hit": None,
            "last_hover_ts": 0.0,
            "pinned_records": [],
            "pinned_artists": [],
            "err_fills": [],
            "legend_pick_map": {},
            "blit_live": _blit_live_artists,
            "hide_hover_cursor": _hide_hover_cursor,
            "pin_point_record": _pin_point_record,
            "unit_for_mode": _unit_for_mode,
            "rate_unit": _rate_unit,
            "invalidate_blit": _invalidate_blit,
            "reset_subplot_zoom": _reset_subplot_zoom,
            "set_subplot_vis": _set_subplot_vis,
            "blit_ready": False,
            "blit_pending": False,
            "blit_bg": None,
            "blit_bbox": None,
            "blit_limits": None,
            "blit_live_pairs": (),
            "last_vis_key": None,
            "mode_var": mode_var,
            "status_var": status_var,
            "chan_lbl_var": chan_lbl_var,
            "chan_lbl": chan_lbl,
            "chan_row": chan_row,
            "sep_mid": sep_mid,
            "cmb_mode": cmb_mode,
            "series_state": series_state,
            "series_btns": series_btns,
            "series_colors": {"plan": "#0284C7", "step": "#059669", "enc": "#EA580C", "legend": "#0F766E"},
            "chan_state": chan_state,
            "chan_btns": chan_btns,
            "chan_colors": chan_colors,
            "sep_chan": sep_chan,
            "btn_show_all": btn_show_all,
            "btn_hide_all": btn_hide_all,
            "style_toggle": _style_toggle_btn,
            "last_sig": None,
            "after_id": None,
            "last_draw_ms": 25.0,
            "np": np,
            "pd": _pd,
        }

        def _on_mode_change(_e=None):
            _hide_hover_cursor(blit_now=False)
            bottom_coord_var.set(hint_default)
            self._sync_chart_channel_bar()
            self._render_charts_window(force=True)

        cmb_mode.bind("<<ComboboxSelected>>", _on_mode_change)
        win.protocol("WM_DELETE_WINDOW", self._close_charts_window)

        self._sync_chart_channel_bar()
        self._render_charts_window(force=True)
        self._schedule_charts_refresh()
        self._log("Đã mở cửa sổ BIỂU ĐỒ động học & telemetry (9 chế độ, bật/tắt độc lập kênh/đường/chú thích)", "ĐỒ THỊ")
        return win

    def _reset_all_charts_zoom(self) -> None:
        st = self._charts_state
        if not isinstance(st, dict):
            return
        st["user_zoomed"].clear()
        inv_fn = st.get("invalidate_blit")
        if callable(inv_fn):
            inv_fn()
        for ax_i in st.get("axes") or ():
            if hasattr(ax_i, "view_init"):
                ax_i.view_init(elev=30, azim=-60)
            else:
                ax_i.set_autoscalex_on(True)
                ax_i.set_autoscaley_on(True)
                ax_i.relim(visible_only=True)
                ax_i.margins(x=0.10, y=0.22)
                ax_i.autoscale_view()
        self._render_charts_window(force=True)

    def _toggle_chart_channel(self, group_key: str, idx: int) -> None:
        st = self._charts_state
        if not isinstance(st, dict):
            return
        flags = st["chan_state"].get(group_key)
        if flags is None or not (0 <= idx < len(flags)):
            return
        flags[idx] = not flags[idx]
        self._sync_chart_channel_bar()
        self._render_charts_window(force=True)

    def _set_all_chart_channels(self, enabled: bool) -> None:
        st = self._charts_state
        if not isinstance(st, dict):
            return
        mode = st["mode_var"].get()
        grp, _lbl, labels = self._chart_channel_spec(mode)
        if grp in st["chan_state"]:
            st["chan_state"][grp] = [bool(enabled)] * len(labels)
            self._sync_chart_channel_bar()
            self._render_charts_window(force=True)

    def _clear_chart_pins(self) -> None:
        st = self._charts_state
        if not isinstance(st, dict):
            return
        st["pinned_records"] = []
        inv_fn = st.get("invalidate_blit")
        if callable(inv_fn):
            inv_fn()
        self._render_charts_window(force=True)

    def _sync_chart_channel_bar(self) -> None:
        st = self._charts_state
        if not isinstance(st, dict):
            return
        mode = st["mode_var"].get()
        grp, lbl_txt, labels = self._chart_channel_spec(mode)
        style_fn = st["style_toggle"]
        chan_btns = st["chan_btns"]
        chan_colors = st["chan_colors"]
        if grp == "none" or not labels:
            st["sep_mid"].pack_forget()
            st["chan_lbl"].pack_forget()
            st["chan_row"].pack_forget()
            return
        st["chan_lbl_var"].set(lbl_txt)
        if not st["sep_mid"].winfo_ismapped():
            st["sep_mid"].pack(side="left", fill="y", padx=(6, 6), pady=1)
        if not st["chan_lbl"].winfo_ismapped():
            st["chan_lbl"].pack(side="left", padx=(0, 4))
        if not st["chan_row"].winfo_ismapped():
            st["chan_row"].pack(side="left")
        flags = st["chan_state"][grp]
        for i, btn in enumerate(chan_btns):
            if i < len(labels):
                btn.configure(
                    text=labels[i],
                    command=lambda gg=grp, ii=i: self._toggle_chart_channel(gg, ii),
                )
                style_fn(btn, bool(flags[i]), chan_colors[i % len(chan_colors)])
                if not btn.winfo_ismapped():
                    btn.pack(side="left", padx=(0, 3), before=st["sep_chan"])
            else:
                btn.pack_forget()

    def _schedule_charts_refresh(self) -> None:
        st = self._charts_state
        win = self._charts_win
        if not isinstance(st, dict) or win is None:
            return
        try:
            if not win.winfo_exists():
                self._close_charts_window()
                return
        except Exception:
            self._close_charts_window()
            return
        self._render_charts_window(force=False)
        delay_ms = max(250, min(600, int(float(st.get("last_draw_ms", 25.0)) * 2.5)))
        try:
            st["after_id"] = self.root.after(delay_ms, self._schedule_charts_refresh)
        except Exception:
            pass

    def _render_charts_window(self, *, force: bool = False) -> None:
        st = self._charts_state
        win = self._charts_win
        if not isinstance(st, dict) or win is None:
            return
        try:
            if not win.winfo_exists():
                self._close_charts_window()
                return
        except Exception:
            self._close_charts_window()
            return

        mode = st["mode_var"].get()
        ser = st["series_state"]
        sub_vis = st["sub_vis"]
        user_zoomed = st["user_zoomed"]

        grp, _lbl, _chan_labels = self._chart_channel_spec(mode)
        if grp in st["chan_state"]:
            active_idx = tuple(i for i, on in enumerate(st["chan_state"][grp]) if on)
        else:
            active_idx = (0,)

        def _get_ch_vis(ch_id: int) -> dict:
            key = (mode, int(ch_id))
            entry = sub_vis.get(key)
            if entry is None:
                entry = {
                    "plan": bool(ser["plan"]),
                    "step": bool(ser["step"]),
                    "enc": bool(ser["enc"]),
                    "err": bool(ser["step"] or ser["enc"]),
                    "legend": bool(ser["legend"]),
                }
                sub_vis[key] = entry
            elif "err" not in entry:
                entry["err"] = bool(entry.get("step", True) or entry.get("enc", True))
            return entry

        per_ch_vis = tuple(
            (
                int(cid),
                bool(_get_ch_vis(cid)["plan"]),
                bool(_get_ch_vis(cid)["step"]),
                bool(_get_ch_vis(cid)["enc"]),
                bool(_get_ch_vis(cid)["err"]),
                bool(_get_ch_vis(cid)["legend"]),
            )
            for cid in active_idx
        )
        want_plan = any(v[1] for v in per_ch_vis) if per_ch_vis else bool(ser["plan"])
        want_step = any(v[2] for v in per_ch_vis) if per_ch_vis else bool(ser["step"])
        want_enc = any(v[3] for v in per_ch_vis) if per_ch_vis else bool(ser["enc"])

        pts = self.points or self.checked_points
        hist = self._live_chart_history
        d1_now = float(_tsr.D_MM[0])
        d6_now = float(self._active_d6_mm())
        tcp_d1_d6 = (d1_now, d6_now)
        sig = (
            mode,
            active_idx,
            per_ch_vis,
            id(pts),
            len(pts) if pts else 0,
            len(hist),
            hist[-1][0] if hist else -1.0,
            tcp_d1_d6,
        )
        if not force and st.get("last_sig") == sig:
            return
        st["last_sig"] = sig

        t_draw_start = time.perf_counter()
        np = st["np"]
        _pd = st["pd"]
        fig = st["fig"]
        canvas = st["canvas"]
        max_pts_draw = 800
        # Hệ số tỷ lệ chữ chuẩn hóa theo kích thước inch thực của Figure: 96 DPI -> 1.0, 144 DPI @ 1366x768 -> ~0.64
        fs = max(0.58, min(1.0, float(fig.get_figwidth()) / 11.2, float(fig.get_figheight()) / 5.4))
        st["fs"] = fs

        need_tcp = mode in (
            "Vị trí TCP (mm)",
            "Vận tốc TCP (mm/s)",
            "Gia tốc TCP (mm/s²)",
            "Góc R-P-Y (°)",
            "Quỹ đạo 3D",
        )

        def _unwrap_rpy_arr(arr):
            if arr is None or len(arr) < 2:
                return arr
            fn_u = getattr(_pd, "_unwrap_rpy_deg_finite", None)
            if callable(fn_u):
                try:
                    return np.asarray(fn_u(arr), dtype=np.float64)
                except Exception:
                    pass
            out_u = np.array(arr, dtype=np.float64, copy=True)
            for col_i in range(min(3, out_u.shape[1])):
                fin_c = np.isfinite(out_u[:, col_i])
                if np.count_nonzero(fin_c) >= 2:
                    out_u[fin_c, col_i] = np.rad2deg(np.unwrap(np.deg2rad(out_u[fin_c, col_i])))
            return out_u

        # Cache quỹ đạo đã TÍNH theo (id(pts), len(pts), (d1, d6)) để live refresh không tính lại FK/đạo hàm
        plan_base_key = (id(pts), len(pts) if pts else 0)
        plan_cache = st.get("plan_cache")
        if not isinstance(plan_cache, dict) or plan_cache.get("base_key") != plan_base_key:
            plan_cache = {
                "base_key": plan_base_key,
                "t": None,
                "q": None,
                "tcp_d1_d6": None,
                "xyz": None,
                "rpy": None,
                "qty": {},
            }
            if pts and len(pts) >= 2:
                arr_p = np.asarray(pts, dtype=np.float64)
                plan_cache["t"] = arr_p[:, 0]
                plan_cache["q"] = arr_p[:, 1:7]
            st["plan_cache"] = plan_cache

        t_plan = q_plan = xyz_plan = rpy_plan = None
        if plan_cache["t"] is not None:
            t_plan = plan_cache["t"]
            q_plan = plan_cache["q"]
            if need_tcp and want_plan:
                if plan_cache.get("tcp_d1_d6") != tcp_d1_d6 or plan_cache["xyz"] is None or plan_cache["rpy"] is None:
                    xyz_c = rpy_c = None
                    if abs(float(_tsr.D_MM[5]) - d6_now) <= 1e-9:
                        try:
                            arr_p = np.asarray(pts, dtype=np.float64)
                            pk = _pd.planned_kinematics(arr_p)
                            if isinstance(pk, dict):
                                raw_xyz = pk.get("xyz_mm") if pk.get("xyz_mm") is not None else pk.get("xyz")
                                if raw_xyz is not None:
                                    x_tmp = np.asarray(raw_xyz, dtype=np.float64)
                                    if x_tmp.ndim == 2 and x_tmp.shape[1] >= 3:
                                        xyz_c = x_tmp[:, :3]
                                raw_rpy = pk.get("rpy_deg") if pk.get("rpy_deg") is not None else pk.get("rpy")
                                if raw_rpy is not None:
                                    r_tmp = np.asarray(raw_rpy, dtype=np.float64)
                                    if r_tmp.ndim == 2 and r_tmp.shape[1] >= 3:
                                        rpy_c = r_tmp[:, :3]
                        except Exception:
                            pass
                    if xyz_c is None or rpy_c is None:
                        xyz_l, rpy_l = [], []
                        for row_q in q_plan:
                            x_v, r_v = _compute_fk_xyz_rpy_deg(row_q, d6_override_mm=d6_now)
                            xyz_l.append(x_v)
                            rpy_l.append(r_v)
                        if xyz_c is None:
                            xyz_c = np.asarray(xyz_l, dtype=np.float64)
                        if rpy_c is None:
                            rpy_c = np.asarray(rpy_l, dtype=np.float64)
                    rpy_c = _unwrap_rpy_arr(rpy_c)
                    plan_cache["tcp_d1_d6"] = tcp_d1_d6
                    plan_cache["xyz"] = xyz_c
                    plan_cache["rpy"] = rpy_c
                    plan_cache["qty"].pop("tcp_va", None)
                xyz_plan = plan_cache["xyz"]
                rpy_plan = plan_cache["rpy"]

        need_live_now = want_step or want_enc or (mode == "Sai số bám (°)")
        t_live = q_step = q_enc = xyz_step = rpy_step = xyz_enc = rpy_enc = None
        if need_live_now and len(hist) >= 1:
            t_live = np.asarray([h[0] for h in hist], dtype=np.float64)
            if not need_tcp:
                q_step = np.asarray([h[1] for h in hist], dtype=np.float64)
                q_enc = np.asarray([h[2] for h in hist], dtype=np.float64)
            else:
                xyz_step = np.asarray([h[3] for h in hist], dtype=np.float64)
                rpy_step = _unwrap_rpy_arr(np.asarray([h[4] for h in hist], dtype=np.float64))
                xyz_enc = np.asarray([h[5] for h in hist], dtype=np.float64)
                rpy_enc = _unwrap_rpy_arr(np.asarray([h[6] for h in hist], dtype=np.float64))

        def _joint_qty(t_arr, q_arr, kind_code):
            if t_arr is None or q_arr is None or len(t_arr) < 2:
                return None
            if kind_code == "pos":
                return q_arr
            if kind_code == "vel":
                return np.asarray(_pd.quantities(t_arr, q_arr, mode="Vận tốc góc"), dtype=np.float64)
            if kind_code == "acc":
                return np.asarray(_pd.quantities(t_arr, q_arr, mode="Gia tốc góc"), dtype=np.float64)
            return q_arr

        def _plan_joint_qty(kind_code):
            if t_plan is None or q_plan is None:
                return None
            k_c = f"j_{kind_code}"
            if k_c not in plan_cache["qty"]:
                plan_cache["qty"][k_c] = _joint_qty(t_plan, q_plan, kind_code)
            return plan_cache["qty"][k_c]

        def _tcp_vel_acc(t_arr, xyz_arr):
            if t_arr is None or xyz_arr is None or len(t_arr) < 2:
                return None, None
            v_xyz = np.asarray(_pd._safe_time_gradient(xyz_arr, t_arr), dtype=np.float64)
            a_xyz = np.asarray(_pd._safe_time_gradient(v_xyz, t_arr), dtype=np.float64)
            v_mag = np.linalg.norm(v_xyz, axis=1, keepdims=True)
            a_mag = np.linalg.norm(a_xyz, axis=1, keepdims=True)
            return np.hstack((v_xyz, v_mag)), np.hstack((a_xyz, a_mag))

        def _plan_tcp_va():
            if t_plan is None or xyz_plan is None:
                return None, None
            if "tcp_va" not in plan_cache["qty"]:
                plan_cache["qty"]["tcp_va"] = _tcp_vel_acc(t_plan, xyz_plan)
            return plan_cache["qty"]["tcp_va"]

        def _set_line_xy(line_obj, x_arr, y_arr, visible: bool):
            if line_obj is None:
                return
            line_obj.set_visible(bool(visible))
            if not visible or x_arr is None or y_arr is None or len(x_arr) == 0:
                line_obj.set_data([], [])
                return
            xd, yd = _pd.plot_samples(x_arr, y_arr, max_points=max_pts_draw)
            line_obj.set_data(xd, yd)

        def _rescale_axes(ax_list, ch_ids, *, force_rescale: bool) -> bool:
            changed = False
            for ax_i, cid in zip(ax_list, ch_ids):
                if (mode, int(cid)) in user_zoomed:
                    continue
                ax_i.set_autoscalex_on(True)
                ax_i.set_autoscaley_on(True)
                ax_i.relim(visible_only=True)
                if force_rescale:
                    ax_i.margins(x=0.10, y=0.22)
                    ax_i.autoscale_view()
                    changed = True
                else:
                    dl = ax_i.dataLim
                    if dl.width == 0 and dl.height == 0 and not np.isfinite(dl.x0):
                        continue
                    x0, x1 = ax_i.get_xlim()
                    y0, y1 = ax_i.get_ylim()
                    out_x = np.isfinite(dl.x0) and np.isfinite(dl.x1) and (dl.x0 < x0 or dl.x1 > x1)
                    out_y = np.isfinite(dl.y0) and np.isfinite(dl.y1) and (dl.y0 < y0 or dl.y1 > y1)
                    if out_x or out_y:
                        ax_i.margins(x=0.20, y=0.30)
                        ax_i.autoscale_view()
                        changed = True
            return changed

        def _make_grid_axes(n_items: int, is_joint_grid: bool):
            from matplotlib.gridspec import GridSpec

            if is_joint_grid:
                if n_items == 1:
                    gs = GridSpec(1, 1, figure=fig)
                    flat = [fig.add_subplot(gs[0, 0])]
                    nr, nc, bottom_start = 1, 1, 0
                elif n_items == 2:
                    gs = GridSpec(1, 2, figure=fig)
                    flat = [fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])]
                    nr, nc, bottom_start = 1, 2, 0
                elif n_items == 3:
                    gs = GridSpec(1, 3, figure=fig)
                    flat = [fig.add_subplot(gs[0, i]) for i in range(3)]
                    nr, nc, bottom_start = 1, 3, 0
                elif n_items == 4:
                    gs = GridSpec(2, 2, figure=fig)
                    flat = [fig.add_subplot(gs[r, c]) for r in range(2) for c in range(2)]
                    nr, nc, bottom_start = 2, 2, 2
                elif n_items == 5:
                    # GridSpec(2, 6): hàng trên 3 ô (33.3%/ô), hàng dưới 2 ô phóng rộng 50%/ô -> 0 lỗ trống góc!
                    gs = GridSpec(2, 6, figure=fig)
                    flat = [
                        fig.add_subplot(gs[0, 0:2]),
                        fig.add_subplot(gs[0, 2:4]),
                        fig.add_subplot(gs[0, 4:6]),
                        fig.add_subplot(gs[1, 0:3]),
                        fig.add_subplot(gs[1, 3:6]),
                    ]
                    nr, nc, bottom_start = 2, 3, 3
                else:
                    gs = GridSpec(2, 3, figure=fig)
                    flat = [fig.add_subplot(gs[r, c]) for r in range(2) for c in range(3)][:n_items]
                    nr, nc, bottom_start = 2, 3, 3
            else:
                gs = GridSpec(n_items, 1, figure=fig)
                flat = [fig.add_subplot(gs[i, 0]) for i in range(n_items)]
                nr, nc, bottom_start = n_items, 1, n_items - 1

            for idx_ax, ax_i in enumerate(flat):
                ax_i.set_facecolor("#FFFFFF")
                ax_i.spines["top"].set_visible(False)
                ax_i.spines["right"].set_visible(False)
                ax_i.spines["left"].set_color("#CBD5E1")
                ax_i.spines["left"].set_linewidth(0.9)
                ax_i.spines["bottom"].set_color("#CBD5E1")
                ax_i.spines["bottom"].set_linewidth(0.9)
                ax_i.tick_params(labelsize=8.2 * fs, colors="#475569")
                if is_joint_grid and bottom_start > 0 and idx_ax < bottom_start:
                    ax_i.tick_params(labelbottom=False)
                ax_i.minorticks_on()
                ax_i.grid(True, which="major", color="#E2E8F0", lw=0.75, alpha=0.9)
                ax_i.grid(True, which="minor", color="#F1F5F9", lw=0.5, alpha=0.7)
                if is_joint_grid and n_items >= 4:
                    ax_i.locator_params(axis="both", nbins=4)
                st["cursor_artists"][ax_i] = {
                    "vline": ax_i.plot([float("nan"), float("nan")], [0.0, 1.0], transform=ax_i.get_xaxis_transform(), color="#64748B", ls=":", lw=0.9, visible=False, animated=True, scalex=False, scaley=False, zorder=9)[0],
                    "hline": ax_i.plot([0.0, 1.0], [float("nan"), float("nan")], transform=ax_i.get_yaxis_transform(), color="#64748B", ls=":", lw=0.9, visible=False, animated=True, scalex=False, scaley=False, zorder=9)[0],
                    "dot": ax_i.plot([], [], marker="o", ms=6.0 * fs + 0.5, mec="#FFFFFF", mew=1.3, mfc="#0284C7", ls="none", visible=False, animated=True, scalex=False, scaley=False, zorder=10)[0],
                    "tip": ax_i.annotate(
                        "",
                        xy=(0.0, 0.0),
                        xytext=(10, 10),
                        textcoords="offset points",
                        fontsize=7.8 * fs,
                        color="#FFFFFF",
                        family="Segoe UI",
                        bbox=dict(boxstyle="round,pad=0.32", fc="#0F172A", ec="#0284C7", lw=1.1, alpha=0.94),
                        visible=False,
                        animated=True,
                        zorder=11,
                    ),
                }
            return flat, nr, nc, bottom_start

        def _attach_pickable_legend(
            ax_obj,
            ch_id: int,
            series_keys: tuple[str, ...],
            *,
            is_3d_ax: bool = False,
            compact: bool = False,
            y_anchor: float = 1.01,
        ):
            if is_3d_ax:
                leg = ax_obj.legend(
                    fontsize=8.2 * fs,
                    loc="upper right",
                    frameon=True,
                    fancybox=True,
                    facecolor="#FFFFFF",
                    edgecolor="#CBD5E1",
                    framealpha=0.92,
                )
            elif compact:
                leg = ax_obj.legend(
                    loc="lower right",
                    bbox_to_anchor=(1.0, y_anchor),
                    ncol=max(1, len(series_keys)),
                    borderaxespad=0.08,
                    handlelength=1.05,
                    handletextpad=0.30,
                    columnspacing=0.50,
                    borderpad=0.20,
                    fontsize=7.4 * fs,
                    frameon=True,
                    fancybox=True,
                    facecolor="#FFFFFF",
                    edgecolor="#CBD5E1",
                    framealpha=0.92,
                )
            else:
                leg = ax_obj.legend(
                    loc="lower right",
                    bbox_to_anchor=(1.0, y_anchor),
                    ncol=max(1, len(series_keys)),
                    borderaxespad=0.08,
                    handlelength=1.35,
                    handletextpad=0.40,
                    columnspacing=0.70,
                    borderpad=0.24,
                    fontsize=7.8 * fs,
                    frameon=True,
                    fancybox=True,
                    facecolor="#FFFFFF",
                    edgecolor="#CBD5E1",
                    framealpha=0.92,
                )
            pick_map = st["legend_pick_map"]
            leg_lines = leg.get_lines()
            leg_texts = leg.get_texts()
            for idx_k, s_key in enumerate(series_keys):
                if idx_k < len(leg_lines):
                    leg_lines[idx_k].set_picker(5)
                    pick_map[leg_lines[idx_k]] = (mode, int(ch_id), s_key)
                if idx_k < len(leg_texts):
                    leg_texts[idx_k].set_picker(5)
                    pick_map[leg_texts[idx_k]] = (mode, int(ch_id), s_key)
            return leg

        def _sync_legend_items(leg_obj, ch_id: int, series_keys: tuple[str, ...]):
            if leg_obj is None:
                return
            cv = _get_ch_vis(ch_id)
            leg_obj.set_visible(bool(cv["legend"]))
            leg_lines = leg_obj.get_lines()
            leg_texts = leg_obj.get_texts()
            for idx_k, s_key in enumerate(series_keys):
                on_k = bool(cv.get(s_key, True))
                a_val = 1.0 if on_k else 0.25
                if idx_k < len(leg_lines):
                    leg_lines[idx_k].set_alpha(a_val)
                if idx_k < len(leg_texts):
                    leg_texts[idx_k].set_alpha(a_val)

        built_key = (mode, active_idx, round(fs, 3))
        need_rebuild = st.get("built_key") != built_key
        vis_key = per_ch_vis
        vis_changed = need_rebuild or (st.get("last_vis_key") != vis_key)
        plan_applied_key = (plan_base_key, tcp_d1_d6 if need_tcp else (0.0, 0.0), built_key, tuple((v[0], v[1]) for v in per_ch_vis))
        plan_changed = need_rebuild or (st.get("plan_applied_key") != plan_applied_key)
        force_rescale_now = need_rebuild or plan_changed or vis_changed
        limits_changed = force_rescale_now
        blit_pairs = ()

        if need_rebuild:
            fig.clear()
            st["built_key"] = built_key
            st["axes"] = []
            st["lines"] = {}
            st["legends"] = []
            st["legend_meta"] = []
            st["ax_to_chid"] = {}
            st["ax_curve_lines"] = {}
            st["cursor_artists"] = {}
            st["hover_ax"] = None
            st["pinned_artists"] = []
            st["err_fills"] = []
            st["legend_pick_map"] = {}
            st["plan_applied_key"] = None
            st["blit_ready"] = False
            st["blit_bg"] = None
            st["blit_live_pairs"] = ()

        # Trường hợp ẨN HẾT khớp/trục: không crash, hiển thị thông báo gọn giữa khung
        if grp != "none" and len(active_idx) == 0:
            if need_rebuild:
                fig.text(
                    0.5,
                    0.5,
                    "Đang ẩn hết — bấm 'Hiện hết' hoặc chọn khớp/trục ở thanh trên để xem",
                    ha="center",
                    va="center",
                    fontsize=11,
                    color="#64748B",
                    fontweight="bold",
                )
            st["plan_applied_key"] = plan_applied_key
            st["last_vis_key"] = vis_key
            st["status_var"].set(f"QĐ: {len(pts) if pts else 0} | Live: {len(hist)}")
            canvas.draw_idle()
            st["last_draw_ms"] = (time.perf_counter() - t_draw_start) * 1000.0
            return

        if mode in ("Góc 6 khớp (°)", "Vận tốc góc (°/s)", "Gia tốc góc (°/s²)"):
            code_map = {
                "Góc 6 khớp (°)": "pos",
                "Vận tốc góc (°/s)": "vel",
                "Gia tốc góc (°/s²)": "acc",
            }
            kc = code_map[mode]
            if need_rebuild:
                axes_flat, nr, nc, bottom_start = _make_grid_axes(len(active_idx), True)
                l_plan, l_step, l_enc = [], [], []
                legs, leg_meta = [], []
                for pos_i, j_idx in enumerate(active_idx):
                    ax = axes_flat[pos_i]
                    st["ax_to_chid"][ax] = int(j_idx)
                    lp = ax.plot([], [], color="#0284C7", lw=1.85, antialiased=True, label="Lý thuyết")[0]
                    ls = ax.plot([], [], color="#059669", lw=1.65, ls="--", antialiased=True, label="STEP")[0]
                    le = ax.plot([], [], color="#EA580C", lw=1.65, ls=":", antialiased=True, label="ENC")[0]
                    l_plan.append(lp)
                    l_step.append(ls)
                    l_enc.append(le)
                    st["ax_curve_lines"][ax] = (
                        ("plan", "Lý thuyết", "#0284C7", lp),
                        ("step", "STEP", "#059669", ls),
                        ("enc", "ENC", "#EA580C", le),
                    )
                    is_3col = nc >= 3
                    ttl_txt = f"K{j_idx + 1}" if is_3col else f"Khớp K{j_idx + 1}"
                    ax.set_title(ttl_txt, loc="left", pad=4, fontsize=9.8 * fs, fontweight="bold", color="#0F172A")
                    leg_i = _attach_pickable_legend(ax, j_idx, ("plan", "step", "enc"), compact=is_3col)
                    legs.append(leg_i)
                    leg_meta.append((leg_i, int(j_idx), ("plan", "step", "enc")))
                    if pos_i == 0 or (bottom_start > 0 and pos_i == bottom_start):
                        ax.set_ylabel(st["unit_for_mode"](mode), fontsize=8.8 * fs, fontweight="semibold", color="#334155", labelpad=3)
                    if pos_i >= bottom_start:
                        ax.set_xlabel("Thời gian (s)", fontsize=8.8 * fs, fontweight="semibold", color="#334155")
                fig.suptitle(mode, fontsize=11.5 * fs, fontweight="bold", color="#0F172A")
                fig.subplots_adjust(left=0.075, right=0.98, top=0.85, bottom=0.14, wspace=0.24, hspace=0.46)
                st["axes"] = axes_flat
                st["lines"] = {"plan": l_plan, "step": l_step, "enc": l_enc}
                st["legends"] = legs
                st["legend_meta"] = leg_meta

            axes_flat = st["axes"]
            lines = st["lines"]
            if plan_changed:
                y_plan = _plan_joint_qty(kc) if want_plan else None
                for pos_i, j_idx in enumerate(active_idx):
                    cv = _get_ch_vis(j_idx)
                    _set_line_xy(lines["plan"][pos_i], t_plan, y_plan[:, j_idx] if y_plan is not None else None, cv["plan"])
            y_step = _joint_qty(t_live, q_step, kc) if want_step else None
            y_enc = _joint_qty(t_live, q_enc, kc) if want_enc else None
            for pos_i, j_idx in enumerate(active_idx):
                cv = _get_ch_vis(j_idx)
                _set_line_xy(lines["step"][pos_i], t_live, y_step[:, j_idx] if y_step is not None else None, cv["step"])
                _set_line_xy(lines["enc"][pos_i], t_live, y_enc[:, j_idx] if y_enc is not None else None, cv["enc"])
            limits_changed = _rescale_axes(axes_flat, active_idx, force_rescale=force_rescale_now)
            blit_pairs = tuple((axes_flat[i], (lines["step"][i], lines["enc"][i])) for i in range(len(axes_flat)))

        elif mode == "Sai số bám (°)":
            if need_rebuild:
                axes_flat, nr, nc, bottom_start = _make_grid_axes(len(active_idx), True)
                l_err, empty_txts, legs, leg_meta = [], [], [], []
                for pos_i, j_idx in enumerate(active_idx):
                    ax = axes_flat[pos_i]
                    st["ax_to_chid"][ax] = int(j_idx)
                    le = ax.plot([], [], color="#DC2626", lw=1.65, antialiased=True, label="Δq")[0]
                    l_err.append(le)
                    st["ax_curve_lines"][ax] = (("err", "STEP − ENC", "#DC2626", le),)
                    ax.axhline(0.0, color="#64748B", lw=0.8, ls=":")
                    txt = ax.text(
                        0.5,
                        0.5,
                        "Chưa có dữ liệu Live STEP/ENC",
                        ha="center",
                        va="center",
                        transform=ax.transAxes,
                        fontsize=8.2 * fs,
                        color="#64748B",
                    )
                    empty_txts.append(txt)
                    ax.set_title(f"Sai số K{j_idx + 1}", loc="left", pad=4, fontsize=9.0 * fs, fontweight="bold", color="#1E293B")
                    leg_i = _attach_pickable_legend(ax, j_idx, ("err",), compact=True, y_anchor=1.01)
                    legs.append(leg_i)
                    leg_meta.append((leg_i, int(j_idx), ("err",)))
                    if pos_i == 0 or (bottom_start > 0 and pos_i == bottom_start):
                        ax.set_ylabel("Sai số (°)", fontsize=8.8 * fs, fontweight="semibold", color="#334155", labelpad=3)
                    if pos_i >= bottom_start:
                        ax.set_xlabel("Thời gian (s)", fontsize=8.8 * fs, fontweight="semibold", color="#334155")
                fig.suptitle("Sai số bám khớp: STEP − ENC (°)", fontsize=11.5 * fs, fontweight="bold", color="#0F172A")
                fig.subplots_adjust(left=0.075, right=0.98, top=0.85, bottom=0.14, wspace=0.24, hspace=0.52)
                st["axes"] = axes_flat
                st["lines"] = {"err": l_err, "empty": empty_txts}
                st["legends"] = legs
                st["legend_meta"] = leg_meta

            # Xóa sạch fill_between cũ trước mỗi nhịp (0 rò PolyCollection)
            for pf in st.get("err_fills") or ():
                try:
                    pf.remove()
                except Exception:
                    pass
            st["err_fills"] = []

            axes_flat = st["axes"]
            l_err = st["lines"]["err"]
            empty_txts = st["lines"]["empty"]
            err_arr = (q_step - q_enc) if (q_step is not None and q_enc is not None) else None
            has_err_global = err_arr is not None and t_live is not None and len(t_live) >= 1
            for pos_i, j_idx in enumerate(active_idx):
                ax = axes_flat[pos_i]
                cv = _get_ch_vis(j_idx)
                show_err_i = bool(cv["err"])
                empty_txts[pos_i].set_visible(not has_err_global)
                if has_err_global and show_err_i:
                    xd, yd = _pd.plot_samples(t_live, err_arr[:, j_idx], max_points=max_pts_draw)
                    l_err[pos_i].set_visible(True)
                    l_err[pos_i].set_data(xd, yd)
                    if len(xd) >= 2:
                        st["err_fills"].append(ax.fill_between(xd, 0.0, yd, color="#DC2626", alpha=0.12, lw=0))
                    col_e = err_arr[:, j_idx]
                    fin_e = col_e[np.isfinite(col_e)]
                    if len(fin_e) > 0:
                        rms_i = float(np.sqrt(np.mean(fin_e ** 2)))
                        mx_i = float(np.max(np.abs(fin_e)))
                    else:
                        rms_i = 0.0
                        mx_i = 0.0
                    ax.set_title(f"K{j_idx + 1} · RMS {rms_i:.2f}° Max {mx_i:.2f}°", loc="left", pad=4, fontsize=8.8 * fs, fontweight="bold", color="#1E293B")
                else:
                    l_err[pos_i].set_data([], [])
                    l_err[pos_i].set_visible(False)
                    ax.set_title(f"Sai số K{j_idx + 1}", loc="left", pad=4, fontsize=8.8 * fs, fontweight="bold", color="#1E293B")
            limits_changed = _rescale_axes(axes_flat, active_idx, force_rescale=force_rescale_now)

        elif mode in ("Vị trí TCP (mm)", "Góc R-P-Y (°)"):
            is_xyz = mode == "Vị trí TCP (mm)"
            comp_names = ("X (mm)", "Y (mm)", "Z (mm)") if is_xyz else ("Roll (°)", "Pitch (°)", "Yaw (°)")
            if need_rebuild:
                axes_col, _nr, _nc, _bs = _make_grid_axes(len(active_idx), False)
                l_plan, l_step, l_enc, legs, leg_meta = [], [], [], [], []
                for pos_i, c_idx in enumerate(active_idx):
                    ax = axes_col[pos_i]
                    st["ax_to_chid"][ax] = int(c_idx)
                    lp = ax.plot([], [], color="#0284C7", lw=1.85, antialiased=True, label="Lý thuyết")[0]
                    ls = ax.plot([], [], color="#059669", lw=1.65, ls="--", antialiased=True, label="STEP")[0]
                    le = ax.plot([], [], color="#EA580C", lw=1.65, ls=":", antialiased=True, label="ENC")[0]
                    l_plan.append(lp)
                    l_step.append(ls)
                    l_enc.append(le)
                    st["ax_curve_lines"][ax] = (
                        ("plan", "Lý thuyết", "#0284C7", lp),
                        ("step", "STEP", "#059669", ls),
                        ("enc", "ENC", "#EA580C", le),
                    )
                    ax.set_title(comp_names[c_idx], loc="left", pad=4, fontsize=9.8 * fs, fontweight="bold", color="#1E293B")
                    ax.set_ylabel(comp_names[c_idx], fontsize=8.8 * fs, fontweight="semibold", color="#334155")
                    if pos_i < len(active_idx) - 1:
                        ax.tick_params(labelbottom=False)
                    leg_i = _attach_pickable_legend(ax, c_idx, ("plan", "step", "enc"))
                    legs.append(leg_i)
                    leg_meta.append((leg_i, int(c_idx), ("plan", "step", "enc")))
                axes_col[-1].set_xlabel("Thời gian (s)", fontsize=8.8 * fs, fontweight="semibold", color="#334155")
                fig.suptitle(mode, fontsize=11.5 * fs, fontweight="bold", color="#0F172A")
                fig.subplots_adjust(left=0.09, right=0.98, top=0.85, bottom=0.14, hspace=0.46)
                st["axes"] = axes_col
                st["lines"] = {"plan": l_plan, "step": l_step, "enc": l_enc}
                st["legends"] = legs
                st["legend_meta"] = leg_meta

            axes_col = st["axes"]
            lines = st["lines"]
            p_dat = (xyz_plan if is_xyz else rpy_plan) if want_plan else None
            s_dat = (xyz_step if is_xyz else rpy_step) if want_step else None
            e_dat = (xyz_enc if is_xyz else rpy_enc) if want_enc else None
            if plan_changed:
                for pos_i, c_idx in enumerate(active_idx):
                    cv = _get_ch_vis(c_idx)
                    _set_line_xy(lines["plan"][pos_i], t_plan, p_dat[:, c_idx] if (p_dat is not None and t_plan is not None) else None, cv["plan"])
            for pos_i, c_idx in enumerate(active_idx):
                cv = _get_ch_vis(c_idx)
                _set_line_xy(lines["step"][pos_i], t_live, s_dat[:, c_idx] if (s_dat is not None and t_live is not None) else None, cv["step"])
                _set_line_xy(lines["enc"][pos_i], t_live, e_dat[:, c_idx] if (e_dat is not None and t_live is not None) else None, cv["enc"])
            limits_changed = _rescale_axes(axes_col, active_idx, force_rescale=force_rescale_now)
            blit_pairs = tuple((axes_col[i], (lines["step"][i], lines["enc"][i])) for i in range(len(axes_col)))

        elif mode in ("Vận tốc TCP (mm/s)", "Gia tốc TCP (mm/s²)"):
            is_vel = mode.startswith("Vận tốc")
            comp_names = ("Vx (mm/s)", "Vy (mm/s)", "Vz (mm/s)", "|V| (mm/s)") if is_vel else ("Ax (mm/s²)", "Ay (mm/s²)", "Az (mm/s²)", "|A| (mm/s²)")
            if need_rebuild:
                axes_col, _nr, _nc, _bs = _make_grid_axes(len(active_idx), False)
                l_plan, l_step, l_enc, legs, leg_meta = [], [], [], [], []
                for pos_i, c_idx in enumerate(active_idx):
                    ax = axes_col[pos_i]
                    st["ax_to_chid"][ax] = int(c_idx)
                    c_plan = "#0F766E" if c_idx == 3 else "#0284C7"
                    lp = ax.plot([], [], color=c_plan, lw=1.85, antialiased=True, label="Lý thuyết")[0]
                    ls = ax.plot([], [], color="#059669", lw=1.65, ls="--", antialiased=True, label="STEP")[0]
                    le = ax.plot([], [], color="#EA580C", lw=1.65, ls=":", antialiased=True, label="ENC")[0]
                    l_plan.append(lp)
                    l_step.append(ls)
                    l_enc.append(le)
                    st["ax_curve_lines"][ax] = (
                        ("plan", "Lý thuyết", c_plan, lp),
                        ("step", "STEP", "#059669", ls),
                        ("enc", "ENC", "#EA580C", le),
                    )
                    ax.set_title(comp_names[c_idx], loc="left", pad=4, fontsize=9.8 * fs, fontweight="bold", color="#1E293B")
                    ax.set_ylabel(comp_names[c_idx], fontsize=8.8 * fs, fontweight="semibold", color="#334155")
                    if pos_i < len(active_idx) - 1:
                        ax.tick_params(labelbottom=False)
                    leg_i = _attach_pickable_legend(ax, c_idx, ("plan", "step", "enc"))
                    legs.append(leg_i)
                    leg_meta.append((leg_i, int(c_idx), ("plan", "step", "enc")))
                axes_col[-1].set_xlabel("Thời gian (s)", fontsize=8.8 * fs, fontweight="semibold", color="#334155")
                fig.suptitle(mode, fontsize=11.5 * fs, fontweight="bold", color="#0F172A")
                fig.subplots_adjust(left=0.10, right=0.98, top=0.85, bottom=0.14, hspace=0.52)
                st["axes"] = axes_col
                st["lines"] = {"plan": l_plan, "step": l_step, "enc": l_enc}
                st["legends"] = legs
                st["legend_meta"] = leg_meta

            axes_col = st["axes"]
            lines = st["lines"]
            if plan_changed:
                vp_plan, ap_plan = _plan_tcp_va() if want_plan else (None, None)
                p_dat = vp_plan if is_vel else ap_plan
                for pos_i, c_idx in enumerate(active_idx):
                    cv = _get_ch_vis(c_idx)
                    _set_line_xy(lines["plan"][pos_i], t_plan, p_dat[:, c_idx] if (p_dat is not None and t_plan is not None) else None, cv["plan"])
            vp_step, ap_step = _tcp_vel_acc(t_live, xyz_step) if want_step else (None, None)
            vp_enc, ap_enc = _tcp_vel_acc(t_live, xyz_enc) if want_enc else (None, None)
            s_dat = vp_step if is_vel else ap_step
            e_dat = vp_enc if is_vel else ap_enc
            for pos_i, c_idx in enumerate(active_idx):
                cv = _get_ch_vis(c_idx)
                _set_line_xy(lines["step"][pos_i], t_live, s_dat[:, c_idx] if (s_dat is not None and t_live is not None) else None, cv["step"])
                _set_line_xy(lines["enc"][pos_i], t_live, e_dat[:, c_idx] if (e_dat is not None and t_live is not None) else None, cv["enc"])
            limits_changed = _rescale_axes(axes_col, active_idx, force_rescale=force_rescale_now)
            blit_pairs = tuple((axes_col[i], (lines["step"][i], lines["enc"][i])) for i in range(len(axes_col)))

        elif mode == "Mô-men & Trim LQR (N·m)":
            if need_rebuild:
                axes_flat, nr, nc, bottom_start = _make_grid_axes(len(active_idx), True)
                l_tau, l_dhat, l_trim, empty_txts, legs, leg_meta = [], [], [], [], [], []
                for pos_i, j_idx in enumerate(active_idx):
                    ax = axes_flat[pos_i]
                    st["ax_to_chid"][ax] = int(j_idx)
                    lt = ax.plot([], [], color="#0284C7", lw=1.8, antialiased=True, label="τ LQR (N·m)")[0]
                    ld = ax.plot([], [], color="#B45309", lw=1.4, ls="--", antialiased=True, label="d̂ DOB (N·m)")[0]
                    lw_l = ax.plot([], [], color="#15803D", lw=1.25, ls=":", antialiased=True, label="w_trim (°/s)")[0]
                    l_tau.append(lt)
                    l_dhat.append(ld)
                    l_trim.append(lw_l)
                    st["ax_curve_lines"][ax] = (
                        ("plan", "τ LQR", "#0284C7", lt),
                        ("step", "d̂ DOB", "#B45309", ld),
                        ("enc", "w_trim", "#15803D", lw_l),
                    )
                    ax.axhline(0.0, color="#64748B", lw=0.7, ls=":")
                    txt = ax.text(
                        0.5, 0.5, "Chưa có dữ liệu 0xB1 hoặc mô phỏng LQR",
                        ha="center", va="center", transform=ax.transAxes, fontsize=8.0 * fs, color="#64748B",
                    )
                    empty_txts.append(txt)
                    ax.set_title(f"Khớp K{j_idx + 1}", loc="left", pad=4, fontsize=9.0 * fs, fontweight="bold", color="#0F172A")
                    leg_i = _attach_pickable_legend(ax, j_idx, ("plan", "step", "enc"), compact=True, y_anchor=1.01)
                    legs.append(leg_i)
                    leg_meta.append((leg_i, int(j_idx), ("plan", "step", "enc")))
                    if pos_i == 0 or (bottom_start > 0 and pos_i == bottom_start):
                        ax.set_ylabel("N·m / °/s", fontsize=8.6 * fs, fontweight="semibold", color="#334155")
                    if pos_i >= bottom_start:
                        ax.set_xlabel("Thời gian (s)", fontsize=8.6 * fs, fontweight="semibold", color="#334155")
                fig.suptitle("Mô-men điều khiển LQR · Nhiễu DOB d̂ · Bù tốc w_trim", fontsize=11.0 * fs, fontweight="bold", color="#0F172A")
                fig.subplots_adjust(left=0.075, right=0.98, top=0.85, bottom=0.14, wspace=0.24, hspace=0.52)
                st["axes"] = axes_flat
                st["lines"] = {"plan": l_tau, "step": l_dhat, "enc": l_trim, "empty": empty_txts}
                st["legends"] = legs
                st["legend_meta"] = leg_meta

            snap = self._get_lqr_plot_snapshot()
            t_lqr = snap.get("t_s")
            tau_m = snap.get("tau_nm")
            dhat_m = snap.get("d_hat_nm")
            trim_m = snap.get("w_trim_deg_s")
            has_lqr = t_lqr is not None and len(t_lqr) >= 2 and tau_m is not None
            axes_flat = st["axes"]
            lines = st["lines"]
            for pos_i, j_idx in enumerate(active_idx):
                cv = _get_ch_vis(j_idx)
                lines["empty"][pos_i].set_visible(not has_lqr)
                _set_line_xy(lines["plan"][pos_i], t_lqr if has_lqr else None, tau_m[:, j_idx] if has_lqr else None, cv["plan"])
                _set_line_xy(lines["step"][pos_i], t_lqr if has_lqr else None, dhat_m[:, j_idx] if (has_lqr and dhat_m is not None) else None, cv["step"])
                _set_line_xy(lines["enc"][pos_i], t_lqr if has_lqr else None, trim_m[:, j_idx] if (has_lqr and trim_m is not None) else None, cv["enc"])
            limits_changed = _rescale_axes(axes_flat, active_idx, force_rescale=True)
            blit_pairs = ()

        elif mode == "Sai số Encoder & DOB (°)":
            if need_rebuild:
                axes_flat, nr, nc, bottom_start = _make_grid_axes(len(active_idx), True)
                l_ee, l_rms, empty_txts, legs, leg_meta = [], [], [], [], []
                for pos_i, j_idx in enumerate(active_idx):
                    ax = axes_flat[pos_i]
                    st["ax_to_chid"][ax] = int(j_idx)
                    lee = ax.plot([], [], color="#DC2626", lw=1.65, antialiased=True, label="Sai số Enc (°)")[0]
                    lrm = ax.plot([], [], color="#0F766E", lw=1.35, ls="--", antialiased=True, label="Rung RMS (°)")[0]
                    l_ee.append(lee)
                    l_rms.append(lrm)
                    st["ax_curve_lines"][ax] = (
                        ("step", "Sai số Enc (°)", "#DC2626", lee),
                        ("enc", "Rung RMS (°)", "#0F766E", lrm),
                    )
                    ax.axhline(0.0, color="#64748B", lw=0.7, ls=":")
                    txt = ax.text(
                        0.5, 0.5, "Chưa có mẫu Encoder / 0xB1",
                        ha="center", va="center", transform=ax.transAxes, fontsize=8.0 * fs, color="#64748B",
                    )
                    empty_txts.append(txt)
                    ax.set_title(f"Khớp K{j_idx + 1}", loc="left", pad=4, fontsize=9.0 * fs, fontweight="bold", color="#0F172A")
                    leg_i = _attach_pickable_legend(ax, j_idx, ("step", "enc"), compact=True, y_anchor=1.01)
                    legs.append(leg_i)
                    leg_meta.append((leg_i, int(j_idx), ("step", "enc")))
                    if pos_i == 0 or (bottom_start > 0 and pos_i == bottom_start):
                        ax.set_ylabel("Độ (°)", fontsize=8.6 * fs, fontweight="semibold", color="#334155")
                    if pos_i >= bottom_start:
                        ax.set_xlabel("Thời gian (s)", fontsize=8.6 * fs, fontweight="semibold", color="#334155")
                fig.suptitle("Sai số Encoder (q_ref − q_hat) & Rung RMS theo 6 khớp (°)", fontsize=11.0 * fs, fontweight="bold", color="#0F172A")
                fig.subplots_adjust(left=0.075, right=0.98, top=0.85, bottom=0.14, wspace=0.24, hspace=0.52)
                st["axes"] = axes_flat
                st["lines"] = {"step": l_ee, "enc": l_rms, "empty": empty_txts}
                st["legends"] = legs
                st["legend_meta"] = leg_meta

            snap = self._get_lqr_plot_snapshot()
            t_ee = snap.get("t_s")
            ee_m = snap.get("enc_err_deg")
            vr_m = snap.get("vib_rms_deg")
            if (t_ee is None or len(t_ee) < 2) and q_step is not None and q_enc is not None and t_live is not None and len(t_live) >= 2:
                t_ee = t_live
                ee_m = q_step - q_enc
                vr_m = None
            has_ee = t_ee is not None and len(t_ee) >= 2 and ee_m is not None
            axes_flat = st["axes"]
            lines = st["lines"]
            for pos_i, j_idx in enumerate(active_idx):
                cv = _get_ch_vis(j_idx)
                lines["empty"][pos_i].set_visible(not has_ee)
                _set_line_xy(lines["step"][pos_i], t_ee if has_ee else None, ee_m[:, j_idx] if has_ee else None, cv["step"])
                _set_line_xy(lines["enc"][pos_i], t_ee if (has_ee and vr_m is not None) else None, vr_m[:, j_idx] if (has_ee and vr_m is not None) else None, cv["enc"])
            limits_changed = _rescale_axes(axes_flat, active_idx, force_rescale=True)
            blit_pairs = ()

        elif mode == "Phổ Dao động FFT (Hz)":
            if need_rebuild:
                axes_flat, nr, nc, bottom_start = _make_grid_axes(len(active_idx), True)
                l_fft, empty_txts, legs, leg_meta = [], [], [], []
                vp_cfg = self.get_vib_config_params()
                fn1_m = float(vp_cfg["fn1_hz"])
                fn2_m = float(vp_cfg["fn2_hz"])
                for pos_i, j_idx in enumerate(active_idx):
                    ax = axes_flat[pos_i]
                    st["ax_to_chid"][ax] = int(j_idx)
                    lf = ax.plot([], [], color="#0369A1", lw=1.6, antialiased=True, label="Biên độ FFT (°)")[0]
                    l_fft.append(lf)
                    st["ax_curve_lines"][ax] = (("plan", "FFT (°)", "#0369A1", lf),)
                    ax.axvline(fn1_m, color="#B45309", lw=1.0, ls="--", alpha=0.85)
                    ax.axvline(fn2_m, color="#DC2626", lw=1.0, ls=":", alpha=0.85)
                    ax.axvline(16.60, color="#0F766E", lw=0.9, ls="-.", alpha=0.70)
                    txt = ax.text(
                        0.5, 0.5, "Cần >= 16 mẫu Step-vs-Encoder hoặc mô phỏng LQR",
                        ha="center", va="center", transform=ax.transAxes, fontsize=7.8 * fs, color="#64748B",
                    )
                    empty_txts.append(txt)
                    ax.set_title(f"Phổ K{j_idx + 1}", loc="left", pad=4, fontsize=9.0 * fs, fontweight="bold", color="#0F172A")
                    leg_i = _attach_pickable_legend(ax, j_idx, ("plan",), compact=True, y_anchor=1.01)
                    legs.append(leg_i)
                    leg_meta.append((leg_i, int(j_idx), ("plan",)))
                    if pos_i == 0 or (bottom_start > 0 and pos_i == bottom_start):
                        ax.set_ylabel("Biên độ (°)", fontsize=8.6 * fs, fontweight="semibold", color="#334155")
                    if pos_i >= bottom_start:
                        ax.set_xlabel("Tần số (Hz)", fontsize=8.6 * fs, fontweight="semibold", color="#334155")
                fig.suptitle(
                    f"Phổ Dao động FFT (Step − Encoder) · Đánh dấu fn1={fn1_m:.2f} Hz, fn2={fn2_m:.2f} Hz, J3=16.60 Hz",
                    fontsize=10.6 * fs, fontweight="bold", color="#0F172A",
                )
                fig.subplots_adjust(left=0.075, right=0.98, top=0.85, bottom=0.14, wspace=0.24, hspace=0.52)
                st["axes"] = axes_flat
                st["lines"] = {"plan": l_fft, "empty": empty_txts}
                st["legends"] = legs
                st["legend_meta"] = leg_meta

            fft_res = self._get_live_or_sim_fft()
            freqs = fft_res.get("freqs_hz") if isinstance(fft_res, dict) else None
            amp_m = fft_res.get("amp_deg") if isinstance(fft_res, dict) else None
            pks = fft_res.get("peak_freq_hz") if isinstance(fft_res, dict) else None
            rmss = fft_res.get("vib_rms_deg") if isinstance(fft_res, dict) else None
            has_fft = freqs is not None and amp_m is not None and len(freqs) >= 2
            axes_flat = st["axes"]
            lines = st["lines"]
            for pos_i, j_idx in enumerate(active_idx):
                cv = _get_ch_vis(j_idx)
                lines["empty"][pos_i].set_visible(not has_fft)
                if has_fft and cv["plan"]:
                    amp_j = amp_m[j_idx] if amp_m.shape[0] == 6 else amp_m[:, j_idx]
                    lines["plan"][pos_i].set_visible(True)
                    lines["plan"][pos_i].set_data(freqs, amp_j)
                    pk_j = float(pks[j_idx]) if pks is not None and len(pks) > j_idx else 0.0
                    rm_j = float(rmss[j_idx]) if rmss is not None and len(rmss) > j_idx else 0.0
                    axes_flat[pos_i].set_title(
                        f"K{j_idx + 1} · Peak {pk_j:.2f} Hz | RMS {rm_j:.3f}°",
                        loc="left", pad=4, fontsize=8.6 * fs, fontweight="bold", color="#0F172A",
                    )
                else:
                    lines["plan"][pos_i].set_data([], [])
                    lines["plan"][pos_i].set_visible(False)
            limits_changed = _rescale_axes(axes_flat, active_idx, force_rescale=True)
            blit_pairs = ()

        elif mode == "Quỹ đạo 3D":
            if need_rebuild:
                ax = fig.add_subplot(111, projection="3d")
                ax.set_facecolor("#FFFFFF")
                st["ax_to_chid"][ax] = 0
                lp = ax.plot([], [], [], color="#0284C7", lw=1.85, antialiased=True, label="Lý thuyết")[0]
                ls = ax.plot([], [], [], color="#059669", lw=1.65, ls="--", antialiased=True, label="STEP")[0]
                le = ax.plot([], [], [], color="#EA580C", lw=1.65, ls=":", antialiased=True, label="ENC")[0]
                st["ax_curve_lines"][ax] = (
                    ("plan", "Lý thuyết", "#0284C7", lp),
                    ("step", "STEP", "#059669", ls),
                    ("enc", "ENC", "#EA580C", le),
                )
                ax.set_xlabel("X (mm)", fontsize=8.8 * fs, fontweight="semibold", color="#334155")
                ax.set_ylabel("Y (mm)", fontsize=8.8 * fs, fontweight="semibold", color="#334155")
                ax.set_zlabel("Z (mm)", fontsize=8.8 * fs, fontweight="semibold", color="#334155")
                ax.tick_params(labelsize=8.2 * fs, colors="#475569")
                ax.set_title("Quỹ đạo đầu bút TCP trong không gian 3D", fontsize=11.5 * fs, fontweight="bold", color="#0F172A")
                leg3d = _attach_pickable_legend(ax, 0, ("plan", "step", "enc"), is_3d_ax=True)
                st["axes"] = [ax]
                st["lines"] = {"plan": lp, "step": ls, "enc": le}
                st["legends"] = [leg3d]
                st["legend_meta"] = [(leg3d, 0, ("plan", "step", "enc"))]

            ax = st["axes"][0]
            lines = st["lines"]
            cv3d = _get_ch_vis(0)

            def _set_3d(line_obj, mat_xyz, visible: bool):
                if line_obj is None:
                    return
                line_obj.set_visible(bool(visible))
                if not visible or mat_xyz is None or len(mat_xyz) == 0:
                    line_obj.set_data_3d([], [], [])
                    return
                if len(mat_xyz) > max_pts_draw:
                    step_k = max(1, len(mat_xyz) // max_pts_draw)
                    m_sub = mat_xyz[::step_k]
                else:
                    m_sub = mat_xyz
                line_obj.set_data_3d(m_sub[:, 0], m_sub[:, 1], m_sub[:, 2])

            if plan_changed:
                _set_3d(lines["plan"], xyz_plan, cv3d["plan"])
            _set_3d(lines["step"], xyz_step, cv3d["step"])
            _set_3d(lines["enc"], xyz_enc, cv3d["enc"])
            if (mode, 0) not in user_zoomed:
                pts_3d_all = [
                    m
                    for m in (
                        xyz_plan if cv3d["plan"] else None,
                        xyz_step if cv3d["step"] else None,
                        xyz_enc if cv3d["enc"] else None,
                    )
                    if m is not None and len(m) > 0
                ]
                if pts_3d_all:
                    cat = np.vstack(pts_3d_all)
                    fin_rows = np.all(np.isfinite(cat), axis=1)
                    if np.any(fin_rows):
                        cat_f = cat[fin_rows]
                        mn = np.nanmin(cat_f, axis=0)
                        mx = np.nanmax(cat_f, axis=0)
                        pad = np.maximum((mx - mn) * 0.05, 1.0)
                        ax.set_xlim(float(mn[0] - pad[0]), float(mx[0] + pad[0]))
                        ax.set_ylim(float(mn[1] - pad[1]), float(mx[1] + pad[1]))
                        ax.set_zlim(float(mn[2] - pad[2]), float(mx[2] + pad[2]))
            blit_pairs = ()

        # Tái dựng Pinned Data Tips (animated=False -> xuất đủ 100% khi savefig, sống sót qua reflow/đổi mode)
        for p_art in st.get("pinned_artists") or ():
            try:
                p_art.remove()
            except Exception:
                pass
        st["pinned_artists"] = []
        if mode != "Quỹ đạo 3D" and st.get("pinned_records"):
            chid_to_ax = {int(cid): ax_o for ax_o, cid in st.get("ax_to_chid", {}).items()}
            unit_m = st["unit_for_mode"](mode)
            prev_by_ch = {}
            pin_count_by_ch = {}
            for rec in st["pinned_records"]:
                if rec["mode"] != mode:
                    continue
                ch_k = int(rec["ch_id"])
                ax_p = chid_to_ax.get(ch_k)
                if ax_p is None:
                    continue
                pin_seq = pin_count_by_ch.get(ch_k, 0) + 1
                pin_count_by_ch[ch_k] = pin_seq
                t_p, y_p, col_p = float(rec["t"]), float(rec["y"]), rec["color"]
                dot_p = ax_p.plot(
                    [t_p],
                    [y_p],
                    marker="o",
                    ms=6.5,
                    mec="#FFFFFF",
                    mew=1.5,
                    mfc=col_p,
                    ls="none",
                    animated=False,
                    zorder=8,
                )[0]
                lbl_lines = [f"#{pin_seq} {rec['label']}", f"t={t_p:.3f}s  y={y_p:.3f}{unit_m}"]
                prev_r = prev_by_ch.get(ch_k)
                if prev_r is not None:
                    dt_p = t_p - float(prev_r["t"])
                    dy_p = y_p - float(prev_r["y"])
                    rate_u = st["rate_unit"](unit_m)
                    slope_s = f" | {dy_p / dt_p:+.2f}{rate_u}" if abs(dt_p) > 1e-9 else ""
                    lbl_lines.append(f"dt={dt_p:+.3f}s dy={dy_p:+.3f}{unit_m}{slope_s}")
                prev_by_ch[ch_k] = rec
                x0_p, x1_p = ax_p.get_xlim()
                y0_p, y1_p = ax_p.get_ylim()
                dx_p = x1_p - x0_p
                dy_p = y1_p - y0_p
                rx_p = (t_p - x0_p) / dx_p if abs(dx_p) > 1e-12 else 0.5
                ry_p = (y_p - y0_p) / dy_p if abs(dy_p) > 1e-12 else 0.5
                # Kẹp tọa độ đặt hộp NẰM TRỌN TRONG ax theo axes fraction [0.04, 0.96] -> 0% thò sang ô khác!
                fx = rx_p > 0.50
                go_down = (ry_p > 0.58) if (pin_seq % 2 == 1) else (ry_p > 0.36)
                tx_f = max(0.04, min(0.96, (rx_p - 0.05) if fx else (rx_p + 0.05)))
                ty_f = max(0.06, min(0.94, (ry_p - 0.10) if go_down else (ry_p + 0.10)))
                if pin_seq % 2 == 0:
                    ty_f = max(0.06, min(0.94, ty_f - (0.06 if go_down else -0.06)))
                tip_p = ax_p.annotate(
                    "\n".join(lbl_lines),
                    xy=(t_p, y_p),
                    xycoords="data",
                    xytext=(tx_f, ty_f),
                    textcoords="axes fraction",
                    ha="right" if fx else "left",
                    va="top" if go_down else "bottom",
                    fontsize=7.5 * fs,
                    color="#0F172A",
                    family="Segoe UI",
                    bbox=dict(boxstyle="round,pad=0.26", fc="#FFFBEB", ec=col_p, lw=1.05, alpha=0.95),
                    arrowprops=dict(arrowstyle="-", color=col_p, lw=0.8, alpha=0.7),
                    animated=False,
                    zorder=8,
                )
                st["pinned_artists"].extend((dot_p, tip_p))
        elif mode == "Quỹ đạo 3D" and st.get("pinned_records") and st.get("axes"):
            ax_3d = st["axes"][0]
            prev_3d = None
            pin_seq_3d = 0
            for rec in st["pinned_records"]:
                if rec["mode"] != "Quỹ đạo 3D":
                    continue
                pin_seq_3d += 1
                xp = float(rec.get("x", rec["t"]))
                yp = float(rec["y"])
                zp = float(rec.get("z", 0.0))
                col_p = rec["color"]
                dot_p = ax_3d.plot(
                    [xp],
                    [yp],
                    [zp],
                    marker="o",
                    ms=6.5,
                    mec="#FFFFFF",
                    mew=1.5,
                    mfc=col_p,
                    ls="none",
                    zorder=8,
                )[0]
                lbl_lines = [f"#{pin_seq_3d} {rec['label']}", f"({xp:.2f}, {yp:.2f}, {zp:.2f}) mm"]
                if prev_3d is not None:
                    dx_p = xp - float(prev_3d.get("x", prev_3d["t"]))
                    dy_p = yp - float(prev_3d["y"])
                    dz_p = zp - float(prev_3d.get("z", 0.0))
                    dl_p = math.sqrt(dx_p * dx_p + dy_p * dy_p + dz_p * dz_p)
                    lbl_lines.append(f"dL={dl_p:.2f} mm")
                prev_3d = rec
                tip_p = ax_3d.text(
                    xp,
                    yp,
                    zp,
                    "\n".join(lbl_lines),
                    fontsize=7.8,
                    color="#0F172A",
                    family="Segoe UI",
                    bbox=dict(boxstyle="round,pad=0.30", fc="#FFFBEB", ec=col_p, lw=1.15, alpha=0.95),
                    zorder=9,
                )
                st["pinned_artists"].extend((dot_p, tip_p))

        for leg_obj, ch_i_m, s_keys_m in st.get("legend_meta", ()):
            _sync_legend_items(leg_obj, ch_i_m, s_keys_m)

        st["plan_applied_key"] = plan_applied_key
        st["last_vis_key"] = vis_key
        st["blit_live_pairs"] = blit_pairs
        n_p = len(pts) if pts else 0
        n_l = len(hist)
        n_pins = len(st.get("pinned_records") or ())
        st["status_var"].set(f"QĐ: {n_p} | Live: {n_l} | Ghim: {n_pins}")

        can_fast_blit = (
            mode != "Quỹ đạo 3D"
            and not need_rebuild
            and not plan_changed
            and not vis_changed
            and not limits_changed
            and bool(blit_pairs)
            and bool(st.get("blit_ready"))
        )
        if can_fast_blit and st["blit_live"]():
            st["blit_pending"] = True
        else:
            st["blit_ready"] = False
            st["blit_pending"] = False
            canvas.draw_idle()
        st["last_draw_ms"] = (time.perf_counter() - t_draw_start) * 1000.0

    # ------------------------------------------------------------------
    # An toàn Dừng khẩn / Dừng mềm, Mở rộng Log, Ghép chữ nhanh, LQR Encoder (0x30/0x31/0xB1) & Chống rung PA7 (0x32/0x33/0xB3)
    # ------------------------------------------------------------------
    def _ensure_lqr_vib_ring(self):
        if self._lqr_vib_ring is None:
            try:
                from modules import plot_data as _pd
                ring_cls = getattr(_pd, "LqrVibTelemetryRing", None)
                if callable(ring_cls):
                    self._lqr_vib_ring = ring_cls(capacity=8192, step_enc_capacity=2048)
            except Exception:
                self._lqr_vib_ring = None
        return self._lqr_vib_ring

    def _ensure_vib_monitor(self):
        if self._vib_monitor is None:
            try:
                from modules import vibration_shaper as _vs
                mon_cls = getattr(_vs, "RealtimeVibrationMonitor", None)
                if callable(mon_cls):
                    self._vib_monitor = mon_cls(maxlen=512)
            except Exception:
                self._vib_monitor = None
        return self._vib_monitor

    def emergency_stop(self) -> bool:
        """STOP KHẨN (IEC 60204-1 Cat-0): cắt xung ngay lập tức, khóa phanh PB14, tắt ON/ENA."""
        self.link.cancel_stream()
        self.running = False
        self.paused = False
        self.pausing = False
        self._active_motion_mode = "idle"
        if self._is_link_open():
            try:
                self._send_packet(STOP, b"")
            except Exception:
                pass
            try:
                self._send_packet(BRAKE, struct.pack("<B", 0))
            except Exception:
                pass
        self.brake_released = False
        self.on = False
        self._sync_control_buttons_ui()
        self._log("STOP KHẨN: Đã gửi lệnh dừng khẩn cấp & khóa phanh cơ khí PB14!", "AN TOÀN")
        return True

    def pause_or_cancel_motion(self) -> bool:
        """DỪNG LỆNH mềm (Cat-1/2): tạm dừng chuyển động đang chạy hoặc xóa hàng đợi, giữ nguyên PHANH/ON."""
        if self._is_link_open() and (self.running or self.firmware_moving) and not self.paused and not self.pausing:
            return self.pause_motion()
        self.link.cancel_stream()
        self.running = False
        self.paused = False
        self.pausing = False
        self._active_motion_mode = "idle"
        if self._is_link_open():
            try:
                self._send_packet(CLEAR_HELD, b"")
            except Exception:
                pass
        self._sync_control_buttons_ui()
        self._log("DỪNG LỆNH mềm: Đã dừng luồng lệnh, giữ nguyên trạng thái ON & PHANH", "ĐIỀU KHIỂN")
        return True

    def _toggle_expand_log(self) -> None:
        self._log_expanded = not bool(self._log_expanded)
        try:
            self.txt_log.configure(height=9 if self._log_expanded else 3)
            if hasattr(self, "btn_expand_log"):
                self.btn_expand_log.configure(text="▼ THU GỌN" if self._log_expanded else "▲ MỞ RỘNG")
        except Exception:
            pass

    def _check_lqr_weights_badge(self) -> None:
        try:
            from modules import lqr_encoder_ctrl as _lqr
            res = _lqr.verify_weights_sync()
            if res.get("ok"):
                self.lqr_weights_status_var.set("Trọng số .npz: OK (V6 V73)")
            else:
                self.lqr_weights_status_var.set("Trọng số .npz: Thiếu tệp")
        except Exception:
            self.lqr_weights_status_var.set("Trọng số .npz: Dự phòng")

    # --- Ghép chữ nhanh tiếng Việt từ tool_ghep_ki_tu\new & chọn file du_lieu_test ---
    def _du_lieu_test_dir(self) -> str:
        return os.path.join(_THIS_DIR, "du_lieu_test")

    def _list_du_lieu_test_files(self) -> tuple[str, ...]:
        d = self._du_lieu_test_dir()
        if not os.path.isdir(d):
            return ()
        try:
            items = sorted(
                fn for fn in os.listdir(d)
                if fn.lower().endswith(".xlsx") and not fn.startswith("~$")
            )
            return tuple(items)
        except OSError:
            return ()

    def refresh_test_samples_list(self) -> tuple[str, ...]:
        items = self._list_du_lieu_test_files()
        cmb = getattr(self, "cmb_test_samples", None)
        if cmb is not None:
            cmb.configure(values=items)
        if items and self.test_sample_file_var.get() not in items:
            self.test_sample_file_var.set(items[0])
        elif not items:
            self.test_sample_file_var.set("")
        return items

    def load_selected_test_sample(self) -> bool:
        fname = str(self.test_sample_file_var.get() or "").strip()
        if not fname:
            return False
        full_path = os.path.join(self._du_lieu_test_dir(), fname)
        if not os.path.isfile(full_path):
            self._log(f"Không tìm thấy tệp mẫu: {full_path}", "QUỸ ĐẠO")
            return False
        try:
            self.raw_d2 = self._load_raw_d2_file(full_path)
            self.excel_path = full_path
            self.checked_points = None
            self.points = None
            self.segments = None
            self.pvt_segments = None
            n_rows = len(self.raw_d2.get("P", ())) if isinstance(self.raw_d2, dict) else 0
            self._log(f"Đã nạp tệp mẫu du_lieu_test/{fname} ({n_rows} điểm D2)", "QUỸ ĐẠO")
            self._refresh_analysis_summary_kpis()
            return True
        except Exception as exc:
            self._log(f"LỖI nạp {fname}: {exc}", "QUỸ ĐẠO")
            return False

    def compose_quick_vietnamese_text(self, text: str | None = None) -> bool:
        raw_txt = str(self.quick_compose_text_var.get() if text is None else text).strip()
        if not raw_txt:
            self._log("Hãy nhập chuỗi ký tự tiếng Việt cần ghép (vd: VIỆT NAM)", "GHÉP CHỮ")
            return False
        try:
            from modules import trajectory as _tr
            raw_d2 = _tr.compose_vietnamese_text_trajectory(raw_txt, letter_dir=_hmi.DEFAULT_LETTER_DIR)
            self.raw_d2 = raw_d2
            self.excel_path = f"<Ghép chữ: {raw_txt}>"
            self.checked_points = None
            self.points = None
            self.segments = None
            self.pvt_segments = None
            n_pts = len(raw_d2["P"])
            miss = raw_d2.get("missing_chars") or []
            miss_note = f" (bỏ qua ký tự chưa có mẫu: {','.join(miss)})" if miss else ""
            self._log(f"ĐÃ GHÉP CHỮ '{raw_txt}': {n_pts} điểm D2 từ tool_ghep_ki_tu\\new{miss_note}", "GHÉP CHỮ")
            self.check_trajectory()
            self._refresh_analysis_summary_kpis()
            return True
        except Exception as exc:
            self._log(f"LỖI GHÉP CHỮ '{raw_txt}': {exc}", "GHÉP CHỮ")
            return False

    # --- Deep-LQR V6 + LQI Encoder (0x30 / 0x31 / 0xB1) ---
    def _parse_float_safe(self, raw_val, default: float, lo: float, hi: float) -> float:
        try:
            v = float(str(raw_val).strip().replace(",", "."))
            if not math.isfinite(v):
                return default
            return max(lo, min(hi, v))
        except Exception:
            return default

    def get_lqr_config_params(self) -> dict:
        mode_str = str(self.lqr_mode_label_var.get() or "4:")
        try:
            mode = int(mode_str.split(":", 1)[0].strip())
        except Exception:
            mode = 4
        mode = max(0, min(4, mode))
        bit_map = (
            ("mlp", 0x01),
            ("torsion", 0x02),
            ("backlash", 0x04),
            ("preview", 0x08),
            ("enc_fb", 0x10),
            ("notch", 0x20),
            ("zvd", 0x40),
            ("res_guard", 0x80),
        )
        flags = 0
        for fk, bit in bit_map:
            var_f = self.lqr_flag_vars.get(fk)
            if var_f is not None and bool(var_f.get()):
                flags |= bit
        gain_scale = self._parse_float_safe(self.lqr_gain_scale_var.get(), 1.0, 0.05, 4.0)
        kp_milli = tuple(
            int(round(self._parse_float_safe(self.lqr_kp_vars[i].get(), 1.0, 0.0, 4.0) * 1000.0))
            for i in range(6)
        )
        return {
            "mode": mode,
            "flags": flags,
            "gain_scale": gain_scale,
            "axis_kp_milli": kp_milli,
        }

    def on_lqr_ui_changed(self) -> None:
        cfg = self.get_lqr_config_params()
        mode_names = {0: "Tắt", 1: "No-Enc", 2: "PC Precomp", 3: "LQR+Enc", 4: "LQR+Enc+PA7"}
        self.hdr_lqr_pill_var.set(f"LQR: M{cfg['mode']} ({mode_names.get(cfg['mode'], '?')})")
        self._refresh_analysis_summary_kpis()

    def reset_lqr_defaults(self) -> None:
        self.lqr_mode_label_var.set(_hmi.LQR_MODE_CHOICES[4])
        self.lqr_gain_scale_var.set("1.00")
        for v in self.lqr_flag_vars.values():
            v.set(True)
        for kv in self.lqr_kp_vars:
            kv.set("1.00")
        self.on_lqr_ui_changed()
        self._log("Đã đặt lại cấu hình mặc định Deep-LQR V6 Mode 4 (0xFF, Gain 1.00)", "LQR")

    def _pack_lqr_config_safe(self, mode: int, flags: int, gain_scale: float, axis_kp_milli: tuple[int, ...]) -> bytes:
        fn = getattr(_proto, "lqr_config_payload", None)
        if callable(fn):
            try:
                return fn(mode=mode, flags=flags, gain_scale=gain_scale, axis_kp_milli=axis_kp_milli)
            except Exception:
                pass
        try:
            from modules import lqr_encoder_ctrl as _lqr
            return _lqr.pack_lqr_config_payload(mode=mode, flags=flags, gain_scale=gain_scale, axis_kp_milli=axis_kp_milli)
        except Exception:
            return struct.pack("<BBf6H", int(mode) & 0xFF, int(flags) & 0xFF, float(gain_scale), *(int(x) & 0xFFFF for x in axis_kp_milli))

    def _parse_lqr_diag_safe(self, payload: bytes) -> dict | None:
        fn = getattr(_proto, "parse_lqr_diag", None)
        if callable(fn):
            try:
                return fn(payload)
            except Exception:
                pass
        try:
            from modules import lqr_encoder_ctrl as _lqr
            return _lqr.parse_lqr_diag_payload(payload)
        except Exception:
            if len(payload) < 128:
                return None
            u = struct.unpack("<BBHI6f6f6f6f6f", payload[:128])
            return {
                "mode": u[0],
                "flags": u[1],
                "wcet_us": u[2],
                "tick_count": u[3],
                "tau_nm": u[4:10],
                "d_hat_nm": u[10:16],
                "enc_err_deg": u[16:22],
                "w_trim_deg_s": u[22:28],
                "vib_rms_deg": u[28:34],
            }

    def send_lqr_config(self) -> bool:
        cfg = self.get_lqr_config_params()
        self.on_lqr_ui_changed()
        payload = self._pack_lqr_config_safe(cfg["mode"], cfg["flags"], cfg["gain_scale"], cfg["axis_kp_milli"])
        if not self._is_link_open():
            self._log(
                f"Chưa kết nối COM — đã lưu cấu hình LQR cục bộ (Mode {cfg['mode']}, flags=0x{cfg['flags']:02X}, gain={cfg['gain_scale']:.2f})",
                "LQR",
            )
            return False
        seq = self._send_packet(CMD_LQR_CONFIG, payload)
        if seq is None:
            return False
        self._lqr_cfg_pending_seq = int(seq)
        self._log(
            f"Đã gửi CMD_LQR_CONFIG (0x30 seq {seq}): Mode={cfg['mode']}, flags=0x{cfg['flags']:02X}, gain={cfg['gain_scale']:.2f}",
            "LQR",
        )
        return True

    def request_lqr_diag(self, *, silent: bool = False) -> bool:
        if not self._is_link_open():
            if not silent:
                self._log("Chưa kết nối COM: không thể đọc gói chẩn đoán LQR (0x31)", "LQR")
            return False
        seq = self._send_packet(CMD_LQR_DIAG, b"")
        if seq is not None and not silent:
            self._log(f"Đã gửi yêu cầu chẩn đoán LQR (0x31 seq {seq})", "LQR")
        return seq is not None

    def _apply_lqr_diag_dict(self, d: dict, stamp: float) -> None:
        self._last_lqr_diag = dict(d)
        mode = int(d.get("mode", d.get("lqr_mode", 0)))
        flags = int(d.get("flags", d.get("comp_flags", 0)))
        wcet = int(d.get("wcet_us", 0))
        ticks = int(d.get("tick_count", 0))
        tau = tuple(float(x) for x in d.get("tau_nm", (0.0,) * 6))
        dhat = tuple(float(x) for x in d.get("d_hat_nm", (0.0,) * 6))
        e_enc = tuple(float(x) for x in d.get("enc_err_deg", (0.0,) * 6))
        wtrim = tuple(float(x) for x in d.get("w_trim_deg_s", (0.0,) * 6))
        vrms = tuple(float(x) for x in d.get("vib_rms_deg", (0.0,) * 6))

        self.lqr_diag_mode_var.set(f"MCU Mode: {mode} (0x{flags:02X})")
        self.lqr_diag_wcet_var.set(f"WCET: {wcet} / 1000 µs ({wcet * 0.1:.1f}%)")
        self.lqr_diag_ticks_var.set(f"Ticks 1 kHz: {ticks}")
        self.hdr_wcet_pill_var.set(f"WCET: {wcet} µs")
        rms_all = math.sqrt(sum(v * v for v in e_enc) / 6.0)
        self.lqr_enc_rms_var.set(f"RMSE Enc: {rms_all:.3f}°")

        wcet_bg = _hmi.ISA_READY_BG if wcet <= 450 else (_hmi.ISA_WARN_BG if wcet <= 750 else _hmi.ISA_ALARM_SOFT)
        wcet_fg = _hmi.ISA_READY_GREEN if wcet <= 450 else (_hmi.ISA_WARN_AMBER if wcet <= 750 else _hmi.ISA_ALARM_RED)
        if hasattr(self, "lbl_lqr_wcet"):
            self.lbl_lqr_wcet.configure(bg=wcet_bg, fg=wcet_fg)
        if hasattr(self, "lbl_hdr_wcet_pill"):
            self.lbl_hdr_wcet_pill.configure(bg=wcet_bg, fg=wcet_fg)

        for j in range(6):
            self.lqr_diag_vars["tau"][j].set(f"{tau[j]:+.2f}")
            self.lqr_diag_vars["d_hat"][j].set(f"{dhat[j]:+.2f}")
            self.lqr_diag_vars["enc_err"][j].set(f"{e_enc[j]:+.3f}")
            self.lqr_diag_vars["w_trim"][j].set(f"{wtrim[j]:+.2f}")
            self.lqr_diag_vars["vib_rms"][j].set(f"{vrms[j]:.3f}")
            ae = abs(e_enc[j])
            ebg = _hmi.ISA_READY_BG if ae <= 0.35 else (_hmi.ISA_WARN_BG if ae <= 1.0 else _hmi.ISA_ALARM_SOFT)
            efg = _hmi.ISA_READY_GREEN if ae <= 0.35 else (_hmi.ISA_WARN_AMBER if ae <= 1.0 else _hmi.ISA_ALARM_RED)
            cells_e = getattr(self, "lqr_diag_cells", {}).get("enc_err")
            if cells_e and j < len(cells_e):
                cells_e[j].configure(bg=ebg, fg=efg)

        try:
            ring = self._ensure_lqr_vib_ring()
            if ring is not None:
                ring.push_lqr_diag(float(stamp), tau, dhat, e_enc, wtrim, vrms, float(wcet))
        except Exception:
            pass
        self._refresh_analysis_summary_kpis()

    # --- Chống rung PA7, Input Shaper, Biquad Notch & Campbell Resonance (0x32 / 0x33 / 0xB3) ---
    def get_vib_config_params(self) -> dict:
        m_str = str(self.vib_mode_label_var.get() or "3:")
        try:
            shaper_mode = int(m_str.split(":", 1)[0].strip())
        except Exception:
            shaper_mode = 3
        shaper_mode = max(0, min(5, shaper_mode))
        flags = 0
        for fk, bit in (("notch", 0x01), ("shaper", 0x02), ("res_guard", 0x04), ("adaptive", 0x08)):
            vf = self.vib_flag_vars.get(fk)
            if vf is not None and bool(vf.get()):
                flags |= bit
        fn1 = self._parse_float_safe(self.vib_fn1_var.get(), _hmi.PA7_FN1_HZ, 1.5, 250.0)
        z1 = self._parse_float_safe(self.vib_zeta1_var.get(), _hmi.PA7_ZETA1, 0.0, 0.85)
        fn2 = self._parse_float_safe(self.vib_fn2_var.get(), _hmi.PA7_FN2_HZ, 1.5, 250.0)
        z2 = self._parse_float_safe(self.vib_zeta2_var.get(), _hmi.PA7_ZETA2, 0.0, 0.85)
        notch_q = self._parse_float_safe(self.vib_notch_q_var.get(), _hmi.PA7_NOTCH_Q, 1.0, 20.0)
        reserved = int(round(notch_q * 100.0)) if (flags & 0x01) else 0
        return {
            "shaper_mode": shaper_mode,
            "flags": flags,
            "reserved": reserved,
            "fn1_hz": fn1,
            "zeta1": z1,
            "fn2_hz": fn2,
            "zeta2": z2,
            "notch_q": notch_q,
        }

    def on_vib_ui_changed(self) -> None:
        vp = self.get_vib_config_params()
        mode_map = {
            0: "Tắt",
            1: "ZV (2 xung)",
            2: "ZVD (16.6 Hz)" if abs(vp["fn1_hz"] - 16.6) < 0.05 else "ZVD (12.25 Hz)",
            3: "EI 5% (PA7 chuẩn)",
            4: "2-Mode ZVD (12.25/14.54)",
            5: "Biquad Notch",
        }
        self.use_zvd_var.set(vp["shaper_mode"] != 0)
        self.shaper_mode_var.set(mode_map.get(vp["shaper_mode"], "EI 5% (PA7 chuẩn)"))
        short_m = {0: "Tắt", 1: "ZV", 2: "ZVD", 3: "EI 5%", 4: "2-Mode", 5: "Notch"}.get(vp["shaper_mode"], "PA7")
        self.hdr_vib_pill_var.set(f"PA7: {short_m} · {vp['fn1_hz']:.2f}/{vp['fn2_hz']:.2f} Hz")
        self._refresh_analysis_summary_kpis()

    def apply_vibration_preset(
        self,
        name: str,
        shaper_mode: int,
        flags: int,
        fn1_hz: float,
        zeta1: float,
        fn2_hz: float,
        zeta2: float,
        notch_q: float,
    ) -> None:
        idx_m = max(0, min(len(_hmi.VIB_MODE_CHOICES) - 1, int(shaper_mode)))
        self.vib_mode_label_var.set(_hmi.VIB_MODE_CHOICES[idx_m])
        self.vib_flag_vars["notch"].set(bool(flags & 0x01))
        self.vib_flag_vars["shaper"].set(bool(flags & 0x02))
        self.vib_flag_vars["res_guard"].set(bool(flags & 0x04))
        self.vib_flag_vars["adaptive"].set(bool(flags & 0x08))
        self.vib_fn1_var.set(f"{float(fn1_hz):.3f}")
        self.vib_zeta1_var.set(f"{float(zeta1):.3f}")
        self.vib_fn2_var.set(f"{float(fn2_hz):.3f}")
        self.vib_zeta2_var.set(f"{float(zeta2):.3f}")
        self.vib_notch_q_var.set(f"{float(notch_q):.1f}")
        self.on_vib_ui_changed()
        self._log(f"Đã áp dụng preset chống rung '{name}' (fn1={fn1_hz:.3f} Hz, fn2={fn2_hz:.3f} Hz, Q={notch_q:.1f})", "CHỐNG RUNG")
        if self._is_link_open():
            self.send_vib_config()

    def _pack_vib_config_safe(
        self, shaper_mode: int, flags: int, reserved: int, fn1_hz: float, zeta1: float, fn2_hz: float, zeta2: float
    ) -> bytes:
        fn = getattr(_proto, "vib_config_payload", None)
        if callable(fn):
            try:
                return fn(
                    shaper_mode=shaper_mode,
                    flags=flags,
                    reserved=reserved,
                    fn1_hz=fn1_hz,
                    zeta1=zeta1,
                    fn2_hz=fn2_hz,
                    zeta2=zeta2,
                )
            except Exception:
                pass
        try:
            from modules import vibration_shaper as _vs
            return _vs.pack_vib_config_payload(
                shaper_mode=shaper_mode,
                flags=flags,
                reserved=reserved,
                fn1_hz=fn1_hz,
                zeta1=zeta1,
                fn2_hz=fn2_hz,
                zeta2=zeta2,
            )
        except Exception:
            return struct.pack(
                "<BBH4f",
                int(shaper_mode) & 0xFF,
                int(flags) & 0xFF,
                int(reserved) & 0xFFFF,
                float(fn1_hz),
                float(zeta1),
                float(fn2_hz),
                float(zeta2),
            )

    def _parse_vib_diag_safe(self, payload: bytes) -> dict | None:
        fn = getattr(_proto, "parse_vib_diag", None)
        if callable(fn):
            try:
                return fn(payload)
            except Exception:
                pass
        try:
            from modules import vibration_shaper as _vs
            return _vs.parse_vib_diag_payload(payload)
        except Exception:
            if len(payload) < 56:
                return None
            u = struct.unpack("<BBHI6f6f", payload[:56])
            return {
                "shaper_mode": u[0],
                "flags": u[1],
                "reserved": u[2],
                "res_guard_scale_permille": u[2] if u[2] > 0 else 1000,
                "sample_count": u[3],
                "vib_rms_deg": u[4:10],
                "peak_freq_hz": u[10:16],
            }

    def send_vib_config(self) -> bool:
        vp = self.get_vib_config_params()
        self.on_vib_ui_changed()
        payload = self._pack_vib_config_safe(
            vp["shaper_mode"], vp["flags"], vp["reserved"], vp["fn1_hz"], vp["zeta1"], vp["fn2_hz"], vp["zeta2"]
        )
        if not self._is_link_open():
            self._log(
                f"Chưa kết nối COM — đã lưu cấu hình PA7 cục bộ (Mode {vp['shaper_mode']}, fn1={vp['fn1_hz']:.3f}, fn2={vp['fn2_hz']:.3f} Hz)",
                "CHỐNG RUNG",
            )
            return False
        seq = self._send_packet(CMD_VIB_CONFIG, payload)
        if seq is None:
            return False
        self._vib_cfg_pending_seq = int(seq)
        self._log(
            f"Đã gửi CMD_VIB_CONFIG (0x32 seq {seq}): Mode={vp['shaper_mode']}, fn1={vp['fn1_hz']:.3f}, fn2={vp['fn2_hz']:.3f} Hz",
            "CHỐNG RUNG",
        )
        return True

    def request_vib_diag(self, *, silent: bool = False) -> bool:
        if not self._is_link_open():
            if not silent:
                self._log("Chưa kết nối COM: không thể đọc chẩn đoán chống rung (0x33)", "CHỐNG RUNG")
            return False
        seq = self._send_packet(CMD_VIB_DIAG, b"")
        if seq is not None and not silent:
            self._log(f"Đã gửi yêu cầu chẩn đoán rung động (0x33 seq {seq})", "CHỐNG RUNG")
        return seq is not None

    def estimate_pose_vibration_freqs(self) -> tuple[float, float]:
        try:
            from modules import vibration_shaper as _vs
            q_now = self.last_target or self.last_actual or HOME_ANGLE
            f1, f2 = _vs.estimate_pose_modal_freqs(q_now, d6_mm=self._active_d6_mm())
            self.vib_fn1_var.set(f"{f1:.3f}")
            self.vib_fn2_var.set(f"{f2:.3f}")
            self.on_vib_ui_changed()
            self._log(f"Ước lượng tần số riêng theo tư thế hiện tại: fn1={f1:.3f} Hz, fn2={f2:.3f} Hz", "CHỐNG RUNG")
            return (float(f1), float(f2))
        except Exception as exc:
            self._log(f"LỖI ước lượng tần số tư thế: {exc}", "CHỐNG RUNG")
            return (_hmi.PA7_FN1_HZ, _hmi.PA7_FN2_HZ)

    def _apply_vib_diag_dict(self, d: dict, _stamp: float) -> None:
        self._last_vib_diag = dict(d)
        sm = int(d.get("shaper_mode", d.get("mode", 0)))
        fl = int(d.get("flags", 0))
        rg = int(d.get("res_guard_scale_permille", d.get("reserved", 1000)) or 1000)
        vrms = tuple(float(x) for x in d.get("vib_rms_deg", (0.0,) * 6))
        pfreq = tuple(float(x) for x in d.get("peak_freq_hz", (0.0,) * 6))

        self.vib_diag_mode_var.set(f"Shaper MCU: M{sm} (0x{fl:02X})")
        self.vib_resguard_scale_var.set(f"ResGuard: {rg / 10.0:.1f}%")
        if hasattr(self, "lbl_vib_resguard"):
            is_act = rg < 995
            self.lbl_vib_resguard.configure(
                bg=_hmi.ISA_WARN_BG if is_act else _hmi.ISA_READY_BG,
                fg=_hmi.ISA_WARN_AMBER if is_act else _hmi.ISA_READY_GREEN,
            )
        dom_i = max(range(6), key=lambda i: vrms[i])
        self.vib_dom_peak_var.set(f"Đỉnh chính: K{dom_i + 1} · {pfreq[dom_i]:.2f} Hz")

        for j in range(6):
            self.vib_diag_vars["rms"][j].set(f"{vrms[j]:.3f}")
            self.vib_diag_vars["peak_hz"][j].set(f"{pfreq[j]:.2f}")
            if vrms[j] <= 0.15:
                st_t, sbg, sfg = "ÊM", _hmi.ISA_READY_BG, _hmi.ISA_READY_GREEN
            elif vrms[j] <= 0.45:
                st_t, sbg, sfg = "RUNG NHẸ", _hmi.ISA_WARN_BG, _hmi.ISA_WARN_AMBER
            else:
                st_t, sbg, sfg = "RUNG CAO", _hmi.ISA_ALARM_SOFT, _hmi.ISA_ALARM_RED
            self.vib_diag_vars["state"][j].set(st_t)
            cells_s = getattr(self, "vib_diag_cells", {}).get("state")
            if cells_s and j < len(cells_s):
                cells_s[j].configure(bg=sbg, fg=sfg)
        self._refresh_analysis_summary_kpis()

    def _apply_resonance_report(self, report: dict) -> None:
        self._last_resonance_check = dict(report)
        sev = str(report.get("severity", "OK")).upper()
        safe_scale = float(report.get("safe_feed_scale", 1.0))
        has_warn = bool(report.get("has_warning", False))
        badge_txt = (
            f"Campbell: {sev} · Feed đề xuất {safe_scale * 100.0:.0f}%"
            if has_warn
            else "Campbell: AN TOÀN (100% Feed)"
        )
        self.res_warning_badge_var.set(badge_txt)
        if hasattr(self, "lbl_res_badge"):
            if not has_warn:
                self.lbl_res_badge.configure(bg=_hmi.ISA_READY_BG, fg=_hmi.ISA_READY_GREEN)
            elif sev in ("HIGH", "CRITICAL"):
                self.lbl_res_badge.configure(bg=_hmi.ISA_ALARM_SOFT, fg=_hmi.ISA_ALARM_RED)
            else:
                self.lbl_res_badge.configure(bg=_hmi.ISA_WARN_BG, fg=_hmi.ISA_WARN_AMBER)

        txt = getattr(self, "txt_res_report", None)
        if txt is not None:
            lines = [str(report.get("summary_vi", badge_txt))]
            axes_info = report.get("axes")
            if isinstance(axes_info, (list, tuple)):
                for idx_a, ax_d in enumerate(axes_info[:3]):
                    if isinstance(ax_d, dict):
                        bh = ax_d.get("bands_hit") or ax_d.get("hits") or ()
                        if bh:
                            seen_d = []
                            for x in bh:
                                desc = (
                                    str(x.get("detail_vi") or x.get("label_vi") or x.get("band_name") or "")
                                    if isinstance(x, dict)
                                    else str(x)
                                ).strip()
                                if desc and desc not in seen_d:
                                    seen_d.append(desc)
                            if seen_d:
                                ax_nm = str(ax_d.get("axis_name") or f"K{idx_a + 1}")
                                lines.append(f"• {ax_nm}: " + " | ".join(seen_d[:2]))
            elif isinstance(axes_info, dict):
                for ax_k in ("J1", "J2", "J3", "K1", "K2", "K3"):
                    ax_d = axes_info.get(ax_k)
                    if isinstance(ax_d, dict) and (ax_d.get("bands_hit") or ax_d.get("hits")):
                        bh = ax_d.get("bands_hit") or ax_d.get("hits") or ()
                        seen_d = [
                            str(x.get("detail_vi") or x.get("label_vi") or x.get("band_name") or x)
                            if isinstance(x, dict)
                            else str(x)
                            for x in bh[:2]
                        ]
                        lines.append(f"• {ax_k}: " + " | ".join(seen_d))
            lines.append("Khuyên dùng PA7: K1 [6..42] °/s | K2 [4.5..15] °/s | K3 [4..11] °/s · 4000 PPR + EI 5% + Notch.")
            try:
                txt.configure(state="normal")
                txt.delete("1.0", "end")
                txt.insert("1.0", "\n".join(lines))
                txt.configure(state="disabled")
            except Exception:
                pass

    def run_trajectory_resonance_analysis(self, *, silent: bool = False) -> dict | None:
        pts = self.points or self.checked_points
        if not pts or len(pts) < 3:
            if not silent:
                self._log("Chưa có quỹ đạo để phân tích cộng hưởng Campbell — hãy bấm NHẬP / GHÉP CHỮ và TÍNH trước", "CHỐNG RUNG")
            return None
        try:
            import numpy as np
            from modules import vibration_shaper as _vs

            t_arr = np.asarray([float(p[0]) for p in pts], dtype=float)
            q_arr = np.asarray([[float(p[j + 1]) for j in range(6)] for p in pts], dtype=float)
            dt = np.diff(t_arr)
            dt = np.where(dt > 1e-6, dt, 1e-6)
            vel = np.diff(q_arr, axis=0) / dt[:, None]
            vp = self.get_vib_config_params()
            ppr_val = float(self.motor_ppr_var.get() or 4000)
            rep = _vs.analyze_velocity_resonance(
                vel,
                fn1_hz=vp["fn1_hz"],
                fn2_hz=vp["fn2_hz"],
                zeta=vp["zeta1"],
                ppr=ppr_val,
            )
            self._apply_resonance_report(rep)
            self._refresh_analysis_summary_kpis()
            if not silent:
                self._log(str(rep.get("summary_vi", "Đã hoàn tất phân tích cộng hưởng Campbell")), "CHỐNG RUNG")
            return rep
        except Exception as exc:
            if not silent:
                self._log(f"LỖI phân tích cộng hưởng: {exc}", "CHỐNG RUNG")
            return None

    def apply_safe_resonance_feed(self) -> None:
        rep = self._last_resonance_check
        if not isinstance(rep, dict):
            rep = self.run_trajectory_resonance_analysis(silent=True)
        scale = float((rep or {}).get("safe_feed_scale", 1.0))
        pct = max(25, min(120, int(round(scale * 100.0))))
        self.set_feed_override(pct)
        self._log(f"Đã áp dụng Feed an toàn tránh cộng hưởng Campbell: {pct}%", "CHỐNG RUNG")

    # --- Cửa sổ đồ thị chuyên sâu (LQR Comparison, LQR Live, FFT & Shaper, 3D Robot) ---
    def _get_lqr_plot_snapshot(self) -> dict:
        ring = self._ensure_lqr_vib_ring()
        if ring is not None and len(ring) >= 2:
            snap = ring.snapshot()
            if snap.get("t_s") is not None and len(snap["t_s"]) >= 2:
                return snap
        cmp_res = self._last_lqr_comparison
        if isinstance(cmp_res, dict) and cmp_res.get("t_s") is not None:
            dl = cmp_res.get("deep_lqr_enc") if isinstance(cmp_res.get("deep_lqr_enc"), dict) else cmp_res
            return {
                "t_s": cmp_res.get("t_s"),
                "tau_nm": dl.get("tau_nm", dl.get("tau_deep_nm")),
                "d_hat_nm": dl.get("d_hat_nm"),
                "enc_err_deg": dl.get("enc_err_deg"),
                "w_trim_deg_s": dl.get("w_trim_deg_s"),
                "vib_rms_deg": dl.get("vib_rms_deg"),
            }
        return {}

    def _get_live_or_sim_fft(self) -> dict:
        vp = self.get_vib_config_params()
        ring = self._ensure_lqr_vib_ring()
        if ring is not None and getattr(ring, "step_enc_count", 0) >= 16:
            res = ring.compute_live_fft(fn1_hz=vp["fn1_hz"], fn2_hz=vp["fn2_hz"], fn3_hz=16.60)
            if isinstance(res, dict) and len(res.get("freqs_hz") or ()) >= 2:
                return res
        mon = self._ensure_vib_monitor()
        if mon is not None and len(mon) >= 16:
            return mon.compute_fft(fn1_hz=vp["fn1_hz"], fn2_hz=vp["fn2_hz"], fn3_hz=_hmi.PA7_FN3_HZ)
        # Fallback: nếu có lịch sử live chart hoặc kết quả mô phỏng LQR, tính FFT trực tiếp để xem ngay
        try:
            import numpy as np
            from modules import vibration_shaper as _vs

            if len(self._live_chart_history) >= 16:
                t_a = np.asarray([r[0] for r in self._live_chart_history], dtype=float)
                qs = np.asarray([r[1] for r in self._live_chart_history], dtype=float)
                qe = np.asarray([r[2] for r in self._live_chart_history], dtype=float)
                return _vs.compute_vibration_fft_rms(t_a, qs, qe, fn1_hz=vp["fn1_hz"], fn2_hz=vp["fn2_hz"], fn3_hz=_hmi.PA7_FN3_HZ)
            cmp_res = self._last_lqr_comparison
            if isinstance(cmp_res, dict) and cmp_res.get("t_s") is not None:
                q_ref = cmp_res.get("q_ref_deg")
                q_act = cmp_res.get("q_link_deep_deg")
                if q_act is None and isinstance(cmp_res.get("deep_lqr_enc"), dict):
                    q_act = cmp_res["deep_lqr_enc"].get("q_link_deg")
                if q_ref is not None and q_act is not None:
                    return _vs.compute_vibration_fft_rms(
                        cmp_res["t_s"], q_ref, q_act,
                        fn1_hz=vp["fn1_hz"], fn2_hz=vp["fn2_hz"], fn3_hz=_hmi.PA7_FN3_HZ,
                    )
        except Exception:
            pass
        return {}

    def _extract_lqr_comparison_kpis(self, comp: dict) -> tuple[float, float, float, float, int, bool]:
        sm = comp.get("summary") if isinstance(comp.get("summary"), dict) else {}
        r_pd = float(comp.get("rmse_pd_mm", sm.get("rmse_pd_mm", 0.0)))
        r_lq = float(comp.get("rmse_lqr_mm", sm.get("rmse_lqr_mm", 0.0)))
        r_dp = float(comp.get("rmse_deep_mm", sm.get("rmse_deep_mm", 0.0)))
        imp = (r_pd / max(r_dp, 1e-6)) if (r_pd > 0.0 and r_dp > 0.0) else float(sm.get("improve_vs_pd", 1.0))
        drift_max = int(comp.get("max_abs_drift_steps", 0))
        trunc = bool(comp.get("truncated", False))
        return (r_pd, r_lq, r_dp, imp, drift_max, trunc)

    def open_lqr_comparison_window(self):
        try:
            from modules import lqr_encoder_ctrl as _lqr
            from modules import views as _vw

            cfg = self.get_lqr_config_params()
            ppr_val = float(self.motor_ppr_var.get() or 4000)
            pts = self.points or self.checked_points
            comp = _lqr.compare_controllers(
                pts,
                motor_ppr=ppr_val,
                flags=cfg["flags"],
                gain_scale=cfg["gain_scale"],
                axis_kp_scale=tuple(float(m) / 1000.0 for m in cfg["axis_kp_milli"]),
                mode=cfg["mode"] if cfg["mode"] in (3, 4) else 4,
            )
            self._last_lqr_comparison = comp
            r_pd, r_lq, r_dp, imp, drift_max, trunc = self._extract_lqr_comparison_kpis(comp)
            drift_note = "mẫu 10s đầu" if trunc else f"trôi {drift_max} xung"
            self._log(
                f"SO SÁNH LQR ĐẠT: PD={r_pd:.2f} mm → LQR={r_lq:.2f} mm → "
                f"Deep-LQR-Enc={r_dp:.3f} mm (cải thiện {imp:.1f}×, {drift_note})",
                "LQR",
            )
            self._refresh_analysis_summary_kpis()
            win = _vw.show_lqr_comparison_window(self.root, comp)
            self._register_child_chart_window(win)
            return win
        except Exception as exc:
            self._log(f"LỖI mở cửa sổ so sánh LQR: {exc}", "LQR")
            return None

    def open_lqr_live_window(self):
        try:
            from modules import views as _vw
            win = _vw.show_lqr_live_window(self.root, get_lqr_data_cb=self._get_lqr_plot_snapshot)
            self._register_child_chart_window(win)
            return win
        except Exception as exc:
            self._log(f"LỖI mở cửa sổ giám sát LQR Live: {exc}", "LQR")
            return None

    def open_vibration_fft_window(self):
        try:
            from modules import views as _vw
            vp = self.get_vib_config_params()
            init_fft = self._get_live_or_sim_fft()
            win = _vw.show_vibration_fft_window(
                self.root,
                get_fft_cb=self._get_live_or_sim_fft,
                initial_fft=init_fft if init_fft else None,
                shaper_cfg=vp,
            )
            self._register_child_chart_window(win)
            return win
        except Exception as exc:
            self._log(f"LỖI mở cửa sổ phổ FFT dao động: {exc}", "CHỐNG RUNG")
            return None

    def open_3d_robot_window(self):
        try:
            from modules import views as _vw

            def _get_3d_telemetry():
                return {
                    "q_calc": self.last_target or HOME_ANGLE,
                    "q_stm": self.last_target or HOME_ANGLE,
                    "q_enc": self.last_actual or self.last_target or HOME_ANGLE,
                    "points": self.points or self.checked_points,
                }

            win = _vw.show_3d_robot(self.root, get_telemetry_cb=_get_3d_telemetry)
            self._register_child_chart_window(win)
            return win
        except Exception as exc:
            self._log(f"LỖI mở cửa sổ 3D Robot: {exc}", "3D")
            return None

    def _refresh_analysis_summary_kpis(self) -> None:
        kv = getattr(self, "analysis_kpi_vars", None)
        if not isinstance(kv, dict):
            return
        if self.excel_path:
            n_d2 = len(self.raw_d2.get("P", ())) if isinstance(self.raw_d2, dict) else 0
            n_p = len(self.points) if self.points else 0
            base_nm = os.path.basename(self.excel_path) if os.path.exists(self.excel_path) else str(self.excel_path)
            kv["traj_summary"].set(f"{base_nm} · D2={n_d2} điểm · Mẫu QĐ={n_p}")
        if self.durations and len(self.durations) == 3:
            tot = sum(self.durations)
            kv["phase_summary"].set(
                f"d1={self.durations[0]:.2f}s · d2={self.durations[1]:.2f}s · d3={self.durations[2]:.2f}s (Tổng {tot:.2f}s)"
            )
        if isinstance(self._last_resonance_check, dict):
            r = self._last_resonance_check
            kv["res_summary"].set(
                f"{r.get('severity', 'OK')} · Feed an toàn {float(r.get('safe_feed_scale', 1.0)) * 100.0:.0f}%"
            )
        cfg = self.get_lqr_config_params()
        wcet_s = f"{self._last_lqr_diag.get('wcet_us')} µs" if isinstance(self._last_lqr_diag, dict) else "— µs"
        kv["lqr_summary"].set(f"Mode {cfg['mode']} (0x{cfg['flags']:02X}) · Gain {cfg['gain_scale']:.2f} · WCET {wcet_s}")
        if isinstance(self._last_lqr_comparison, dict):
            r_pd, r_lq, r_dp, imp, _dr, _trc = self._extract_lqr_comparison_kpis(self._last_lqr_comparison)
            kv["cmp_summary"].set(
                f"PD {r_pd:.2f} → LQR {r_lq:.2f} → Deep {r_dp:.3f} mm ({imp:.1f}×)"
            )
        vp = self.get_vib_config_params()
        pk_s = self.vib_dom_peak_var.get()
        kv["vib_summary"].set(f"Mode {vp['shaper_mode']} · fn1={vp['fn1_hz']:.2f}, fn2={vp['fn2_hz']:.2f} Hz · {pk_s}")

    def _on_close(self) -> None:
        global _MEMORY_LAPTOP_DISCONNECT_POSE
        self._close_charts_window()
        if getattr(self, "_poll_after_id", None) is not None:
            try:
                self.root.after_cancel(self._poll_after_id)
            except Exception:
                pass
            self._poll_after_id = None
        self._close_disconnect_pose_dialog()
        self.disconnect(silent=True, save_disconnect_pose=False)
        _MEMORY_LAPTOP_DISCONNECT_POSE = None
        if not getattr(self, "_auto_scan", True):
            if getattr(self, "_wrote_temp_disconnect_pose", False):
                clr_fn = getattr(_proto, "clear_laptop_disconnect_pose", None)
                if callable(clr_fn):
                    try:
                        clr_fn()
                    except Exception:
                        pass
            tmp_csv = getattr(self, "_temp_telemetry_csv_created", None)
            if tmp_csv and os.path.isfile(tmp_csv):
                try:
                    os.remove(tmp_csv)
                except OSError:
                    pass
        try:
            self.root.destroy()
        except Exception:
            pass


App = RealtimeGonApp


def _enable_dpi_awareness() -> None:
    """Bật Per-Monitor DPI Awareness trên Windows (chỉ gọi trong main() trước tk.Tk())."""
    if sys.platform != "win32":
        return
    try:
        import ctypes

        try:
            # DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2 = -4
            if ctypes.windll.user32.SetProcessDpiAwarenessContext(ctypes.c_void_p(-4)):
                return
        except Exception:
            pass
        try:
            # PROCESS_PER_MONITOR_DPI_AWARE = 2
            ctypes.windll.shcore.SetProcessDpiAwareness(2)
            return
        except Exception:
            pass
        try:
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass
    except Exception:
        pass


def _get_taskbar_workarea(root: tk.Tk) -> tuple[int, int, int, int]:
    """Đọc vùng làm việc khả dụng (trừ thanh Taskbar) theo chuẩn SPI_GETWORKAREA."""
    sw = int(root.winfo_screenwidth())
    sh = int(root.winfo_screenheight())
    if sys.platform == "win32":
        try:
            import ctypes
            import ctypes.wintypes as _wt

            rc = _wt.RECT()
            if ctypes.windll.user32.SystemParametersInfoW(0x0030, 0, ctypes.byref(rc), 0):
                aw = max(800, int(rc.right - rc.left))
                ah = max(560, int(rc.bottom - rc.top))
                return (int(rc.left), int(rc.top), aw, ah)
        except Exception:
            pass
    return (0, 0, sw, max(560, sh - 48))


def main(argv=None) -> int:
    _enable_dpi_awareness()
    root = tk.Tk()
    dpi_scale = max(1.0, min(1.5, float(root.winfo_fpixels("1i")) / 96.0))
    wx, wy, avail_w, avail_h = _get_taskbar_workarea(root)
    win_w = min(int(round(1340 * dpi_scale)), max(1020, avail_w - 16))
    win_h = min(int(round(780 * dpi_scale)), max(620, avail_h - 32))
    pos_x = wx + max(0, (avail_w - win_w) // 2)
    pos_y = wy + max(0, (avail_h - win_h) // 2)
    root.geometry(f"{win_w}x{win_h}+{pos_x}+{pos_y}")
    RealtimeGonApp(root)
    root.update_idletasks()
    req_w = int(root.winfo_reqwidth())
    req_h = int(root.winfo_reqheight())
    try:
        root.minsize(min(req_w, max(900, avail_w - 24)), min(req_h, max(560, avail_h - 48)))
    except Exception:
        pass
    if req_w >= avail_w - 24 or req_h >= avail_h - 48:
        try:
            root.state("zoomed")
        except Exception:
            pass
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
