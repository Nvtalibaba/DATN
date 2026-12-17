"""Live STM32H723 Hardware-in-the-Loop (HIL) test suite on COM5.

Safety & Gating:
- STRICTLY gated behind `RUN_HIL_COM5=1`. Offline pytest runs NEVER import
  pyserial or open COM5 and skip cleanly.
- To run on live hardware (Phase 2):
    RUN_HIL_COM5=1 python -B -m pytest -p no:cacheprovider -v -s ^
        E:\\DATN\\code\\STM32\\lqr_enocder\\python\\tests\\test_hil_com5.py
- Teardown ALWAYS issues STOP -> ARM(0) -> BRAKE(0) -> BYPASS(0), closes COM5
  inside `finally`, and writes structured metrics to
  `E:\\DATN\\code\\STM32\\lqr_enocder\\python\\tests\\hil_verification_results.json`.
"""

from __future__ import annotations

import datetime as _dt
import inspect
import json
import math
import os
import statistics
import sys
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np
import pytest

TESTS_DIR = Path(__file__).resolve().parent
PYTHON_DIR = TESTS_DIR.parent
DU_LIEU_TEST_DIR = PYTHON_DIR / "du_lieu_test"
DEFAULT_RESULTS_PATH = TESTS_DIR / "hil_verification_results.json"

if str(PYTHON_DIR) not in sys.path:
    sys.path.insert(0, str(PYTHON_DIR))

from modules import protocol  # noqa: E402
from modules import thong_so_robot as tsr  # noqa: E402
from modules import trajectory  # noqa: E402

RUN_HIL = os.environ.get("RUN_HIL_COM5") == "1"
HIL_COM_PORT = os.environ.get("HIL_COM_PORT", "COM5")
HIL_BAUDRATE = int(os.environ.get("HIL_BAUDRATE", str(protocol.DEFAULT_BAUD)))
HIL_RESULTS_PATH = Path(os.environ.get("HIL_RESULTS_JSON", str(DEFAULT_RESULTS_PATH)))

pytestmark = pytest.mark.skipif(
    not RUN_HIL,
    reason="Set RUN_HIL_COM5=1 to run live STM32H723 HIL on COM5",
)


# ---------------------------------------------------------------------------
# Protocol Dynamic Discovery Helpers (0x30/0x31/0xB1 & 0x32/0x33/0xB3)
# ---------------------------------------------------------------------------

def _resolve_attr(mod: Any, names: tuple[str, ...]):
    for name in names:
        if hasattr(mod, name):
            return name, getattr(mod, name)
    return None, None


def _all_finite_numbers(obj: Any) -> bool:
    if isinstance(obj, bool):
        return True
    if isinstance(obj, (int, float)):
        return math.isfinite(float(obj))
    if isinstance(obj, (list, tuple)):
        return all(_all_finite_numbers(x) for x in obj)
    if isinstance(obj, dict):
        return all(_all_finite_numbers(v) for v in obj.values())
    return True


def _extract_exec_us(diag: dict[str, Any]) -> float | None:
    for key in ("exec_us", "lqr_exec_us", "vib_exec_us", "antivib_exec_us", "wcet_us", "max_exec_us"):
        if key in diag and diag[key] is not None:
            return float(diag[key])
    for key in ("lqr_exec_us_x10", "vib_exec_us_x10", "exec_us_x10"):
        if key in diag and diag[key] is not None:
            return float(diag[key]) * 0.1
    return None


def _build_config_payload(fn: Any, *, mode: int, comp_flags: int | None = None, gain_scale: float | None = None) -> bytes:
    """Invoke a protocol *_config_payload / pack_*_config function flexibly by inspecting its signature."""
    sig = inspect.signature(fn)
    params = sig.parameters
    kw: dict[str, Any] = {}
    for cand in ("lqr_mode", "vib_mode", "antivib_mode", "shaper_mode", "mode"):
        if cand in params:
            kw[cand] = mode
            break
    if comp_flags is not None:
        for cand in ("comp_flags", "flags", "vib_flags"):
            if cand in params:
                kw[cand] = comp_flags
                break
    if gain_scale is not None:
        for cand in ("gain_scale", "gain"):
            if cand in params:
                kw[cand] = gain_scale
                break
    raw = fn(**kw) if kw else fn(mode)
    # If caller passed a pack_* frame builder instead of *_payload, strip 6B header + 2B CRC
    if len(raw) >= 8 and raw[0] == 0xA5 and raw[1] == 0x5A:
        plen = raw[4] | (raw[5] << 8)
        if len(raw) == 8 + plen:
            return bytes(raw[6 : 6 + plen])
    return bytes(raw)


def _discover_mode_constants(prefix_tokens: tuple[str, ...], fallback: list[tuple[str, int]]) -> list[tuple[str, int]]:
    seen_vals: set[int] = set()
    found: list[tuple[str, int]] = []
    for attr in sorted(dir(protocol)):
        if any(attr.startswith(p) for p in prefix_tokens):
            val = getattr(protocol, attr)
            if isinstance(val, int) and not isinstance(val, bool) and 0 <= val <= 15 and val not in seen_vals:
                seen_vals.add(val)
                found.append((attr, val))
    found.sort(key=lambda item: item[1])
    return found if found else list(fallback)


# ---------------------------------------------------------------------------
# Bulletproof COM5 HIL Session Context Manager
# ---------------------------------------------------------------------------

class Com5HilSession:
    """Thread-safe COM5 HIL session with background reader, <200 ms heartbeat, and safe teardown."""

    def __init__(
        self,
        port_name: str = HIL_COM_PORT,
        baudrate: int = HIL_BAUDRATE,
        *,
        heartbeat_interval_s: float = 0.08,
        results_path: Path = HIL_RESULTS_PATH,
    ) -> None:
        self.port_name = str(port_name)
        self.baudrate = int(baudrate)
        self.heartbeat_interval_s = float(heartbeat_interval_s)
        self.results_path = Path(results_path)

        self._ser: Any = None
        self._decoder = protocol.Decoder()
        self._lock = threading.RLock()
        self._cond = threading.Condition(self._lock)
        self._running = False
        self._thread: threading.Thread | None = None

        self.heartbeat_enabled = True
        self._last_tx_at = 0.0
        self._seq = 0
        self._inflight_seqs: set[int] = set()
        self._acks: dict[int, float] = {}
        self._nacks: dict[int, tuple[int, str, float]] = {}
        self._replies: dict[tuple[int, int], tuple[bytes, float]] = {}
        self._status_log: list[tuple[float, dict[str, Any]]] = []
        self._bypass_enabled_by_us = False
        self._reader_error: str | None = None

        self.results: dict[str, Any] = {
            "meta": {
                "port": self.port_name,
                "baudrate": self.baudrate,
                "started_utc": _dt.datetime.now(_dt.timezone.utc).isoformat(),
            },
            "tests": {},
        }

    def __enter__(self) -> "Com5HilSession":
        self.open()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def open(self) -> None:
        import serial  # Lazy import: never touched during offline collection

        ser = serial.Serial(
            None,
            self.baudrate,
            timeout=0.005,
            write_timeout=0.25,
            rtscts=False,
            dsrdtr=False,
        )
        ser.port = self.port_name
        try:
            ser.dtr = False
            ser.rts = False
        except Exception:
            pass
        ser.open()
        try:
            ser.reset_input_buffer()
            ser.reset_output_buffer()
        except Exception:
            pass

        with self._lock:
            self._ser = ser
            self._decoder.reconnect_reset()
            self._running = True
            self._last_tx_at = time.monotonic()
            self._reader_error = None

        self._thread = threading.Thread(target=self._reader_loop, name="com5-hil-rx", daemon=True)
        self._thread.start()
        # Brief settle so initial STATUS packets can flow
        time.sleep(0.05)

    def _alloc_seq_locked(self) -> int:
        for _ in range(255):
            self._seq = (self._seq + 1) & 0xFF
            if self._seq == 0:
                self._seq = 1
            if self._seq not in self._inflight_seqs:
                return self._seq
        self._seq = ((self._seq + 1) & 0xFF) or 1
        return self._seq

    def _write_raw_locked(self, data: bytes) -> None:
        if self._ser is None or not getattr(self._ser, "is_open", False):
            raise ConnectionError(f"Serial port {self.port_name} is closed")
        written = self._ser.write(data)
        if written is not None and int(written) != len(data):
            raise ConnectionError(f"Short UART write on {self.port_name}: {written}/{len(data)}")
        self._last_tx_at = time.monotonic()

    def _reader_loop(self) -> None:
        try:
            while self._running:
                ser = self._ser
                if ser is None or not getattr(ser, "is_open", False):
                    break
                in_w = getattr(ser, "in_waiting", 0) or 0
                if in_w > 0:
                    chunk = ser.read(min(512, in_w))
                else:
                    chunk = ser.read(1)
                    if chunk:
                        more = getattr(ser, "in_waiting", 0) or 0
                        if more > 0:
                            chunk += ser.read(min(511, more))
                now = time.monotonic()
                if chunk:
                    with self._cond:
                        pkts = self._decoder.feed(chunk)
                        for kind, seq, payload in pkts:
                            if kind == protocol.STATUS and len(payload) in (56, 57):
                                st = protocol.parse_status(payload)
                                self._status_log.append((now, st))
                                if len(self._status_log) > 20000:
                                    del self._status_log[:5000]
                            elif kind == protocol.ACK:
                                self._acks[seq] = now
                            elif kind == protocol.NACK:
                                code = int(payload[0]) if payload else 0
                                self._nacks[seq] = (code, protocol.decode_nack_reason(payload), now)
                            else:
                                self._replies[(kind, seq)] = (payload, now)
                        if pkts:
                            self._cond.notify_all()
                # Keep STM32 200 ms watchdog satisfied with periodic PING
                if self.heartbeat_enabled and self.heartbeat_interval_s > 0.0:
                    with self._lock:
                        if self._running and (now - self._last_tx_at) >= self.heartbeat_interval_s:
                            hb_seq = self._alloc_seq_locked()
                            try:
                                self._write_raw_locked(protocol.pack_ping(hb_seq))
                            except Exception:
                                pass
        except Exception as exc:
            with self._cond:
                self._reader_error = str(exc)
                self._cond.notify_all()

    @property
    def decoder_stats(self) -> dict[str, int]:
        with self._lock:
            return {
                "bad": int(self._decoder.bad),
                "crc_errors": int(self._decoder.crc_errors),
                "bad_length": int(self._decoder.bad_length),
                "resync_count": int(self._decoder.resync_count),
            }

    @property
    def latest_status(self) -> dict[str, Any] | None:
        with self._lock:
            return self._status_log[-1][1] if self._status_log else None

    def send_and_wait_ack(
        self, kind: int, payload: bytes = b"", *, timeout_s: float = 0.5
    ) -> dict[str, Any]:
        with self._cond:
            seq = self._alloc_seq_locked()
            self._inflight_seqs.add(seq)
            self._acks.pop(seq, None)
            self._nacks.pop(seq, None)
            raw = protocol.frame(kind, seq, payload)
            t0 = time.monotonic()
            self._write_raw_locked(raw)
            deadline = t0 + float(timeout_s)
            try:
                while True:
                    if seq in self._acks:
                        t_rx = self._acks.pop(seq)
                        return {
                            "ok": True,
                            "seq": seq,
                            "rtt_ms": (t_rx - t0) * 1000.0,
                            "nack_code": None,
                            "nack_msg": None,
                            "timed_out": False,
                        }
                    if seq in self._nacks:
                        code, msg, t_rx = self._nacks.pop(seq)
                        return {
                            "ok": False,
                            "seq": seq,
                            "rtt_ms": (t_rx - t0) * 1000.0,
                            "nack_code": code,
                            "nack_msg": msg,
                            "timed_out": False,
                        }
                    rem = deadline - time.monotonic()
                    if rem <= 0.0:
                        return {
                            "ok": False,
                            "seq": seq,
                            "rtt_ms": (time.monotonic() - t0) * 1000.0,
                            "nack_code": None,
                            "nack_msg": "TIMEOUT",
                            "timed_out": True,
                        }
                    self._cond.wait(timeout=min(0.02, rem))
            finally:
                self._inflight_seqs.discard(seq)

    def send_and_wait_reply(
        self, kind: int, reply_kind: int, payload: bytes = b"", *, timeout_s: float = 0.5
    ) -> dict[str, Any]:
        with self._cond:
            seq = self._alloc_seq_locked()
            self._inflight_seqs.add(seq)
            self._replies.pop((reply_kind, seq), None)
            self._nacks.pop(seq, None)
            raw = protocol.frame(kind, seq, payload)
            t0 = time.monotonic()
            self._write_raw_locked(raw)
            deadline = t0 + float(timeout_s)
            try:
                while True:
                    if (reply_kind, seq) in self._replies:
                        pl, t_rx = self._replies.pop((reply_kind, seq))
                        return {
                            "ok": True,
                            "seq": seq,
                            "payload": pl,
                            "rtt_ms": (t_rx - t0) * 1000.0,
                            "nack_code": None,
                            "nack_msg": None,
                            "timed_out": False,
                        }
                    if seq in self._nacks:
                        code, msg, t_rx = self._nacks.pop(seq)
                        return {
                            "ok": False,
                            "seq": seq,
                            "payload": b"",
                            "rtt_ms": (t_rx - t0) * 1000.0,
                            "nack_code": code,
                            "nack_msg": msg,
                            "timed_out": False,
                        }
                    rem = deadline - time.monotonic()
                    if rem <= 0.0:
                        return {
                            "ok": False,
                            "seq": seq,
                            "payload": b"",
                            "rtt_ms": (time.monotonic() - t0) * 1000.0,
                            "nack_code": None,
                            "nack_msg": "TIMEOUT",
                            "timed_out": True,
                        }
                    self._cond.wait(timeout=min(0.02, rem))
            finally:
                self._inflight_seqs.discard(seq)

    def capture_statuses(self, min_count: int = 15, *, timeout_s: float = 2.5) -> list[tuple[float, dict[str, Any]]]:
        with self._cond:
            start_idx = len(self._status_log)
            deadline = time.monotonic() + float(timeout_s)
            while (len(self._status_log) - start_idx) < int(min_count):
                rem = deadline - time.monotonic()
                if rem <= 0.0:
                    break
                self._cond.wait(timeout=min(0.02, rem))
            return list(self._status_log[start_idx:])

    def send_restamped_motion_frame(self, raw_frame: bytes) -> int:
        """Re-stamp seq & CRC16 onto a pre-packed MOVE/PVT frame and transmit non-blocking."""
        with self._cond:
            seq = self._alloc_seq_locked()
            self._inflight_seqs.add(seq)
            self._acks.pop(seq, None)
            self._nacks.pop(seq, None)
            ba = bytearray(raw_frame)
            ba[3] = seq
            crc = protocol.crc16(memoryview(ba)[2 : len(ba) - 2])
            ba[-2] = crc & 0xFF
            ba[-1] = (crc >> 8) & 0xFF
            self._write_raw_locked(bytes(ba))
            return seq

    def drain_motion_acks(self, inflight_map: dict[int, int]) -> tuple[list[int], list[tuple[int, int, str]]]:
        """Collect completed ACKs and NACKs for in-flight motion frames (seq -> frame_idx)."""
        acked_indices: list[int] = []
        nacked: list[tuple[int, int, str]] = []
        with self._lock:
            for seq in list(inflight_map.keys()):
                if seq in self._acks:
                    self._acks.pop(seq, None)
                    self._inflight_seqs.discard(seq)
                    acked_indices.append(inflight_map.pop(seq))
                elif seq in self._nacks:
                    code, msg, _ = self._nacks.pop(seq)
                    self._inflight_seqs.discard(seq)
                    nacked.append((inflight_map.pop(seq), code, msg))
        return acked_indices, nacked

    def safe_stop_and_lock(self) -> None:
        """Always send STOP, ARM(0), BRAKE(0), and restore BYPASS(0) safely."""
        if self._ser is None or not getattr(self._ser, "is_open", False):
            return
        for kind, pl in (
            (protocol.STOP, b""),
            (protocol.ARM, protocol.arm_payload(False)),
            (protocol.BRAKE, protocol.brake_payload(False)),
        ):
            try:
                self.send_and_wait_ack(kind, pl, timeout_s=0.25)
            except Exception:
                pass
        if self._bypass_enabled_by_us:
            try:
                self.send_and_wait_ack(protocol.BYPASS, protocol.bypass_payload(False), timeout_s=0.25)
            except Exception:
                pass
            self._bypass_enabled_by_us = False

    def save_results(self) -> None:
        self.results["meta"]["finished_utc"] = _dt.datetime.now(_dt.timezone.utc).isoformat()
        self.results["meta"]["decoder_summary"] = self.decoder_stats
        if self._reader_error:
            self.results["meta"]["reader_error"] = self._reader_error
        self.results_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.results_path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(self.results, indent=2, ensure_ascii=False), encoding="utf-8")
        os.replace(tmp, self.results_path)

    def close(self) -> None:
        try:
            self.safe_stop_and_lock()
        finally:
            self._running = False
            t = self._thread
            self._thread = None
            if t is not None and t is not threading.current_thread() and t.is_alive():
                t.join(timeout=1.0)
            ser = self._ser
            self._ser = None
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass
            try:
                self.save_results()
            except Exception:
                pass


# ---------------------------------------------------------------------------
# Module-Scoped Pytest Fixture
# ---------------------------------------------------------------------------

@pytest.fixture(scope="module")
def hil():
    if os.environ.get("RUN_HIL_COM5") != "1":
        pytest.skip("Set RUN_HIL_COM5=1 to run live STM32H723 HIL on COM5")
    with Com5HilSession(port_name=HIL_COM_PORT, baudrate=HIL_BAUDRATE, results_path=HIL_RESULTS_PATH) as session:
        yield session


# ---------------------------------------------------------------------------
# HIL Test 01: PING & RTT
# ---------------------------------------------------------------------------

def test_hil_01_ping_and_rtt(hil: Com5HilSession):
    rtts: list[float] = []
    n_pings = 10
    for _ in range(n_pings):
        res = hil.send_and_wait_ack(protocol.PING, b"", timeout_s=0.5)
        assert res["ok"], f"PING failed: {res}"
        rtts.append(float(res["rtt_ms"]))

    rtts_sorted = sorted(rtts)
    p50 = float(statistics.median(rtts_sorted))
    p95_idx = min(len(rtts_sorted) - 1, math.ceil(0.95 * len(rtts_sorted)) - 1)
    p95 = float(rtts_sorted[p95_idx])
    max_ms = float(rtts_sorted[-1])

    hil.results["tests"]["test_hil_01_ping_and_rtt"] = {
        "sent": n_pings,
        "acked": len(rtts),
        "min_ms": round(float(rtts_sorted[0]), 3),
        "p50_ms": round(p50, 3),
        "p95_ms": round(p95, 3),
        "max_ms": round(max_ms, 3),
        "mean_ms": round(float(statistics.fmean(rtts)), 3),
        "rtts_ms": [round(x, 3) for x in rtts],
    }
    assert len(rtts) == n_pings
    assert max_ms < 50.0, f"PING RTT spike too high: max={max_ms:.2f} ms"


# ---------------------------------------------------------------------------
# HIL Test 02: APP_VERSION == 500
# ---------------------------------------------------------------------------

def _expected_header_app_version() -> int:
    import re
    hdr_path = PYTHON_DIR.parent / "stm" / "ENCODER" / "Core" / "Inc" / "robot_app_version.h"
    m = re.search(
        r"#\s*define\s+ROBOT_APP_VERSION\s+(\d+)[uUlL]*",
        hdr_path.read_text(encoding="utf-8", errors="ignore"),
    )
    return int(m.group(1)) if m else 500


def test_hil_02_app_version_500(hil: Com5HilSession):
    res = hil.send_and_wait_reply(
        protocol.APP_VERSION_QUERY,
        protocol.APP_VERSION_REPLY,
        b"",
        timeout_s=0.5,
    )
    assert res["ok"], f"APP_VERSION_QUERY failed: {res}"
    ver = int(protocol.parse_app_version(res["payload"]))
    exp_ver = _expected_header_app_version()
    hil.results["tests"]["test_hil_02_app_version_500"] = {
        "app_version": ver,
        "expected_header_version": exp_ver,
        "rtt_ms": round(float(res["rtt_ms"]), 3),
    }
    assert ver >= 500 and ver == exp_ver, (
        f"Expected STM32H723 APP_VERSION == {exp_ver} (>= 500), got {ver}"
    )


# ---------------------------------------------------------------------------
# HIL Test 03: Live STATUS Stream & Real Encoders
# ---------------------------------------------------------------------------

def test_hil_03_live_status_and_real_encoders(hil: Com5HilSession):
    dec_before = hil.decoder_stats
    samples = hil.capture_statuses(min_count=15, timeout_s=2.5)
    dec_after = hil.decoder_stats

    assert len(samples) >= 15, f"Expected >= 15 STATUS frames, got {len(samples)}"
    crc_delta = dec_after["crc_errors"] - dec_before["crc_errors"]
    bad_len_delta = dec_after["bad_length"] - dec_before["bad_length"]
    assert crc_delta == 0, f"CRC errors during STATUS capture: {crc_delta}"
    assert bad_len_delta == 0, f"Bad length errors during STATUS capture: {bad_len_delta}"

    dt_span = samples[-1][0] - samples[0][0]
    status_hz = (len(samples) - 1) / dt_span if dt_span > 1e-6 else 0.0
    uptimes = [int(s["uptime_ms"]) for _, s in samples]
    assert all(b >= a for a, b in zip(uptimes, uptimes[1:])), f"Non-monotonic uptime_ms: {uptimes}"

    latest = samples[-1][1]
    assert len(latest["encoder"]) == 6
    assert len(latest["commanded"]) == 6

    hil.results["tests"]["test_hil_03_live_status_and_real_encoders"] = {
        "captured_frames": len(samples),
        "status_hz": round(float(status_hz), 2),
        "crc_errors_delta": crc_delta,
        "bad_length_delta": bad_len_delta,
        "uptime_ms_first": uptimes[0],
        "uptime_ms_last": uptimes[-1],
        "encoder_counts": list(latest["encoder"]),
        "commanded_steps": list(latest["commanded"]),
        "flags": int(latest["flags"]),
        "faults": int(latest["faults"]),
        "alarm_mask": int(latest["alarm_mask"]),
        "estop_tripped": bool(latest["estop_tripped"]),
        "driver_mask": int(latest["driver_mask"]),
        "brake_released": bool(latest["brake_released"]),
        "alarm_bypassed": latest["alarm_bypassed"],
        "queue_depth": int(latest["queued"]),
        "firmware_version": int(latest["firmware_version"]),
    }
    assert status_hz >= 20.0, f"STATUS stream rate too low: {status_hz:.1f} Hz"


# ---------------------------------------------------------------------------
# HIL Test 04: LQR Modes (0x30) & Real MCU WCET Diagnostics (0x31 -> 0xB1)
# ---------------------------------------------------------------------------

def test_hil_04_lqr_modes_and_wcet(hil: Com5HilSession):
    _, cmd_cfg = _resolve_attr(protocol, ("CMD_LQR_CONFIG", "LQR_CONFIG", "ROBOT_LQR_CONFIG"))
    _, cmd_diag = _resolve_attr(protocol, ("CMD_LQR_DIAG", "LQR_DIAG", "LQR_DIAG_REQ", "ROBOT_LQR_DIAG"))
    _, resp_diag = _resolve_attr(protocol, ("RESP_LQR_DIAG", "LQR_DIAG_REPLY", "ROBOT_RESP_LQR_DIAG"))
    _, cfg_builder = _resolve_attr(protocol, ("lqr_config_payload", "pack_lqr_config"))
    _, unpack_diag = _resolve_attr(protocol, ("unpack_lqr_diag", "parse_lqr_diag"))

    assert cmd_cfg == 0x30 and cmd_diag == 0x31 and resp_diag == 0xB1, (
        "protocol.py missing 0x30/0x31/0xB1 constants"
    )
    assert callable(cfg_builder) and callable(unpack_diag), (
        "protocol.py missing LQR config/diag codec functions"
    )

    modes = _discover_mode_constants(
        ("LQR_MODE_",),
        fallback=[
            ("LQR_MODE_OFF", 0),
            ("LQR_MODE_NOENC", 1),
            ("LQR_MODE_PC_PRECOMP", 2),
            ("LQR_MODE_LQR_ENC", 3),
            ("LQR_MODE_LQR_ENC_VIB", 4),
        ],
    )
    flags_default = int(getattr(protocol, "LQR_FLAGS_DEFAULT", getattr(protocol, "LQR_COMP_ALL", 0xFF)))
    # Active MCU LQR modes whose supervisor control tick executes on STM32H723
    active_mcu_modes = {
        int(getattr(protocol, "LQR_MODE_NOENC", 1)),
        int(getattr(protocol, "LQR_MODE_LQR_ENC", 3)),
        int(getattr(protocol, "LQR_MODE_LQR_ENC_VIB", 4)),
    }

    records: list[dict[str, Any]] = []
    max_wcet_us = 0.0
    try:
        for mode_name, mode_val in modes:
            flag_variants = (flags_default, 0x1F & flags_default) if mode_val != 0 else (0,)
            for cf in flag_variants:
                pl_cfg = _build_config_payload(cfg_builder, mode=mode_val, comp_flags=cf, gain_scale=1.0)
                ack = hil.send_and_wait_ack(cmd_cfg, pl_cfg, timeout_s=0.5)
                assert ack["ok"], f"LQR_CONFIG (mode={mode_name}/{mode_val}, flags=0x{cf:02X}) rejected: {ack}"
                time.sleep(0.04)

                r1 = hil.send_and_wait_reply(cmd_diag, resp_diag, b"", timeout_s=0.5)
                assert r1["ok"], f"LQR_DIAG #1 failed for {mode_name}: {r1}"
                d1 = unpack_diag(r1["payload"])
                time.sleep(0.05)

                r2 = hil.send_and_wait_reply(cmd_diag, resp_diag, b"", timeout_s=0.5)
                assert r2["ok"], f"LQR_DIAG #2 failed for {mode_name}: {r2}"
                d2 = unpack_diag(r2["payload"])

                assert _all_finite_numbers(d1) and _all_finite_numbers(d2), f"Non-finite LQR diag: {d2}"
                rb_mode = int(d2.get("lqr_mode", d2.get("mode", -1)))
                rb_flags = int(d2.get("flags", d2.get("comp_flags", -1)))
                assert rb_mode == mode_val, f"LQR mode readback mismatch: sent {mode_val}, got {rb_mode}"
                if rb_flags >= 0:
                    assert (rb_flags & flags_default) == (cf & flags_default), (
                        f"LQR flags readback mismatch: sent 0x{cf:02X}, got 0x{rb_flags:02X}"
                    )

                exec_us = _extract_exec_us(d2)
                assert exec_us is not None and math.isfinite(exec_us) and exec_us >= 0.0, (
                    f"Missing/invalid LQR wcet_us/exec_us in diag: {d2}"
                )
                assert exec_us < 500.0, f"LQR MCU WCET exceeded 500 us (50% of 1 kHz budget): {exec_us:.1f} us"
                max_wcet_us = max(max_wcet_us, exec_us)

                t1 = int(d1.get("tick_count", 0))
                t2 = int(d2.get("tick_count", 0))
                assert t2 >= t1, f"LQR tick_count went backwards: {t1} -> {t2}"
                if mode_val in active_mcu_modes and "tick_count" in d2:
                    assert t2 > t1, f"Expected LQR tick_count to increment in active mode {mode_name}: {t1} -> {t2}"

                records.append(
                    {
                        "mode_name": mode_name,
                        "mode": mode_val,
                        "flags": cf,
                        "ack_rtt_ms": round(float(ack["rtt_ms"]), 3),
                        "diag_rtt_ms": round(float(r2["rtt_ms"]), 3),
                        "wcet_us": round(exec_us, 2),
                        "tick_delta": t2 - t1,
                        "tau_nm": list(d2["tau_nm"]) if "tau_nm" in d2 else (list(d2["tau_cmd_nm"]) if "tau_cmd_nm" in d2 else None),
                        "d_hat_nm": list(d2["d_hat_nm"]) if "d_hat_nm" in d2 else (list(d2["tau_nn_nm"]) if "tau_nn_nm" in d2 else None),
                        "enc_err_deg": list(d2["enc_err_deg"]) if "enc_err_deg" in d2 else None,
                        "w_trim_deg_s": list(d2["w_trim_deg_s"]) if "w_trim_deg_s" in d2 else None,
                        "vib_rms_deg": list(d2["vib_rms_deg"]) if "vib_rms_deg" in d2 else None,
                    }
                )
    finally:
        # Restore LQR OFF safely after mode sweep
        try:
            pl_off = _build_config_payload(cfg_builder, mode=0, comp_flags=0, gain_scale=1.0)
            hil.send_and_wait_ack(cmd_cfg, pl_off, timeout_s=0.3)
        except Exception:
            pass

    hil.results["tests"]["test_hil_04_lqr_modes_and_wcet"] = {
        "modes_tested": len(records),
        "max_wcet_us": round(max_wcet_us, 2),
        "records": records,
    }


# ---------------------------------------------------------------------------
# HIL Test 05: Anti-Vibration Modes (0x32) & Diagnostics (0x33 -> 0xB3)
# ---------------------------------------------------------------------------

def test_hil_05_vibration_modes_and_diag(hil: Com5HilSession):
    _, cmd_cfg = _resolve_attr(
        protocol,
        ("CMD_VIB_CONFIG", "VIB_CONFIG", "ROBOT_VIB_CONFIG", "CMD_ANTIVIB_CONFIG", "ANTIVIB_CONFIG"),
    )
    _, cmd_diag = _resolve_attr(
        protocol,
        ("CMD_VIB_DIAG", "VIB_DIAG", "VIB_DIAG_REQ", "ROBOT_VIB_DIAG", "CMD_ANTIVIB_DIAG", "ANTIVIB_DIAG"),
    )
    _, resp_diag = _resolve_attr(
        protocol,
        ("RESP_VIB_DIAG", "VIB_DIAG_REPLY", "ROBOT_RESP_VIB_DIAG", "RESP_ANTIVIB_DIAG"),
    )
    _, cfg_builder = _resolve_attr(
        protocol,
        ("vib_config_payload", "pack_vib_config", "antivib_config_payload", "pack_antivib_config"),
    )
    _, unpack_diag = _resolve_attr(
        protocol,
        ("unpack_vib_diag", "parse_vib_diag", "unpack_antivib_diag", "parse_antivib_diag"),
    )

    assert cmd_cfg == 0x32 and cmd_diag == 0x33 and resp_diag == 0xB3, (
        "protocol.py missing 0x32/0x33/0xB3 constants"
    )
    assert callable(cfg_builder) and callable(unpack_diag), (
        "protocol.py missing Anti-Vibration config/diag codec functions"
    )

    modes = _discover_mode_constants(
        ("VIB_MODE_", "ANTIVIB_MODE_", "SHAPER_MODE_"),
        fallback=[
            ("VIB_MODE_OFF", 0),
            ("VIB_MODE_ZV", 1),
            ("VIB_MODE_ZVD", 2),
            ("VIB_MODE_EI", 3),
            ("VIB_MODE_2MODE", 4),
            ("VIB_MODE_NOTCH", 5),
        ],
    )
    vib_flags_def = int(getattr(protocol, "VIB_FLAGS_DEFAULT", 0x07))

    records: list[dict[str, Any]] = []
    max_wcet_us = 0.0
    try:
        for mode_name, mode_val in modes:
            fl_req = 0 if mode_val == 0 else vib_flags_def
            pl_cfg = _build_config_payload(cfg_builder, mode=mode_val, comp_flags=fl_req)
            ack = hil.send_and_wait_ack(cmd_cfg, pl_cfg, timeout_s=0.5)
            assert ack["ok"], f"VIB_CONFIG (mode={mode_name}/{mode_val}) rejected: {ack}"
            time.sleep(0.04)

            rep1 = hil.send_and_wait_reply(cmd_diag, resp_diag, b"", timeout_s=0.5)
            assert rep1["ok"], f"VIB_DIAG #1 failed for {mode_name}: {rep1}"
            d1 = unpack_diag(rep1["payload"])
            time.sleep(0.04)

            rep = hil.send_and_wait_reply(cmd_diag, resp_diag, b"", timeout_s=0.5)
            assert rep["ok"], f"VIB_DIAG #2 failed for {mode_name}: {rep}"
            d = unpack_diag(rep["payload"])
            assert isinstance(d, dict) and _all_finite_numbers(d), f"Non-finite VIB diag: {d}"

            rb_mode = None
            for k in ("shaper_mode", "vib_mode", "antivib_mode", "mode"):
                if k in d and isinstance(d[k], int):
                    rb_mode = int(d[k])
                    break
            if rb_mode is not None:
                assert rb_mode == mode_val, f"VIB mode readback mismatch: sent {mode_val}, got {rb_mode}"

            sc1 = int(d1.get("sample_count", 0))
            sc2 = int(d.get("sample_count", 0))
            assert sc2 >= sc1, f"VIB sample_count went backwards: {sc1} -> {sc2}"

            exec_us = _extract_exec_us(d)
            if exec_us is not None:
                assert math.isfinite(exec_us) and exec_us >= 0.0
                assert exec_us < 500.0, f"VIB MCU WCET exceeded 500 us (50% of 1 kHz budget): {exec_us:.1f} us"
                max_wcet_us = max(max_wcet_us, exec_us)

            records.append(
                {
                    "mode_name": mode_name,
                    "mode": mode_val,
                    "flags": int(d.get("flags", fl_req)),
                    "ack_rtt_ms": round(float(ack["rtt_ms"]), 3),
                    "diag_rtt_ms": round(float(rep["rtt_ms"]), 3),
                    "exec_us": round(exec_us, 2) if exec_us is not None else None,
                    "sample_delta": sc2 - sc1,
                    "res_guard_scale_permille": d.get("res_guard_scale_permille"),
                    "vib_rms_deg": list(d["vib_rms_deg"]) if "vib_rms_deg" in d else None,
                    "peak_freq_hz": list(d["peak_freq_hz"]) if "peak_freq_hz" in d else None,
                }
            )
    finally:
        try:
            pl_off = _build_config_payload(cfg_builder, mode=0)
            hil.send_and_wait_ack(cmd_cfg, pl_off, timeout_s=0.3)
        except Exception:
            pass

    hil.results["tests"]["test_hil_05_vibration_modes_and_diag"] = {
        "modes_tested": len(records),
        "max_wcet_us": round(max_wcet_us, 2),
        "records": records,
    }


# ---------------------------------------------------------------------------
# HIL Test 06: Safe Trajectory Stream (Short / Medium / Long)
# ---------------------------------------------------------------------------

def _stream_single_trajectory(
    hil: Com5HilSession,
    label: str,
    xlsx_path: Path,
    origin_steps: tuple[int, ...],
    scales: tuple[float, ...],
    enc_counts_per_deg: tuple[float, ...],
    *,
    lqr_mode: int = 0,
    lqr_flags: int = 0xFF,
    vib_mode: int = 0,
    vib_flags: int = 0x07,
) -> dict[str, Any]:
    assert xlsx_path.is_file(), f"Missing trajectory file for HIL ({label}): {xlsx_path}"

    # Configure LQR & Anti-Vibration mode for this trajectory run
    pl_lqr = protocol.lqr_config_payload(mode=lqr_mode, flags=(lqr_flags if lqr_mode else 0), gain_scale=1.0)
    r_lqr = hil.send_and_wait_ack(protocol.CMD_LQR_CONFIG, pl_lqr, timeout_s=0.5)
    assert r_lqr["ok"], f"LQR_CONFIG(mode={lqr_mode}) failed before {label}: {r_lqr}"
    pl_vib = protocol.vib_config_payload(shaper_mode=vib_mode, flags=(vib_flags if vib_mode else 0))
    r_vib = hil.send_and_wait_ack(protocol.CMD_VIB_CONFIG, pl_vib, timeout_s=0.5)
    assert r_vib["ok"], f"VIB_CONFIG(mode={vib_mode}) failed before {label}: {r_vib}"
    time.sleep(0.03)

    plan = trajectory.plan_trajectory_for_ui(
        str(xlsx_path),
        spacing_mm=2.0,
        v_max_rps=tsr.SAFE_MOTOR_RPS_45V,
        a_max_rps2=tsr.SAFE_MOTOR_ACCEL_RPS2_45V,
        motor_ppr=tsr.MOTOR_PULSES_PER_REV,
        use_pvt=True,
        dt_s=0.010,
    )
    pvt_segs = plan.get("pvt_segments")
    if pvt_segs:
        frames = protocol.pack_pvt_frames_batch(pvt_segs, start_seq=1, as_bytes=False)
        stream_mode = "PVT_0x26"
    else:
        frames = protocol.pack_move_frames_batch(plan["segments"], start_seq=1, as_bytes=False)
        stream_mode = "MOVE_0x04"

    assert len(frames) > 0, f"Trajectory planner produced 0 frames for {xlsx_path}"
    planned_dur_s = float(plan["total_time_s"])
    pts = plan["points"]
    expected_final_steps = tuple(int(round(float(pts[-1][1 + i]) * scales[i])) for i in range(6))

    # Sync HOME origin while idle before starting each run
    r_home = hil.send_and_wait_ack(protocol.HOME, protocol.home_payload(origin_steps), timeout_s=0.5)
    assert r_home["ok"], f"HOME sync failed before {label}: {r_home}"
    time.sleep(0.05)

    st_start = hil.capture_statuses(min_count=2, timeout_s=0.5)[-1][1]
    enc_zero_ref = tuple(int(x) for x in st_start["encoder"])
    cmd_start_ref = tuple(int(x) for x in st_start["commanded"])
    dec_before = hil.decoder_stats

    n_frames = len(frames)
    send_idx = 0
    inflight: dict[int, int] = {}
    retry_queue: list[int] = []
    acks_total = 0
    qfull_retries = 0
    fatal_nacks: list[tuple[int, int, str]] = []
    status_trace: list[tuple[float, dict[str, Any]]] = []
    last_status_len = 0
    mid_lqr_diags: list[dict[str, Any]] = []
    mid_vib_diags: list[dict[str, Any]] = []
    next_diag_poll = time.monotonic() + 1.0

    t_run_start = time.monotonic()
    stream_timeout_s = max(15.0, planned_dur_s * 2.5 + 8.0)

    while send_idx < n_frames or retry_queue or inflight:
        now_loop = time.monotonic()
        if (now_loop - t_run_start) > stream_timeout_s:
            raise TimeoutError(
                f"HIL stream timeout on {label}: sent={send_idx}/{n_frames}, "
                f"inflight={len(inflight)}, retry={len(retry_queue)}"
            )

        # Periodically poll live MCU LQR/VIB diagnostics during active motion
        if now_loop >= next_diag_poll and len(mid_lqr_diags) < 8:
            next_diag_poll = now_loop + max(2.0, planned_dur_s / 6.0)
            rl = hil.send_and_wait_reply(protocol.CMD_LQR_DIAG, protocol.RESP_LQR_DIAG, b"", timeout_s=0.3)
            if rl["ok"]:
                dl = protocol.unpack_lqr_diag(rl["payload"])
                assert _all_finite_numbers(dl), f"Non-finite mid-stream LQR diag on {label}: {dl}"
                mid_lqr_diags.append({
                    "t_s": round(now_loop - t_run_start, 2),
                    "mode": int(dl["mode"]),
                    "wcet_us": int(dl["wcet_us"]),
                    "tick_count": int(dl["tick_count"]),
                    "tau_nm": [round(float(x), 3) for x in dl["tau_nm"]],
                    "enc_err_deg": [round(float(x), 4) for x in dl["enc_err_deg"]],
                    "w_trim_deg_s": [round(float(x), 4) for x in dl["w_trim_deg_s"]],
                    "vib_rms_deg": [round(float(x), 5) for x in dl["vib_rms_deg"]],
                })
            rv = hil.send_and_wait_reply(protocol.CMD_VIB_DIAG, protocol.RESP_VIB_DIAG, b"", timeout_s=0.3)
            if rv["ok"]:
                dv = protocol.unpack_vib_diag(rv["payload"])
                assert _all_finite_numbers(dv), f"Non-finite mid-stream VIB diag on {label}: {dv}"
                mid_vib_diags.append({
                    "t_s": round(now_loop - t_run_start, 2),
                    "shaper_mode": int(dv["shaper_mode"]),
                    "res_guard_scale_permille": int(dv["res_guard_scale_permille"]),
                    "sample_count": int(dv["sample_count"]),
                    "vib_rms_deg": [round(float(x), 5) for x in dv["vib_rms_deg"]],
                    "peak_freq_hz": [round(float(x), 3) for x in dv["peak_freq_hz"]],
                })

        # Drain ACKs / NACKs
        acked, nacked = hil.drain_motion_acks(inflight)
        acks_total += len(acked)
        for f_idx, code, msg in nacked:
            if code == protocol.NACK_QUEUE_FULL:
                qfull_retries += 1
                retry_queue.append(f_idx)
            else:
                fatal_nacks.append((f_idx, code, msg))
        if fatal_nacks:
            raise AssertionError(f"Fatal NACK during {label} stream: {fatal_nacks[:5]}")

        # Snapshot latest statuses
        with hil._lock:
            cur_len = len(hil._status_log)
            if cur_len > last_status_len:
                status_trace.extend(hil._status_log[last_status_len:cur_len])
                last_status_len = cur_len
            q_mcu = int(hil._status_log[-1][1]["queued"]) if hil._status_log else 0

        remaining = len(retry_queue) + (n_frames - send_idx)
        batch = protocol.compute_lookahead_queue_pacing_batch(
            q_mcu,
            len(inflight),
            remaining,
            queue_cap=protocol.QUEUE_CAP,
            low_watermark=8,
            high_watermark=24,
            max_batch=6,
        )
        sent_now = 0
        for _ in range(batch):
            if retry_queue:
                f_idx = retry_queue.pop(0)
            elif send_idx < n_frames:
                f_idx = send_idx
                send_idx += 1
            else:
                break
            seq = hil.send_restamped_motion_frame(frames[f_idx])
            inflight[seq] = f_idx
            sent_now += 1

        if sent_now == 0:
            time.sleep(0.004)

    # Wait for STM32 motion queue drain (queued == 0 and MOVING == 0)
    drain_deadline = time.monotonic() + max(8.0, planned_dur_s * 1.5 + 4.0)
    completed = False
    while time.monotonic() < drain_deadline:
        with hil._lock:
            cur_len = len(hil._status_log)
            if cur_len > last_status_len:
                status_trace.extend(hil._status_log[last_status_len:cur_len])
                last_status_len = cur_len
            st_cur = hil._status_log[-1][1] if hil._status_log else None
        if st_cur is not None:
            is_moving = bool(int(st_cur["flags"]) & protocol.STATUS_FLAG_MOVING)
            if int(st_cur["queued"]) == 0 and not is_moving:
                completed = True
                break
        time.sleep(0.01)

    actual_dur_s = time.monotonic() - t_run_start
    # Capture 100 ms post-motion settle tail
    settle_samples = hil.capture_statuses(min_count=5, timeout_s=0.4)
    status_trace.extend(settle_samples)
    dec_after = hil.decoder_stats

    assert completed, f"STM32 did not reach idle (queued==0 & MOVING==0) after {label}"
    final_st = status_trace[-1][1]
    final_cmd = tuple(int(x) for x in final_st["commanded"])
    step_closure_err = [abs(final_cmd[i] - expected_final_steps[i]) for i in range(6)]
    max_step_closure_err = max(step_closure_err)

    # Compute STEP vs Encoder tracking & oscillation RMS across captured STATUS trace
    cmd_arr = np.asarray([s["commanded"] for _, s in status_trace], dtype=np.float64)
    enc_arr = np.asarray([s["encoder"] for _, s in status_trace], dtype=np.float64)
    cmd_delta = cmd_arr - np.asarray(cmd_start_ref, dtype=np.float64)[None, :]
    enc_delta = enc_arr - np.asarray(enc_zero_ref, dtype=np.float64)[None, :]
    sc_arr = np.asarray(scales, dtype=np.float64)[None, :]
    enc_sc_arr = np.asarray(enc_counts_per_deg, dtype=np.float64)[None, :]

    cmd_deg_rel = cmd_delta / sc_arr
    enc_deg_rel = enc_delta / enc_sc_arr
    err_steps = cmd_delta - enc_delta
    err_deg = cmd_deg_rel - enc_deg_rel

    rms_err_steps = np.sqrt(np.mean(err_steps ** 2, axis=0))
    rms_err_deg = np.sqrt(np.mean(err_deg ** 2, axis=0))
    max_err_deg = np.max(np.abs(err_deg), axis=0)

    # Second-difference oscillation metric on encoder & commanded trajectories
    if len(status_trace) >= 3:
        osc_enc_deg = np.sqrt(np.mean(np.diff(enc_deg_rel, n=2, axis=0) ** 2, axis=0))
        osc_cmd_deg = np.sqrt(np.mean(np.diff(cmd_deg_rel, n=2, axis=0) ** 2, axis=0))
    else:
        osc_enc_deg = np.zeros(6, dtype=np.float64)
        osc_cmd_deg = np.zeros(6, dtype=np.float64)

    enc_span_counts = np.max(np.abs(enc_delta), axis=0)
    active_enc_axes = [i + 1 for i in range(6) if float(enc_span_counts[i]) >= 5.0]

    crc_delta = dec_after["crc_errors"] - dec_before["crc_errors"]
    bad_len_delta = dec_after["bad_length"] - dec_before["bad_length"]
    assert crc_delta == 0, f"CRC errors during {label} stream: {crc_delta}"
    assert bad_len_delta == 0, f"Bad-length errors during {label} stream: {bad_len_delta}"
    if lqr_mode < 3:
        assert max_step_closure_err == 0, (
            f"Non-zero STM32 STEP closure error on {label} (open-loop mode={lqr_mode}): "
            f"final={final_cmd}, expected={expected_final_steps}, diff={step_closure_err}"
        )
    else:
        # In closed-loop LQR_ENC / LQR_ENC_VIB modes, commanded = nominal + lqr_trim_accum.
        # On unwired bench STM32 (encoders frozen at 0), freeze guard latches after 40 ms so trim stays small & bounded.
        max_live_wcet = max((d["wcet_us"] for d in mid_lqr_diags), default=0)
        assert max_live_wcet < 500, f"Live motion WCET exceeded 500 us on {label}: {max_live_wcet} us"
        if not active_enc_axes:
            assert max_step_closure_err <= 50, (
                f"Excessive pre-freeze trim runaway on unwired bench board ({label}): diff={step_closure_err}"
            )

    return {
        "file": xlsx_path.name,
        "lqr_mode": lqr_mode,
        "vib_mode": vib_mode,
        "stream_mode": stream_mode,
        "n_frames": n_frames,
        "acks_total": acks_total,
        "queue_full_retries": qfull_retries,
        "fatal_nacks": len(fatal_nacks),
        "crc_errors_delta": crc_delta,
        "bad_length_delta": bad_len_delta,
        "planned_duration_s": round(planned_dur_s, 3),
        "actual_duration_s": round(actual_dur_s, 3),
        "completed": completed,
        "step_closure_err_steps": step_closure_err,
        "max_step_closure_err_steps": int(max_step_closure_err),
        "status_samples": len(status_trace),
        "encoder_active_axes": active_enc_axes,
        "tracking_err_rms_steps": [round(float(x), 2) for x in rms_err_steps],
        "tracking_err_rms_deg": [round(float(x), 4) for x in rms_err_deg],
        "tracking_err_max_deg": [round(float(x), 4) for x in max_err_deg],
        "oscillation_rms_enc_deg": [round(float(x), 5) for x in osc_enc_deg],
        "oscillation_rms_cmd_deg": [round(float(x), 5) for x in osc_cmd_deg],
        "live_lqr_wcet_max_us": max((d["wcet_us"] for d in mid_lqr_diags), default=None),
        "mid_lqr_diags": mid_lqr_diags,
        "mid_vib_diags": mid_vib_diags,
    }


def test_hil_06_safe_trajectory_stream_short_med_long(hil: Com5HilSession):
    trajectories = (
        ("short_baseline_off", DU_LIEU_TEST_DIR / "01_chu_A.xlsx", 0, 0),
        ("short_lqr_enc_vib_zvd", DU_LIEU_TEST_DIR / "01_chu_A.xlsx", 4, 2),
        ("medium_lqr_enc_vib_zvd", DU_LIEU_TEST_DIR / "05_tu_TAM.xlsx", 4, 2),
        ("long_lqr_enc_vib_2mode", DU_LIEU_TEST_DIR / "09_cum_VIET_NAM.xlsx", 4, 4),
    )

    scales = tsr.step_scales(tsr.MOTOR_PULSES_PER_REV)
    enc_cpd = tsr.encoder_counts_per_degree()
    _, origin_steps = protocol.angles_to_origin_steps(
        tsr.Q_HOME_DO, scales=scales, validate_limits=True
    )

    run_metrics: dict[str, Any] = {}
    try:
        # 1. Start from clean idle
        r_stop = hil.send_and_wait_ack(protocol.STOP, b"", timeout_s=0.5)
        assert r_stop["ok"], f"Initial STOP failed: {r_stop}"
        time.sleep(0.05)

        # 2. Check live faults; engage BYPASS(1) if alarm/E-STOP pins float on bench
        st0 = hil.capture_statuses(min_count=2, timeout_s=0.6)[-1][1]
        if int(st0["faults"]) != 0:
            r_byp = hil.send_and_wait_ack(protocol.BYPASS, protocol.bypass_payload(True), timeout_s=0.5)
            assert r_byp["ok"], f"BYPASS(1) failed on bench with faults=0x{st0['faults']:02X}: {r_byp}"
            hil._bypass_enabled_by_us = True
            time.sleep(0.03)

        # 3. Enable drivers -> Release PB14 brake -> ARM -> HOME sync
        r_en = hil.send_and_wait_ack(protocol.ENABLE, protocol.enable_payload(protocol.ALL_DRIVERS_MASK), timeout_s=0.5)
        assert r_en["ok"], f"ENABLE(0x3F) failed: {r_en}"

        r_brk = hil.send_and_wait_ack(protocol.BRAKE, protocol.brake_payload(True), timeout_s=0.5)
        assert r_brk["ok"], f"BRAKE(1) release failed: {r_brk}"

        r_arm = hil.send_and_wait_ack(protocol.ARM, protocol.arm_payload(True), timeout_s=0.5)
        assert r_arm["ok"], f"ARM(1) failed: {r_arm}"

        # 4. Stream baseline + active LQR+VIB short, medium, and long trajectories sequentially
        for label, xlsx_path, lqr_m, vib_m in trajectories:
            run_metrics[label] = _stream_single_trajectory(
                hil, label, xlsx_path, origin_steps, scales, enc_cpd,
                lqr_mode=lqr_m, vib_mode=vib_m,
            )
    finally:
        # ALWAYS return STM32 to safe halted & PB14-locked state
        hil.safe_stop_and_lock()

    hil.results["tests"]["test_hil_06_safe_trajectory_stream_short_med_long"] = run_metrics


if __name__ == "__main__":
    os.environ.setdefault("RUN_HIL_COM5", "1")
    raise SystemExit(pytest.main(["-p", "no:cacheprovider", "-v", "-s", __file__]))
